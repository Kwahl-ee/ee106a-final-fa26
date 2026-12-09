"""Image and geometry helpers shared by the vision nodes. No ROS in here.

The cups all look the same from above (light blue), so each cup is found by
the color of the beads inside it. The shaker is found as a bright, unsaturated
blob. Everything here works on plain numpy arrays so it can be tested without
a robot.
"""
import math

import cv2
import numpy as np

# ---------------------------------------------------------------------------
# Default HSV ranges for the BEADS (OpenCV: H 0-179, S and V 0-255).
# red, green and blue come from hsv_tuner runs on the real beads. The light blue
# cups have low saturation compared to these, which is why S min is high.
# yellow, purple and shaker are untuned placeholders. Override or add colors
# with the hsv_ranges_file parameter. purple is left out because its guessed
# hue overlaps red and blue; tune it before adding it.
# ---------------------------------------------------------------------------
DEFAULT_RANGES = {
    'red':    {'h': [[124, 179]], 's_min': 113, 'v_min': 106},
    'green':  {'h': [[27, 90]],   's_min': 193, 'v_min': 29},
    'blue':   {'h': [[109, 151]], 's_min': 227, 'v_min': 63},
    # 'yellow': {'h': [[23, 35]],   's_min': 100, 'v_min': 70},
    # 'purple': {'h': [[131, 160]], 's_min': 80,  'v_min': 50},
    'shaker': {'h': [[0, 179]],   's_min': 0, 's_max': 50, 'v_min': 140},
}

SHAKER_LABEL = 'shaker'


def raw_mask(hsv, rng):
    """Return a uint8 mask (255 where the pixel is inside the HSV range), no cleanup."""
    s_min, s_max = rng.get('s_min', 0), rng.get('s_max', 255)
    v_min, v_max = rng.get('v_min', 0), rng.get('v_max', 255)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in rng['h']:
        mask |= cv2.inRange(hsv, (lo, s_min, v_min), (hi, s_max, v_max))
    return mask


def clean_mask(mask):
    """Remove speckle and fill small holes, for solid objects like the shaker."""
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)


def touches_edge(x, y, w, h, width, height):
    return x <= 0 or y <= 0 or x + w >= width or y + h >= height


def largest_whole_blob(mask, min_area):
    """Return (u, v, area) of the biggest blob that does not touch the image edge, or None."""
    count, _, stats, centroids = cv2.connectedComponentsWithStats(mask)
    height, width = mask.shape
    best = None
    for i in range(1, count):  # label 0 is the background
        x, y, w, h, area = stats[i]
        if area < min_area or touches_edge(x, y, w, h, width, height):
            continue
        if best is None or area > best[2]:
            best = (float(centroids[i][0]), float(centroids[i][1]), int(area))
    return best


def bead_disc(mask, close_px, open_px, min_area):
    """Return (u, v, diameter_px, area) of the bead disc in a speckled mask, or None.

    Beads are shiny and small, so their mask is full of holes. A big closing
    joins them into one blob, a smaller opening removes stray pixels, and the
    convex hull fills what is left. The diameter is the one of a circle with the
    same area as the hull. Discs cut off by the image edge are ignored, since
    both their middle and their size would be wrong.
    """
    joined = cv2.morphologyEx(
        mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close_px, close_px)))
    joined = cv2.morphologyEx(
        joined, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_px, open_px)))
    contours, _ = cv2.findContours(joined, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    height, width = mask.shape
    best = None
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        if touches_edge(x, y, w, h, width, height):
            continue
        hull = cv2.convexHull(contour)
        area = cv2.contourArea(hull)
        if area < min_area or (best is not None and area <= best[3]):
            continue
        m = cv2.moments(hull)
        if m['m00'] == 0:
            continue
        best = (m['m10'] / m['m00'], m['m01'] / m['m00'], 2.0 * math.sqrt(area / math.pi), area)
    return best


def solve_bead_height(diameter_px, fx, origin_z, dir_z, floor_z, d_bottom, d_top, depth):
    """Return how high the beads are above the inside floor of the cup, in meters, or None.

    The beads fill the cup's cross-section, so the disc we see has the same
    diameter as the cup at the bead surface. A Solo cup is a cone: its inside
    diameter grows linearly from d_bottom (at the floor) to d_top (at the rim,
    `depth` above the floor):
        d(h) = d_bottom + k * h,        k = (d_top - d_bottom) / depth
    The camera sees a disc of diameter D pixels when it is Z away from it:
        D = fx * d / Z      =>      d = (D / fx) * Z
    Z is the distance along the optical axis to the bead surface, which is
    linear in h too, because the ray through the middle of the disc is a
    straight line (dir_z is the z component of that ray, scaled so that its
    component along the optical axis is 1):
        Z(h) = (floor_z + h - origin_z) / dir_z
    Setting the two expressions for d equal and solving for h gives the formula.
    """
    if dir_z >= -1e-6:  # the ray does not go down
        return None
    k = (d_top - d_bottom) / depth
    a = (floor_z - origin_z) / dir_z  # Z at the floor
    b = 1.0 / dir_z                   # change in Z per meter of height (negative)
    c = diameter_px / fx
    denominator = c * b - k
    if abs(denominator) < 1e-9:
        return None
    return (d_bottom - c * a) / denominator


def ray(u, v, intrinsics, width, height, pose):
    """Return (origin, direction) in the base frame of the ray through pixel (u, v).

    intrinsics is (fx, fy, cx, cy, info_width, info_height) from CameraInfo and
    pose is (origin, rotation matrix) of the optical frame in the base frame.
    The direction is scaled so its component along the camera's optical axis
    is 1, which makes the t in "origin + t * direction" the depth Z.
    """
    fx, fy, cx, cy, info_w, info_h = intrinsics
    u, v = u * info_w / width, v * info_h / height  # in case the image was resized
    origin, rotation = pose
    return origin, rotation @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])


def pixel_to_plane(u, v, intrinsics, width, height, plane_z, pose):
    """Return the point in the base frame where pixel (u, v) looks at the plane z = plane_z."""
    origin, direction = ray(u, v, intrinsics, width, height, pose)
    if direction[2] >= -1e-6:  # not looking down
        return None
    t = (plane_z - origin[2]) / direction[2]
    if t <= 0.0:
        return None
    return origin + t * direction


def cluster(points, radius):
    """Group points whose (x, y) are within `radius` of a group's running mean.

    `points` is a list of tuples whose first two entries are x and y. Returns a
    list of groups (lists of the original tuples), biggest first.
    """
    groups = []
    for point in points:
        for group in groups:
            cx = float(np.mean([p[0] for p in group]))
            cy = float(np.mean([p[1] for p in group]))
            if math.hypot(point[0] - cx, point[1] - cy) < radius:
                group.append(point)
                break
        else:
            groups.append([point])
    groups.sort(key=len, reverse=True)
    return groups


def best_cluster(points, radius=0.04):
    """Group (x, y, area, height) detections by position.

    Return (x, y, n_seen, n_clusters, height). The group seen most often wins,
    which throws away one-off false detections. Height is NaN if no detection
    in the winning group had one.
    """
    groups = cluster(points, radius)
    best = max(groups, key=lambda c: (len(c), sum(p[2] for p in c)))
    heights = [p[3] for p in best if not math.isnan(p[3])]
    return (float(np.median([p[0] for p in best])),
            float(np.median([p[1] for p in best])),
            len(best), len(groups),
            float(np.median(heights)) if heights else float('nan'))


class Detector:
    """Finds every cup (by bead color) and the shaker in one image.

    Geometry settings, all in meters in the base frame:
        table_z, cup_height (table to lip), shaker_height (table to top),
        d_top, d_bottom (inside diameters of the cup at the rim and floor),
        floor_thickness (table to the inside floor of the cup),
        height_margin (reject bead heights this far outside the cup).
    """

    def __init__(self, ranges, table_z=0.0, cup_height=0.10, shaker_height=0.18,
                 d_top=0.085, d_bottom=0.055, floor_thickness=0.01, height_margin=0.02,
                 min_blob_area=1500, bead_close_px=21, bead_open_px=9):
        self.ranges = ranges
        self.table_z = table_z
        self.cup_height = cup_height
        self.shaker_height = shaker_height
        self.d_top = d_top
        self.d_bottom = d_bottom
        self.floor_thickness = floor_thickness
        self.depth = cup_height - floor_thickness  # inside depth of the cup
        self.height_margin = height_margin
        self.min_blob_area = min_blob_area
        self.bead_close_px = bead_close_px
        self.bead_open_px = bead_open_px

    def top_z(self, label):
        """Height of the middle of the top of a thing: the lip of a cup or the shaker's mouth."""
        return self.table_z + (self.shaker_height if label == SHAKER_LABEL else self.cup_height)

    def detect(self, bgr, intrinsics, pose, debug=None):
        """Return [(label, x, y, area, bead_height, u, v)] for everything seen in the image.

        bead_height is NaN for the shaker and when it cannot be estimated.
        If `debug` is an image, each detection is drawn on it.
        """
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        height, width = hsv.shape[:2]
        found = []
        for label, rng in self.ranges.items():
            mask = raw_mask(hsv, rng)
            if label == SHAKER_LABEL:
                # a solid object: its top is at the shaker's height
                blob = largest_whole_blob(clean_mask(mask), self.min_blob_area)
                if blob is None:
                    continue
                u, v, area = blob
                diameter = 2.0 * math.sqrt(area / math.pi)
                bead_height = float('nan')
                plane_z = self.top_z(label)
            else:
                disc = bead_disc(mask, self.bead_close_px, self.bead_open_px, self.min_blob_area)
                if disc is None:
                    continue
                u, v, diameter, area = disc
                bead_height = self.bead_height(u, v, diameter, intrinsics, width, height, pose)
                # Cast onto the bead surface if we know where it is, else onto
                # the lip. The cup's axis is vertical, so the middle of the bead
                # surface is straight below the middle of the lip.
                plane_z = (self.table_z + self.floor_thickness + bead_height
                           if not math.isnan(bead_height) else self.top_z(label))
            point = pixel_to_plane(u, v, intrinsics, width, height, plane_z, pose)
            if point is None:
                continue
            found.append((label, float(point[0]), float(point[1]), float(area),
                          bead_height, float(u), float(v)))
            if debug is not None:
                cv2.circle(debug, (int(u), int(v)), int(diameter / 2), (0, 255, 255), 4)
                cv2.putText(debug, label, (int(u) - 40, int(v)), cv2.FONT_HERSHEY_SIMPLEX,
                            1.5, (0, 255, 255), 3)
        return found

    def bead_height(self, u, v, diameter_px, intrinsics, width, height, pose):
        """Return bead height above the inside floor in meters, or NaN if it makes no sense."""
        fx, info_w = intrinsics[0], intrinsics[4]
        origin, direction = ray(u, v, intrinsics, width, height, pose)
        h = solve_bead_height(diameter_px * info_w / width, fx, origin[2], direction[2],
                              self.table_z + self.floor_thickness,
                              self.d_bottom, self.d_top, self.depth)
        if h is None or not -self.height_margin <= h <= self.depth + self.height_margin:
            return float('nan')
        return float(min(max(h, 0.0), self.depth))
