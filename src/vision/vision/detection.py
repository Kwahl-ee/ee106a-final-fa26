"""Image and geometry helpers shared by the vision nodes. No ROS in here.

The cups all look the same from above (light blue), so each cup is found by
the color of the beads inside it. The shaker is found in the depth image, as
a circle of points higher up than any cup (see shaker_from_depth); it is shiny
and has no color of its own, so color does not find it reliably. Finding it by
color (a bright, unsaturated blob) is still there as shaker_mode 'hsv'.
shaker_mode 'leftover' needs no depth: everything that is not the color of the
table is a thing on it, a thing with beads of a known color in it is a cup,
and a thing with none is the shaker (see Detector.leftovers).
Everything here works on plain numpy arrays so it can be tested without a
robot.
"""
import math

import cv2
import numpy as np

# ---------------------------------------------------------------------------
# Default HSV ranges for the BEADS (OpenCV: H 0-179, S and V 0-255).
# red, green and blue come from hsv_tuner runs on the real beads with the
# RealSense, and are the ones to trust. The light blue cups have low
# saturation compared to these, which is why S min is high.
# A phone camera sees the beads much darker (reference_images/ has the numbers
# and its own ranges file for check_reference_images.py): do not tune these
# from phone photos.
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
LID_LABEL = 'lid'  # the shaker's lid, lying on the table (shaker_mode 'metal' only)

# For shaker_mode 'leftover': what separates the things on the table from the
# table. H 0-31 with any S and V is the table (from an hsv_tuner run), and
# 'invert' makes the mask everything else: the cups and the shaker. Override it
# with a 'things' entry in the hsv_ranges_file. It is never a label of its own.
# The table itself is found as the biggest patch inside this range (see
# table_region): nothing outside its outline counts as a thing.
# Polished metal mirrors the table and takes its color, so the things mask
# also has every pixel where the brightness changes sharply (see busy_mask).
THINGS_LABEL = 'things'
DEFAULT_THINGS_RANGE = {'h': [[0, 31]], 'invert': True}

# The light blue of a cup, inside and out. A thing with no beads that is
# mostly this color is an empty cup, not the shaker. From phone photos (H
# 103-106 inside, 92-117 outside): check it with hsv_tuner on the RealSense,
# and override it with a 'cup' entry in the hsv_ranges_file.
CUP_RANGE_LABEL = 'cup'
DEFAULT_CUP_RANGE = {'h': [[90, 118]], 's_min': 40, 'v_min': 60}


def raw_mask(hsv, rng):
    """Return a uint8 mask (255 where the pixel is inside the HSV range), no cleanup.

    With 'invert': True in the range, 255 is where the pixel is outside it.
    """
    s_min, s_max = rng.get('s_min', 0), rng.get('s_max', 255)
    v_min, v_max = rng.get('v_min', 0), rng.get('v_max', 255)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in rng['h']:
        mask |= cv2.inRange(hsv, (lo, s_min, v_min), (hi, s_max, v_max))
    return cv2.bitwise_not(mask) if rng.get('invert', False) else mask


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


def busy_mask(value, window, threshold):
    """Return a uint8 mask, 255 where V changes a lot within `window` pixels.

    `value` is the V channel. The local spread (standard deviation) of V is
    low on the table, its grain and its shadows, and high on polished metal,
    which shows sharp highlights next to dark reflections. Where the metal
    mirrors the table it has the table's color, and this is what still picks
    it out.
    """
    v = value.astype(np.float32)
    mean = cv2.blur(v, (window, window))
    spread = np.sqrt(np.maximum(cv2.blur(v * v, (window, window)) - mean * mean, 0.0))
    return (spread > threshold).astype(np.uint8) * 255


def table_region(hsv, things_range, min_share=0.2, open_px=15):
    """Return the boolean image of the table top, or None if no table is clear in the image.

    The table is the biggest patch of table-colored pixels (the inverse of the
    'things' range), after an opening that cuts the thin links between it and
    other wood-colored patches: a second table behind it, the floor or a wall
    in the same hue. Its convex hull is the table top, which takes the things
    standing on it back in. Everything outside is the edge of the table, the
    floor and the room. None if the biggest patch covers less than min_share
    of the image: then nothing is cut away.
    """
    table_range = dict(things_range, invert=not things_range.get('invert', False))
    table = raw_mask(hsv, table_range)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_px, open_px))
    table = cv2.morphologyEx(table, cv2.MORPH_OPEN, kernel)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(table)
    if count < 2:
        return None
    biggest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if stats[biggest, cv2.CC_STAT_AREA] < min_share * table.size:
        return None
    points = np.column_stack(np.nonzero(labels == biggest))[:, ::-1].astype(np.int32)
    region = np.zeros(table.shape, dtype=np.uint8)
    cv2.fillConvexPoly(region, cv2.convexHull(points), 255)
    return region > 0


def round_blobs(mask, min_area):
    """Return [(u, v, diameter_px, area, fill, inside)] for each whole blob in the mask.

    Holes in a blob are filled first: reflections leave them in metal. (u, v)
    and the diameter are of the circle most of the blob's outline lies on (see
    outline_circle), so a tail sticking out of it (a shadow, the spoon in the
    shaker, the side of a cup seen at an angle) does not move its middle; if
    under half the outline is on one circle, the smallest circle around it.
    fill is how much of that circle the blob covers, `inside` the boolean
    image of the blob. Blobs cut off by the image edge are ignored, which also
    drops whatever lies past the edge of the table.
    """
    height, width = mask.shape
    blobs = []
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        if touches_edge(x, y, w, h, width, height):
            continue
        filled = np.zeros((height, width), dtype=np.uint8)
        cv2.drawContours(filled, [contour], -1, 255, -1)
        inside = filled > 0
        area = int(np.count_nonzero(inside))
        if area < min_area:
            continue
        circle = outline_circle(contour)
        if circle is not None and circle[3] >= MIN_ON_CIRCLE:
            u, v, diameter = circle[:3]
        else:
            (u, v), radius = cv2.minEnclosingCircle(contour)
            diameter = 2.0 * radius
        radius = max(diameter / 2.0, 1.0)
        blobs.append((float(u), float(v), 2.0 * radius, area,
                      float(area / (math.pi * radius * radius)), inside))
    return blobs


# How much each metal feature counts toward the score, in the order
# (1 - saturation), spread of V, highlights, no depth. Starting guesses: print
# the features of every blob in a few images (ros2 run vision metal_check, or
# the debug image in shaker_mode metal) and tune them until the shaker wins
# by a clear margin.
METAL_WEIGHTS = (1.0, 2.0, 3.0, 2.0)


# A bead blob is measured by the circle its outline lies on only if at least
# this share of the outline does
MIN_ON_CIRCLE = 0.5


def fit_circle(points):
    """Return (u, v, radius) of the least-squares circle through (N, 2) points, or None."""
    a = np.column_stack([2.0 * points, np.ones(len(points))])
    b = (points ** 2).sum(axis=1)
    try:
        (u, v, c), *_ = np.linalg.lstsq(a, b, rcond=None)
    except np.linalg.LinAlgError:
        return None
    squared = c + u * u + v * v
    return (float(u), float(v), float(math.sqrt(squared))) if squared > 0.0 else None


def outline_circle(contour, iterations=100, max_points=200):
    """Return (u, v, diameter_px, share) of the circle most of a blob's outline lies on, or None.

    The outline is taken as points about a pixel apart. Circles through three
    of them at a time are tried, and the one that the most of the outline
    lies on (to within 2% of the blob's width, 1.5 px at least) wins, then is
    fitted to that part of the outline. `share` is how much of the outline
    that is, 0 to 1. Where glare or shadow has taken a bite out of the disc,
    or a tail sticks out of it, that stretch of outline is simply not on the
    circle, and neither the size nor the middle moves with it.
    """
    corners = contour.reshape(-1, 2).astype(np.float64)
    if len(corners) < 3:
        return None
    pieces = []
    for a, b in zip(corners, np.roll(corners, -1, axis=0)):
        count = max(1, int(math.ceil(float(np.linalg.norm(b - a)))))
        pieces.append(a + (b - a) * np.linspace(0.0, 1.0, count, endpoint=False)[:, None])
    points = np.vstack(pieces)
    if len(points) > max_points:
        points = points[np.linspace(0, len(points) - 1, max_points).astype(int)]

    width = float(np.ptp(points, axis=0).max())
    close = max(1.5, 0.02 * width)

    def on_circle(circle):
        u, v, radius = circle
        if radius > width:  # nearly a straight line: not a disc this blob could be
            return np.zeros(len(points), dtype=bool)
        return np.abs(np.linalg.norm(points - (u, v), axis=1) - radius) <= close

    rng = np.random.default_rng(0)  # the same answer for the same image
    best, best_count = None, 0
    for _ in range(iterations):
        circle = fit_circle(points[rng.choice(len(points), 3, replace=False)])
        if circle is None:
            continue
        count = int(on_circle(circle).sum())
        if count > best_count:
            best, best_count = circle, count
    if best is None:
        return None
    for _ in range(3):  # fit to everything on it, kept if that brings more of the outline in
        fitted = fit_circle(points[on_circle(best)])
        if fitted is None or int(on_circle(fitted).sum()) <= best_count:
            break
        best, best_count = fitted, int(on_circle(fitted).sum())
    return best[0], best[1], 2.0 * best[2], best_count / len(points)


def bead_disc(mask, close_px, open_px, min_area, fits=None):
    """Return (u, v, diameter_px, area) of the bead disc in a speckled mask, or None.

    Beads are shiny and small, so their mask is full of holes. A big closing
    joins them into one blob, a smaller opening removes stray pixels, and the
    convex hull fills what is left. The middle and diameter are those of the
    circle most of the blob's outline lies on (see outline_circle), or, if
    under half of it lies on one circle, the middle of the hull and the
    diameter of a circle with its area. Discs cut off by the image edge are
    ignored, since
    both their middle and their size would be wrong.

    `fits(u, v, circle_px)` can turn a blob down: (u, v) is the middle of the
    smallest circle around it and circle_px that circle's diameter. The
    biggest blob it accepts wins. Without it the biggest blob wins.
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
        if fits is not None:
            (cu, cv_), radius = cv2.minEnclosingCircle(hull)
            if not fits(cu, cv_, 2.0 * radius):
                continue
        circle = outline_circle(contour)
        if circle is not None and circle[3] >= MIN_ON_CIRCLE:
            best = (circle[0], circle[1], circle[2], area)
        else:
            best = (m['m10'] / m['m00'], m['m01'] / m['m00'],
                    2.0 * math.sqrt(area / math.pi), area)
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

    # A group's mean moves as points join it, so two groups can end up on the
    # same thing. Merge any two whose means are closer than `radius`.
    def mean(group):
        return (float(np.mean([p[0] for p in group])), float(np.mean([p[1] for p in group])))

    merged = True
    while merged:
        merged = False
        for i in range(len(groups)):
            for j in range(i + 1, len(groups)):
                if math.dist(mean(groups[i]), mean(groups[j])) < radius:
                    groups[i] += groups.pop(j)
                    merged = True
                    break
            if merged:
                break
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


def height_map(depth, intrinsics, pose, step, with_xy=False):
    """Return the height in the base frame of every `step`-th pixel of a depth image.

    `depth` is in meters along the optical axis (0 where there is no reading),
    at the color image's resolution and in the color camera's frame (the
    RealSense's aligned depth). Pixels with no reading get NaN. With with_xy,
    return (x, y, z) arrays instead.
    """
    fx, fy, cx, cy, info_w, info_h = intrinsics
    height, width = depth.shape[:2]
    small = depth[::step, ::step].astype(np.float64)
    vs, us = np.mgrid[0:height:step, 0:width:step]
    us = us * info_w / width
    vs = vs * info_h / height
    origin, rotation = pose
    # base-frame coordinates of the point at depth d along the ray through (u, v)
    a, b = (us - cx) / fx, (vs - cy) / fy
    missing = small <= 0.0

    def axis(i):
        row = rotation[i]
        out = origin[i] + small * (row[0] * a + row[1] * b + row[2])
        out[missing] = np.nan
        return out
    if with_xy:
        return axis(0), axis(1), axis(2)
    return axis(2)


def fit_plane_ls(points):
    """Return (normal, offset) of the least-squares plane through N x 3 points.

    The plane is normal . p + offset = 0, with a unit normal pointing up
    (z >= 0). Orthogonal least squares, as in hw5's plane_fitting.py: the
    plane goes through the centroid, and its normal is the direction the
    points vary least in, which is the last right singular vector.
    """
    points = np.asarray(points, dtype=np.float64)
    centroid = points.mean(axis=0)
    _, _, vt = np.linalg.svd(points - centroid, full_matrices=False)
    normal = vt[-1]
    if normal[2] < 0.0:
        normal = -normal
    return normal, float(-normal @ centroid)


def plane_distances(points, normal, offset):
    """Return how far each of N x 3 points is from the plane, in meters."""
    return np.abs(np.asarray(points, dtype=np.float64) @ normal + offset)


def fit_plane_ransac(points, threshold=0.01, iterations=200, rng=None):
    """Return (normal, offset, mask) of the plane most of the N x 3 points lie on, or None.

    RANSAC, with the same steps as hw5's fit_plane_ransac (which called
    pyransac3d for the first two):
      1. `iterations` times, take 3 points at random and the plane through them;
      2. keep the plane with the most points within `threshold` meters of it;
      3. fit a least-squares plane to those points;
      4. mask is the points within `threshold` of that final plane.
    Points off the plane (cups, the shaker, the floor, bad readings) then have
    no say in it, where a plain least-squares fit would be pulled by them.
    None if there are fewer than 3 points or no three of them make a plane.
    """
    points = np.asarray(points, dtype=np.float64)
    if len(points) < 3:
        return None
    rng = rng or np.random.default_rng()
    picks = rng.integers(0, len(points), size=(iterations, 3))
    a, b, c = points[picks[:, 0]], points[picks[:, 1]], points[picks[:, 2]]
    normals = np.cross(b - a, c - a)
    lengths = np.linalg.norm(normals, axis=1)
    usable = lengths > 1e-9  # three points in a line make no plane
    if not usable.any():
        return None
    normals = normals[usable] / lengths[usable, None]
    offsets = -np.einsum('ij,ij->i', normals, a[usable])
    # distance of every point to every candidate plane: (candidates, points)
    close = np.abs(normals @ points.T + offsets[:, None]) <= threshold
    best = points[close[np.argmax(close.sum(axis=1))]]
    if len(best) < 3:
        return None
    normal, offset = fit_plane_ls(best)
    return normal, offset, plane_distances(points, normal, offset) <= threshold


def table_plane(depth, intrinsics, pose, step=8, max_points=4000, threshold=0.01,
                max_tilt=math.radians(15.0), min_inliers=0.5, rng=None):
    """Return (z, tilt, inliers) of the table top seen in a depth image, or None.

    Every `step`-th pixel of the aligned depth image becomes a point in the
    base frame, and the table is the plane most of them lie on (see
    fit_plane_ransac). z is the mean height of the points on it, tilt the
    angle between the plane and level in radians, and inliers the fraction of
    the points that are on it.

    None if that plane is tilted more than max_tilt (a wall, or the camera's
    pose is wrong) or holds less than min_inliers of the points (the image is
    mostly something other than one flat surface).
    """
    x, y, z = height_map(depth, intrinsics, pose, step, with_xy=True)
    seen = ~np.isnan(z)
    points = np.column_stack((x[seen], y[seen], z[seen]))
    if len(points) < 100:
        return None
    rng = rng or np.random.default_rng()
    if len(points) > max_points:
        points = points[rng.choice(len(points), max_points, replace=False)]
    fit = fit_plane_ransac(points, threshold, rng=rng)
    if fit is None:
        return None
    normal, _, mask = fit
    tilt = math.acos(min(1.0, float(normal[2])))
    inliers = float(mask.mean())
    if tilt > max_tilt or inliers < min_inliers:
        return None
    return float(points[mask, 2].mean()), tilt, inliers


def shaker_from_depth(depth, intrinsics, pose, low_z, high_z, top_z, diameter=0.0,
                      tolerance=0.5, step=4, min_points=30, box=None, min_fill=0.3,
                      debug=None):
    """Return (u, v, diameter_px, area) of the shaker in the depth image, or None.

    The shaker is the tallest thing on the table, so it is where points lie
    between low_z and high_z (above the cups, below the gripper). Seen from
    above, its rim makes a ring of such points (or a disc, if its top is
    closed); some points are missing because it is shiny. The points are
    joined, and the smallest circle around them is the shaker's top. Blobs cut
    off by the image edge are ignored. If `diameter` (meters) is given, the
    circle, measured at the height top_z, must be within `tolerance` (a
    fraction) of it.

    Only points over the table count: box = (x_min, x_max, y_min, y_max) in
    the base frame, so the floor and cables past the table edge, whose depth
    is noisy, are never taken for it. The patch must fill at least min_fill of
    its circle, so scattered noise is not taken for it either.

    If `debug` is an image (full size), the points in the height band are
    painted magenta on it and points with no depth reading dark gray.

    u, v and diameter_px are in pixels of the full-size image.
    """
    x, y, z = height_map(depth, intrinsics, pose, step, with_xy=True)
    with np.errstate(invalid='ignore'):
        keep = (z >= low_z) & (z <= high_z)
        if box is not None:
            keep &= (x >= box[0]) & (x <= box[1]) & (y >= box[2]) & (y <= box[3])
    mask = keep.astype(np.uint8) * 255
    if debug is not None:
        full = (debug.shape[1], debug.shape[0])
        nodata = cv2.resize(np.isnan(z).astype(np.uint8), full,
                            interpolation=cv2.INTER_NEAREST) > 0
        debug[nodata] = (debug[nodata] * 0.3).astype(debug.dtype)
        band = cv2.resize(mask, full, interpolation=cv2.INTER_NEAREST) > 0
        debug[band] = (255, 0, 255)
    if int(np.count_nonzero(mask)) < min_points:
        return None
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    rows, cols = mask.shape
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    fx = intrinsics[0] * depth.shape[1] / intrinsics[4]  # focal length in this image's pixels
    best = None
    for i in range(1, count):
        x, y, w, h, area = stats[i]
        if area < min_points or touches_edge(x, y, w, h, cols, rows):
            continue
        points = np.column_stack(np.nonzero(labels == i))[:, ::-1].astype(np.float32)
        (cu, cv_), radius = cv2.minEnclosingCircle(points)
        u, v, radius_px = cu * step, cv_ * step, radius * step
        if area < min_fill * math.pi * max(radius, 1.0) ** 2:
            continue  # scattered points, not a round top
        if diameter > 0.0:
            # how big the circle is in meters, at the height of the top
            origin, direction = ray(u, v, intrinsics, depth.shape[1], depth.shape[0], pose)
            if direction[2] >= -1e-6:
                continue
            along_axis = (top_z - origin[2]) / direction[2]  # camera to the top, meters
            meters = 2.0 * radius_px * along_axis / fx
            if abs(meters - diameter) > tolerance * diameter:
                continue
        if best is None or area > best[3]:
            best = (float(u), float(v), float(2.0 * radius_px), float(area * step * step))
    return best


def differs_from(bgr, background, threshold=30, close_px=15):
    """Return the mask of pixels that differ from an image of the empty table.

    Both images must be taken from the same place in the same light. This does
    not go by color, so a shiny shaker shows whatever it reflects. A closing
    joins what reflections split apart.
    """
    diff = cv2.absdiff(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.GaussianBlur(background, (5, 5), 0))
    mask = (diff.max(axis=2) > threshold).astype(np.uint8) * 255
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((close_px, close_px), np.uint8))


def filled_blobs(mask, min_area):
    """Return [(contour, filled)] for each blob in a mask, holes filled in.

    `filled` is a boolean image, true inside the blob's outer outline:
    reflections punch holes in the mask of a shiny thing, and those count as
    the thing. Blobs under min_area pixels (noise, shadows) are left out.
    """
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    blobs = []
    for contour in contours:
        if cv2.contourArea(contour) < min_area:
            continue
        filled = np.zeros(mask.shape[:2], dtype=np.uint8)
        cv2.drawContours(filled, [contour], -1, 255, -1)
        blobs.append((contour, filled > 0))
    return blobs


def disc_mask(shape, u, v, diameter):
    """Return the boolean image that is true inside the circle at (u, v)."""
    mask = np.zeros(shape[:2], dtype=np.uint8)
    cv2.circle(mask, (int(round(u)), int(round(v))), max(1, int(diameter / 2.0)), 255, -1)
    return mask > 0


def metal_features(hsv, inside, depth=None):
    """Return what tells polished metal from a colored cup, over the pixels in `inside`.

        saturation  mean S, 0 to 1: low for metal, high for a colored cup
        spread      spread (standard deviation) of V, 0 to 1: high for metal,
                    which shows bright highlights next to dark reflections
        highlights  share of pixels with V over 240: near 0 for a cup
        no_depth    share of pixels the depth camera gave no reading for, if a
                    depth image (meters, 0 = no reading) is given, else NaN:
                    metal often gives none
        score       (1 - saturation) + 2 spread + 3 highlights, plus
                    2 no_depth if there is one. Higher is more like metal.
    The weights are first guesses: see METAL_WEIGHTS.
    """
    s, v = hsv[..., 1][inside], hsv[..., 2][inside]
    if s.size == 0:
        return None
    features = {
        'saturation': float(s.mean()) / 255.0,
        'spread': float(v.std()) / 255.0,
        'highlights': float((v > 240).mean()),
        'no_depth': math.nan,
    }
    if depth is not None and depth.shape[:2] == inside.shape:
        d = depth[inside]
        features['no_depth'] = float(((d <= 0.0) | ~np.isfinite(d)).mean())
    w_s, w_v, w_h, w_d = METAL_WEIGHTS
    no_depth = 0.0 if math.isnan(features['no_depth']) else features['no_depth']
    features['score'] = (w_s * (1.0 - features['saturation']) + w_v * features['spread']
                         + w_h * features['highlights'] + w_d * no_depth)
    return features


def opening(hsv, u, v, diameter, dark_v=70):
    """Return (dark, brightness) of the middle of a round thing seen from above.

    Over the circle of half the thing's diameter about its middle: `dark` is
    the share of pixels with V under dark_v, `brightness` the mean V, 0 to 1.
    Looking down into the open shaker the middle is dark: it is a tube. A lid
    is solid, bright and reflective there.
    """
    v_inside = hsv[..., 2][disc_mask(hsv.shape, u, v, diameter / 2.0)]
    if v_inside.size == 0:
        return 0.0, 0.0
    return float((v_inside < dark_v).mean()), float(v_inside.mean()) / 255.0


def describe_metal(features, dark):
    """Return the features as one short line, for logs and the debug image."""
    depth = '' if math.isnan(features['no_depth']) else f" nodepth {features['no_depth']:.2f}"
    return (f"S {features['saturation']:.2f} sdV {features['spread']:.2f} "
            f"hi {features['highlights']:.2f}{depth} dark {dark:.2f} "
            f"score {features['score']:.2f}")


def draw_detection(debug, label, u, v, diameter, point):
    """Draw one detection on the debug image (does nothing if there is none)."""
    if debug is None:
        return
    cv2.circle(debug, (int(u), int(v)), int(diameter / 2), (0, 255, 255), 4)
    cv2.putText(debug, label, (int(u) - 40, int(v)), cv2.FONT_HERSHEY_SIMPLEX,
                1.5, (0, 255, 255), 3)
    cv2.putText(debug, f'({point[0]:.3f}, {point[1]:.3f})', (int(u) - 90, int(v) + 45),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)


class Detector:
    """Finds every cup (by bead color) and the shaker in one image.

    Geometry settings, all in meters in the base frame:
        table_z, cup_height (table to lip), shaker_height (table to top),
        d_top, d_bottom (inside diameters of the cup at the rim and floor),
        floor_thickness (table to the inside floor of the cup),
        height_margin (reject bead heights this far outside the cup),
        shaker_diameter (across the top of the shaker; 0 to not check its size).
    bead_size_slack: beads lie inside a cup, so the circle around a bead disc
    cannot be wider than the inside of the rim (d_top) seen at the lip. A blob
    more than this fraction wider than that is not beads in a cup.
    shaker_mode is 'depth' (find the shaker as the tallest thing, in the depth
    image passed to detect), 'hsv' (by color, with the 'shaker' range) or
    'leftover' (the thing on the table with no beads of a known color in it;
    things are what the 'things' range picks out, at least min_thing_area
    pixels big), or 'metal': as 'leftover', but each such thing is scored on
    how much like polished metal it looks (see metal_features), dropped if it
    scores under metal_min_score, and told apart by its middle: dark in at
    least opening_dark_share of it (V under opening_dark_v) is the open
    shaker, anything else is its lid, whose top is lid_height above the table.
    In that mode a depth image, if there is one, adds everything standing
    over thing_min_height above the table to the things, whatever its color.

    Robustness, in every mode:
    cut_to_table: only what lies inside the outline of the table in the image
    (see table_region) is a cup or a thing, so beads or blue tape beside the
    table, the floor and the wall are never taken for one. The table must
    cover at least table_min_share of the image for this; if it does not,
    nothing is cut.
    thing_texture: in 'leftover' and 'metal', a pixel where V spreads more than
    this (standard deviation, 0-255) over texture_window pixels is a thing
    whatever its color: polished metal mirrors the table. 0 turns this off.
    texture_window is for an image 640 pixels wide and grows with the image.
    empty_cup_share: a thing with no beads in it that is at least this share
    cup-colored (the 'cup' range) is an empty cup and is left out.
    max_thing_diameter: a thing wider than this (meters, measured at the
    height of a cup's lip) is not a cup, the shaker or its lid but things run
    together, or the edge of the table, and is left out. 0 turns this off.
    """

    def __init__(self, ranges, table_z=0.0, cup_height=0.12, shaker_height=0.165,
                 d_top=0.085, d_bottom=0.05, floor_thickness=0.01, height_margin=0.02,
                 min_blob_area=1500, bead_close_px=21, bead_open_px=9,
                 shaker_mode='depth', shaker_diameter=0.0, table_box=None,
                 min_thing_area=5000, bead_size_slack=0.15, lid_height=0.03,
                 metal_min_score=0.0, opening_dark_v=120, opening_dark_share=0.6,
                 thing_min_height=0.015, cut_to_table=True, table_min_share=0.2,
                 thing_texture=14.0, texture_window=9, empty_cup_share=0.35,
                 max_thing_diameter=0.14):
        self.max_thing_diameter = max_thing_diameter
        self.cut_to_table = cut_to_table
        self.table_min_share = table_min_share
        self.thing_texture = thing_texture
        self.texture_window = texture_window
        self.empty_cup_share = empty_cup_share
        self.cup_range = ranges.get(CUP_RANGE_LABEL, DEFAULT_CUP_RANGE)
        self.table = None  # the table top in the last image (see table_region), or None
        self.thing_min_height = thing_min_height
        self.lid_height = lid_height
        self.metal_min_score = metal_min_score
        self.opening_dark_v = opening_dark_v
        self.opening_dark_share = opening_dark_share
        # shaker_mode 'metal': what each thing with no beads in the last image looked like
        self.last_metal = []
        self.ranges = ranges
        self.bead_size_slack = bead_size_slack
        self.things_range = ranges.get(THINGS_LABEL, DEFAULT_THINGS_RANGE)
        self.min_thing_area = min_thing_area
        self.table_box = table_box  # (x_min, x_max, y_min, y_max): where the shaker can be
        self.shaker_mode = shaker_mode
        self.shaker_diameter = shaker_diameter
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
        """Height of the middle of the top of a thing: a cup's lip, the shaker's mouth, the lid."""
        if label == LID_LABEL:
            return self.table_z + self.lid_height
        return self.table_z + (self.shaker_height if label == SHAKER_LABEL else self.cup_height)

    def shaker_heights(self):
        """(low, high) heights in the base frame between which a point is on the shaker's top.

        Halfway between the cups' lips and the shaker's top, so the cups are
        never taken for it, up to 4 cm above its top, so the gripper is not.
        """
        low = self.table_z + (self.cup_height + self.shaker_height) / 2.0
        return low, self.table_z + self.shaker_height + 0.04

    def detect(self, bgr, intrinsics, pose, debug=None, depth=None):
        """Return [(label, x, y, area, bead_height, u, v)] for everything seen in the image.

        bead_height is NaN for the shaker and when it cannot be estimated.
        `depth` is the aligned depth image in meters (0 = no reading), needed to
        find the shaker in shaker_mode 'depth'. If `debug` is an image, each
        detection is drawn on it.
        """
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        height, width = hsv.shape[:2]
        found = []
        self.table = (table_region(hsv, self.things_range, self.table_min_share)
                      if self.cut_to_table else None)
        if debug is not None and self.table is not None:
            outline, _ = cv2.findContours(self.table.astype(np.uint8), cv2.RETR_EXTERNAL,
                                          cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(debug, outline, -1, (0, 200, 0), 3)
        items = [(label, rng) for label, rng in self.ranges.items()
                 if label not in (SHAKER_LABEL, THINGS_LABEL, CUP_RANGE_LABEL)]
        if self.shaker_mode == 'hsv' and SHAKER_LABEL in self.ranges:
            items.append((SHAKER_LABEL, self.ranges[SHAKER_LABEL]))
        elif self.shaker_mode == 'depth' and depth is not None:
            items.append((SHAKER_LABEL, None))
        for label, rng in items:
            if label == SHAKER_LABEL and rng is None:
                if depth.shape[:2] != (height, width):
                    depth = cv2.resize(depth, (width, height), interpolation=cv2.INTER_NEAREST)
                low, high = self.shaker_heights()
                circle = shaker_from_depth(depth, intrinsics, pose, low, high,
                                           self.top_z(label), self.shaker_diameter,
                                           box=self.table_box, debug=debug)
                if circle is None:
                    continue
                u, v, diameter, area = circle
                bead_height = float('nan')
                plane_z = self.top_z(label)
            elif label == SHAKER_LABEL:
                mask = raw_mask(hsv, rng)
                # a solid object: its top is at the shaker's height
                blob = largest_whole_blob(clean_mask(mask), self.min_blob_area)
                if blob is None:
                    continue
                u, v, area = blob
                diameter = 2.0 * math.sqrt(area / math.pi)
                bead_height = float('nan')
                plane_z = self.top_z(label)
            else:
                mask = raw_mask(hsv, rng)
                disc = bead_disc(
                    mask, self.bead_close_px, self.bead_open_px, self.min_blob_area,
                    fits=lambda cu, cv_, circle_px: circle_px <= self.rim_px(
                        cu, cv_, intrinsics, width, height, pose) * (1.0 + self.bead_size_slack))
                if disc is None:
                    continue
                u, v, diameter, area = disc
                if not self.on_table(u, v):
                    continue  # beads, or something their color, beside the table
                bead_height = self.bead_height(u, v, diameter, intrinsics, width, height, pose)
                # Cast onto the bead surface if we know where it is, else onto
                # the lip. The cup's axis is vertical, so the middle of the bead
                # surface is straight below the middle of the lip.
                plane_z = (self.table_z + self.floor_thickness + bead_height
                           if not math.isnan(bead_height) else self.top_z(label))
            if not self.on_table(u, v):
                continue
            point = pixel_to_plane(u, v, intrinsics, width, height, plane_z, pose)
            if point is None:
                continue
            found.append((label, float(point[0]), float(point[1]), float(area),
                          bead_height, float(u), float(v)))
            draw_detection(debug, label, u, v, diameter, point)
        if self.shaker_mode in ('leftover', 'metal'):
            if depth is not None and depth.shape[:2] != (height, width):
                depth = cv2.resize(depth, (width, height), interpolation=cv2.INTER_NEAREST)
            found += self.leftovers(hsv, found, intrinsics, width, height, pose, debug,
                                    depth=depth)
        return found

    def leftovers(self, hsv, cups, intrinsics, width, height, pose, debug=None, depth=None):
        """Return a shaker detection for each thing on the table with no beads in it.

        The 'things' mask is everything that is not the color of the table.
        Each whole blob in it is a thing: a cup or the shaker. `cups` are the
        bead discs found in this image; a thing with one of them inside its
        circle is that cup and is already accounted for. A thing with none is
        taken for the shaker, and its position is the middle of its circle
        cast onto the height of the shaker's top.

        From off to the side a thing's wall shows too, which pulls its middle
        toward the middle of the image. Straight above it, on the closer look,
        that goes away.

        In shaker_mode 'metal' each thing with no beads is scored on how
        much like metal it looks, and is the shaker or its lid by its middle
        (see the class). What each looked like is kept in self.last_metal.

        If `debug` is an image, the mask is tinted magenta on it and every
        thing gets its circle and whether beads were found in it.
        """
        self.last_metal = []
        mask = raw_mask(hsv, self.things_range)
        if self.thing_texture > 0.0:
            window = max(3, int(round(self.texture_window * width / 640.0)) | 1)
            mask |= busy_mask(hsv[..., 2], window, self.thing_texture)
        if self.table is not None:
            mask[~self.table] = 0
        mask = clean_mask(mask)
        if self.shaker_mode == 'metal':
            mask = self.metal_things(mask, intrinsics, pose, depth)
            if self.table is not None:
                mask[~self.table] = 0
        if debug is not None:
            tint = debug[mask > 0]
            debug[mask > 0] = (tint * 0.5 + np.array((127, 0, 127))).astype(debug.dtype)
        found = []
        cup_colored = raw_mask(hsv, self.cup_range) > 0
        for u, v, diameter, area, _, inside in round_blobs(mask, self.min_thing_area):
            has_beads = any(math.hypot(cup[5] - u, cup[6] - v) < diameter / 2.0 for cup in cups)
            empty_cup = not has_beads and \
                float(cup_colored[inside].mean()) >= self.empty_cup_share
            wide = self.max_thing_diameter > 0.0 and self.meters(
                u, v, diameter, self.top_z('cup'), intrinsics, width, height,
                pose) > self.max_thing_diameter
            if debug is not None:
                cv2.circle(debug, (int(u), int(v)), int(diameter / 2), (255, 0, 255), 2)
                # above the circle, clear of the label drawn in the middle
                corner = (max(int(u - diameter / 2), 0), max(int(v - diameter / 2) - 10, 30))
                text = ('too wide' if wide else 'beads' if has_beads
                        else 'empty cup' if empty_cup else 'no beads')
                cv2.putText(debug, text, corner, cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                            (255, 0, 255), 2)
            if has_beads or empty_cup or wide:
                continue
            label = SHAKER_LABEL
            if self.shaker_mode == 'metal':
                # the blob's own pixels and the holes reflections left in it
                features = metal_features(hsv, disc_mask(hsv.shape, u, v, 0.9 * diameter), depth)
                if features is None:
                    continue
                dark, _ = opening(hsv, u, v, diameter, self.opening_dark_v)
                label = SHAKER_LABEL if dark >= self.opening_dark_share else LID_LABEL
                keep = features['score'] >= self.metal_min_score
                text = describe_metal(features, dark)
                self.last_metal.append((label if keep else 'not metal', text))
                if debug is not None:
                    corner = (max(int(u - diameter / 2), 0),
                              min(int(v + diameter / 2) + 30, height - 5))
                    cv2.putText(debug, text if keep else 'not metal: ' + text, corner,
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 255), 2)
                if not keep:
                    continue
            point = pixel_to_plane(u, v, intrinsics, width, height, self.top_z(label), pose)
            if point is None:
                continue
            found.append((label, float(point[0]), float(point[1]), float(area),
                          float('nan'), float(u), float(v)))
            draw_detection(debug, label, u, v, diameter, point)
        return found

    def on_table(self, u, v):
        """True if pixel (u, v) is on the table top in the last image, or no table was found."""
        if self.table is None:
            return True
        row, col = int(round(v)), int(round(u))
        return (0 <= row < self.table.shape[0] and 0 <= col < self.table.shape[1]
                and bool(self.table[row, col]))

    def metal_things(self, mask, intrinsics, pose, depth):
        """Return the things mask for shaker_mode 'metal': `mask` plus what color misses.

        Polished metal has no color of its own: where it reflects the table it
        is the table's color, and the 'things' range does not pick it out. So
        with a depth image, everything standing more than thing_min_height
        above the table is a thing too, whatever its color. This takes the
        place of comparing with an image of the empty table, which needs a
        camera that does not move. Then each blob is filled in: reflections,
        and the pixels the depth camera gave nothing for, leave holes.
        """
        if depth is not None:
            step = 4
            z = height_map(depth, intrinsics, pose, step)
            tall = (np.nan_to_num(z, nan=-np.inf) > self.table_z + self.thing_min_height)
            tall = cv2.resize(tall.astype(np.uint8) * 255, (mask.shape[1], mask.shape[0]),
                              interpolation=cv2.INTER_NEAREST)
            mask = clean_mask(cv2.bitwise_or(mask, tall))
        filled = np.zeros_like(mask)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(filled, contours, -1, 255, -1)
        return filled

    def meters(self, u, v, diameter_px, z, intrinsics, width, height, pose):
        """Return how wide a circle diameter_px across at (u, v) is, in meters, at height z.

        inf if the camera is not above that height.
        """
        origin, direction = ray(u, v, intrinsics, width, height, pose)
        if direction[2] >= -1e-6:
            return math.inf
        along_axis = (z - origin[2]) / direction[2]  # camera to that height, meters
        if along_axis <= 0.0:
            return math.inf
        fx = intrinsics[0] * width / intrinsics[4]  # focal length in this image's pixels
        return diameter_px * along_axis / fx

    def rim_px(self, u, v, intrinsics, width, height, pose):
        """Return how many pixels wide the inside of a cup's rim is when seen at (u, v).

        The rim is the nearest to the camera that beads can be, so no bead
        disc looks wider than this. 0 if the camera is not above the lip.
        """
        origin, direction = ray(u, v, intrinsics, width, height, pose)
        if direction[2] >= -1e-6:
            return 0.0
        along_axis = (self.top_z('cup') - origin[2]) / direction[2]  # camera to the lip, meters
        if along_axis <= 0.0:
            return 0.0
        fx = intrinsics[0] * width / intrinsics[4]  # focal length in this image's pixels
        return fx * self.d_top / along_axis

    def bead_diameter(self, bead_height):
        """Return how wide the cup is inside, in meters, where beads this deep have their top."""
        return self.d_bottom + (self.d_top - self.d_bottom) * bead_height / self.depth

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
