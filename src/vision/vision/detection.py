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
# Only these three colors are used. shaker is an untuned placeholder (only
# for shaker_mode 'hsv'). Override or add colors with the hsv_ranges_file
# parameter.
# ---------------------------------------------------------------------------
DEFAULT_RANGES = {
    'red':    {'h': [[124, 179]], 's_min': 113, 'v_min': 106},
    'green':  {'h': [[27, 90]],   's_min': 193, 'v_min': 29},
    'blue':   {'h': [[109, 151]], 's_min': 227, 'v_min': 63},
    'shaker': {'h': [[0, 179]],   's_min': 0, 's_max': 50, 'v_min': 140},
}

SHAKER_LABEL = 'shaker'
SPOON_LABEL = 'spoon'  # the spoon standing on the table on its disc, bowl up ('leftover' only)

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

# The blue painter's tape on the base of the spoon (a small circle, on top
# once the spoon stands bowl down in the shaker). From an hsv_tuner run on
# the RealSense (H 75-117, S 255, V 138 and up), then loosened: with S at 255
# only, the tape was seen in every image of one run and in none of the next.
# Only looked for when the planner asks for it (/refine_cup with want
# "tape"), and only close to the shaker, so the blue beads and the light
# blue cups do not matter. Override it with a 'tape' entry in the
# hsv_ranges_file.
TAPE_LABEL = 'tape'
DEFAULT_TAPE_RANGE = {'h': [[70, 122]], 's_min': 190, 'v_min': 100}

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


def tape_blobs(bgr, rng, min_area):
    """Return [(u, v, area)] of the patches of tape color in the image, biggest first.

    Gaps up to a few pixels are closed first: the tape's color is only just
    inside the range, so its patch is speckled. Patches under `min_area`
    pixels are left out.
    """
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.morphologyEx(raw_mask(hsv, rng), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    count, _, stats, centroids = cv2.connectedComponentsWithStats(mask)
    blobs = [(float(centroids[i][0]), float(centroids[i][1]), int(stats[i][4]))
             for i in range(1, count) if stats[i][4] >= min_area]  # label 0 is the background
    return sorted(blobs, key=lambda blob: -blob[2])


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


def disc_mask(shape, u, v, diameter):
    """Return the boolean image that is true inside the circle at (u, v)."""
    mask = np.zeros(shape[:2], dtype=np.uint8)
    cv2.circle(mask, (int(round(u)), int(round(v))), max(1, int(diameter / 2.0)), 255, -1)
    return mask > 0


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


def axis_distance(u, v, intrinsics, width, height, plane_z, pose):
    """Return how far pixel (u, v) looks to reach the plane z = plane_z, along the optical axis.

    That is the Z a size seen there is divided by. None if the ray does not go
    down to the plane.
    """
    origin, direction = ray(u, v, intrinsics, width, height, pose)
    if direction[2] >= -1e-6:  # not looking down
        return None
    distance = (plane_z - origin[2]) / direction[2]
    return distance if distance > 0.0 else None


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


def heights_in(depth, mask, intrinsics, pose):
    """Return the height in the base frame of each pixel of `mask` with a depth reading.

    `depth` is as for height_map, at the size of `mask`. Pixels with no
    reading (0, or NaN) are left out, so the result can be shorter than the
    mask: shiny metal often gives none.
    """
    fx, fy, cx, cy, info_w, info_h = intrinsics
    height, width = depth.shape[:2]
    vs, us = np.nonzero(mask)
    d = depth[vs, us].astype(np.float64)
    ok = np.isfinite(d) & (d > 0.0)
    a = (us[ok] * info_w / width - cx) / fx
    b = (vs[ok] * info_h / height - cy) / fy
    origin, rotation = pose
    row = rotation[2]
    return origin[2] + d[ok] * (row[0] * a + row[1] * b + row[2])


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
            along_axis = axis_distance(u, v, intrinsics, depth.shape[1], depth.shape[0],
                                       top_z, pose)
            if along_axis is None:
                continue
            meters = 2.0 * radius_px * along_axis / fx
            if abs(meters - diameter) > tolerance * diameter:
                continue
        if best is None or area > best[3]:
            best = (float(u), float(v), float(2.0 * radius_px), float(area * step * step))
    return best


def opening(hsv, u, v, diameter, dark_v=120):
    """Return (dark, brightness) of the middle of a round thing seen from above.

    Over the circle of half the thing's diameter about its middle: `dark` is
    the share of pixels with V under dark_v, `brightness` the mean V, 0 to 1.
    Looking down into the open shaker the middle is dark: it is a tube. The
    spoon's bowl, seen from above, is not.
    """
    v_inside = hsv[..., 2][disc_mask(hsv.shape, u, v, diameter / 2.0)]
    if v_inside.size == 0:
        return 0.0, 0.0
    return float((v_inside < dark_v).mean()), float(v_inside.mean()) / 255.0


def draw_detection(debug, label, u, v, diameter, point):
    """Draw one detection on the debug image (does nothing if there is none)."""
    if debug is None:
        return
    cv2.circle(debug, (int(u), int(v)), int(diameter / 2), (0, 255, 255), 4)
    cv2.putText(debug, label, (int(u) - 40, int(v)), cv2.FONT_HERSHEY_SIMPLEX,
                1.5, (0, 255, 255), 3)
    cv2.putText(debug, f'({point[0]:.3f}, {point[1]:.3f})', (int(u) - 90, int(v) + 45),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)


def stats_text(stats):
    """One line of what the spoon test measured on a thing, for the debug image."""
    text = (f"{stats['across'] * 100:.1f}cm fill {stats['fill']:.2f} "
            f"dark {stats['dark']:.2f}")
    if math.isnan(stats['tall']):
        return text + f" depth {stats['depth_valid']:.2f}"
    return text + f" tall {stats['tall']:.2f} top {stats['top'] * 100:.0f}cm"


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
    pixels big).

    Robustness, in every mode:
    cut_to_table: only what lies inside the outline of the table in the image
    (see table_region) is a cup or a thing, so beads or blue tape beside the
    table, the floor and the wall are never taken for one. The table must
    cover at least table_min_share of the image for this; if it does not,
    nothing is cut.
    thing_texture: in 'leftover', a pixel where V spreads more than this
    (standard deviation, 0-255) over texture_window pixels is a thing whatever
    its color: polished metal mirrors the table. 0 turns this off.
    texture_window is for an image 640 pixels wide and grows with the image.
    empty_cup_share: a thing with no beads in it that is at least this share
    cup-colored (the 'cup' range) is an empty cup and is left out.
    max_thing_diameter: a thing wider than this (meters, measured at the
    height of a cup's lip) is not a cup or the shaker but things run
    together, or the edge of the table, and is left out. 0 turns this off.

    The spoon, 'leftover' only, if spoon_height (table to the top of the
    spoon standing on its disc) is over 0: a thing with no beads, at least
    min_spoon_area pixels, filling at least spoon_min_fill of its circle (seen
    from above, the bowl over the disc is compact; specks and bits of edge
    are not), whose middle is not dark (the open shaker's is: V under
    shaker_dark_v over shaker_dark_share of it) and which is at most
    spoon_max_diameter across when taken to be at the spoon's top. It is
    placed at that height.
    With spoon_by_depth and a depth image, the depth decides instead, as it
    does not care how the spoon looks from an angle: of the pixels of the
    thing with a depth reading, at least spoon_tall_share must stand higher
    than halfway between the shaker's top and the spoon's top (the spoon's
    bowl does, the open shaker does not). Only if at least depth_min_valid of
    the thing's pixels have a reading; shiny metal can leave too few, and then
    the test above is used. A spoon standing inside the shaker would be taken
    for the spoon: this is for the spoon standing on the table.
    """

    def __init__(self, ranges, table_z=0.0, cup_height=0.12, shaker_height=0.165,
                 d_top=0.09, d_bottom=0.055, floor_thickness=0.01, height_margin=0.02,
                 min_blob_area=1500, bead_close_px=21, bead_open_px=9,
                 shaker_mode='leftover', shaker_diameter=0.0, table_box=None,
                 min_thing_area=5000, bead_size_slack=0.15, cut_to_table=True,
                 table_min_share=0.2, thing_texture=14.0, texture_window=9,
                 empty_cup_share=0.35, max_thing_diameter=0.14, spoon_height=0.25,
                 spoon_max_diameter=0.05, min_spoon_area=800, spoon_min_fill=0.5,
                 shaker_dark_v=120, shaker_dark_share=0.6, spoon_by_depth=True,
                 depth_min_valid=0.2, spoon_tall_share=0.1):
        self.spoon_by_depth = spoon_by_depth
        self.depth_min_valid = depth_min_valid
        self.spoon_tall_share = spoon_tall_share
        # what was measured on each thing with no beads in the last image, for
        # the debug image and the run record: see leftovers
        self.thing_stats = []
        self.spoon_min_fill = spoon_min_fill
        self.spoon_height = spoon_height
        self.spoon_max_diameter = spoon_max_diameter
        self.min_spoon_area = min_spoon_area
        self.shaker_dark_v = shaker_dark_v
        self.shaker_dark_share = shaker_dark_share
        self.max_thing_diameter = max_thing_diameter
        self.cut_to_table = cut_to_table
        self.table_min_share = table_min_share
        self.thing_texture = thing_texture
        self.texture_window = texture_window
        self.empty_cup_share = empty_cup_share
        self.cup_range = ranges.get(CUP_RANGE_LABEL, DEFAULT_CUP_RANGE)
        self.table = None  # the table top in the last image (see table_region), or None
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

    def wants_depth(self):
        """True if detect can use a depth image even outside shaker_mode 'depth'."""
        return self.shaker_mode == 'leftover' and self.spoon_height > 0.0 and self.spoon_by_depth

    def spoon_from_depth(self, depth, inside, intrinsics, pose):
        """Return (is_spoon, valid, tall, top) for a thing, from the depth image.

        valid: share of the thing's pixels with a depth reading. tall: share of
        those standing higher than halfway between the shaker's top and the
        spoon's top. top: the 90th percentile of their heights above the table,
        m. is_spoon is None if there is no depth image or too few readings.
        """
        if depth is None:
            return None, 0.0, math.nan, math.nan
        total = int(np.count_nonzero(inside))
        z = heights_in(depth, inside, intrinsics, pose)
        valid = z.size / total if total else 0.0
        if z.size == 0 or valid < self.depth_min_valid:
            return None, valid, math.nan, math.nan
        split = self.table_z + (self.shaker_height + self.spoon_height) / 2.0
        tall = float((z > split).mean())
        top = float(np.percentile(z, 90)) - self.table_z
        return tall >= self.spoon_tall_share, valid, tall, top

    def top_z(self, label):
        """Height of the middle of the top of a thing: cup lip, shaker mouth, spoon top."""
        if label == SPOON_LABEL:
            return self.table_z + self.spoon_height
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
        find the shaker in shaker_mode 'depth', and used to tell the spoon from
        the shaker in 'leftover' (see wants_depth). If `debug` is an image, each
        detection is drawn on it.
        """
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        height, width = hsv.shape[:2]
        self.thing_stats = []
        self.table = (table_region(hsv, self.things_range, self.table_min_share)
                      if self.cut_to_table else None)
        if debug is not None and self.table is not None:
            outline, _ = cv2.findContours(self.table.astype(np.uint8), cv2.RETR_EXTERNAL,
                                          cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(debug, outline, -1, (0, 200, 0), 3)

        found = []
        for label, rng in self.ranges.items():
            if label in (SHAKER_LABEL, THINGS_LABEL, CUP_RANGE_LABEL, TAPE_LABEL):
                continue
            disc = bead_disc(
                raw_mask(hsv, rng), self.bead_close_px, self.bead_open_px, self.min_blob_area,
                fits=lambda cu, cv_, circle_px: circle_px <= self.rim_px(
                    cu, cv_, intrinsics, width, height, pose) * (1.0 + self.bead_size_slack))
            if disc is None:
                continue
            u, v, diameter, area = disc
            bead_height = self.bead_height(u, v, diameter, intrinsics, width, height, pose)
            # Cast onto the bead surface if we know where it is, else onto the
            # lip. The cup's axis is vertical, so the middle of the bead
            # surface is straight below the middle of the lip.
            plane_z = (self.table_z + self.floor_thickness + bead_height
                       if not math.isnan(bead_height) else self.top_z(label))
            found += self.place(label, u, v, diameter, area, bead_height, plane_z,
                                intrinsics, width, height, pose, debug)

        if depth is not None and depth.shape[:2] != (height, width):
            depth = cv2.resize(depth, (width, height), interpolation=cv2.INTER_NEAREST)
        if self.shaker_mode == 'depth' and depth is not None:
            low, high = self.shaker_heights()
            circle = shaker_from_depth(depth, intrinsics, pose, low, high,
                                       self.top_z(SHAKER_LABEL), self.shaker_diameter,
                                       box=self.table_box, debug=debug)
            if circle is not None:
                found += self.place(SHAKER_LABEL, *circle, float('nan'),
                                    self.top_z(SHAKER_LABEL), intrinsics, width, height, pose,
                                    debug)
        elif self.shaker_mode == 'hsv' and SHAKER_LABEL in self.ranges:
            # a solid object: its top is at the shaker's height
            blob = largest_whole_blob(clean_mask(raw_mask(hsv, self.ranges[SHAKER_LABEL])),
                                      self.min_blob_area)
            if blob is not None:
                u, v, area = blob
                found += self.place(SHAKER_LABEL, u, v, 2.0 * math.sqrt(area / math.pi), area,
                                    float('nan'), self.top_z(SHAKER_LABEL), intrinsics, width,
                                    height, pose, debug)
        elif self.shaker_mode == 'leftover':
            found += self.leftovers(hsv, found, intrinsics, width, height, pose, debug,
                                    depth if self.wants_depth() else None)
        return found

    def place(self, label, u, v, diameter, area, bead_height, plane_z, intrinsics, width,
              height, pose, debug):
        """Return [the detection] of a thing seen at pixel (u, v), its middle at plane_z.

        Empty if that pixel is off the table, or does not look down onto plane_z.
        """
        if not self.on_table(u, v):
            return []  # beads, or something their color, beside the table
        point = pixel_to_plane(u, v, intrinsics, width, height, plane_z, pose)
        if point is None:
            return []
        draw_detection(debug, label, u, v, diameter, point)
        return [(label, float(point[0]), float(point[1]), float(area), bead_height,
                 float(u), float(v))]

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

        If `debug` is an image, the mask is tinted magenta on it and every
        thing gets its circle and whether beads were found in it.
        """
        mask = raw_mask(hsv, self.things_range)
        if self.thing_texture > 0.0:
            window = max(3, int(round(self.texture_window * width / 640.0)) | 1)
            mask |= busy_mask(hsv[..., 2], window, self.thing_texture)
        if self.table is not None:
            mask[~self.table] = 0
        mask = clean_mask(mask)
        if debug is not None:
            tint = debug[mask > 0]
            debug[mask > 0] = (tint * 0.5 + np.array((127, 0, 127))).astype(debug.dtype)
        found = []
        self.thing_stats = []
        cup_colored = raw_mask(hsv, self.cup_range) > 0
        smallest = self.min_thing_area
        if self.spoon_height > 0.0:
            smallest = min(smallest, self.min_spoon_area)
        for u, v, diameter, area, fill, inside in round_blobs(mask, smallest):
            label = SHAKER_LABEL
            stats = {}
            if self.spoon_height > 0.0:
                dark, _ = opening(hsv, u, v, diameter, self.shaker_dark_v)
                across = self.meters(u, v, diameter, self.top_z(SPOON_LABEL), intrinsics,
                                     width, height, pose)
                spoon, valid, tall, top = self.spoon_from_depth(depth, inside, intrinsics, pose)
                by = 'depth'
                if spoon is None:  # no depth to go by: how it looks from above
                    by = 'shape'
                    spoon = (fill >= self.spoon_min_fill and dark < self.shaker_dark_share
                             and across <= self.spoon_max_diameter)
                if spoon:
                    label = SPOON_LABEL
                stats = dict(across=across, fill=fill, dark=dark, depth_valid=valid,
                             tall=tall, top=top, by=by)
            if label != SPOON_LABEL and area < self.min_thing_area:
                continue
            has_beads = any(math.hypot(cup[5] - u, cup[6] - v) < diameter / 2.0 for cup in cups)
            empty_cup = not has_beads and \
                float(cup_colored[inside].mean()) >= self.empty_cup_share
            wide = self.max_thing_diameter > 0.0 and self.meters(
                u, v, diameter, self.top_z('cup'), intrinsics, width, height,
                pose) > self.max_thing_diameter
            text = ('too wide' if wide else 'beads' if has_beads
                    else 'empty cup' if empty_cup else 'no beads')
            if label == SPOON_LABEL and not (wide or has_beads or empty_cup):
                text = f'spoon by {stats["by"]}'
            if stats:
                self.thing_stats.append(dict(u=u, v=v, label=text, **stats))
            if debug is not None:
                cv2.circle(debug, (int(u), int(v)), int(diameter / 2), (255, 0, 255), 2)
                # above the circle, clear of the label drawn in the middle
                corner = (max(int(u - diameter / 2), 0), max(int(v - diameter / 2) - 10, 30))
                cv2.putText(debug, text, corner, cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                            (255, 0, 255), 2)
                if stats:
                    # the numbers the spoon test goes by, to tune it from the screen
                    below = (corner[0], min(int(v + diameter / 2) + 30, debug.shape[0] - 5))
                    cv2.putText(debug, stats_text(stats), below, cv2.FONT_HERSHEY_SIMPLEX,
                                0.8, (255, 0, 255), 2)
            if has_beads or empty_cup or wide:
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

    def meters(self, u, v, diameter_px, z, intrinsics, width, height, pose):
        """Return how wide a circle diameter_px across at (u, v) is, in meters, at height z.

        inf if the camera is not above that height.
        """
        along_axis = axis_distance(u, v, intrinsics, width, height, z, pose)
        if along_axis is None:
            return math.inf
        fx = intrinsics[0] * width / intrinsics[4]  # focal length in this image's pixels
        return diameter_px * along_axis / fx

    def rim_px(self, u, v, intrinsics, width, height, pose):
        """Return how many pixels wide the inside of a cup's rim is when seen at (u, v).

        The rim is the nearest to the camera that beads can be, so no bead
        disc looks wider than this. 0 if the camera is not above the lip.
        """
        along_axis = axis_distance(u, v, intrinsics, width, height, self.top_z('cup'), pose)
        if along_axis is None:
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
