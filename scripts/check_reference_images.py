#!/usr/bin/env python3
"""Run the vision node's detector on still photos, without ROS or a robot.

    python3 scripts/check_reference_images.py                  # every photo in reference_images/
    python3 scripts/check_reference_images.py a.jpeg --mode metal --out /tmp/check

Each photo is taken to be from a camera looking straight down from --height
meters above the table, with a field of view of --fov degrees across its long
side. Positions and bead heights are only as right as that guess. For every
photo it prints what was found and writes the debug image (the table's
outline in green, the things mask in magenta, each thing's circle and label)
to --out. Needs numpy, opencv-python and pyyaml.

The photos in reference_images/ are from an iPhone, which sees the beads far
darker than the RealSense the hand-tuned ranges were made with. By default
each photo is first brought to how the RealSense would see it (see
like_realsense) and the hand-tuned ranges are used, with only the green hue
widened by reference_images/phone_hsv_ranges.yaml. Pass --gamma 1 to leave
the photos as they are, and --ranges '' for the hand-tuned ranges alone.

A .npz from the vision node's /vision/save_snapshot is run as the node saw
it: the RealSense image and depth, the camera's real intrinsics and pose, the
table box, and the hand-tuned ranges, with no brightness curve:

    python3 scripts/check_reference_images.py /tmp/vision_snapshot_*.npz --mode metal
"""
import argparse
import glob
import math
import os
import sys

import cv2
import numpy as np
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'vision'))
from vision.detection import DEFAULT_RANGES, Detector  # noqa: E402

TABLE_Z = 0.0  # the photos have no robot: the table is the plane z = 0

# iPhone to RealSense, estimated from the hand-tuned bead ranges: each color's
# v_min against the 10th percentile of V of those beads in the photos.
#            hand-tuned v_min   phone V, 10th pct   gamma
#   red      106                41                  0.48
#   green     29                 7                  0.60
#   blue      63                28                  0.63
# A gamma (V_rs = 255 (V_phone / 255) ^ gamma) fits these far better than a
# gain (2.6, 4.1, 2.3). S agrees to about 10% for green and blue (red's s_min
# of 113 against 170 in the photos is a loose floor), so S is kept. Hue is
# kept: red and blue beads are inside the hand-tuned hue ranges as they are,
# and green (H 86-101 in the photos, against the range's top of 90) cannot be
# fixed by one shift without pushing red out of its range.
PHONE_GAMMA = 0.57


def like_realsense(bgr, gamma):
    """Return the photo with its brightness (V) brought to what the RealSense would see."""
    if gamma == 1.0:
        return bgr
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    table = (255.0 * (np.arange(256) / 255.0) ** gamma).round().astype(np.uint8)
    hsv[..., 2] = cv2.LUT(hsv[..., 2], table)
    return cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)


def camera(width, height, fov_deg, camera_height):
    """Return (intrinsics, pose) of a camera looking straight down at the table."""
    fx = (max(width, height) / 2.0) / math.tan(math.radians(fov_deg) / 2.0)
    intrinsics = (fx, fx, width / 2.0, height / 2.0, width, height)
    # optical frame: z along the view (down), x to the right of the image, y down it
    rotation = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])
    return intrinsics, (np.array([0.0, 0.0, TABLE_Z + camera_height]), rotation)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('images', nargs='*')
    parser.add_argument('--ranges', default=os.path.join(ROOT, 'reference_images',
                                                         'phone_hsv_ranges.yaml'),
                        help="yaml of HSV ranges laid over the hand-tuned ones, '' for none")
    parser.add_argument('--gamma', type=float, default=PHONE_GAMMA,
                        help='brightness curve from the photos to the RealSense, 1 = none')
    parser.add_argument('--mode', default='leftover', help='shaker_mode')
    parser.add_argument('--height', type=float, default=0.55,
                        help='camera above the table, m')
    parser.add_argument('--fov', type=float, default=69.0,
                        help='field of view across the long side, degrees')
    parser.add_argument('--width', type=int, default=1280,
                        help='photos are shrunk to this many pixels across their long side')
    parser.add_argument('--out', default=os.path.join(ROOT, 'reference_images', 'checked'))
    args = parser.parse_args()

    ranges = dict(DEFAULT_RANGES)
    if args.ranges:
        with open(args.ranges, encoding='utf-8') as f:
            ranges.update(yaml.safe_load(f) or {})
    # the photos only, not the debug images of an earlier run
    images = args.images or sorted(
        path for path in glob.glob(os.path.join(ROOT, 'reference_images', '*', '*.jpeg'))
        if os.path.dirname(os.path.abspath(path)) != os.path.abspath(args.out))
    os.makedirs(args.out, exist_ok=True)
    detector = Detector(ranges, table_z=TABLE_Z, shaker_mode=args.mode)
    realsense = Detector(dict(DEFAULT_RANGES), table_z=TABLE_Z, shaker_mode=args.mode)

    for path in images:
        depth = None
        if path.endswith('.npz'):
            # a snapshot from the vision node: everything as the node had it
            snap = np.load(path)
            bgr, use = snap['bgr'], realsense
            depth = snap['depth'] if snap['depth'].size else None
            intrinsics = tuple(float(v) for v in snap['intrinsics'])
            pose = (snap['origin'], snap['rotation'])
            use.table_box = tuple(snap['table_box']) if snap['table_box'].size else None
        else:
            bgr, use = cv2.imread(path), detector
            if bgr is None:
                print(f'{path}: cannot read it')
                continue
            scale = args.width / max(bgr.shape[:2])
            bgr = cv2.resize(bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            bgr = like_realsense(bgr, args.gamma)
            intrinsics, pose = camera(bgr.shape[1], bgr.shape[0], args.fov, args.height)
        debug = bgr.copy()
        found = use.detect(bgr, intrinsics, pose, debug=debug, depth=depth)
        name = os.path.splitext(os.path.basename(path))[0] + '.jpeg'
        print(f'{name}: {len(found)} found'
              + ('' if use.table is not None else ', no table outline'))
        for label, x, y, area, bead_height, u, v in found:
            deep = '' if math.isnan(bead_height) else f', beads {bead_height * 100:.1f} cm deep'
            print(f'  {label:7s} at pixel ({u:.0f}, {v:.0f}), ({x:.3f}, {y:.3f}) m{deep}')
        cv2.imwrite(os.path.join(args.out, name), debug)


if __name__ == '__main__':
    main()
