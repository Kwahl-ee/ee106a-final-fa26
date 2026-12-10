"""Score every blob in a saved image on how much like polished metal it looks.

For tuning the 'metal' shaker_mode of the vision node without the robot.

    ros2 run vision metal_check scene.png --empty empty_table.png
    ros2 run vision metal_check scene.png

With --empty, the things are the pixels that differ from an image of the empty
table, taken from the same place in the same light (the camera must not have
moved). Without it, they are the pixels that are not the color of the table
(the 'things' HSV range the vision node uses).

Prints one line per blob with its features and what it would be taken for,
best score first, and saves the image with them drawn on as <scene>_metal.png.
The shaker should win by a clear margin: if it does not, change METAL_WEIGHTS
in detection.py. Either image can be a picture file or a snapshot (.npz) saved
by the vision node's /vision/save_snapshot service.
"""
import argparse
import os

import cv2
import numpy as np
import yaml

from vision.detection import (DEFAULT_THINGS_RANGE, LID_LABEL, SHAKER_LABEL, THINGS_LABEL,
                              clean_mask, describe_metal, differs_from, filled_blobs,
                              metal_features, opening, raw_mask)


def check(bgr, background=None, things_range=None, min_area=500, threshold=30,
          dark_v=70, dark_share=0.3):
    """Return [(label, features, dark, (u, v, diameter))] for each blob, best score first."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    if background is not None:
        mask = differs_from(bgr, background, threshold)
    else:
        mask = clean_mask(raw_mask(hsv, things_range or DEFAULT_THINGS_RANGE))
    blobs = []
    for contour, filled in filled_blobs(mask, min_area):
        features = metal_features(hsv, filled)
        if features is None:
            continue
        (u, v), radius = cv2.minEnclosingCircle(contour)
        dark, _ = opening(hsv, u, v, 2.0 * radius, dark_v)
        label = SHAKER_LABEL if dark >= dark_share else LID_LABEL
        blobs.append((label, features, dark, (float(u), float(v), 2.0 * float(radius))))
    return sorted(blobs, key=lambda blob: blob[1]['score'], reverse=True)


def read_image(path):
    """Return the BGR image in a picture file or in a vision node snapshot (.npz), or None."""
    if path.endswith('.npz'):
        with np.load(path) as snapshot:
            return snapshot['bgr'] if 'bgr' in snapshot else None
    return cv2.imread(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('scene', help='image of the table with things on it')
    parser.add_argument('--empty', help='image of the empty table from the same place')
    parser.add_argument('--ranges', help='HSV ranges file, for its "things" range')
    parser.add_argument('--min-area', type=int, default=500, help='smallest blob, in pixels')
    parser.add_argument('--min-score', type=float, default=1.0,
                        help='a blob scoring under this is called not metal')
    parser.add_argument('--threshold', type=int, default=30,
                        help='with --empty: how far a pixel must differ, 0 to 255')
    args = parser.parse_args()

    bgr = read_image(args.scene)
    if bgr is None:
        parser.error(f'cannot read {args.scene}')
    background = None
    if args.empty:
        background = read_image(args.empty)
        if background is None or background.shape != bgr.shape:
            parser.error(f'{args.empty} must be an image the same size as the scene')
    things_range = None
    if args.ranges:
        with open(args.ranges, encoding='utf-8') as f:
            things_range = (yaml.safe_load(f) or {}).get(THINGS_LABEL)

    blobs = check(bgr, background, things_range, args.min_area, args.threshold)
    if not blobs:
        print('No blobs found')
        return
    for rank, (label, features, dark, (u, v, diameter)) in enumerate(blobs, start=1):
        if features['score'] < args.min_score:
            label = 'not metal'
        print(f'{rank}. at ({u:.0f}, {v:.0f}), {diameter:.0f} px across: '
              f'{describe_metal(features, dark)} -> {label}')
        color = (0, 255, 0) if rank == 1 else (255, 0, 255)
        cv2.circle(bgr, (int(u), int(v)), int(diameter / 2), color, 2)
        cv2.putText(bgr, f'{rank}: {label} {features["score"]:.2f}',
                    (int(u - diameter / 2), int(v)), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
    if len(blobs) > 1:
        margin = blobs[0][1]['score'] - blobs[1][1]['score']
        print(f'The best scores {margin:.2f} more than the next')
    out = os.path.splitext(args.scene)[0] + '_metal.png'
    cv2.imwrite(out, bgr)
    print(f'Saved {out}')


if __name__ == '__main__':
    main()
