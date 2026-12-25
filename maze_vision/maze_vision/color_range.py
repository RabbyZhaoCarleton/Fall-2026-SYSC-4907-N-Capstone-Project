"""color_range: find a colour's HSV limits from pictures, for config/objects.yaml.

    ros2 run maze_vision color_range pic1.jpg pic2.jpg --box 300 200 40 40

The box (x y width height, pixels) must lie completely on the object, in every picture.
Take the pictures in the test area, with the brightest and darkest light you expect.
"""

import argparse
import sys

import cv2
import numpy as np


def hsv_range(pixels, hue_margin=6, low_percentile=2):
    """[(low, high)] covering the pixels (N x 3, HSV). Two ranges if the hue wraps around."""
    hue = pixels[:, 0].astype(int)
    # Hue is an angle: measure it from its average direction, so red (0 and 179) stays together.
    angle = hue * np.pi / 90
    centre = np.degrees(np.arctan2(np.sin(angle).mean(), np.cos(angle).mean())) / 2
    offset = (hue - centre + 90) % 180 - 90
    lo, hi = np.percentile(offset, [low_percentile, 100 - low_percentile])
    lo, hi = int(np.floor(centre + lo - hue_margin)), int(np.ceil(centre + hi + hue_margin))
    # Saturation and value: only a lower limit, with room for darker spots.
    s, v = (int(max(20, np.percentile(pixels[:, k], low_percentile) * 0.75)) for k in (1, 2))
    if lo < 0:
        spans = [(0, hi), (lo + 180, 180)]
    elif hi > 180:
        spans = [(0, hi - 180), (lo, 180)]
    else:
        spans = [(lo, hi)]
    return [([a, s, v], [b, 255, 255]) for a, b in spans]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('images', nargs='+')
    ap.add_argument('--box', nargs=4, type=int, metavar=('X', 'Y', 'W', 'H'), required=True)
    a = ap.parse_args()
    x, y, w, h = a.box
    pixels = []
    for path in a.images:
        image = cv2.imread(path)
        if image is None:
            sys.exit(f'Cannot read {path}')
        part = cv2.cvtColor(cv2.GaussianBlur(image, (3, 3), 0), cv2.COLOR_BGR2HSV)[y:y+h, x:x+w]
        if part.size == 0:
            sys.exit(f'The box is outside {path}')
        pixels.append(part.reshape(-1, 3))
    print('Put this under colors: in objects.yaml')
    for low, high in hsv_range(np.concatenate(pixels)):
        print(f'    - {{low: {low}, high: {high}}}')


if __name__ == '__main__':
    main()
