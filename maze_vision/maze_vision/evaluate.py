"""evaluate: accuracy over labelled pictures (proposal 4.4, tests 1 to 3).

    ros2 run maze_vision evaluate ~/maze_images          one folder per class, plus "none"
    ros2 run maze_vision evaluate --synthetic 500        drawn pictures instead

Prints the confusion matrix and the accuracy against the 90 % target (NFR-5) and writes one
line per picture to evaluation.csv. Each picture is judged alone. On the robot, five equal
frames in a row are needed, which filters out single mistakes.
"""

import argparse
import collections
import csv
import glob
import math
import os
import random
import sys
import time

import cv2
import yaml

from .classifier import Classifier, Settings
from .geometry import Camera
from .synthetic import render

KIND = {'red_cube': ('cube', 'red'), 'blue_cylinder': ('cylinder', 'blue'),
        'green_prism': ('prism', 'green')}
LIGHT = {'normal': (1.0, 0.0), 'dim': (0.5, 0.0), 'bright': (1.35, 0.0),
         'warm': (1.0, 0.15), 'cool': (1.0, -0.15)}


def labelled_files(folder):
    for label in sorted(os.listdir(folder)):
        for path in sorted(glob.glob(os.path.join(folder, label, '*.[jp][pn]*g'))):
            yield label, os.path.relpath(path, folder), cv2.imread(path)


def synthetic(count, camera, seed=0):
    rng = random.Random(seed)
    for k in range(count):
        label = rng.choice([*KIND, 'none'])
        light = rng.choice(list(LIGHT))
        background = rng.choice(['cardboard', 'paper', 'lab'])
        scene = []
        if label != 'none':
            kind, color = KIND[label]
            x = rng.uniform(0.2, 0.6)
            yaw = rng.uniform(-0.5, 0.5) if kind == 'prism' else rng.uniform(0, 2 * math.pi)
            scene = [dict(kind=kind, color=color, x=camera.x + x, y=rng.uniform(-0.3, 0.3) * x,
                          yaw=yaw, size=rng.uniform(0.035, 0.05))]
        b, w = LIGHT[light]
        yield label, f'{light}/{background}/{k}', render(camera, scene, background, b, w, seed=k)


def evaluate(classifier, pictures):
    """[(label, name, answer, seconds)]. The answer is the largest classified object."""
    rows = []
    for label, name, image in pictures:
        if image is None:
            print(f'Cannot read {name}')
            continue
        t = time.perf_counter()
        found = [d.object_class for d in classifier.detect(image) if d.object_class]
        rows.append((label, name, found[0] if found else 'none', time.perf_counter() - t))
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder', nargs='?')
    ap.add_argument('--synthetic', type=int, metavar='N')
    ap.add_argument('--objects', help='objects.yaml to use')
    ap.add_argument('--fov', type=float, default=66.0, help='horizontal field of view, deg')
    ap.add_argument('--height', type=float, default=0.15, help='camera height, m')
    ap.add_argument('--pitch', type=float, default=25.0, help='camera tilt, deg')
    ap.add_argument('--output', default='evaluation.csv')
    a = ap.parse_args()
    if not a.folder and not a.synthetic:
        ap.error('give a folder of pictures or --synthetic N')
    if a.objects is None:
        from .classifier_node import default_objects_file
        a.objects = default_objects_file()
    with open(a.objects) as f:
        settings = Settings.from_dict(yaml.safe_load(f))
    camera = Camera.from_fov(640, 480, a.fov, z=a.height, pitch=math.radians(a.pitch))
    pictures = synthetic(a.synthetic, camera) if a.synthetic else \
        labelled_files(os.path.expanduser(a.folder))
    rows = evaluate(Classifier(settings, camera), pictures)
    if not rows:
        sys.exit('No pictures found.')

    names = [c.name for c in settings.classes] + ['none']
    table = collections.Counter((label, answer) for label, _, answer, _ in rows)
    labels = sorted({r[0] for r in rows}, key=lambda n: names.index(n) if n in names else 99)
    print('\nrows: what it was, columns: what the classifier said')
    print(' ' * 16 + ''.join(f'{n[:14]:>15}' for n in names))
    for label in labels:
        n = sum(table[label, x] for x in names)
        print(f'{label:<16}' + ''.join(f'{table[label, x]:>15}' for x in names)
              + f'{table[label, label] / n:>9.1%}')
    accuracy = sum(r[0] == r[2] for r in rows) / len(rows)
    ms = sorted(r[3] * 1000 for r in rows)
    print(f'\naccuracy {accuracy:.1%} over {len(rows)} pictures (target 90 %), '
          f'{ms[len(ms) // 2]:.1f} ms per picture')
    with open(a.output, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['expected', 'picture', 'answer', 'correct', 'ms'])
        w.writerows((l, n, r, l == r, f'{t * 1000:.1f}') for l, n, r, t in rows)
    return 0 if accuracy >= 0.9 else 1


if __name__ == '__main__':
    sys.exit(main())
