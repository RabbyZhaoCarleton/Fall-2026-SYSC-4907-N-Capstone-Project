"""Draws the objects as the robot's camera would see them, for tests without a robot.

Each object is a prism standing or lying on the floor, drawn face by face with simple
shading, then blurred, given sensor noise and compressed like the real stream. This
checks the geometry and the logic. It can't replace pictures of the real objects under
the real lights.
"""

import math

import cv2
import numpy as np

PAINT = {'red': (45, 40, 200), 'blue': (190, 90, 30), 'green': (70, 150, 40)}      # BGR


def solid(kind, size):
    """(vertices, faces) of a cube, standing cylinder or lying triangular prism, size in m."""
    if kind == 'prism':         # lying down, its triangle facing the camera
        r = size / math.sqrt(3)
        ring = [(r * math.sin(a), r * math.cos(a) + r / 2) for a in (0, 2 * math.pi / 3, 4 * math.pi / 3)]
        near = [(-size / 2, y, z) for y, z in ring]
        far = [(size / 2, y, z) for y, z in ring]
    else:
        n = 4 if kind == 'cube' else 40
        r = size / math.sqrt(2) if kind == 'cube' else size / 2
        ring = [(r * math.cos(2 * math.pi * (k + .5) / n), r * math.sin(2 * math.pi * (k + .5) / n))
                for k in range(n)]
        near = [(x, y, 0.0) for x, y in ring]
        far = [(x, y, size) for x, y in ring]
    n = len(near)
    faces = [list(range(n)), list(range(n, 2 * n))]
    faces += [[k, (k + 1) % n, (k + 1) % n + n, k + n] for k in range(n)]
    return np.array(near + far, float), faces


def render(camera, objects, background='cardboard', brightness=1.0, warmth=0.0, noise=4.0,
           seed=0, quality=80):
    """BGR image. objects: dicts with kind, color, x, y (m, base frame), yaw (rad), size (m)."""
    rng = np.random.default_rng(seed)
    w, h = camera.width, camera.height
    floor, wall = {'cardboard': ((105, 145, 175), (120, 165, 195)),
                   'paper': ((200, 205, 205), (225, 228, 228)),
                   'lab': ((120, 122, 120), (190, 195, 195))}[background]
    img = np.empty((h, w, 3), np.float32)
    img[:] = floor
    horizon = int(np.clip(camera.cy - camera.fy * math.tan(camera.pitch) + 0.10 * h, 0, h))
    img[:horizon] = wall
    texture = cv2.resize(rng.normal(0, 7, (h // 16 + 1, w // 16 + 1)).astype(np.float32), (w, h))
    img += texture[..., None]
    light = np.array([-0.45, 0.35, 0.82])
    eye = np.array([camera.x, camera.y, camera.z])

    for o in sorted(objects, key=lambda o: -math.hypot(o['x'] - camera.x, o['y'] - camera.y)):
        verts, faces = solid(o['kind'], o['size'])
        c, s = math.cos(o.get('yaw', 0.0)), math.sin(o.get('yaw', 0.0))
        verts = verts @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + (o['x'], o['y'], 0)
        px = np.array([camera.project(*v) for v in verts])
        centre = verts.mean(axis=0)
        # contact shadow
        foot = np.array([camera.project(*(centre[:2] + (v[:2] - centre[:2]) * 1.15), 0)
                         for v in verts], np.float32)
        shadow = img.copy()
        cv2.fillConvexPoly(shadow, cv2.convexHull(foot).astype(np.int32), [v * 0.6 for v in floor])
        img = cv2.addWeighted(shadow, 0.6, img, 0.4, 0)
        for f in faces:
            p = verts[f]
            normal = np.cross(p[1] - p[0], p[2] - p[0])
            normal /= np.linalg.norm(normal)
            if normal @ (p.mean(axis=0) - centre) < 0:
                normal = -normal
            if normal @ (eye - p.mean(axis=0)) <= 0:
                continue                                    # facing away
            shade = 0.55 + 0.45 * max(0.0, float(normal @ light))
            cv2.fillConvexPoly(img, np.round(px[f] * 16).astype(np.int32),
                               [v * shade for v in PAINT[o['color']]], cv2.LINE_AA, 4)

    img *= brightness * np.array([1 - warmth, 1.0, 1 + warmth], np.float32)     # warm = more red
    img = cv2.GaussianBlur(img, (3, 3), 0) + rng.normal(0, noise, img.shape)
    img = np.clip(img, 0, 255).astype(np.uint8)
    return cv2.imdecode(cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, quality])[1], 1)
