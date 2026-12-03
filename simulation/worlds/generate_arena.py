#!/usr/bin/env python3
"""
Arena generator for the GPS-denied swarm (simulation/worlds/generate_arena.py)

Writes feature-rich textures to simulation/models/arena_textures/materials/textures/ and rebuilds
the static obstacle block of simulation/worlds/simple_world.sdf (between the
"Arena walls and obstacles" and "Take-off / landing pads" comments).

Why textures: visual odometry / VSLAM (RTAB-Map, Isaac ROS) tracks image features, and flat
single-colour walls give it nothing to track. Every wall segment, pillar and the floor get a
high-contrast, non-repeating texture (several variants, so no two segments look identical).

Walls are split into ~4 m segments so a texture maps onto a near-square face instead of being
stretched along a 24 m wall. Geometry (arena 24 m x 20 m, 3 m tall obstacles) is unchanged, so the
coverage bounds, RViz parser and overlay keep working.

Usage:  python3 simulation/worlds/generate_arena.py      (needs numpy + Pillow; output is committed)
"""

import math
import os
import re

import numpy as np
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
TEX_DIR = os.path.join(HERE, '..', 'models', 'arena_textures', 'materials', 'textures')
WORLD = os.path.join(HERE, 'simple_world.sdf')
URI = 'model://arena_textures/materials/textures'
H = 3.0  # obstacle height (m)


# ------------------------------------------------------------------ textures
def value_noise(rng, w, h, octaves=5):
    """Multi-octave value noise in [0, 1]."""
    out = np.zeros((h, w))
    amp, total = 1.0, 0.0
    for o in range(octaves):
        cells = 4 * 2 ** o
        grid = rng.random((cells + 1, cells + 1))
        ys = np.linspace(0, cells, h, endpoint=False)
        xs = np.linspace(0, cells, w, endpoint=False)
        y0, x0 = ys.astype(int), xs.astype(int)
        fy, fx = (ys - y0)[:, None], (xs - x0)[None, :]
        fy, fx = fy * fy * (3 - 2 * fy), fx * fx * (3 - 2 * fx)
        a = grid[y0][:, x0]
        b = grid[y0][:, x0 + 1]
        c = grid[y0 + 1][:, x0]
        d = grid[y0 + 1][:, x0 + 1]
        out += amp * (a * (1 - fx) * (1 - fy) + b * fx * (1 - fy) + c * (1 - fx) * fy + d * fx * fy)
        total += amp
        amp *= 0.5
    return out / total


def concrete(rng, w, h, tint):
    n = value_noise(rng, w, h)
    base = np.stack([n * 70 + 120 + t for t in tint], axis=-1)
    speck = rng.random((h, w)) < 0.01
    base[speck] -= 70
    return Image.fromarray(np.clip(base, 0, 255).astype(np.uint8))


def wall_texture(seed):
    rng = np.random.default_rng(seed)
    w, h = 512, 384
    img = concrete(rng, w, h, tint=rng.integers(-15, 15, 3))
    d = ImageDraw.Draw(img)
    # brick courses on the lower third
    for row in range(0, h // 3, 24):
        off = 0 if (row // 24) % 2 == 0 else 32
        for col in range(-64, w, 64):
            shade = int(rng.integers(90, 160))
            d.rectangle([col + off, h - row - 22, col + off + 60, h - row - 2],
                        fill=(shade, int(shade * 0.55), int(shade * 0.4)), outline=(60, 60, 60))
    # posters / signs / pipes: high-contrast corners for feature trackers
    for _ in range(int(rng.integers(4, 8))):
        x0, y0 = int(rng.integers(0, w - 90)), int(rng.integers(10, h // 2))
        x1, y1 = x0 + int(rng.integers(40, 120)), y0 + int(rng.integers(30, 100))
        col = tuple(int(c) for c in rng.integers(0, 255, 3))
        d.rectangle([x0, y0, x1, y1], fill=col, outline=(15, 15, 15), width=3)
        for _ in range(int(rng.integers(2, 6))):
            cx, cy = int(rng.integers(x0, x1)), int(rng.integers(y0, y1))
            r = int(rng.integers(4, 14))
            d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=tuple(255 - c for c in col))
    for _ in range(int(rng.integers(1, 3))):
        y = int(rng.integers(20, h - 40))
        d.rectangle([0, y, w, y + 10], fill=(70, 75, 85), outline=(30, 30, 30))
        for x in range(int(rng.integers(0, 60)), w, int(rng.integers(60, 120))):
            d.rectangle([x, y - 4, x + 10, y + 14], fill=(40, 40, 45))
    return img


def pillar_texture(seed):
    rng = np.random.default_rng(seed)
    w, h = 256, 512
    img = concrete(rng, w, h, tint=(10, -5, -15))
    d = ImageDraw.Draw(img)
    # hazard stripes at the bottom, a number plate and scuffs
    for i in range(-h, w, 28):
        d.polygon([(i, h - 60), (i + 14, h - 60), (i + 74, h), (i + 60, h)], fill=(240, 190, 20))
    d.rectangle([0, h - 64, w, h - 60], fill=(20, 20, 20))
    d.rectangle([60, 140, 196, 230], fill=(250, 250, 250), outline=(10, 10, 10), width=4)
    for k in range(int(rng.integers(3, 6))):
        x = 80 + k * 24
        d.rectangle([x, 160, x + 14, 210], fill=tuple(int(c) for c in rng.integers(0, 120, 3)))
    for _ in range(40):
        x, y = int(rng.integers(0, w)), int(rng.integers(0, h - 70))
        d.line([x, y, x + int(rng.integers(-20, 20)), y + int(rng.integers(-20, 20))],
               fill=(60, 60, 60), width=2)
    return img


def floor_texture(seed):
    rng = np.random.default_rng(seed)
    size = 1024
    n = value_noise(rng, size, size, octaves=6)
    base = np.stack([n * 50 + 150, n * 50 + 150, n * 50 + 145], axis=-1)
    img = Image.fromarray(np.clip(base, 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(img)
    tile = size // 24  # ~1 m tiles over the 24 m floor
    for i in range(0, size, tile):
        d.line([i, 0, i, size], fill=(95, 95, 95), width=2)
        d.line([0, i, size, i], fill=(95, 95, 95), width=2)
    for _ in range(900):
        x, y = int(rng.integers(0, size)), int(rng.integers(0, size))
        r = int(rng.integers(1, 4))
        g = int(rng.integers(40, 230))
        d.ellipse([x - r, y - r, x + r, y + r], fill=(g, g, g))
    for _ in range(30):  # floor markings
        x, y = int(rng.integers(0, size - 80)), int(rng.integers(0, size - 80))
        col = [(220, 200, 30), (30, 120, 220), (230, 230, 230)][int(rng.integers(0, 3))]
        if rng.random() < 0.5:
            d.rectangle([x, y, x + int(rng.integers(30, 80)), y + 6], fill=col)
        else:
            d.rectangle([x, y, x + 6, y + int(rng.integers(30, 80))], fill=col)
    return img


# ------------------------------------------------------------------ world geometry
def model(name, x, y, sx, sy, texture, diffuse, yaw=0.0, z=H / 2.0, sz=H):
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material>
            <ambient>{diffuse}</ambient>
            <diffuse>{diffuse}</diffuse>
            <pbr><metal>
              <albedo_map>{URI}/{texture}</albedo_map>
              <metalness>0.0</metalness>
              <roughness>0.9</roughness>
            </metal></pbr>
          </material>
        </visual>
      </link>
    </model>
"""


def segmented_wall(prefix, x0, y0, x1, y1, thickness, seg_len, tex_counter):
    length = math.hypot(x1 - x0, y1 - y0)
    n = max(1, round(length / seg_len))
    yaw = math.atan2(y1 - y0, x1 - x0)
    out = []
    for i in range(n):
        t = (i + 0.5) / n
        cx, cy = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
        tex = f'wall_{next(tex_counter) % N_WALL}.png'
        out.append(model(f'{prefix}_{i}', cx, cy, length / n, thickness, tex, '0.85 0.85 0.85 1', yaw=yaw))
    return out


N_WALL, N_PILLAR = 8, 3


def main():
    os.makedirs(TEX_DIR, exist_ok=True)
    for i in range(N_WALL):
        wall_texture(100 + i).save(os.path.join(TEX_DIR, f'wall_{i}.png'), optimize=True)
    for i in range(N_PILLAR):
        pillar_texture(200 + i).save(os.path.join(TEX_DIR, f'pillar_{i}.png'), optimize=True)
    floor_texture(300).save(os.path.join(TEX_DIR, 'floor.png'), optimize=True)

    import itertools
    counter = itertools.count()
    parts = []
    # floor slab covering the arena (2 cm), so the floor texture is mapped at ~1 m tiles
    parts.append(model('arena_floor', 0.0, 1.0, 24.0, 20.0, 'floor.png', '1 1 1 1', z=0.01, sz=0.02))
    # outer walls (x: -12..12, y: -9..11), split into ~4 m segments
    parts += segmented_wall('wall_south', -12.1, -9.0, 12.1, -9.0, 0.2, 4.0, counter)
    parts += segmented_wall('wall_north', 12.1, 11.0, -12.1, 11.0, 0.2, 4.0, counter)
    parts += segmented_wall('wall_west', -12.0, 11.0, -12.0, -9.0, 0.2, 4.0, counter)
    parts += segmented_wall('wall_east', 12.0, -9.0, 12.0, 11.0, 0.2, 4.0, counter)
    # interior partitions
    parts += segmented_wall('partition_west', -12.0, -1.0, -8.0, -1.0, 0.2, 4.0, counter)
    parts += segmented_wall('partition_east', 8.0, -1.0, 12.0, -1.0, 0.2, 4.0, counter)
    # obstacles and pillars
    obstacles = [('obstacle_1', 3.0, 3.0, 1.0, 1.0), ('obstacle_2', -3.0, 3.0, 1.0, 1.0),
                 ('obstacle_3', 3.0, -3.0, 1.0, 1.0), ('obstacle_4', -3.0, -3.0, 1.0, 1.0),
                 ('pillar_1', -6.0, 2.0, 1.6, 1.6), ('pillar_2', 6.0, 2.0, 1.6, 1.6),
                 ('pillar_3', -6.0, 8.0, 1.6, 1.6), ('pillar_4', 6.0, 8.0, 1.6, 1.6),
                 ('central_block', 0.0, 6.0, 2.4, 1.2)]
    for i, (name, x, y, sx, sy) in enumerate(obstacles):
        diffuse = '0.95 0.8 0.8 1' if name.startswith('obstacle') else '0.9 0.9 0.95 1'
        parts.append(model(name, x, y, sx, sy, f'pillar_{i % N_PILLAR}.png', diffuse))

    s = open(WORLD, encoding='utf-8').read()
    start = s.index('    <!-- ===================== Arena walls and obstacles ===================== -->')
    end = s.index('    <!-- ===================== Take-off / landing pads ===================== -->')
    block = ('    <!-- ===================== Arena walls and obstacles ===================== -->\n'
             '    <!-- Generated by simulation/worlds/generate_arena.py: edit that script, not this block -->\n'
             + ''.join(parts) + '\n')
    s = s[:start] + block + s[end:]
    # landing pads sit on the 2 cm floor slab
    s = re.sub(r'(<model name="pad_drone_\d">\s*<static>true</static>\s*<pose>[-0-9.]+ [-0-9.]+ )0\.005', r'\g<1>0.025', s)
    open(WORLD, 'w', encoding='utf-8', newline='\n').write(s)
    print(f'wrote {len(parts)} static models and {N_WALL + N_PILLAR + 1} textures')


if __name__ == '__main__':
    main()
