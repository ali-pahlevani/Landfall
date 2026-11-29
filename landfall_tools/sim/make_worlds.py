#!/usr/bin/env python3
# Copyright 2026 Ali Pahlevani
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Generates the two simulation worlds where the LiDAR alone can't tell places apart (docs/PLAN.md
§15, 1.1).

- corridor: a corridor 48 m long and 2.4 m wide with identical door niches every 4 m on both
  sides. Away from its ends, the scan fits every 4 m along it, and turned 180 degrees, alike.
- twin_hall: a hall of 20 x 12 m whose walls, pillars and shelves look the same turned 180 degrees
  about its centre. The scan fits a pose and its mirror image alike.

Every wall and obstacle carries a texture of its own, drawn here (random shapes and lettering, no
third-party assets), so that a camera tells apart what the LiDAR can't; the doors all look alike.

Writes, under landfall_bringup/sim (--out): worlds/<name>.sdf (xacro, as the depot's variants;
textures by absolute path through $(find landfall_bringup)), worlds/textures/<name>/*.jpg and
maps/<name>.yaml and .pgm, the occupancy map of the same boxes. The map frame is Gazebo's world
frame. Deterministic: the same files on every run.

    python3 landfall_tools/sim/make_worlds.py [--out landfall_bringup/sim]
"""

import argparse
import math
from pathlib import Path

import cv2
import numpy as np

WALL_HEIGHT = 2.5
RESOLUTION = 0.05  # m per map cell
TEXTURE_SIZE = 384  # px
JPEG_QUALITY = 82


class Box:
    """An axis-aligned box on the floor: centre (x, y), size (sx, sy), its texture or colour."""

    def __init__(self, name, x, y, sx, sy, texture=None, height=WALL_HEIGHT, color=None):
        self.name = name
        self.x, self.y, self.sx, self.sy = x, y, sx, sy
        self.texture = texture
        self.height = height
        self.color = color or (0.7, 0.7, 0.7)


def poster(seed, label):
    """A texture of its own: random shapes and lettering on a light background, and a label."""
    rng = np.random.default_rng(seed)
    size = TEXTURE_SIZE
    base = rng.integers(150, 235, 3)
    image = np.empty((size, size, 3), np.uint8)
    image[:] = base
    for _ in range(int(rng.integers(26, 38))):
        color = tuple(int(c) for c in rng.integers(0, 255, 3))
        kind = rng.integers(0, 5)
        x0, y0 = (int(v) for v in rng.integers(0, size, 2))
        if kind == 0:
            x1, y1 = (int(v) for v in rng.integers(0, size, 2))
            cv2.rectangle(image, (x0, y0), (x1, y1), color, -1)
        elif kind == 1:
            cv2.circle(image, (x0, y0), int(rng.integers(8, 50)), color, -1)
        elif kind == 2:
            points = rng.integers(0, size, (3, 2)).astype(np.int32)
            cv2.fillPoly(image, [points], color)
        elif kind == 3:
            x1, y1 = (int(v) for v in rng.integers(0, size, 2))
            cv2.line(image, (x0, y0), (x1, y1), color, int(rng.integers(3, 12)))
        else:
            letters = "ABCDEFGHJKLMNPRSTUVWXYZ0123456789"
            text = "".join(letters[int(i)] for i in rng.integers(0, len(letters), 4))
            cv2.putText(image, text, (x0 % (size - 120), 30 + y0 % (size - 40)),
                        cv2.FONT_HERSHEY_SIMPLEX, float(rng.uniform(0.8, 1.6)), color, 3)
    cv2.rectangle(image, (8, 8), (150, 62), (255, 255, 255), -1)
    cv2.putText(image, label, (16, 52), cv2.FONT_HERSHEY_DUPLEX, 1.4, (20, 20, 20), 3)
    return image


def door():
    """The door of every niche: one design, as doors along a corridor are."""
    size = TEXTURE_SIZE
    image = np.full((size, size, 3), (150, 120, 95), np.uint8)
    cv2.rectangle(image, (40, 20), (size - 40, size - 1), (95, 70, 50), 14)
    for top in (60, 210):
        cv2.rectangle(image, (80, top), (size - 80, top + 120), (120, 92, 70), 6)
    cv2.circle(image, (size - 80, 230), 12, (200, 200, 200), -1)
    return image


def corridor():
    """Door niches every 4 m on both sides of a 2.4 m wide corridor from x -24 to 24."""
    boxes = []
    half_width = 1.2
    thickness = 0.2
    niche_width, niche_depth = 1.0, 0.3
    centres = [-22.0 + 4.0 * i for i in range(12)]
    count = 0
    for side, sign in (("n", 1.0), ("s", -1.0)):
        y_wall = sign * (half_width + thickness / 2)
        edges = [-24.0] + [e for c in centres for e in (c - niche_width / 2, c + niche_width / 2)]
        edges.append(24.0)
        for a, b in zip(edges[0::2], edges[1::2]):
            count += 1
            boxes.append(Box(f"wall_{side}{count:02d}", (a + b) / 2, y_wall, b - a, thickness,
                             texture=("poster", 100 + count, f"{side.upper()}{count:02d}")))
        for i, c in enumerate(centres):
            y_back = sign * (half_width + niche_depth + thickness / 2)
            boxes.append(Box(f"door_{side}{i:02d}", c, y_back, niche_width + 2 * thickness,
                             thickness, texture=("door",)))
            for dx in (-1.0, 1.0):
                x = c + dx * (niche_width / 2 + thickness / 2)
                boxes.append(Box(f"jamb_{side}{i:02d}_{'l' if dx < 0 else 'r'}", x,
                                 sign * (half_width + niche_depth / 2), thickness, niche_depth,
                                 color=(0.62, 0.6, 0.58)))
    end_half = half_width + niche_depth + thickness
    ends = (("end_w", -24.0 - thickness / 2, 90), ("end_e", 24.0 + thickness / 2, 91))
    for name, x, seed in ends:
        boxes.append(Box(name, x, 0.0, thickness, 2 * end_half,
                         texture=("poster", seed, name[-1].upper() + "END")))
    free = [(-24.0, -half_width, 24.0, half_width)]
    for c in centres:
        for sign in (1.0, -1.0):
            y0, y1 = sorted((sign * half_width, sign * (half_width + niche_depth)))
            free.append((c - niche_width / 2, y0, c + niche_width / 2, y1))
    return boxes, free


def twin_hall():
    """A 20 x 12 m hall whose structure is the same turned 180 degrees about its centre."""
    boxes = []
    t = 0.2
    hx, hy = 10.0, 6.0
    # The outer walls in segments (each its own texture), the same when turned by 180 degrees.
    for side, (y, along) in {"n": (hy + t / 2, "x"), "s": (-hy - t / 2, "x")}.items():
        for k, (a, b) in enumerate(((-hx - t, -4.0), (-4.0, 4.0), (4.0, hx + t))):
            boxes.append(Box(f"wall_{side}{k}", (a + b) / 2, y, b - a, t,
                             texture=("poster", 200 + 10 * (side == "n") + k,
                                      f"{side.upper()}{k}")))
    for side, x in {"e": hx + t / 2, "w": -hx - t / 2}.items():
        for k, (a, b) in enumerate(((-hy, 0.0), (0.0, hy))):
            boxes.append(Box(f"wall_{side}{k}", x, (a + b) / 2, t, b - a,
                             texture=("poster", 230 + 10 * (side == "e") + k,
                                      f"{side.upper()}{k}")))
    # Obstacles in pairs (x, y) and (-x, -y): pillars, shelves and stubs from the walls.
    pairs = [
        ("pillar_a", -6.0, 3.0, 0.5, 0.5),
        ("pillar_b", -2.0, -2.5, 0.5, 0.5),
        ("pillar_c", -7.0, -3.5, 0.6, 0.6),
        ("shelf_a", -4.0, -0.5, 2.0, 0.6),
        ("shelf_b", -1.0, 3.5, 0.6, 2.4),
        ("stub_a", -5.0, 5.0, 0.2, 2.0),
        ("stub_b", -8.5, 0.5, 3.0, 0.2),
    ]
    seed = 300
    for name, x, y, sx, sy in pairs:
        for suffix, sign in (("1", 1.0), ("2", -1.0)):
            seed += 1
            boxes.append(Box(f"{name}{suffix}", sign * x, sign * y, sx, sy,
                             texture=("poster", seed, f"{name[-1].upper()}{suffix}")))
    return boxes, [(-hx, -hy, hx, hy)]


def material(texture, color, texture_uri):
    if texture is None:
        r, g, b = color
        return (f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"
                "<specular>0.05 0.05 0.05 1</specular></material>")
    return ("<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>"
            "<specular>0.05 0.05 0.05 1</specular>"
            f"<pbr><metal><albedo_map>{texture_uri}</albedo_map><roughness>0.9</roughness>"
            "<metalness>0.0</metalness></metal></pbr></material>")


def world_sdf(name, boxes, description, texture_dir):
    models = []
    for box in boxes:
        uri = None
        if box.texture is not None:
            uri = f"$(find landfall_bringup)/sim/worlds/textures/{name}/{texture_name(box)}"
        size = f"{box.sx:.3f} {box.sy:.3f} {box.height:.3f}"
        models.append(f"""    <model name="{box.name}">
      <static>true</static>
      <pose>{box.x:.3f} {box.y:.3f} {box.height / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>{size}</size></box></geometry>
          {material(box.texture, box.color, uri)}
        </visual>
      </link>
    </model>""")
    return f"""<?xml version="1.0"?>
<!--
  {description}
  Generated by landfall_tools/sim/make_worlds.py (its textures too: Apache-2.0, no third-party
  assets); the map is sim/maps/{name}.yaml, in Gazebo's world frame. Started by
  sim/scripts/start_depot_sim.sh (WORLD=...). docs/benchmark.md.
-->
<sdf version="1.6" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:arg name="headless" default="true"/>
  <world name="{name}">
    <scene>
      <ambient>0.55 0.55 0.55 1</ambient>
      <background>0.7 0.75 0.8 1</background>
      <grid>false</grid>
    </scene>
    <physics name="1ms" type="ode">
      <max_step_size>0.003</max_step_size>
      <real_time_update_rate>1000.0</real_time_update_rate>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <xacro:unless value="$(arg headless)">
    <plugin filename="gz-sim-scene-broadcaster-system"
      name="gz::sim::systems::SceneBroadcaster"/>
  </xacro:unless>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <light type="directional" name="sun">
      <pose>0 0 10 0 0 0</pose>
      <direction>-0.4 0.25 -0.9</direction>
      <diffuse>0.75 0.75 0.72 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <cast_shadows>false</cast_shadows>
    </light>
    <model name="floor">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal>
          <size>80 40</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>80 40</size></plane>
          </geometry>
          <material><ambient>0.5 0.5 0.5 1</ambient><diffuse>0.55 0.55 0.53 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular></material>
        </visual>
      </link>
    </model>
{chr(10).join(models)}
  </world>
</sdf>
"""


def texture_name(box):
    if box.texture[0] == "door":
        return "door.jpg"
    return f"{box.name}.jpg"


def write_textures(boxes, directory):
    directory.mkdir(parents=True, exist_ok=True)
    for old in directory.glob("*.jpg"):
        old.unlink()
    written = set()
    for box in boxes:
        if box.texture is None or texture_name(box) in written:
            continue
        image = door() if box.texture[0] == "door" else poster(box.texture[1], box.texture[2])
        cv2.imwrite(str(directory / texture_name(box)), image,
                    [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        written.add(texture_name(box))
    return len(written)


def write_map(name, boxes, free, directory):
    """map_server's trinary map of the boxes: occupied, free inside the given rectangles, unknown
    elsewhere; one metre of unknown around the walls."""
    xs = [b.x - b.sx / 2 for b in boxes] + [b.x + b.sx / 2 for b in boxes]
    ys = [b.y - b.sy / 2 for b in boxes] + [b.y + b.sy / 2 for b in boxes]
    x0, y0 = math.floor(min(xs)) - 1.0, math.floor(min(ys)) - 1.0
    x1, y1 = math.ceil(max(xs)) + 1.0, math.ceil(max(ys)) + 1.0
    width = int(round((x1 - x0) / RESOLUTION))
    height = int(round((y1 - y0) / RESOLUTION))
    grid = np.full((height, width), 205, np.uint8)

    def cells(ax, ay, bx, by):
        # Cells whose centres lie inside the rectangle; row 0 is the top (largest y).
        c0 = int(math.ceil((ax - x0) / RESOLUTION - 0.5))
        c1 = int(math.floor((bx - x0) / RESOLUTION - 0.5))
        r0 = int(math.ceil((ay - y0) / RESOLUTION - 0.5))
        r1 = int(math.floor((by - y0) / RESOLUTION - 0.5))
        return slice(height - 1 - r1, height - r0), slice(c0, c1 + 1)

    for ax, ay, bx, by in free:
        grid[cells(ax, ay, bx, by)] = 254
    for b in boxes:
        grid[cells(b.x - b.sx / 2, b.y - b.sy / 2, b.x + b.sx / 2, b.y + b.sy / 2)] = 0
    directory.mkdir(parents=True, exist_ok=True)
    pgm = directory / f"{name}.pgm"
    with open(pgm, "wb") as f:
        f.write(f"P5\n{width} {height}\n255\n".encode())
        f.write(grid.tobytes())
    (directory / f"{name}.yaml").write_text(
        f"# Generated by landfall_tools/sim/make_worlds.py: the boxes of sim/worlds/{name}.sdf.\n"
        f"image: {name}.pgm\nmode: trinary\nresolution: {RESOLUTION}\n"
        f"origin: [{x0:.2f}, {y0:.2f}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.15\n")
    return width, height


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", default=str(Path(__file__).resolve().parents[2] /
                                             "landfall_bringup" / "sim"))
    args = parser.parse_args()
    out = Path(args.out)
    worlds = {
        "corridor": (corridor, "A corridor 48 m long with identical door niches every 4 m on "
                     "both sides: the LiDAR alone can't tell where along it the robot is."),
        "twin_hall": (twin_hall, "A hall of 20 x 12 m that looks the same to the LiDAR turned 180 "
                      "degrees about its centre; every surface has a texture of its own."),
    }
    for name, (make, description) in worlds.items():
        boxes, free = make()
        textures = write_textures(boxes, out / "worlds" / "textures" / name)
        (out / "worlds" / f"{name}.sdf").write_text(
            world_sdf(name, boxes, description, out / "worlds" / "textures" / name))
        width, height = write_map(name, boxes, free, out / "maps")
        print(f"{name}: {len(boxes)} boxes, {textures} textures, map {width} x {height} cells")


if __name__ == "__main__":
    main()
