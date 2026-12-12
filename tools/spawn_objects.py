#!/usr/bin/env python3
"""Place random colored cubes and cylinders on the table of the sorting cell.

Objects from a previous run are removed first. Run it inside the container while
the simulation is up:

    python3 tools/spawn_objects.py --count 8 --seed 1
"""

import argparse
import math
import random
import subprocess
import sys

import rclpy
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity

WORLD = "sorting_cell"
PREFIX = "object_"

# Pick area on the table, in meters in the world frame. It keeps clear of the bins.
X_RANGE = (0.36, 0.68)
Y_RANGE = (-0.26, 0.26)
TABLE_HEIGHT = 0.70

SIZE = 0.04  # Cube side, cylinder diameter and height.
MASS = 0.05
MIN_DISTANCE = 0.08  # Between object centers.

COLORS = {
    "red": (0.8, 0.05, 0.05),
    "green": (0.05, 0.6, 0.1),
    "blue": (0.05, 0.15, 0.8),
    "yellow": (0.9, 0.8, 0.05),
}
SHAPES = {
    "cube": f"<box><size>{SIZE} {SIZE} {SIZE}</size></box>",
    "cylinder": f"<cylinder><radius>{SIZE / 2}</radius><length>{SIZE}</length></cylinder>",
}


def object_sdf(shape, color):
    geometry = f"<geometry>{SHAPES[shape]}</geometry>"
    rgba = " ".join(str(c) for c in COLORS[color]) + " 1"
    # Close enough for both shapes at this size.
    inertia = MASS * SIZE**2 / 6
    return f"""<?xml version="1.0"?>
<sdf version="1.10">
  <model name="object">
    <link name="link">
      <inertial>
        <mass>{MASS}</mass>
        <inertia><ixx>{inertia}</ixx><iyy>{inertia}</iyy><izz>{inertia}</izz></inertia>
      </inertial>
      <collision name="collision">{geometry}</collision>
      <visual name="visual">
        {geometry}
        <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""


def random_positions(count, rng):
    """Return positions at least MIN_DISTANCE apart."""
    positions = []
    for _ in range(1000 * count):
        if len(positions) == count:
            break
        candidate = (rng.uniform(*X_RANGE), rng.uniform(*Y_RANGE))
        if all(math.dist(candidate, p) >= MIN_DISTANCE for p in positions):
            positions.append(candidate)
    if len(positions) < count:
        sys.exit(f"Could not fit {count} objects on the table, try fewer.")
    return positions


def existing_objects():
    output = subprocess.run(
        ["gz", "model", "--list"], capture_output=True, text=True, check=True, timeout=15
    ).stdout
    names = (line.strip().removeprefix("- ") for line in output.splitlines())
    return [name for name in names if name.startswith(PREFIX)]


def call(node, client, request):
    if not client.wait_for_service(timeout_sec=10.0):
        sys.exit(f"Service {client.srv_name} not available, is the simulation running?")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    return future.done() and future.result().success


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--count", type=int, default=6, help="number of objects (default: 6)")
    parser.add_argument("--seed", type=int, help="repeat the same layout with the same seed")
    parser.add_argument("--clear", action="store_true", help="only remove the objects")
    args = parser.parse_args()

    rng = random.Random(args.seed)
    positions = [] if args.clear else random_positions(args.count, rng)

    rclpy.init()
    node = rclpy.create_node("spawn_objects")
    create = node.create_client(SpawnEntity, f"/world/{WORLD}/create")
    remove = node.create_client(DeleteEntity, f"/world/{WORLD}/remove")

    for name in existing_objects():
        request = DeleteEntity.Request()
        request.entity.name = name
        request.entity.type = Entity.MODEL
        if not call(node, remove, request):
            sys.exit(f"Could not remove {name}")

    for i, (x, y) in enumerate(positions):
        shape = rng.choice(list(SHAPES))
        color = rng.choice(list(COLORS))
        yaw = rng.uniform(-math.pi, math.pi)

        request = SpawnEntity.Request()
        factory = request.entity_factory
        factory.name = f"{PREFIX}{i}_{color}_{shape}"
        factory.sdf = object_sdf(shape, color)
        factory.pose.position.x = x
        factory.pose.position.y = y
        factory.pose.position.z = TABLE_HEIGHT + SIZE / 2 + 0.002
        factory.pose.orientation.z = math.sin(yaw / 2)
        factory.pose.orientation.w = math.cos(yaw / 2)
        if not call(node, create, request):
            sys.exit(f"Could not create {factory.name}")
        print(f"{factory.name:28} x={x:.3f} y={y:+.3f} yaw={math.degrees(yaw):+.0f}")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
