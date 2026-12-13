#!/usr/bin/env python3
"""Place random colored cubes and cylinders on the table of the sorting cell.

Objects from a previous run are removed first. Run it inside the container while
the simulation is up:

    python3 tools/spawn_objects.py --count 8 --seed 1
"""

import argparse
import math
import random
import re
import subprocess
import sys
import time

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
    # The command sometimes times out without reporting an error. The ground
    # plane is always there, so a list without it is not valid.
    for _ in range(5):
        output = subprocess.run(
            ["gz", "model", "--list"], capture_output=True, text=True, timeout=15
        ).stdout
        names = [line.strip().removeprefix("- ") for line in output.splitlines()]
        if "ground_plane" in names:
            return [name for name in names if name.startswith(PREFIX)]
    sys.exit("Could not list the objects in Gazebo, is the simulation running?")


def object_position(name):
    """Return the current x, y, z of an object in the world frame."""
    for _ in range(5):
        output = subprocess.run(
            ["gz", "model", "-m", name, "-p"], capture_output=True, text=True, timeout=15
        ).stdout
        # The first vector is the position and the second one the orientation.
        vector = re.search(r"\[(\S+) (\S+) (\S+)\]", output)
        if vector:
            return tuple(float(value) for value in vector.groups())
    sys.exit(f"Could not read the position of {name}")


def wait_for_objects(names):
    """Wait until exactly these objects are in the simulation.

    The services only report that Gazebo queued the request. In particular, it
    drops a new object if one with the same name is still being removed.
    """
    expected = set(names)
    for _ in range(20):
        if set(existing_objects()) == expected:
            return
        time.sleep(0.1)
    sys.exit(f"Gazebo did not update the objects, expected: {sorted(expected)}")


def call(node, client, request):
    if not client.wait_for_service(timeout_sec=10.0):
        sys.exit(f"Service {client.srv_name} not available, is the simulation running?")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    return future.done() and future.result().success


class ObjectSpawner:
    """Adds and removes objects in the running simulation."""

    def __init__(self, node):
        self._node = node
        self._create = node.create_client(SpawnEntity, f"/world/{WORLD}/create")
        self._remove = node.create_client(DeleteEntity, f"/world/{WORLD}/remove")

    def clear(self):
        for name in existing_objects():
            request = DeleteEntity.Request()
            request.entity.name = name
            request.entity.type = Entity.MODEL
            if not call(self._node, self._remove, request):
                sys.exit(f"Could not remove {name}")
        wait_for_objects([])

    def spawn(self, count, rng):
        """Add random objects to an empty table and return them as dictionaries."""
        objects = []
        for i, (x, y) in enumerate(random_positions(count, rng)):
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
            if not call(self._node, self._create, request):
                sys.exit(f"Could not create {factory.name}")
            objects.append(
                {"name": factory.name, "color": color, "shape": shape, "x": x, "y": y, "yaw": yaw}
            )
        wait_for_objects(item["name"] for item in objects)
        return objects


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--count", type=int, default=6, help="number of objects (default: 6)")
    parser.add_argument("--seed", type=int, help="repeat the same layout with the same seed")
    parser.add_argument("--clear", action="store_true", help="only remove the objects")
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node("spawn_objects")
    spawner = ObjectSpawner(node)
    spawner.clear()
    if not args.clear:
        for item in spawner.spawn(args.count, random.Random(args.seed)):
            yaw = math.degrees(item["yaw"])
            print(f"{item['name']:28} x={item['x']:.3f} y={item['y']:+.3f} yaw={yaw:+.0f}")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
