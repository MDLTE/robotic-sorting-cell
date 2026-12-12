#!/usr/bin/env python3
"""Compare the detected objects with random scenes of known layout.

Run it inside the container while the simulation is up. It replaces the objects
on the table:

    python3 tools/evaluate_perception.py --scenes 20
"""

import argparse
import math
import random
import statistics
import time

import rclpy
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.time import Time
from sorting_cell_interfaces.msg import DetectedObjectArray
from spawn_objects import SIZE, ObjectSpawner

MATCH_DISTANCE = 0.03  # From a spawned object to its detection, in meters.
SETTLE_TIME = 1.0  # Simulated seconds for the objects to come to rest.
TIMEOUT = 20.0


class DetectionReader:
    def __init__(self, node):
        self._node = node
        self._latest = None
        node.create_subscription(DetectedObjectArray, "detected_objects", self._on_objects, 10)

    def _on_objects(self, msg):
        self._latest = msg

    def wait_for_new(self):
        """Return the first detections captured after the objects settle."""
        deadline = time.monotonic() + TIMEOUT
        ready = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.1)
            if ready is None:
                now = self._node.get_clock().now()
                if now.nanoseconds > 0:
                    ready = now + Duration(seconds=SETTLE_TIME)
                continue
            if self._latest and Time.from_msg(
                self._latest.header.stamp, clock_type=ready.clock_type
            ) >= ready:
                return self._latest.objects
        raise SystemExit("No detections received, is perception_node running?")


def square_angle(a, b):
    """Smallest angle between two squares, in degrees."""
    return math.degrees(abs(math.remainder(a - b, math.pi / 2)))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--scenes", type=int, default=20)
    parser.add_argument("--count", type=int, default=8, help="objects per scene (default: 8)")
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node(
        "evaluate_perception", parameter_overrides=[Parameter("use_sim_time", value=True)]
    )
    spawner = ObjectSpawner(node)
    reader = DetectionReader(node)
    rng = random.Random(args.seed)

    total = missed = extra = wrong_color = wrong_shape = 0
    position_errors, height_errors, yaw_errors = [], [], []
    for scene in range(args.scenes):
        spawner.clear()
        expected = spawner.spawn(args.count, rng)
        detected = list(reader.wait_for_new())
        total += len(expected)
        for item in expected:
            # The robot base is right above the world origin, so x and y match.
            def distance(found, item=item):
                return math.hypot(
                    found.pose.position.x - item["x"], found.pose.position.y - item["y"]
                )

            match = min(detected, key=distance, default=None)
            if match is None or distance(match) > MATCH_DISTANCE:
                missed += 1
                print(f"scene {scene}: missed {item['name']} at {item['x']:.3f}, {item['y']:.3f}")
                continue
            detected.remove(match)
            position_errors.append(1000 * distance(match))
            # The table surface is at z = 0 in the robot frame.
            height_errors.append(1000 * abs(match.pose.position.z - SIZE / 2))
            if match.color != item["color"]:
                wrong_color += 1
                print(f"scene {scene}: {item['name']} detected as {match.color}")
            if match.shape != item["shape"]:
                wrong_shape += 1
                print(f"scene {scene}: {item['name']} detected as {match.shape}")
            elif item["shape"] == "cube":
                q = match.pose.orientation
                yaw_errors.append(square_angle(2 * math.atan2(q.z, q.w), item["yaw"]))
        extra += len(detected)

    print(f"objects: {total}, missed: {missed}, extra: {extra}")
    print(f"wrong color: {wrong_color}, wrong shape: {wrong_shape}")
    for name, errors, unit in (
        ("position", position_errors, "mm"),
        ("height", height_errors, "mm"),
        ("cube yaw", yaw_errors, "deg"),
    ):
        if errors:
            mean, worst = statistics.mean(errors), max(errors)
            print(f"{name} error: mean {mean:.2f} {unit}, max {worst:.2f} {unit}")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
