#!/usr/bin/env python3
"""Measure how well the robot sorts random scenes.

Run it inside the container while the simulation is up. It replaces the objects
on the table, runs the sorting task and checks in Gazebo where each object ended:

    python3 tools/evaluate_sorting.py --scenes 50 --output results.csv
"""

import argparse
import csv
import random
import re
import statistics
import subprocess
import time

import rclpy
from rclpy.time import Time
from spawn_objects import COLORS, TABLE_HEIGHT, ObjectSpawner, object_position
from tf2_ros import Buffer, TransformException, TransformListener

BIN_HALF_SIZE = 0.10
TASK_TIMEOUT = 600.0  # Seconds for one scene.
SUMMARY = re.compile(
    r"Sorted: (?P<reported>\d+), skipped: (?P<skipped>\d+), "
    r"failed grasps: (?P<failed_grasps>\d+), time: (?P<seconds>[\d.]+) s"
)


def find_bins(node):
    """Return the x, y of each bin in the world frame."""
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    deadline = time.monotonic() + 10.0
    bins = {}
    while len(bins) < len(COLORS):
        rclpy.spin_once(node, timeout_sec=0.1)
        for color in COLORS:
            try:
                transform = buffer.lookup_transform("world", f"bin_{color}", Time())
                bins[color] = (
                    transform.transform.translation.x,
                    transform.transform.translation.y,
                )
            except TransformException as error:
                if time.monotonic() > deadline:
                    raise SystemExit(f"Could not find the bins: {error}") from error
    listener.unregister()
    return bins


def is_in_bin(item, bins):
    x, y, z = object_position(item["name"])
    bin_x, bin_y = bins[item["color"]]
    return (
        abs(x - bin_x) < BIN_HALF_SIZE and abs(y - bin_y) < BIN_HALF_SIZE and z > TABLE_HEIGHT
    )


def run_task():
    """Sort the objects on the table and return what the task reports."""
    try:
        output = subprocess.run(
            ["ros2", "launch", "sorting_cell_bringup", "sort.launch.py"],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=TASK_TIMEOUT,
        ).stdout
    except subprocess.TimeoutExpired as error:
        raise SystemExit(f"The task did not finish in {TASK_TIMEOUT:.0f} s") from error
    summary = SUMMARY.search(output)
    if not summary:
        raise SystemExit(f"The task did not report its results:\n{output[-2000:]}")
    return {
        "reported": int(summary["reported"]),
        "skipped": int(summary["skipped"]),
        "failed_grasps": int(summary["failed_grasps"]),
        "seconds": float(summary["seconds"]),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--scenes", type=int, default=10)
    parser.add_argument("--count", type=int, default=8, help="objects per scene (default: 8)")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--output", help="write the result of each scene to this CSV file")
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node("evaluate_sorting")
    bins = find_bins(node)
    spawner = ObjectSpawner(node)
    rng = random.Random(args.seed)

    rows = []
    for scene in range(args.scenes):
        spawner.clear()
        objects = spawner.spawn(args.count, rng)
        result = run_task()
        misplaced = [item["name"] for item in objects if not is_in_bin(item, bins)]
        row = {
            "scene": scene,
            "objects": len(objects),
            "in_right_bin": len(objects) - len(misplaced),
            **result,
        }
        rows.append(row)
        print(
            f"scene {scene}: {row['in_right_bin']}/{row['objects']} in the right bin, "
            f"{row['failed_grasps']} failed grasps, {row['seconds']:.1f} s"
            + (f", misplaced: {', '.join(misplaced)}" if misplaced else ""),
            flush=True,
        )
        # Written after every scene, to keep the results if a long run stops.
        if args.output:
            with open(args.output, "w", newline="") as file:
                writer = csv.DictWriter(file, fieldnames=row.keys(), lineterminator="\n")
                writer.writeheader()
                writer.writerows(rows)

    total = sum(row["objects"] for row in rows)
    correct = sum(row["in_right_bin"] for row in rows)
    failed = sum(row["failed_grasps"] for row in rows)
    complete = sum(row["in_right_bin"] == row["objects"] for row in rows)
    per_object = [row["seconds"] / row["objects"] for row in rows]
    print(f"\nobjects in the right bin: {correct}/{total} ({100 * correct / total:.1f}%)")
    print(f"scenes without errors: {complete}/{len(rows)}")
    print(f"failed grasps: {failed}")
    print(
        f"time per object: mean {statistics.mean(per_object):.1f} s, "
        f"worst scene {max(per_object):.1f} s"
    )

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
