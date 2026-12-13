#!/usr/bin/env python3
"""Record a video of the robot sorting a random scene.

It adds a camera to the simulation, so it works without opening any window. Run
it inside the container while the simulation is up:

    python3 tools/record_demo.py --count 6 --seed 1 --output demo.mp4
"""

import argparse
import math
import random
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import QoSProfile
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from sensor_msgs.msg import Image
from spawn_objects import WORLD, ObjectSpawner, call

CAMERA = "demo_camera"
TOPIC = "/demo_camera/image"
FPS = 30
WIDTH, HEIGHT = 1280, 720

CAMERA_SDF = f"""<?xml version="1.0"?>
<sdf version="1.10">
  <model name="{CAMERA}">
    <static>true</static>
    <link name="link">
      <sensor name="camera" type="camera">
        <topic>{TOPIC}</topic>
        <update_rate>{FPS}</update_rate>
        <camera>
          <horizontal_fov>0.8</horizontal_fov>
          <image><width>{WIDTH}</width><height>{HEIGHT}</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>20</far></clip>
        </camera>
      </sensor>
    </link>
  </model>
</sdf>"""


class Recorder:
    """Writes the camera images to a video that plays in simulated time."""

    def __init__(self, node, path):
        self._writer = cv2.VideoWriter(
            path, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (WIDTH, HEIGHT)
        )
        if not self._writer.isOpened():
            sys.exit(f"Could not write {path}")
        self._start = None
        self.frames = 0
        node.create_subscription(Image, TOPIC, self._on_image, QoSProfile(depth=30))

    def _on_image(self, message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if self._start is None:
            self._start = stamp
        image = np.frombuffer(message.data, np.uint8).reshape(HEIGHT, WIDTH, 3)
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        # Repeat the image if some were lost, to keep the speed of the video.
        while self.frames <= round((stamp - self._start) * FPS):
            self._writer.write(image)
            self.frames += 1

    def close(self):
        self._writer.release()


def spin_for(node, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)


def add_camera(node, position, target):
    """Place the camera at a position, looking at a target."""
    dx, dy, dz = (t - p for t, p in zip(target, position))
    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, math.hypot(dx, dy))

    request = SpawnEntity.Request()
    factory = request.entity_factory
    factory.name = CAMERA
    factory.sdf = CAMERA_SDF
    pose = factory.pose
    pose.position.x, pose.position.y, pose.position.z = position
    pose.orientation.x = -math.sin(pitch / 2) * math.sin(yaw / 2)
    pose.orientation.y = math.sin(pitch / 2) * math.cos(yaw / 2)
    pose.orientation.z = math.cos(pitch / 2) * math.sin(yaw / 2)
    pose.orientation.w = math.cos(pitch / 2) * math.cos(yaw / 2)
    if not call(node, node.create_client(SpawnEntity, f"/world/{WORLD}/create"), request):
        sys.exit("Could not add the camera")


def remove_camera(node):
    request = DeleteEntity.Request()
    request.entity.name = CAMERA
    request.entity.type = Entity.MODEL
    call(node, node.create_client(DeleteEntity, f"/world/{WORLD}/remove"), request)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--output", required=True, help="video file to write (.mp4)")
    parser.add_argument("--count", type=int, default=6, help="number of objects (default: 6)")
    parser.add_argument("--seed", type=int, help="repeat the same layout with the same seed")
    parser.add_argument("--camera", type=float, nargs=3, default=(1.6, 1.9, 1.8))
    parser.add_argument("--target", type=float, nargs=3, default=(0.4, 0.0, 0.95))
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node("record_demo")
    spawner = ObjectSpawner(node)
    spawner.clear()
    spawner.spawn(args.count, random.Random(args.seed))

    add_camera(node, tuple(args.camera), tuple(args.target))
    bridge = subprocess.Popen(
        [
            "/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge",
            f"{TOPIC}@sensor_msgs/msg/Image[gz.msgs.Image",
        ]
    )
    recorder = Recorder(node, args.output)
    try:
        deadline = time.monotonic() + 15.0
        while not recorder.frames:
            if time.monotonic() > deadline:
                sys.exit("No images received from the camera")
            rclpy.spin_once(node, timeout_sec=0.1)

        task = subprocess.Popen(["ros2", "launch", "sorting_cell_bringup", "sort.launch.py"])
        while task.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.05)
        spin_for(node, 1.0)
    finally:
        recorder.close()
        bridge.terminate()
        bridge.wait()
        remove_camera(node)
    print(f"{args.output}: {recorder.frames / FPS:.1f} s")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
