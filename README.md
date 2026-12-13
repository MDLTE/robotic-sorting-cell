# Robotic Sorting Cell

[![CI](https://github.com/MDLTE/robotic-sorting-cell/actions/workflows/ci.yml/badge.svg)](https://github.com/MDLTE/robotic-sorting-cell/actions/workflows/ci.yml)

*[Leer en español](README.es.md)*

A simulated UR5e that finds objects with an overhead depth camera, picks them up with a suction cup and puts each one in the bin of its color. If a grasp fails, it looks again and retries.

![The robot sorting six objects into four bins](docs/media/sorting.gif)

*Full run with six objects, at 3x speed.*

**Stack:** ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2, PCL, BehaviorTree.CPP and Docker. The perception, the task and the suction gripper are written in C++.

## Results

Each scene has 8 cubes and cylinders with random colors, positions and orientations. A script checks in the simulator which bin each object ended in, so the result does not depend on what the robot reports.

| Test | Scenes | In the right bin | Failed grasps | Mean time per object |
|---|---|---|---|---|
| Normal | 50 | 400 / 400 | 0 | 7.1 s |
| With 30% of the grasps failing on purpose | 10 | 80 / 80 | 25 | 9.3 s |

Perception was measured separately, on 80 scenes with 760 objects. It found all of them with the right color and shape, and the position error was 0.3 mm on average and 1.2 mm at most.

These numbers are from simulation. The camera has no noise and the objects are simple, so a real cell would do worse. The data of each scene is in [docs/results](docs/results).

## How it works

```mermaid
flowchart LR
    camera[RGB-D camera] -->|point cloud| perception[Perception node]
    perception -->|pose, color and shape| task[Task node<br>behavior tree]
    task -->|motion goals| moveit[MoveIt 2]
    moveit -->|trajectories| robot[UR5e in Gazebo]
    task -->|on / off| suction[Suction gripper plugin]
    suction -->|holding or not| task
```

### Perception

![Detected objects with their color and shape, over the point cloud](docs/media/perception.png)

The perception node crops the point cloud to the pick area, removes the table with RANSAC and groups the remaining points into objects. It measures each object from its top face: the hue gives the color, and how much of its bounding rectangle it fills tells a cube from a cylinder.

### Task

A [behavior tree](src/sorting_cell_task/trees/sort_objects.xml) decides what to do next. The robot remembers the objects it saw and goes straight from one to the next. It looks at the table again only after a failed grasp or when there are none left. After three failed attempts it skips the object and continues with the others.

![A failed grasp followed by a successful one](docs/media/retry.gif)

*The first grasp fails on purpose. The robot comes up empty, looks again and picks the object on the second attempt. 1.5x speed.*

### Suction gripper

Gazebo has no suction cup, and its detachable joint needs to know the object in advance. [This plugin](src/sorting_cell_gazebo/src/suction_gripper.cpp) attaches an object only when the cup seals against a flat face. It can also make a share of the grasps fail, to test the retries.

## Run it

You need Linux with X11, an NVIDIA GPU, [Docker](https://docs.docker.com/engine/install/) with Compose, and the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html). It was developed on Ubuntu 22.04 with an RTX 4060 Laptop.

1. Build the image and start the container. The first time downloads several GB.

   ```bash
   git clone https://github.com/MDLTE/robotic-sorting-cell.git
   cd robotic-sorting-cell
   docker compose -f docker/compose.yaml up -d --build
   ```

   If `id -u` does not print 1000, first create `docker/.env` with your `UID=` and `GID=`, so the container can write to the repository.

2. Open a shell in the container and build the workspace.

   ```bash
   docker compose -f docker/compose.yaml exec dev bash
   colcon build
   source install/setup.bash
   ```

3. Start the simulation. Gazebo and RViz open.

   ```bash
   ros2 launch sorting_cell_bringup sim.launch.py
   ```

4. In a second shell in the container, add objects and sort them.

   ```bash
   python3 tools/spawn_objects.py --count 6
   ros2 launch sorting_cell_bringup sort.launch.py
   ```

To see the retries, start the simulation with `suction_failure_rate:=0.3`. Add `gui:=false rviz:=false` to run it without windows.

To repeat the measurements, with the simulation running:

```bash
python3 tools/evaluate_sorting.py --scenes 50 --seed 1000 --output results.csv
python3 tools/evaluate_perception.py --scenes 20
```

## Design decisions

- **Objects are separated as seen from above.** Grouping the points in 3D sometimes split one cube in two, because the camera sees a strip of its side. Ignoring the height fixed it, and a unit test covers the case.
- **Straight lines near the objects.** The robot lowers and raises the cup with linear moves and travels with point-to-point moves, which are repeatable. A sampling planner is the fallback if the direct move is not possible.
- **The elbow stays up.** Several arm postures reach the same point, and with the elbow down the arm could hit the table. The task node solves for the elbow-up posture before asking MoveIt to move.
- **CI starts from a plain ROS image.** It installs only what the packages declare, so a missing dependency fails there and not on someone else's computer.

## Limits

- It only handles separate cubes and cylinders of about 4 cm, in four colors. Objects that touch each other are not supported.
- The suction cup is a simple model. It does not simulate vacuum pressure or how much weight it can hold.
- It has never run on a real robot. That would need camera calibration and tolerance to noise.

## Packages

| Package | Contents |
|---|---|
| `sorting_cell_description` | Robot, table, bins and camera model, and the Gazebo world |
| `sorting_cell_gazebo` | Suction gripper plugin |
| `sorting_cell_perception` | Object detection and its unit tests |
| `sorting_cell_task` | Behavior tree and robot motions |
| `sorting_cell_interfaces` | Messages for the detected objects |
| `sorting_cell_moveit_config` | MoveIt configuration |
| `sorting_cell_bringup` | Launch files and RViz layout |

The scripts in [tools](tools) add objects, measure the results and record the videos.

## Author

Marcelo De La Torre, Robotics and Digital Systems Engineer · [marcelo.dlte@gmail.com](mailto:marcelo.dlte@gmail.com)

Developed with the assistance of Claude. Released under the [MIT License](LICENSE).
