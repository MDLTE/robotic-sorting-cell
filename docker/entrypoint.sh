#!/bin/bash
# Load ROS 2 and, once it has been built, the project workspace.
set -e

source /opt/ros/jazzy/setup.bash
if [ -f /ws/install/setup.bash ]; then
  source /ws/install/setup.bash
fi

exec "$@"
