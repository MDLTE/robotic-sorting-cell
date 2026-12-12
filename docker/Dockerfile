# ROS 2 Jazzy + Gazebo Harmonic + MoveIt 2 development image.
FROM osrf/ros:jazzy-desktop

# Build tools, simulation, motion planning, perception and task dependencies.
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      mesa-utils \
      python3-colcon-common-extensions \
      ros-jazzy-behaviortree-cpp \
      ros-jazzy-cv-bridge \
      ros-jazzy-gz-ros2-control \
      ros-jazzy-moveit \
      ros-jazzy-pcl-conversions \
      ros-jazzy-pcl-ros \
      ros-jazzy-ros-gz \
      ros-jazzy-ros2-control \
      ros-jazzy-ros2-controllers \
      ros-jazzy-ur-description \
      ros-jazzy-ur-moveit-config \
      ros-jazzy-ur-robot-driver \
      ros-jazzy-ur-simulation-gz \
    && rm -rf /var/lib/apt/lists/*

# Non-root user with the host's UID/GID, so files created in the bind mount
# belong to the host user. The base image already uses UID 1000 for "ubuntu".
ARG UID=1000
ARG GID=1000
RUN userdel -r ubuntu 2>/dev/null || true; \
    groupadd -g "${GID}" ros \
    && useradd -m -u "${UID}" -g "${GID}" -G video,sudo -s /bin/bash ros \
    && echo "ros ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/ros \
    && chmod 0440 /etc/sudoers.d/ros

COPY --chmod=755 entrypoint.sh /entrypoint.sh

# Shells opened with "docker compose exec" skip the entrypoint.
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /home/ros/.bashrc \
    && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /home/ros/.bashrc

USER ros
WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
