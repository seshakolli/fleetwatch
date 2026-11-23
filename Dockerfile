# Fleetwatch runtime. Ubuntu 24.04 + ROS 2 Jazzy, no Gazebo.
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_LOCALHOST_ONLY=1 \
    PYTHONDONTWRITEBYTECODE=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions \
        python3-pytest \
        ros-jazzy-launch-testing \
        ros-jazzy-launch-testing-ament-cmake \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
COPY src /workspace/src

RUN . /opt/ros/jazzy/setup.sh && colcon build

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

EXPOSE 8765
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "fleet_bringup", "fleet.launch.py"]
