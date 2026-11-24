# Fleetwatch runtime. Ubuntu 24.04 + ROS 2 Jazzy, no Gazebo.
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    PYTHONDONTWRITEBYTECODE=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        python3-colcon-common-extensions \
        python3-joblib \
        python3-matplotlib \
        python3-pytest \
        python3-sklearn \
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
