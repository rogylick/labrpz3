FROM osrf/ros:jazzy-desktop
RUN apt-get update && apt-get install -y \
    ros-jazzy-behaviortree-cpp \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ros2_ws
