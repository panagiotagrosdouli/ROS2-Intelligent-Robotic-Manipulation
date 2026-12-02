FROM ros:jazzy-ros-base
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions python3-rosdep python3-numpy python3-pytest \
    ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
    ros-jazzy-moveit ros-jazzy-moveit-task-constructor-core \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /workspace
COPY ros2_ws/src ./ros2_ws/src
RUN rosdep update && rosdep install --from-paths ros2_ws/src --ignore-src -r -y --rosdistro jazzy \
    && source /opt/ros/jazzy/setup.bash \
    && colcon build --base-paths ros2_ws/src --build-base ros2_ws/build --install-base ros2_ws/install
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
