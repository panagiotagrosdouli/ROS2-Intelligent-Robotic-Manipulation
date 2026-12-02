FROM ros:jazzy-ros-base
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
WORKDIR /workspace
COPY ros2_ws/src ./ros2_ws/src
COPY scripts ./scripts
RUN chmod +x /workspace/scripts/smoke_gazebo.sh
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions python3-rosdep python3-numpy python3-pytest \
    ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
    ros-jazzy-moveit ros-jazzy-moveit-task-constructor-core ros-jazzy-control-msgs \
    && if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then rosdep init; fi \
    && rosdep update \
    && rosdep install --from-paths ros2_ws/src --ignore-src -r -y --rosdistro jazzy \
    && source /opt/ros/jazzy/setup.bash \
    && colcon build --base-paths ros2_ws/src --build-base ros2_ws/build --install-base ros2_ws/install \
    && source ros2_ws/install/setup.bash \
    && colcon test --event-handlers console_direct+ --base-paths ros2_ws/src --build-base ros2_ws/build --install-base ros2_ws/install \
    && colcon test-result --test-result-base ros2_ws/build --verbose \
    && ros2 launch intelligent_arm_gazebo simulation.launch.py --show-args \
    && ros2 launch intelligent_arm_moveit_config move_group.launch.py --show-args \
    && xacro ros2_ws/src/intelligent_arm_description/urdf/intelligent_arm.urdf.xacro use_gazebo:=true controllers_file:=/workspace/ros2_ws/src/intelligent_arm_bringup/config/ros2_controllers.yaml > /tmp/intelligent_arm.urdf \
    && python3 scripts/validate_workspace.py \
    && apt-get clean && rm -rf /var/lib/apt/lists/*
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
