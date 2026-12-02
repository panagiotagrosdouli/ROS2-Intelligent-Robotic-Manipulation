#!/usr/bin/env bash
set -euo pipefail

log_file="$(mktemp -t intelligent-arm-gazebo.XXXXXX.log)"
ros2 launch intelligent_arm_gazebo simulation.launch.py headless:=true use_rviz:=false >"$log_file" 2>&1 &
launch_pid=$!
cleanup() {
  kill -INT "$launch_pid" 2>/dev/null || true
  wait "$launch_pid" 2>/dev/null || true
}
trap cleanup EXIT

for attempt in $(seq 1 60); do
  if ! kill -0 "$launch_pid" 2>/dev/null; then
    cat "$log_file"
    echo "ROS 2 launch exited before controllers became active" >&2
    exit 1
  fi
  controllers="$(ros2 control list_controllers 2>/dev/null || true)"
  if grep -qE 'arm_controller[^\n]*active' <<<"$controllers" && \
     grep -qE 'gripper_controller[^\n]*active' <<<"$controllers" && \
     grep -qE 'joint_state_broadcaster[^\n]*active' <<<"$controllers"; then
    joint_state="$(timeout 10s ros2 topic echo --once /joint_states 2>&1)" || {
      cat "$log_file"
      echo "Controller services were active but /joint_states did not publish" >&2
      exit 1
    }
    for joint in joint_1 joint_2 joint_3 joint_4 joint_5 joint_6 left_finger_joint right_finger_joint; do
      grep -q "$joint" <<<"$joint_state" || {
        cat "$log_file"
        echo "Missing $joint in /joint_states" >&2
        exit 1
      }
    done
    printf '%s\n' "$controllers"
    echo "All eight simulated joints appeared on /joint_states."
    exit 0
  fi
  sleep 2
done
cat "$log_file"
echo "Timed out waiting for all three controllers to become active" >&2
exit 1
