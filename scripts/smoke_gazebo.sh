#!/usr/bin/env bash
set -euo pipefail

simulation_log="$(mktemp -t intelligent-arm-gazebo.XXXXXX.log)"
moveit_log="$(mktemp -t intelligent-arm-moveit.XXXXXX.log)"
ros2 launch intelligent_arm_gazebo simulation.launch.py headless:=true use_rviz:=false >"$simulation_log" 2>&1 &
simulation_pid=$!
moveit_pid=""
cleanup() {
  if [[ -n "$moveit_pid" ]]; then
    kill -INT "$moveit_pid" 2>/dev/null || true
    wait "$moveit_pid" 2>/dev/null || true
  fi
  kill -INT "$simulation_pid" 2>/dev/null || true
  wait "$simulation_pid" 2>/dev/null || true
}
trap cleanup EXIT

controllers=""
joint_state=""
for attempt in $(seq 1 60); do
  if ! kill -0 "$simulation_pid" 2>/dev/null; then
    cat "$simulation_log"
    echo "Simulation launch exited before controllers became active" >&2
    exit 1
  fi
  controllers="$(timeout 5s ros2 control list_controllers 2>/dev/null || true)"
  if grep -qE 'arm_controller.*active' <<<"$controllers" && \
     grep -qE 'gripper_controller.*active' <<<"$controllers" && \
     grep -qE 'joint_state_broadcaster.*active' <<<"$controllers"; then
    joint_state="$(timeout 10s ros2 topic echo --once /joint_states 2>&1)" || {
      cat "$simulation_log"
      echo "Controller services were active but /joint_states did not publish" >&2
      exit 1
    }
    break
  fi
  sleep 2
done
if [[ -z "$joint_state" ]]; then
  cat "$simulation_log"
  echo "Timed out waiting for all three controllers to become active" >&2
  exit 1
fi
for joint in joint_1 joint_2 joint_3 joint_4 joint_5 joint_6 left_finger_joint right_finger_joint; do
  grep -q "$joint" <<<"$joint_state" || {
    cat "$simulation_log"
    echo "Missing $joint in /joint_states" >&2
    exit 1
  }
done
printf '%s\n' "$controllers"
echo "All eight simulated joints appeared on /joint_states."

ros2 launch intelligent_arm_moveit_config move_group.launch.py use_rviz:=false >"$moveit_log" 2>&1 &
moveit_pid=$!
for attempt in $(seq 1 60); do
  if ! kill -0 "$moveit_pid" 2>/dev/null; then
    cat "$moveit_log"
    echo "move_group launch exited before its planning-scene service appeared" >&2
    exit 1
  fi
  services="$(timeout 5s ros2 service list 2>/dev/null || true)"
  if grep -Fxq '/get_planning_scene' <<<"$services"; then
    echo "MoveIt move_group exposes /get_planning_scene."
    exit 0
  fi
  sleep 2
done
cat "$moveit_log"
echo "Timed out waiting for MoveIt /get_planning_scene" >&2
exit 1
