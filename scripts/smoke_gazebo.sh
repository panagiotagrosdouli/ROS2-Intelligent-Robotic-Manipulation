#!/usr/bin/env bash
set -euo pipefail

log_dir="${INTELLIGENT_ARM_LOG_DIR:-}"
if [[ -z "$log_dir" ]]; then
  log_dir="$(mktemp -d -t intelligent-arm-smoke.XXXXXX)"
fi
mkdir -p "$log_dir"
simulation_log="$log_dir/gazebo.log"
moveit_log="$log_dir/moveit.log"
controller_log="$log_dir/controller-manager.log"
joint_state_log="$log_dir/joint-states.log"
result_file="$log_dir/verification.txt"
printf 'Gazebo smoke started at %s\n' "$(date --iso-8601=seconds)" >"$result_file"
: >"$controller_log"
start_launch() {
  local output_log="$1"
  shift
  setsid bash -c 'trap - INT TERM; exec "$@"' intelligent_arm_smoke "$@" >"$output_log" 2>&1 &
  LAUNCH_PID=$!
}
stop_launch() {
  local pid="$1"
  [[ -n "$pid" ]] || return 0
  kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
  for _ in $(seq 1 15); do
    if ! kill -0 "$pid" 2>/dev/null; then
      wait "$pid" 2>/dev/null || true
      return 0
    fi
    sleep 1
  done
  kill -KILL -- "-$pid" 2>/dev/null || true
  kill -KILL "$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
}
start_launch "$simulation_log" ros2 launch intelligent_arm_gazebo simulation.launch.py headless:=true use_rviz:=false
simulation_pid="$LAUNCH_PID"
moveit_pid=""
cleanup() {
  stop_launch "$moveit_pid"
  stop_launch "$simulation_pid"
}
trap cleanup EXIT

controllers=""
joint_state=""
for attempt in $(seq 1 30); do
  if ! kill -0 "$simulation_pid" 2>/dev/null; then
    cat "$simulation_log"
    cat "$controller_log"
    echo "Simulation launch exited before controllers became active" >&2
    exit 1
  fi
  controllers="$(timeout 4s ros2 control list_controllers 2>&1 || true)"
  printf '\nAttempt %s:\n%s\n' "$attempt" "$controllers" >>"$controller_log"
  if grep -qE 'arm_controller.*active' <<<"$controllers" && \
     grep -qE 'gripper_controller.*active' <<<"$controllers" && \
     grep -qE 'joint_state_broadcaster.*active' <<<"$controllers"; then
    joint_state="$(timeout 10s ros2 topic echo --once /joint_states 2>&1)" || {
      cat "$simulation_log"
      cat "$controller_log"
      echo "Controller services were active but /joint_states did not publish" >&2
      exit 1
    }
    printf '%s\n' "$joint_state" >"$joint_state_log"
    break
  fi
  sleep 2
done
if [[ -z "$joint_state" ]]; then
  cat "$simulation_log"
  cat "$controller_log"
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
printf 'controllers=active\njoint_states=all_eight_present\n' >>"$result_file"

INTELLIGENT_ARM_LOG_DIR="$log_dir" python3 scripts/trajectory_smoke.py 2>&1 | tee -a "$result_file" || {
  cat "$simulation_log"
  echo "TF or measured arm trajectory smoke test failed" >&2
  exit 1
}
grep -q '^TRAJECTORY_SMOKE_PASS ' "$result_file" || {
  cat "$simulation_log"
  echo "Trajectory smoke did not emit its measured-position assertion" >&2
  exit 1
}
printf 'tf_world_to_tool0=valid\ntrajectory_execution=passed\n' >>"$result_file"

start_launch "$moveit_log" ros2 launch intelligent_arm_moveit_config move_group.launch.py use_rviz:=false
moveit_pid="$LAUNCH_PID"
for attempt in $(seq 1 30); do
  if ! kill -0 "$moveit_pid" 2>/dev/null; then
    cat "$moveit_log"
    echo "move_group launch exited before its planning-scene service appeared" >&2
    exit 1
  fi
  services="$(timeout 4s ros2 service list 2>/dev/null || true)"
  if grep -Fxq '/get_planning_scene' <<<"$services"; then
    echo "MoveIt move_group exposes /get_planning_scene."
    printf 'move_group_planning_scene_service=available\n' >>"$result_file"
    break
  fi
  sleep 2
done
if ! grep -Fxq '/get_planning_scene' <<<"${services:-}"; then
  cat "$moveit_log"
  echo "Timed out waiting for MoveIt /get_planning_scene" >&2
  exit 1
fi
INTELLIGENT_ARM_LOG_DIR="$log_dir" python3 scripts/moveit_motion_smoke.py 2>&1 | tee -a "$result_file" || {
  cat "$moveit_log"
  cat "$simulation_log"
  echo "MoveIt planning/execution smoke test failed" >&2
  exit 1
}
