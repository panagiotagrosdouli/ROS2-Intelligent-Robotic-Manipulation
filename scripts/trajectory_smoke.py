#!/usr/bin/env python3
"""Exercise the simulated arm controller and verify joint-state feedback."""

import math
import sys
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = [f'joint_{index}' for index in range(1, 7)]
ACTION_NAME = '/arm_controller/follow_joint_trajectory'


class TrajectorySmoke(Node):
    def __init__(self):
        super().__init__('intelligent_arm_trajectory_smoke')
        self.joint_state = None
        self.sim_clock_ns = None
        self.previous_sim_clock_ns = None
        self.sim_clock_advances = 0
        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 10)
        self.create_subscription(Clock, '/clock', self._on_clock, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.action_client = ActionClient(self, FollowJointTrajectory, ACTION_NAME)

    def _on_joint_state(self, message):
        self.joint_state = dict(zip(message.name, message.position))

    def _on_clock(self, message):
        current_ns = message.clock.sec * 1_000_000_000 + message.clock.nanosec
        if self.previous_sim_clock_ns is not None and current_ns > self.previous_sim_clock_ns:
            self.sim_clock_advances += 1
        self.previous_sim_clock_ns = current_ns
        self.sim_clock_ns = current_ns

    def spin_until(self, predicate, timeout_sec, failure):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return
        raise RuntimeError(failure)

    def measured_arm_positions(self):
        if self.joint_state is None or any(name not in self.joint_state for name in ARM_JOINTS):
            return None
        return [self.joint_state[name] for name in ARM_JOINTS]

    def run(self):
        self.spin_until(lambda: self.measured_arm_positions() is not None, 15.0,
                        'Timed out waiting for all six arm joints on /joint_states')
        self.spin_until(lambda: self.sim_clock_advances > 0, 15.0,
                        'Timed out waiting for advancing Gazebo /clock messages')
        self.spin_until(
            lambda: self.tf_buffer.can_transform('world', 'tool0', Time()),
            15.0,
            'Timed out waiting for the world -> tool0 TF transform',
        )
        transform = self.tf_buffer.lookup_transform('world', 'tool0', Time(), timeout=Duration(seconds=1.0))
        translation = transform.transform.translation
        tool_position = [translation.x, translation.y, translation.z]
        if not all(math.isfinite(value) for value in tool_position):
            raise RuntimeError(f'Non-finite tool transform: {tool_position}')

        self.get_logger().info(f'world -> tool0 translation: {tool_position}')
        self.get_logger().info(f'Gazebo /clock advanced to {self.sim_clock_ns} ns')
        self.get_logger().info(f'Waiting for {ACTION_NAME}')
        if not self.action_client.wait_for_server(timeout_sec=30.0):
            raise RuntimeError(f'Action server {ACTION_NAME} did not become available')

        initial = self.measured_arm_positions()
        target = list(initial)
        delta = 0.1 if initial[0] <= 2.9 else -0.1
        target[0] += delta

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM_JOINTS
        point = JointTrajectoryPoint()
        point.positions = target
        point.time_from_start = Duration(seconds=3.0).to_msg()
        goal.trajectory.points = [point]

        goal_future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, goal_future, timeout_sec=10.0)
        if not goal_future.done() or goal_future.result() is None:
            raise RuntimeError('Timed out waiting for trajectory goal acknowledgement')
        goal_handle = goal_future.result()
        if not goal_handle.accepted:
            raise RuntimeError('The arm controller rejected the trajectory goal')

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=30.0)
        if not result_future.done() or result_future.result() is None:
            goal_handle.cancel_goal_async()
            raise RuntimeError('Timed out waiting for trajectory execution result')
        result = result_future.result().result
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise RuntimeError(f'Trajectory failed with controller error code {result.error_code}: {result.error_string}')

        self.spin_until(
            lambda: self.measured_arm_positions() is not None and abs(self.joint_state['joint_1'] - target[0]) <= 0.02,
            10.0,
            'Trajectory succeeded but measured joint_1 did not reach the 0.02 rad target tolerance',
        )
        measured = self.measured_arm_positions()
        error = abs(measured[0] - target[0])
        displacement = measured[0] - initial[0]
        if abs(displacement) < 0.05:
            raise RuntimeError(f'Insufficient measured joint displacement: {displacement:.6f} rad')
        print(
            'TRAJECTORY_SMOKE_PASS '
            f'initial_joint_1={initial[0]:.6f} target_joint_1={target[0]:.6f} '
            f'measured_joint_1={measured[0]:.6f} displacement={displacement:.6f} '
            f'final_error={error:.6f} sim_clock_ns={self.sim_clock_ns} tool0_world_xyz={tool_position}',
            flush=True,
        )


def main():
    rclpy.init()
    node = TrajectorySmoke()
    try:
        node.run()
    except Exception as error:  # noqa: BLE001 - command-line smoke test reports the failure and exits nonzero.
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
