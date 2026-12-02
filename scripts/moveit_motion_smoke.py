#!/usr/bin/env python3
"""Plan and execute a small joint-space motion through MoveIt's services."""

import math
import sys
import time

import rclpy
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, RobotState
from moveit_msgs.srv import GetMotionPlan
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState

ARM_JOINTS = [f'joint_{index}' for index in range(1, 7)]
ALL_JOINTS = ARM_JOINTS + ['left_finger_joint', 'right_finger_joint']


class MoveItMotionSmoke(Node):
    def __init__(self):
        super().__init__('intelligent_arm_moveit_motion_smoke')
        self.joint_state = None
        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 10)
        self.plan_client = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.execute_client = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')

    def _on_joint_state(self, message):
        self.joint_state = dict(zip(message.name, message.position))

    def wait(self, predicate, timeout, failure):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return
        raise RuntimeError(failure)

    def call(self, client, request, timeout, label):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f'{label} service call timed out')
        if future.exception() is not None:
            raise RuntimeError(f'{label} service call failed: {future.exception()}')
        return future.result()

    def run(self):
        if not self.plan_client.wait_for_service(timeout_sec=30.0):
            raise RuntimeError('MoveIt planning service did not become available')
        if not self.execute_client.wait_for_server(timeout_sec=30.0):
            raise RuntimeError('MoveIt execution action did not become available')
        self.wait(
            lambda: self.joint_state is not None and all(name in self.joint_state for name in ALL_JOINTS),
            15.0,
            'Timed out waiting for all eight measured joints',
        )

        initial = dict(self.joint_state)
        target = initial['joint_1'] + (0.15 if initial['joint_1'] < 2.8 else -0.15)
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name = 'manipulator'
        motion.pipeline_id = 'ompl'
        motion.planner_id = 'RRTConnectkConfigDefault'
        motion.num_planning_attempts = 5
        motion.allowed_planning_time = 5.0
        motion.max_velocity_scaling_factor = 0.1
        motion.max_acceleration_scaling_factor = 0.1

        state = RobotState()
        state.joint_state.name = ALL_JOINTS
        state.joint_state.position = [initial[name] for name in ALL_JOINTS]
        motion.start_state = state
        goal = Constraints()
        goal.name = 'joint_1_smoke_target'
        constraint = JointConstraint()
        constraint.joint_name = 'joint_1'
        constraint.position = target
        constraint.tolerance_above = 0.01
        constraint.tolerance_below = 0.01
        constraint.weight = 1.0
        goal.joint_constraints = [constraint]
        motion.goal_constraints = [goal]

        plan = self.call(self.plan_client, request, 20.0, 'MoveIt plan')
        response = plan.motion_plan_response
        if response.error_code.val != 1:
            raise RuntimeError(f'MoveIt planning failed with error code {response.error_code.val}')
        if not response.trajectory.joint_trajectory.points:
            raise RuntimeError('MoveIt returned a successful result with an empty trajectory')
        points = response.trajectory.joint_trajectory.points
        self.get_logger().info(
            'MoveIt planned trajectory: '
            f'joints={response.trajectory.joint_trajectory.joint_names} '
            f'points={len(points)} first={points[0]} last={points[-1]}'
        )

        execute = ExecuteTrajectory.Goal()
        execute.trajectory = response.trajectory
        goal_future = self.execute_client.send_goal_async(execute)
        rclpy.spin_until_future_complete(self, goal_future, timeout_sec=10.0)
        if not goal_future.done() or goal_future.result() is None:
            raise RuntimeError('MoveIt execution action timed out before acknowledgement')
        goal_handle = goal_future.result()
        if not goal_handle.accepted:
            raise RuntimeError('MoveIt rejected the planned trajectory execution')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=40.0)
        if not result_future.done() or result_future.result() is None:
            goal_handle.cancel_goal_async()
            raise RuntimeError('MoveIt trajectory execution timed out')
        result = result_future.result().result
        if result.error_code.val != 1:
            raise RuntimeError(f'MoveIt execution failed with error code {result.error_code.val}')

        self.wait(
            lambda: self.joint_state is not None and abs(self.joint_state['joint_1'] - target) <= 0.03,
            10.0,
            'MoveIt execution reported success but measured joint_1 missed 0.03 rad tolerance',
        )
        measured = self.joint_state['joint_1']
        displacement = measured - initial['joint_1']
        error = abs(target - measured)
        if not all(math.isfinite(value) for value in (displacement, error)) or abs(displacement) < 0.08:
            raise RuntimeError(f'Invalid MoveIt execution measurement: displacement={displacement}, error={error}')
        print(
            'MOVEIT_MOTION_SMOKE_PASS '
            f'planner={motion.planner_id} initial_joint_1={initial["joint_1"]:.6f} '
            f'target_joint_1={target:.6f} measured_joint_1={measured:.6f} '
            f'displacement={displacement:.6f} final_error={error:.6f} '
            f'planned_points={len(response.trajectory.joint_trajectory.points)}',
            flush=True,
        )


def main():
    rclpy.init()
    node = MoveItMotionSmoke()
    try:
        node.run()
    except Exception as error:  # noqa: BLE001 - command-line smoke reports failures via exit status.
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
