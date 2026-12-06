#!/usr/bin/env python3
"""Action server /moveit_pick_and_place: the same PickAndPlace action as /pick_and_place,
but MoveIt 2 does the inverse kinematics, path planning and execution.

For every arm phase the server sends MoveIt (action /move_action) a goal "put the tool_tip at
this point". MoveIt solves IK, plans a collision-free path and executes it through
trajectory_adapter.py. The gripper is moved the same way with the "gripper" planning group.
Feedback is still computed with our own forward kinematics from /joint_states.

Parameter use_analytic_ik (default false): send MoveIt the joint angles from kinematics.inverse
instead of a position goal. Useful if MoveIt's numerical IK cannot find a solution.
"""
import math
import time

import rclpy
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (BoundingVolume, Constraints, JointConstraint, MoveItErrorCodes,
                             PlanningOptions, PositionConstraint)
from geometry_msgs.msg import Pose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

import kinematics
from robot_arm.action import PickAndPlace

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
GRIPPER = 'gripper_joint'
GRIPPER_OPEN = 0.02      # m
GRIPPER_CLOSED = 0.0     # m
TIP_LINK = 'tool_tip'
PLANNING_FRAME = 'world'
POSITION_TOLERANCE = 0.005   # m, radius of the goal sphere around the target
GRIPPER_TOLERANCE = 0.002    # m
SPEED_SCALE = 0.5            # fraction of the limits in joint_limits.yaml
PLANNING_TIME = 5.0          # s
MOVE_TIMEOUT = 60.0          # s for plan + execute of one phase
PERIOD = 0.1                 # s, feedback rate


class MoveItPickAndPlace(Node):

    def __init__(self):
        super().__init__('moveit_pick_and_place_server')
        group = ReentrantCallbackGroup()
        self.use_analytic_ik = self.declare_parameter('use_analytic_ik', False).value
        self.positions = {}
        self.busy = False
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10,
                                 callback_group=group)
        self.move_group = ActionClient(self, MoveGroup, '/move_action', callback_group=group)
        ActionServer(self, PickAndPlace, '/moveit_pick_and_place',
                     execute_callback=self.execute,
                     goal_callback=self.on_goal,
                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=group)
        self.get_logger().info('Action server /moveit_pick_and_place is ready '
                               f'(use_analytic_ik={self.use_analytic_ik})')

    def on_joint_states(self, msg):
        self.positions.update(zip(msg.name, msg.position))

    def on_goal(self, _goal):
        if self.busy:
            self.get_logger().warn('Rejected: another goal is running')
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    # ---------------------------------------------------------------- constraints
    @staticmethod
    def position_goal(point):
        """Constraint: the tool tip is within POSITION_TOLERANCE of point (x, y, z)."""
        sphere = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[POSITION_TOLERANCE])
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = point
        pose.orientation.w = 1.0
        region = BoundingVolume(primitives=[sphere], primitive_poses=[pose])
        constraint = PositionConstraint(link_name=TIP_LINK, constraint_region=region, weight=1.0)
        constraint.header.frame_id = PLANNING_FRAME
        return Constraints(position_constraints=[constraint])

    @staticmethod
    def joint_goal(names, values, tolerance):
        return Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=float(v), tolerance_above=tolerance,
                            tolerance_below=tolerance, weight=1.0)
            for n, v in zip(names, values)])

    def arm_constraints(self, point):
        if self.use_analytic_ik:
            q = kinematics.inverse(*point)
            if q is None:
                return None
            return self.joint_goal(ARM_JOINTS, q, 0.01)
        return self.position_goal(point)

    # ---------------------------------------------------------------- helpers
    def arm_position(self):
        """FK: tool tip (x, y, z) from the current joint states."""
        return kinematics.forward([self.positions[j] for j in ARM_JOINTS])

    def move(self, goal_handle, status, group, constraints, target=None):
        """Ask MoveIt to plan and execute; publish feedback until it finishes."""
        request = MoveGroup.Goal()
        request.request.group_name = group
        request.request.goal_constraints = [constraints]
        request.request.num_planning_attempts = 5
        request.request.allowed_planning_time = PLANNING_TIME
        request.request.max_velocity_scaling_factor = SPEED_SCALE
        request.request.max_acceleration_scaling_factor = SPEED_SCALE
        options = PlanningOptions()
        options.plan_only = False
        options.planning_scene_diff.is_diff = True
        options.planning_scene_diff.robot_state.is_diff = True
        request.planning_options = options

        t0 = time.monotonic()
        sent = self.move_group.send_goal_async(request)
        while not sent.done():
            if time.monotonic() - t0 > 10.0:
                return 'move_group did not answer'
            time.sleep(0.05)
        handle = sent.result()
        if not handle.accepted:
            return 'MoveIt rejected the goal'

        done = handle.get_result_async()
        while not done.done():
            if goal_handle.is_cancel_requested:
                handle.cancel_goal_async()
                return 'cancelled'
            if time.monotonic() - t0 > MOVE_TIMEOUT:
                handle.cancel_goal_async()
                return 'timeout'
            feedback = PickAndPlace.Feedback()
            feedback.status = status
            feedback.distance = int(round(math.dist(self.arm_position(), target) * 1000.0)) \
                if target else 0
            goal_handle.publish_feedback(feedback)
            time.sleep(PERIOD)

        code = done.result().result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            return f'MoveIt failed (error code {code})'
        return 'ok'

    def move_arm(self, goal_handle, status, point):
        constraints = self.arm_constraints(point)
        if constraints is None:
            return 'unreachable'
        return self.move(goal_handle, status, 'arm', constraints, point)

    def move_gripper(self, goal_handle, status, position, target=None):
        constraints = self.joint_goal([GRIPPER], [position], GRIPPER_TOLERANCE)
        return self.move(goal_handle, status, 'gripper', constraints, target)

    # ---------------------------------------------------------------- action
    def execute(self, goal_handle):
        try:
            outcome = self.run(goal_handle)
        finally:
            self.busy = False
        if outcome == 'ok':
            goal_handle.succeed()
        elif outcome == 'cancelled':
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return PickAndPlace.Result(success=(outcome == 'ok'))

    def run(self, goal_handle):
        goal = goal_handle.request
        pick = (goal.pick_pose.position.x, goal.pick_pose.position.y, goal.pick_pose.position.z)
        drop = (goal.drop_pose.position.x, goal.drop_pose.position.y, goal.drop_pose.position.z)

        if not self.move_group.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('/move_action not available - is moveit.launch.py running?')
            return 'no move_group'
        t0 = time.monotonic()
        while not all(j in self.positions for j in ARM_JOINTS + [GRIPPER]):
            if time.monotonic() - t0 > 5.0:
                self.get_logger().error('No /joint_states received - is the simulation running?')
                return 'no joint states'
            time.sleep(0.1)

        steps = [
            ('moving to object', lambda: self.move_arm(goal_handle, 0, pick)),
            ('gripping', lambda: self.move_gripper(goal_handle, 1, GRIPPER_CLOSED)),
            ('moving the object', lambda: self.move_arm(goal_handle, 2, drop)),
            ('dropping', lambda: self.move_gripper(goal_handle, 3, GRIPPER_OPEN)),
        ]
        # Part of status 0: open the gripper first so the grip below really closes it
        outcome = self.move_gripper(goal_handle, 0, GRIPPER_OPEN, pick)
        if outcome != 'ok':
            self.get_logger().error(f'Stopped while opening the gripper: {outcome}')
            return outcome
        for name, step in steps:
            self.get_logger().info(f'Status: {name}')
            outcome = step()
            if outcome != 'ok':
                self.get_logger().error(f'Stopped while {name}: {outcome}')
                return outcome
        self.get_logger().info('Pick and place finished')
        return 'ok'


def main():
    rclpy.init()
    node = MoveItPickAndPlace()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
