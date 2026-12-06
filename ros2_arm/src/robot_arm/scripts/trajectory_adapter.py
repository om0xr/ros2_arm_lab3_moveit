#!/usr/bin/env python3
"""Lets MoveIt drive the arm.

MoveIt executes paths through FollowJointTrajectory actions, but the Gazebo controller in this
project listens on the topic /arm_controller/joint_trajectory. This node serves the actions
  /arm_controller/follow_joint_trajectory      (joint1..joint4)
  /gripper_controller/follow_joint_trajectory  (gripper_joint)
publishes each received path on the topic, and reports success once /joint_states shows the
joints at the end of the path.
"""
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
GRIPPER = 'gripper_joint'
ALL_JOINTS = ARM_JOINTS + [GRIPPER]
ARM_TOLERANCE = 0.05       # rad
GRIPPER_TOLERANCE = 0.004  # m
SETTLE_TIME = 3.0          # s allowed after the path ends for the joints to arrive
PERIOD = 0.05              # s


def seconds(duration):
    return duration.sec + duration.nanosec * 1e-9


class TrajectoryAdapter(Node):

    def __init__(self):
        super().__init__('trajectory_adapter')
        self.group = ReentrantCallbackGroup()
        self.positions = {}
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10,
                                 callback_group=self.group)
        self.servers = [
            self.serve('arm_controller', ARM_JOINTS, ARM_TOLERANCE),
            self.serve('gripper_controller', [GRIPPER], GRIPPER_TOLERANCE),
        ]
        self.get_logger().info('Serving /arm_controller and /gripper_controller '
                               'follow_joint_trajectory actions')

    def serve(self, name, joints, tolerance):
        return ActionServer(
            self, FollowJointTrajectory, f'/{name}/follow_joint_trajectory',
            execute_callback=lambda handle: self.execute(handle, joints, tolerance),
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            cancel_callback=lambda _handle: CancelResponse.ACCEPT,
            callback_group=self.group)

    def on_joint_states(self, msg):
        self.positions.update(zip(msg.name, msg.position))

    def publish(self, names, points):
        """Publish all five joints; joints that are not part of this path hold their position."""
        msg = JointTrajectory(joint_names=list(ALL_JOINTS))
        for point in points:
            given = dict(zip(names, point.positions))
            out = JointTrajectoryPoint(
                positions=[given.get(j, self.positions[j]) for j in ALL_JOINTS])
            out.time_from_start = point.time_from_start
            msg.points.append(out)
        self.pub.publish(msg)

    def hold(self):
        point = JointTrajectoryPoint(positions=[self.positions[j] for j in ALL_JOINTS])
        point.time_from_start.nanosec = 100_000_000
        self.pub.publish(JointTrajectory(joint_names=list(ALL_JOINTS), points=[point]))

    def execute(self, goal_handle, joints, tolerance):
        trajectory = goal_handle.request.trajectory
        names = list(trajectory.joint_names)
        result = FollowJointTrajectory.Result()

        def finish(code, text=''):
            result.error_code = code
            result.error_string = text
            if code == FollowJointTrajectory.Result.SUCCESSFUL:
                goal_handle.succeed()
            else:
                self.get_logger().error(text)
                goal_handle.abort()
            return result

        if not set(names) <= set(joints):
            return finish(FollowJointTrajectory.Result.INVALID_JOINTS,
                          f'Unexpected joints {names}, expected {joints}')
        if not all(j in self.positions for j in ALL_JOINTS):
            return finish(FollowJointTrajectory.Result.INVALID_GOAL, 'No /joint_states received')

        # The first point is the current state (time 0); the controller only needs the rest.
        points = [p for p in trajectory.points if seconds(p.time_from_start) > 0.0]
        if not points:
            return finish(FollowJointTrajectory.Result.SUCCESSFUL)

        final = dict(zip(names, points[-1].positions))
        duration = seconds(points[-1].time_from_start)
        self.publish(names, points)

        t0 = time.monotonic()
        stable = 0
        while rclpy.ok():
            elapsed = time.monotonic() - t0
            if goal_handle.is_cancel_requested:
                self.hold()
                goal_handle.canceled()
                result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                return result
            if elapsed >= duration:
                arrived = all(abs(self.positions[j] - final[j]) < tolerance for j in names)
                stable = stable + 1 if arrived else 0
                if stable >= 3:
                    return finish(FollowJointTrajectory.Result.SUCCESSFUL)
                if elapsed > duration + SETTLE_TIME:
                    return finish(FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED,
                                  'Joints did not reach the end of the path in time')
            time.sleep(PERIOD)
        return finish(FollowJointTrajectory.Result.INVALID_GOAL, 'Shutting down')


def main():
    rclpy.init()
    node = TrajectoryAdapter()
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
