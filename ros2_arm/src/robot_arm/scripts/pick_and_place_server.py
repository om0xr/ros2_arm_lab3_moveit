#!/usr/bin/env python3
"""Action server /pick_and_place: IK -> /arm_controller/joint_trajectory, FK from /joint_states."""
import math
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

import kinematics
from robot_arm.action import PickAndPlace

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
GRIPPER = 'gripper_joint'
GRIPPER_OPEN = 0.02      # m
GRIPPER_CLOSED = 0.0     # m
POSITION_TOLERANCE = 0.010   # m, end effector must be this close to the target
GRIPPER_TOLERANCE = 0.002    # m
MAX_SPEED = 1.0          # rad/s, sets the duration of a move
MIN_TIME = 0.5           # s
STEPS = 20               # points per trajectory
PHASE_TIMEOUT = 30.0     # s
PERIOD = 0.1             # s, feedback rate


class PickAndPlaceServer(Node):

    def __init__(self):
        super().__init__('pick_and_place_server')
        group = ReentrantCallbackGroup()
        self.positions = {}
        self.busy = False
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10,
                                 callback_group=group)
        ActionServer(self, PickAndPlace, '/pick_and_place',
                     execute_callback=self.execute,
                     goal_callback=self.on_goal,
                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=group)
        self.get_logger().info('Action server /pick_and_place is ready')

    def on_joint_states(self, msg):
        self.positions.update(zip(msg.name, msg.position))

    def on_goal(self, _goal):
        if self.busy:
            self.get_logger().warn('Rejected: another goal is running')
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    # ---------------------------------------------------------------- helpers
    def arm_position(self):
        """FK: end effector (x, y, z) from the current joint states."""
        return kinematics.forward([self.positions[j] for j in ARM_JOINTS])

    def send(self, names, targets):
        """Publish a smooth trajectory from the current joint positions to targets."""
        start = [self.positions[n] for n in names]
        biggest = max((abs(t - s) for n, s, t in zip(names, start, targets) if n != GRIPPER),
                      default=0.0)
        duration = max(MIN_TIME, biggest / MAX_SPEED)
        msg = JointTrajectory(joint_names=list(names))
        for i in range(1, STEPS + 1):
            u = i / STEPS
            f = 3 * u ** 2 - 2 * u ** 3   # smooth start and stop
            point = JointTrajectoryPoint(
                positions=[s + (t - s) * f for s, t in zip(start, targets)])
            seconds = duration * u
            point.time_from_start.sec = int(seconds)
            point.time_from_start.nanosec = int((seconds % 1.0) * 1e9)
            msg.points.append(point)
        self.pub.publish(msg)

    def wait(self, goal_handle, status, reached, target=None):
        """Publish feedback until reached(distance) is true. Returns ok/cancelled/timeout."""
        t0 = time.monotonic()
        stable = 0
        while rclpy.ok() and time.monotonic() - t0 < PHASE_TIMEOUT:
            if goal_handle.is_cancel_requested:
                return 'cancelled'
            distance = math.dist(self.arm_position(), target) if target else 0.0
            feedback = PickAndPlace.Feedback()
            feedback.status = status
            feedback.distance = int(round(distance * 1000.0))
            goal_handle.publish_feedback(feedback)
            stable = stable + 1 if reached(distance) else 0
            if stable >= 3:
                return 'ok'
            time.sleep(PERIOD)
        return 'timeout'

    def move_arm(self, goal_handle, status, q, target, gripper):
        self.send(ARM_JOINTS + [GRIPPER], list(q) + [gripper])
        return self.wait(goal_handle, status, lambda d: d < POSITION_TOLERANCE, target)

    def move_gripper(self, goal_handle, status, position):
        self.send([GRIPPER], [position])
        return self.wait(goal_handle, status,
                         lambda _: abs(self.positions[GRIPPER] - position) < GRIPPER_TOLERANCE)

    def solve(self, name, pose):
        p = pose.position
        q = kinematics.inverse(p.x, p.y, p.z)
        if q is None:
            self.get_logger().error(f'{name} ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) is unreachable')
        return q

    # ---------------------------------------------------------------- action
    def execute(self, goal_handle):
        try:
            outcome = self.run(goal_handle)
        finally:
            self.busy = False
        if outcome == 'ok':
            goal_handle.succeed()
        elif outcome == 'cancelled':
            self.hold()
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return PickAndPlace.Result(success=(outcome == 'ok'))

    def hold(self):
        names = ARM_JOINTS + [GRIPPER]
        self.send(names, [self.positions[n] for n in names])

    def run(self, goal_handle):
        goal = goal_handle.request
        pick_q = self.solve('pick_pose', goal.pick_pose)
        drop_q = self.solve('drop_pose', goal.drop_pose)
        if pick_q is None or drop_q is None:
            return 'unreachable'
        pick = (goal.pick_pose.position.x, goal.pick_pose.position.y, goal.pick_pose.position.z)
        drop = (goal.drop_pose.position.x, goal.drop_pose.position.y, goal.drop_pose.position.z)

        t0 = time.monotonic()
        while not all(j in self.positions for j in ARM_JOINTS + [GRIPPER]):
            if time.monotonic() - t0 > 5.0:
                self.get_logger().error('No /joint_states received - is the simulation running?')
                return 'no joint states'
            time.sleep(0.1)

        steps = [
            ('moving to object', lambda: self.move_arm(goal_handle, 0, pick_q, pick, GRIPPER_OPEN)),
            ('gripping', lambda: self.move_gripper(goal_handle, 1, GRIPPER_CLOSED)),
            ('moving the object', lambda: self.move_arm(goal_handle, 2, drop_q, drop, GRIPPER_CLOSED)),
            ('dropping', lambda: self.move_gripper(goal_handle, 3, GRIPPER_OPEN)),
        ]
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
    node = PickAndPlaceServer()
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
