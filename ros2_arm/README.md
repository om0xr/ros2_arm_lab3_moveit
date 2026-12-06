# ROS 2 Robotic Arm - Lab 3: Autonomous Pick-and-Place

A 4-joint arm with a gripper, simulated in Gazebo (gz sim) and RViz2. The action server
`/pick_and_place` takes a pick pose and a drop pose, runs inverse kinematics, drives the arm
through grip, move and release, and reports progress using forward kinematics.

Target setup: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic. Simulation only.

## Structure

```
src/robot_arm/            one ROS 2 package
  action/PickAndPlace.action
  scripts/kinematics.py   FK and IK (plain Python)
  scripts/pick_and_place_server.py   the action server
  urdf/arm.urdf           arm model + Gazebo plugins
  worlds/arm.sdf          Gazebo world
  launch/arm.launch.py    starts everything
  rviz/arm.rviz
  config/                 MoveIt 2 configuration (bonus)
  launch/moveit.launch.py Gazebo + MoveIt 2 (bonus)
  scripts/trajectory_adapter.py, scripts/moveit_pick_and_place_server.py   (bonus)
```

## Dependencies, build, run

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-robot-state-publisher ros-jazzy-rviz2
```

Run these from the repository root (the folder that contains `src/`), not from your home folder:

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch robot_arm arm.launch.py
```

This opens Gazebo, RViz2 and starts the action server. In a second terminal (after sourcing
`install/setup.bash`):

```bash
ros2 action send_goal /pick_and_place robot_arm/action/PickAndPlace \
"{pick_pose: {position: {x: 0.1, y: 0.0, z: 0.2}, orientation: {w: 1.0}},
  drop_pose: {position: {x: 0.2, y: 0.1, z: 0.05}, orientation: {w: 1.0}}}" --feedback
```

Feedback goes through status 0 (distance falls to about 10 mm or less), 1 (distance 0), 2
(distance falls again), 3 (distance 0), then the result is `success: true`. An unreachable pose
aborts the goal with `success: false` before the arm moves. Only one goal runs at a time.

## Arm

| Part | Size | Joint before it | Motion |
|------|------|-----------------|--------|
| base_link | 7.1 cm high | (fixed to the working plane) | |
| L1 | 10 cm | joint1 | base rotation about Z, ±90° |
| L2 | 12.8 cm | joint2 | pitch about Y, ±90° |
| L3 | 7 cm | joint3 | pitch about Y, ±115° |
| end_effector | 11 cm to the tip | joint4 | pitch about Y, ±115° |
| gripper_jaw | | gripper_joint | slides 0 (closed) to 0.02 m (open) |

At zero the arm points straight up (tip at z = 0.479 m). Positive pitch tilts it toward +X.
The jaw is a single moving finger, and no object is modelled in the world.

## Kinematics

### Forward kinematics (Craig DH, `kinematics.forward`)

| Frame i | a(i-1) | α(i-1) | d(i) | θ(i) |
|---------|--------|--------|------|------|
| 1 (joint1) | 0 | 0 | 0.171 (base + L1) | q1 |
| 2 (joint2) | 0 | -90° | 0 | q2 - 90° |
| 3 (joint3) | 0.128 | 0 | 0 | q3 |
| 4 (joint4) | 0.07 | 0 | 0 | q4 |
| E (tip) | 0.11 | 0 | 0 | 0 |

`T = T01 · T12 · T23 · T34 · T4E`, and the tip position is the last column of `T`.
Check: all joints at 0 gives (0, 0, 0.479), the straight-up home pose.
The -90° offset in θ2 makes the arm point up at q2 = 0.

### Inverse kinematics (analytical, `kinematics.inverse`)

1. **Yaw:** `q1 = atan2(y, x)`. On the Z axis the yaw is arbitrary, so 0 is used.
2. **Reduce to a plane:** work in (ρ, z) with ρ = √(x² + y²), measured from joint 2 at height 0.171 m.
3. **Gripper angle:** 4 joints but only 3 position constraints, so the gripper angle φ (from vertical) is
   searched from 180° (pointing down) to 0° in 15° steps, and the first valid one is used.
4. **Wrist centre:** `W = (ρ - 0.11·sin φ, z - 0.11·cos φ - 0.171)`.
5. **Elbow:** `cos q3 = (|W|² - L2² - L3²) / (2·L2·L3)`. If |cos q3| > 1 the point is unreachable.
   Both signs of q3 (elbow up and down) are tried.
6. **Shoulder:** `q2 = atan2(Wρ, Wz) - atan2(L3·sin q3, L2 + L3·cos q3)`.
7. **Wrist:** `q4 = φ - q2 - q3`.

A solution is accepted only if all joints are within their limits and the elbow, wrist and tip stay above
the working plane. Otherwise the next option is tried, and if none works the pose is reported unreachable.
The arm can also lean backwards (`q1` rotated by 180°, ρ negative) when the limits allow it.

Because of the extra joint, `IK(FK(θ))` returns a solution that reaches the same point, which is not always the
same θ. `FK(IK(p)) = p` holds exactly.

## How the action works

For each phase the server publishes a 20-point trajectory (smooth start and stop, duration set by the
largest joint change at 1 rad/s) to `/arm_controller/joint_trajectory`, then reads `/joint_states`, computes
the tip position with FK and publishes feedback every 0.1 s. A target counts as reached when the tip is within
10 mm of it (3 readings in a row), or when the gripper is within 2 mm of its target. A phase that does not
finish within 30 s aborts the goal. Cancelling the goal stops the arm where it is.

The Gazebo side uses the built-in `JointTrajectoryController` and `JointStatePublisher` systems from the URDF,
so `ros2_control` is not needed.

## Bonus: MoveIt 2

The same arm can be planned and executed with MoveIt 2. The original `/pick_and_place` server is
unchanged; MoveIt runs next to it.

```bash
sudo apt install ros-jazzy-moveit
colcon build && source install/setup.bash
ros2 launch robot_arm moveit.launch.py
```

```
RViz2 MotionPlanning ─┐
/moveit_pick_and_place ┴► move_group (OMPL + KDL IK) ─► FollowJointTrajectory actions
                                                         └► trajectory_adapter ─► /arm_controller/joint_trajectory ─► Gazebo
Gazebo ─► /joint_states ─► move_group, robot_state_publisher
```

- `urdf/arm.urdf` got a `tool_tip` frame (fixed, 11 cm along the end effector) so MoveIt plans for the gripper tip.
- `config/arm.srdf` defines the planning groups `arm` (joint1..joint4, base_link to tool_tip) and `gripper`
  (gripper_joint), the states `home`, `open`, `closed`, and disables collision checks between neighbouring links.
- `config/kinematics.yaml` uses KDL with `position_only_ik`, because 4 joints cannot also set the orientation.
- `config/joint_limits.yaml` gives the speed and acceleration limits used to time the path.
- `config/moveit_controllers.yaml` sends paths to `/arm_controller/follow_joint_trajectory` and
  `/gripper_controller/follow_joint_trajectory`. `trajectory_adapter.py` serves both and publishes the path on
  `/arm_controller/joint_trajectory`, then waits until `/joint_states` shows the joints at the end of the path.
- In RViz2 use the MotionPlanning panel: drag the marker at the tip, then press Plan & Execute.
- Action `/moveit_pick_and_place` takes the same `PickAndPlace` goal and returns the same feedback and result:

```bash
ros2 action send_goal /moveit_pick_and_place robot_arm/action/PickAndPlace \
"{pick_pose: {position: {x: 0.1, y: 0.0, z: 0.2}, orientation: {w: 1.0}},
  drop_pose: {position: {x: 0.2, y: 0.1, z: 0.05}, orientation: {w: 1.0}}}" --feedback
```

For each arm phase it sends MoveIt a goal "tool_tip within 5 mm of this point"; MoveIt solves the IK, plans and
executes. If MoveIt's numerical IK fails for a pose, run `ros2 launch robot_arm moveit.launch.py analytic_ik:=true`:
the server then sends MoveIt the joint angles from `kinematics.inverse` and MoveIt only plans and executes.
MoveIt does not know about the floor, so the planned path is not checked against the working plane.
