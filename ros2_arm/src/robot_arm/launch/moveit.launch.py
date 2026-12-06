"""Gazebo + MoveIt 2: move_group, RViz2 MotionPlanning, the trajectory adapter and the
/moveit_pick_and_place action server.

  ros2 launch robot_arm moveit.launch.py
  ros2 launch robot_arm moveit.launch.py analytic_ik:=true   # joint goals from kinematics.py
"""
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f)


def read(path):
    with open(path) as f:
        return f.read()


def generate_launch_description():
    share = get_package_share_directory('robot_arm')

    robot_description = {'robot_description': ParameterValue(
        read(share + '/urdf/arm.urdf'), value_type=str)}
    robot_description_semantic = {'robot_description_semantic': ParameterValue(
        read(share + '/config/arm.srdf'), value_type=str)}
    kinematics = {'robot_description_kinematics': load_yaml(share + '/config/kinematics.yaml')}
    joint_limits = {'robot_description_planning': load_yaml(share + '/config/joint_limits.yaml')}
    planning = {
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': load_yaml(share + '/config/ompl_planning.yaml'),
    }
    controllers = load_yaml(share + '/config/moveit_controllers.yaml')
    scene_monitor = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
    }
    sim_time = {'use_sim_time': True}

    return LaunchDescription([
        DeclareLaunchArgument('analytic_ik', default_value='false'),

        # Gazebo, ROS<->Gazebo bridge and robot_state_publisher (no plain RViz2 window)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(share + '/launch/arm.launch.py'),
            launch_arguments={'rviz': 'false'}.items()),

        # MoveIt executes paths through FollowJointTrajectory actions; this forwards them
        Node(package='robot_arm', executable='trajectory_adapter.py', output='screen'),

        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[robot_description, robot_description_semantic, kinematics,
                         joint_limits, planning, controllers, scene_monitor, sim_time]),

        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', share + '/rviz/moveit.rviz'],
             parameters=[robot_description, robot_description_semantic, kinematics,
                         joint_limits, planning, sim_time]),

        # Same PickAndPlace action as /pick_and_place, planned and executed by MoveIt
        Node(package='robot_arm', executable='moveit_pick_and_place_server.py', output='screen',
             parameters=[{'use_analytic_ik': ParameterValue(
                 LaunchConfiguration('analytic_ik'), value_type=bool)}]),
    ])
