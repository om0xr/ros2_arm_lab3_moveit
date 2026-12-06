from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('robot_arm')
    gz_launch = get_package_share_directory('ros_gz_sim') + '/launch/gz_sim.launch.py'
    with open(share + '/urdf/arm.urdf') as f:
        urdf = f.read()

    return LaunchDescription([
        # rviz:=false skips the plain RViz2 window (moveit.launch.py opens its own)
        DeclareLaunchArgument('rviz', default_value='true'),

        # Gazebo
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={'gz_args': f'-r {share}/worlds/arm.sdf'}.items()),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'arm']),

        # ROS <-> Gazebo topics ("[" is Gazebo to ROS, "]" is ROS to Gazebo)
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/arm_controller/joint_trajectory@trajectory_msgs/msg/JointTrajectory'
            ']gz.msgs.JointTrajectory',
        ]),

        # TF tree and RViz2
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str),
                          'use_sim_time': True}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', share + '/rviz/arm.rviz'],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),

        # Autonomous pick-and-place (action /pick_and_place)
        Node(package='robot_arm', executable='pick_and_place_server.py', output='screen'),
    ])
