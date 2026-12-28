import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    share = get_package_share_directory('mon_robot_py')
    urdf = xacro.process_file(os.path.join(share, 'urdf', 'five_bar.urdf.xacro'),
                              mappings={'control': 'true'}).toxml()
    controllers = os.path.join(share, 'config', 'controllers.yaml')
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[{'robot_description': urdf}, controllers],
             output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster']),
        Node(package='controller_manager', executable='spawner',
             arguments=['forward_position_controller']),
        Node(package='mon_robot_py', executable='five_bar_ik', output='screen'),
        Node(package='mon_robot_py', executable='five_bar_passive', output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'five_bar.rviz')]),
    ])
