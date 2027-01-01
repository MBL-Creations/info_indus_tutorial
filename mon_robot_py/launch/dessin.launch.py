import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('mon_robot_py')
    return LaunchDescription([
        DeclareLaunchArgument('forme', default_value='etoile'),
        DeclareLaunchArgument('taille', default_value='60.0'),
        # ros2_control + five_bar_ik + five_bar_passive + RViz
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'five_bar_sim.launch.py'))),
        Node(package='mon_robot_py', executable='dessin', output='screen',
             parameters=[{'forme': LaunchConfiguration('forme'),
                          'taille': LaunchConfiguration('taille')}]),
    ])
