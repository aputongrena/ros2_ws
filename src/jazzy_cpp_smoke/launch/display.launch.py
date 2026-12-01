import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory('jazzy_cpp_smoke')
    urdf_file = os.path.join(pkg_dir, 'urdf', 'xiaobai.urdf')
    rviz_file = os.path.join(pkg_dir, 'rviz', 'xiaobai.rviz')
    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}]
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_file]
        )
    ])
