import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('jazzy_cpp_smoke')

    slam_params_file = os.path.join(pkg_share, 'config', 'slam_params.yaml')
    rviz_config_file = os.path.join(pkg_share, 'rviz', 'slam.rviz')

    # 1. slam_toolbox 异步在线建图（mapping 模式由参数文件指定）
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('slam_toolbox'),
                'launch',
                'online_async_launch.py',
            )
        ),
        launch_arguments={
            'slam_params_file': slam_params_file,
            'use_sim_time': 'true',
        }.items(),
    )

    # 2. 预配 rviz2：Fixed Frame=map，显示 Map / LaserScan / RobotModel / TF
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        slam_toolbox,
        rviz2,
    ])
