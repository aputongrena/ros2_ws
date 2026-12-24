import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def _ensure_cyclonedds_udp_cap():
    """保留 ~/.bashrc 里已有的 CycloneDDS 单播配置，仅补充消息分片上限。

    WSL2 mirrored 模式下 127.0.0.1 会静默丢弃超过 1472B 的单包 UDP，
    CycloneDDS 默认 MaxMessageSize=14720B 会导致 /scan（约 1512B）在
    BEST_EFFORT 订阅端（AMCL、代价地图、RViz2、topic hz）完全丢包。
    """
    uri = os.environ.get('CYCLONEDDS_URI', '')
    if os.environ.get('RMW_IMPLEMENTATION') != 'rmw_cyclonedds_cpp':
        return None
    if '</General>' in uri:
        tags = ''
        if '<MaxMessageSize>' not in uri:
            tags += '<MaxMessageSize>1400B</MaxMessageSize>'
        if '<FragmentSize>' not in uri:
            tags += '<FragmentSize>1344B</FragmentSize>'
        if not tags:
            return None
        return uri.replace('</General>', tags + '</General>', 1)
    if not uri:
        return (
            '<CycloneDDS><Domain><General>'
            '<MaxMessageSize>1400B</MaxMessageSize>'
            '<FragmentSize>1344B</FragmentSize>'
            '</General></Domain></CycloneDDS>'
        )
    return None

def generate_launch_description():
    pkg_share = get_package_share_directory('jazzy_cpp_smoke')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    map_file = os.path.join(pkg_share, 'maps', 'xiaobai_room.yaml')
    params_file = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    # 使用本包定制并安装的 RViz 配置（居中放大视图 + 显示 RobotModel）
    default_rviz_config = os.path.join(pkg_share, 'rviz', 'nav2.rviz')
    bringup_launch_file = os.path.join(
        nav2_bringup_share, 'launch', 'bringup_launch.py'
    )

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(bringup_launch_file),
        launch_arguments={
            'map': map_file,
            'use_sim_time': 'true',
            'params_file': params_file,
            'autostart': 'true',
        }.items(),
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', default_rviz_config],
        parameters=[{'use_sim_time': True}],
    )

    actions = []
    patched_cd_uri = _ensure_cyclonedds_udp_cap()
    if patched_cd_uri is not None:
        actions.append(SetEnvironmentVariable('CYCLONEDDS_URI', patched_cd_uri))
    actions.extend([
        nav2_bringup,
        rviz2,
    ])
    return LaunchDescription(actions)
