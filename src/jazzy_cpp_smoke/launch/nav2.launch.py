import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def _load_cyclonedds_udp_cap():
    """按文件路径加载同目录下的共享模块，避免 ros2 launch 下相对导入报错。"""
    helper_path = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        'cyclonedds_utils.py',
    )
    spec = importlib.util.spec_from_file_location(
        'jazzy_cpp_smoke_cyclonedds_utils',
        helper_path,
    )
    if spec is None or spec.loader is None:
        raise RuntimeError(f'无法加载共享模块：{helper_path}')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.ensure_cyclonedds_udp_cap


_ensure_cyclonedds_udp_cap = _load_cyclonedds_udp_cap()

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
