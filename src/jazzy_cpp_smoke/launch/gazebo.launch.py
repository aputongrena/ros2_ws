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
    pkg_dir = get_package_share_directory('jazzy_cpp_smoke')
    urdf_file = os.path.join(pkg_dir, 'urdf', 'xiaobai.urdf')
    world_file = os.path.join(pkg_dir, 'worlds', 'xiaobai_world.sdf')
    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    # 0. 让 Gazebo 认得 package:// 网格：URDF 里的 package:// 会被 sdformat 改写成
    #    model://<包名>/meshes/xxx，解析时按 GZ_SIM_RESOURCE_PATH 逐级查找。
    #    install/share 目录的「上一级」即 .../install/jazzy_cpp_smoke/share
    share_parent = os.path.dirname(pkg_dir)
    existing = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    gz_resource_path = share_parent + (':' + existing if existing else '')

    # 1. 启动 Gazebo Harmonic 3D 物理世界（-r 自动开始仿真）
    #    世界文件自带地面、太阳、障碍墙，以及 sensors 系统（雷达要靠它才出数据）
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-r ' + world_file}.items()
    )

    # 2. 广播小车图纸
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True,
        }]
    )

    # 3. 把小车投放到 Gazebo 地面上
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'xiaobai', '-z', '0.15']
    )

    # 4. 架起 ROS2 与 Gazebo 的桥梁：速度指令、里程计、激光雷达
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
         '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
         '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
         # [ 方向 = GZ -> ROS：仿真时钟（所有 use_sim_time 节点依赖 /clock）
         '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
         # 差速插件 odom->base_link 的 TF（gz.msgs.Pose_V -> TFMessage）
         '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V']
    )

    actions = [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', gz_resource_path),
    ]
    patched_cd_uri = _ensure_cyclonedds_udp_cap()
    if patched_cd_uri is not None:
        actions.append(SetEnvironmentVariable('CYCLONEDDS_URI', patched_cd_uri))
    actions.extend([gazebo, rsp, spawn, bridge])
    return LaunchDescription(actions)
