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
