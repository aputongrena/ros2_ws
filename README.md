# ros2_ws

基于 **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + Nav2** 的移动机器人 C++ 学习与工程实践工作区（`colcon` workspace）。主功能包 `jazzy_cpp_smoke` 已打通 **Gazebo 物理仿真 → 激光雷达三向自动绕障 → Slam Toolbox 2D 建图 → Nav2 全自主导航 → C++ Action 多点自动巡逻** 的完整闭环，并沉淀了 WSL2 + CycloneDDS 通信排障复盘与后续挖空练习模板。

## 快捷导航

- [WSL2 + CycloneDDS `/scan` 丢包排障与复盘（面试可讲）](docs/wsl2_cyclonedds_troubleshooting.md)
- [ROS2 Day 23 挖空练习指南（反馈回调 + 超时取消 + 多轮巡逻）](docs/day23_practice_guide.md)

## 运行环境

| 项目 | 版本 / 说明 |
| --- | --- |
| 操作系统 | Ubuntu 24.04 LTS（WSL2） |
| ROS 版本 | ROS 2 Jazzy |
| 物理仿真 | Gazebo Harmonic（`ros_gz_sim`、`ros_gz_bridge`、`ogre2`） |
| 建图 / 导航 | `slam_toolbox`、`nav2_bringup`（`AMCL` + `NavfnPlanner` + `MPPIController` + `collision_monitor`） |
| 语言与构建 | C++17、`ament_cmake`、`CMake >= 3.8`、`colcon` |
| DDS 中间件 | CycloneDDS（`rmw_cyclonedds_cpp`，单播 + `1400B` 分片上限） |
| 主要依赖 | `rclcpp`、`rclcpp_action`、`nav2_msgs`、`sensor_msgs`、`geometry_msgs`、`std_msgs` |

## 阶段演进表

| 阶段 | 核心能力 | 对应文件 / 节点 | 关键结果 |
| --- | --- | --- | --- |
| 基础通信与模型可视化 | 最小 ROS 2 节点、话题发布、URDF 3D 车身显示 | `hello_node.cpp`、`robot_publisher.cpp`、`robot.launch.py`、`display.launch.py`、`urdf/xiaobai.urdf` | 跑通 `colcon build`、话题通信、Launch 启动与 RViz2 模型显示 |
| 激光雷达三向自动绕障 | Gazebo 物理仿真 + `/scan` 前/左/右三向测距决策 + 状态去重日志 | `gazebo.launch.py`、`worlds/xiaobai_world.sdf`、`src/robot_node.cpp` | 节点 `jiedian` 订阅 `/scan`、发布 `/cmd_vel`，遇墙自动比较左右空旷度转向绕行 |
| Slam Toolbox 室内建图 | 10m × 10m 封闭室内不对称障碍物场景 + 异步在线 2D 建图与地图保存 | `slam.launch.py`、`config/slam_params.yaml`、`rviz/slam.rviz`、`maps/xiaobai_room.*` | 完成建图并输出 `0.05 m` 分辨率栅格地图（`xiaobai_room.pgm` / `.yaml`） |
| Nav2 全自主导航 | 静态地图定位（AMCL）+ 全局规划（Navfn）+ 局部控制（MPPI）+ 碰撞监控 | `nav2.launch.py`、`config/nav2_params.yaml`、`rviz/nav2.rviz` | 解决 WSL2 CycloneDDS 丢包后，支持在 RViz2 下发目标点自主避障导航 |
| C++ Action 多点自动巡逻 | C++ `rclcpp_action` 客户端顺序调用 `navigate_to_pose` 循环走 4 个巡逻点 | `src/patrol_node.cpp`、`rviz/nav2.rviz` | Day 22 闭环验证通过：自动遍历 `(2.0,2.5) → (-1.5,3.0) → (0.0,-2.5) → (0.0,0.0)` |
| Day 23 练习骨架（进行中） | 多轮循环巡逻 + `feedback` 实时打印剩余距离 + 单点超时取消保护 | `src/patrol_day23_template.cpp`、`docs/day23_practice_guide.md` | 保留 6 处核心 `TODO(Day23)` 挖空待手写，不影响原有 `colcon build` |

## 系统节点与话题 / Action 拓扑图

> 图示节点、话题与 Action 均对应本仓库真实源码、`launch/`、`config/nav2_params.yaml`、`config/slam_params.yaml` 及 ROS 2 Jazzy `nav2_bringup` 默认重映射。

```mermaid
flowchart LR
    subgraph SIM["Gazebo 仿真层 (gazebo.launch.py)"]
        GZ["gz sim (xiaobai_world.sdf)"]
        BRIDGE["ros_gz_bridge parameter_bridge"]
        RSP["robot_state_publisher"]
    end

    subgraph CTRL["C++ 避障与巡逻节点 (jazzy_cpp_smoke)"]
        AVOID["robot_node (节点名: jiedian)"]
        PATROL["patrol_node (Action Client)"]
    end

    subgraph SLAM["建图模式 (slam.launch.py)"]
        SLAMNODE["slam_toolbox (online_async)"]
        RVIZ_SLAM["rviz2 (slam.rviz)"]
    end

    subgraph NAV2["自主导航模式 (nav2.launch.py)"]
        MAPSRV["map_server (xiaobai_room.yaml)"]
        AMCL["amcl"]
        BT["bt_navigator"]
        PLAN["planner_server (NavfnPlanner)"]
        CTRLSRV["controller_server (MPPIController)"]
        BEHAV["behavior_server"]
        SMOOTH["velocity_smoother"]
        CMON["collision_monitor"]
        RVIZ_NAV["rviz2 (nav2.rviz)"]
    end

    GZ -->|"gz 话题 /scan /odom /clock /tf"| BRIDGE
    BRIDGE -->|"Twist /cmd_vel"| GZ
    RSP -->|"/robot_description & /tf_static"| RVIZ_SLAM
    RSP -->|"/robot_description & /tf_static"| RVIZ_NAV
    BRIDGE -->|"/clock (use_sim_time)"| SLAMNODE
    BRIDGE -->|"/clock (use_sim_time)"| NAV2
    BRIDGE -->|"/tf (odom→base_link)"| SLAMNODE
    BRIDGE -->|"/tf (odom→base_link)"| AMCL
    BRIDGE -->|"/odom"| BT
    BRIDGE -->|"/odom"| SMOOTH

    BRIDGE -->|"/scan (LaserScan)"| AVOID
    AVOID -->|"/cmd_vel (Twist)"| BRIDGE

    BRIDGE -->|"/scan (LaserScan)"| SLAMNODE
    SLAMNODE -->|"/map & map→odom TF"| RVIZ_SLAM
    BRIDGE -->|"/scan (LaserScan)"| RVIZ_SLAM

    MAPSRV -->|"/map (Transient Local)"| AMCL
    MAPSRV -->|"/map"| PLAN
    MAPSRV -->|"/map"| RVIZ_NAV
    BRIDGE -->|"/scan (LaserScan)"| AMCL
    BRIDGE -->|"/scan (LaserScan)"| PLAN
    BRIDGE -->|"/scan (LaserScan)"| CTRLSRV
    BRIDGE -->|"/scan (LaserScan)"| CMON
    BRIDGE -->|"/scan (Best Effort)"| RVIZ_NAV

    AMCL -->|"/particle_cloud & map→odom TF"| RVIZ_NAV
    RVIZ_NAV -->|"/initialpose"| AMCL

    PATROL -->|"Action: /navigate_to_pose"| BT
    BT -->|"规划请求"| PLAN
    BT -->|"控制请求"| CTRLSRV
    BT -->|"恢复动作"| BEHAV
    PLAN -->|"/plan"| RVIZ_NAV
    CTRLSRV -->|"/local_plan"| RVIZ_NAV
    CTRLSRV -->|"/cmd_vel_nav"| SMOOTH
    BEHAV -->|"/cmd_vel_nav"| SMOOTH
    SMOOTH -->|"/cmd_vel_smoothed"| CMON
    CMON -->|"/cmd_vel (Twist)"| BRIDGE
```

## 目录结构

```text
ros2_ws/
├── README.md                              # 工作区总览与启动文档
├── run.sh                                 # 快速编译并直接运行 robot_node（不含 Gazebo）
├── .gitignore                             # 忽略 build/ install/ log/ .vscode/ __pycache__/ 等
├── .gitattributes                         # 统一 LF 行尾
├── .jazzy-desktop.bashrc                  # 桌面快捷方式环境初始化脚本
├── docs/
│   ├── wsl2_cyclonedds_troubleshooting.md # WSL2 + CycloneDDS 丢包排障复盘
│   └── day23_practice_guide.md            # Day 23 挖空练习指导与验收标准
├── images/                                # 各阶段运行截图
├── src/
│   └── jazzy_cpp_smoke/
│       ├── CMakeLists.txt                 # 构建 4 个节点，安装资源目录
│       ├── package.xml                    # ament_cmake 包描述
│       ├── config/
│       │   ├── slam_params.yaml           # Slam Toolbox 异步建图参数
│       │   └── nav2_params.yaml           # Nav2 全栈参数（含 collision_monitor）
│       ├── launch/
│       │   ├── cyclonedds_utils.py        # 共享工具：CycloneDDS 1400B/1344B 分片上限注入
│       │   ├── robot.launch.py            # 旧版：turtlesim + robot_node
│       │   ├── display.launch.py          # URDF 模型与 RViz2 显示
│       │   ├── gazebo.launch.py           # Gazebo 仿真 + 桥接 + CycloneDDS 分片注入
│       │   ├── slam.launch.py             # Slam Toolbox + RViz2
│       │   └── nav2.launch.py             # Nav2 bringup + RViz2 + CycloneDDS 分片注入
│       ├── maps/
│       │   ├── xiaobai_room.pgm           # 室内建图栅格地图
│       │   └── xiaobai_room.yaml          # 地图元数据（分辨率 0.05m）
│       ├── meshes/
│       │   └── apollo.glb                 # 小车车身 3D 外观网格
│       ├── rviz/
│       │   ├── xiaobai.rviz               # 模型展示视图配置
│       │   ├── slam.rviz                  # 建图视图配置
│       │   └── nav2.rviz                  # 导航居中视图配置（含 RobotModel 与 /scan）
│       ├── urdf/
│       │   └── xiaobai.urdf               # 小车物理模型、gpu_lidar（181 采样点）与差速插件
│       ├── worlds/
│       │   └── xiaobai_world.sdf          # 10m x 10m 封闭室内不对称障碍物场景
│       └── src/
│           ├── hello_node.cpp             # 最小可运行节点
│           ├── robot_publisher.cpp        # 向 robot_status 发布一条测试字符串后退出
│           ├── robot_node.cpp             # 激光雷达三向自动绕障（节点名 jiedian）
│           ├── patrol_node.cpp            # Day 22 Nav2 Action 四点循环巡逻（已验证）
│           └── patrol_day23_template.cpp  # Day 23 挖空练习骨架（未加入 CMakeLists.txt）
├── build/                                 # colcon 编译产物（已忽略）
├── install/                               # colcon 安装空间（已忽略）
└── log/                                   # colcon 构建日志（已忽略）
```

## 标准构建与启动命令清单

> 以下所有命令在 **WSL2 Ubuntu 24.04 + ROS 2 Jazzy** 终端中执行，并假设 `~/.bashrc` 已配置好 ROS 2 Jazzy 与 CycloneDDS 单播参数（详见排障文档）。

### 1. 编译工作区

```bash
cd ~/ros2_ws
colcon build --packages-select jazzy_cpp_smoke
source install/setup.bash
```

### 2. 启动 Gazebo 仿真世界（所有仿真任务的前置终端）

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch jazzy_cpp_smoke gazebo.launch.py
```

### 3. 场景 A：激光雷达三向自动绕障（`robot_node`）

```bash
# 新开终端（保持 Gazebo 运行）
source ~/ros2_ws/install/setup.bash
ros2 run jazzy_cpp_smoke robot_node
```

> 说明：仓库根目录的 `./run.sh` 会执行 `colcon build --packages-select jazzy_cpp_smoke`、`source install/setup.bash` 后直接运行 `ros2 run jazzy_cpp_smoke robot_node`（不会自动拉起 Gazebo）。

### 4. 场景 B：Slam Toolbox 2D 实时建图

```bash
# 新开终端（保持 Gazebo 运行）
source ~/ros2_ws/install/setup.bash
ros2 launch jazzy_cpp_smoke slam.launch.py

# 另开终端用键盘遥控或绕障节点探索房间，完成后保存地图：
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/jazzy_cpp_smoke/maps/xiaobai_room
```

### 5. 场景 C：Nav2 全自主导航 + C++ Action 自动巡逻（Day 22 闭环）

```bash
# 终端 2（保持终端 1 的 gazebo.launch.py 运行）：启动 Nav2 与定制 nav2.rviz
source ~/ros2_ws/install/setup.bash
ros2 launch jazzy_cpp_smoke nav2.launch.py

# 终端 3：等待 Nav2 lifecycle 节点全部进入 active [3] 后，启动四点巡逻节点
source ~/ros2_ws/install/setup.bash
ros2 run jazzy_cpp_smoke patrol_node
```

### 6. 其他辅助命令

```bash
# 单独查看 URDF 小车模型
ros2 launch jazzy_cpp_smoke display.launch.py

# 最小环境验证与早期话题测试节点
ros2 run jazzy_cpp_smoke hello_node
ros2 run jazzy_cpp_smoke robot_publisher
```

## 运行效果图

### 早期控制与 Gazebo 仿真

![Day 13 自动防撞墙巡逻](images/day13.png)

![Day 16 Gazebo 物理仿真](images/day16_gazebo.png)

![Day 16 Gazebo 宽视角场景](images/day16_gazebo_wide.png)

### Slam Toolbox 2D 实时建图（Day 19）

![Day 19 Slam Toolbox 实时建图](images/day19_slam.png)

![Day 19 保存的二维室内地图](images/day19_map.png)

### Nav2 自主路径规划与绕障导航（Day 20）

![Day 20 Gazebo 导航场景](images/day20_gazebo.png)

![Day 20 Nav2 规划与代价地图](images/day20_nav2.png)

![Day 20 Nav2 到达目标点](images/day20_nav2_reached.png)

## 工程说明

- `build/`、`install/`、`log/`、`.vscode/` 及 `__pycache__/` 等产物已在 `.gitignore` 中排除，不会进入版本库。
- `patrol_day23_template.cpp` 为独立挖空练习文件，默认不加入 `CMakeLists.txt`，确保随时可以干净编译现有已验证节点。
