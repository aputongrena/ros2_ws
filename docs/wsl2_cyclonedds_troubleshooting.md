# WSL2 + CycloneDDS `/scan` 丢包排障与技术复盘

> 本文档严格依据当前仓库 `gazebo.launch.py`、`nav2.launch.py`、`rviz/nav2.rviz`、`urdf/xiaobai.urdf` 及 WSL2 环境配置整理，适用于日常排查与校招面试技术讲解。

## 0. 面试 30 秒速答版（STAR 摘要）

- **情境（S）**：在 WSL2 `mirrored` 网络环境下跑 Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + Nav2 导航闭环。
- **问题（T）**：`/cmd_vel`、`/odom`、`/clock`、`/tf` 都正常，但所有 `BEST_EFFORT` 订阅者（`amcl`、`local_costmap`、`rviz2`、`ros2 topic hz`）几乎收不到 `/scan` 激光雷达数据，定位和局部代价地图异常。
- **排查与根因（A）**：一方面 WSL2 下 DDS 默认组播兼容性差；另一方面 WSL2 `mirrored` 模式下 `127.0.0.1` 回环接口会**静默丢弃超过 `1472B` 的单包 UDP 数据报**。本仓库激光雷达 `181` 采样点的一帧 `/scan` 序列化后约 **`1512B`**，而 CycloneDDS 默认 `MaxMessageSize=14720B`，会把整帧塞进单个 UDP 包发送，刚好超限约 `40B` 被静默丢弃。
- **方案与结果（R）**：`~/.bashrc` 切换 CycloneDDS 并关闭组播改走 `127.0.0.1` 单播；同时在 `gazebo.launch.py` 与 `nav2.launch.py` 中注入 `<MaxMessageSize>1400B</MaxMessageSize>` 和 `<FragmentSize>1344B</FragmentSize>`，迫使 RTPS 层将 `/scan` 分片发送，单包小于 `1472B`。修复后 RViz2 雷达点云、AMCL 定位、代价地图及 Day 22 C++ 四点自动巡逻全部稳定跑通。

---

## 1. 问题现象

启动 Gazebo 与 Nav2 后，常见症状非常具有迷惑性：

1. **小包话题正常，但 `/scan` 断流**：`/clock`、`/tf`、`/odom`、`/cmd_vel` 可以正常收发，但执行 `ros2 topic hz /scan` 时无输出或严重卡顿。
2. **`BEST_EFFORT` 订阅端收不到数据**：
   - `amcl`：无法持续拿到激光扫描进行粒子滤波更新；
   - `local_costmap`（及 `global_costmap` 的障碍层）：雷达障碍物无法稳定标记和清除；
   - `rviz2`：`LaserScan` 显示项在 `rviz/nav2.rviz` 中配置为 `Best Effort` + `Volatile`（见下方真实配置片段），界面上没有激光点云。

`src/jazzy_cpp_smoke/rviz/nav2.rviz` 中 `LaserScan` 显示项的真实 QoS 配置：

```yaml
      Topic:
        Depth: 5
        Durability Policy: Volatile
        Filter size: 10
        History Policy: Keep Last
        Reliability Policy: Best Effort
        Value: /scan
```

---

## 2. 根因拆解

本次故障由**两个叠加因素**共同造成：

### 2.1 因素一：WSL2 组播（Multicast）兼容性问题

ROS 2 默认 DDS 实现依赖组播进行节点发现与通信。在 WSL2 虚拟网络环境中，组播报文容易出现跨终端/跨进程发现不稳定、通信异常等问题，因此需要显式限定本地发现范围并切换为回环单播（`127.0.0.1`）。

### 2.2 因素二：WSL2 回环接口静默丢弃 `>1472B` 的 UDP 单包

在标准以太网 MTU `1500B` 下，单个 IPv4 UDP 数据包的最大负载为：

$$
1500\text{ B (MTU)} - 20\text{ B (IPv4 Header)} - 8\text{ B (UDP Header)} = 1472\text{ B}
$$

根据本仓库 `gazebo.launch.py` 与 `nav2.launch.py` 的真实实测说明：

- **WSL2 `mirrored` 模式下，`127.0.0.1` 会静默丢弃超过 `1472B` 的单包 UDP。**
- **CycloneDDS 默认 `MaxMessageSize=14720B`**，认为 `1512B` 远小于上限，因此不会在 DDS/RTPS 层分片，而是直接发成一个 UDP 大包。

为什么偏偏 `/scan` 出问题？来看 `src/jazzy_cpp_smoke/urdf/xiaobai.urdf` 中雷达的真实参数：

```xml
      <update_rate>10</update_rate>
      <ray>
        <scan>
          <horizontal>
            <samples>181</samples>
            <resolution>1</resolution>
            <min_angle>-1.5708</min_angle>
            <max_angle>1.5708</max_angle>
          </horizontal>
        </scan>
```

对 `sensor_msgs/msg/LaserScan` 做一次粗算：

| 字段 | 字节估算 |
| --- | --- |
| `ranges`（`float32[181]`） | `181 × 4 = 724 B` |
| `intensities`（`float32[181]`） | `181 × 4 = 724 B` |
| `header`（时间戳 + `frame_id` `"laser_link"`）+ 7 个 `float32` 标量 + 序列化头/对齐 | 约 `64 B` |
| **合计单帧大小** | **约 `1512 B`（超过 `1472 B` 约 `40 B`）** |

再加上 `BEST_EFFORT` 订阅者不触发重传补偿，单包一旦被底层静默丢弃，上层订阅端就会表现为“完全收不到 `/scan`”，而体积远小于 `1472B` 的 `/cmd_vel`、`/odom`、`/clock`、`/tf` 却能顺利通过。

```mermaid
flowchart LR
    subgraph BEFORE["修复前：默认 MaxMessageSize=14720B"]
        PUB1["ros_gz_bridge 发布 /scan (~1512B)"] -->|"整帧打成一个 UDP 包 (>1472B)"| LO1["WSL2 127.0.0.1 回环接口"]
        LO1 -->|"静默丢弃"| DROP["amcl / local_costmap / rviz2 断流"]
    end

    subgraph AFTER["修复后：MaxMessageSize=1400B + FragmentSize=1344B"]
        PUB2["ros_gz_bridge 发布 /scan (~1512B)"] -->|"RTPS 层分片 (每片 <=1344B)"| LO2["WSL2 127.0.0.1 回环接口"]
        LO2 -->|"单包 <=1472B 正常通过"| SUB2["amcl / local_costmap / rviz2 正常收帧"]
    end
```

---

## 3. 根治方案

当前工作区采用**两层配置协同**，既避免组播兼容性坑，又根治大包静默丢弃。

### 3.1 第一层：`~/.bashrc` 固定 CycloneDDS 单播与本地发现

在 WSL2 终端环境 `~/.bashrc` 中配置（已脱敏）：

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo" multicast="false"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>100</MaxAutoParticipantIndex><Peers><Peer address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
```

关键字段说明：

- `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`：限制发现范围为本机，避免局域网/虚拟网卡干扰。
- `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`：统一使用 CycloneDDS。
- `NetworkInterface name="lo" multicast="false"` + `<AllowMulticast>false</AllowMulticast>`：绑定回环接口并禁用组播。
- `<ParticipantIndex>auto</ParticipantIndex>` + `<MaxAutoParticipantIndex>100</MaxAutoParticipantIndex>` + `<Peer address="127.0.0.1"/>`：使用单播自动分配参与者端口，支持 Nav2 拉起大量节点而不冲突。

### 3.2 第二层：共享模块抽离并在 Launch 中动态注入 `MaxMessageSize` 与 `FragmentSize`

在 `src/jazzy_cpp_smoke/launch/cyclonedds_utils.py` 中集中实现 `ensure_cyclonedds_udp_cap()`，由 `gazebo.launch.py` 与 `nav2.launch.py` 通过 `importlib.util.spec_from_file_location` 按文件路径导入（避免 `ros2 launch` 直接加载脚本时出现相对导入 `ModuleNotFoundError`）。在不覆盖 `~/.bashrc` 单播配置的前提下，向 `</General>` 前补充两个标签：

```python
def ensure_cyclonedds_udp_cap():
    """保留 ~/.bashrc 中已有的 CycloneDDS 单播配置，仅补充消息分片上限。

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
```

并在构建 `LaunchDescription` 前通过 `SetEnvironmentVariable` 注入：

```python
    patched_cd_uri = _ensure_cyclonedds_udp_cap()
    if patched_cd_uri is not None:
        actions.append(SetEnvironmentVariable('CYCLONEDDS_URI', patched_cd_uri))
```

设计考量：

- **为什么是 `1400B` 和 `1344B`？** `1400B` 相比 `1472B` 留出了约 `72B` 的协议余量（覆盖 RTPS / 子消息头），`FragmentSize=1344B` 进一步保证分片数据块低于 `1400B` 并保持良好对齐，使任意 `/scan` 帧（乃至更大分辨率雷达帧）都能安全拆分成多个 `<=1472B` 的 UDP 包。
- **为什么 Gazebo 和 Nav2 两个 Launch 都要注入？** `gazebo.launch.py` 承载 `/scan` 发布端（`ros_gz_bridge`），`nav2.launch.py` 承载订阅端（`amcl`、`local_costmap`、`global_costmap`、`rviz2`）。两端统一分片上限，避免任意一侧回退到默认 `14720B`。
- **易踩小坑**：如果终端里 `RMW_IMPLEMENTATION` 未设成 `rmw_cyclonedds_cpp`（比如新开终端没 `source ~/.bashrc`），该函数会直接返回 `None` 而跳过注入。

---

## 4. 验证方法与常用 ROS2 / DDS 诊断命令清单

### 4.1 环境变量检查

```bash
echo "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
echo "ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE"
echo "CYCLONEDDS_URI=$CYCLONEDDS_URI"
```

确认输出中包含 `rmw_cyclonedds_cpp`、`LOCALHOST`、`<AllowMulticast>false</AllowMulticast>`、`<Peer address="127.0.0.1"/>`。若只跑 CLI 调试（不经 Launch），需确认分片参数或经由 `gazebo.launch.py` / `nav2.launch.py` 启动。

### 4.2 话题 QoS、频率与单帧带宽检查

```bash
# 查看 /scan 的发布者/订阅者列表与 QoS（重点关注 Reliability / Durability）
ros2 topic info /scan -v

# 验证 /scan 发布频率（urdf/xiaobai.urdf 设置 update_rate=10 Hz）
ros2 topic hz /scan

# 验证 /scan 带宽（约 1512B/帧 × 10 Hz ≈ 15 KB/s）
ros2 topic bw /scan

# 验证仿真时钟与 TF 链是否连通
ros2 topic hz /clock
ros2 run tf2_ros tf2_echo map base_link
```

### 4.3 Nav2 Lifecycle 状态检查（确认处于 `active [3]`）

```bash
# 列出当前所有节点与 Action
ros2 node list
ros2 action list -t
ros2 action info /navigate_to_pose

# 检查关键 Nav2 生命周期节点状态（期望输出: active [3]）
for n in /map_server /amcl /controller_server /planner_server /behavior_server /bt_navigator /velocity_smoother /collision_monitor; do
  echo -n "$n: "
  ros2 lifecycle get "$n"
done
```

### 4.4 常见排障对照表

| 现象 | 优先执行命令 | 判断依据 |
| --- | --- | --- |
| `/scan` 在 `topic hz` 中无输出，但 `/odom` 正常 | `ros2 topic info /scan -v` + 检查 `CYCLONEDDS_URI` | 若缺 `MaxMessageSize=1400B` / `FragmentSize=1344B`，先补齐分片配置后重启仿真与 Nav2 |
| `rviz2` 看不到激光点云 | 检查 `rviz/nav2.rviz` 中的 `Fixed Frame`（`map`）和 `LaserScan` QoS | 确认 `map -> odom -> base_link -> laser_link` TF 完整，且 QoS 匹配 |
| `patrol_node` 卡在“正在等待 Nav2 导航服务上线...” | `ros2 lifecycle get /bt_navigator`、`ros2 action list -t` | 若不是 `active [3]`，往上查 `/amcl`、`/map_server`、`/clock` 与 `/scan` 是否就绪 |
| 节点互相完全看不见 | `echo $ROS_AUTOMATIC_DISCOVERY_RANGE $RMW_IMPLEMENTATION` | 确认多终端的 `RMW_IMPLEMENTATION`、`ROS_DOMAIN_ID`、`CYCLONEDDS_URI` 完全一致 |
