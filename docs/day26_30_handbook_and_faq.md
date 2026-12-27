# ROS 2 Jazzy Day 26–30 中文使用手册、Nav2 底层架构图与常见问题排查总览

> 导航：[Day 26](day26_practice_guide.md) · [Day 27](day27_practice_guide.md) · [Day 28](day28_practice_guide.md) · [Day 29](day29_practice_guide.md) · [Day 30](day30_practice_guide.md) · **总手册与架构图** · [离线复习台](day26_30_study_hub.html)

---

## 1. 这套 Day 26–30 进阶通关包解决什么问题

如果说 Day 23–25 是教你**“把 Nav2 当黑盒安全用起来”**，那么 Day 26–30 就是直接**掀开 Nav2 引擎盖，把面试最爱拷打的五大底层工程支柱逐个手写拆解**：

| 阶段 | 配套模板（`src/jazzy_cpp_smoke/src/`） | 配套指南与参考实现 | 核心工程考点 |
| :--- | :--- | :--- | :--- |
| Day 26 | `lifecycle_day26_template.cpp` | [day26_practice_guide.md](day26_practice_guide.md) | `LifecycleNode` 四态总闸、`LifecyclePublisher`、异常回滚与停机零速刹车 |
| Day 27 | `action_server_day27_template.cpp` | [day27_practice_guide.md](day27_practice_guide.md) | `rclcpp_action::Server` 接单校验、单活抢占、周期 Feedback、Cancel 急停 |
| Day 28 | `executor_day28_template.cpp` | [day28_practice_guide.md](day28_practice_guide.md) | `MultiThreadedExecutor`、`MutuallyExclusive` vs `Reentrant` 防死锁隔离 |
| Day 29 | `ringbuffer_day29_template.cpp` | [day29_practice_guide.md](day29_practice_guide.md) | 智能指针、移动语义 `std::move`、有界线程安全 `RingBuffer<T>` 与零拷贝 |
| Day 30 | `mini_nav2_day30_template.cpp` | [day30_practice_guide.md](day30_practice_guide.md) | 四合一迷你 Nav2 闭环内核（Lifecycle + 抢占状态机 + 回调组 + 安全急停） |

> 严格基线保护：Day 1–25 全部已有验收文件、`src/jazzy_cpp_smoke/CMakeLists.txt`、`src/jazzy_cpp_smoke/package.xml`、`tests/run_all_checks.py` 及 `README.md` 均**零修改**。

---

## 2. 全链路 Nav2 底层核心架构原理图（Mermaid）

```mermaid
flowchart TB
    subgraph MGR["管控与生命周期层 (Day 26)"]
        LM["lifecycle_manager / 外部触发"]
        LC["LifecycleNode 状态机\nUnconfigured -> Inactive -> Active -> Finalized"]
        ER["ErrorProcessing -> on_error 安全回滚"]
    end

    subgraph EXE["并发调度层 (Day 28)"]
        MTE["MultiThreadedExecutor (4 线程)"]
        G1["leida_zu_ (MutuallyExclusive 高频雷达组)"]
        G2["renwu_zu_ (MutuallyExclusive 任务控制组)"]
        G3["Reentrant 组 (高并发重入 + mutex 保护)"]
    end

    subgraph DATA["高频传感器零拷贝层 (Day 29)"]
        SRC["LaserScan 生产端 (std::make_unique)"]
        RB["RingBuffer<ScanPtr> (预分配固定容量)\n满队覆写最老帧 + 取最新清旧积压"]
    end

    subgraph ACT["抢占式导航与安全闭环层 (Day 27 + Day 30)"]
        AS["Action Server\nhandle_goal / handle_cancel / handle_accepted"]
        FSM["迷你 Nav2 状态机\nIDLE / NAVIGATING / CANCELING / ESTOP / ERROR"]
        LP["LifecyclePublisher /cmd_vel\n(停用/取消/失联/近障强制归零)"]
    end

    LM -->|"configure / activate / deactivate / cleanup / shutdown"| LC
    LC -.->|"ERROR"| ER
    ER -.->|"SUCCESS 回 Unconfigured / FAILURE 锁 Finalized"| LC
    MTE --> G1
    MTE --> G2
    MTE --> G3
    G1 --> SRC
    SRC -->|"std::move 零拷贝移交所有权"| RB
    G2 --> AS
    AS -->|"接单校验 / 抢占序号 / 取消请求"| FSM
    RB -->|"最新有效障碍距离与时间戳"| FSM
    LC -.->|"Active 才放行接单与发布"| FSM
    FSM --> LP
```

---

## 3. Day 26–30 边界防护与极端测试矩阵

| 维度 | 正常主路径 | 极端边界与故障注入防护（已由 Jazzy 动态库单测实证） |
| :--- | :--- | :--- |
| Day 26 生命周期 | `Unconfigured → Inactive → Active → Inactive → Unconfigured → Finalized` | 未配置禁激活、未激活 `publish()` 拦截、`on_configure` 软失败回退 `Unconfigured`、`on_configure` `ERROR` 跳 `on_error` 回收、`on_error` 不可恢复锁死 `Finalized`、`on_activate` 失败停留在 `Inactive`、`on_cleanup` 失败保留 `Inactive`、`Active` 直关机自动先刹车、`Finalized` 拒复活、重复配置零泄漏 |
| Day 27 抢占 Action | 接单校验 → 周期 Feedback → 到站 `SUCCEEDED` | 空目标拒绝、空 `frame_id`/非 `map` 拒绝、`NaN`/`Inf` 坐标拦截、超 `[-20, 20]` 边界拒绝、零/非有限四元数拒绝、单活抢占递增序号且旧单退出不误清 `you_renwu`、主动取消先急停归零、`NaN` 剩余距离按中断处理、真实 ROS 2 Jazzy Action Server/Client 回环验证 |
| Day 28 执行器并发 | 双 `MutuallyExclusive` 隔离并行 | 8 种 `(单线程, 同组互斥, 可重入)` 死锁真值表全覆盖、单互斥组实测并发峰值 `==1`、隔离双互斥组实测并发峰值 `>=2`、`Reentrant` 组实测并发峰值 `>=2` 且互斥锁保护共享 `vector` 零丢失、CAS 并发峰值更新多线程压测 |
| Day 29 零拷贝缓冲 | `unique_ptr` 移动入队 → FIFO/最新出队 | 零容量兜底钳制为 `1`、移动后源指针置 `nullptr`、入队前后裸地址全等（零字节复制实证）、满队覆写淘汰最老帧并精准累计丢帧、`duchu_zuixin_qingkong` 跳过旧帧并计丢帧、空队返回 `std::nullopt`、`qingkong` 保留丢帧计数、升格 `shared_ptr<const T>` 零拷贝、`NaN`/`Inf`/越界激光点过滤、多线程生产-消费守恒压测 |
| Day 30 迷你 Nav2 | `Active` 接单 → 雷达健康巡航 → 到站回 `IDLE` | 双回调组地址不等、未激活禁接单且强制零速、非有限/越界/越范围超时拒单、单活抢占递增计数、任务超时锁存 `ESTOP`、无雷达/全 `NaN` 雷达/雷达过期 `>1.0s`/时间倒流全部锁存 `ESTOP`、近障 `<0.35m` 急停锁存、危险条件未解除前 `fuwei_jiting()` 拒解锁、安全后才解锁回 `IDLE`、`CANCELING` 刹车退回 `IDLE`、停用/清理/关机/报错全路径归零刹车 |

---

## 4. 一键运行自动化验收与单元测试

本阶段新增独立验收脚本 `tests/run_day26_30_checks.py`（不修改原有 `tests/run_all_checks.py`），在 WSL（ROS 2 Jazzy 环境）执行：

```bash
source /opt/ros/jazzy/setup.bash
python3 -u /mnt/e/ros2_ws/tests/run_day26_30_checks.py
```

同时可回归跑原有 Day 23–25 验收套件（确保零回归）：

```bash
source /opt/ros/jazzy/setup.bash
python3 -u /mnt/e/ros2_ws/tests/run_all_checks.py
```

`tests/run_day26_30_checks.py` 自动执行 4 大关卡：
1. **严格语法校验**：5 份模板 `.cpp` + 5 份指南中的完整参考实现全部开启 `g++ -std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only` 零警告通过。
2. **真实 ROS 2 Jazzy 动态库链接单测**：直接从 Markdown 指南抽取 5 份参考实现（零漂移），链接 `librclcpp`、`librclcpp_lifecycle`、`librcl_lifecycle`、`librclcpp_action`、`liblifecycle_msgs__rosidl_typesupport_cpp`、`libsensor_msgs__rosidl_typesupport_cpp`、`libgeometry_msgs__rosidl_typesupport_cpp`、`libnav2_msgs__rosidl_typesupport_cpp` 等真实库，开启 `-Wall -Wextra -Wpedantic -Werror` 编译并运行新增单元测试。
3. **文档与离线复习台校验**：校验全部 Day 26–30 Markdown 代码围栏闭合、相对链接有效、Mermaid 图表存在，以及 `docs/day26_30_study_hub.html` 零外链离线、ARIA / 响应式 / 减动效标记与 `node --check` JS 语法零报错。
4. **全仓脱敏扫描**：扫描所有跟踪与未跟踪非忽略文件，确保未允许的 IP、密钥、Token、私钥头、本地用户路径与邮箱命中数为 `0`。

---

## 5. 全阶段高频报错与面试排障总表

| 模块 | 高频症状 / 面试深水坑 | 根因剖析 | 工程级解决方案 |
| :--- | :--- | :--- | :--- |
| Day 26 | 停用节点后小车还在滑行 | 仅关闭了 `LifecyclePublisher`，底盘仍保速执行上一帧指令 | `on_deactivate` / `on_shutdown` / `on_error` 必须在关闸前先发一帧零速 `Twist` |
| Day 26 | `ERROR` 后节点变 `Finalized` 无法重启 | `on_error` 返回了 `FAILURE` | 可清理恢复时返回 `SUCCESS` 回 `Unconfigured`，仅硬件永久故障才锁死 `Finalized` |
| Day 27 | `Cancel` 请求发了却返回 `SUCCEEDED` | `handle_cancel` 只返回 `ACCEPT`，工作循环未查 `is_canceling()` | 回调内先急停，循环每拍检查 `is_canceling()` 并调 `canceled(result)` |
| Day 27 | 旧任务被抢占退出后状态异常 | 旧线程无条件将 `you_renwu=false` | 必须校验 `dangqian_xuhao==ben_xuhao` 后才清活跃标记 |
| Day 28 | 多线程执行器下依然同步等待死锁 | 发起方与服务回调还在同一个默认 `MutuallyExclusive` 组 | 拆成不同 `MutuallyExclusive` 组或改为异步回调，禁止同互斥组同步 wait |
| Day 28 | 切 `Reentrant` 后偶发段错误 | 多个并发回调无锁写同一 `std::vector` | 标量用 `std::atomic`，容器与复合状态必须用 `std::lock_guard<std::mutex>` |
| Day 29 | 移动 `unique_ptr` 后崩溃 | `std::move` 后继续访问已置空的源指针 | 移交后禁读源对象；需先分析再转交时先借用 `const ScanPtr&` |
| Day 29 | 环形缓冲取最新槽位下标越界 | `(wei_-1)%rongliang_` 在 `wei_==0` 时无符号下溢 | 改写为 `(wei_+rongliang_-1)%rongliang_` |
| Day 30 | 雷达全 `NaN` 居然放行开车 | `NaN<0.35` 为 `false` 绕过避障判断 | 先过滤非有限点，若无有效点或帧延迟 `>1.0s` 立即触发锁存 `ESTOP` |
| Day 30 | 急停解除瞬间原地抖动冲出 | 障碍刚被遮挡就自动切回 `NAVIGATING` | 锁存 `ESTOP` 持续零速，仅允许通过体检的显式 `fuwei_jiting()` 回到 `IDLE` |

---

## 6. 离线交互复习台快捷键指南

双击打开 [day26_30_study_hub.html](day26_30_study_hub.html)（纯静态单文件、零外部网络请求、自适应桌面与窄屏）：

- `1` / `2` / `3` / `4` / `5`：切换 **Day 26 状态机模拟器** / **Day 27 Action 抢占模拟器** / **Day 28 回调组沙箱** / **Day 29 RingBuffer 可视化** / **Day 30 闭环 & 面试闪卡**
- `/`：跳至高频报错检索框
- `J` / `K` / `Space` / `S`：面试闪卡切题、翻面、启动/重置 30 秒倒计时
- `T`：切换深色护眼 / 浅色高对比主题
- `?` / `Esc`：打开快捷键帮助 / 关闭弹窗或清空搜索
