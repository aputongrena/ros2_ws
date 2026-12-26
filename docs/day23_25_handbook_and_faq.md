# ROS 2 Jazzy Day 23–25 中文使用手册、架构原理图与常见问题排查总览

> 导航：[Day 23 指南](day23_practice_guide.md) · [Day 23 答案](day23_hints_and_faq.md) · [Day 24](day24_practice_guide.md) · [Day 25](day25_practice_guide.md) · **总手册与架构图** · [离线复习台](day23_25_study_hub.html)

---

## 1. 这套通关包怎么用（推荐 3 步学习闭环）

把整套资料想成**“给遥控小车代驾总管（Nav2）逐步加装安全气囊的训练营”**：

| 步骤 | 推荐打开文件 / 运行命令 | 达成标准 |
| :--- | :--- | :--- |
| 第 1 步：看懂比喻与骨架 | 按顺序读 `day23_practice_guide.md` → `day24_practice_guide.md` → `day25_practice_guide.md` | 不看答案也能说出“代驾回执 / 参数安检员 / TF2 关节记事本”分别负责什么。 |
| 第 2 步：独立填 TODO 并实测 | 填完 `patrol_day23_template.cpp` / `patrol_day24_params_template.cpp` / `tf2_guard_day25_template.cpp`，临时接入 `CMakeLists.txt` 编译 | `colcon build --packages-select jazzy_cpp_smoke` 做到 **0 error / 0 warning**，完成超时、热改参数与 TF 断树故障实验。 |
| 第 3 步：自测与面试复盘 | 打开 [day23_25_study_hub.html](day23_25_study_hub.html)（纯离线浏览器双击即可）并跑 `tests/run_all_checks.py` | 留空自测 6/6，12 张 30 秒秋招闪卡全标记已掌握，自动化脚本 100% 通过。 |

> 默认情况下，3 个模板 `.cpp` 均**未加入** `src/jazzy_cpp_smoke/CMakeLists.txt`，不影响原有 Day 22 基线 `patrol_node.cpp` 编译运行。具体启用片段见各自指南末尾。

---

## 2. 全链路架构原理图（ROS 2 Jazzy + `xiaobai` 小车）

```mermaid
flowchart LR
    subgraph SIM["仿真与感知层（launch 默认 use_sim_time=True）"]
        GZ["Gazebo + ros_gz_bridge"]
        RSP["robot_state_publisher"]
    end

    subgraph NAV["Nav2 定位与代驾总管层"]
        AMCL["AMCL 定位"]
        BT["bt_navigator / navigate_to_pose"]
        CTRL["MPPI Controller + Costmap"]
    end

    subgraph CLI["客户端演进层（Day 23 -> 24 -> 25）"]
        D23["patrol_day23（节流反馈 + 超时退单 + 多轮）"]
        D24["patrol_day24（YAML + 原子参数安检回调）"]
        D25["tf2_guard_day25（TF 门禁 + 失败冷静重试）"]
        PARAM["终端 ros2 param set"]
    end

    GZ -->|"发布 /clock 与 /scan"| AMCL
    GZ -->|"发布 odom -> base_link"| BT
    RSP -->|"发布 /tf_static 与车轮 /tf"| D25
    AMCL -->|"发布 map -> odom"| D25
    BT --> CTRL

    D23 -->|"Action Goal / Cancel"| BT
    BT -->|"Feedback 剩余距离 + ResultCode"| D23

    PARAM -->|"动态修改轮数/超时/节流"| D24
    D24 -->|"Action Goal / Cancel"| BT
    BT -->|"Feedback + ResultCode"| D24

    D25 -->|"发点前 TF 体检 + 超时退单 + 冷静重试"| BT
    BT -->|"Feedback(含 number_of_recoveries)"| D25
```

---

## 3. Day 23–25 演进与极端边界防护总表

| 维度 | Day 23（超时与进度） | Day 24（YAML 与热参数） | Day 25（TF2 守卫与自愈） |
| :--- | :--- | :--- | :--- |
| 核心问题 | 不刷屏、不死等、分清到达与中止 | 不重编改路线、运行期安全调参 | 不瞎发单、定位断树与受阻可恢复 |
| 关键 API | `steady_clock`、`SendGoalOptions`、`spin_until_future_complete`、`async_cancel_goal`、`ResultCode` | `declare_parameter`、`ParameterDescriptor`、`add_on_set_parameters_callback`、`std::atomic` | `tf2_ros::Buffer`、`TransformListener(spin_thread=true)`、`lookupTransform(TimePointZero)`、`number_of_recoveries` |
| 边界防护（已自动化实测） | 空反馈忽略、`NaN`/`Inf` 距离拦截、负数距离钳制 `0.00`、非正节流间隔兜底、空路线/非正参数退出、退单中断分支 | `NaN`/`Inf` 浮点拦截（防穿透范围比较）、类型先查再取、混合非法批原子回滚、重复参数批回滚、路线坐标运行期锁定、YAML 坐标有限性校验 | 空帧名拦截、负/非有限超时钳制、零四元数与 `NaN` 平移双层拦截、门禁 `zuida_cishu<=0` 短路、`lengque_miao` 上限 `300s` 防溢出、`100ms` 切片可中断睡眠 |

---

## 4. 一键运行自动化验收与单元测试

本仓库提供无侵入验收脚本 `tests/run_all_checks.py`（不改动 `CMakeLists.txt` 或任何 ROS 2 运行配置），在 WSL（ROS 2 Jazzy 环境）执行：

```bash
source /opt/ros/jazzy/setup.bash
python3 -u /mnt/e/ros2_ws/tests/run_all_checks.py
```

脚本会依次执行 5 项校验：
1. **严格语法校验**：3 个模板 `.cpp` 与 3 份文档中的完整参考答案全部通过 `g++ -std=c++17 -Wall -Wextra -Wpedantic`（新增文件与全部参考答案开启 `-Werror`）。
2. **真实 ROS 2 Jazzy 动态库链接单元测试**：直接从 3 份 Markdown 文档抽取参考答案函数体（保证“文档即实测代码，零漂移”），覆盖 77 条极端边界断言（`NaN`/`Inf`、原子回滚、`LookupException`/`ConnectivityException`、7 组角度精确换算、零四元数等）。
3. **YAML 配置校验**：用 `PyYAML` 检验 Day 24 `patrol_params.yaml` 示例节点名、参数类型、范围与数组长度一致性。
4. **文档与离线复习台校验**：校验 Markdown 代码围栏闭合、相对链接有效，以及 `docs/day23_25_study_hub.html` 离线无外链、无障碍 ARIA / 响应式标记与 `node --check` JS 语法。
5. **全仓隐私 / IP / 密钥扫描**：确认除既有回环排查文档与 `package.xml` noreply 邮箱白名单外，其余命中数为 `0`。

---

## 5. 全阶段高频 FAQ 排查总表

| 分类 | 常见症状 / 报错 | 10 秒定位命令 | 根因与修复 |
| :--- | :--- | :--- | :--- |
| 环境 / DDS | 一直卡在 `正在等待 Nav2 导航服务上线...` | `ros2 action list` | 确认 Nav2 全部 `active [3]`；WSL2 下参考 `docs/wsl2_cyclonedds_troubleshooting.md` 排查 UDP 1472B 分片丢包。 |
| 编译 | `'SendGoalOptions' is not a member of 'Nav'` | `grep -n SendGoalOptions src/jazzy_cpp_smoke/src/*.cpp` | `SendGoalOptions` 属于 `rclcpp_action::Client<Nav>`，不是 `Nav` 消息类型。 |
| 编译 | `fatal error: tf2_ros/buffer.hpp: No such file` | 查看 `CMakeLists.txt` 的 `find_package` | 启用 Day 25 模板时按指南补上 `tf2`、`tf2_ros`（以及 `package.xml` `<depend>`）。 |
| Action | 超时打印了，小车仍继续往旧点开 | 检查超时分支是否包含 `async_cancel_goal` | 必须正式退单并短超时等待确认，不能只 `continue`。 |
| Action | 撞墙停止却打印“已到达” | 检查是否读取 `jieguo_future.get().code` | `FutureReturnCode::SUCCESS` 只是拿到回执，要再用 `ResultCode::SUCCEEDED` 判断真到达。 |
| Action | 终端被 `剩余距离` 刷屏 | 检查 `jindu_huidiao` 末尾 | 打印（含异常分支）后必须刷新 `shangci_dayin=xianzai;`。 |
| 参数 | YAML 加载后数值没变化 | `ros2 param dump /patrol_day24_node` | 检查根节点名是否为 `patrol_day24_node:`，第二层是否为双下划线 `ros__parameters:`。 |
| 参数 | `ros2 param set` 成功但回调不触发 | 检查 `add_on_set_parameters_callback` 返回值 | 返回的 `SharedPtr` 句柄必须存进变量保活，否则离开表达式立即注销。 |
| 参数 | `ParameterModifiedInCallbackException` | 检查 `canshu_huidiao` 函数体 | 禁止在回调内调 `jiedian->set_parameter(...)`，改用自身 `std::atomic` 账本。 |
| 参数 | `dayin_jiange` 传 `NaN` 居然通过校验 | 跑 `tests/run_all_checks.py` | IEEE 754 中 `NaN<0.2` 与 `NaN>10` 都是 `false`，范围判断前必须先判 `!std::isfinite(zhi)`。 |
| TF2 | `LookupException`（找不到帧） | `ros2 run tf2_tools view_frames` | 帧名拼错或 AMCL/`robot_state_publisher` 尚未发布；确认使用 `map` 与 `base_link`。 |
| TF2 | `ConnectivityException`（两段孤岛） | `ros2 run tf2_ros tf2_echo map odom` | 中间连边缺失（常见 `map -> odom` 断链），排查 AMCL 初始位姿与节点状态。 |
| TF2 | `ExtrapolationException`（时间外推） | `ros2 param get /tf2_guard_day25_node use_sim_time` | 仿真下忘加 `-p use_sim_time:=true` 或查询了 `jiedian->now()`，改为仿真时钟并用 `tf2::TimePointZero`。 |
| TF2 / 重试 | 冷静期按 `Ctrl+C` 卡好几秒 | 检查睡眠实现 | 避免整段 `sleep_for(seconds(N))`，改用 `100ms` 切片循环检查 `rclcpp::ok()`。 |
| TF2 / 重试 | 重试总打断 Nav2 自己倒车脱困 | 观察 `number_of_recoveries` | `chaoshi_miao` 别设过短（正式运行建议 45s+），给 Nav2 行为树内部恢复留足窗口。 |

---

## 6. 离线交互复习台使用与快捷键

双击打开 [day23_25_study_hub.html](day23_25_study_hub.html)（无需联网、无需启动本地服务，桌面与手机/窄分屏均可自适应）：

- `1` / `2` / `3` / `4`：切换 **Day 23 留空自测** / **Day 24 参数沙箱** / **Day 25 TF2 诊断** / **面试闪卡**
- `/`：直达高频报错表并聚焦搜索框
- `J` / `K` / `Space` / `S`：面试闪卡下切题、翻面、启动/重置 30 秒倒计时
- `T`：切换深色护眼 / 浅色高对比主题
- `?` / `Esc`：查看快捷键弹窗 / 关闭弹窗或清空搜索

---

## 7. 安全与质量复查结论

- **未触碰的基线文件**：`src/jazzy_cpp_smoke/src/patrol_node.cpp`、`src/jazzy_cpp_smoke/CMakeLists.txt`、`src/jazzy_cpp_smoke/package.xml`、`src/jazzy_cpp_smoke/launch/*`、`src/jazzy_cpp_smoke/config/*` 及全局 git config。
- **隐私与脱敏**：新增的全部文档、代码模板、测试脚本与离线网页经自动化正则扫描确认 **0 真实 IP、0 密钥/Token、0 本地用户名路径、0 个人邮箱**。
- **代码风格合规**：C++ 模板与参考答案遵循 `{` 同行、`=` 无空格、长参数每行一个且 `);` 单独换行、普通函数回调、拼音业务命名以及每行代码下方附带明确主语的中文注释。
