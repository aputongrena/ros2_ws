# ROS2 Day 23 挖空练习指南

> 导航：**Day 23 指南** · [Day 23 答案](day23_hints_and_faq.md) · [Day 24](day24_practice_guide.md) · [Day 25](day25_practice_guide.md) · [总手册与架构图](day23_25_handbook_and_faq.md) · [离线复习台](day23_25_study_hub.html)  
> 配套骨架文件：`src/jazzy_cpp_smoke/src/patrol_day23_template.cpp`  
> 参考基线：`src/jazzy_cpp_smoke/src/patrol_node.cpp`（**请勿覆盖原文件**，保持 Day 22 闭环可随时编译运行）

## 1. 练习目标

在 Day 22 四点顺序巡逻的基础上，独立手写补齐 **3 个工程化增强能力**：

1. **实时进度反馈（`feedback`）**：导航途中通过普通回调函数持续打印距离目标点的剩余距离（并做节流避免终端刷屏）。
2. **单点超时取消保护**：某个点位长时间无法到达时，不无限死等，而是主动向 Nav2 发送取消请求并跳往下一个点位。
3. **多轮循环巡逻与统计汇总**：按设定轮数循环执行整条路线，支持 `Ctrl+C` 优雅退出，并在结束时输出成功 / 超时取消 / 失败计数。

> 默认情况下，`patrol_day23_template.cpp` **没有加入** `CMakeLists.txt`，不会影响原有 `colcon build`。写完所有 TODO 后再参考本文第 4 节接入编译测试。

---

## 2. 六处 TODO 设计思路与验收标准

### TODO(Day23) #1：`jindu_huidiao` 进度回调与打印节流

- **涉及位置**：`jindu_huidiao(...)` 函数体
- **设计思路**：
  1. 回调频率较高，如果每帧都 `std::cout`，终端会被刷满，不方便观察状态切换。
  2. 使用 `std::chrono::steady_clock::now()` 计算距上次打印 `shangci_dayin` 的间隔（注意：`steady_clock` 不受系统校时影响，适合控制终端输出节奏）。
  3. 仅当间隔 `>= dayin_jiange` 秒（或第一次收到反馈）时，读取 `fankui->distance_remaining`（单位：米，来自 `nav2_msgs/action/NavigateToPose` 的 `Feedback` 定义），用 `std::fixed` + `std::setprecision(2)` 友好打印，然后立刻更新 `shangci_dayin`。
- **验收标准**：
  - 小车行驶过程中，终端大约每秒输出 1 行剩余距离，且数值随靠近目标点总体递减。
  - 每次切换新巡逻点时，第一条反馈能立即打印出来。
  - 编译时无未使用参数或类型转换警告。

### TODO(Day23) #2：绑定普通函数回调并发送导航目标

- **涉及位置**：`main()` 内 `GoalHandle::SharedPtr jieshou_qi;` 下方
- **设计思路**：
  1. 在 `rclcpp_action` 中，`rclcpp_action::Client<Nav>::SendGoalOptions` 结构体包含 `feedback_callback` 成员，其类型兼容直接赋值两参数普通函数 `jindu_huidiao`（**不需要 lambda，也不需要 `std::bind`**）。
  2. 调用 `kehu->async_send_goal(...)` 时把目标 `mubiao` 和选项 `xuanxiang` 一起传入（注意长参数调用遵循“每参数一行、闭括号单独换行”）。
  3. 用 `rclcpp::spin_until_future_complete(...)` 等待目标受理结果；只有确认受理 `future` 返回 `SUCCESS` 后再取回 `jieshou_qi`。
  4. 若 `jieshou_qi` 为空（被 Nav2 拒绝），打印原因、`shibai_shu++` 并 `continue` 跳过本点。
- **验收标准**：
  - 导航发出后能持续触发 `jindu_huidiao`，证明回调绑定生效。
  - 当你故意填一个墙体内的非法坐标测试时，不会崩溃，能打印拒绝信息并继续跑后面的点。

### TODO(Day23) #3：带超时的结果等待

- **涉及位置**：`auto jieguo_future=kehu->async_get_result(jieshou_qi);` 下方
- **设计思路**：
  1. Day 22 的 `patrol_node.cpp` 使用无超时版本的 `spin_until_future_complete`，如果小车被卡住，程序会一直挂起。
  2. 改用带超时参数的重载，把 `std::chrono::seconds(chaoshi_miao)` 传给第三个参数，把返回值存进 `dengdai_zhuangtai`。
  3. 注意：等待期间 `spin_until_future_complete` 仍会正常驱动 executor，因此 `jindu_huidiao` 依然会按时回调打印！
- **验收标准**：
  - 正常点位（耗时 `< chaoshi_miao`）返回 `FutureReturnCode::SUCCESS`。
  - 把 `chaoshi_miao` 临时改小（例如 `3` 秒）测试时，能在约 3 秒后准确返回 `FutureReturnCode::TIMEOUT`。

### TODO(Day23) #4：超时后主动取消目标

- **涉及位置**：`if(dengdai_zhuangtai==rclcpp::FutureReturnCode::TIMEOUT)` 分支内
- **设计思路**：
  1. 仅仅 `continue` 跳过循环是不够的——**Nav2 服务端还在继续执行上一条目标**，会与新目标冲突或造成小车乱跑。
  2. 必须调用 `kehu->async_cancel_goal(jieshou_qi)` 发送取消请求，并再用 `spin_until_future_complete` 等待取消请求本身完成（建议也给取消等待加上短超时，例如几秒，防止 Nav2 异常卡死时连取消都阻塞）。
  3. 打印清晰的超时取消提示，累加 `chaoshi_shu`，然后 `continue` 进入下一个巡逻点。
- **验收标准**：
  - 将 `chaoshi_miao` 临时改为 `3` 秒实测时，小车会在原地停下/放弃当前点位，RViz2 路径不再死追旧目标，随后立即切换去下一巡逻点。
  - 最终汇总中 `超时取消` 计数准确增加。

### TODO(Day23) #5：解析 Action 最终结果码

- **涉及位置**：`dengdai_zhuangtai!=rclcpp::FutureReturnCode::SUCCESS` 检查之后
- **设计思路**：
  1. `spin_until_future_complete` 返回 `SUCCESS` **只代表拿到了结果**，不代表导航一定成功到达！
  2. 必须进一步读取 `jieguo_future.get()` 返回结果里的 `.code`（枚举 `rclcpp_action::ResultCode`），至少区分：
     - `SUCCEEDED`：成功到达，累加 `chenggong_shu`；
     - `ABORTED`：Nav2 中止（如规划失败或受困），打印告警并累加 `shibai_shu`；
     - `CANCELED`：被外部（例如 RViz2 或其它节点）取消，打印提示并累加 `shibai_shu`；
     - 其它状态（`UNKNOWN` 等）：统一兜底打印并累加 `shibai_shu`。
  3. 进阶思考：也可以顺带打印 `jieguo.error_code`（定义见 `NavigateToPose.action` 的 Result 部分），进一步提升排障可读性。
- **验收标准**：
  - 正常到达打印成功日志，且 `chenggong_shu` 递增。
  - 在导航途中手动给一个不可达点位或触发取消时，日志能准确说出 `ABORTED` 或 `CANCELED`，不会误报“已到达”。

### TODO(Day23) #6：外层多轮循环巡逻与优雅退出

- **涉及位置**：`int lunshu=1;` 占位块处
- **设计思路**：
  1. 把现有的单轮块改成按 `lunshu` 从 `1` 跑到 `zonglunshu` 的 `for` 循环，并在循环条件里同时检查 `rclcpp::ok()`。
  2. 每轮结束可以打印一行小结（或分隔线），便于回看多轮表现。
  3. 如果想实现“Ctrl+C 时立即停下小车”的进阶效果，还可以思考在收到中断时是否需要补发取消请求。
- **验收标准**：
  - `zonglunshu=2` 时完整跑完 2 轮（共 `8` 个目标点），每轮日志边界清晰。
  - 运行中途按 `Ctrl+C`，程序能迅速跳出循环、打印统计并干净退出（不报错卡死）。

---

## 3. 自查代码风格清单

写完后对照你的个人习惯检查一遍：

- [ ] 左大括号 `{` 与语句同行
- [ ] 赋值号 `=` 两侧不加空格（如 `int lunshu=1;`）
- [ ] 长参数函数调用每个参数独占一行，闭括号 `);` 单独占一行
- [ ] 回调函数为普通函数 + 拼音命名（`jindu_huidiao`），不使用 lambda
- [ ] 关键代码行正下方写有通俗中文注释（讲清主语和作用）

---

## 4. 完成后如何编译与实测（建议步骤）

1. 完成 6 处 TODO 后，在 `src/jazzy_cpp_smoke/CMakeLists.txt` 中临时新增目标 `patrol_day23`（指向 `src/patrol_day23_template.cpp`，依赖与 `patrol_node` 相同：`rclcpp`、`rclcpp_action`、`nav2_msgs`），并加入 `install(TARGETS ...)`。
2. 在工作区编译并检查 **0 error / 0 warning**（本包开启了 `-Wall -Wextra -Wpedantic`）：
   ```bash
   cd ~/ros2_ws
   colcon build --packages-select jazzy_cpp_smoke
   source install/setup.bash
   ```
3. 启动 Day 22 相同仿真与导航环境（两个终端分别启动 `gazebo.launch.py` 与 `nav2.launch.py`），待 Nav2 节点全部 `active [3]` 后运行：
   ```bash
   ros2 run jazzy_cpp_smoke patrol_day23
   ```
4. 按下面 3 个场景完成验收：
   - **正常场景**：`zonglunshu=2`、`chaoshi_miao=45`，观察每 1 秒左右打印一次剩余距离，结束后统计 `成功=8，超时取消=0，失败/拒绝=0`。
   - **超时场景**：临时将 `chaoshi_miao=3` 并重新编译，观察是否触发超时取消并切往下一个点位，结束后 `超时取消 > 0`。
   - **中断场景**：巡逻中途按 `Ctrl+C`，观察是否干净退出。
