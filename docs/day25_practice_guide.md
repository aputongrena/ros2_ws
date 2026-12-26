# ROS2 Day 25 挖空练习指南：TF2 坐标监听、断树/超时排错与巡逻重试恢复

> 导航：[Day 23 指南](day23_practice_guide.md) · [Day 23 答案](day23_hints_and_faq.md) · [Day 24](day24_practice_guide.md) · **Day 25** · [总手册与架构图](day23_25_handbook_and_faq.md) · [离线复习台](day23_25_study_hub.html)  
> 配套骨架文件：`src/jazzy_cpp_smoke/src/tf2_guard_day25_template.cpp`  
> 参考基线：`src/jazzy_cpp_smoke/src/patrol_node.cpp`（**请勿覆盖原文件**，保证 Day 22 闭环随时可编译运行）  
> 启用说明：`tf2_guard_day25_template.cpp` 默认**未加入** `CMakeLists.txt`，不影响现有 `colcon build`；完成 TODO 后按本文第 9 节临时补充 TF2 依赖并编译。

---

## 1. 练习目标与大白话比喻（“遥控小车 / 代驾总管”）

Day 23 解决了“超时取消不死等”，Day 24 解决了“参数随时可调”，但真实世界的小车还会遇到两大经典坑：**“找不着自己在哪（TF 断树/超时）”** 和 **“某一段路临时卡住了（单点失败/中止）”**。

Day 25 把这两件事合起来做成一套“自带导航体检与自愈重试”的守卫节点：

| 概念 | 代驾总管大白话比喻 | 工程意义 |
| :--- | :--- | :--- |
| TF2 坐标树 | **小车的全身关节骨架表** | 回答“激光雷达相对于车中心在哪、车中心相对于地图原点在哪”。 |
| `tf2_ros::Buffer` | **带 10 秒记忆的记事本** | 存着最近一段时间的各坐标系相对位置，查询时支持按时间戳插值。 |
| `tf2_ros::TransformListener` | **趴在 `/tf` 频道听广播的助手** | 后台独立线程自动把广播抄进记事本，还不和主线程 `spin_until_future_complete` 抢人！ |
| `tf2::TimePointZero` | **问“此刻最新一帧在哪”** | 避开微小时间差导致的报错；而强行查 `jiedian->now()` 往往因为延迟几毫秒报外推错误。 |
| `LookupException` | **查无此人 / 骨头断了** | 帧名拼错（比如 `base_typo`），或 AMCL 还没启动导致 `map` 根本没出现。 |
| `ConnectivityException` | **两栋楼没修桥** | 两张坐标系都在，但中间缺了一截（比如 `map -> odom` 断了，剩 `map` 和 `odom -> base_link` 两段孤岛）。 |
| `ExtrapolationException` | **要查未来/过期的老账本** | 请求时间戳比最新 TF 还新，或仿真时钟 `use_sim_time` 没对齐！ |
| 失败冷静重试 + 跳过 | **受阻先喘口气再试，别死怼墙** | 取消旧单 → 查当前 TF 看卡在哪 → 冷静 2 秒让代价地图刷新 → 最多重试 2 次 → 仍失败就记录报告去下一站。 |
| `number_of_recoveries` | **代驾自己倒车挪了几把** | 直接来自 Nav2 反馈，一眼看出是不是小车在原地旋转/倒车脱困。 |

---

## 2. 本仓库 `xiaobai` 小车 TF2 坐标树（与 URDF / Nav2 配置一一对应）

```mermaid
graph TD
    map["map（全局地图原点）"]
    odom["odom（里程计连续原点）"]
    base_link["base_link（小车车体中心）"]
    laser_link["laser_link（激光雷达）"]
    left_wheel["left_wheel（左轮）"]
    right_wheel["right_wheel（右轮）"]
    caster_wheel["caster_wheel（万向轮）"]

    map -->|"AMCL（定位校正，可能跳变）"| odom
    odom -->|"Gazebo 差速插件（连续平滑，会漂移）"| base_link
    base_link -->|"robot_state_publisher（/tf_static）"| laser_link
    base_link -->|"robot_state_publisher（/tf）"| left_wheel
    base_link -->|"robot_state_publisher（/tf）"| right_wheel
    base_link -->|"robot_state_publisher（/tf）"| caster_wheel
```

---

## 3. TF 超时 / 断树实战排错三板斧 + 3 个故障小实验

### 排错三板斧（终端常用命令）

```bash
# 1. 把整棵 TF 树画成 PDF，一眼看出有没有断成两截、发布频率是否异常
ros2 run tf2_tools view_frames

# 2. 实时盯梢 map -> base_link 的坐标与延迟
ros2 run tf2_ros tf2_echo map base_link

# 3. 确认是否忘了开仿真时钟（本仓库 gazebo.launch.py 和 nav2.launch.py 都是 true）
ros2 param get /tf2_guard_day25_node use_sim_time
```

### 3 个故意“造故障”的练手实验（跑通正常版后再逐个试）

1. **实验 A：制造 `LookupException`（拼错帧名）**
   ```bash
   ros2 run jazzy_cpp_smoke tf2_guard_day25 --ros-args -p use_sim_time:=true -p tf_cheti_zhen:=base_typo
   ```
   **观察现象**：程序在 `dengdai_tf_jiuxu` 门禁阶段捕获 `LookupException`，明确报出“找不到帧名或断树”，重试上限后跳过，不会瞎发导航单！
2. **实验 B：制造 `ExtrapolationException`（时间戳超前 / 时钟错位）**
   - 把启动命令里的 `-p use_sim_time:=true` 故意删掉，或临时把 `lookupTransform` 第 3 个参数从 `tf2::TimePointZero` 换成 `jiedian->now()`。
   **观察现象**：会立刻触发 `ExtrapolationException`（请求时间在未来/不在缓存窗口里），加深对仿真时钟与 `TimePointZero` 的体感！
3. **实验 C：体验“失败重试 → 超上限跳过”**
   - 启动时传 `-p chaoshi_miao:=3 -p zuida_chongshi:=2 -p lengque_miao:=2`。
   **观察现象**：小车每个点约 3 秒超时 → 自动 `async_cancel_goal` 退单 → 读取当前 TF 位姿 → 冷静 2 秒 → 重试 2 次（`累计重试` 增加）→ 仍未到达则记录诊断并跳去下一个点！

---

## 4. 六处 TODO 分步提示卡与验收标准

### TODO(Day25) #1：创建 `Buffer` 与后台 `TransformListener`
- **提示**：
  ```cpp
  tf2_ros::Buffer tf_huancun(jiedian->get_clock());
  tf2_ros::TransformListener tf_jianting(tf_huancun,jiedian,true);
  ```
  - **为什么第 3 个参数 `true` 不和主线程冲突？**（ROS 2 Jazzy 源码机制）：`TransformListener` 内部新建了一个 `automatically_add_to_executor_with_node=false` 的独立 `MutuallyExclusive` 回调组，只把 `/tf`、`/tf_static` 订阅放进去用单独线程 spin，并顺带调用 `buffer_.setUsingDedicatedThread(true)` 开启超时等待能力，因此主线程照样能放心调用 `rclcpp::spin_until_future_complete(jiedian, ...)`！

### TODO(Day25) #2：分类捕获 TF2 异常查询位姿
- **提示**：调用 `tf_huancun.lookupTransform(mubiao_zhen,cheti_zhen,tf2::TimePointZero,tf2::durationFromSec(chaoshi_miao))`。
- **易踩坑**：`catch` 顺序必须**从子类到父类**——先 `LookupException`、`ConnectivityException`、`ExtrapolationException`，最后才是基类 `TransformException` 兜底！

### TODO(Day25) #3：四元数换算偏航角 `yaw_du`
- **提示**：在 2D 平面导航里，读取 `bianhuan.transform.rotation` 的 `x,y,z,w`，用 `std::atan2(2.0*(w*z+x*y), 1.0-2.0*(y*y+z*z))` 算出弧度，再乘 `180.0/pi` 转为直观的角度写回 `shuchu_weizi.yaw_du`。
- **验收**：小车在 RViz2 原地朝正东（0°）时打印接近 `0.0°`，左转 90° 时接近 `90.0°`。

### TODO(Day25) #4：发点前 TF 健康门禁 `dengdai_tf_jiuxu`
- **提示**：用 `for` 循环最多查 `zuida_cishu` 次（每轮判断 `rclcpp::ok()`）；失败就 `std::this_thread::sleep_for(std::chrono::milliseconds(500))` 歇半秒再试；全失败返回 `false`。
- **验收**：当 `tf_cheti_zhen:=base_typo` 时，能看到 5 次门禁体检失败后安全跳过，不崩溃不死循环。

### TODO(Day25) #5：补充打印 `number_of_recoveries`
- **提示**：在 `jindu_huidiao` 的 `std::cout` 里加上 `fankui->number_of_recoveries`（`int16`）。
- **验收**：当小车遇到局部障碍物尝试倒车/旋转恢复时，该数字会从 `0` 往上跳。

### TODO(Day25) #6：分层失败重试与跳过诊断报告
- **提示**：每个巡逻点外包一层 `for(int changshi=0;changshi<=zuida_chongshi&&rclcpp::ok();changshi++)`；超过第 0 次即计入 `chongshi_shu++`；超时必先 `async_cancel_goal` 退单；只要不是 `SUCCEEDED`，先读当前 TF 记录“卡在 `(x, y, yaw)`”，如果还有重试机会就冷静 `lengque_miao` 秒再发单；全试完仍未成功则 `tiaoguo_shu++` 并跳去下一站。
- **验收**：实验 C（`chaoshi_miao:=3`）下能完整看到“初次 → 退单 → 读 TF → 等 2s → 重试 1 → 重试 2 → 诊断跳过 → 下一点”。

---

## 5. 常见编译 / 运行报错排查表

| 报错 / 现象 | 常见原因（大白话） | 解决动作 |
| :--- | :--- | :--- |
| `fatal error: tf2_ros/buffer.hpp: No such file or directory` | `CMakeLists.txt` 还没加 `tf2` / `tf2_ros` / `geometry_msgs` | 按第 9 节补全 `find_package` 与 `ament_target_dependencies`。 |
| `warning: exception of type 'const tf2::LookupException&' will be caught by earlier handler` | 把父类 `TransformException` 写在了子类 `LookupException` 前面 | 把 `const tf2::TransformException&` 放到最后一个 `catch`。 |
| `Invalid frame ID ... passed to canTransform/lookupTransform` | `tf_mubiao_zhen` 或 `tf_cheti_zhen` 拼错，或 AMCL 没发 `map -> odom` | 跑 `ros2 run tf2_tools view_frames` 检查树里实际帧名和连边。 |
| `ExtrapolationException: Lookup would require extrapolation into the future` | 节点没开 `use_sim_time:=true`，或查了 `jiedian->now()` 而非 `TimePointZero` | 仿真下启动必加 `-p use_sim_time:=true`，一般监控位姿用 `tf2::TimePointZero`。 |
| `TransformListener` 查到的永远是空树 / 超时 | ① `tf_huancun` 或 `tf_jianting` 生命周期太短刚创建就销毁 ② Gazebo 没启动导致 `/clock` 停摆 | 把 `tf_huancun` 和 `tf_jianting` 放进 `main()` 作用域，先确认 `ros2 topic hz /clock` 正常。 |
| 重试时小车抽搐或原地打转 | 超时分支忘了 `async_cancel_goal` 就立刻发起下一次重试 | 确保每次超时重试前都等待退单请求完成，再进入冷却等待和下次发单。 |
| 遇到墙角死循环卡一整晚 | 重试条件写成 `while(!chenggong)` 没设上限 | 必须用 `zuida_chongshi` 封顶，超限记入 `tiaoguo_shu` 并继续下一点。 |
| 客户端重试和 Nav2 内部恢复“打架” | `chaoshi_miao` 设得太短（如 3 秒），Nav2 刚打算倒车脱困就被你退单了 | 实战里 `chaoshi_miao` 应留足 Nav2 行为树恢复窗口（如 45 秒），再由客户端兜底重试。 |

---

## 6. 完整参考答案（逐行下方中文注释，明确主语）

> 以下代码直接对应 `src/jazzy_cpp_smoke/src/tf2_guard_day25_template.cpp`，已通过 C++17 + `-Wall -Wextra -Wpedantic` 语法检查。

```cpp
#include <iostream>
// 这行预处理器命令引入标准输入输出库，用于打印 TF 状态与巡逻报告。
#include <iomanip>
// 这行预处理器命令引入格式控制库，用于统一保留小数位数。
#include <vector>
// 这行预处理器命令引入动态数组容器，用于保存巡逻路线。
#include <chrono>
// 这行预处理器命令引入时间库，用于跑表节流、超时闹钟与冷却等待。
#include <memory>
// 这行预处理器命令引入智能指针库，用于处理 Action 共享指针。
#include <string>
// 这行预处理器命令引入字符串库，用于保存 TF 坐标系名字。
#include <cmath>
// 这行预处理器命令引入数学库，用于调用 std::atan2 计算偏航角。
#include <thread>
// 这行预处理器命令引入线程库，用于调用 sleep_for 做短暂冷却等待。
#include <rclcpp/rclcpp.hpp>
// 这行预处理器命令引入 ROS 2 C++ 核心库，提供节点与参数能力。
#include <rclcpp_action/rclcpp_action.hpp>
// 这行预处理器命令引入 ROS 2 Action 客户端库，用于发单与退单。
#include <nav2_msgs/action/navigate_to_pose.hpp>
// 这行预处理器命令引入 Nav2 单点导航消息定义。
#include <geometry_msgs/msg/transform_stamped.hpp>
// 这行预处理器命令引入带时间戳坐标变换消息定义，接住 TF2 查询结果。
#include <tf2/exceptions.hpp>
// 这行预处理器命令引入 TF2 各类异常类（断树/不连通/外推等）。
#include <tf2/time.hpp>
// 这行预处理器命令引入 tf2::TimePointZero 和 durationFromSec 工具。
#include <tf2_ros/buffer.hpp>
// 这行预处理器命令引入 TF2 记事本缓存类 Buffer。
#include <tf2_ros/transform_listener.hpp>
// 这行预处理器命令引入 TF2 后台广播监听助手 TransformListener。

using Nav=nav2_msgs::action::NavigateToPose;
// 这条别名声明把 Nav2 单点导航长类型名缩短为 Nav。

using GoalHandle=rclcpp_action::ClientGoalHandle<Nav>;
// 这条别名声明把导航回执句柄缩短为 GoalHandle。

struct Point {
// 这个结构体用来打包单个巡逻目标点的二维坐标。
double x;
// 这个字段存放目标点横坐标（米）。
double y;
// 这个字段存放目标点纵坐标（米）。
};
// 这个右大括号结束 Point 结构体定义。

struct Weizi {
// 这个结构体用来保存从 TF2 查询到的小车当前位姿。
double x=0.0;
// 这个字段存放小车在 map 坐标系下的横坐标（米）。
double y=0.0;
// 这个字段存放小车在 map 坐标系下的纵坐标（米）。
double yaw_du=0.0;
// 这个字段存放小车当前车头朝向角（度）。
};
// 这个右大括号结束 Weizi 结构体定义。

std::chrono::steady_clock::time_point shangci_dayin=std::chrono::steady_clock::time_point::min();
// 这个全局变量记录上次打印进度的跑表时刻。

double dayin_jiange=1.0;
// 这个全局变量规定进度打印最短间隔为 1.0 秒。

void kexing_dengdai_haomiao(int zong_haomiao) {
// 这个辅助函数按 100 毫秒切片睡眠，让用户在等待或冷静期按 Ctrl+C 能立刻退出。
int shengyu=zong_haomiao;
// 这个变量记录还没等待完的剩余毫秒数。
while(shengyu>0&&rclcpp::ok()) {
// 这个循环只要还有剩余时间且未收到 Ctrl+C 就继续切片睡眠。
int bencishui=shengyu>100?100:shengyu;
// 这行代码把单次睡眠限制在 100 毫秒以内。
std::this_thread::sleep_for(std::chrono::milliseconds(bencishui));
// 这行代码执行短睡眠以保持低 CPU 占用。
shengyu-=bencishui;
// 这行代码扣除刚才睡过的毫秒数。
}
// 这个右大括号结束可中断等待循环。
}
// 这个右大括号结束 kexing_dengdai_haomiao 函数定义。

void jindu_huidiao(
// 这个普通回调函数负责接听代驾总管的实时距离与内部自愈次数反馈。
GoalHandle::SharedPtr mubiao_jubing,
// 这个参数接收当前任务的回执小票指针。
const std::shared_ptr<const Nav::Feedback> fankui
// 这个只读指针参数装着 Nav2 上报的实时进度数据。
) {
// 这行结束参数列表并开启函数体。
(void)mubiao_jubing;
// 这条语句告诉编译器本函数有意不使用回执参数。

if(!fankui) {
// 这行先判空，防止偶发空指针导致崩溃。
return;
// 这条语句让函数在收到空数据时立刻返回。
}
// 这个右大括号结束判空分支。

auto xianzai=std::chrono::steady_clock::now();
// 这行代码读取当前单调跑表时刻。

if(shangci_dayin!=std::chrono::steady_clock::time_point::min()) {
// 这行避免对时间最小值做减法，同时保证首帧立刻打印。
double jingguo_miao=std::chrono::duration<double>(xianzai-shangci_dayin).count();
// 这行代码算出本次距离上次打印过了几秒。
if(jingguo_miao<dayin_jiange) {
// 这行判断是否还没到节流间隔。
return;
// 这条语句跳过本次打印以防止刷屏。
}
// 这个右大括号结束节流判断分支。
}
// 这个右大括号结束首次打印判断分支。

if(!std::isfinite(fankui->distance_remaining)) {
// 这行拦截 NaN 或 Inf 剩余距离，防止终端显示误导数据。
std::cout<<"[进度异常] 收到非有限剩余距离，Nav2自愈次数="<<fankui->number_of_recoveries<<std::endl;
// 这行代码保留自愈次数并标明距离异常。
shangci_dayin=xianzai;
// 这行代码更新节流时刻，防止异常反馈疯狂刷屏。
return;
// 这条语句结束本次异常反馈处理。
}
// 这个右大括号结束剩余距离异常检查分支。

double xianshi_juli=fankui->distance_remaining<0.0f?0.0:(double)fankui->distance_remaining;
// 这行代码把偶发微弱负数距离钳制为 0.00 米。

std::cout<<"[进度反馈] 剩余距离 "<<std::fixed<<std::setprecision(2)<<xianshi_juli<<" 米，Nav2自愈次数="<<fankui->number_of_recoveries<<std::endl;
// 这行代码同时打印剩余距离和 Nav2 行为树已经执行过的恢复动作次数。

shangci_dayin=xianzai;
// 这行代码刷新上次打印时刻。
}
// 这个右大括号结束 jindu_huidiao 函数定义。

bool duqu_xiaoche_weizi(
// 这个业务函数负责从 TF2 缓存里查询小车实时位姿并分类汇报异常。
const tf2_ros::Buffer& tf_huancun,
// 这个只读引用参数传入 TF2 记事本缓存对象。
const std::string& mubiao_zhen,
// 这个参数传入目标坐标系名称（如 "map"）。
const std::string& cheti_zhen,
// 这个参数传入车体坐标系名称（如 "base_link"）。
double chaoshi_miao,
// 这个参数规定本次查询最多等待多少秒。
Weizi& shuchu_weizi
// 这个输出引用参数带回查询成功后的 (x, y, yaw_du)。
) {
// 这行结束参数列表并开启函数体。
if(mubiao_zhen.empty()||cheti_zhen.empty()) {
// 这行在查 TF 前先拦截空坐标系名，给出更清晰的中文报错。
std::cout<<"[TF 参数错误] 目标帧或车体帧不能为空！"<<std::endl;
// 这行代码提醒用户检查 tf_mubiao_zhen 和 tf_cheti_zhen 参数。
return false;
// 这条语句直接返回 false 避免无意义等待。
}
// 这个右大括号结束空帧名检查分支。

double anquan_chaoshi=chaoshi_miao;
// 这行代码拷贝超时秒数以便做负值与非有限数值保护。
if(!std::isfinite(anquan_chaoshi)||anquan_chaoshi<0.0) {
// 这行防止向 tf2::durationFromSec 传入负数、NaN 或 Inf。
anquan_chaoshi=0.0;
// 这行代码把异常超时钳制为 0.0 秒（非阻塞查最新帧）。
}
// 这个右大括号结束 TF 超时参数保护分支。

try {
// 这个 try 块包裹可能抛出断树或超时异常的 TF2 查询操作。
geometry_msgs::msg::TransformStamped bianhuan=tf_huancun.lookupTransform(
// 这行代码向 TF2 记事本查询最新一帧从车体到地图的坐标变换。
mubiao_zhen,
// 这个参数指定把位置对齐到哪张全局坐标系。
cheti_zhen,
// 这个参数指定被查询的小车车体坐标系。
tf2::TimePointZero,
// 这个参数请求“最新一帧”，避免微小延迟引发外推异常。
tf2::durationFromSec(anquan_chaoshi)
// 这个参数把最长阻塞等待时间设成已做边界保护的 anquan_chaoshi 秒。
);
// 这行结束 lookupTransform 函数调用。

double tx=bianhuan.transform.translation.x;
// 这行代码取出平移向量横坐标，先校验合法性再写回输出。
double ty=bianhuan.transform.translation.y;
// 这行代码取出平移向量纵坐标。

double qx=bianhuan.transform.rotation.x;
// 这行代码取出四元数的 x 分量。
double qy=bianhuan.transform.rotation.y;
// 这行代码取出四元数的 y 分量。
double qz=bianhuan.transform.rotation.z;
// 这行代码取出四元数的 z 分量。
double qw=bianhuan.transform.rotation.w;
// 这行代码取出四元数的 w 分量。

if(!std::isfinite(tx)||!std::isfinite(ty)||!std::isfinite(qx)||!std::isfinite(qy)||!std::isfinite(qz)||!std::isfinite(qw)) {
// 这行拦截平移或旋转里混入 NaN/Inf 的脏 TF 数据。
std::cout<<"[TF 脏数据] 坐标变换包含 NaN 或 Inf，已丢弃！"<<std::endl;
// 这行代码提示上游定位或仿真插件输出了异常值。
return false;
// 这条语句拒绝脏位姿并返回 false。
}
// 这个右大括号结束有限数值检查分支。

double mo_pingfang=qx*qx+qy*qy+qz*qz+qw*qw;
// 这行代码计算四元数模长平方，用来识别零四元数或退化旋转。
if(mo_pingfang<1e-12) {
// 这行拦截零四元数 (0,0,0,0)，防止误算出假 0 度朝向。
std::cout<<"[TF 脏数据] 四元数模长接近 0（非法旋转），已丢弃！"<<std::endl;
// 这行代码提醒用户排查未初始化的 Transform 消息。
return false;
// 这条语句返回 false 表示本次位姿不可信。
}
// 这个右大括号结束四元数退化检查分支。

shuchu_weizi.x=tx;
// 这行代码把校验通过的横坐标写入输出位姿。
shuchu_weizi.y=ty;
// 这行代码把校验通过的纵坐标写入输出位姿。

double siny=2.0*(qw*qz+qx*qy);
// 这行代码计算四元数转偏航角公式的分子部分。
double cosy=1.0-2.0*(qy*qy+qz*qz);
// 这行代码计算四元数转偏航角公式的分母部分。
double yaw_hu=std::atan2(siny,cosy);
// 这行代码求出车头朝向偏航角（单位：弧度）。
const double pi=3.14159265358979323846;
// 这个常量存放圆周率用于弧度转角度。
shuchu_weizi.yaw_du=yaw_hu*180.0/pi;
// 这行代码把偏航角换算为肉眼更好理解的角度值。

return true;
// 这条语句告诉调用方本次 TF2 查询成功。
} catch(const tf2::LookupException& ex) {
// 这个 catch 块专门捕获“找不到帧名或断树”异常（必须写在父类前）。
std::cout<<"[TF 断树/缺帧] "<<mubiao_zhen<<" -> "<<cheti_zhen<<"："<<ex.what()<<std::endl;
// 这行代码提示先检查帧名拼写以及 AMCL/robot_state_publisher 是否在跑。
return false;
// 这条语句返回 false 表示位姿查询失败。
} catch(const tf2::ConnectivityException& ex) {
// 这个 catch 块专门捕获“两棵孤立树没修桥”异常。
std::cout<<"[TF 不连通] "<<mubiao_zhen<<" -> "<<cheti_zhen<<"："<<ex.what()<<std::endl;
// 这行代码提示两段坐标树之间断开了连接，建议用 view_frames 排查。
return false;
// 这条语句返回 false 表示位姿查询失败。
} catch(const tf2::ExtrapolationException& ex) {
// 这个 catch 块专门捕获“时间戳超前/滞后/时钟未对齐”异常。
std::cout<<"[TF 时间外推/超时] "<<mubiao_zhen<<" -> "<<cheti_zhen<<"："<<ex.what()<<std::endl;
// 这行代码提示检查 use_sim_time:=true 以及 /clock 是否正常发布。
return false;
// 这条语句返回 false 表示位姿查询失败。
} catch(const tf2::TransformException& ex) {
// 这个兜底 catch 块捕获 TimeoutException 或 InvalidArgumentException 等其它异常。
std::cout<<"[TF 其它异常] "<<mubiao_zhen<<" -> "<<cheti_zhen<<"："<<ex.what()<<std::endl;
// 这行代码把底层 TF2 报错详情完整打出来方便定位。
return false;
// 这条语句返回 false 表示位姿查询失败。
}
// 这个右大括号结束异常捕获块。
}
// 这个右大括号结束 duqu_xiaoche_weizi 函数定义。

bool dengdai_tf_jiuxu(
// 这个门禁函数在发单前多次体检 TF 树是否就绪。
const tf2_ros::Buffer& tf_huancun,
// 这个只读引用参数传入 TF2 记事本缓存对象。
const std::string& mubiao_zhen,
// 这个参数传入目标坐标系名。
const std::string& cheti_zhen,
// 这个参数传入车体坐标系名。
double chaoshi_miao,
// 这个参数传入单次查坐标最长等待秒数。
int zuida_cishu,
// 这个参数规定门禁最多连续体检几次。
Weizi& shuchu_weizi
// 这个输出引用参数带回体检通过时小车的当前位姿。
) {
// 这行结束参数列表并开启函数体。
if(zuida_cishu<=0) {
// 这行防御门禁重试次数被误设为 0 或负数。
return false;
// 这条语句直接返回 false，避免误判就绪或无意义睡眠。
}
// 这个右大括号结束门禁次数边界检查。

for(int ci=1;ci<=zuida_cishu&&rclcpp::ok();ci++) {
// 这个循环按上限反复尝试查询 TF，遇到 Ctrl+C 立刻停手。
if(duqu_xiaoche_weizi(
// 这行代码调用单次查询函数做一次 TF 体检。
tf_huancun,
// 这个参数传入 TF2 缓存对象。
mubiao_zhen,
// 这个参数传入目标坐标系名。
cheti_zhen,
// 这个参数传入车体坐标系名。
chaoshi_miao,
// 这个参数传入单次等待超时秒数。
shuchu_weizi
// 这个参数准备接收体检通过时的小车位姿。
)) {
// 这行结束 if 条件中的函数调用并检查是否查询成功。
std::cout<<"[TF 就绪] 当前位姿 x="<<std::fixed<<std::setprecision(2)<<shuchu_weizi.x<<"，y="<<shuchu_weizi.y<<"，yaw="<<shuchu_weizi.yaw_du<<"°"<<std::endl;
// 这行代码打印发单前确认到的小车实时位置与车头朝向。
return true;
// 这条语句向主流程返回 true，准许发单。
}
// 这个右大括号结束查询成功分支。

std::cout<<"[TF 等待] 第 "<<ci<<" / "<<zuida_cishu<<" 次体检未通过，0.5 秒后重试..."<<std::endl;
// 这行代码打印当前门禁重试进度。
if(ci<zuida_cishu) {
// 这行避免最后一次失败后还白睡半秒钟。
kexing_dengdai_haomiao(500);
// 这行代码可中断地等待 0.5 秒，按 Ctrl+C 可迅速退出。
}
// 这个右大括号结束非末次等待分支。
}
// 这个右大括号结束门禁体检循环。

return false;
// 这条语句在所有门禁机会用完后返回 false，阻止主流程盲目发单。
}
// 这个右大括号结束 dengdai_tf_jiuxu 函数定义。

int main(int a,char* b[]) {
// 这个主函数是 Day 25 TF2 守卫与失败重试巡逻节点的入口。
rclcpp::init(a,b);
// 这行代码初始化 ROS 2 运行环境。

auto jiedian=rclcpp::Node::make_shared("tf2_guard_day25_node");
// 这行代码创建名为 tf2_guard_day25_node 的节点对象。

std::string mubiao_zhen=jiedian->declare_parameter<std::string>(
// 这行代码声明并读取目标坐标系名参数。
"tf_mubiao_zhen",
// 这个参数名用于控制 target_frame。
"map"
// 这个默认值对应本仓库 Nav2 全局坐标系。
);
// 这行结束目标坐标系参数声明。

std::string cheti_zhen=jiedian->declare_parameter<std::string>(
// 这行代码声明并读取车体坐标系名参数。
"tf_cheti_zhen",
// 这个参数名用于控制 source_frame。
"base_link"
// 这个默认值对应本仓库 xiaobai.urdf 车体根连杆。
);
// 这行结束车体坐标系参数声明。

double tf_chaoshi_miao=jiedian->declare_parameter<double>(
// 这行代码声明并读取单次 TF 查询超时参数。
"tf_chaoshi_miao",
// 这个参数名控制查坐标最长等待时间。
0.5
// 这个默认值设成 0.5 秒。
);
// 这行结束 TF 超时参数声明。

int zuida_chongshi=jiedian->declare_parameter<int>(
// 这行代码声明并读取单点失败后的最多重试次数参数。
"zuida_chongshi",
// 这个参数名控制额外重试上限。
2
// 这个默认值允许最多额外重试 2 次。
);
// 这行结束重试上限参数声明。

int lengque_miao=jiedian->declare_parameter<int>(
// 这行代码声明并读取两次重试间的冷静秒数参数。
"lengque_miao",
// 这个参数名控制重试前等待多久。
2
// 这个默认值让系统冷静 2 秒再重规划。
);
// 这行结束冷静秒数参数声明。

int chaoshi_miao=jiedian->declare_parameter<int>(
// 这行代码声明并读取单次发单导航超时参数。
"chaoshi_miao",
// 这个参数名控制单次导航闹钟秒数。
45
// 这个默认值留足 Nav2 行为树内部恢复窗口。
);
// 这行结束导航超时参数声明。

if(!std::isfinite(tf_chaoshi_miao)||tf_chaoshi_miao<0.0) {
// 这行保护单次 TF 超时参数不被负值或 NaN 破坏。
std::cout<<"[警告] tf_chaoshi_miao 非法，已钳制为 0.5 秒。"<<std::endl;
// 这行代码提示用户参数被自动修正。
tf_chaoshi_miao=0.5;
// 这行代码把非法超时重置回 0.5 秒。
}
// 这个右大括号结束 TF 超时参数保护分支。
if(zuida_chongshi<0) {
// 这行保护重试上限不能为负数。
std::cout<<"[警告] zuida_chongshi 小于 0，已钳制为 0。"<<std::endl;
// 这行代码提醒参数被修正。
zuida_chongshi=0;
// 这行代码把负数重试次数改为 0（仅跑初次尝试）。
}
// 这个右大括号结束重试次数保护分支。
if(lengque_miao<0||lengque_miao>300) {
// 这行保护冷静等待秒数不能为负数也不能过大（防乘以 1000 整数溢出或久等）。
std::cout<<"[警告] lengque_miao 超出 0~300 秒，已钳制为 2 秒。"<<std::endl;
// 这行代码提醒参数被修正。
lengque_miao=2;
// 这行代码把非法冷静期改为安全的 2 秒。
}
// 这个右大括号结束冷静期保护分支。
if(chaoshi_miao<=0) {
// 这行保护单次导航超时必须大于 0 秒。
std::cout<<"[警告] chaoshi_miao 必须大于 0，已钳制为 45 秒。"<<std::endl;
// 这行代码提醒参数被修正。
chaoshi_miao=45;
// 这行代码把非法导航超时重置为 45 秒。
}
// 这个右大括号结束导航超时保护分支。

tf2_ros::Buffer tf_huancun(jiedian->get_clock());
// 这行代码创建绑定本节点时钟的 TF2 记事本缓存（仿真时钟自动同步）。

tf2_ros::TransformListener tf_jianting(
// 这行代码创建后台 TF 广播监听助手并和记事本绑定。
tf_huancun,
// 这个参数告诉助手把听到的广播抄进哪个记事本。
jiedian,
// 这个参数把订阅挂到本节点下以共享 use_sim_time 等配置。
true
// 这个参数开启独立回调组后台线程，不和主线程 spin 冲突且支持超时查询。
);
// 这行结束监听助手创建调用。
(void)tf_jianting;
// 这条语句消除未使用变量警告，同时保持后台监听助手一直存活。

std::vector<Point> luxian={
// 这个容器沿用 Day 22 验证过的 4 个安全巡逻点。
{2.0,2.5},
// 这个元素是第 1 个巡逻点坐标。
{-1.5,3.0},
// 这个元素是第 2 个巡逻点坐标。
{0.0,-2.5},
// 这个元素是第 3 个巡逻点坐标。
{0.0,0.0}
// 这个元素是第 4 个巡逻点坐标。
};
// 这行结束路线初始化。

auto kehu=rclcpp_action::create_client<Nav>(
// 这行代码创建连接到 Nav2 的单点导航 Action 客户端。
jiedian,
// 这个参数把客户端挂到 jiedian 节点下面。
"navigate_to_pose"
// 这个参数指定 Nav2 导航 Action 服务名。
);
// 这行结束客户端创建调用。

while(rclcpp::ok()&&!kehu->wait_for_action_server(std::chrono::seconds(2))) {
// 这个循环每 2 秒等待 Nav2 上线并监听 Ctrl+C。
std::cout<<"正在等待 Nav2 导航服务上线..."<<std::endl;
// 这行代码打印等待提示。
}
// 这个右大括号结束等待循环。

if(!rclcpp::ok()) {
// 这行检查等待阶段是否按下了 Ctrl+C。
rclcpp::shutdown();
// 这行代码清理 ROS 2 资源。
return 0;
// 这条语句正常结束主函数。
}
// 这个右大括号结束退出分支。

int chenggong_shu=0;
// 这个计数器记录最终成功抵达的巡逻点数。

int chongshi_shu=0;
// 这个计数器记录累计触发的失败重试总次数。

int tiaoguo_shu=0;
// 这个计数器记录试满上限或 TF 断树后彻底跳过的点位数。

std::cout<<"当前 TF 配置："<<mubiao_zhen<<" -> "<<cheti_zhen<<"，tf_chaoshi="<<tf_chaoshi_miao<<"s，zuida_chongshi="<<zuida_chongshi<<"，lengque="<<lengque_miao<<"s"<<std::endl;
// 这行代码打印启动配置摘要，方便核对排错实验参数。

for(int i=0;i<(int)luxian.size()&&rclcpp::ok();i++) {
// 这个外层循环依次处理每一个巡逻目标点。
std::cout<<"===== 准备前往第 "<<i+1<<" 个巡逻点 ("<<luxian[i].x<<", "<<luxian[i].y<<") ====="<<std::endl;
// 这行代码打印当前要挑战的点位标题。

Weizi dangqian_weizi;
// 这个结构体变量准备存放小车发单前后的实时位姿。

if(!dengdai_tf_jiuxu(
// 这行代码在发单前先执行 TF 树健康门禁体检。
tf_huancun,
// 这个参数传入 TF2 缓存对象。
mubiao_zhen,
// 这个参数传入目标坐标系名。
cheti_zhen,
// 这个参数传入车体坐标系名。
tf_chaoshi_miao,
// 这个参数传入单次查坐标超时秒数。
5,
// 这个参数要求发单前最多体检 5 次。
dangqian_weizi
// 这个参数带回小车当前位姿。
)) {
// 这行判断门禁是否始终失败。
std::cout<<"[跳过] TF 树未就绪，放弃本点避免盲目发单！"<<std::endl;
// 这行代码记录断树跳过诊断信息。
tiaoguo_shu++;
// 这行代码把彻底跳过计数加 1。
continue;
// 这条语句跳过本点转去检查下一个点。
}
// 这个右大括号结束发单前 TF 门禁分支。

bool bendian_chenggong=false;
// 这个布尔标记记录当前巡逻点是否在初次或重试中成功抵达。

for(int changshi=0;changshi<=zuida_chongshi&&rclcpp::ok();changshi++) {
// 这个内层循环控制单个点的“初次尝试 + 最多 zuida_chongshi 次重试”。
if(changshi>0) {
// 这行判断是不是进入了重试阶段。
chongshi_shu++;
// 这行代码把累计重试次数加 1。
std::cout<<"[重试] 第 "<<i+1<<" 点开始第 "<<changshi<<" / "<<zuida_chongshi<<" 次重试..."<<std::endl;
// 这行代码明确标出当前正在进行第几次重试。
}
// 这个右大括号结束重试计数分支。

Nav::Goal mubiao;
// 这个对象用来打包即将发给 Nav2 的派单目标。
mubiao.pose.header.frame_id="map";
// 这行代码声明目标坐标写在 map 全局地图坐标系下。
mubiao.pose.header.stamp=jiedian->now();
// 这行代码给目标盖上当前节点时间戳。
mubiao.pose.pose.position.x=luxian[i].x;
// 这行代码填入目标横坐标。
mubiao.pose.pose.position.y=luxian[i].y;
// 这行代码填入目标纵坐标。
mubiao.pose.pose.orientation.w=1.0;
// 这行代码填入默认合法朝向四元数。

shangci_dayin=std::chrono::steady_clock::time_point::min();
// 这行代码重置进度节流时刻，让新一次尝试的第一条反馈立刻显示。

rclcpp_action::Client<Nav>::SendGoalOptions xuanxiang;
// 这个结构体用来挂载进度回调函数（注意定义在 Client<Nav> 下）。
xuanxiang.feedback_callback=jindu_huidiao;
// 这行代码绑定普通函数 jindu_huidiao 接收进度和自愈次数反馈。

auto fasong_future=kehu->async_send_goal(
// 这行代码异步发出本次导航目标。
mubiao,
// 这个参数传入目标对象。
xuanxiang
// 这个参数传入回调选项。
);
// 这行结束异步发单调用。

auto shouli_zhuangtai=rclcpp::spin_until_future_complete(
// 这行代码等待 Nav2 回复是否受理本次尝试。
jiedian,
// 这个参数驱动本节点回调队列。
fasong_future
// 这个参数指定等待接单凭证。
);
// 这行结束等待接单调用。

if(shouli_zhuangtai!=rclcpp::FutureReturnCode::SUCCESS) {
// 这行处理接单等待被 Ctrl+C 中断的情况。
std::cout<<"等待接单被中断，结束任务。"<<std::endl;
// 这行代码提示中断发生阶段。
break;
// 这条语句跳出重试循环。
}
// 这个右大括号结束接单中断分支。

auto jieshou_qi=fasong_future.get();
// 这行代码取出本次尝试的接单回执小票。

bool xuyao_chongshi=false;
// 这个标记决定本轮失败后是否要冷静等待并再试一次。

if(!jieshou_qi) {
// 这行判断是否被 Nav2 拒单。
std::cout<<"[拒绝] Nav2 拒绝了第 "<<i+1<<" 点。"<<std::endl;
// 这行代码记录拒单日志。
xuyao_chongshi=true;
// 这行代码标记允许在冷静后重试一次（例如等待定位/地图刷新）。
} else {
// 这个分支处理 Nav2 已成功接单的情况。
auto jieguo_future=kehu->async_get_result(jieshou_qi);
// 这行代码预约本次尝试的最终结算单。

auto dengdai_zhuangtai=rclcpp::spin_until_future_complete(
// 这行代码带超时等待结果，同时持续接听进度与自愈次数反馈。
jiedian,
// 这个参数驱动本节点回调。
jieguo_future,
// 这个参数指定等待最终结果凭证。
std::chrono::seconds(chaoshi_miao)
// 这个参数设置单次尝试最长允许耗时。
);
// 这行结束带超时等待调用。

if(dengdai_zhuangtai==rclcpp::FutureReturnCode::TIMEOUT) {
// 这行判断本次尝试是否超时。
std::cout<<"[超时] 第 "<<i+1<<" 点本次尝试超过 "<<chaoshi_miao<<" 秒，先退单！"<<std::endl;
// 这行代码提示超时后必须先取消旧目标避免双单冲突。
auto quxiao_future=kehu->async_cancel_goal(jieshou_qi);
// 这行代码正式向 Nav2 发送取消请求。
auto quxiao_zhuangtai=rclcpp::spin_until_future_complete(
// 这行代码短暂等待退单确认完成。
jiedian,
// 这个参数驱动本节点回调。
quxiao_future,
// 这个参数等待取消凭证。
std::chrono::seconds(5)
// 这个参数给退单确认加 5 秒保护。
);
// 这行结束取消等待调用。
if(quxiao_zhuangtai!=rclcpp::FutureReturnCode::SUCCESS) {
// 这行处理取消确认本身超时的异常。
std::cout<<"[警告] 等待取消确认未在 5 秒内完成。"<<std::endl;
// 这行代码提醒检查 Nav2 状态。
}
// 这个右大括号结束取消告警分支。
xuyao_chongshi=true;
// 这行代码标记本次超时后可以触发重试逻辑。
} else if(dengdai_zhuangtai!=rclcpp::FutureReturnCode::SUCCESS) {
// 这个分支处理 Ctrl+C 中断等异常。
std::cout<<"等待导航结果被中断，结束任务。"<<std::endl;
// 这行代码提示中断原因。
break;
// 这条语句跳出重试循环。
} else {
// 这个分支处理顺利拿到结算单的情况。
auto jieguo=jieguo_future.get();
// 这行代码安全拆开最终结算单。
if(jieguo.code==rclcpp_action::ResultCode::SUCCEEDED) {
// 这行判断小车是否真的成功到达目标点。
std::cout<<"[成功] 已到达第 "<<i+1<<" 个巡逻点！"<<std::endl;
// 这行代码打印成功抵达信息。
chenggong_shu++;
// 这行代码把成功计数加 1。
bendian_chenggong=true;
// 这行代码记下本点已经顺利完成。
break;
// 这条语句跳出重试循环前往下一站。
}
// 这个右大括号结束成功到达分支。

std::cout<<"[未达] 第 "<<i+1<<" 点结束码="<<(int)jieguo.code;
// 这行代码打印非成功结束码，方便区分 ABORTED 与 CANCELED。
if(jieguo.result) {
// 这行先判空再读 Nav2 附带详情。
std::cout<<"，error_code="<<jieguo.result->error_code<<"，msg="<<jieguo.result->error_msg;
// 这行代码打印细分错误码和文字描述。
}
// 这个右大括号结束 result 判空分支。
std::cout<<std::endl;
// 这行代码换行结束这条诊断日志。
xuyao_chongshi=true;
// 这行代码标记允许在记录位姿并冷静后重试。
}
// 这个右大括号结束结果状态分支。
}
// 这个右大括号结束接单判断分支。

if(xuyao_chongshi) {
// 这行进入失败后的诊断与冷静等待阶段。
Weizi kazhu_weizi;
// 这个变量准备存放“当前卡在哪里”的位姿。
if(duqu_xiaoche_weizi(
// 这行代码尝试读取失败瞬间小车的实时 TF 位姿。
tf_huancun,
// 这个参数传入 TF2 缓存对象。
mubiao_zhen,
// 这个参数传入目标坐标系名。
cheti_zhen,
// 这个参数传入车体坐标系名。
tf_chaoshi_miao,
// 这个参数传入单次查坐标超时时间。
kazhu_weizi
// 这个参数接收卡住时的位姿。
)) {
// 这行判断故障位姿是否读取成功。
std::cout<<"[诊断] 当前小车位于 ("<<std::fixed<<std::setprecision(2)<<kazhu_weizi.x<<", "<<kazhu_weizi.y<<", "<<kazhu_weizi.yaw_du<<"°)"<<std::endl;
// 这行代码把小车受阻时的真实位置打印出来辅助排查地图障碍物。
}
// 这个右大括号结束诊断位姿打印分支。

if(changshi<zuida_chongshi&&rclcpp::ok()) {
// 这行判断是否还剩下重试机会且没按 Ctrl+C。
std::cout<<"[冷静] 等待 "<<lengque_miao<<" 秒后再重新规划..."<<std::endl;
// 这行代码提示进入冷静等待窗口。
kexing_dengdai_haomiao(lengque_miao*1000);
// 这行代码按 100 毫秒切片可中断等待，避免 Ctrl+C 卡住。
}
// 这个右大括号结束冷静等待分支。
}
// 这个右大括号结束失败重试处理分支。
}
// 这个右大括号结束单点重试循环。

if(!bendian_chenggong&&rclcpp::ok()) {
// 这行判断本点是否用尽所有机会仍未到达。
std::cout<<"[跳过] 第 "<<i+1<<" 点连续重试仍失败，记录并前往下一个点！"<<std::endl;
// 这行代码打印最终放弃本点的诊断总结。
tiaoguo_shu++;
// 这行代码把彻底跳过计数加 1。
}
// 这个右大括号结束跳过统计分支。
}
// 这个右大括号结束外层巡逻点循环。

std::cout<<"巡逻结束汇总：成功="<<chenggong_shu<<"，累计重试="<<chongshi_shu<<"，彻底跳过="<<tiaoguo_shu<<std::endl;
// 这行代码打印整轮巡逻的最终战绩与重试次数。

rclcpp::shutdown();
// 这行代码关闭 ROS 2 上下文并释放资源。

return 0;
// 这条语句返回 0，表示程序正常退出。
}
// 这个右大括号结束 main 主函数定义。
```

---

## 7. 留空手敲版（盖住参考答案，手填 6 处核心空位）

```cpp
// 空①：绑定节点时钟创建 Buffer 和后台独立线程 Listener
tf2_ros::Buffer tf_huancun(jiedian->______(1)______());
tf2_ros::TransformListener tf_jianting(tf_huancun,jiedian,______(2)______);

// 空②：查询最新一帧变换并设等待超时
geometry_msgs::msg::TransformStamped bianhuan=tf_huancun.______(3)______(
mubiao_zhen,
cheti_zhen,
tf2::______(4)______,
tf2::durationFromSec(chaoshi_miao)
);

// 空③：最具体的异常先 catch，父类兜底放最后
} catch(const tf2::______(5)______& ex) {
std::cout<<"[TF 断树/缺帧] "<<ex.what()<<std::endl;
return false;

// 空④：在反馈回调里顺带读取 Nav2 内部自愈次数
std::cout<<"Nav2自愈次数="<<fankui->______(6)______<<std::endl;
```

<details>
<summary>点击展开填空答案对照</summary>

1. `get_clock`
2. `true`
3. `lookupTransform`
4. `TimePointZero`
5. `LookupException`
6. `number_of_recoveries`

</details>

---

## 8. 30 秒秋招模拟面试追问

**追问 1：为什么机器人定位要用 `map -> odom -> base_link` 三层坐标系，而不是直接 `map -> base_link`？谁来发每条边？**
- **30 秒答法**：如果只有 `map -> base_link`，定位算法一做回环校正，车的位置会突然瞬移，局部避障控制会直接抖飞。拆分后：`odom -> base_link` 由底盘/仿真差速插件高频连续发布（会慢慢累积漂移但绝不跳变），供局部规划用；`map -> odom` 由 AMCL 或 Slam Toolbox 低频校正发布（吸收漂移、允许跳变），保证全局不偏航；两者串起来就是准确又平滑的位姿。

**追问 2：遇到 `TF ExtrapolationException` 一般有哪些原因，怎么排查？**
- **30 秒答法**：本质是要查的时间戳落在了 TF 缓存时间窗口之外（太新或太旧）。最常见原因有三个：① 仿真环境下某节点忘了设 `use_sim_time:=true`，拿系统墙上时钟去查仿真时间；② 某节点发布频率太低或通信抖动延迟大；③ 直接拿消息时间戳或 `now()` 去查没等数据到齐。排查先查 `use_sim_time`、再跑 `view_frames` 看频率延迟、必要时改用 `TimePointZero` 或 `tf2_ros::MessageFilter`。

**追问 3：`TransformListener` 默认开了后台线程，为什么不会和主线程 `spin_until_future_complete(jiedian, ...)` 冲突报错？**
- **30 秒答法**：ROS 2 Jazzy 的 `TransformListener` 传 `spin_thread=true` 时，会创建一个不自动加入节点执行器的独立 `MutuallyExclusive` 回调组，只把 `/tf`、`/tf_static` 塞进去交给内部专用线程 `SingleThreadedExecutor` 跑，同时调用 `setUsingDedicatedThread(true)` 让带超时的 `lookupTransform` 正常工作，因此和主线程 `spin` 同一节点互不冲突。

**追问 4：客户端的失败重试，和 Nav2 内部行为树（BT）的 Recovery 怎么配合才不打架？**
- **30 秒答法**：分层负责、留足窗口。Nav2 内部 BT 负责秒级战术自愈（清代价地图、原地旋转、小幅倒车，能从 `feedback->number_of_recoveries` 观察）；客户端重试负责更外层的任务级兜底（超时先 `async_cancel_goal` 彻底退单、读 TF 留档现场、冷静等待几秒后再重发，并设 `zuida_chongshi` 上限防死循环）。如果客户端超时设得太短，反而会打断 Nav2 正在进行的自愈动作。

---

## 9. 模板启用方法（暂不默认编译）

`src/jazzy_cpp_smoke/src/tf2_guard_day25_template.cpp` 目前**未加入** `src/jazzy_cpp_smoke/CMakeLists.txt`，也未修改 `package.xml`，不会影响现有工程编译。当你完成 TODO 并准备实测时，需临时做两处补充：

1. 在 `src/jazzy_cpp_smoke/package.xml` 中增加（若尚未声明）：
   ```xml
   <depend>tf2</depend>
   <depend>tf2_ros</depend>
   ```
   （本包已声明 `geometry_msgs`、`rclcpp`、`rclcpp_action`、`nav2_msgs`。）
2. 在 `src/jazzy_cpp_smoke/CMakeLists.txt` 顶部 `find_package` 区域增加：
   ```cmake
   find_package(tf2 REQUIRED)
   find_package(tf2_ros REQUIRED)
   ```
   并新增可执行目标（同时在 `install(TARGETS ...)` 加入 `tf2_guard_day25`）：
   ```cmake
   add_executable(tf2_guard_day25 src/tf2_guard_day25_template.cpp)
   target_compile_features(tf2_guard_day25 PUBLIC cxx_std_17)
   ament_target_dependencies(
     tf2_guard_day25
     "rclcpp"
     "rclcpp_action"
     "nav2_msgs"
     "geometry_msgs"
     "tf2"
     "tf2_ros"
   )
   ```
3. 编译与实测（仿真环境记得带 `-p use_sim_time:=true`）：
   ```bash
   cd ~/ros2_ws
   colcon build --packages-select jazzy_cpp_smoke
   source install/setup.bash
   ros2 run jazzy_cpp_smoke tf2_guard_day25 --ros-args -p use_sim_time:=true
   ```
