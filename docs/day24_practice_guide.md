# ROS2 Day 24 挖空练习指南：YAML 参数化与运行时动态参数回调

> 导航：[Day 23 指南](day23_practice_guide.md) · [Day 23 答案](day23_hints_and_faq.md) · **Day 24** · [Day 25](day25_practice_guide.md) · [总手册与架构图](day23_25_handbook_and_faq.md) · [离线复习台](day23_25_study_hub.html)  
> 配套骨架文件：`src/jazzy_cpp_smoke/src/patrol_day24_params_template.cpp`  
> 参考基线：`src/jazzy_cpp_smoke/src/patrol_node.cpp`（**请勿覆盖原文件**，保证 Day 22 闭环随时可编译运行）  
> 启用说明：`patrol_day24_params_template.cpp` 默认**未加入** `CMakeLists.txt`，不影响现有 `colcon build`；完成 TODO 后按本文第 7 节临时接入编译。

---

## 1. 练习目标与大白话比喻（“遥控小车 / 代驾总管”）

在 Day 23 里，巡逻点、轮数、超时秒数全写死在 C++ 代码里——想多跑一圈就得改代码重新编译，就像**每换一条路线就得重新造一台遥控小车**。  
Day 24 给小车装上两套工程化能力：

1. **YAML 参数化**：把路线和规则写进“派单纸”（`.yaml`），启动时直接塞给代驾总管，不用重新编译。
2. **运行时动态参数回调**：小车还在跑着呢，你随时打 `ros2 param set` 电话要求“多跑 2 圈”或“这站超时放宽到 60 秒”，总管先让“参数安检员”查合法性，合格就当场改账本，不合格就当场拒掉并讲明原因。

| 概念 | 代驾总管大白话比喻 | 关键工程作用 |
| :--- | :--- | :--- |
| YAML 参数文件 | **可随时替换的派单纸** | 改巡逻路线、轮数、超时时间不用碰 C++ 代码，也不必重新 `colcon build`。 |
| `declare_parameter` | **向总管备案表头** | 先登记“本节点允许配哪些字段、默认值是多少”；不备案直接读会报错。 |
| `ParameterDescriptor` + Range | **表头上印的填表说明** | 例如标明 `zonglunshu` 只能填 `1~100`，帮 `ros2 param describe` 和外层校验挡掉离谱数字。 |
| `add_on_set_parameters_callback` | **请一位参数安检员** | 别人想在运行时改参数时，先过安检员检查；支持“拒绝改路线”和“全合法才一起改”。 |
| `canshu_jubing`（返回值句柄） | **安检员的聘书合同** | 必须用变量一直拿着；如果随手扔掉，局部变量销毁就等于把安检员开除了，再改参数没人管！ |
| `std::atomic` | **防撕破的双人记账本** | 主循环在读、回调在改，用原子变量存单值（圈数/超时/节流），将来切多线程执行器也不打架。 |
| “先全校验、后统一生效” | **要么全批，要么全拒** | 一次同时改两个参数，不能第 1 个改成功了、第 2 个报错却留个“改一半”的烂摊子。 |

---

## 2. 配套 YAML 示例（练习时自行新建 `config/patrol_params.yaml`）

> 本次未擅自改动 `src/jazzy_cpp_smoke/config/` 现有文件。动手练习时，你可以自己把下面内容保存为 `src/jazzy_cpp_smoke/config/patrol_params.yaml`（注意两处关键缩进：根节点名必须与代码里节点名 `patrol_day24_node` 一字不差，第二层必须是双下划线 `ros__parameters`）：

```yaml
patrol_day24_node:
  ros__parameters:
    zonglunshu: 2
    chaoshi_miao: 45
    dayin_jiange: 1.0
    luxian_x: [2.0, -1.5, 0.0, 0.0]
    luxian_y: [2.5, 3.0, -2.5, 0.0]
```

启动时加载 YAML 文件的命令：

```bash
ros2 run jazzy_cpp_smoke patrol_day24 --ros-args --params-file src/jazzy_cpp_smoke/config/patrol_params.yaml
```

> 若在 Gazebo 仿真环境下运行，建议顺带加上 `-p use_sim_time:=true`，让派单时间戳与仿真 `/clock` 保持一致。

---

## 3. 六处 TODO 分步提示卡与验收标准

### TODO(Day24) #1：声明带描述与范围的 5 个参数
- **提示**：用 `rcl_interfaces::msg::ParameterDescriptor` 配 `IntegerRange`（`from_value`/`to_value`/`step`）或 `FloatingPointRange`，再调 `jiedian->declare_parameter<类型>(名, 默认值, 描述符)`。
- **验收**：启动后另一个终端运行 `ros2 param list /patrol_day24_node` 能看到 5 个参数；运行 `ros2 param describe /patrol_day24_node zonglunshu` 能看到中文说明与 `1..100` 范围。

### TODO(Day24) #2：读取参数并校验路线数组
- **提示**：用 `get_parameter("参数名").as_int()` / `.as_double()` / `.as_double_array()` 读值；务必检查 `!luxian_x.empty()&&luxian_x.size()==luxian_y.size()`，不一致时打印错误并 `rclcpp::shutdown(); return 1;`。
- **验收**：把 YAML 里 `luxian_x` 故意删掉一个数启动，程序会优雅报警退出而不是数组越界崩溃。

### TODO(Day24) #3：实现 `canshu_huidiao` 原子安检回调
- **提示**：先准备临时变量和 `bool gai_xxx` 标记；遍历 `canshu_liebiao`，**先查 `get_type()` 再取 `.as_int()` / `.as_double()`**；对 `luxian_x` / `luxian_y` 直接设 `jieguo.successful=false` 拒绝运行期热改路线；全部通过后才统一写回 `dongtai_zonglunshu` / `dongtai_chaoshi` / `dongtai_jiange`。
- **绝对雷区**：**禁止在回调里调用 `jiedian->set_parameter(...)`**，否则 ROS 2 会直接抛 `ParameterModifiedInCallbackException`。
- **验收**：
  - 合法改动 `ros2 param set /patrol_day24_node chaoshi_miao 60` 返回 `Set parameter successful`；
  - 非法改动 `ros2 param set /patrol_day24_node zonglunshu 0` 或 `ros2 param set /patrol_day24_node luxian_x "[1.0]"` 被拒绝并打印中文原因。

### TODO(Day24) #4：注册回调并保活句柄
- **提示**：`auto canshu_jubing=jiedian->add_on_set_parameters_callback(canshu_huidiao);`（注意**放在 `declare_parameter` 之后**，且保存在 `main()` 作用域里直到程序结束）。
- **验收**：去掉保存句柄会立刻导致改参数不触发回调日志；保留 `canshu_jubing` 则每次 `ros2 param set` 都会打印安检日志。

### TODO(Day24) #5：动态读取 `dongtai_zonglunshu`
- **提示**：把外层占位 `for` 的上限改成 `dongtai_zonglunshu.load()`，巡逻途中随时能“加钟”或“提前收工”（改成当前已跑轮数后，跑完本轮就会结束）。
- **验收**：启动时设 `zonglunshu=1`，巡逻途中执行 `ros2 param set /patrol_day24_node zonglunshu 3`，终端会自动多跑 2 轮。

### TODO(Day24) #6：接入 Day 23 完整导航与动态超时
- **提示**：复用 Day 23 的派单、`jindu_huidiao` 绑定、超时取消保护和 `switch(jieguo.code)`，把 `std::chrono::seconds(bencixianzhi)` 传进 `spin_until_future_complete`。
- **验收**：巡逻途中执行 `ros2 param set /patrol_day24_node chaoshi_miao 5`，进入下一个巡逻点时日志打印 `本点超时=5 秒`，并在约 5 秒后触发取消保护。

---

## 4. 常见编译 / 运行报错排查表

| 报错 / 现象 | 常见原因（大白话） | 解决动作 |
| :--- | :--- | :--- |
| `ParameterNotDeclaredException` | 没先向总管备案（`declare_parameter`）就直接 `get_parameter` | 确认 TODO #1 的声明名称与 TODO #2 读取名逐字一致。 |
| `InvalidParameterTypeException` | 回调里没查 `get_type()`，或 YAML 里把 `45` 写成了 `45.0`（整型变浮点） | 检查 YAML 数值类型，并在回调里先判 `get_type()==rclcpp::ParameterType::PARAMETER_INTEGER`。 |
| `ParameterModifiedInCallbackException` | 安检员自己又跑去改参数表（回调里调了 `set_parameter`） | 回调里只改我们自己的 `dongtai_xxx` 原子变量，不要调节点 `set_parameter`。 |
| YAML 加载后参数还是默认值 | YAML 根节点名和节点名不一致，或 `ros__parameters` 漏写了一个下划线 | 核对根节点是 `patrol_day24_node:`，第二层是双下划线 `ros__parameters:`。 |
| `ros2 param set` 成功了，但**安检回调日志一行没打印** | ① `add_on_set_parameters_callback` 返回值句柄没存进变量，当场销毁 ② 忘记注册 TODO #4 | 用 `auto canshu_jubing=jiedian->add_on_set_parameters_callback(canshu_huidiao);` 在 `main()` 里保活。 |
| 启动时安检员无故报错打回默认值 | `add_on_set_parameters_callback` 写在了 `declare_parameter` 前面 | 先完成全部 `declare_parameter` 和初始化读取，最后再注册回调。 |
| `ros2 param set zonglunshu 999` 报错提示超出范围 | `ParameterDescriptor` 配了 `IntegerRange[1,100]`，被 ROS 2 外层直接拦下 | 这是**正常双保险**，说明范围描述符生效了；想测回调内部逻辑可试 `luxian_x` 或临时放宽描述符。 |
| `luxian_x` 和 `luxian_y` 长度不一致导致闪退 | 没做校验就直接 `luxian_y[i]` 越界读取 | 在 TODO #2 里加判空与 `luxian_x.size()!=luxian_y.size()` 检查。 |
| 报错找不到 `rcl_interfaces/msg/...hpp` | `CMakeLists.txt` 依赖没包含或环境没 source | 启用编译时按第 7 节加入 `rcl_interfaces`（或确认 `rclcpp` 传递依赖）并先 `source install/setup.bash`。 |

---

## 5. 完整参考答案（逐行下方中文注释，明确主语）

> 以下代码直接对应 `src/jazzy_cpp_smoke/src/patrol_day24_params_template.cpp`，已通过 C++17 + `-Wall -Wextra -Wpedantic` 语法检查。

```cpp
#include <iostream>
// 这行预处理器命令引入标准输入输出流，让程序能向终端打印日志。
#include <iomanip>
// 这行预处理器命令引入格式控制库，让程序能保留两位小数输出剩余距离。
#include <vector>
// 这行预处理器命令引入动态数组容器，用来存放巡逻点和参数列表。
#include <chrono>
// 这行预处理器命令引入时间库，用来实现跑表节流和秒级超时。
#include <memory>
// 这行预处理器命令引入智能指针库，用来接收 Action 回调里的共享指针。
#include <atomic>
// 这行预处理器命令引入原子类型库，让回调和主循环安全共享动态参数。
#include <string>
// 这行预处理器命令引入字符串库，用来拼接拒绝参数时的原因文字。
#include <cmath>
// 这行预处理器命令引入数学库，用来调用 std::isfinite 拦截 NaN 和 Inf。
#include <rclcpp/rclcpp.hpp>
// 这行预处理器命令引入 ROS 2 C++ 核心库，提供节点与参数管理接口。
#include <rclcpp_action/rclcpp_action.hpp>
// 这行预处理器命令引入 ROS 2 Action 客户端库，用于向 Nav2 发单和退单。
#include <rcl_interfaces/msg/set_parameters_result.hpp>
// 这行预处理器命令引入参数修改结果消息类型，作为安检回调的返回值。
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
// 这行预处理器命令引入参数描述符消息类型，用于给参数写中文说明和范围。
#include <rcl_interfaces/msg/integer_range.hpp>
// 这行预处理器命令引入整数范围消息类型，用来约束圈数与超时的合法区间。
#include <rcl_interfaces/msg/floating_point_range.hpp>
// 这行预处理器命令引入浮点范围消息类型，用来约束打印间隔的合法区间。
#include <nav2_msgs/action/navigate_to_pose.hpp>
// 这行预处理器命令引入 Nav2 单点导航 Action 消息定义。

using Nav=nav2_msgs::action::NavigateToPose;
// 这条别名声明把 Nav2 单点导航长类型名缩短为 Nav。

using GoalHandle=rclcpp_action::ClientGoalHandle<Nav>;
// 这条别名声明把导航回执句柄缩短为 GoalHandle。

struct Point {
// 这个结构体用来打包单个巡逻目标点的二维坐标。
double x;
// 这个字段存放目标点在 map 坐标系下的横坐标（米）。
double y;
// 这个字段存放目标点在 map 坐标系下的纵坐标（米）。
};
// 这个右大括号结束 Point 结构体定义。

std::atomic<int> dongtai_zonglunshu{2};
// 这个原子变量保存运行期最新的巡逻总轮数，默认 2 轮。

std::atomic<int> dongtai_chaoshi{45};
// 这个原子变量保存运行期最新的单点超时秒数，默认 45 秒。

std::atomic<double> dongtai_jiange{1.0};
// 这个原子变量保存运行期最新的进度打印节流间隔，默认 1.0 秒。

std::chrono::steady_clock::time_point shangci_dayin=std::chrono::steady_clock::time_point::min();
// 这个全局变量记录上次打印进度反馈的跑表时刻。

void jindu_huidiao(
// 这个普通回调函数负责接听代驾总管上报的剩余距离反馈。
GoalHandle::SharedPtr mubiao_jubing,
// 这个参数接收当前导航任务的回执小票指针。
const std::shared_ptr<const Nav::Feedback> fankui
// 这个只读指针参数装着 Nav2 上报的实时进度数据。
) {
// 这行结束参数列表并开启函数体。
(void)mubiao_jubing;
// 这条语句告诉编译器本回调有意不用回执参数，避免未使用警告。

if(!fankui) {
// 这行判断回调数据指针是否为空，防止空指针崩溃。
return;
// 这条语句让函数在收到空数据时立刻返回。
}
// 这个右大括号结束判空分支。

auto xianzai=std::chrono::steady_clock::now();
// 这行代码读取当前单调跑表时刻。

double dangqian_jiange=dongtai_jiange.load();
// 这行代码从原子变量里取出当前生效的打印节流秒数。

if(!std::isfinite(dangqian_jiange)||dangqian_jiange<=0.0) {
// 这行防御非有限或非正节流间隔，确保不会破坏节流逻辑。
dangqian_jiange=1.0;
// 这行代码把异常节流间隔兜底回安全的 1.0 秒。
}
// 这个右大括号结束节流间隔异常兜底分支。

if(shangci_dayin!=std::chrono::steady_clock::time_point::min()) {
// 这行避免对时间最小值做减法溢出，保证新目标第一帧立刻打印。
double jingguo_miao=std::chrono::duration<double>(xianzai-shangci_dayin).count();
// 这行代码算出本次距离上次打印过去了多少秒。
if(jingguo_miao<dangqian_jiange) {
// 这行判断是否还没达到动态打印间隔。
return;
// 这条语句跳过本次打印以实现节流。
}
// 这个右大括号结束节流判断分支。
}
// 这个右大括号结束首次打印判断分支。

if(!std::isfinite(fankui->distance_remaining)) {
// 这行拦截 NaN 或 Inf 剩余距离，防止终端显示异常值。
std::cout<<"[进度异常] 收到非有限剩余距离，已跳过显示。"<<std::endl;
// 这行代码提示检查 Nav2 状态。
shangci_dayin=xianzai;
// 这行代码刷新节流时刻，防止异常反馈刷屏。
return;
// 这条语句安全结束本次回调。
}
// 这个右大括号结束剩余距离检查分支。

double xianshi_juli=fankui->distance_remaining<0.0f?0.0:(double)fankui->distance_remaining;
// 这行代码把偶发微弱负数距离钳制为 0.00 米。

std::cout<<"[进度反馈] 剩余距离 "<<std::fixed<<std::setprecision(2)<<xianshi_juli<<" 米（当前节流="<<dangqian_jiange<<" 秒）"<<std::endl;
// 这行代码向终端输出剩余距离以及当前动态生效的节流间隔。

shangci_dayin=xianzai;
// 这行代码更新上次打印时刻。
}
// 这个右大括号结束 jindu_huidiao 函数定义。

rcl_interfaces::msg::SetParametersResult canshu_huidiao(
// 这个普通回调函数充当参数安检员，在改动生效前统一体检。
const std::vector<rclcpp::Parameter>& canshu_liebiao
// 这个只读引用参数装着本次请求同时修改的全部参数。
) {
// 这行结束参数列表并开启函数体。
rcl_interfaces::msg::SetParametersResult jieguo;
// 这个结果对象用来向 ROS 2 汇报允许还是拒绝本次修改。

jieguo.successful=true;
// 这行代码先默认放行，只要有任何一条不合格就马上改 false。

bool gai_lunshu=false;
// 这个标记记录本次请求里是否包含总轮数修改。
int xin_lunshu=0;
// 这个临时变量先暂存校验通过的新轮数，避免改一半就污染全局状态。

bool gai_chaoshi=false;
// 这个标记记录本次请求里是否包含超时秒数修改。
int xin_chaoshi=0;
// 这个临时变量先暂存校验通过的新超时秒数。

bool gai_jiange=false;
// 这个标记记录本次请求里是否包含打印节流间隔修改。
double xin_jiange=0.0;
// 这个临时变量先暂存校验通过的新节流间隔。

for(const auto& yige:canshu_liebiao) {
// 这个循环逐一检查本次请求里的每一个参数。
const std::string mingzi=yige.get_name();
// 这行代码取出当前待检查参数的名称。

if(mingzi=="zonglunshu") {
// 这个分支负责检查总巡逻轮数参数。
if(yige.get_type()!=rclcpp::ParameterType::PARAMETER_INTEGER) {
// 这行先核对类型是否为整数，防止调 as_int() 时直接抛异常。
jieguo.successful=false;
// 这行代码拒绝本次参数修改请求。
jieguo.reason="zonglunshu 必须是整数类型";
// 这行代码填写清晰的中文拒绝理由。
return jieguo;
// 这条语句立刻打回整批修改，保证不会改一半。
}
// 这个右大括号结束类型检查分支。
int zhi=(int)yige.as_int();
// 这行代码安全取出待设定的轮数整数值。
if(zhi<1||zhi>100) {
// 这行检查轮数是否落在业务允许的 1 到 100 区间。
jieguo.successful=false;
// 这行代码标记本次请求不合法。
jieguo.reason="zonglunshu 必须在 1 到 100 之间";
// 这行代码说明允许的范围。
return jieguo;
// 这条语句立刻返回拒绝结论。
}
// 这个右大括号结束范围检查分支。
gai_lunshu=true;
// 这行代码记下待会儿要统一更新总轮数。
xin_lunshu=zhi;
// 这行代码把合格的新值暂存到临时变量里。
} else if(mingzi=="chaoshi_miao") {
// 这个分支负责检查单点超时秒数参数。
if(yige.get_type()!=rclcpp::ParameterType::PARAMETER_INTEGER) {
// 这行先核对参数类型是否为整数。
jieguo.successful=false;
// 这行代码拒绝类型错误的请求。
jieguo.reason="chaoshi_miao 必须是整数类型";
// 这行代码写明类型错误原因。
return jieguo;
// 这条语句立刻返回拒绝结果。
}
// 这个右大括号结束类型检查分支。
int zhi=(int)yige.as_int();
// 这行代码安全取出待设定的超时秒数。
if(zhi<5||zhi>300) {
// 这行检查超时秒数是否在 5 到 300 秒的安全区间内。
jieguo.successful=false;
// 这行代码拒绝越界超时值。
jieguo.reason="chaoshi_miao 必须在 5 到 300 秒之间";
// 这行代码向调用方解释拒绝原因。
return jieguo;
// 这条语句立刻打回请求。
}
// 这个右大括号结束范围检查分支。
gai_chaoshi=true;
// 这行代码标记待会儿要统一更新超时秒数。
xin_chaoshi=zhi;
// 这行代码暂存合格的新超时值。
} else if(mingzi=="dayin_jiange") {
// 这个分支负责检查进度打印节流间隔参数。
if(yige.get_type()!=rclcpp::ParameterType::PARAMETER_DOUBLE) {
// 这行先核对参数类型是否为浮点数。
jieguo.successful=false;
// 这行代码拒绝类型错误的修改。
jieguo.reason="dayin_jiange 必须是浮点数类型";
// 这行代码写明拒绝原因。
return jieguo;
// 这条语句立刻返回拒绝结果。
}
// 这个右大括号结束类型检查分支。
double zhi=yige.as_double();
// 这行代码安全取出待设定的节流秒数。
if(!std::isfinite(zhi)||zhi<0.2||zhi>10.0) {
// 这行先拦截 NaN 和 Inf（因为 NaN<0.2 和 NaN>10.0 都是 false），再查范围。
jieguo.successful=false;
// 这行代码拒绝非法浮点数、过快刷屏或过慢失联的间隔。
jieguo.reason="dayin_jiange 必须是有限数值且在 0.2 到 10.0 秒之间";
// 这行代码说明允许范围并提醒排除 NaN/Inf。
return jieguo;
// 这条语句立刻返回拒绝结论。
}
// 这个右大括号结束范围检查分支。
gai_jiange=true;
// 这行代码标记待会儿要统一更新打印间隔。
xin_jiange=zhi;
// 这行代码暂存合格的新打印间隔。
} else if(mingzi=="luxian_x"||mingzi=="luxian_y") {
// 这个分支演示如何在运行期锁定不能半路热改的路线坐标参数。
jieguo.successful=false;
// 这行代码拒绝在巡逻中途偷换路线数组。
jieguo.reason="巡逻路线 luxian_x/luxian_y 仅支持启动 YAML 加载，禁止运行期修改";
// 这行代码向调用方清楚说明原因，避免只改 x 不改 y 造成错位。
return jieguo;
// 这条语句立刻打回整批修改请求。
}
// 这个右大括号结束所有已知参数名判断链。
}
// 这个右大括号结束全部参数校验循环。

if(gai_lunshu) {
// 这行说明全部校验已通过且包含总轮数修改。
dongtai_zonglunshu.store(xin_lunshu);
// 这行代码原子地把新总轮数写入共享账本。
std::cout<<"[动态参数] zonglunshu 已更新为 "<<xin_lunshu<<" 轮"<<std::endl;
// 这行代码向终端汇报新轮数已即时生效。
}
// 这个右大括号结束总轮数提交分支。

if(gai_chaoshi) {
// 这行说明全部校验已通过且包含超时时间修改。
dongtai_chaoshi.store(xin_chaoshi);
// 这行代码原子地把新超时秒数写入共享账本。
std::cout<<"[动态参数] chaoshi_miao 已更新为 "<<xin_chaoshi<<" 秒（下一站生效）"<<std::endl;
// 这行代码向终端提示新超时时间会在下个巡逻点生效。
}
// 这个右大括号结束超时时间提交分支。

if(gai_jiange) {
// 这行说明全部校验已通过且包含节流间隔修改。
dongtai_jiange.store(xin_jiange);
// 这行代码原子地把新节流间隔写入共享账本。
std::cout<<"[动态参数] dayin_jiange 已更新为 "<<xin_jiange<<" 秒"<<std::endl;
// 这行代码向终端汇报新打印频率已生效。
}
// 这个右大括号结束节流间隔提交分支。

return jieguo;
// 这条语句把放行结论返回给 ROS 2 参数服务。
}
// 这个右大括号结束 canshu_huidiao 函数定义。

int main(int a,char* b[]) {
// 这个主函数是 Day 24 参数化巡逻节点的启动入口。
rclcpp::init(a,b);
// 这行代码初始化 ROS 2 运行环境。

auto jiedian=rclcpp::Node::make_shared("patrol_day24_node");
// 这行代码创建名为 patrol_day24_node 的节点对象。

rcl_interfaces::msg::ParameterDescriptor lunshu_miaoshu;
// 这个描述符对象用来给 zonglunshu 写中文说明与范围约束。
lunshu_miaoshu.description="整条巡逻路线的总执行轮数（支持运行时动态调整）";
// 这行代码填入参数中文用途说明。
rcl_interfaces::msg::IntegerRange lunshu_fanwei;
// 这个整数范围对象用来限制总轮数上下界。
lunshu_fanwei.from_value=1;
// 这行代码设置总轮数最小允许 1 轮。
lunshu_fanwei.to_value=100;
// 这行代码设置总轮数最大允许 100 轮。
lunshu_fanwei.step=1;
// 这行代码设置步长为 1。
lunshu_miaoshu.integer_range.push_back(lunshu_fanwei);
// 这行代码把整数范围挂进轮数参数描述符里。

rcl_interfaces::msg::ParameterDescriptor chaoshi_miaoshu;
// 这个描述符对象用来给 chaoshi_miao 写中文说明与范围约束。
chaoshi_miaoshu.description="单个巡逻点最长等待时间（秒，支持运行时动态调整）";
// 这行代码填入超时参数中文说明。
rcl_interfaces::msg::IntegerRange chaoshi_fanwei;
// 这个整数范围对象用来限制超时秒数上下界。
chaoshi_fanwei.from_value=5;
// 这行代码设置单点超时最短 5 秒。
chaoshi_fanwei.to_value=300;
// 这行代码设置单点超时最长 300 秒。
chaoshi_fanwei.step=1;
// 这行代码设置步长为 1 秒。
chaoshi_miaoshu.integer_range.push_back(chaoshi_fanwei);
// 这行代码把整数范围挂进超时描述符里。

rcl_interfaces::msg::ParameterDescriptor jiange_miaoshu;
// 这个描述符对象用来给 dayin_jiange 写中文说明与范围约束。
jiange_miaoshu.description="进度反馈打印节流间隔（秒，支持运行时动态调整）";
// 这行代码填入节流参数中文说明。
rcl_interfaces::msg::FloatingPointRange jiange_fanwei;
// 这个浮点范围对象用来限制节流间隔上下界。
jiange_fanwei.from_value=0.2;
// 这行代码设置节流间隔最短 0.2 秒。
jiange_fanwei.to_value=10.0;
// 这行代码设置节流间隔最长 10.0 秒。
jiange_fanwei.step=0.0;
// 这行代码设步长为 0.0 表示区间内任意小数都合法。
jiange_miaoshu.floating_point_range.push_back(jiange_fanwei);
// 这行代码把浮点范围挂进节流描述符里。

jiedian->declare_parameter<int>(
// 这行代码向节点正式备案 zonglunshu 参数。
"zonglunshu",
// 这个参数名必须和 YAML 文件保持一致。
2,
// 这个默认值在没传 YAML 时生效。
lunshu_miaoshu
// 这个描述符附带中文说明与 1~100 范围约束。
);
// 这行结束 zonglunshu 参数声明。

jiedian->declare_parameter<int>(
// 这行代码向节点正式备案 chaoshi_miao 参数。
"chaoshi_miao",
// 这个参数名对应 YAML 里的单点超时秒数。
45,
// 这个默认值设为 45 秒。
chaoshi_miaoshu
// 这个描述符附带中文说明与 5~300 范围约束。
);
// 这行结束 chaoshi_miao 参数声明。

jiedian->declare_parameter<double>(
// 这行代码向节点正式备案 dayin_jiange 参数。
"dayin_jiange",
// 这个参数名对应 YAML 里的打印节流秒数。
1.0,
// 这个默认值设为 1.0 秒。
jiange_miaoshu
// 这个描述符附带中文说明与 0.2~10.0 范围约束。
);
// 这行结束 dayin_jiange 参数声明。

std::vector<double> moren_x={2.0,-1.5,0.0,0.0};
// 这个默认横坐标数组在没有传入 YAML 时提供 Day 22 安全路线。
std::vector<double> moren_y={2.5,3.0,-2.5,0.0};
// 这个默认纵坐标数组与上面横坐标一一对应。

jiedian->declare_parameter<std::vector<double>>(
// 这行代码向节点正式备案巡逻点横坐标数组参数。
"luxian_x",
// 这个参数名对应 YAML 里的横坐标列表。
moren_x
// 这个默认值提供 4 个安全点横坐标。
);
// 这行结束 luxian_x 参数声明。

jiedian->declare_parameter<std::vector<double>>(
// 这行代码向节点正式备案巡逻点纵坐标数组参数。
"luxian_y",
// 这个参数名对应 YAML 里的纵坐标列表。
moren_y
// 这个默认值提供 4 个安全点纵坐标。
);
// 这行结束 luxian_y 参数声明。

dongtai_zonglunshu.store((int)jiedian->get_parameter("zonglunshu").as_int());
// 这行代码把启动时（含 YAML 覆盖后）的总轮数同步进原子变量。

dongtai_chaoshi.store((int)jiedian->get_parameter("chaoshi_miao").as_int());
// 这行代码把启动时的超时秒数同步进原子变量。

dongtai_jiange.store(jiedian->get_parameter("dayin_jiange").as_double());
// 这行代码把启动时的节流间隔同步进原子变量。

std::vector<double> luxian_x=jiedian->get_parameter("luxian_x").as_double_array();
// 这行代码从参数表读出最终生效的横坐标数组。

std::vector<double> luxian_y=jiedian->get_parameter("luxian_y").as_double_array();
// 这行代码从参数表读出最终生效的纵坐标数组。

if(luxian_x.empty()||luxian_x.size()!=luxian_y.size()) {
// 这行检查路线是否为空或横纵坐标数量对不上。
std::cout<<"[错误] luxian_x 与 luxian_y 必须非空且长度相等！当前 x="<<luxian_x.size()<<"，y="<<luxian_y.size()<<std::endl;
// 这行代码向用户打印明确的配置错误原因。
rclcpp::shutdown();
// 这行代码在退出前释放 ROS 2 资源。
return 1;
// 这条语句以错误状态码 1 安全退出，防止数组越界。
}
// 这个右大括号结束路线数组合法性校验。

std::vector<Point> luxian;
// 这个容器用来存放组装好的巡逻点结构体列表。

for(int i=0;i<(int)luxian_x.size();i++) {
// 这个循环把成对的 x、y 数组拼成 Point 对象。
if(!std::isfinite(luxian_x[i])||!std::isfinite(luxian_y[i])) {
// 这行拦截 YAML 中误填的 NaN 或 Inf 坐标，防止发给 Nav2 异常目标。
std::cout<<"[错误] 第 "<<i+1<<" 个巡逻点包含 NaN/Inf 非法坐标！"<<std::endl;
// 这行代码指出具体哪一个巡逻点坐标异常。
rclcpp::shutdown();
// 这行代码释放 ROS 2 资源。
return 1;
// 这条语句以错误状态码 1 安全退出。
}
// 这个右大括号结束坐标有限性检查分支。
luxian.push_back({luxian_x[i],luxian_y[i]});
// 这行代码把第 i 个合法巡逻点塞进路线容器。
}
// 这个右大括号结束路线组装循环。

auto canshu_jubing=jiedian->add_on_set_parameters_callback(
// 这行代码把参数安检员正式挂到节点上，并用句柄变量牢牢保存聘书。
canshu_huidiao
// 这个参数传入上面写好的普通函数回调 canshu_huidiao。
);
// 这行结束动态参数回调注册。
(void)canshu_jubing;
// 这条语句只消除“句柄变量未显式再读”的警告，绝对不会提前销毁句柄。

std::cout<<"当前生效参数：zonglunshu="<<dongtai_zonglunshu.load()<<"，chaoshi_miao="<<dongtai_chaoshi.load()<<"，dayin_jiange="<<dongtai_jiange.load()<<"，点位数="<<luxian.size()<<std::endl;
// 这行代码打印启动参数总览，方便确认 YAML 已生效。

auto kehu=rclcpp_action::create_client<Nav>(
// 这行代码创建连接到 Nav2 的单点导航 Action 客户端。
jiedian,
// 这个参数把客户端挂到 jiedian 节点下面。
"navigate_to_pose"
// 这个参数指定 Nav2 导航 Action 服务名。
);
// 这行结束客户端创建调用。

while(rclcpp::ok()&&!kehu->wait_for_action_server(std::chrono::seconds(2))) {
// 这个循环每 2 秒等待 Nav2 上线并关注 Ctrl+C。
std::cout<<"正在等待 Nav2 导航服务上线..."<<std::endl;
// 这行代码向终端提示等待状态。
}
// 这个右大括号结束等待循环。

if(!rclcpp::ok()) {
// 这行检查等待期间是否按了 Ctrl+C。
rclcpp::shutdown();
// 这行代码释放 ROS 2 资源。
return 0;
// 这条语句正常结束主函数。
}
// 这个右大括号结束退出分支。

int chenggong_shu=0;
// 这个计数器记录成功抵达目标点的次数。

int chaoshi_shu=0;
// 这个计数器记录触发超时取消的次数。

int shibai_shu=0;
// 这个计数器记录被拒单、ABORTED 或外部取消的次数。

for(int lunshu=1;lunshu<=dongtai_zonglunshu.load()&&rclcpp::ok();lunshu++) {
// 这个外层循环每开启新轮前都动态读取最新总轮数，支持运行时加减圈数。
std::cout<<"===== 开始第 "<<lunshu<<" / "<<dongtai_zonglunshu.load()<<" 轮巡逻 ====="<<std::endl;
// 这行代码打印当前轮次与最新目标总轮数。

for(int i=0;i<(int)luxian.size()&&rclcpp::ok();i++) {
// 这个内层循环按顺序遍历每个巡逻点。
int bencixianzhi=dongtai_chaoshi.load();
// 这行代码在发单前快照一次最新的动态超时秒数。

Nav::Goal mubiao;
// 这个局部对象用来组装发给 Nav2 的派单目标。

mubiao.pose.header.frame_id="map";
// 这行代码说明目标坐标位于 map 全局地图坐标系下。

mubiao.pose.header.stamp=jiedian->now();
// 这行代码给目标盖上当前节点时间戳。

mubiao.pose.pose.position.x=luxian[i].x;
// 这行代码写入目标横坐标。

mubiao.pose.pose.position.y=luxian[i].y;
// 这行代码写入目标纵坐标。

mubiao.pose.pose.orientation.w=1.0;
// 这行代码写入默认合法朝向四元数。

std::cout<<"[第 "<<lunshu<<" 轮] 前往第 "<<i+1<<" 点 ("<<luxian[i].x<<", "<<luxian[i].y<<")，本点超时="<<bencixianzhi<<" 秒"<<std::endl;
// 这行代码打印点位编号、坐标与本次生效的超时阈值。

shangci_dayin=std::chrono::steady_clock::time_point::min();
// 这行代码重置节流跑表，让新点位第一帧进度立刻打印。

rclcpp_action::Client<Nav>::SendGoalOptions xuanxiang;
// 这个结构体用来挂载发送目标时的回调选项（注意定义在 Client<Nav> 下）。

xuanxiang.feedback_callback=jindu_huidiao;
// 这行代码绑定普通回调函数 jindu_huidiao 接收进度反馈。

auto fasong_future=kehu->async_send_goal(
// 这行代码异步发出导航目标并拿到受理凭证。
mubiao,
// 这个参数传入目标对象。
xuanxiang
// 这个参数传入已挂载回调的选项。
);
// 这行结束异步派单调用。

auto shouli_zhuangtai=rclcpp::spin_until_future_complete(
// 这行代码等待 Nav2 回复是否接单。
jiedian,
// 这个参数驱动本节点回调队列。
fasong_future
// 这个参数指定等待接单凭证。
);
// 这行结束等待接单调用。

if(shouli_zhuangtai!=rclcpp::FutureReturnCode::SUCCESS) {
// 这行处理等待接单期间被 Ctrl+C 中断的情况。
std::cout<<"等待接单被中断，准备退出巡逻。"<<std::endl;
// 这行代码提示中断发生阶段。
break;
// 这条语句跳出内层循环。
}
// 这个右大括号结束接单中断分支。

auto jieshou_qi=fasong_future.get();
// 这行代码取出 Nav2 给的接单回执小票。

if(!jieshou_qi) {
// 这行判断是否被 Nav2 拒单。
std::cout<<"[拒绝] 第 "<<i+1<<" 点被 Nav2 拒绝。"<<std::endl;
// 这行代码提示本点被拒。
shibai_shu++;
// 这行代码让失败计数加 1。
continue;
// 这条语句直接跳过本点前往下一站。
}
// 这个右大括号结束拒单分支。

auto jieguo_future=kehu->async_get_result(jieshou_qi);
// 这行代码预约本目标的最终导航结算单。

auto dengdai_zhuangtai=rclcpp::spin_until_future_complete(
// 这行代码带动态超时等待结果，同时持续触发进度回调和参数安检回调。
jiedian,
// 这个参数驱动本节点回调队列。
jieguo_future,
// 这个参数等待最终导航结果凭证。
std::chrono::seconds(bencixianzhi)
// 这个参数使用本次发单前读取的动态超时秒数。
);
// 这行结束带动态超时等待调用。

if(dengdai_zhuangtai==rclcpp::FutureReturnCode::TIMEOUT) {
// 这行判断是否超过动态超时阈值。
std::cout<<"[超时] 第 "<<i+1<<" 点超过 "<<bencixianzhi<<" 秒，发送取消请求！"<<std::endl;
// 这行代码打印超时告警。
auto quxiao_future=kehu->async_cancel_goal(jieshou_qi);
// 这行代码向 Nav2 正式发送退单请求。
auto quxiao_zhuangtai=rclcpp::spin_until_future_complete(
// 这行代码短暂等待退单确认完成。
jiedian,
// 这个参数驱动本节点回调。
quxiao_future,
// 这个参数等待取消凭证。
std::chrono::seconds(5)
// 这个参数给取消确认加上 5 秒保护。
);
// 这行结束取消等待调用。
if(quxiao_zhuangtai!=rclcpp::FutureReturnCode::SUCCESS) {
// 这行处理取消确认未按时完成的情况。
std::cout<<"[警告] 等待取消确认未在 5 秒内完成。"<<std::endl;
// 这行代码提示用户排查 Nav2 状态。
}
// 这个右大括号结束取消告警分支。
chaoshi_shu++;
// 这行代码把超时取消计数加 1。
continue;
// 这条语句跳向下一个巡逻点。
}
// 这个右大括号结束超时分支。

if(dengdai_zhuangtai!=rclcpp::FutureReturnCode::SUCCESS) {
// 这行处理等待结果期间被 Ctrl+C 中断的情况。
std::cout<<"等待导航结果被中断，准备结束巡逻。"<<std::endl;
// 这行代码说明退出原因。
break;
// 这条语句跳出内层循环。
}
// 这个右大括号结束中断分支。

auto jieguo=jieguo_future.get();
// 这行代码安全取出导航最终结算单。

switch(jieguo.code) {
// 这条分支语句根据真实结果码记账。
case rclcpp_action::ResultCode::SUCCEEDED:
// 这个分支表示顺利到站。
std::cout<<"[成功] 已到达第 "<<i+1<<" 点！"<<std::endl;
// 这行代码打印到达成功日志。
chenggong_shu++;
// 这行代码让成功计数加 1。
break;
// 这条语句结束成功分支。
case rclcpp_action::ResultCode::ABORTED:
// 这个分支表示 Nav2 中止了导航。
std::cout<<"[中止] 第 "<<i+1<<" 点执行中止（ABORTED）。"<<std::endl;
// 这行代码打印中止提示。
shibai_shu++;
// 这行代码让失败计数加 1。
break;
// 这条语句结束中止分支。
case rclcpp_action::ResultCode::CANCELED:
// 这个分支表示目标被外部取消。
std::cout<<"[取消] 第 "<<i+1<<" 点被外部取消（CANCELED）。"<<std::endl;
// 这行代码打印取消提示。
shibai_shu++;
// 这行代码让失败计数加 1。
break;
// 这条语句结束取消分支。
default:
// 这个分支兜底未知状态码。
std::cout<<"[未知] 第 "<<i+1<<" 点返回未知结果码。"<<std::endl;
// 这行代码打印未知状态告警。
shibai_shu++;
// 这行代码让失败计数加 1。
break;
// 这条语句结束兜底分支。
}
// 这个右大括号结束结果码判断分支。
}
// 这个右大括号结束单轮点位循环。

std::cout<<"===== 第 "<<lunshu<<" 轮巡逻结束 ====="<<std::endl;
// 这行代码打印每轮收尾线。
}
// 这个右大括号结束动态多轮巡逻循环。

std::cout<<"巡逻结束汇总：成功="<<chenggong_shu<<"，超时取消="<<chaoshi_shu<<"，失败/拒绝="<<shibai_shu<<std::endl;
// 这行代码汇总全部巡逻结果。

rclcpp::shutdown();
// 这行代码关闭 ROS 2 上下文并释放资源。

return 0;
// 这条语句让程序正常退出。
}
// 这个右大括号结束 main 主函数定义。
```

---

## 6. 留空手敲版（盖住参考答案，手填 6 处核心空位）

```cpp
// 空①：先检查参数类型再取值
if(yige.______(1)______!=rclcpp::ParameterType::PARAMETER_INTEGER) {
jieguo.successful=false;
jieguo.reason="zonglunshu 必须是整数类型";
return jieguo;
}

// 空②：原子变量写入新值
dongtai_zonglunshu.______(2)______(xin_lunshu);

// 空③：先声明带描述符的整数参数
jiedian->______(3)______<int>(
"zonglunshu",
2,
lunshu_miaoshu
);

// 空④：读取浮点数组参数
std::vector<double> luxian_x=jiedian->get_parameter("luxian_x").______(4)______();

// 空⑤：注册动态参数回调并保存句柄保活
auto canshu_jubing=jiedian->______(5)______(
canshu_huidiao
);

// 空⑥：外层循环动态读取最新总轮数
for(int lunshu=1;lunshu<=dongtai_zonglunshu.______(6)______()&&rclcpp::ok();lunshu++) {
```

<details>
<summary>点击展开填空答案对照</summary>

1. `get_type()`
2. `store`
3. `declare_parameter`
4. `as_double_array`
5. `add_on_set_parameters_callback`
6. `load`

</details>

---

## 7. 30 秒秋招模拟面试追问

**追问 1：ROS 2 里为什么必须先 `declare_parameter` 才能 `get_parameter`？**
- **30 秒答法**：ROS 2 默认开启“严格备案”模式，节点只允许读取提前声明过的参数（名称、类型、默认值、范围都要登记）。这样既防止 YAML 里拼错参数名被悄悄忽略，也方便 `ros2 param describe` 生成自描述接口，避免 ROS 1 时代“全局参数池随便塞、改错名字查半天”的乱象。

**追问 2：`add_on_set_parameters_callback` 返回的 `SharedPtr` 句柄为什么绝对不能丢？**
- **30 秒答法**：这个句柄就像“回调聘书”，ROS 2 内部只拿弱引用或受句柄生命周期管控。如果不把它存进成员变量或 `main()` 局部变量里，函数返回后句柄析构会自动注销回调，表现就是 `ros2 param set` 还能成功改参数，但你的校验函数根本不再触发。

**追问 3：`on_set_parameters_callback` 回调里能不能直接调用 `set_parameter`？**
- **30 秒答法**：不能，会直接抛出 `ParameterModifiedInCallbackException`（防止回调里再改参数形成无限递归死循环）。正确做法是在回调里只校验和更新自己维护的业务变量（如 `std::atomic`）；而且必须“先校验完整批参数，全部通过后再统一写入”，防止改一半失败。

**追问 4：动态修改参数时，遇到“单线程没问题、将来换 `MultiThreadedExecutor` 怎么办”？**
- **30 秒答法**：`on_set_parameters_callback` 会在执行器线程里被触发，和主循环/控制线程可能并发读写。对于单个标量（轮数、超时、打印间隔）可以用 `std::atomic` 零锁安全共享；如果是一组需要保持强一致性的参数结构体（比如速度上下限+加速度），就需要用 `std::mutex` 加锁或双缓冲指针切换。

---

## 8. 模板启用方法（暂不默认编译）

`src/jazzy_cpp_smoke/src/patrol_day24_params_template.cpp` 目前**未加入** `src/jazzy_cpp_smoke/CMakeLists.txt`，不会影响现有工程编译。当你完成 TODO 并准备编译实测时，在 `CMakeLists.txt` 中临时增加：

```cmake
add_executable(patrol_day24 src/patrol_day24_params_template.cpp)
target_compile_features(patrol_day24 PUBLIC cxx_std_17)
ament_target_dependencies(
  patrol_day24
  "rclcpp"
  "rclcpp_action"
  "rcl_interfaces"
  "nav2_msgs"
)
```

并在 `install(TARGETS ...)` 列表里补上 `patrol_day24`（顶部 `find_package(rcl_interfaces REQUIRED)` 若需要显式声明可一并加上，并在 `package.xml` 加 `<depend>rcl_interfaces</depend>`；本机 ROS 2 Jazzy 下 `rclcpp` 已传递引入 `rcl_interfaces` 头文件）。编译与实测命令：

```bash
cd ~/ros2_ws
colcon build --packages-select jazzy_cpp_smoke
source install/setup.bash
ros2 run jazzy_cpp_smoke patrol_day24 --ros-args --params-file src/jazzy_cpp_smoke/config/patrol_params.yaml -p use_sim_time:=true
```
