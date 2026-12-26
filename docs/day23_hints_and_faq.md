# ROS2 Day 23 强化通关包：分步提示卡、报错排查表与完整参考答案

> 导航：[Day 23 指南](day23_practice_guide.md) · **Day 23 答案** · [Day 24](day24_practice_guide.md) · [Day 25](day25_practice_guide.md) · [总手册与架构图](day23_25_handbook_and_faq.md) · [离线复习台](day23_25_study_hub.html)  
> 配套骨架文件：`src/jazzy_cpp_smoke/src/patrol_day23_template.cpp`  
> 配套挖空指南：`docs/day23_practice_guide.md`  
> 参考基线：`src/jazzy_cpp_smoke/src/patrol_node.cpp`（**请勿修改或覆盖原文件**，保证 Day 22 随时可跑）  
> 启用说明：`patrol_day23_template.cpp` 默认**未加入** `CMakeLists.txt`，不影响现有 `colcon build`；启用编译方法见 `docs/day23_practice_guide.md` 第 4 节。

---

## 1. 核心概念大白话速记（“遥控小车 / 代驾总管”比喻）

把整个导航系统想象成**“你雇了一个代驾总管（Nav2），让它开你的遥控小车去 4 个地点巡逻”**：

| 概念 | 代驾总管大白话比喻 | 一句话核心区别 |
| :--- | :--- | :--- |
| `NavigateToPose` Action | **长途派单专线** | 不是发完短信就不管（Topic），也不是一秒秒干等（Service），而是“接单给回执 → 途中报位置 → 到站结账”。 |
| `GoalHandle`（`jieshou_qi`） | **代驾接单回执小票** | 小票为空说明被总管拒单（比如目的地画在墙里）；后续查结果和退单都得凭这张小票。 |
| `feedback_callback`（`jindu_huidiao`） | **代驾途中报距微信** | 几十分之一秒就发一条太吵，需要自己看表节流，大概每 `1.0` 秒看一眼剩余米数。 |
| `std::chrono::steady_clock` | **裁判手里的跑表** | 墙上挂钟（`system_clock`）可能被联网校时调前调后；跑表只会往前走，做节流最稳。 |
| `spin_until_future_complete` 超时版 | **设了闹钟等回电** | 光打完电话走人不行，得边等边接听代驾的进度微信；闹钟响了还没送到，马上进入退单逻辑。 |
| `async_cancel_goal` | **正式打电话退单** | 只在代码里 `continue` 就像你单方面拉黑代驾，但代驾还在往旧地址猛开，容易和下一单撞车。 |
| `FutureReturnCode::SUCCESS` vs `ResultCode::SUCCEEDED` | **“电话打通了” vs “人真的送到站了”** | 前者只说明你拿到了结算单；打开结算单看 `.code`，才分得清是真送到（`SUCCEEDED`）、半路抛锚（`ABORTED`）还是被别人取消（`CANCELED`）。 |

---

## 2. 六处 TODO 分步提示卡（卡住了就逐级揭开）

### TODO(Day23) #1：`jindu_huidiao` 进度回调与打印节流

- **一级思路**：进回调先拿“现在跑表时间”，看距离上次打印有没有超过 `dayin_jiange` 秒；没到就直接 `return`，到了就打印 `distance_remaining` 并立刻记下本次时间。
- **二级伪代码**：
  ```text
  现在时间 = steady_clock::now()
  如果 上次时间 不是初始最小值 且 (现在时间 - 上次时间) < dayin_jiange 秒：直接返回
  打印 "剩余距离: X.XX 米"
  上次时间 = 现在时间
  ```
- **三级关键 API**：
  - 时间差转秒：`std::chrono::duration<double>(xianzai-shangci_dayin).count()`
  - 保留两位小数：`std::fixed<<std::setprecision(2)<<fankui->distance_remaining`
  - **易踩坑**：别忘了判 `shangci_dayin!=std::chrono::steady_clock::time_point::min()`！否则对 `min()` 做减法可能触发有符号整数溢出（未定义行为）。

### TODO(Day23) #2：绑定普通函数回调并发送目标

- **一级思路**：填一份“派单附加选项单” `SendGoalOptions`，把微信接线员 `jindu_huidiao` 的名字直接写进 `feedback_callback`，然后连同目标一起发给代驾总管；等总管回执（小票），没拿到票就记失败并跳下一站。
- **二级伪代码**：
  ```text
  选项.feedback_callback = jindu_huidiao
  受理future = 客户端.async_send_goal(目标, 选项)
  如果 等待(受理future) != SUCCESS：按 Ctrl+C 中断处理并 break
  回执 = 受理future.get()
  如果 回执为空：失败数++，continue
  ```
- **三级关键 API**：
  - `rclcpp_action::Client<Nav>::SendGoalOptions xuanxiang;`（注意是 `Client<Nav>::SendGoalOptions`，不是 `Nav::SendGoalOptions`！原骨架注释与旧版提示里有笔误，这里以实际编译为准）
  - `xuanxiang.feedback_callback=jindu_huidiao;`（普通两参数函数直接赋值，不用 lambda，不用 `std::bind`）
  - `rclcpp::spin_until_future_complete(jiedian,fasong_future)`

### TODO(Day23) #3：带超时的结果等待

- **一级思路**：在预约好结果 `jieguo_future` 后，给 `spin_until_future_complete` 多传第三个参数“闹钟秒数”，别再无限死等。
- **二级伪代码**：
  ```text
  等待状态 = spin_until_future_complete(节点, 结果future, 闹钟秒数)
  ```
- **三级关键 API**：
  - `dengdai_zhuangtai=rclcpp::spin_until_future_complete(jiedian,jieguo_future,std::chrono::seconds(chaoshi_miao));`
  - **易踩坑**：第三个参数必须是 `std::chrono::duration`（如 `std::chrono::seconds(chaoshi_miao)`），不能直接传 `int`。

### TODO(Day23) #4：超时后主动取消目标

- **一级思路**：闹钟响了先喊一声超时，然后立刻正式打电话退单（`async_cancel_goal`），并给退单本身也设一个短闹钟（比如 `5` 秒）防止 Nav2 卡死时连退单也卡住；最后超时计数加 1。
- **二级伪代码**：
  ```text
  打印 超时告警
  取消future = 客户端.async_cancel_goal(回执)
  取消状态 = 等待(取消future, 5秒)
  根据取消状态打印 "已确认取消" 或 "取消等待超时/中断"
  超时数++
  continue
  ```
- **三级关键 API**：
  - `auto quxiao_future=kehu->async_cancel_goal(jieshou_qi);`
  - `std::chrono::seconds(5)` 作为取消确认的保护超时。

### TODO(Day23) #5：解析 Action 最终结果码

- **一级思路**：确认等到了结算单（`dengdai_zhuangtai==SUCCESS`）后，拆开结算单看 `.code`，分四种情况记账：`SUCCEEDED`、`ABORTED`、`CANCELED`、其它兜底。
- **二级伪代码**：
  ```text
  结算单 = 结果future.get()
  switch (结算单.code):
    SUCCEEDED -> 打印到达 + 成功数++
    ABORTED   -> 打印中止及 error_code/error_msg + 失败数++
    CANCELED  -> 打印被取消 + 失败数++
    default   -> 打印未知状态 + 失败数++
  ```
- **三级关键 API**：
  - `auto jieguo=jieguo_future.get();`
  - 枚举位于 `rclcpp_action::ResultCode::SUCCEEDED` 等；Nav2 附加错误码位于 `jieguo.result->error_code` 与 `jieguo.result->error_msg`（注意先判空 `if(jieguo.result)` 再解引用）。

### TODO(Day23) #6：外层多轮循环巡逻与优雅退出

- **一级思路**：把原本写死的 `int lunshu=1;` 升级成 `for` 循环，从 `1` 跑到 `zonglunshu`，条件里顺带盯着 `rclcpp::ok()`，每轮开头结尾打印分隔线。
- **二级伪代码**：
  ```text
  for (轮数=1; 轮数<=总轮数 且 rclcpp::ok(); 轮数++):
      原有单轮巡逻代码
      打印 "第 X 轮结束"
  ```
- **易踩坑**：如果运行中按了 `Ctrl+C`，内层 `for` 会停、`spin_until_future_complete` 会返回 `INTERRUPTED`，外层 `for` 因为有 `&&rclcpp::ok()` 也会立刻收工。

---

## 3. 常见编译 / 运行报错排查表

| 报错 / 现象 | 常见原因（大白话） | 解决动作 |
| :--- | :--- | :--- |
| `'SendGoalOptions' is not a member of 'Nav'` | 误把 `SendGoalOptions` 写在了消息类型 `Nav` 下面 | 改成 `rclcpp_action::Client<Nav>::SendGoalOptions xuanxiang;`（已同步修正骨架与指南）。 |
| `unused parameter 'mubiao_jubing' [-Werror=unused-parameter]` | 回调里没用到回执参数，`-Wextra` 嫌你留着没管 | 保留 `(void)mubiao_jubing;` 这行，告诉编译器“我知道没用，故意的”。 |
| `no match for 'operator='`（`feedback_callback` 报错） | 函数签名写错了（比如漏了 `const`） | 严格对照：`void jindu_huidiao(GoalHandle::SharedPtr, const std::shared_ptr<const Nav::Feedback>)`。 |
| `'setprecision' is not a member of 'std'` | 忘了带控制小数位数的工具包 | 检查顶部是否包含 `#include <iomanip>`。 |
| `no matching function for call to 'spin_until_future_complete'` | 超时参数直接传了 `int` 秒数，没包成时间段 | 改成 `std::chrono::seconds(chaoshi_miao)`。 |
| `warning: comparison of integer expressions of different signedness [-Wsign-compare]` | `int i` 和无符号 `luxian.size()` 直接比大小 | 写成 `i<(int)luxian.size()`（与原骨架一致）。 |
| `jindu_huidiao` **一行也不打印** | ① 忘了赋值 `xuanxiang.feedback_callback=jindu_huidiao;` ② 调 `async_send_goal` 时没把 `xuanxiang` 传进去 ③ 等待时没用 `spin_until_future_complete` | 逐项核对 TODO #2 与 #3，确保 `async_send_goal(mubiao,xuanxiang)`。 |
| 终端被 `剩余距离` **疯狂刷屏** | 打印完忘了更新 `shangci_dayin=xianzai;` | 在 `std::cout` 下方补上 `shangci_dayin=xianzai;`。 |
| 超时打印了，但**小车还在拼命往旧点开** | 超时分支只写了 `continue`，没发取消请求 | 在 `continue` 前补上 `async_cancel_goal(jieshou_qi)` 并等待取消完成。 |
| 等待超时或按 `Ctrl+C` 后程序**崩了/抛异常** | 没先检查 `dengdai_zhuangtai==SUCCESS` 就直接调用 `jieguo_future.get()` | 确保 `TIMEOUT` 分支 `continue`、非 `SUCCESS` 分支 `break`，只有通过后才 `.get()`。 |
| 明明撞墙停住了，终端却说“已到达” | 只看了 `spin_until_future_complete` 的返回值，没看 `jieguo.code` | 必须用 `switch(jieguo.code)` 区分 `SUCCEEDED` / `ABORTED` / `CANCELED`。 |
| 一直卡在 `正在等待 Nav2 导航服务上线...` | Nav2 没起全，或 WSL2 下 CycloneDDS UDP 分片丢包 | 检查 `nav2.launch.py` 是否全部 `active [3]`，并对照 `docs/wsl2_cyclonedds_troubleshooting.md`。 |
| 小车每发一个点都报“目标点被 Nav2 拒绝” | 坐标落进障碍物/墙体，或 AMCL 初始位姿没设对 | 在 RViz2 检查绿箭头位置是否正常，坐标先用 `day22` 已验证的 4 个安全点。 |

---

## 4. 完整参考答案（逐行下方中文注释，明确主语）

> 以下代码直接对应 `src/jazzy_cpp_smoke/src/patrol_day23_template.cpp`，已按 C++17 + `-Wall -Wextra -Wpedantic` 规范检查。**对照理解后再盖住自己手敲！**

```cpp
#include <iostream>
// 这行预处理器命令引入标准输入输出库，让程序能向终端打印提示日志。
#include <iomanip>
// 这行预处理器命令引入格式控制库，让程序能用 fixed 和 setprecision 保留两位小数。
#include <vector>
// 这行预处理器命令引入动态数组容器，让程序能用 luxian 存放多个巡逻点。
#include <chrono>
// 这行预处理器命令引入时间库，让程序能使用跑表 steady_clock 和秒数时长 seconds。
#include <memory>
// 这行预处理器命令引入智能指针库，让程序能使用 std::shared_ptr 接收回调数据。
#include <cmath>
// 这行预处理器命令引入数学库，让程序能用 std::isfinite 拦截 NaN/Inf 距离异常。
#include <rclcpp/rclcpp.hpp>
// 这行预处理器命令引入 ROS 2 C++ 核心库，让程序能创建节点与驱动事件循环。
#include <rclcpp_action/rclcpp_action.hpp>
// 这行预处理器命令引入 ROS 2 Action 客户端库，让程序能向代驾总管发单和退单。
#include <nav2_msgs/action/navigate_to_pose.hpp>
// 这行预处理器命令引入 Nav2 单点导航消息定义，让程序认识目标、反馈与结果结构。

using Nav=nav2_msgs::action::NavigateToPose;
// 这条别名声明把 Nav2 的长类型名缩短为 Nav，方便后面代码简洁易读。

using GoalHandle=rclcpp_action::ClientGoalHandle<Nav>;
// 这条别名声明把导航接单回执句柄缩短为 GoalHandle，方便回调函数和主函数共用。

struct Point {
// 这个结构体模板定义单个巡逻点的数据形状，用来打包横纵坐标。
double x;
// 这个成员变量存放巡逻点在 map 地图坐标系里的横坐标（米）。
double y;
// 这个成员变量存放巡逻点在 map 地图坐标系里的纵坐标（米）。
};
// 这个右大括号结束 Point 结构体定义。

std::chrono::steady_clock::time_point shangci_dayin=std::chrono::steady_clock::time_point::min();
// 这个全局变量记录上一次打印进度的跑表时刻，初值设为最小值代表“新点位还没打印过”。

double dayin_jiange=1.0;
// 这个全局变量规定进度微信的节流间隔为 1.0 秒，防止终端被高频反馈刷屏。

void jindu_huidiao(
// 这个普通回调函数负责接听代驾总管发来的实时导航进度反馈。
GoalHandle::SharedPtr mubiao_jubing,
// 这个参数接收当前导航任务的回执小票指针，与 Nav2 回调签名保持一致。
const std::shared_ptr<const Nav::Feedback> fankui
// 这个只读指针参数装着代驾途中上报的实时距离、耗时与恢复次数等数据。
) {
// 这行结束参数列表并开启 jindu_huidiao 函数体。
(void)mubiao_jubing;
// 这条语句显式告诉编译器函数故意未使用回执参数，避免触发 -Wextra 警告。

if(!fankui) {
// 这行判断回调指针是否为空，防止偶发空反馈让程序崩溃。
return;
// 这条语句在收到空反馈时让函数立刻安全返回。
}
// 这个右大括号结束空指针检查分支。

auto xianzai=std::chrono::steady_clock::now();
// 这行代码让回调读取当前单调跑表时刻，不受系统联网校时倒跳影响。

double dangqian_jiange=dayin_jiange;
// 这行代码先拷一份节流间隔，方便后面做异常兜底。
if(!std::isfinite(dangqian_jiange)||dangqian_jiange<=0.0) {
// 这行防御节流间隔被误改为 NaN、Inf 或负数。
dangqian_jiange=1.0;
// 这行代码把异常节流间隔钳制回安全的 1.0 秒。
}
// 这个右大括号结束节流间隔异常兜底分支。

if(shangci_dayin!=std::chrono::steady_clock::time_point::min()) {
// 这行先确认之前已经打印过一次，避免对时间最小值做减法引发溢出。
double jingguo_miao=std::chrono::duration<double>(xianzai-shangci_dayin).count();
// 这行代码算出当前时刻距离上次打印已经过了多少秒。
if(jingguo_miao<dangqian_jiange) {
// 这行判断间隔时间是否还不到节流阈值。
return;
// 这条语句在间隔未到时让函数直接跳过本次打印，达到节流效果。
}
// 这个右大括号结束间隔判断分支。
}
// 这个右大括号结束首次打印判断分支。

if(!std::isfinite(fankui->distance_remaining)) {
// 这行拦截 NaN 或 Inf 等异常剩余距离，避免日志误导排障。
std::cout<<"[进度异常] 收到非有限剩余距离，已跳过显示。"<<std::endl;
// 这行代码提醒用户关注 Nav2 定位或规划器状态。
shangci_dayin=xianzai;
// 这行代码仍然更新上次打印时刻，防止异常值高频刷屏。
return;
// 这条语句安全结束本次回调。
}
// 这个右大括号结束剩余距离异常拦截分支。

double xianshi_juli=fankui->distance_remaining<0.0f?0.0:(double)fankui->distance_remaining;
// 这行代码把偶发的微弱负数抖动钳制为 0.00 米。

std::cout<<"[进度反馈] 距离目标点剩余 "<<std::fixed<<std::setprecision(2)<<xianshi_juli<<" 米"<<std::endl;
// 这行代码把剩余距离按两位小数格式打印到终端，方便观察小车是否持续靠近目标。

shangci_dayin=xianzai;
// 这行代码把“上次打印时刻”更新为刚才的时刻，保证下一秒前不再重复刷屏。
}
// 这个右大括号结束 jindu_huidiao 回调函数定义。

int main(int a,char* b[]) {
// 这个主函数是整个巡逻节点的启动入口，参数接收命令行参数。
rclcpp::init(a,b);
// 这行代码让 ROS 2 框架完成初始化，使程序能接入 DDS 通信网络。

auto jiedian=rclcpp::Node::make_shared("patrol_day23_node");
// 这行代码创建名为 patrol_day23_node 的节点对象，作为客户端运行宿主。

auto kehu=rclcpp_action::create_client<Nav>(
// 这行代码开始创建连接代驾总管的 Action 客户端 kehu。
jiedian,
// 这个参数把客户端挂到刚才创建的 jiedian 节点下面。
"navigate_to_pose"
// 这个参数指定要拨打的 Nav2 导航专线名称。
);
// 这行结束客户端创建函数调用。

while(rclcpp::ok()&&!kehu->wait_for_action_server(std::chrono::seconds(2))) {
// 这个循环每 2 秒让客户端敲门检查 Nav2 服务是否上线，同时响应 Ctrl+C。
std::cout<<"正在等待 Nav2 导航服务上线..."<<std::endl;
// 这行代码向终端提示程序正在等待，证明节点没有卡死。
}
// 这个右大括号结束等待服务端上线的循环。

if(!rclcpp::ok()) {
// 这行判断程序是否在等待期间收到了 Ctrl+C 中断信号。
rclcpp::shutdown();
// 这行代码让 ROS 2 清理上下文资源，保证进程体面退出。
return 0;
// 这条语句让主函数以正常状态码 0 结束运行。
}
// 这个右大括号结束中断检查分支。

std::vector<Point> luxian={
// 这个容器变量用来存放整条巡逻路线的目标点清单。
{2.0,2.5},
// 这个元素是第 1 个巡逻点在 map 下的坐标。
{-1.5,3.0},
// 这个元素是第 2 个巡逻点在 map 下的坐标。
{0.0,-2.5},
// 这个元素是第 3 个巡逻点在 map 下的坐标。
{0.0,0.0}
// 这个元素是第 4 个巡逻点（回到起点原点）。
};
// 这行结束巡逻点数组初始化。

int zonglunshu=2;
// 这个变量规定整条路线总共要跑 2 轮巡逻。

int chaoshi_miao=45;
// 这个变量规定单个巡逻点最长允许跑 45 秒，超时就主动退单。

if(luxian.empty()||zonglunshu<=0||chaoshi_miao<=0) {
// 这行在启动导航前防御空路线、非正轮数或非正超时参数。
std::cout<<"[错误] 路线为空或轮数/超时时间必须大于 0，安全退出。"<<std::endl;
// 这行代码打印清晰的中文配置错误原因。
rclcpp::shutdown();
// 这行代码释放 ROS 2 上下文资源。
return 1;
// 这条语句以错误状态码 1 结束主函数。
}
// 这个右大括号结束启动边界检查分支。

int chenggong_shu=0;
// 这个计数器记录小车真正到达目标点（SUCCEEDED）的次数。

int chaoshi_shu=0;
// 这个计数器记录小车因超时而被程序主动退单取消的次数。

int shibai_shu=0;
// 这个计数器记录目标被拒单、ABORTED、CANCELED 或未知失败的次数。

for(int lunshu=1;lunshu<=zonglunshu&&rclcpp::ok();lunshu++) {
// 这个外层循环控制巡逻从第 1 轮跑到第 zonglunshu 轮，并在 Ctrl+C 时停止开新轮。
std::cout<<"===== 开始第 "<<lunshu<<" 轮巡逻 ====="<<std::endl;
// 这行代码打印当前轮次横幅，方便在长日志里一眼切分每轮结果。

for(int i=0;i<(int)luxian.size()&&rclcpp::ok();i++) {
// 这个内层循环按顺序遍历本轮的每个巡逻点，遇到 Ctrl+C 就停止继续派单。
Nav::Goal mubiao;
// 这个局部对象用来组装即将发送给代驾总管的一张派单请求。

mubiao.pose.header.frame_id="map";
// 这行代码声明目标坐标是写在全局 map 地图坐标系里的。

mubiao.pose.header.stamp=jiedian->now();
// 这行代码给派单盖上当前节点时间戳，与 Nav2 时间基准保持一致。

mubiao.pose.pose.position.x=luxian[i].x;
// 这行代码把当前巡逻点的横坐标填进派单目标位置里。

mubiao.pose.pose.position.y=luxian[i].y;
// 这行代码把当前巡逻点的纵坐标填进派单目标位置里。

mubiao.pose.pose.orientation.w=1.0;
// 这行代码把目标朝向设为默认正前方（0 度四元数），保证姿态数据合法。

std::cout<<"[第 "<<lunshu<<" 轮] 出发前往第 "<<i+1<<" 个巡逻点 ("<<luxian[i].x<<", "<<luxian[i].y<<")"<<std::endl;
// 这行代码告诉用户程序即将派单前往哪一轮的第几个点及具体坐标。

shangci_dayin=std::chrono::steady_clock::time_point::min();
// 这行代码在每次派新单前重置节流跑表，让新点位的首条反馈能立刻显示。

GoalHandle::SharedPtr jieshou_qi;
// 这个句柄变量准备接住 Nav2 受理派单后发回的回执小票。

rclcpp_action::Client<Nav>::SendGoalOptions xuanxiang;
// 这个选项结构体用来告诉客户端派单时要挂载哪些回调函数（注意定义在 Client<Nav> 下）。

xuanxiang.feedback_callback=jindu_huidiao;
// 这行代码把普通函数 jindu_huidiao 绑定为途中进度反馈接线员，不用 lambda。

auto fasong_future=kehu->async_send_goal(
// 这行代码让客户端异步发出派单请求，先拿到“等回执”的凭证。
mubiao,
// 这个参数传入刚填好的目的地目标对象。
xuanxiang
// 这个参数传入挂好了进度回调函数的发送选项。
);
// 这行结束异步发送目标函数调用。

auto shouli_zhuangtai=rclcpp::spin_until_future_complete(
// 这行代码让节点边跑回调边等待 Nav2 回复是否接单。
jiedian,
// 这个参数告诉 ROS 2 驱动哪一个节点的回调队列。
fasong_future
// 这个参数指定要等待完成的是“派单受理回执”凭证。
);
// 这行结束等待受理回执的函数调用。

if(shouli_zhuangtai!=rclcpp::FutureReturnCode::SUCCESS) {
// 这行检查等待回执期间是否被 Ctrl+C 中断或异常打断。
std::cout<<"等待 Nav2 受理目标被中断，准备退出巡逻。"<<std::endl;
// 这行代码提示中断发生在“接单确认”阶段。
break;
// 这条语句让程序立刻跳出本轮点位循环准备收尾。
}
// 这个右大括号结束接单中断分支。

jieshou_qi=fasong_future.get();
// 这行代码从已完成的凭证里取出 Nav2 给的接单回执小票。

if(!jieshou_qi) {
// 这行检查回执小票是否为空，为空代表 Nav2 拒绝了本目标点。
std::cout<<"[拒绝] 第 "<<i+1<<" 个巡逻点被 Nav2 拒绝，跳过本点。"<<std::endl;
// 这行代码打印拒单提醒，提示你排查坐标是否在墙内或定位异常。
shibai_shu++;
// 这行代码让失败计数加 1，保证最终汇总账目准确。
continue;
// 这条语句跳过当前点位的后续等待，直接去下一站。
}
// 这个右大括号结束拒单处理分支。

auto jieguo_future=kehu->async_get_result(jieshou_qi);
// 这行代码让客户端凭回执小票向 Nav2 预约最终到达结算单。

rclcpp::FutureReturnCode dengdai_zhuangtai=rclcpp::spin_until_future_complete(
// 这行代码让节点边接听进度微信边等结算单，同时给本次等待设好超时闹钟。
jiedian,
// 这个参数指定由 jiedian 节点继续驱动 feedback 回调执行。
jieguo_future,
// 这个参数指定等待的是最终导航结果凭证。
std::chrono::seconds(chaoshi_miao)
// 这个参数把单点最长耗时限制设为 chaoshi_miao 秒。
);
// 这行结束带超时等待结果的函数调用。

if(dengdai_zhuangtai==rclcpp::FutureReturnCode::TIMEOUT) {
// 这行判断是不是闹钟先响了（小车超过 chaoshi_miao 秒还没到达）。
std::cout<<"[超时] 第 "<<i+1<<" 个巡逻点超过 "<<chaoshi_miao<<" 秒，主动取消目标！"<<std::endl;
// 这行代码向终端发出超时告警，说明程序马上要打电话退单。

auto quxiao_future=kehu->async_cancel_goal(jieshou_qi);
// 这行代码让客户端凭回执小票向 Nav2 正式发出取消本单的请求。

auto quxiao_zhuangtai=rclcpp::spin_until_future_complete(
// 这行代码让程序短暂等待退单请求本身被 Nav2 处理完毕。
jiedian,
// 这个参数继续指定由 jiedian 节点驱动通信回调。
quxiao_future,
// 这个参数指定等待的是退单请求的确认凭证。
std::chrono::seconds(5)
// 这个参数给退单确认也加上 5 秒保护，防 Nav2 失联时死卡在这里。
);
// 这行结束等待取消完成的函数调用。

if(quxiao_zhuangtai==rclcpp::FutureReturnCode::SUCCESS) {
// 这行检查退单请求是否顺利收到 Nav2 的回复。
std::cout<<"[已取消] Nav2 已确认收到取消请求。"<<std::endl;
// 这行代码告知用户旧任务已经安全作废，可以放心发下一个点。
} else if(quxiao_zhuangtai==rclcpp::FutureReturnCode::INTERRUPTED) {
// 这个分支处理等待退单确认期间恰好按下 Ctrl+C 的情况。
std::cout<<"[中断] 等待取消确认期间收到中断信号，准备结束巡逻。"<<std::endl;
// 这行代码向用户区分中断与超时两种退单异常。
chaoshi_shu++;
// 这行代码依然记录刚才触发了超时取消保护。
break;
// 这条语句跳出本轮点位循环准备收尾。
} else {
// 这个分支处理退单回复自身超时的情况。
std::cout<<"[警告] 等待取消确认未在 5 秒内完成。"<<std::endl;
// 这行代码提醒用户检查 Nav2 是否卡死或通信中断。
}
// 这个右大括号结束取消确认分支。

chaoshi_shu++;
// 这行代码把超时取消计数器加 1。
continue;
// 这条语句跳过结果拆包，立刻切向下一个巡逻点。
}
// 这个右大括号结束超时保护分支。

if(dengdai_zhuangtai!=rclcpp::FutureReturnCode::SUCCESS) {
// 这行处理等待结果期间被 Ctrl+C 中断等非成功情况，避免强行 .get() 崩溃。
std::cout<<"等待导航结果被中断，准备结束巡逻。"<<std::endl;
// 这行代码提示程序是被人手动中断，而非小车超时。
break;
// 这条语句跳出当前内层点位循环。
}
// 这个右大括号结束中断检查分支。

auto jieguo=jieguo_future.get();
// 这行代码在确认等待成功后，安全拆开 Nav2 返回的最终结算单。

switch(jieguo.code) {
// 这条分支语句让程序根据结算单里的真实状态码分别记账。
case rclcpp_action::ResultCode::SUCCEEDED:
// 这个分支对应小车真的成功抵达目标点。
std::cout<<"[成功] 已到达第 "<<i+1<<" 个巡逻点！"<<std::endl;
// 这行代码向终端报喜，确认本次点位达成。
chenggong_shu++;
// 这行代码把成功计数器加 1。
break;
// 这条语句结束 SUCCEEDED 分支，防止贯穿到下一分支。

case rclcpp_action::ResultCode::ABORTED:
// 这个分支对应 Nav2 规划失败或小车受困后主动中止了任务。
std::cout<<"[中止] 第 "<<i+1<<" 个巡逻点执行中止（ABORTED）。"<<std::endl;
// 这行代码告诉用户本点被 Nav2 中止了，并没有到达。
if(jieguo.result) {
// 这行先判空再读取 Nav2 附带的 Result 详情，防空指针解引用。
std::cout<<"  原因码 error_code="<<jieguo.result->error_code<<"，说明="<<jieguo.result->error_msg<<std::endl;
// 这行代码把 Nav2 的细分错误码和文字原因打印出来辅助排障。
}
// 这个右大括号结束 result 判空分支。
shibai_shu++;
// 这行代码把失败计数器加 1。
break;
// 这条语句结束 ABORTED 分支。

case rclcpp_action::ResultCode::CANCELED:
// 这个分支对应目标在途中被 RViz2 或其它外部节点取消了。
std::cout<<"[取消] 第 "<<i+1<<" 个巡逻点被外部取消（CANCELED）。"<<std::endl;
// 这行代码说明这不是超时取消，而是外部发出了取消指令。
shibai_shu++;
// 这行代码把本次未完成的点位计入失败/未达账目。
break;
// 这条语句结束 CANCELED 分支。

default:
// 这个兜底分支处理 UNKNOWN 等其它未列出的异常结果码。
std::cout<<"[未知] 第 "<<i+1<<" 个巡逻点返回未知状态码。"<<std::endl;
// 这行代码提示用户遇到了预期之外的结果状态。
shibai_shu++;
// 这行代码保守地把未知状态计入失败计数。
break;
// 这条语句结束 default 分支。
}
// 这个右大括号结束结果状态码 switch 分支。
}
// 这个右大括号结束单轮巡逻点循环。

std::cout<<"===== 第 "<<lunshu<<" 轮巡逻结束 ====="<<std::endl;
// 这行代码打印每轮收尾线，方便你区分多轮巡逻的边界。
}
// 这个右大括号结束外层多轮巡逻循环。

std::cout<<"巡逻结束汇总：成功="<<chenggong_shu<<"，超时取消="<<chaoshi_shu<<"，失败/拒绝="<<shibai_shu<<std::endl;
// 这行代码在退出前一次性汇总三类结果数字，方便验收任务指标。

rclcpp::shutdown();
// 这行代码关闭 ROS 2 运行环境并释放所有通信资源。

return 0;
// 这条语句让主函数返回 0，表示程序正常收工退出。
}
// 这个右大括号结束 main 主函数定义。
```

---

## 5. 留空手敲版（盖住上面答案，填完 6 处核心空位）

```cpp
// 空①：进度节流计算间隔（steady_clock 差值转秒）
auto xianzai=______(1)______;
if(shangci_dayin!=std::chrono::steady_clock::time_point::min()) {
double jingguo_miao=std::chrono::duration<double>(xianzai-shangci_dayin).count();
if(jingguo_miao<dayin_jiange) {
return;
}
}
std::cout<<"剩余距离="<<fankui->distance_remaining<<" 米"<<std::endl;
shangci_dayin=______(2)______;

// 空②：绑定普通函数回调并发送目标
rclcpp_action::Client<Nav>::SendGoalOptions xuanxiang;
xuanxiang.______(3)______=jindu_huidiao;
auto fasong_future=kehu->async_send_goal(
mubiao,
xuanxiang
);

// 空③：带超时等待结果
rclcpp::FutureReturnCode dengdai_zhuangtai=rclcpp::spin_until_future_complete(
jiedian,
jieguo_future,
______(4)______
);

// 空④：超时后正式退单
auto quxiao_future=kehu->______(5)______(jieshou_qi);

// 空⑤：拆开结果并判断真实成功码
auto jieguo=jieguo_future.get();
if(jieguo.code==______(6)______) {
chenggong_shu++;
}
```

<details>
<summary>点击展开填空答案对照</summary>

1. `std::chrono::steady_clock::now()`
2. `xianzai`
3. `feedback_callback`
4. `std::chrono::seconds(chaoshi_miao)`
5. `async_cancel_goal`
6. `rclcpp_action::ResultCode::SUCCEEDED`

</details>

---

## 6. 30 秒秋招模拟面试追问

**追问 1：`spin_until_future_complete` 返回 `SUCCESS`，是不是说明导航一定到达了？**
- **30 秒答法**：不是。`FutureReturnCode::SUCCESS` 只代表客户端“顺利拿到了 Nav2 回传的结果消息”，相当于代驾的结算单寄到了我手里；到底有没有送到目的地，必须再拆开 `jieguo_future.get().code`，判断是不是 `rclcpp_action::ResultCode::SUCCEEDED`，区分 `ABORTED` 和 `CANCELED`。

**追问 2：单点等待超时后，为什么不能直接 `continue` 发下一个点？**
- **30 秒答法**：`continue` 只是客户端自己不听了，但 Nav2 服务端里的旧目标还在执行，小车可能继续朝旧点撞去，或者和新目标抢控制权。工程上必须先调用 `async_cancel_goal(jieshou_qi)` 并短超时等待取消确认，让服务端干净收尾后再发新点。

**追问 3：进度打印节流为什么选 `steady_clock` 而不是 `system_clock`？**
- **30 秒答法**：`system_clock` 是墙上挂钟，会被 NTP 联网校时或手动改时间往回拨，算出来的间隔可能是负数，导致节流失效；`steady_clock` 是单调递增的“跑表”，只往前走不倒退，最适合做日志节流和耗时统计。

**追问 4：`feedback_callback` 为什么直接传普通函数名就行，不用 `std::bind` 或 lambda？**
- **30 秒答法**：`rclcpp_action::Client<Nav>::SendGoalOptions::feedback_callback` 的类型匹配两参数自由函数 `(GoalHandle::SharedPtr, const std::shared_ptr<const Nav::Feedback>)`。当回调只需要读取全局/静态状态或纯打印时，直接赋值普通函数指针零捕获、可读性高；只有需要绑定类成员函数 `this` 时，才常用 `std::bind` 或 lambda。
