# ROS2 Day 26 挖空练习指南：LifecycleNode 生命周期状态机与异常回滚

> 导航：**Day 26** · [Day 27](day27_practice_guide.md) · [Day 28](day28_practice_guide.md) · [Day 29](day29_practice_guide.md) · [Day 30](day30_practice_guide.md) · [总手册与架构图](day26_30_handbook_and_faq.md) · [离线复习台](day26_30_study_hub.html)  
> 配套骨架文件：`src/jazzy_cpp_smoke/src/lifecycle_day26_template.cpp`  
> 参考基线：Day 1–25 全部文件保持原样，本阶段新增代码均不改动现有 `CMakeLists.txt`。

---

## 1. 练习目标与大白话比喻（“遥控小车 / 工厂总闸”）

普通 `rclcpp::Node` 一创建就像**通电即开跑的玩具车**——地图还没加载完、雷达还没就绪，它就开始乱发速度指令。  
Nav2 全家桶（`amcl`、`controller_server`、`bt_navigator`）全部改用 `rclcpp_lifecycle::LifecycleNode`，就像给小车加了一套**四档电源总闸**：

| 状态 / 回调 | 工厂总闸大白话比喻 | 核心工程作用 |
| :--- | :--- | :--- |
| `Unconfigured` | **断电摆在台子上** | 节点刚创建，只读基础参数，不占雷达/内存/话题发布权。 |
| `on_configure` → `Inactive` | **接好水电但拉住手刹** | 申请发布者、订阅者、内存缓冲，但 `LifecyclePublisher` 仍静默不发速度。 |
| `on_activate` → `Active` | **松开手刹正式发车** | 调用 `sudu_fabuzhe_->on_activate()` 放行 `/cmd_vel`，启动控制节拍。 |
| `on_deactivate` → `Inactive` | **先踩刹车再回待机** | 停发指令前**先发一条零速 `Twist`**，再关闭发布者，防止底盘滑行撞墙。 |
| `on_cleanup` → `Unconfigured` | **拆线收工具归位** | 释放发布者与定时器，保证下次重新 `configure` 零泄漏、零脏状态。 |
| `on_shutdown` → `Finalized` | **报废下线不可复活** | 任意主状态都能直接关机进入终结态；若从 `Active` 关闭则先刹车再释放。 |
| `FAILURE` vs `ERROR` | **“暂时拒开回原地” vs “跳闸进急诊室”** | 返回 `FAILURE` 安全退回前驱状态；返回 `ERROR` 触发 `on_error`，兜底回收后退回 `Unconfigured`（若 `on_error` 也失败则锁死在 `Finalized`）。 |

---

## 2. 状态机流转图（Mermaid）

```mermaid
stateDiagram-v2
    [*] --> Unconfigured
    Unconfigured --> Inactive: configure (SUCCESS)
    Unconfigured --> Unconfigured: configure (FAILURE 回滚)
    Inactive --> Active: activate (SUCCESS)
    Inactive --> Inactive: activate (FAILURE 回滚)
    Active --> Inactive: deactivate (SUCCESS 先零速刹车)
    Inactive --> Unconfigured: cleanup (SUCCESS 释放资源)
    Unconfigured --> Finalized: shutdown
    Inactive --> Finalized: shutdown
    Active --> Finalized: shutdown (先刹车再释放)
    Inactive --> ErrorProcessing: 任意回调返回 ERROR
    Active --> ErrorProcessing: 任意回调返回 ERROR
    ErrorProcessing --> Unconfigured: on_error (SUCCESS 安全回滚)
    ErrorProcessing --> Finalized: on_error (FAILURE 不可恢复)
    Finalized --> [*]
```

---

## 3. 六处 TODO 分步提示卡与验收标准

### TODO(Day26) #1：`on_configure` 申请资源与异常回滚
- **提示**：先检查 `guzhang_zhuru_peizhi` / `guzhang_zhuru_peizhi_cuowu` 故障注入开关；正常时调用 `create_publisher<geometry_msgs::msg::Twist>("cmd_vel",10)` 创建生命周期发布者，置 `zhangben_.shangxing_yizai=true` 并累加 `peizhi_cishu`。
- **验收**：配置成功后处于 `Inactive`，此时调用 `publish()` 不会真的对外发送 `/cmd_vel`；故障注入 `FAILURE` 时回退 `Unconfigured` 且 `huigun_cishu` 递增。

### TODO(Day26) #2：`on_activate` 放行发布者与失败回滚
- **提示**：先确认 `sudu_fabuzhe_` 非空且未触发激活故障；然后调 `sudu_fabuzhe_->on_activate()`，同步更新 `sudu_fabuzhe_jihuo=true` 与 `dingshiqi_yikai=true`。
- **验收**：激活失败时仍停留在 `Inactive`，发布者保持 `is_activated()==false` 且 `huigun_cishu` 递增。

### TODO(Day26) #3：`on_deactivate` 先零速刹车再关闸
- **提示**：若 `sudu_fabuzhe_` 已激活，先构造全零 `geometry_msgs::msg::Twist` 并发布（记录 `shache_cishu++`），再调用 `sudu_fabuzhe_->on_deactivate()` 并关闭定时器和激活标记。
- **验收**：停用后 `sudu_fabuzhe_->is_activated()==false` 且 `shache_cishu` 增加。

### TODO(Day26) #4：`on_cleanup` 彻底释放资源
- **提示**：调用 `sudu_fabuzhe_.reset()` 释放智能指针，把 `shangxing_yizai`、`dingshiqi_yikai`、`sudu_fabuzhe_jihuo` 全部归零（保留历史 `peizhi_cishu` 与 `huigun_cishu` 统计）。
- **验收**：连续执行 `configure -> cleanup -> configure` 不泄漏、不残余脏状态。

### TODO(Day26) #5：`on_shutdown` 任意状态安全终结
- **提示**：如果从 `Active` 直接触发 `shutdown`，先发零速刹车并停用发布者，再统一释放全部资源；确保终结态 `sudu_fabuzhe_==nullptr`。
- **验收**：无论从 `Unconfigured`、`Inactive` 还是 `Active` 关机，都能平稳落入 `Finalized` 且零资源残留。

### TODO(Day26) #6：`on_error` 兜底急诊回收
- **提示**：先做安全刹车（如发布者仍激活），释放全部资源并 `huigun_cishu++`；可恢复时返回 `CallbackReturn::SUCCESS` 退回 `Unconfigured`，不可恢复开关开启时返回 `FAILURE` 落入 `Finalized`。
- **验收**：注入 `ERROR` 后自动走完 `ErrorProcessing -> Unconfigured`；不可恢复时落入 `Finalized`。

---

## 4. 常见编译 / 运行报错排查表

| 报错 / 现象 | 常见原因 | 解决动作 |
| :--- | :--- | :--- |
| `fatal error: rclcpp_lifecycle/lifecycle_node.hpp: No such file` | `CMakeLists.txt` 缺少 `rclcpp_lifecycle` 依赖 | 启用编译时添加 `find_package(rclcpp_lifecycle REQUIRED)` 与 `lifecycle_msgs`。 |
| `on_configure` 写了但从未被触发 | 只启动了节点没调 `trigger_transition` 或 `nav2_lifecycle_manager` | 命令行用 `ros2 lifecycle set /节点名 configure` 或代码调 `jiedian->configure()`。 |
| `Inactive` 状态下 `publish()` 没报错也没发消息 | 这是 `LifecyclePublisher` 的正常设计保护 | 先 `activate()` 放行，否则消息会被内部静默丢弃。 |
| 从 `Unconfigured` 直接调 `activate()` 没进入 `Active` | 状态机拒绝非法跳级迁移 | 必须按 `configure` → `activate` 顺序迁移。 |
| `ERROR` 返回后节点直接卡死在 `Finalized` | `on_error` 默认或误返回了 `FAILURE` | 只有确认彻底无法恢复时才返回 `FAILURE`，可自愈清理干净应返回 `SUCCESS`。 |

---

## 5. 完整参考实现（逐行下方中文注释，已通过 ROS 2 Jazzy 实测）

```cpp
#include <iostream>
// 这行预处理器命令引入标准输入输出库，用于打印生命周期状态切换日志。
#include <string>
// 这行预处理器命令引入字符串库，用于保存节点名称。
#include <memory>
// 这行预处理器命令引入智能指针库，用于托管生命周期发布者对象。
#include <cstdint>
// 这行预处理器命令引入定宽整数类型库，用于匹配状态编号 uint8_t。
#include <rclcpp/rclcpp.hpp>
// 这行预处理器命令引入 ROS 2 C++ 核心库，提供运行上下文初始化能力。
#include <rclcpp_lifecycle/lifecycle_node.hpp>
// 这行预处理器命令引入 ROS 2 生命周期节点基类头文件。
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
// 这行预处理器命令引入受生命周期管控的发布者头文件。
#include <lifecycle_msgs/msg/state.hpp>
// 这行预处理器命令引入主状态常量定义（Unconfigured/Inactive/Active/Finalized）。
#include <lifecycle_msgs/msg/transition.hpp>
// 这行预处理器命令引入迁移指令常量定义（CONFIGURE/ACTIVATE 等）。
#include <geometry_msgs/msg/twist.hpp>
// 这行预处理器命令引入底盘速度指令消息定义。

using CallbackReturn=rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
// 这条别名声明把生命周期回调返回值长枚举名缩短为 CallbackReturn。

struct ZiyuanZhangben {
// 这个结构体集中记录托管节点当前的资源分配、激活与回滚账目。
bool shangxing_yizai=false;
// 这个字段标记 /cmd_vel 发布者是否已完成创建分配。
bool dingshiqi_yikai=false;
// 这个字段标记业务控制定时器是否处于启动状态。
bool sudu_fabuzhe_jihuo=false;
// 这个字段标记生命周期发布者是否已经放行允许发车。
int peizhi_cishu=0;
// 这个计数器记录节点成功执行 on_configure 的累计次数。
int jihuo_cishu=0;
// 这个计数器记录节点成功执行 on_activate 的累计次数。
int shache_cishu=0;
// 这个计数器记录节点停用、关机或报错前发出零速刹车的累计次数。
int qingli_cishu=0;
// 这个计数器记录节点执行 on_cleanup 的累计次数。
int huigun_cishu=0;
// 这个计数器记录因失败或错误而安全回收资源的回滚次数。
double zuihou_shache_sudu=0.0;
// 这个字段记录最近一次安全刹车指令里的前进线速度（应严格为 0.0）。
};
// 这个右大括号结束 ZiyuanZhangben 结构体定义。

bool guzhang_zhuru_peizhi=false;
// 这个开关用来模拟 on_configure 返回 FAILURE 的可重试失败场景。

bool guzhang_zhuru_peizhi_cuowu=false;
// 这个开关用来模拟 on_configure 返回 ERROR 并跳入 on_error 的严重错误场景。

bool guzhang_zhuru_jihuo=false;
// 这个开关用来模拟 on_activate 返回 FAILURE 并停留在 Inactive 的场景。

bool guzhang_zhuru_yanzhong_cuowu=false;
// 这个开关用来模拟 on_error 无法恢复并返回 FAILURE 进入 Finalized 的场景。

bool guzhang_zhuru_qinglei=false;
// 这个开关用来模拟 on_cleanup 失败并保持在 Inactive 的保护场景。

const char* zhuangtai_ming(uint8_t zhuangtai_id) {
// 这个辅助函数把生命周期状态编号翻译成通俗中文标签。
switch(zhuangtai_id) {
// 这行代码按主状态编号选择对应字符串。
case lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED:
// 这个分支匹配未配置状态。
return "Unconfigured(未配置)";
// 这条语句返回未配置中文说明。
case lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE:
// 这个分支匹配已配置待机状态。
return "Inactive(已配置待机)";
// 这条语句返回待机中文说明。
case lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE:
// 这个分支匹配激活运行状态。
return "Active(运行激活)";
// 这条语句返回激活中文说明。
case lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED:
// 这个分支匹配终结不可复活状态。
return "Finalized(已终结)";
// 这条语句返回终结中文说明。
default:
// 这个默认分支处理未知或中间过渡状态编号。
return "Unknown(未知/过渡态)";
// 这条语句返回兜底说明文字。
}
// 这个右大括号结束 switch 状态翻译分支。
}
// 这个右大括号结束 zhuangtai_ming 函数定义。

class ShengmingzhouqiJiedian : public rclcpp_lifecycle::LifecycleNode {
// 这个类完整演示带安全刹车、资源回收与故障回滚的 ROS 2 生命周期节点。
public:
// 这个访问说明符公开构造函数、发速辅助方法和账本只读查询。
explicit ShengmingzhouqiJiedian(const std::string& jiedian_ming)
// 这个显式构造函数接收外部指定的节点名。
: rclcpp_lifecycle::LifecycleNode(jiedian_ming) {
// 这个初始化列表把节点名交给 LifecycleNode 基类。
std::cout<<"[Day26] 节点创建完成，当前状态="<<zhuangtai_ming(get_current_state().id())<<std::endl;
// 这行代码输出刚创建时的初始状态。
}
// 这个右大括号结束构造函数定义。

bool anquan_fasu(double xian_sudu,double jiao_sudu) {
// 这个辅助方法只在发布者已创建且处于 Active 状态时才真正发布速度指令。
if(!sudu_fabuzhe_||!sudu_fabuzhe_->is_activated()) {
// 这行拦截未配置或待机状态下的误发车请求。
return false;
// 这条语句告诉调用方指令被生命周期门禁拦截了。
}
// 这个右大括号结束激活态守卫分支。
geometry_msgs::msg::Twist zhiling;
// 这个速度消息对象承载即将下发给底盘的目标速度。
zhiling.linear.x=xian_sudu;
// 这行代码写入前进线速度（米/秒）。
zhiling.angular.z=jiao_sudu;
// 这行代码写入原地转向角速度（弧度/秒）。
sudu_fabuzhe_->publish(zhiling);
// 这行代码通过生命周期发布者发送速度消息。
return true;
// 这条语句返回 true 表示速度指令已成功发出。
}
// 这个右大括号结束 anquan_fasu 方法定义。

CallbackReturn on_configure(const rclcpp_lifecycle::State& shangyige_zhuangtai) override {
// 这个生命周期回调在 Unconfigured -> Inactive 时申请资源但不放行输出。
(void)shangyige_zhuangtai;
// 这条语句显式忽略前驱状态参数，避免 -Werror 报警。
if(guzhang_zhuru_peizhi_cuowu) {
// 这行模拟硬件严重异常，直接触发 ERROR 跳入 ErrorProcessing。
huishou_ziyuan(false);
// 这行代码先安全清理临时资源，避免带脏状态进错误回调。
zhangben_.huigun_cishu++;
// 这行代码累加回滚计数。
return CallbackReturn::ERROR;
// 这条语句通知状态机立即进入 on_error 兜底流程。
}
// 这个右大括号结束严重故障注入分支。
if(guzhang_zhuru_peizhi) {
// 这行模拟临时配置失败（如参数校验未通过），安全退回 Unconfigured。
huishou_ziyuan(false);
// 这行代码清理已申请的半成品资源。
zhangben_.huigun_cishu++;
// 这行代码累加回滚计数。
return CallbackReturn::FAILURE;
// 这条语句让节点安全停留在 Unconfigured，后续修好后还能重试配置。
}
// 这个右大括号结束普通失败注入分支。
if(!sudu_fabuzhe_) {
// 这行避免重复配置时无谓覆盖已有发布者对象。
sudu_fabuzhe_=this->create_publisher<geometry_msgs::msg::Twist>(
// 这行代码创建受生命周期门禁保护的 /cmd_vel 发布者。
"cmd_vel",
// 这个参数指定速度指令话题名。
10
// 这个参数设置队列深度为 10。
);
// 这行结束 create_publisher 调用。
}
// 这个右大括号结束发布者创建分支。
zhangben_.shangxing_yizai=true;
// 这行代码记录发布者资源已就绪。
zhangben_.dingshiqi_yikai=false;
// 这行代码确认配置阶段绝不提前启动业务节拍。
zhangben_.sudu_fabuzhe_jihuo=false;
// 这行代码确认配置阶段发布者仍处于静默关闭状态。
zhangben_.peizhi_cishu++;
// 这行代码把成功配置次数加 1。
return CallbackReturn::SUCCESS;
// 这条语句通知状态机迁入 Inactive 待机态。
}
// 这个右大括号结束 on_configure 回调定义。

CallbackReturn on_activate(const rclcpp_lifecycle::State& shangyige_zhuangtai) override {
// 这个生命周期回调在 Inactive -> Active 时校验资源并放行发布者。
(void)shangyige_zhuangtai;
// 这条语句显式忽略前驱状态参数。
if(!sudu_fabuzhe_||guzhang_zhuru_jihuo) {
// 这行拦截发布者缺失或激活故障注入，阻止节点带病发车。
if(sudu_fabuzhe_&&sudu_fabuzhe_->is_activated()) {
// 这行防御极端情况下发布者已被提前激活的残留状态。
sudu_fabuzhe_->on_deactivate();
// 这行代码立即关掉发布者闸门完成回滚。
}
// 这个右大括号结束回滚关闸分支。
zhangben_.sudu_fabuzhe_jihuo=false;
// 这行代码同步清空激活标记。
zhangben_.dingshiqi_yikai=false;
// 这行代码同步关闭业务节拍标记。
zhangben_.huigun_cishu++;
// 这行代码累加回滚次数。
return CallbackReturn::FAILURE;
// 这条语句让节点安全停留在 Inactive 状态。
}
// 这个右大括号结束激活失败回滚分支。
sudu_fabuzhe_->on_activate();
// 这行代码正式拉开 LifecyclePublisher 输出闸门。
zhangben_.sudu_fabuzhe_jihuo=true;
// 这行代码记录发布者已经进入激活放行状态。
zhangben_.dingshiqi_yikai=true;
// 这行代码记录控制周期节拍已开始运行。
zhangben_.jihuo_cishu++;
// 这行代码把成功激活次数加 1。
return CallbackReturn::SUCCESS;
// 这条语句通知状态机迁入 Active 运行态。
}
// 这个右大括号结束 on_activate 回调定义。

CallbackReturn on_deactivate(const rclcpp_lifecycle::State& shangyige_zhuangtai) override {
// 这个生命周期回调在 Active -> Inactive 时先发零速刹车再关闸。
(void)shangyige_zhuangtai;
// 这条语句显式忽略前驱状态参数。
shache_bing_tingyong();
// 这行代码统一执行“先零速停车、再关闭发布者与定时器”的安全停机步骤。
return CallbackReturn::SUCCESS;
// 这条语句通知状态机安全回到 Inactive 待机态。
}
// 这个右大括号结束 on_deactivate 回调定义。

CallbackReturn on_cleanup(const rclcpp_lifecycle::State& shangyige_zhuangtai) override {
// 这个生命周期回调在 Inactive -> Unconfigured 时彻底释放已分配资源。
(void)shangyige_zhuangtai;
// 这条语句显式忽略前驱状态参数。
if(guzhang_zhuru_qinglei) {
// 这行模拟清理失败（如锁未释放），保守停留在 Inactive 防止半残状态。
zhangben_.huigun_cishu++;
// 这行代码累加异常次数。
return CallbackReturn::FAILURE;
// 这条语句拒绝退回 Unconfigured。
}
// 这个右大括号结束清理失败注入分支。
huishou_ziyuan(false);
// 这行代码释放发布者智能指针并复位全部运行标记。
zhangben_.qingli_cishu++;
// 这行代码把成功清理次数加 1。
return CallbackReturn::SUCCESS;
// 这条语句通知状态机回到 Unconfigured 未配置态。
}
// 这个右大括号结束 on_cleanup 回调定义。

CallbackReturn on_shutdown(const rclcpp_lifecycle::State& shangyige_zhuangtai) override {
// 这个生命周期回调负责从任意主状态平滑进入 Finalized 终结态。
bool cong_jihuo=(shangyige_zhuangtai.id()==lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
// 这行代码判断关机前是不是还处于 Active 运行状态。
huishou_ziyuan(cong_jihuo);
// 这行代码确保若从 Active 关机则先刹车停用，再统一释放全部资源。
return CallbackReturn::SUCCESS;
// 这条语句通知状态机进入 Finalized 终结态。
}
// 这个右大括号结束 on_shutdown 回调定义。

CallbackReturn on_error(const rclcpp_lifecycle::State& shangyige_zhuangtai) override {
// 这个兜底回调在任何迁移返回 ERROR 时执行紧急回收。
bool cong_jihuo=(shangyige_zhuangtai.id()==lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
// 这行代码判断出错前是不是正处于激活行驶态。
huishou_ziyuan(cong_jihuo);
// 这行代码执行紧急刹车并释放全部已分配资源。
zhangben_.huigun_cishu++;
// 这行代码累加异常回滚次数。
if(guzhang_zhuru_yanzhong_cuowu) {
// 这行模拟不可恢复硬件损坏，主动落入 Finalized 拒绝带病重启。
return CallbackReturn::FAILURE;
// 这条语句让状态机转入 Finalized 终结态。
}
// 这个右大括号结束不可恢复故障分支。
return CallbackReturn::SUCCESS;
// 这条语句表示回滚干净，安全退回 Unconfigured 等待重新配置。
}
// 这个右大括号结束 on_error 回调定义。

bool fabuzhe_yijihuo() const {
// 这个只读查询方法返回生命周期发布者当前是否真的允许对外发消息。
return sudu_fabuzhe_!=nullptr&&sudu_fabuzhe_->is_activated();
// 这条语句在指针有效且内部激活为真时返回 true。
}
// 这个右大括号结束 fabuzhe_yijihuo 方法定义。

bool fabuzhe_cunzai() const {
// 这个只读查询方法用来验证清理或关机后智能指针是否已彻底置空。
return sudu_fabuzhe_!=nullptr;
// 这条语句返回发布者指针是否非空。
}
// 这个右大括号结束 fabuzhe_cunzai 方法定义。

const ZiyuanZhangben& chakan_zhangben() const {
// 这个只读查询方法把内部资源账本暴露给监控面板或单元测试。
return zhangben_;
// 这条语句返回账本对象的只读引用。
}
// 这个右大括号结束 chakan_zhangben 方法定义。

private:
// 这个访问说明符封装内部刹车回收工具函数和托管资源。
void shache_bing_tingyong() {
// 这个内部辅助函数确保每次停用都先发零速再关发布者闸门。
if(sudu_fabuzhe_&&sudu_fabuzhe_->is_activated()) {
// 这行只在发布者确实处于激活态时执行零速刹车发布。
geometry_msgs::msg::Twist shache;
// 这个速度消息默认全零，用来向底盘发送紧急停车指令。
shache.linear.x=0.0;
// 这行代码明确把前进线速度置零。
shache.angular.z=0.0;
// 这行代码明确把角速度置零。
sudu_fabuzhe_->publish(shache);
// 这行代码赶在关闭闸门前发出最后一帧零速指令。
zhangben_.zuihou_shache_sudu=shache.linear.x;
// 这行代码记录刹车指令速度便于测试断言。
zhangben_.shache_cishu++;
// 这行代码累加安全刹车次数。
sudu_fabuzhe_->on_deactivate();
// 这行代码关闭生命周期发布者闸门。
}
// 这个右大括号结束激活态刹车分支。
zhangben_.sudu_fabuzhe_jihuo=false;
// 这行代码清零发布者激活标记。
zhangben_.dingshiqi_yikai=false;
// 这行代码清零控制周期定时器标记。
}
// 这个右大括号结束 shache_bing_tingyong 函数定义。

void huishou_ziyuan(bool xuyao_shache) {
// 这个内部辅助函数把刹车停用和智能指针释放收口到一处，避免漏清。
if(xuyao_shache) {
// 这行决定在释放资源前是否需要先补发一帧零速停车。
shache_bing_tingyong();
// 这行代码执行安全刹车并关闸。
} else if(sudu_fabuzhe_&&sudu_fabuzhe_->is_activated()) {
// 这行兜底处理即使未显式传入 xuyao_shache 但发布者仍亮着的情况。
shache_bing_tingyong();
// 这行代码依然确保安全刹车不留隐患。
}
// 这个右大括号结束条件刹车分支。
sudu_fabuzhe_.reset();
// 这行代码销毁发布者智能指针并释放底层 DDS 实体。
zhangben_.shangxing_yizai=false;
// 这行代码清零资源已配置标记。
zhangben_.dingshiqi_yikai=false;
// 这行代码清零定时器标记。
zhangben_.sudu_fabuzhe_jihuo=false;
// 这行代码清零发布者激活标记。
}
// 这个右大括号结束 huishou_ziyuan 函数定义。

rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr sudu_fabuzhe_;
// 这个生命周期发布者指针在 Unconfigured/Inactive 下绝不向底盘吐速度指令。
ZiyuanZhangben zhangben_;
// 这个账本对象实时跟踪分配、激活、刹车、清理与回滚计数。
};
// 这个右大括号结束 ShengmingzhouqiJiedian 类定义。

int main(int a,char* b[]) {
// 这个主函数是 Day 26 生命周期节点参考实现的独立演示入口。
rclcpp::init(a,b);
// 这行代码初始化 ROS 2 运行环境。

auto jiedian=std::make_shared<ShengmingzhouqiJiedian>(
// 这行代码创建托管生命周期节点实例 jiedian。
"lifecycle_day26_node"
// 这个参数指定节点名称。
);
// 这行结束节点创建调用。

auto s1=jiedian->configure();
// 这行代码触发 Unconfigured -> Inactive 配置迁移。
auto s2=jiedian->activate();
// 这行代码触发 Inactive -> Active 激活迁移。
auto s3=jiedian->deactivate();
// 这行代码触发 Active -> Inactive 安全刹车停用迁移。
auto s4=jiedian->cleanup();
// 这行代码触发 Inactive -> Unconfigured 彻底清理迁移。
auto s5=jiedian->shutdown();
// 这行代码触发 Unconfigured -> Finalized 终结迁移。
std::cout<<"状态轨迹："<<zhuangtai_ming(s1.id())<<" -> "<<zhuangtai_ming(s2.id())<<" -> "<<zhuangtai_ming(s3.id())<<" -> "<<zhuangtai_ming(s4.id())<<" -> "<<zhuangtai_ming(s5.id())<<std::endl;
// 这行代码打印完整的四态闭环流转轨迹。

rclcpp::shutdown();
// 这行代码关闭 ROS 2 上下文并清理资源。

return 0;
// 这条语句以退出码 0 结束主函数。
}
// 这个右大括号结束 main 主函数定义。
```

---

## 6. 留空手敲版（盖住参考答案，手填 6 处核心空位）

```cpp
// 空①：创建受生命周期管控的速度发布者
sudu_fabuzhe_=this->______(1)______<geometry_msgs::msg::Twist>("cmd_vel",10);

// 空②：激活阶段必须显式放行发布者
sudu_fabuzhe_->______(2)______();

// 空③：停用阶段先发零速刹车再关闸
if(sudu_fabuzhe_->is_activated()) {
sudu_fabuzhe_->publish(shache);
sudu_fabuzhe_->______(3)______();
}

// 空④：配置出现可重试失败时返回什么枚举
return CallbackReturn::______(4)______;

// 空⑤：配置出现严重错误并希望进入 on_error 时返回什么枚举
return CallbackReturn::______(5)______;

// 空⑥：清理阶段彻底释放发布者智能指针
sudu_fabuzhe_.______(6)______();
```

<details>
<summary>点击展开填空答案对照</summary>

1. `create_publisher`
2. `on_activate`
3. `on_deactivate`
4. `FAILURE`
5. `ERROR`
6. `reset`

</details>

---

## 7. 30 秒秋招模拟面试追问

**追问 1：为什么 Nav2 要用 `LifecycleNode` 而不是普通 `Node`？**
- **30 秒答法**：Nav2 包含定位、规划、控制、行为树十多个节点，如果用普通节点各自启动，可能出现控制器已经发速度、但代价地图和定位还没就绪的竞态事故。`LifecycleNode` 把“申请资源（`configure`）”和“放行执行（`activate`）”拆开，再由 `lifecycle_manager` 按依赖顺序统一拉开总闸，保证系统可预测启动和优雅关停。

**追问 2：`CallbackReturn::FAILURE` 和 `CallbackReturn::ERROR` 有什么本质区别？**
- **30 秒答法**：`FAILURE` 代表可预期的软失败（比如参数或硬件临时没就绪），状态机安全退回迁移前的状态，修好后还能重试；`ERROR` 代表严重异常，状态机会强行跳进 `ErrorProcessing` 并回调 `on_error()` 做紧急兜底清理，清理成功退回 `Unconfigured`，如果 `on_error()` 也失败则直接锁死在 `Finalized` 防止带病运行。

**追问 3：`LifecyclePublisher` 在 `Inactive` 状态下调用 `publish()` 会怎样？为什么停用时还要先发零速？**
- **30 秒答法**：`Inactive` 状态下 `LifecyclePublisher` 会静默拦截消息不往下发。但底盘驱动通常只按“最后收到的速度指令”保速行驶，如果停用时直接关闸不发零速，小车会继续按旧速度溜车撞墙，所以必须在 `on_deactivate()` 调用之前先补发一帧 `linear.x=0 / angular.z=0`。

**追问 4：节点进入 `Finalized` 之后还能重新 `configure` 复活吗？**
- **30 秒答法**：不能。`Finalized` 是生命周期的终结态，设计语义就是“底层资源已彻底销毁、准备进程退出”，ROS 2 状态机会拒绝任何从 `Finalized` 出发的再配置请求，必须重新拉起节点实例。

---

## 8. 模板启用方法（默认不改动 `CMakeLists.txt`）

完成 `src/jazzy_cpp_smoke/src/lifecycle_day26_template.cpp` 的 6 处 TODO 后，若要单独在 `colcon` 工作区试编，可临时在 `package.xml` 加 `<depend>rclcpp_lifecycle</depend>`、`<depend>lifecycle_msgs</depend>`，在 `CMakeLists.txt` 增加 `find_package` 及 `add_executable(lifecycle_day26 src/lifecycle_day26_template.cpp)`，编译并验证 `0 error / 0 warning`：

```bash
source /opt/ros/jazzy/setup.bash
python3 -u tests/run_day26_30_checks.py
```
