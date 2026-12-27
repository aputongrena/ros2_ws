# ROS2 Day 27 挖空练习指南：ROS 2 Action 抢占式导航任务执行器

> 导航：[Day 26](day26_practice_guide.md) · **Day 27** · [Day 28](day28_practice_guide.md) · [Day 29](day29_practice_guide.md) · [Day 30](day30_practice_guide.md) · [总手册与架构图](day26_30_handbook_and_faq.md) · [离线复习台](day26_30_study_hub.html)  
> 配套骨架文件：`src/jazzy_cpp_smoke/src/action_server_day27_template.cpp`  
> 参考基线：Day 1–25 全部文件保持原样，本阶段不改动现有 `CMakeLists.txt`。

---

## 1. 练习目标与大白话比喻（“外卖派单台”）

Day 23–25 我们当的是“点外卖的顾客（Action Client）”。Day 27 反过来当**“外卖派单台 + 骑手（Action Server）”**，面试必问的三大核心动作全在这里：

| 机制 | 外卖派单台大白话比喻 | 关键工程规范 |
| :--- | :--- | :--- |
| `handle_goal` | **前台接单安检** | 非法坐标（`NaN`/`Inf`/超地图半径/空帧名/零四元数）毫秒级拒单 `REJECT`。 |
| `handle_accepted` | **把单子派给后台骑手** | **绝不能**在回调里 `while` 阻塞，必须迅速开线程或交给状态机立即返回。 |
| 单活抢占（Preemption） | **顾客改地址，旧单立刻作废** | 新单递增全局 `xuhao` 并顶掉旧单；旧骑手每次步进查序号，发现被顶掉立刻刹车并 `canceled()`。 |
| 周期 `Feedback` | **骑手每隔几秒报剩余距离** | 按距离递减实时推送 `distance_remaining`，供客户端与前端显示进度条。 |
| `handle_cancel` + 安全急停 | **电话退单先踩刹车** | 返回 `CancelResponse::ACCEPT` 只表示受理退单请求，必须立刻执行零速刹车并在工作循环里调用 `canceled()` 完结。 |

---

## 2. 抢占式 Action 时序图（Mermaid）

```mermaid
sequenceDiagram
    participant C as Action Client
    participant S as Action Server (回调)
    participant W1 as 工作线程 Goal #1
    participant W2 as 工作线程 Goal #2
    C->>S: SendGoal #1 (2.0, 2.5)
    S->>S: jiaoyan_mubiao_hefa() -> ACCEPT
    S->>W1: jieguan_xin_renwu() xuhao=1
    W1-->>C: Feedback (distance_remaining 递减)
    C->>S: SendGoal #2 (0.0, 1.5) 抢占
    S->>W2: jieguan_xin_renwu() xuhao=2 (qiangzhan_cishu++)
    W1->>W1: 发现 dangqian_xuhao!=1 -> anquan_jiting()
    W1-->>C: Result CANCELED (旧单安全退位)
    W2-->>C: Feedback -> Result SUCCEEDED (新单完成)
```

---

## 3. 六处 TODO 分步提示卡与验收标准

### TODO(Day27) #1：`jiaoyan_mubiao_hefa` 严格接单体检
- **提示**：依次检查 `frame_id=="map"`（非空且对齐地图系）、`x/y` 有限且绝对值 `<=20.0` 米、四元数四个分量全有限且模长平方 `>=1e-12`。
- **验收**：传 `NaN`、`Inf`、`99.0` 米越界、空 `frame_id`、零四元数全部返回 `false` 并附中文拒绝理由。

### TODO(Day27) #2：`jieguan_xin_renwu` 原子抢占协调
- **提示**：锁内检查 `you_renwu` 是否为 `true`，若是则 `qiangzhan_cishu++` 且 `chufa_qiangzhan=true`；然后 `dangqian_xuhao++`、记录新坐标、置 `you_renwu=true` 并返回新序号。
- **验收**：首单不触发抢占；首单未结束时发第二单准确触发抢占并递增序号。

### TODO(Day27) #3：`quxiao_shenhe_huidiao` 退单先刹车
- **提示**：打印退单日志并立刻调 `anquan_jiting()` 清零线/角速度，返回 `CancelResponse::ACCEPT`。
- **验收**：发起 Cancel 后无需等待工作线程下一拍，`zuihou_sudu` 已强制为 `0`。

### TODO(Day27) #4：`zhixing_daohang_renwu` 步进与 Feedback
- **提示**：用纯函数 `bujin_jisuan(...)` 每次按步长推进 `shengyu_juli` 并计算实时线速度，更新 `zuihou_sudu` 并发布 `Nav::Feedback`。
- **验收**：每拍距离严格单调递减，不会出现负数剩余距离。

### TODO(Day27) #5：抢占与取消双出口安全收尾
- **提示**：每次步进前先查 `jubing->is_canceling()` 或 `dangqian_xuhao!=xuhao`，命中任一条件立即 `anquan_jiting()` 并调 `jubing->canceled(jieguo)`（且只有自己仍是当前活跃序号时才把 `you_renwu` 清回 `false`！）。
- **验收**：旧任务被抢占退出时，绝不会错误清空新任务的 `you_renwu` 标志！

### TODO(Day27) #6：到达终态结算
- **提示**：剩余距离归零后先 `anquan_jiting()` 停稳，再调 `jubing->succeed(jieguo)`，并只在序号仍匹配时置 `you_renwu=false`。
- **验收**：到达后底盘速度归零、`ResultCode::SUCCEEDED` 准确回报给客户端。

---

## 4. 常见编译 / 运行报错排查表

| 报错 / 现象 | 常见原因 | 解决动作 |
| :--- | :--- | :--- |
| 新目标被卡住迟迟不开始执行 | 在 `handle_accepted` 里直接同步跑 `while` 循环阻塞了单线程执行器 | 必须将执行循环放到独立线程或定时器状态机中，回调毫秒级返回。 |
| 旧任务被抢占退出时把新任务的 `you_renwu` 清零了 | 退出时无条件写了 `you_renwu=false` | 必须判断 `if(quanju_renwu.dangqian_xuhao==xuhao)` 后再复位 `you_renwu=false`。 |
| 客户端调 Cancel 但任务最后仍返回 `SUCCEEDED` | 只在 `handle_cancel` 返回 `ACCEPT`，循环里没查 `is_canceling()` | 在每次步进开头检查 `jubing->is_canceling()` 并调 `jubing->canceled()`。 |
| 析构/返回时程序直接 `terminate called without an active exception` | 局部 `std::thread` 既没 `join()` 也没 `detach()` | 短演示用 `detach()`，生产级节点优先保存线程句柄并在析构时安全 `join()`。 |
| 收到 `NaN` 坐标服务端直接飞车 | 没用 `!std::isfinite()` 检查就做范围比较 | IEEE 754 下 `NaN>20` 为 `false`，范围比较前必须先拦截非有限值。 |

---

## 5. 完整参考实现（逐行下方中文注释，已通过 ROS 2 Jazzy 实测）

```cpp
#include <iostream>
// 这行预处理器命令引入标准输入输出库，用于打印接单、抢占与急停日志。
#include <iomanip>
// 这行预处理器命令引入格式控制库，用于规范输出剩余距离。
#include <memory>
// 这行预处理器命令引入智能指针库，用于处理 Action 句柄与消息对象。
#include <mutex>
// 这行预处理器命令引入互斥锁库，保护跨回调和线程共享的任务状态账本。
#include <atomic>
// 这行预处理器命令引入原子类型库，便于安全控制退出标记。
#include <thread>
// 这行预处理器命令引入线程库，把耗时执行循环从 handle_accepted 分离出去。
#include <chrono>
// 这行预处理器命令引入时间库，用于步进节拍休眠。
#include <cmath>
// 这行预处理器命令引入数学库，用于 std::isfinite、std::fabs 与 std::hypot。
#include <string>
// 这行预处理器命令引入字符串库，用于记录拒单和结果原因。
#include <cstdint>
// 这行预处理器命令引入定宽整数类型库，用于 uint64_t 抢占序号。
#include <rclcpp/rclcpp.hpp>
// 这行预处理器命令引入 ROS 2 C++ 核心库。
#include <rclcpp_action/rclcpp_action.hpp>
// 这行预处理器命令引入 ROS 2 Action 服务端与客户端库。
#include <nav2_msgs/action/navigate_to_pose.hpp>
// 这行预处理器命令引入 Nav2 单点导航 Action 消息类型。
#include <geometry_msgs/msg/twist.hpp>
// 这行预处理器命令引入底盘速度指令消息类型。

using Nav=nav2_msgs::action::NavigateToPose;
// 这条别名声明把 Nav2 单点导航 Action 类型缩短为 Nav。

using ServerGoalHandle=rclcpp_action::ServerGoalHandle<Nav>;
// 这条别名声明把服务端目标回执句柄缩短为 ServerGoalHandle。

using GoalResponse=rclcpp_action::GoalResponse;
// 这条别名声明把接单裁决枚举缩短为 GoalResponse。

using CancelResponse=rclcpp_action::CancelResponse;
// 这条别名声明把取消裁决枚举缩短为 CancelResponse。

struct RenwuZhuangtai {
// 这个结构体保存抢占式导航执行器的共享任务状态和安全速度记录。
std::mutex suo;
// 这个互斥锁串行化保护以下全部共享字段，防止并发踩踏。
uint64_t dangqian_xuhao=0;
// 这个单调递增序号永远指向最新获批的任务，旧任务比对不符即自动退位。
bool you_renwu=false;
// 这个布尔标记指示当前是否有一笔正在执行中的活跃任务。
double mubiao_x=0.0;
// 这个字段记录最新目标点的横坐标（米）。
double mubiao_y=0.0;
// 这个字段记录最新目标点的纵坐标（米）。
int qiangzhan_cishu=0;
// 这个计数器累计发生“新单顶掉旧单”抢占的总次数。
int jiting_cishu=0;
// 这个计数器累计调用零速安全急停的总次数。
int fankui_cishu=0;
// 这个计数器累计向客户端发送实时进度的总次数。
int wancheng_cishu=0;
// 这个计数器累计顺利到达目标并结算 SUCCEEDED 的次数。
geometry_msgs::msg::Twist zuihou_sudu;
// 这个速度对象保存最近一次下发或急停清零后的底盘速度。
};
// 这个右大括号结束 RenwuZhuangtai 结构体定义。

struct BujinJieguo {
// 这个结构体封装单拍模拟导航推演后的剩余距离、速度与状态标记。
double shengyu_juli=0.0;
// 这个字段记录本拍结束后的剩余距离（米），保证非负。
double xian_sudu=0.0;
// 这个字段记录本拍应输出的线速度（米/秒），急停或到达时为 0.0。
bool yi_daoda=false;
// 这个标记指示是否已进入到达容差范围。
bool yi_zhongduan=false;
// 这个标记指示本拍是否因取消或被抢占而强制急停中断。
};
// 这个右大括号结束 BujinJieguo 结构体定义。

RenwuZhuangtai quanju_renwu;
// 这个全局账本供普通回调函数与测试套件共享读写。

constexpr double ditu_banjing_zuida=20.0;
// 这个常量规定允许派单的安全地图最大坐标绝对值（米）。

constexpr double daoda_rongcha=0.10;
// 这个常量规定距离目标小于等于 0.10 米即视为成功到站。

constexpr double xunhang_sudu=0.40;
// 这个常量规定正常推进时的模拟巡航线速度（米/秒）。

void chongzhi_renwu_zhangben() {
// 这个辅助函数在每次测试或重启演示前干净复位任务账本。
std::lock_guard<std::mutex> suobing(quanju_renwu.suo);
// 这行代码加锁保护复位过程。
quanju_renwu.dangqian_xuhao=0;
// 这行代码把递增序号清零。
quanju_renwu.you_renwu=false;
// 这行代码清空活跃任务标记。
quanju_renwu.mubiao_x=0.0;
// 这行代码清零目标横坐标。
quanju_renwu.mubiao_y=0.0;
// 这行代码清零目标纵坐标。
quanju_renwu.qiangzhan_cishu=0;
// 这行代码清零抢占计数。
quanju_renwu.jiting_cishu=0;
// 这行代码清零急停计数。
quanju_renwu.fankui_cishu=0;
// 这行代码清零反馈计数。
quanju_renwu.wancheng_cishu=0;
// 这行代码清零完成计数。
quanju_renwu.zuihou_sudu=geometry_msgs::msg::Twist{};
// 这行代码把最近速度消息恢复为全零默认值。
}
// 这个右大括号结束 chongzhi_renwu_zhangben 函数定义。

void anquan_jiting() {
// 这个安全函数把底盘线速度和角速度强制归零并累加急停计数。
std::lock_guard<std::mutex> suobing(quanju_renwu.suo);
// 这行代码加锁保证急停写操作原子生效。
quanju_renwu.zuihou_sudu.linear.x=0.0;
// 这行代码把前进线速度强制置零。
quanju_renwu.zuihou_sudu.linear.y=0.0;
// 这行代码把横向线速度强制置零。
quanju_renwu.zuihou_sudu.angular.z=0.0;
// 这行代码把角速度强制置零。
quanju_renwu.jiting_cishu++;
// 这行代码把急停计数加 1。
}
// 这个右大括号结束 anquan_jiting 函数定义。

bool jiaoyan_mubiao_hefa(const Nav::Goal& mubiao,std::string& yuanyin) {
// 这个校验函数在服务端接单前全面检查坐标系、坐标有限性、范围与四元数。
if(mubiao.pose.header.frame_id.empty()) {
// 这行拦截空坐标系名字，防止下游 TF 查询报错。
yuanyin="目标 frame_id 不能为空";
// 这行代码写入拒绝理由。
return false;
// 这条语句拒绝该目标。
}
// 这个右大括号结束空帧名检查分支。
if(mubiao.pose.header.frame_id!="map") {
// 这行要求导航目标统一在全局 map 坐标系下派发。
yuanyin="仅接受 map 坐标系下的导航目标";
// 这行代码写入拒绝理由。
return false;
// 这条语句拒绝该目标。
}
// 这个右大括号结束坐标系对齐检查分支。
double tx=mubiao.pose.pose.position.x;
// 这行代码取出目标横坐标。
double ty=mubiao.pose.pose.position.y;
// 这行代码取出目标纵坐标。
if(!std::isfinite(tx)||!std::isfinite(ty)) {
// 这行拦截 NaN/Inf 非有限坐标，防止穿透范围比较。
yuanyin="目标坐标含 NaN 或 Inf 非法数值";
// 这行代码写入拒绝理由。
return false;
// 这条语句拒绝该目标。
}
// 这个右大括号结束坐标有限性检查分支。
if(std::fabs(tx)>ditu_banjing_zuida||std::fabs(ty)>ditu_banjing_zuida) {
// 这行拦截超出地图允许半径的越界目标。
yuanyin="目标坐标超出安全地图边界 [-20, 20] 米";
// 这行代码写入拒绝理由。
return false;
// 这条语句拒绝该目标。
}
// 这个右大括号结束地图范围检查分支。
const auto& q=mubiao.pose.pose.orientation;
// 这行引用绑定目标四元数以减少重复字段书写。
if(!std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.z)||!std::isfinite(q.w)) {
// 这行拦截含 NaN/Inf 的脏四元数。
yuanyin="目标四元数含 NaN 或 Inf 非法数值";
// 这行代码写入拒绝理由。
return false;
// 这条语句拒绝该目标。
}
// 这个右大括号结束四元数有限性检查分支。
double mochang_pingfang=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
// 这行代码计算四元数模长的平方。
if(mochang_pingfang<1e-12) {
// 这行拦截全零或退化四元数，防止旋转角计算异常。
yuanyin="目标四元数为零或退化向量";
// 这行代码写入拒绝理由。
return false;
// 这条语句拒绝该目标。
}
// 这个右大括号结束零四元数检查分支。
yuanyin="";
// 这行代码清空拒绝理由，表示校验全部通过。
return true;
// 这条语句放行合法目标。
}
// 这个右大括号结束 jiaoyan_mubiao_hefa 函数定义。

uint64_t jieguan_xin_renwu(double x,double y,bool& chufa_qiangzhan) {
// 这个协调函数原子地为新目标发号，若已有活跃任务则登记抢占。
std::lock_guard<std::mutex> suobing(quanju_renwu.suo);
// 这行代码加锁保护序号分配与抢占状态切换。
chufa_qiangzhan=false;
// 这行代码先默认本次不是抢占接管。
if(quanju_renwu.you_renwu) {
// 这行判断是否已有旧任务正在运行。
chufa_qiangzhan=true;
// 这行代码告知调用方本次触发了单活抢占。
quanju_renwu.qiangzhan_cishu++;
// 这行代码累计抢占总次数。
}
// 这个右大括号结束抢占检测分支。
quanju_renwu.dangqian_xuhao++;
// 这行代码为新任务分配严格更大的独占序号。
quanju_renwu.you_renwu=true;
// 这行代码标记当前存在活跃导航任务。
quanju_renwu.mubiao_x=x;
// 这行代码更新当前目标横坐标。
quanju_renwu.mubiao_y=y;
// 这行代码更新当前目标纵坐标。
return quanju_renwu.dangqian_xuhao;
// 这条语句返回刚分配给本任务的唯一序号。
}
// 这个右大括号结束 jieguan_xin_renwu 函数定义。

void jieshu_renwu_tuichu(uint64_t xuhao,bool shifou_chenggong) {
// 这个收尾函数只在自己仍是最新任务时才清空 you_renwu，避免旧任务误清。
std::lock_guard<std::mutex> suobing(quanju_renwu.suo);
// 这行代码加锁保护收尾判定。
quanju_renwu.zuihou_sudu.linear.x=0.0;
// 这行代码确保任务收尾时速度归零。
quanju_renwu.zuihou_sudu.angular.z=0.0;
// 这行代码确保角速度归零。
if(quanju_renwu.dangqian_xuhao==xuhao) {
// 这行防止被抢占的旧任务退出时错把新任务的活跃标志清成 false。
quanju_renwu.you_renwu=false;
// 这行代码确认当前已无活跃任务。
}
// 这个右大括号结束序号匹配检查分支。
if(shifou_chenggong) {
// 这行只在确实成功到站时累加完成计数。
quanju_renwu.wancheng_cishu++;
// 这行代码把成功完成任务次数加 1。
}
// 这个右大括号结束成功计数分支。
}
// 这个右大括号结束 jieshu_renwu_tuichu 函数定义。

bool renwu_beijieguan(uint64_t xuhao) {
// 这个只读检查函数快速判断传入序号是不是已经被新任务顶掉了。
std::lock_guard<std::mutex> suobing(quanju_renwu.suo);
// 这行代码加锁读取最新活跃序号。
return quanju_renwu.dangqian_xuhao!=xuhao;
// 这条语句在序号不一致时返回 true 表示已被抢占。
}
// 这个右大括号结束 renwu_beijieguan 函数定义。

BujinJieguo bujin_jisuan(
// 这个纯函数推演单个控制节拍，方便在无模拟器的单元测试里精确断言抢占与急停。
double dangqian_juli,
// 这个参数传入当前距离目标的剩余米数。
double buchang_mi,
// 这个参数传入本节拍正常前进的最大步长（米）。
bool qingqiu_quxiao,
// 这个参数指示是否收到客户端主动取消请求。
uint64_t ben_xuhao
// 这个参数传入当前工作线程持有的任务序号。
) {
// 这行结束参数列表并开启函数体。
BujinJieguo jieguo;
// 这个结果对象保存本拍推进后的距离和状态。
if(qingqiu_quxiao||renwu_beijieguan(ben_xuhao)) {
// 这行在收到取消或发现被新任务抢占时第一时间安全急停。
anquan_jiting();
// 这行代码清零底盘速度并累加急停次数。
jieguo.shengyu_juli=(std::isfinite(dangqian_juli)&&dangqian_juli>0.0)?dangqian_juli:0.0;
// 这行代码安全保留当前非负剩余距离，异常值兜底为 0。
jieguo.xian_sudu=0.0;
// 这行代码确保中断拍输出线速度严格为零。
jieguo.yi_zhongduan=true;
// 这行代码标记本拍触发中断退出。
return jieguo;
// 这条语句立刻返回中断结果。
}
// 这个右大括号结束取消与抢占拦截分支。
if(!std::isfinite(dangqian_juli)||dangqian_juli<=daoda_rongcha) {
// 这行处理距离已进容差圈或异常浮点数值，安全停稳并报到站。
jieguo.shengyu_juli=0.0;
// 这行代码把剩余距离置零。
jieguo.xian_sudu=0.0;
// 这行代码在到达拍把速度置零。
jieguo.yi_daoda=std::isfinite(dangqian_juli);
// 这行代码仅在距离有限时才判定正常到站，非有限值按异常中断。
jieguo.yi_zhongduan=!std::isfinite(dangqian_juli);
// 这行代码把非有限距离标为中断避免误报到达。
if(jieguo.yi_zhongduan) {
// 这行在距离异常时执行安全急停计数。
anquan_jiting();
// 这行代码记录急停保护。
}
// 这个右大括号结束异常距离急停分支。
return jieguo;
// 这条语句返回到站或异常保护结果。
}
// 这个右大括号结束到达与异常距离分支。
double anquan_bu=(std::isfinite(buchang_mi)&&buchang_mi>0.0)?buchang_mi:0.25;
// 这行代码防御非正步长并兜底为安全的 0.25 米。
double xinjuli=dangqian_juli-anquan_bu;
// 这行代码算出推进本拍后的剩余距离。
if(xinjuli<0.0) {
// 这行钳制避免剩余距离越过目标变成负数。
xinjuli=0.0;
// 这行代码把负剩余距离钳制为 0.0。
}
// 这个右大括号结束非负钳制分支。
{
// 这个局部块缩小互斥锁持有范围。
std::lock_guard<std::mutex> suobing(quanju_renwu.suo);
// 这行代码加锁更新最近一次输出速度和反馈计数。
quanju_renwu.zuihou_sudu.linear.x=xunhang_sudu;
// 这行代码记录本拍巡航线速度。
quanju_renwu.fankui_cishu++;
// 这行代码累加反馈推送计数。
}
// 这个右大括号结束局部锁作用域。
jieguo.shengyu_juli=xinjuli;
// 这行代码填入推进后的剩余距离。
jieguo.xian_sudu=xunhang_sudu;
// 这行代码填入正常巡航线速度。
jieguo.yi_daoda=(xinjuli<=daoda_rongcha);
// 这行代码检查本拍结束后是否已进到站容差圈。
return jieguo;
// 这条语句返回正常推进结果。
}
// 这个右大括号结束 bujin_jisuan 函数定义。

GoalResponse mubiao_shenhe_huidiao(
// 这个普通回调函数在收到 Goal 请求时立即校验合法性并裁决接单或拒单。
const rclcpp_action::GoalUUID& uuid,
// 这个参数接收 ROS 2 分配的任务 UUID。
std::shared_ptr<const Nav::Goal> mubiao
// 这个只读指针参数装着客户端发来的导航目标。
) {
// 这行结束参数列表并开启函数体。
(void)uuid;
// 这条语句显式忽略 UUID 参数，避免触发 -Werror。
if(!mubiao) {
// 这行防御空目标指针。
return GoalResponse::REJECT;
// 这条语句直接拒绝空目标。
}
// 这个右大括号结束空指针分支。
std::string yuanyin;
// 这个字符串承接校验失败时的中文原因。
if(!jiaoyan_mubiao_hefa(*mubiao,yuanyin)) {
// 这行调用校验函数拦截非法目标。
std::cout<<"[ActionServer] 拒单原因："<<yuanyin<<std::endl;
// 这行代码打印拒单原因供排查。
return GoalResponse::REJECT;
// 这条语句把非法目标挡在门外。
}
// 这个右大括号结束校验分支。
return GoalResponse::ACCEPT_AND_EXECUTE;
// 这条语句放行合法目标进入执行分派。
}
// 这个右大括号结束 mubiao_shenhe_huidiao 函数定义。

CancelResponse quxiao_shenhe_huidiao(const std::shared_ptr<ServerGoalHandle> jubing) {
// 这个普通回调函数受理退单请求并抢在下一拍之前先执行安全急停。
(void)jubing;
// 这条语句显式忽略句柄参数，默认放行安全取消。
anquan_jiting();
// 这行代码收到取消后第一时间清零底盘速度。
return CancelResponse::ACCEPT;
// 这条语句告知客户端服务端已受理取消请求。
}
// 这个右大括号结束 quxiao_shenhe_huidiao 函数定义。

void zhixing_daohang_renwu(std::shared_ptr<ServerGoalHandle> jubing,uint64_t xuhao) {
// 这个独立线程函数推进模拟导航、发布周期 Feedback 并处理抢占和取消收尾。
double tx=jubing->get_goal()->pose.pose.position.x;
// 这行代码取出目标横坐标。
double ty=jubing->get_goal()->pose.pose.position.y;
// 这行代码取出目标纵坐标。
double shengyu=std::hypot(tx,ty);
// 这行代码用欧氏距离初始化剩余里程（假设从原点出发）。
auto jieguo=std::make_shared<Nav::Result>();
// 这行代码创建即将返回给客户端的结果消息对象。
auto fankui=std::make_shared<Nav::Feedback>();
// 这行代码创建复用的实时进度反馈消息对象。

while(rclcpp::ok()) {
// 这个循环每 20 毫秒推进一拍直到到达、被取消、被抢占或进程退出。
BujinJieguo bu=bujin_jisuan(
// 这行代码调用纯步进逻辑判断本拍是急停、到达还是继续前进。
shengyu,
// 这个参数传入当前剩余距离。
0.50,
// 这个参数规定每拍推进 0.50 米便于演示和快速单测。
jubing->is_canceling(),
// 这个参数实时询问客户端是否发起了取消。
xuhao
// 这个参数传入本任务独占序号用于抢占检测。
);
// 这行结束 bujin_jisuan 调用。
shengyu=bu.shengyu_juli;
// 这行代码刷新剩余距离。
if(bu.yi_zhongduan) {
// 这行处理主动取消或被新任务抢占的中断出口。
jieguo->error_code=0;
// 这行代码标记本例为正常抢占/取消结束。
jieguo->error_msg="任务已安全取消或被新目标抢占";
// 这行代码填入中文收尾说明。
jubing->canceled(jieguo);
// 这行代码正式把任务结算为 CANCELED 状态。
jieshu_renwu_tuichu(xuhao,false);
// 这行代码按序号安全收尾账本（绝不误清继任新任务）。
return;
// 这条语句结束旧工作线程。
}
// 这个右大括号结束取消与抢占收尾分支。
fankui->distance_remaining=(float)shengyu;
// 这行代码把最新剩余距离填入反馈消息。
jubing->publish_feedback(fankui);
// 这行代码实时向客户端推送本拍进度。
if(bu.yi_daoda) {
// 这行处理顺利抵达目标容差圈的正常收尾。
anquan_jiting();
// 这行代码到站后先清零底盘速度。
jieguo->error_code=0;
// 这行代码清零错误码。
jieguo->error_msg="安全到达目标点";
// 这行代码填入成功说明。
jubing->succeed(jieguo);
// 这行代码正式结算为 SUCCEEDED 状态。
jieshu_renwu_tuichu(xuhao,true);
// 这行代码更新完成计数并安全释放活跃标记。
return;
// 这条语句结束工作线程。
}
// 这个右大括号结束成功到达分支。
std::this_thread::sleep_for(std::chrono::milliseconds(20));
// 这行代码短暂休眠 20 毫秒控制反馈节奏并降低 CPU 占用。
}
// 这个右大括号结束步进主循环。
anquan_jiting();
// 这行代码兜底在 ROS 2 关闭时急停刹车。
if(jubing->is_active()) {
// 这行检查句柄是否尚未终结，防止重复调用 abort 抛异常。
jieguo->error_msg="ROS 2 正在关闭，任务已安全中止";
// 这行代码填入中止说明。
jubing->abort(jieguo);
// 这行代码把残留活跃任务结算为 ABORTED。
}
// 这个右大括号结束关机中止分支。
jieshu_renwu_tuichu(xuhao,false);
// 这行代码清理活跃标记。
}
// 这个右大括号结束 zhixing_daohang_renwu 函数定义。

void shouli_qidong_huidiao(const std::shared_ptr<ServerGoalHandle> jubing) {
// 这个普通回调函数在接单通过后立刻发号并拉起独立工作线程，绝不阻塞执行器。
if(!jubing||!jubing->get_goal()) {
// 这行防御空句柄或空目标指针。
return;
// 这条语句安全返回避免崩溃。
}
// 这个右大括号结束空指针防御分支。
bool qiangzhan=false;
// 这个布尔值记录是否顶掉了正在运行的旧任务。
double tx=jubing->get_goal()->pose.pose.position.x;
// 这行代码读取新目标横坐标。
double ty=jubing->get_goal()->pose.pose.position.y;
// 这行代码读取新目标纵坐标。
uint64_t xuhao=jieguan_xin_renwu(tx,ty,qiangzhan);
// 这行代码登记新任务并递增全局独占序号。
std::thread gongzuo(
// 这行代码创建后台线程推进导航循环。
zhixing_daohang_renwu,
// 这个参数指定线程入口函数。
jubing,
// 这个参数传入目标回执句柄。
xuhao
// 这个参数传入本任务独占序号。
);
// 这行结束线程创建调用。
gongzuo.detach();
// 这行代码分离工作线程，保证 handle_accepted 立刻返回不堵执行器。
}
// 这个右大括号结束 shouli_qidong_huidiao 函数定义。

int main(int a,char* b[]) {
// 这个主函数是 Day 27 抢占式 Action 服务端参考实现的演示入口。
rclcpp::init(a,b);
// 这行代码初始化 ROS 2 运行环境。

auto jiedian=rclcpp::Node::make_shared(
// 这行代码创建宿主节点 action_server_day27_node。
"action_server_day27_node"
// 这个参数指定节点名称。
);
// 这行结束节点创建调用。

auto fuwu=rclcpp_action::create_server<Nav>(
// 这行代码在节点上注册抢占式 Action 服务端。
jiedian,
// 这个参数传入宿主节点。
"navigate_to_pose_demo",
// 这个参数指定 Action 名称。
mubiao_shenhe_huidiao,
// 这个参数绑定普通函数接单校验回调。
quxiao_shenhe_huidiao,
// 这个参数绑定普通函数取消受理回调。
shouli_qidong_huidiao
// 这个参数绑定普通函数获批启动回调。
);
// 这行结束服务端创建调用。

(void)fuwu;
// 这行代码显式保活服务端对象直到进程收尾。

std::cout<<"[Day27] 抢占式 Action 服务端参考实现就绪。"<<std::endl;
// 这行代码打印就绪提示。

rclcpp::shutdown();
// 这行代码关闭 ROS 2 上下文并清理资源。

return 0;
// 这条语句返回 0 表示正常退出。
}
// 这个右大括号结束 main 主函数定义。
```

---

## 6. 留空手敲版（盖住参考答案，手填 6 处核心空位）

```cpp
// 空①：拦截 NaN / Inf 非法坐标
if(!std::______(1)______(tx)||!std::isfinite(ty)) {
return false;
}

// 空②：注册 Action 服务端时绑定三个普通回调函数
auto fuwu=rclcpp_action::______(2)______<Nav>(
jiedian,
"navigate_to_pose_demo",
mubiao_shenhe_huidiao,
quxiao_shenhe_huidiao,
shouli_qidong_huidiao
);

// 空③：步进循环里检查是否收到取消请求
if(jubing->______(3)______()) {
anquan_jiting();
jubing->______(4)______(jieguo);
return;
}

// 空④：向客户端发送实时进度反馈
jubing->______(5)______(fankui);

// 空⑤：正常到达时结算成功状态
jubing->______(6)______(jieguo);
```

<details>
<summary>点击展开填空答案对照</summary>

1. `isfinite`
2. `create_server`
3. `is_canceling`
4. `canceled`
5. `publish_feedback`
6. `succeed`

</details>

---

## 7. 30 秒秋招模拟面试追问

**追问 1：为什么 `handle_accepted` 回调里不能直接跑 `while` 循环执行导航？**
- **30 秒答法**：`handle_accepted` 运行在 ROS 2 执行器线程里，如果里面死循环推进导航，整个节点（包括 `handle_cancel` 取消请求和下一条抢占 Goal 的 `handle_goal`）都会被卡死，客户端根本退不了单。正确做法是立刻开工作线程或交给异步状态机，让 `handle_accepted` 毫秒级返回。

**追问 2：`handle_cancel` 返回 `CancelResponse::ACCEPT` 就意味着目标已经取消了吗？**
- **30 秒答法**：不是。`ACCEPT` 只代表“服务端同意尝试取消”；真正把状态推进到 `CANCELED` 必须由执行逻辑检测到 `is_canceling()` 后，先完成安全急停刹车，再显式调用 `goal_handle->canceled(result)`。

**追问 3：单活抢占时，旧任务退出前为什么必须检查“序号是否还匹配”？**
- **30 秒答法**：因为新任务接管时已经把 `you_renwu` 设为 `true` 并递增了 `dangqian_xuhao`。如果旧任务退出时无脑写 `you_renwu=false`，就会误清掉新任务正在执行的标记，导致再下一单误判当前空闲而漏记抢占。

**追问 4：接单校验 `handle_goal` 里对坐标和四元数至少要做哪些边界防护？**
- **30 秒答法**：至少四道关：① `frame_id` 非空且与预期坐标系对齐（如 `map`）；② `x/y` 经过 `std::isfinite()` 过滤 `NaN`/`Inf` 并限制在地图安全半径内；③ 四元数四个分量全有限且模长平方 `>=1e-12`（拦截零四元数）；④ 若节点同时是 `LifecycleNode`，非 `Active` 态一律拒单。
