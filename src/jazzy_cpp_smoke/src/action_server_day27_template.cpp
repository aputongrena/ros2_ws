#include <iostream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <atomic>
#include <thread>
#include <chrono>
#include <cmath>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <geometry_msgs/msg/twist.hpp>

using Nav=nav2_msgs::action::NavigateToPose;
// 这条别名声明把 Nav2 单点导航 Action 长类型名缩短为 Nav。

using ServerGoalHandle=rclcpp_action::ServerGoalHandle<Nav>;
// 这条别名声明把服务端任务回执句柄缩短为 ServerGoalHandle。

using GoalResponse=rclcpp_action::GoalResponse;
// 这条别名声明把服务端接单裁决枚举缩短为 GoalResponse。

using CancelResponse=rclcpp_action::CancelResponse;
// 这条别名声明把服务端取消裁决枚举缩短为 CancelResponse;

struct RenwuZhuangtai {
// 这个结构体用来追踪服务端当前活跃导航任务的抢占序号、目标坐标和安全速度。
std::mutex suo;
// 这个互斥锁保护下面几个跨回调与执行线程共享的任务状态字段。
uint64_t dangqian_xuhao=0;
// 这个单调递增序号用来标识最新接管的任务，旧任务看到序号变了就立刻让位退出。
bool you_renwu=false;
// 这个标记指示目前是否有一笔导航任务正在执行中。
double mubiao_x=0.0;
// 这个字段记录当前任务在 map 坐标系下的目标横坐标（米）。
double mubiao_y=0.0;
// 这个字段记录当前任务在 map 坐标系下的目标纵坐标（米）。
int qiangzhan_cishu=0;
// 这个计数器累计发生“新目标顶掉旧目标”的抢占总次数。
int jiting_cishu=0;
// 这个计数器累计执行“速度清零安全急停”的总次数。
geometry_msgs::msg::Twist zuihou_sudu;
// 这个速度消息保存最近一次发给底盘的指令，方便测试校验急停时是否已归零。
};
// 这个右大括号结束 RenwuZhuangtai 结构体定义。

RenwuZhuangtai quanju_renwu;
// 这个全局任务账本供普通回调函数与工作线程安全协作。

constexpr double ditu_banjing_zuida=20.0;
// 这个常量规定测试房间地图允许派单的最大坐标绝对值（米），防止飞车越界。

void anquan_jiting() {
// 这个辅助函数负责在取消、抢占或异常中断时把底盘线速度与角速度强制归零。
std::lock_guard<std::mutex> suobing(quanju_renwu.suo);
// 这行代码加锁保护速度记录与急停计数，避免并发写撕裂。
quanju_renwu.zuihou_sudu.linear.x=0.0;
// 这行代码把前进线速度指令强制清零。
quanju_renwu.zuihou_sudu.linear.y=0.0;
// 这行代码把横向线速度指令强制清零。
quanju_renwu.zuihou_sudu.angular.z=0.0;
// 这行代码把原地角速度指令强制清零。
quanju_renwu.jiting_cishu++;
// 这行代码把安全急停执行次数加 1，方便验收取消路径确实刹住了车。
}
// 这个右大括号结束 anquan_jiting 函数定义。

bool jiaoyan_mubiao_hefa(const Nav::Goal& mubiao,std::string& yuanyin) {
// 这个纯校验函数在服务端接单前体检 Goal 坐标、坐标系与四元数是否安全合法。
// TODO(Day27) #1: 校验 frame_id 非空、position.x/y 有限且在 [-20,20] 内、四元数有限且非零
// 提示：1. 拦截空 frame_id（或要求等于 "map"）；
//      2. 用 std::isfinite() 拦截 NaN/Inf 坐标；
//      3. 检查 std::fabs(x)<=ditu_banjing_zuida && std::fabs(y)<=ditu_banjing_zuida；
//      4. 校验四元数四个分量有限且模长平方 >=1e-12。
(void)mubiao;
// 这行占位语句显式忽略未使用参数，确保骨架通过 -Werror 检查。
yuanyin="Day27 占位：尚未完成 TODO(Day27) #1 目标校验";
// 这行占位代码把拒绝原因填成提示文字。
return false;
// 这条占位返回保守拒绝未实现校验的目标。
}
// 这个右大括号结束 jiaoyan_mubiao_hefa 函数定义。

uint64_t jieguan_xin_renwu(double x,double y,bool& chufa_qiangzhan) {
// 这个协调函数给新目标分配新序号，并标记是否抢占了正在跑的旧任务。
// TODO(Day27) #2: 加锁检查 you_renwu，若为 true 则 qiangzhan_cishu++ 并置 chufa_qiangzhan=true
// 提示：递增 dangqian_xuhao、写入 mubiao_x/mubiao_y、置 you_renwu=true 并返回新序号。
(void)x;
// 这行占位语句忽略未使用坐标参数，避免触发 -Werror。
(void)y;
// 这行占位语句忽略未使用坐标参数，避免触发 -Werror。
chufa_qiangzhan=false;
// 这行占位代码默认标记未发生抢占。
return 0;
// 这条占位返回序号 0，提醒练习者补齐抢占协调逻辑。
}
// 这个右大括号结束 jieguan_xin_renwu 函数定义。

GoalResponse mubiao_shenhe_huidiao(
// 这个普通回调函数在收到 Action Goal 请求的第一瞬间决定接单还是拒单。
const rclcpp_action::GoalUUID& uuid,
// 这个参数接收 ROS 2 自动生成的全局唯一任务编号。
std::shared_ptr<const Nav::Goal> mubiao
// 这个只读指针参数装着客户端发来的目标位姿请求。
) {
// 这行结束参数列表并开启函数体。
(void)uuid;
// 这条语句显式忽略 UUID 参数，避免触发未使用警告。
if(!mubiao) {
// 这行判断目标指针是否为空，防止空指针导致服务端崩掉。
return GoalResponse::REJECT;
// 这条语句直接拒绝空目标请求。
}
// 这个右大括号结束空指针防御分支。
std::string yuanyin;
// 这个字符串变量用来承接校验失败时的中文原因说明。
if(!jiaoyan_mubiao_hefa(*mubiao,yuanyin)) {
// 这行调用校验函数检查坐标、坐标系和四元数是否安全。
std::cout<<"[ActionServer] 拒单原因："<<yuanyin<<std::endl;
// 这行代码打印拒单理由，方便客户端与排障人员定位。
return GoalResponse::REJECT;
// 这条语句把非法目标挡在门外。
}
// 这个右大括号结束合法性校验分支。
return GoalResponse::ACCEPT_AND_EXECUTE;
// 这条语句放行合法目标并立刻进入 handle_accepted 分派执行。
}
// 这个右大括号结束 mubiao_shenhe_huidiao 函数定义。

CancelResponse quxiao_shenhe_huidiao(
// 这个普通回调函数在客户端发起 Cancel 退单请求时决定是否允许取消。
const std::shared_ptr<ServerGoalHandle> jubing
// 这个参数接收需要被取消的目标回执句柄。
) {
// 这行结束参数列表并开启函数体。
(void)jubing;
// 这条语句显式忽略句柄参数，默认允许所有安全退单。
// TODO(Day27) #3: 记录取消受理日志并立即调用 anquan_jiting() 先把速度清零
// 提示：返回 CancelResponse::ACCEPT 只代表“愿意尝试取消”，真正结束还要在执行循环里调用 canceled()。
return CancelResponse::ACCEPT;
// 这条语句同意受理本次取消请求。
}
// 这个右大括号结束 quxiao_shenhe_huidiao 函数定义。

void zhixing_daohang_renwu(std::shared_ptr<ServerGoalHandle> jubing,uint64_t xuhao) {
// 这个独立工作函数在后台线程中推进导航步进、回报 Feedback 并响应抢占与取消。
// TODO(Day27) #4: 循环推进剩余距离并调用 jubing->publish_feedback(fankui)
// TODO(Day27) #5: 每次步进检查 jubing->is_canceling() 或序号已被新任务顶掉，立刻 anquan_jiting() 并调 jubing->canceled(jieguo)
// TODO(Day27) #6: 正常到达 0 米后先刹车清零，再调 jubing->succeed(jieguo) 并把 you_renwu 置回 false
(void)jubing;
// 这行占位语句忽略未使用句柄参数，确保骨架零警告编译。
(void)xuhao;
// 这行占位语句忽略未使用序号参数，确保骨架零警告编译。
std::cout<<"[提示] 尚未完成 TODO(Day27) #4/#5/#6，占位跳过执行循环。"<<std::endl;
// 这行代码提醒练习者补齐周期反馈、抢占与取消收尾逻辑。
}
// 这个右大括号结束 zhixing_daohang_renwu 函数定义。

void shouli_qidong_huidiao(const std::shared_ptr<ServerGoalHandle> jubing) {
// 这个普通回调函数在目标获批后立刻拉起独立线程去跑执行循环，绝不阻塞执行器。
if(!jubing||!jubing->get_goal()) {
// 这行防御空句柄或空目标指针，避免后台线程解引用崩溃。
return;
// 这条语句在异常输入时直接安全返回。
}
// 这个右大括号结束判空分支。
bool qiangzhan=false;
// 这个布尔变量记录本次接单是否顶掉了上一笔正在执行的旧任务。
double tx=jubing->get_goal()->pose.pose.position.x;
// 这行代码读取本次目标横坐标。
double ty=jubing->get_goal()->pose.pose.position.y;
// 这行代码读取本次目标纵坐标。
uint64_t xuhao=jieguan_xin_renwu(tx,ty,qiangzhan);
// 这行代码为新目标分配独占递增序号并通知旧任务退位。
if(qiangzhan) {
// 这行判断是否确实顶掉了旧任务，便于打印清晰的抢占审计日志。
std::cout<<"[ActionServer] 触发抢占：新任务序号="<<xuhao<<" 已接管控制权"<<std::endl;
// 这行代码输出抢占发生提示。
}
// 这个右大括号结束抢占日志分支。
std::thread gongzuo_xiancheng(
// 这行代码拉起后台工作线程执行耗时步进，确保 handle_accepted 毫秒级返回。
zhixing_daohang_renwu,
// 这个参数传入后台导航执行函数指针。
jubing,
// 这个参数把当前任务句柄传给工作线程。
xuhao
// 这个参数把当前任务独占序号传给工作线程。
);
// 这行结束线程创建调用。
gongzuo_xiancheng.detach();
// 这行代码把线程设为分离模式，避免函数返回时线程对象析构触发 std::terminate。
}
// 这个右大括号结束 shouli_qidong_huidiao 函数定义。

int main(int a,char* b[]) {
// 这个主函数是 Day 27 抢占式导航 Action 服务端骨架程序的启动入口。
rclcpp::init(a,b);
// 这行代码初始化 ROS 2 运行环境。

auto jiedian=rclcpp::Node::make_shared(
// 这行代码创建名为 action_server_day27_node 的服务端宿主节点。
"action_server_day27_node"
// 这个参数指定节点名称。
);
// 这行结束节点创建调用。

auto fuwu=rclcpp_action::create_server<Nav>(
// 这行代码在节点上创建名为 navigate_to_pose_demo 的抢占式 Action 服务端。
jiedian,
// 这个参数把服务端挂载到 jiedian 节点下面。
"navigate_to_pose_demo",
// 这个参数指定 Action 接口名，避免和正式 Nav2 实例撞名。
mubiao_shenhe_huidiao,
// 这个参数绑定普通函数接单校验回调。
quxiao_shenhe_huidiao,
// 这个参数绑定普通函数取消受理回调。
shouli_qidong_huidiao
// 这个参数绑定普通函数获批启动回调。
);
// 这行结束 create_server 调用。

(void)fuwu;
// 这行占位语句显式说明服务端对象只负责在节点生存期内保活。

std::cout<<"[Day27] 抢占式 Action 服务端骨架就绪（未启动阻塞 spin）。"<<std::endl;
// 这行代码提示练习者骨架初始化成功，完成 TODO 后可接入 rclcpp::spin(jiedian) 实测。

rclcpp::shutdown();
// 这行代码关闭 ROS 2 上下文并释放资源。

return 0;
// 这条语句返回 0，表示程序正常退出。
}
// 这个右大括号结束 main 主函数定义。
