#include <iostream>
#include <iomanip>
#include <vector>
#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>

using Nav=nav2_msgs::action::NavigateToPose;
// 这行给 Nav2 的单点导航 Action 类型起个短别名 Nav，后面少写一长串命名空间。

using GoalHandle=rclcpp_action::ClientGoalHandle<Nav>;
// 这行给导航目标句柄类型起别名 GoalHandle，方便回调函数和后续查询结果使用。

struct Point {
double x;
// 这个字段存巡逻点在 map 坐标系下的横坐标（米）。
double y;
// 这个字段存巡逻点在 map 坐标系下的纵坐标（米）。
};

std::chrono::steady_clock::time_point shangci_dayin=std::chrono::steady_clock::time_point::min();
// 这个变量记住上一次打印导航进度的系统单调时间，用来给 feedback 日志做节流，避免刷屏。

double dayin_jiange=1.0;
// 这个变量控制每间隔多少秒打印一次剩余距离，方便肉眼看清小车进度。

void jindu_huidiao(
GoalHandle::SharedPtr mubiao_jubing,
const std::shared_ptr<const Nav::Feedback> fankui
) {
(void)mubiao_jubing;
// 这行显式告诉编译器当前函数暂未使用目标句柄参数，避免 -Wextra 报 unused-parameter 警告。

if(!fankui) {
// 这行先判空，防止偶发空反馈指针导致程序崩溃。
return;
}

// TODO(Day23) #1: 实现 feedback 实时进度回调（节流打印剩余距离）
// 提示：使用 std::chrono::steady_clock::now() 对比 shangci_dayin，
//      间隔超过 dayin_jiange 秒时，读取 fankui->distance_remaining 并打印（单位：米），
//      别忘了同步更新 shangci_dayin。
}

int main(int a,char* b[]) {
rclcpp::init(a,b);
// 这行初始化 ROS 2 运行环境，让本程序能创建节点并与 Nav2 通信。

auto jiedian=rclcpp::Node::make_shared("patrol_day23_node");
// 这行创建一个叫 patrol_day23_node 的节点，作为 Action 客户端的运行宿主。

auto kehu=rclcpp_action::create_client<Nav>(
jiedian,
"navigate_to_pose"
);
// 这行基于当前节点创建连接到 navigate_to_pose 服务的 Nav2 Action 客户端 kehu。

while(rclcpp::ok()&&!kehu->wait_for_action_server(std::chrono::seconds(2))) {
// 这行每 2 秒检查一次 Nav2 导航服务是否上线，同时关注 Ctrl+C 以便随时退出。
std::cout<<"正在等待 Nav2 导航服务上线..."<<std::endl;
// 这行向终端输出等待提示，方便确认程序没有卡死。
}

if(!rclcpp::ok()) {
// 这行判断等待期间是否被 Ctrl+C 中断，如果已中断就直接收尾退出。
rclcpp::shutdown();
// 这行清理 ROS 2 资源，保证进程干净退出。
return 0;
}

std::vector<Point> luxian={
{2.0,2.5},
{-1.5,3.0},
{0.0,-2.5},
{0.0,0.0}
};
// 这个列表沿用 Day 22 验证过的 4 个室内安全巡逻点坐标（map 坐标系）。

int zonglunshu=2;
// 这个变量决定整条路线要循环巡逻的总轮数，练熟后可改成更大数值或做参数化。

int chaoshi_miao=45;
// 这个变量规定单个巡逻点的最长允许耗时（秒），超时就触发取消保护。

int chenggong_shu=0;
// 这个计数器累计成功到达目标点的次数，方便结束时汇总。

int chaoshi_shu=0;
// 这个计数器累计触发超时取消保护的次数，方便排查卡住的点位。

int shibai_shu=0;
// 这个计数器累计被拒绝、ABORTED 或 CANCELED 等未成功到达的次数。

// TODO(Day23) #6: 补全外层多轮循环巡逻控制
// 提示：按 zonglunshu 和 rclcpp::ok() 控制外层轮次 lunshu（从 1 开始计数），
//      在每轮开始和结束时打印本轮进度，确保按下 Ctrl+C 时能尽快结束循环。
int lunshu=1;
// 占位：完成 TODO(Day23) #6 后，用外层多轮循环包裹下面整轮巡逻逻辑。
std::cout<<"===== 开始第 "<<lunshu<<" 轮巡逻 ====="<<std::endl;
// 这行打印当前轮次标题，方便在终端里区分不同轮次的日志。

for(int i=0;i<(int)luxian.size()&&rclcpp::ok();i++) {
// 这个循环依次遍历路线里的每一个巡逻点，遇到 Ctrl+C 就停止继续发点。
Nav::Goal mubiao;
// 这个对象用来打包即将发给 Nav2 的单个导航目标。

mubiao.pose.header.frame_id="map";
// 这行告诉 Nav2 目标坐标是写在全局 map 地图坐标系里的。

mubiao.pose.header.stamp=jiedian->now();
// 这行给目标盖上当前时间戳，保持 TF 与 Nav2 时间一致。

mubiao.pose.pose.position.x=luxian[i].x;
// 这行把当前巡逻点的横坐标填进目标消息里。

mubiao.pose.pose.position.y=luxian[i].y;
// 这行把当前巡逻点的纵坐标填进目标消息里。

mubiao.pose.pose.orientation.w=1.0;
// 这行设置默认朝向四元数（0 度偏航），保证四元数合法有效。

std::cout<<"[第 "<<lunshu<<" 轮] 出发前往第 "<<i+1<<" 个巡逻点 ("<<luxian[i].x<<", "<<luxian[i].y<<")"<<std::endl;
// 这行打印即将前往的轮次、点位编号与目标坐标，便于和 RViz2 对照。

shangci_dayin=std::chrono::steady_clock::time_point::min();
// 这行在每个新目标开始前重置节流时间戳，让新点位第一次 feedback 能立刻打印。

GoalHandle::SharedPtr jieshou_qi;
// 这个句柄用来接收 Nav2 受理目标后返回的“任务回执”，后面查结果和取消都靠它。

// TODO(Day23) #2: 配置 SendGoalOptions 绑定普通函数回调 jindu_huidiao，并发送目标
// 提示：创建 rclcpp_action::Client<Nav>::SendGoalOptions xuanxiang;，直接把 jindu_huidiao 赋给 feedback_callback
//      （不要用 lambda），调用 kehu->async_send_goal(mubiao,xuanxiang)，
//      等待受理 future 完成后取回 jieshou_qi；若 jieshou_qi 为空则 shibai_shu++ 并 continue。

if(!jieshou_qi) {
// 这行是骨架占位保护：在 TODO(Day23) #2 未完成时避免拿空句柄去查结果。
std::cout<<"[提示] 尚未完成 TODO(Day23) #2，跳过目标结果等待。"<<std::endl;
// 这行提醒你这里还没填入发送目标的代码。
continue;
}

auto jieguo_future=kehu->async_get_result(jieshou_qi);
// 这行向 Nav2 预约本目标的最终导航结果，返回一个稍后才会填好的 future。

rclcpp::FutureReturnCode dengdai_zhuangtai=rclcpp::FutureReturnCode::TIMEOUT;
// 这个变量准备存放“等待导航结果”的返回状态（成功/超时/被中断）。

// TODO(Day23) #3: 使用带超时参数的 rclcpp::spin_until_future_complete 等待 jieguo_future
// 提示：传入 jiedian、jieguo_future 和 std::chrono::seconds(chaoshi_miao)，
//      把返回值赋给 dengdai_zhuangtai（注意长参数调用每行一个参数，闭括号单独换行）。

if(dengdai_zhuangtai==rclcpp::FutureReturnCode::TIMEOUT) {
// 这行判断是否超过了单点允许耗时，如果超时就进入取消目标保护分支。
// TODO(Day23) #4: 触发单点超时取消目标保护
// 提示：打印超时告警日志，调用 kehu->async_cancel_goal(jieshou_qi) 并等待取消完成，
//      最后让 chaoshi_shu++ 并 continue 进入下一个巡逻点。
continue;
}

if(dengdai_zhuangtai!=rclcpp::FutureReturnCode::SUCCESS) {
// 这行处理等待过程被 Ctrl+C 中断等异常情况，不再强行调用 jieguo_future.get()。
std::cout<<"等待导航结果被中断，准备结束巡逻。"<<std::endl;
// 这行提示中断原因，方便你区分“超时”和“手动退出”。
break;
}

// TODO(Day23) #5: 解析最终结果状态码并更新统计计数
// 提示：从 jieguo_future.get() 取出 WrappedResult，按 code 区分
//      SUCCEEDED / ABORTED / CANCELED 等状态，分别打印中文提示并更新 chenggong_shu 或 shibai_shu。
}

std::cout<<"巡逻结束汇总：成功="<<chenggong_shu<<"，超时取消="<<chaoshi_shu<<"，失败/拒绝="<<shibai_shu<<std::endl;
// 这行在程序退出前打印三类结果的汇总数字，方便一次性验收练习效果。

rclcpp::shutdown();
// 这行关闭 ROS 2 上下文并释放资源。

return 0;
}
