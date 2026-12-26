#include <iostream>
#include <iomanip>
#include <vector>
#include <chrono>
#include <memory>
#include <string>
#include <cmath>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

using Nav=nav2_msgs::action::NavigateToPose;
// 这条别名声明把 Nav2 单点导航 Action 长类型名缩短为 Nav。

using GoalHandle=rclcpp_action::ClientGoalHandle<Nav>;
// 这条别名声明把导航回执句柄缩短为 GoalHandle，方便回调函数使用。

struct Point {
// 这个结构体用来打包单个巡逻目标点的平面坐标。
double x;
// 这个字段保存目标点在 map 坐标系下的横坐标（米）。
double y;
// 这个字段保存目标点在 map 坐标系下的纵坐标（米）。
};
// 这个右大括号结束 Point 结构体定义。

struct Weizi {
// 这个结构体用来保存从 TF2 查询到的小车实时位姿。
double x=0.0;
// 这个字段保存小车车体中心在 map 坐标系下的横坐标（米）。
double y=0.0;
// 这个字段保存小车车体中心在 map 坐标系下的纵坐标（米）。
double yaw_du=0.0;
// 这个字段保存小车当前朝向角（单位：度，由四元数换算得到）。
};
// 这个右大括号结束 Weizi 结构体定义。

std::chrono::steady_clock::time_point shangci_dayin=std::chrono::steady_clock::time_point::min();
// 这个全局变量记录上次打印进度反馈的跑表时刻，用来给日志节流。

double dayin_jiange=1.0;
// 这个全局变量规定进度打印的最短间隔为 1.0 秒。

void kexing_dengdai_haomiao(int zong_haomiao) {
// 这个辅助函数按 100 毫秒切片睡眠，确保等待期间按下 Ctrl+C 能立刻收工。
int shengyu=zong_haomiao;
// 这个变量记录还没睡完的剩余毫秒数。
while(shengyu>0&&rclcpp::ok()) {
// 这个循环在仍有剩余等待时间且节点未被中断时继续切片等待。
int bencishui=shengyu>100?100:shengyu;
// 这行代码把单次睡眠时长限制在不超过 100 毫秒。
std::this_thread::sleep_for(std::chrono::milliseconds(bencishui));
// 这行代码执行一小段睡眠，避免空转占满 CPU。
shengyu-=bencishui;
// 这行代码把刚才睡掉的毫秒数从剩余量里扣掉。
}
// 这个右大括号结束可中断切片等待循环。
}
// 这个右大括号结束 kexing_dengdai_haomiao 函数定义。

void jindu_huidiao(
// 这个普通回调函数负责接听代驾总管的实时进度与自愈次数反馈。
GoalHandle::SharedPtr mubiao_jubing,
// 这个参数接收当前导航任务的回执小票指针。
const std::shared_ptr<const Nav::Feedback> fankui
// 这个只读指针参数装着 Nav2 上报的剩余距离、恢复次数等实时信息。
) {
// 这行结束参数列表并开启函数体。
(void)mubiao_jubing;
// 这条语句显式声明当前回调不使用回执参数，避免编译警告。

if(!fankui) {
// 这行判断回调数据指针是否为空，防止空指针崩溃。
return;
// 这条语句让函数在收到空数据时立即返回。
}
// 这个右大括号结束判空分支。

auto xianzai=std::chrono::steady_clock::now();
// 这行代码读取当前单调跑表时刻，用来控制打印频率。

if(shangci_dayin!=std::chrono::steady_clock::time_point::min()) {
// 这行防止对时间最小值做减法，同时保证新目标第一帧立刻打印。
double jingguo_miao=std::chrono::duration<double>(xianzai-shangci_dayin).count();
// 这行代码算出本次距离上次打印经过了多少秒。
if(jingguo_miao<dayin_jiange) {
// 这行判断时间间隔是否还没达到 1.0 秒。
return;
// 这条语句跳过本次打印实现节流。
}
// 这个右大括号结束节流判断分支。
}
// 这个右大括号结束首次打印判断分支。

if(!std::isfinite(fankui->distance_remaining)) {
// 这行拦截 NaN 或 Inf 等异常剩余距离，避免日志出现误导数值。
std::cout<<"[进度异常] 收到非有限剩余距离，Nav2自愈次数="<<fankui->number_of_recoveries<<std::endl;
// 这行代码打印异常提示并顺带保留自愈次数供排障。
shangci_dayin=xianzai;
// 这行代码更新节流时间戳，防止异常值刷屏。
return;
// 这条语句结束本次异常反馈处理。
}
// 这个右大括号结束剩余距离合法性检查分支。

double xianshi_juli=fankui->distance_remaining<0.0f?0.0:(double)fankui->distance_remaining;
// 这行代码把偶发的负数抖动钳制为 0.00 米。

// TODO(Day25) #5: 在进度打印中加入 fankui->number_of_recoveries（Nav2 内部自愈次数）
// 提示：一起输出剩余距离 xianshi_juli（米）和 Nav2 自愈次数，
//      这样小车原地倒车/转圈脱困时你一眼就能看出来！
std::cout<<"[进度反馈] 剩余距离 "<<std::fixed<<std::setprecision(2)<<xianshi_juli<<" 米"<<std::endl;
// 占位：完成 TODO(Day25) #5 后补充打印 fankui->number_of_recoveries。

shangci_dayin=xianzai;
// 这行代码刷新上次打印的跑表时刻。
}
// 这个右大括号结束 jindu_huidiao 回调函数定义。

bool duqu_xiaoche_weizi(
// 这个业务函数负责从 TF2 缓存里查询小车在指定坐标系下的当前位姿。
const tf2_ros::Buffer& tf_huancun,
// 这个只读引用参数是 TF2 记事本缓存对象，存着最近收到的坐标关系。
const std::string& mubiao_zhen,
// 这个参数是要对齐的目标坐标系名（本仓库默认 "map"）。
const std::string& cheti_zhen,
// 这个参数是小车车体坐标系名（本仓库默认 "base_link"）。
double chaoshi_miao,
// 这个参数规定本次查坐标最多阻塞等待多少秒。
Weizi& shuchu_weizi
// 这个输出引用参数用来带回查询成功的 (x, y, yaw_du)。
) {
// 这行结束参数列表并开启函数体。
// TODO(Day25) #2: 使用 lookupTransform 查询 mubiao_zhen -> cheti_zhen，并分类捕获 TF2 异常
// 提示：1. 先检查 mubiao_zhen/cheti_zhen 非空，非有限或负 chaoshi_miao 钳制为 0.0；
//      2. 在 try 块里调用 tf_huancun.lookupTransform(mubiao_zhen, cheti_zhen, tf2::TimePointZero, tf2::durationFromSec(chaoshi_miao))
//      3. 依次 catch：
//         - const tf2::LookupException&        -> 断树或帧名拼写错误
//         - const tf2::ConnectivityException&  -> 两棵孤立坐标树没有连通
//         - const tf2::ExtrapolationException& -> 时间戳超前/滞后/仿真时钟未对齐
//         - const tf2::TransformException&     -> 其它 TF2 异常兜底
// TODO(Day25) #3: 把变换结果里的平移 (x, y) 和四元数 (x, y, z, w) 换算为偏航角 yaw_du（度）
// 提示：先用 std::isfinite() 校验平移和四元数，并拒绝模长平方 <1e-12 的零/退化四元数；
//      再用 double siny=2.0*(qw*qz+qx*qy); double cosy=1.0-2.0*(qy*qy+qz*qz);
//      double yaw_hu=std::atan2(siny,cosy); 角度=弧度*180.0/3.14159265358979323846
(void)tf_huancun;
// 占位：完成 TODO(Day25) #2 后删除此行。
(void)mubiao_zhen;
// 占位：完成 TODO(Day25) #2 后删除此行。
(void)cheti_zhen;
// 占位：完成 TODO(Day25) #2 后删除此行。
(void)chaoshi_miao;
// 占位：完成 TODO(Day25) #2 后删除此行。
(void)shuchu_weizi;
// 占位：完成 TODO(Day25) #3 后删除此行。
std::cout<<"[提示] 尚未完成 TODO(Day25) #2/#3，跳过 TF2 位姿查询。"<<std::endl;
// 占位提示：提醒你还没补齐 TF2 查询与异常分类代码。
return false;
// 占位返回：未完成 TODO 前默认返回 false。
}
// 这个右大括号结束 duqu_xiaoche_weizi 函数定义。

bool dengdai_tf_jiuxu(
// 这个门禁函数在发单前反复体检 TF 树是否连通，避免盲目向 Nav2 狂发目标。
const tf2_ros::Buffer& tf_huancun,
// 这个只读引用参数传入 TF2 记事本缓存对象。
const std::string& mubiao_zhen,
// 这个参数传入目标坐标系名（如 "map"）。
const std::string& cheti_zhen,
// 这个参数传入车体坐标系名（如 "base_link"）。
double chaoshi_miao,
// 这个参数规定单次查询 TF 最多等待多少秒。
int zuida_cishu,
// 这个参数规定发单前最多连续体检几次。
Weizi& shuchu_weizi
// 这个输出引用参数带回体检通过时小车的当前位姿。
) {
// 这行结束参数列表并开启函数体。
// TODO(Day25) #4: 循环调用 duqu_xiaoche_weizi，最多重试 zuida_cishu 次，关注 rclcpp::ok()
// 提示：若 zuida_cishu<=0 直接返回 false；成功后打印当前 (x, y, yaw_du) 并返回 true；
//      失败就调用 kexing_dengdai_haomiao(500) 可中断睡眠 0.5 秒后再试，
//      全部失败则返回 false（让主流程跳过或退出，不要盲目发单）。
(void)tf_huancun;
// 占位：完成 TODO(Day25) #4 后删除此行。
(void)mubiao_zhen;
// 占位：完成 TODO(Day25) #4 后删除此行。
(void)cheti_zhen;
// 占位：完成 TODO(Day25) #4 后删除此行。
(void)chaoshi_miao;
// 占位：完成 TODO(Day25) #4 后删除此行。
(void)zuida_cishu;
// 占位：完成 TODO(Day25) #4 后删除此行。
(void)shuchu_weizi;
// 占位：完成 TODO(Day25) #4 后删除此行。
std::cout<<"[提示] 尚未完成 TODO(Day25) #4，暂不执行 TF 门禁等待。"<<std::endl;
// 占位提示：提醒你还没补齐 TF 健康门禁循环。
return false;
// 占位返回：未完成 TODO 前默认返回 false。
}
// 这个右大括号结束 dengdai_tf_jiuxu 函数定义。

int main(int a,char* b[]) {
// 这个主函数是 Day 25 TF2 守卫与失败重试巡逻节点的启动入口。
rclcpp::init(a,b);
// 这行代码初始化 ROS 2 运行环境。

auto jiedian=rclcpp::Node::make_shared("tf2_guard_day25_node");
// 这行代码创建名为 tf2_guard_day25_node 的节点对象。

std::string mubiao_zhen=jiedian->declare_parameter<std::string>(
// 这行代码声明可配置的目标坐标系参数，方便排错实验时故意改错帧名。
"tf_mubiao_zhen",
// 这个参数名用于控制 target_frame。
"map"
// 这个默认值与本仓库 nav2_params.yaml 的 global_frame 一致。
);
// 这行结束目标坐标系参数声明。

std::string cheti_zhen=jiedian->declare_parameter<std::string>(
// 这行代码声明可配置的车体坐标系参数，方便模拟断树或拼错帧名。
"tf_cheti_zhen",
// 这个参数名用于控制 source_frame。
"base_link"
// 这个默认值与本仓库 xiaobai.urdf 的车体根连杆一致。
);
// 这行结束车体坐标系参数声明。

double tf_chaoshi_miao=jiedian->declare_parameter<double>(
// 这行代码声明单次查询 TF 的最长等待秒数参数。
"tf_chaoshi_miao",
// 这个参数名用于调节 TF 超时阈值。
0.5
// 这个默认值设成 0.5 秒，既容忍微小抖动又能及时发现断树。
);
// 这行结束 TF 超时参数声明。

int zuida_chongshi=jiedian->declare_parameter<int>(
// 这行代码声明单个巡逻点失败或超时后的最多重试次数。
"zuida_chongshi",
// 这个参数名控制“再试几次”，不包括初次尝试。
2
// 这个默认值表示最多额外重试 2 次（单个点合计最多试 3 回）。
);
// 这行结束最大重试次数参数声明。

int lengque_miao=jiedian->declare_parameter<int>(
// 这行代码声明两次重试之间“喘口气冷静几秒”的参数。
"lengque_miao",
// 这个参数名控制重试前的等待冷却秒数。
2
// 这个默认值让代驾和代价地图冷静 2 秒再重新规划。
);
// 这行结束冷却秒数参数声明。

int chaoshi_miao=jiedian->declare_parameter<int>(
// 这行代码声明单次发单导航的最长允许耗时参数（秒）。
"chaoshi_miao",
// 这个参数名控制单次导航超时闹钟。
45
// 这个默认值沿用 Day 23 的 45 秒。
);
// 这行结束单次导航超时参数声明。

// TODO(Day25) #1: 创建 tf2_ros::Buffer（绑定节点时钟）与 tf2_ros::TransformListener（后台听广播）
// 提示：tf2_ros::Buffer tf_huancun(jiedian->get_clock());
//      tf2_ros::TransformListener tf_jianting(tf_huancun,jiedian,true);
//      注意：第 3 个参数传 true 会给 /tf 和 /tf_static 开独立回调组和后台线程，
//      不会和主线程的 spin_until_future_complete(jiedian, ...) 打架！

std::vector<Point> luxian={
// 这个容器继续沿用 Day 22 验证过的 4 个安全巡逻点。
{2.0,2.5},
// 这个元素是第 1 个巡逻点坐标。
{-1.5,3.0},
// 这个元素是第 2 个巡逻点坐标。
{0.0,-2.5},
// 这个元素是第 3 个巡逻点坐标。
{0.0,0.0}
// 这个元素是第 4 个巡逻点坐标。
};
// 这行结束巡逻点数组初始化。

auto kehu=rclcpp_action::create_client<Nav>(
// 这行代码创建连接到 Nav2 的单点导航 Action 客户端 kehu。
jiedian,
// 这个参数把客户端挂到 jiedian 节点下面。
"navigate_to_pose"
// 这个参数指定 Nav2 导航 Action 服务名。
);
// 这行结束 Action 客户端创建调用。

while(rclcpp::ok()&&!kehu->wait_for_action_server(std::chrono::seconds(2))) {
// 这个循环每 2 秒检查一次 Nav2 是否上线，同时响应 Ctrl+C。
std::cout<<"正在等待 Nav2 导航服务上线..."<<std::endl;
// 这行代码向终端提示程序仍在等待 Nav2 就绪。
}
// 这个右大括号结束等待循环。

if(!rclcpp::ok()) {
// 这行判断等待阶段是否收到 Ctrl+C。
rclcpp::shutdown();
// 这行代码清理 ROS 2 资源。
return 0;
// 这条语句正常结束主函数。
}
// 这个右大括号结束中断检查分支。

int chenggong_shu=0;
// 这个计数器记录最终成功到达的巡逻点数量。

int chongshi_shu=0;
// 这个计数器记录累计触发的失败重试总次数。

int tiaoguo_shu=0;
// 这个计数器记录“试满上限仍失败、彻底跳过”的巡逻点数量。

std::cout<<"当前 TF 配置："<<mubiao_zhen<<" -> "<<cheti_zhen<<"，tf_chaoshi="<<tf_chaoshi_miao<<"s，zuida_chongshi="<<zuida_chongshi<<"，lengque="<<lengque_miao<<"s"<<std::endl;
// 这行代码打印启动参数摘要，方便你一眼核对排错实验改没改对。

// TODO(Day25) #6: 实现“发点前 TF 门禁 + 失败/超时冷静重试 + 超上限诊断跳过”闭环
// 提示：对每个巡逻点 i：
//      1. 调用 dengdai_tf_jiuxu(...) 体检 TF；如果始终断树，tiaoguo_shu++ 并 continue；
//      2. 内层循环 for(int changshi=0;changshi<=zuida_chongshi&&rclcpp::ok();changshi++)：
//         - 超过第 0 次时 chongshi_shu++ 并打印“第 X 次重试”；
//         - 发单、带超时等待；若超时先 async_cancel_goal 退单；
//         - 若 SUCCEEDED：chenggong_shu++，标记本点完成并 break；
//         - 否则读取当前 TF 位姿记录“卡在哪”，若还有重试机会就 sleep lengque_miao 秒再试！
//      3. 若用尽所有尝试仍未成功：tiaoguo_shu++ 并打印跳过诊断报告。
(void)tf_chaoshi_miao;
// 占位：完成 TODO(Day25) #6 后删除此行。
(void)zuida_chongshi;
// 占位：完成 TODO(Day25) #6 后删除此行。
(void)lengque_miao;
// 占位：完成 TODO(Day25) #6 后删除此行。
(void)chaoshi_miao;
// 占位：完成 TODO(Day25) #6 后删除此行。
(void)luxian;
// 占位：完成 TODO(Day25) #6 后删除此行。
std::cout<<"[提示] 尚未完成 TODO(Day25) #1/#6，跳过 TF2 守卫巡逻闭环。"<<std::endl;
// 占位提示：提醒你还没补齐 TF2 对象创建与失败重试逻辑。

std::cout<<"巡逻结束汇总：成功="<<chenggong_shu<<"，累计重试="<<chongshi_shu<<"，彻底跳过="<<tiaoguo_shu<<std::endl;
// 这行代码在退出前打印本次带自愈能力的巡逻汇总报告。

rclcpp::shutdown();
// 这行代码关闭 ROS 2 运行环境并释放资源。

return 0;
// 这条语句返回 0，表示程序正常退出。
}
// 这个右大括号结束 main 主函数定义。
