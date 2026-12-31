#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "jazzy_cpp_smoke/day31_costmap.hpp"
#include "jazzy_cpp_smoke/day32_rpp_controller.hpp"
#include "jazzy_cpp_smoke/day33_se2_odom.hpp"
#include "jazzy_cpp_smoke/day34_behavior_tree.hpp"
#include "jazzy_cpp_smoke/day35_closed_loop_sim.hpp"

namespace {

int g_passed=0;
int g_failed=0;

void check_true(
bool cond,
const char* name
) {
if(cond) {
g_passed++;
} else {
g_failed++;
std::cerr<<"[FAIL] "<<name<<std::endl;
}
}

bool near(
double a,
double b,
double tol=1e-6
) {
return std::fabs(a-b)<=tol;
}

// Day 34 测试用普通回调函数（避免复杂 lambda）
int g_seq_calls=0;
int g_retry_attempts=0;
bool g_cond_flag=true;

bool cond_flag_is_true(day34_bt::Blackboard& bb) {
(void)bb;
return g_cond_flag;
}

day34_bt::BtStatus action_count_success(day34_bt::Blackboard& bb) {
(void)bb;
g_seq_calls++;
return day34_bt::BtStatus::SUCCESS;
}

day34_bt::BtStatus action_always_fail(day34_bt::Blackboard& bb) {
(void)bb;
g_seq_calls++;
return day34_bt::BtStatus::FAILURE;
}

day34_bt::BtStatus action_running_twice_then_success(day34_bt::Blackboard& bb) {
(void)bb;
g_seq_calls++;
if(g_seq_calls<3) {
return day34_bt::BtStatus::RUNNING;
}
return day34_bt::BtStatus::SUCCESS;
}

day34_bt::BtStatus action_fail_twice_then_success(day34_bt::Blackboard& bb) {
(void)bb;
g_retry_attempts++;
if(g_retry_attempts<3) {
return day34_bt::BtStatus::FAILURE;
}
return day34_bt::BtStatus::SUCCESS;
}

day34_bt::BtStatus action_always_fail_retry(day34_bt::Blackboard& bb) {
(void)bb;
g_retry_attempts++;
return day34_bt::BtStatus::FAILURE;
}

void run_day31_tests() {
using namespace day31_costmap;
const double nan=std::numeric_limits<double>::quiet_NaN();
const double inf=std::numeric_limits<double>::infinity();

// 1. 非法配置拦截
{
CostmapConfig bad;
bad.width=0;
LayeredCostmap2D m(bad);
check_true(!m.is_valid(),"day31 width=0 rejected");
}
{
CostmapConfig bad;
bad.resolution=-0.1;
LayeredCostmap2D m(bad);
check_true(!m.is_valid(),"day31 negative resolution rejected");
}
{
CostmapConfig bad;
bad.resolution=nan;
LayeredCostmap2D m(bad);
check_true(!m.is_valid(),"day31 NaN resolution rejected");
}
{
CostmapConfig bad;
bad.inscribed_radius=0.5;
bad.inflation_radius=0.3;
LayeredCostmap2D m(bad);
check_true(!m.is_valid(),"day31 inflation<inscribed rejected");
}
{
CostmapConfig bad;
bad.cost_scaling_factor=0.0;
LayeredCostmap2D m(bad);
check_true(!m.is_valid(),"day31 zero scaling factor rejected");
}
{
CostmapConfig bad;
bad.resolution=0.01;
bad.inflation_radius=5.0;
LayeredCostmap2D m(bad);
check_true(!m.is_valid(),"day31 excessive cell inflation radius rejected");
}

// 2. 指数膨胀公式校验
check_true(LayeredCostmap2D::compute_inflation_cost(0.0,0.25,0.65,4.0)==COST_LETHAL,"day31 dist=0 is lethal");
check_true(LayeredCostmap2D::compute_inflation_cost(0.20,0.25,0.65,4.0)==COST_INSCRIBED,"day31 dist<=inscribed is inscribed");
check_true(LayeredCostmap2D::compute_inflation_cost(0.25,0.25,0.65,4.0)==COST_INSCRIBED,"day31 dist==inscribed is inscribed");
const std::uint8_t mid1=LayeredCostmap2D::compute_inflation_cost(0.35,0.25,0.65,4.0);
const std::uint8_t mid2=LayeredCostmap2D::compute_inflation_cost(0.55,0.25,0.65,4.0);
check_true(mid1>mid2&&mid1<=COST_MAX_INFLATED&&mid2>0,"day31 inflation strictly decays exponentially");
check_true(LayeredCostmap2D::compute_inflation_cost(0.66,0.25,0.65,4.0)==COST_FREE,"day31 dist>inflation is free");
check_true(LayeredCostmap2D::compute_inflation_cost(nan,0.25,0.65,4.0)==COST_NO_INFORMATION,"day31 NaN dist returns unknown");

// 3. 分层合并、动态更新与越界保护
CostmapConfig cfg;
cfg.width=20;
cfg.height=20;
cfg.resolution=0.2;
cfg.origin_x=-1.0;
cfg.origin_y=-1.0;
cfg.inscribed_radius=0.22;
cfg.inflation_radius=0.65;
cfg.cost_scaling_factor=4.0;
cfg.track_unknown_space=true;
LayeredCostmap2D cm(cfg);
check_true(cm.is_valid(),"day31 valid costmap initialized");
check_true(cm.width()==20&&cm.height()==20,"day31 dimensions match");

int mx=0;
int my=0;
check_true(cm.world_to_map(-0.99,-0.99,mx,my)&&mx==0&&my==0,"day31 origin corner maps to (0,0)");
check_true(!cm.world_to_map(-1.01,0.0,mx,my),"day31 negative out-of-bounds rejected");
check_true(!cm.world_to_map(100.0,0.0,mx,my),"day31 positive out-of-bounds rejected");
check_true(!cm.world_to_map(nan,0.0,mx,my),"day31 NaN world coord rejected");
check_true(!cm.world_to_map(1e20,0.0,mx,my),"day31 huge world coord overflow-guarded");
check_true(!cm.world_to_map(inf,0.0,mx,my),"day31 Inf world coord rejected");
check_true(cm.get_cost_cell(-1,0)==COST_NO_INFORMATION,"day31 out-of-bounds cell returns unknown");
check_true(!cm.is_footprint_safe(-5.0,0.0),"day31 out-of-bounds footprint unsafe");

double wx=0.0;
double wy=0.0;
check_true(cm.map_to_world(5,5,wx,wy)&&near(wx,0.1)&&near(wy,0.1),"day31 map_to_world cell center exact");

// 静态墙 + 未知格 + 动态障碍
check_true(!cm.set_static_grid({0,1,2}),"day31 mismatched static grid rejected");
check_true(cm.set_static_cell(2,2,COST_LETHAL),"day31 static lethal cell set");
check_true(cm.set_static_cell(15,15,COST_NO_INFORMATION),"day31 static unknown cell set");
check_true(cm.mark_obstacle_cell(10,10),"day31 dynamic obstacle marked");
check_true(cm.mark_obstacle_batch({ObstaclePoint{1.5,1.5},ObstaclePoint{99.0,99.0}})==1,"day31 batch skips out-of-bounds");
cm.update_master();

check_true(cm.get_cost_cell(2,2)==COST_LETHAL,"day31 master keeps static lethal");
check_true(cm.get_cost_cell(10,10)==COST_LETHAL,"day31 master keeps dynamic lethal");
check_true(cm.get_cost_cell(11,10)==COST_INSCRIBED,"day31 adjacent cell within inscribed radius");
check_true(cm.get_cost_cell(12,10)>0&&cm.get_cost_cell(12,10)<=COST_MAX_INFLATED,"day31 0.4m cell inflated monotonically");
check_true(cm.get_cost_cell(13,10)<cm.get_cost_cell(12,10),"day31 0.6m cost strictly lower than 0.4m");
check_true(cm.get_cost_cell(15,15)==COST_NO_INFORMATION,"day31 unknown cell preserved when tracked");
check_true(!cm.is_footprint_safe(2.1,2.1),"day31 unknown cell unsafe when tracked");
check_true(cm.count_lethal_cells()==3,"day31 total lethal count exact (1 static + 2 dynamic)");

// 局部窗口清理仅清除动态层，不删除静态层（0.25m 半径覆盖 [0.85,1.35] 即栅格 9..11，仅清 (10,10) 而保留 (12,12)）
int cleared=cm.clear_obstacle_window_world(1.1,1.1,0.25);
cm.update_master();
check_true(cleared==1,"day31 window clear removes 1 dynamic cell");
check_true(cm.get_obstacle_cost(10,10)==COST_FREE,"day31 cleared dynamic cell is free");
check_true(cm.get_obstacle_cost(12,12)==COST_LETHAL,"day31 dynamic cell outside window remains lethal");
check_true(cm.get_static_cost(2,2)==COST_LETHAL&&cm.get_cost_cell(2,2)==COST_LETHAL,"day31 static wall intact after dynamic clear");
check_true(cm.clear_obstacle_window_world(1e30,0.0,1.0)==0,"day31 huge window center safely returns 0");
check_true(cm.clear_obstacle_window_world(0.0,0.0,-2.0)==0,"day31 negative window extent safely returns 0");

cm.clear_obstacle_layer();
cm.update_master();
check_true(cm.count_lethal_cells()==1,"day31 full dynamic clear leaves only static wall");
check_true(cm.is_footprint_safe(1.1,1.1),"day31 previously blocked cell now safe");
}

void run_day32_tests() {
using namespace day32_rpp;
const double nan=std::numeric_limits<double>::quiet_NaN();
const double pi=3.14159265358979323846;

// 1. 配置校验与角度归一化
{
RppConfig bad;
bad.desired_linear_vel=0.0;
RppController c(bad);
check_true(!c.is_valid(),"day32 zero desired vel rejected");
}
{
RppConfig bad;
bad.min_lookahead_dist=1.5;
bad.max_lookahead_dist=0.5;
RppController c(bad);
check_true(!c.is_valid(),"day32 min_ld>max_ld rejected");
}
{
RppConfig bad;
bad.rotate_to_heading_min_angle=4.0;
RppController c(bad);
check_true(!c.is_valid(),"day32 rotate angle>pi rejected");
}
check_true(near(normalize_angle(3.0*pi),pi,1e-9),"day32 normalize 3pi -> pi");
check_true(near(normalize_angle(-2.5*pi),-0.5*pi,1e-9),"day32 normalize -2.5pi -> -0.5pi");
check_true(normalize_angle(nan)==0.0,"day32 normalize NaN -> 0");

RppConfig cfg;
cfg.desired_linear_vel=0.6;
cfg.min_linear_vel=0.05;
cfg.max_angular_vel=1.2;
cfg.lookahead_time=1.5;
cfg.min_lookahead_dist=0.35;
cfg.max_lookahead_dist=1.2;
cfg.regulated_linear_scaling_min_radius=0.9;
cfg.regulated_linear_scaling_min_speed=0.1;
cfg.approach_velocity_scaling_dist=0.8;
cfg.goal_tolerance=0.12;
cfg.rotate_to_heading_min_angle=pi/4.0;
RppController ctrl(cfg);
check_true(ctrl.is_valid(),"day32 valid controller initialized");

// 2. 自适应前视距离上下界钳位
check_true(near(ctrl.compute_lookahead_distance(0.0),0.35),"day32 ld clamped to min at v=0");
check_true(near(ctrl.compute_lookahead_distance(0.5),0.75),"day32 ld scales linearly v*t");
check_true(near(ctrl.compute_lookahead_distance(5.0),1.2),"day32 ld clamped to max at high speed");
check_true(near(ctrl.compute_lookahead_distance(nan),0.35),"day32 ld NaN falls back to min");

// 3. 空路径与脏数据保护
std::vector<Pose2D> straight={{0,0,0},{1,0,0},{2,0,0},{3,0,0},{4,0,0}};
check_true(!ctrl.compute_velocity_command(Pose2D{0,0,0},0.2,{}).valid,"day32 empty path returns invalid zero vel");
check_true(!ctrl.compute_velocity_command(Pose2D{nan,0,0},0.2,straight).valid,"day32 NaN pose rejected");
check_true(!ctrl.compute_velocity_command(Pose2D{0,0,0},0.2,{{0,0,0},{nan,1,0}}).valid,"day32 NaN path point rejected");

// 4. 直线高速跟踪
auto o_str=ctrl.compute_velocity_command(Pose2D{0.0,0.0,0.0},0.4,straight);
check_true(o_str.valid&&!o_str.reached_goal,"day32 straight tracking valid");
check_true(near(o_str.linear_x,0.6)&&near(o_str.angular_z,0.0,1e-5),"day32 straight line runs at desired vel with zero yaw rate");

// 5. 大航向角触发原地旋转
auto o_rot=ctrl.compute_velocity_command(Pose2D{0.0,0.0,pi*0.75},0.3,straight);
check_true(o_rot.rotating_to_heading&&o_rot.linear_x==0.0&&o_rot.angular_z<0.0,"day32 large heading error triggers rotate in place");

// 6. 曲率限速（急弯主动降速）
std::vector<Pose2D> sharp_left={{0.0,0.0,0.0},{0.3,0.05,0.2},{0.4,0.35,0.9},{0.4,0.85,1.57}};
auto o_curv=ctrl.compute_velocity_command(Pose2D{0.0,0.0,0.0},0.2,sharp_left);
check_true(o_curv.valid&&!o_curv.rotating_to_heading,"day32 sharp curve produces tracking cmd");
check_true(o_curv.regulated_by_curvature&&o_curv.linear_x<cfg.desired_linear_vel,"day32 curvature regulation slows down");
check_true(o_curv.angular_z>0.0,"day32 left turn gives positive angular velocity");

// 7. 接近目标平滑减速
auto o_app=ctrl.compute_velocity_command(Pose2D{3.6,0.0,0.0},0.4,straight);
check_true(o_app.regulated_by_approach&&o_app.linear_x<cfg.desired_linear_vel&&o_app.linear_x>=cfg.min_approach_linear_velocity,"day32 approach smooth deceleration active");

// 8. 障碍近距离代价减速
auto o_obs=ctrl.compute_velocity_command(Pose2D{0.5,0.0,0.0},0.4,straight,0.2);
check_true(o_obs.regulated_by_cost&&o_obs.linear_x<0.3,"day32 obstacle proximity slows linear vel");

// 9. 到站停稳 & 航向对齐模式
auto o_done=ctrl.compute_velocity_command(Pose2D{3.95,0.02,0.0},0.1,straight);
check_true(o_done.reached_goal&&o_done.linear_x==0.0&&o_done.angular_z==0.0,"day32 arrival within tolerance stops cleanly");

RppConfig yaw_cfg=cfg;
yaw_cfg.enable_goal_yaw_align=true;
RppController yaw_ctrl(yaw_cfg);
std::vector<Pose2D> goal_yaw_path={{0,0,0},{1,0,pi/2.0}};
auto o_yaw=yaw_ctrl.compute_velocity_command(Pose2D{0.98,0.0,0.0},0.0,goal_yaw_path);
check_true(o_yaw.rotating_to_heading&&!o_yaw.reached_goal&&o_yaw.angular_z>0.0,"day32 yaw align rotates before declaring reached");
auto o_yaw_done=yaw_ctrl.compute_velocity_command(Pose2D{0.98,0.0,pi/2.0},0.0,goal_yaw_path);
check_true(o_yaw_done.reached_goal,"day32 yaw align reaches goal when aligned");
}

void run_day33_tests() {
using namespace day33_se2;
const double pi=3.14159265358979323846;
const double nan=std::numeric_limits<double>::quiet_NaN();

// 1. 角度归一化边界
check_true(near(normalize_angle(0.0),0.0),"day33 normalize 0");
check_true(near(normalize_angle(pi),pi),"day33 normalize +pi");
check_true(near(normalize_angle(-pi),pi),"day33 normalize -pi maps to +pi");
check_true(near(normalize_angle(4.5*pi),0.5*pi),"day33 normalize multi-turn angle");
check_true(normalize_angle(nan)==0.0,"day33 normalize NaN safe");

// 2. 刚体变换复合与求逆
TransformSE2 a{1.5,-2.0,pi/3.0};
TransformSE2 id=compose(a,a.inverse());
check_true(near(id.x,0.0)&&near(id.y,0.0)&&near(id.yaw,0.0),"day33 T * T^-1 == I");

// 3. odom -> base_link -> laser 变换链与反向/跨分支 LCA 查询
TransformChainSE2 chain;
std::string err;
check_true(!chain.set_transform("","base_link",TransformSE2::identity(),&err),"day33 empty parent rejected");
check_true(!chain.set_transform("odom","odom",TransformSE2::identity(),&err),"day33 self loop rejected");
check_true(!chain.set_transform("odom","base_link",TransformSE2{nan,0,0},&err),"day33 NaN tf rejected");

check_true(chain.set_transform("odom","base_link",TransformSE2{2.0,3.0,pi/2.0}),"day33 odom->base_link set");
check_true(chain.set_transform("base_link","laser",TransformSE2{0.5,0.0,0.0}),"day33 base_link->laser set");
check_true(chain.set_transform("base_link","camera",TransformSE2{0.2,0.1,0.0}),"day33 base_link->camera set");
check_true(!chain.set_transform("laser","odom",TransformSE2::identity(),&err),"day33 cycle laser->odom rejected");

TransformSE2 odom_to_laser;
check_true(chain.lookup_transform("odom","laser",odom_to_laser,&err),"day33 lookup odom->laser succeeds");
check_true(near(odom_to_laser.x,2.0)&&near(odom_to_laser.y,3.5)&&near(odom_to_laser.yaw,pi/2.0),"day33 odom->laser pose exact");

TransformSE2 laser_to_odom;
check_true(chain.lookup_transform("laser","odom",laser_to_odom),"day33 inverse lookup laser->odom succeeds");
TransformSE2 chk_id=compose(odom_to_laser,laser_to_odom);
check_true(near(chk_id.x,0.0)&&near(chk_id.y,0.0)&&near(chk_id.yaw,0.0),"day33 forward*inverse equals identity");

Point2D pt_odom;
check_true(chain.transform_point("odom","laser",Point2D{1.0,0.0},pt_odom),"day33 point transform laser->odom");
check_true(near(pt_odom.x,2.0)&&near(pt_odom.y,4.5),"day33 point (1,0) in laser maps to (2,4.5) in odom");

TransformSE2 cam_to_laser;
check_true(chain.lookup_transform("camera","laser",cam_to_laser),"day33 sibling LCA camera->laser succeeds");
check_true(near(cam_to_laser.x,0.3)&&near(cam_to_laser.y,-0.1)&&near(cam_to_laser.yaw,0.0),"day33 sibling transform exact");

check_true(chain.set_transform("island_a","island_b",TransformSE2::identity()),"day33 disconnected island created");
TransformSE2 dummy;
check_true(!chain.lookup_transform("odom","island_b",dummy,&err),"day33 disconnected frames rejected");
check_true(!chain.lookup_transform("odom","missing_frame",dummy,&err),"day33 missing frame rejected");
Point2D bad_pt;
check_true(!chain.transform_point("odom","laser",Point2D{nan,0.0},bad_pt,&err),"day33 NaN point rejected");

// 4. SE(2) 里程计积分与协方差传播
OdomIntegratorSE2 odom;
check_true(!odom.update_twist(0.5,0.0,0.0),"day33 dt=0 rejected");
check_true(!odom.update_twist(0.5,0.0,-0.1),"day33 negative dt rejected");
check_true(!odom.update_twist(0.5,0.0,99.0),"day33 oversized dt rejected");
check_true(!odom.update_twist(nan,0.0,0.1),"day33 NaN velocity rejected");

check_true(odom.reset(TransformSE2::identity(),Covariance3x3::zero()),"day33 odom reset ok");
for(int i=0;i<10;i++) {
check_true(odom.update_twist(0.5,0.0,0.1,0.02,0.01),"day33 straight step ok");
}
check_true(near(odom.pose().x,0.5)&&near(odom.pose().y,0.0)&&near(odom.pose().yaw,0.0),"day33 straight integration 0.5m exact");
check_true(odom.covariance().at(0,0)>0.0&&odom.covariance().at(2,2)>0.0,"day33 covariance grows monotonically");
check_true(odom.covariance().is_symmetric(),"day33 covariance remains symmetric");
check_true(near(odom.total_distance(),0.5)&&odom.step_count()==10,"day33 odometry distance and count exact");

// 四分之一圆弧精确积分与差速轮测试
OdomIntegratorSE2 arc;
const double w_quarter=pi/2.0;
for(int i=0;i<100;i++) {
arc.update_twist(w_quarter,w_quarter,0.01,0.02,0.02);
}
check_true(near(arc.pose().x,1.0,1e-3)&&near(arc.pose().y,1.0,1e-3)&&near(arc.pose().yaw,pi/2.0,1e-4),"day33 midpoint arc reaches (1,1,pi/2)");

OdomIntegratorSE2 diff;
check_true(!diff.update_diff_drive(0.1,0.1,0.0),"day33 zero wheel_base rejected");
check_true(diff.update_diff_drive(0.2,0.2,0.4),"day33 diff drive straight ok");
check_true(near(diff.pose().x,0.2)&&near(diff.pose().yaw,0.0),"day33 diff drive straight pose exact");
check_true(diff.update_diff_drive(0.0,0.2*pi,0.4),"day33 diff drive pivot ok");
check_true(near(diff.pose().yaw,pi/2.0,1e-6),"day33 diff drive pivot turns 90 deg");
}

void run_day34_tests() {
using namespace day34_bt;
Blackboard bb;

// 1. Sequence 节点：记忆 RUNNING 下标
g_seq_calls=0;
SequenceNode seq("TestSeq");
seq.add_child(std::make_shared<ActionNode>("RunTwice",action_running_twice_then_success));
seq.add_child(std::make_shared<ActionNode>("Finish",action_count_success));
check_true(seq.tick(bb)==BtStatus::RUNNING,"day34 sequence yields RUNNING on first tick");
check_true(seq.tick(bb)==BtStatus::RUNNING,"day34 sequence yields RUNNING on second tick");
check_true(seq.tick(bb)==BtStatus::SUCCESS&&g_seq_calls==4,"day34 sequence completes all children on third tick");

// 2. ReactiveSequence：前提失效立即中断
g_cond_flag=true;
g_seq_calls=0;
ReactiveSequenceNode rseq("TestRSeq");
rseq.add_child(std::make_shared<ConditionNode>("CheckFlag",cond_flag_is_true));
rseq.add_child(std::make_shared<ActionNode>("SlowWork",action_running_twice_then_success));
check_true(rseq.tick(bb)==BtStatus::RUNNING,"day34 reactive sequence runs when guard true");
g_cond_flag=false;
check_true(rseq.tick(bb)==BtStatus::FAILURE,"day34 reactive sequence preempts immediately when guard false");

// 3. Fallback 兜底节点
g_seq_calls=0;
FallbackNode fb("TestFb");
fb.add_child(std::make_shared<ActionNode>("Fail1",action_always_fail));
fb.add_child(std::make_shared<ActionNode>("Ok2",action_count_success));
check_true(fb.tick(bb)==BtStatus::SUCCESS&&g_seq_calls==2,"day34 fallback succeeds on second branch");

FallbackNode fb_fail("TestFbFail");
fb_fail.add_child(std::make_shared<ActionNode>("FailA",action_always_fail));
fb_fail.add_child(std::make_shared<ActionNode>("FailB",action_always_fail));
check_true(fb_fail.tick(bb)==BtStatus::FAILURE,"day34 fallback fails when all branches fail");

// 4. Retry 节点：第 3 次成功 + 耗尽失败
g_retry_attempts=0;
RetryNode retry_ok("Retry3",std::make_shared<ActionNode>("Flaky",action_fail_twice_then_success),3);
check_true(retry_ok.tick(bb)==BtStatus::RUNNING,"day34 retry attempt 1 fails -> RUNNING");
check_true(retry_ok.tick(bb)==BtStatus::RUNNING,"day34 retry attempt 2 fails -> RUNNING");
check_true(retry_ok.tick(bb)==BtStatus::SUCCESS&&g_retry_attempts==3,"day34 retry attempt 3 succeeds");

g_retry_attempts=0;
RetryNode retry_exhaust("Retry2",std::make_shared<ActionNode>("AlwaysFail",action_always_fail_retry),2);
check_true(retry_exhaust.tick(bb)==BtStatus::RUNNING,"day34 retry2 attempt 1 -> RUNNING");
check_true(retry_exhaust.tick(bb)==BtStatus::FAILURE&&g_retry_attempts==2,"day34 retry2 exhausted -> FAILURE");

// 5. Inverter 装饰节点
g_cond_flag=true;
InverterNode inv("Inv",std::make_shared<ConditionNode>("Flag",cond_flag_is_true));
check_true(inv.tick(bb)==BtStatus::FAILURE,"day34 inverter flips SUCCESS->FAILURE");
g_cond_flag=false;
check_true(inv.tick(bb)==BtStatus::SUCCESS,"day34 inverter flips FAILURE->SUCCESS");

// 6. ClearCostmap / Spin / BackUp 恢复策略
Blackboard rbb;
ClearCostmapAction clr_no_map("NoMap");
check_true(clr_no_map.tick(rbb)==BtStatus::FAILURE,"day34 clear costmap fails cleanly without costmap");

day31_costmap::CostmapConfig cm_cfg;
cm_cfg.width=20;
cm_cfg.height=20;
cm_cfg.resolution=0.2;
day31_costmap::LayeredCostmap2D cm(cm_cfg);
cm.set_static_cell(1,1,day31_costmap::COST_LETHAL);
cm.mark_obstacle_world(2.0,2.0);
cm.update_master();
rbb.costmap=&cm;
rbb.robot_x=2.0;
rbb.robot_y=2.0;
rbb.clear_window_half_extent=1.0;
auto recovery=build_default_recovery_sequence(1.0,0.30,1.57);
int ticks=0;
BtStatus st=BtStatus::RUNNING;
while(st==BtStatus::RUNNING&&ticks<100) {
st=recovery->tick(rbb);
ticks++;
}
check_true(st==BtStatus::SUCCESS,"day34 full recovery sequence succeeds");
check_true(rbb.clear_costmap_count==1&&rbb.backup_count==1&&rbb.spin_count==1,"day34 all three recovery actions executed once");
check_true(cm.get_static_cost(1,1)==day31_costmap::COST_LETHAL,"day34 clear recovery preserves static walls");

// 后退遇障拒绝倒车
Blackboard block_bb;
block_bb.obstacle_blocking_backup=true;
BackUpRecoveryAction backup_blk("BackUpBlocked",0.3,0.15,0.1,20);
check_true(backup_blk.tick(block_bb)==BtStatus::FAILURE&&block_bb.last_cmd_linear==0.0,"day34 backup blocked fails safely at zero speed");

// Spin 超时保护
Blackboard spin_bb;
SpinRecoveryAction spin_to("SpinTimeout",10.0,0.5,0.1,5);
BtStatus spin_st=BtStatus::RUNNING;
for(int i=0;i<6&&spin_st==BtStatus::RUNNING;i++) {
spin_st=spin_to.tick(spin_bb);
}
check_true(spin_st==BtStatus::FAILURE&&spin_bb.last_cmd_angular==0.0,"day34 spin timeout stops safely with FAILURE");
}

void run_day35_tests() {
using namespace day35_sim;

// 场景 1：非法仿真参数拦截
{
SimConfig bad;
bad.dt=0.0;
auto r=run_closed_loop_navigation(bad);
check_true(!r.valid&&!r.reached_goal,"day35 invalid dt rejected");
}

// 场景 2：幽灵/临时动态障碍卡死 -> BT 触发 ClearCostmap + BackUp + Spin -> 成功到达目标
SimConfig phantom;
phantom.persistent_obstacle=false;
auto r1=run_closed_loop_navigation(phantom);
check_true(r1.valid,"day35 phantom obstacle sim valid");
check_true(r1.recovery_triggers>=1,"day35 phantom obstacle triggered BT recovery");
check_true(r1.clear_costmap_count>=1&&r1.backup_count>=1&&r1.spin_count>=1,"day35 phantom obstacle ran ClearCostmap/BackUp/Spin");
check_true(r1.reached_goal,"day35 phantom obstacle reached goal after recovery");
check_true(r1.final_dist_to_goal<=0.22,"day35 phantom final distance within tolerance");
check_true(!r1.collision_occurred,"day35 phantom sim zero collision");
check_true(r1.yaw_variance>0.0,"day35 covariance propagated during closed loop");
check_true(r1.final_odom_to_laser.is_finite(),"day35 odom->laser TF chain valid at end");
check_true(r1.trace.size()>20,"day35 trace recorded trajectory samples");

// 场景 3：真实静态障碍阻挡 -> ClearCostmap 无法删墙 -> BackUp + Spin + A* 重规划绕障到达目标
SimConfig detour;
detour.persistent_obstacle=true;
detour.max_steps=450;
auto r2=run_closed_loop_navigation(detour);
check_true(r2.valid,"day35 persistent obstacle sim valid");
check_true(r2.recovery_triggers>=1,"day35 persistent obstacle triggered BT recovery");
check_true(r2.replan_count>=1,"day35 persistent obstacle replanned detour path");
check_true(r2.reached_goal,"day35 persistent obstacle detoured and reached goal");
check_true(!r2.collision_occurred,"day35 persistent detour zero collision");
check_true(r2.final_dist_to_goal<=0.22,"day35 persistent detour within goal tolerance");
}

}  // namespace

int main() {
run_day31_tests();
run_day32_tests();
run_day33_tests();
run_day34_tests();
run_day35_tests();
std::cout<<"DAY31_35_UNIT_TESTS: passed="<<g_passed<<" failed="<<g_failed<<std::endl;
return g_failed==0?0:1;
}
