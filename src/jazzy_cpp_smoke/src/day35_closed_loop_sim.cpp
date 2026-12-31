#include "jazzy_cpp_smoke/day35_closed_loop_sim.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>

namespace day35_sim {

namespace {

struct AStarNode {
int idx=0;
double f=0.0;
};

struct AStarGreater {
bool operator()(
const AStarNode& a,
const AStarNode& b
) const {
return a.f>b.f;
}
};

// 辅助条件函数（遵循普通函数风格）：当小车未卡死且未到站时继续走正常导航分支
bool not_stuck_condition(day34_bt::Blackboard& bb) {
return !bb.stuck_detected;
}

// 辅助恢复标记完成函数：置 recovery_succeeded=true
day34_bt::BtStatus mark_recovery_done(day34_bt::Blackboard& bb) {
bb.recovery_succeeded=true;
bb.record("RecoveryDone: 本轮恢复动作全部成功");
return day34_bt::BtStatus::SUCCESS;
}

// 构造包含 3 个物理障碍点的方形区域
void stamp_obstacle_box(
day31_costmap::LayeredCostmap2D& costmap,
double cx,
double cy,
double half_ext,
bool as_static
) {
const double res=costmap.config().resolution;
for(double y=cy-half_ext;y<=cy+half_ext+1e-9;y+=res) {
for(double x=cx-half_ext;x<=cx+half_ext+1e-9;x+=res) {
int mx=0;
int my=0;
if(costmap.world_to_map(x,y,mx,my)) {
if(as_static) {
costmap.set_static_cell(mx,my,day31_costmap::COST_LETHAL);
} else {
costmap.mark_obstacle_cell(mx,my);
}
}
}
}
costmap.update_master();
}

// 探查小车前方是否被高代价障碍挡住
double probe_forward_obstacle_dist(
const day31_costmap::LayeredCostmap2D& costmap,
const day33_se2::TransformSE2& pose,
double max_range
) {
const double step=costmap.config().resolution*0.5;
const double c=std::cos(pose.yaw);
const double s=std::sin(pose.yaw);
for(double d=step;d<=max_range+1e-9;d+=step) {
const double wx=pose.x+d*c;
const double wy=pose.y+d*s;
if(!costmap.is_footprint_safe(wx,wy)) {
return d;
}
}
return max_range;
}

// 简单的路径后处理：保持关键拐点，减少过度密集的锯齿点
std::vector<day32_rpp::Pose2D> simplify_path_yaw(std::vector<day32_rpp::Pose2D> raw) {
for(std::size_t i=0;i<raw.size();i++) {
if(i+1<raw.size()) {
raw[i].yaw=std::atan2(raw[i+1].y-raw[i].y,raw[i+1].x-raw[i].x);
} else if(i>0) {
raw[i].yaw=raw[i-1].yaw;
}
}
return raw;
}

}  // namespace

bool plan_path_astar(
const day31_costmap::LayeredCostmap2D& costmap,
const day32_rpp::Pose2D& start,
const day32_rpp::Pose2D& goal,
std::vector<day32_rpp::Pose2D>& out_path
) {
out_path.clear();
if(!costmap.is_valid()) {
return false;
}
int sx=0;
int sy=0;
int gx=0;
int gy=0;
if(!costmap.world_to_map(start.x,start.y,sx,sy)||!costmap.world_to_map(goal.x,goal.y,gx,gy)) {
return false;
}
const int w=costmap.width();
const int h=costmap.height();
const int total=w*h;
const int start_idx=sy*w+sx;
const int goal_idx=gy*w+gx;

std::vector<double> g_score(static_cast<std::size_t>(total),std::numeric_limits<double>::infinity());
std::vector<int> parent(static_cast<std::size_t>(total),-1);
std::vector<std::uint8_t> closed(static_cast<std::size_t>(total),0);
std::priority_queue<AStarNode,std::vector<AStarNode>,AStarGreater> open;

g_score[static_cast<std::size_t>(start_idx)]=0.0;
open.push(AStarNode{start_idx,std::hypot(static_cast<double>(gx-sx),static_cast<double>(gy-sy))});

static const int kDx[8]={1,-1,0,0,1,1,-1,-1};
static const int kDy[8]={0,0,1,-1,1,-1,1,-1};
static const double kStep[8]={1.0,1.0,1.0,1.0,1.41421356,1.41421356,1.41421356,1.41421356};

bool found=false;
while(!open.empty()) {
const AStarNode cur=open.top();
open.pop();
const std::size_t cidx=static_cast<std::size_t>(cur.idx);
if(closed[cidx]!=0) {
continue;
}
closed[cidx]=1;
if(cur.idx==goal_idx) {
found=true;
break;
}
const int cx=cur.idx%w;
const int cy=cur.idx/w;
for(int k=0;k<8;k++) {
const int nx=cx+kDx[k];
const int ny=cy+kDy[k];
if(!costmap.in_bounds(nx,ny)) {
continue;
}
const int nidx=ny*w+nx;
const std::size_t nsz=static_cast<std::size_t>(nidx);
if(closed[nsz]!=0) {
continue;
}
const std::uint8_t cell_cost=costmap.get_cost_cell(nx,ny);
// 终点和起点允许高代价容错，其余栅格必须避开内切/致命障碍
if(nidx!=goal_idx&&nidx!=start_idx&&cell_cost>=day31_costmap::COST_INSCRIBED) {
continue;
}
const double penalty=static_cast<double>(cell_cost)/60.0;
const double tentative=g_score[cidx]+kStep[k]+penalty;
if(tentative<g_score[nsz]) {
g_score[nsz]=tentative;
parent[nsz]=cur.idx;
const double h_val=std::hypot(static_cast<double>(gx-nx),static_cast<double>(gy-ny));
open.push(AStarNode{nidx,tentative+h_val});
}
}
}

if(!found) {
return false;
}
std::vector<day32_rpp::Pose2D> rev;
int cur=goal_idx;
while(cur!=-1) {
const int cx=cur%w;
const int cy=cur/w;
double wx=0.0;
double wy=0.0;
costmap.map_to_world(cx,cy,wx,wy);
rev.push_back(day32_rpp::Pose2D{wx,wy,0.0});
if(cur==start_idx) {
break;
}
cur=parent[static_cast<std::size_t>(cur)];
}
std::reverse(rev.begin(),rev.end());
rev.back().x=goal.x;
rev.back().y=goal.y;
out_path=simplify_path_yaw(std::move(rev));
return true;
}

SimResult run_closed_loop_navigation(const SimConfig& config) {
SimResult result;
if(config.dt<=0.0||config.max_steps<=0||config.stuck_window_steps<=0) {
result.reason="仿真参数非法";
return result;
}

// 1. 初始化 Day 31 分层 2D 代价地图
day31_costmap::CostmapConfig cm_cfg;
cm_cfg.width=config.map_width;
cm_cfg.height=config.map_height;
cm_cfg.resolution=config.resolution;
cm_cfg.origin_x=0.0;
cm_cfg.origin_y=0.0;
cm_cfg.inscribed_radius=0.25;
cm_cfg.inflation_radius=0.65;
cm_cfg.cost_scaling_factor=4.0;
day31_costmap::LayeredCostmap2D costmap(cm_cfg);
if(!costmap.is_valid()) {
result.reason="代价地图初始化失败: "+costmap.last_error();
return result;
}
// 四周建立静态边界墙（防止越界）
for(int x=0;x<cm_cfg.width;x++) {
costmap.set_static_cell(x,0,day31_costmap::COST_LETHAL);
costmap.set_static_cell(x,cm_cfg.height-1,day31_costmap::COST_LETHAL);
}
for(int y=0;y<cm_cfg.height;y++) {
costmap.set_static_cell(0,y,day31_costmap::COST_LETHAL);
costmap.set_static_cell(cm_cfg.width-1,y,day31_costmap::COST_LETHAL);
}
costmap.update_master();

// 2. 初始化 Day 32 RPP 控制器
day32_rpp::RppConfig rpp_cfg;
rpp_cfg.desired_linear_vel=0.55;
rpp_cfg.min_linear_vel=0.05;
rpp_cfg.max_angular_vel=1.2;
rpp_cfg.min_lookahead_dist=0.45;
rpp_cfg.max_lookahead_dist=1.0;
rpp_cfg.approach_velocity_scaling_dist=0.8;
rpp_cfg.goal_tolerance=0.18;
day32_rpp::RppController rpp(rpp_cfg);
if(!rpp.is_valid()) {
result.reason="RPP 控制器初始化失败: "+rpp.last_error();
return result;
}

// 3. 初始化 Day 33 里程计积分器与 TF 链（odom -> base_link -> laser）
day33_se2::OdomIntegratorSE2 odom;
odom.reset(day33_se2::TransformSE2{config.start_x,config.start_y,config.start_yaw});
day33_se2::TransformChainSE2 tf_chain;
tf_chain.set_transform("base_link","laser",day33_se2::TransformSE2{0.18,0.0,0.0});
tf_chain.set_transform("odom","base_link",odom.pose());

// 4. 初始化 Day 34 行为树（Fallback: 正常导航条件 / 恢复子树）
day34_bt::Blackboard bb;
bb.costmap=&costmap;
bb.clear_window_half_extent=2.2;
auto nav_ok=std::make_shared<day34_bt::ConditionNode>("NotStuck",not_stuck_condition);
auto recovery_seq=std::make_shared<day34_bt::SequenceNode>("RecoveryWithFlag");
recovery_seq->add_child(day34_bt::build_default_recovery_sequence(2.2,0.25,1.5707963267948966));
recovery_seq->add_child(std::make_shared<day34_bt::ActionNode>("MarkRecoveryDone",mark_recovery_done));
auto root_bt=std::make_shared<day34_bt::FallbackNode>("Nav2Root");
root_bt->add_child(nav_ok);
root_bt->add_child(recovery_seq);

// 5. 初始全局路径规划
const day32_rpp::Pose2D goal_pose{config.goal_x,config.goal_y,0.0};
std::vector<day32_rpp::Pose2D> path;
if(!plan_path_astar(
costmap,
day32_rpp::Pose2D{config.start_x,config.start_y,config.start_yaw},
goal_pose,
path
)) {
result.reason="初始 A* 路径规划失败";
return result;
}

result.valid=true;
double last_linear=0.0;
double progress_anchor_x=config.start_x;
double progress_anchor_y=config.start_y;
int stuck_counter=0;
bool obstacle_injected=false;
bool recovery_active=false;

for(int step=1;step<=config.max_steps;step++) {
const auto cur_pose=odom.pose();
bb.robot_x=cur_pose.x;
bb.robot_y=cur_pose.y;
bb.robot_yaw=cur_pose.yaw;

// 中途注入障碍物以模拟突发卡死场景
if(config.inject_dynamic_obstacle&&!obstacle_injected&&step==config.inject_step) {
stamp_obstacle_box(
costmap,
config.obstacle_x,
config.obstacle_y,
config.obstacle_half_extent,
config.persistent_obstacle
);
obstacle_injected=true;
bb.record("Sim: 已注入阻塞障碍物");
}

// 驱动行为树判定处于正常导航还是恢复态
const auto bt_status=root_bt->tick(bb);
double cmd_v=0.0;
double cmd_w=0.0;
std::string note;

if(bb.stuck_detected) {
recovery_active=true;
cmd_v=bb.last_cmd_linear;
cmd_w=bb.last_cmd_angular;
note="BT恢复动作执行中";
if(bt_status==day34_bt::BtStatus::SUCCESS&&bb.recovery_succeeded) {
// 恢复完成：重置卡死标志，并立即用最新 Costmap 重规划绕障或直行路径
bb.stuck_detected=false;
bb.recovery_succeeded=false;
recovery_active=false;
stuck_counter=0;
progress_anchor_x=cur_pose.x;
progress_anchor_y=cur_pose.y;
std::vector<day32_rpp::Pose2D> new_path;
if(plan_path_astar(
costmap,
day32_rpp::Pose2D{cur_pose.x,cur_pose.y,cur_pose.yaw},
goal_pose,
new_path
)) {
path=std::move(new_path);
result.replan_count++;
note="恢复完成并成功重规划";
}
}
} else {
// 正常 RPP 跟踪前先做雷达前向净空检测
const double fwd_clear=probe_forward_obstacle_dist(costmap,cur_pose,0.95);
if(fwd_clear<=0.35) {
// 前方受阻安全刹停，累积卡死计数器触发 BT 恢复
cmd_v=0.0;
cmd_w=0.0;
note="前方障碍阻塞，等待判定卡死";
} else {
const auto cmd=rpp.compute_velocity_command(
day32_rpp::Pose2D{cur_pose.x,cur_pose.y,cur_pose.yaw},
last_linear,
path,
fwd_clear
);
if(cmd.reached_goal) {
result.reached_goal=true;
result.total_steps=step;
result.trace.push_back(SimSample{step,cur_pose.x,cur_pose.y,cur_pose.yaw,0.0,0.0,false,"到达目标点"});
result.reason="闭环导航成功到达目标点";
break;
}
if(cmd.valid) {
cmd_v=cmd.linear_x;
cmd_w=cmd.angular_z;
note=cmd.reason;
}
}

// 卡死窗口判定：若连续 stuck_window_steps 拍位移过小，则触发 BT 恢复
const double moved=std::hypot(cur_pose.x-progress_anchor_x,cur_pose.y-progress_anchor_y);
if(moved>=config.stuck_progress_threshold) {
progress_anchor_x=cur_pose.x;
progress_anchor_y=cur_pose.y;
stuck_counter=0;
} else {
stuck_counter++;
if(stuck_counter>=config.stuck_window_steps) {
bb.stuck_detected=true;
bb.recovery_succeeded=false;
bb.total_recovery_triggers++;
stuck_counter=0;
root_bt->reset();
// 备份恢复动作前检查后方净空
const double back_x=cur_pose.x-0.35*std::cos(cur_pose.yaw);
const double back_y=cur_pose.y-0.35*std::sin(cur_pose.yaw);
bb.obstacle_blocking_backup=!costmap.is_footprint_safe(back_x,back_y);
note="触发卡死检测，进入 BT 恢复子树";
}
}
}

// 更新里程计与 odom -> base_link -> laser 变换链
odom.update_twist(cmd_v,cmd_w,config.dt);
tf_chain.set_transform("odom","base_link",odom.pose());
last_linear=cmd_v;

// 碰撞安全监测：检查机器人中心是否撞入致命障碍
if(costmap.get_cost_world(odom.pose().x,odom.pose().y)==day31_costmap::COST_LETHAL) {
result.collision_occurred=true;
}

result.total_steps=step;
result.trace.push_back(SimSample{step,odom.pose().x,odom.pose().y,odom.pose().yaw,cmd_v,cmd_w,recovery_active,note});
}

result.final_pose=odom.pose();
result.final_dist_to_goal=std::hypot(goal_pose.x-odom.pose().x,goal_pose.y-odom.pose().y);
result.total_distance=odom.total_distance();
result.yaw_variance=odom.covariance().at(2,2);
result.recovery_triggers=bb.total_recovery_triggers;
result.clear_costmap_count=bb.clear_costmap_count;
result.spin_count=bb.spin_count;
result.backup_count=bb.backup_count;
tf_chain.lookup_transform("odom","laser",result.final_odom_to_laser);
if(!result.reached_goal&&result.reason.empty()) {
result.reason="达到最大仿真步数仍未到达目标";
}
return result;
}

}  // namespace day35_sim
