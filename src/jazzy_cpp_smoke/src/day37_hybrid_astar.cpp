#include "jazzy_cpp_smoke/day37_hybrid_astar.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <queue>
#include <utility>

namespace day37_hybrid_astar {

namespace {

constexpr double kPi=3.14159265358979323846;
constexpr double kTwoPi=6.28318530717958647692;

double mod2pi(double theta) {
double r=std::fmod(theta,kTwoPi);
if(r<0.0) {
r+=kTwoPi;
}
return r;
}

bool pose_is_finite(const day32_rpp::Pose2D& p) {
return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.yaw);
}

// 精确圆弧运动学推演（杜绝大步长欧拉误差）
void integrate_arc(
double x,
double y,
double yaw,
int direction,
double curvature,
double abs_len,
double& out_x,
double& out_y,
double& out_yaw
) {
const double signed_s=static_cast<double>(direction)*abs_len;
if(std::fabs(curvature)<1e-9) {
out_x=x+signed_s*std::cos(yaw);
out_y=y+signed_s*std::sin(yaw);
out_yaw=day32_rpp::normalize_angle(yaw);
return;
}
const double dtheta=signed_s*curvature;
const double r=1.0/curvature;
out_x=x+r*(std::sin(yaw+dtheta)-std::sin(yaw));
out_y=y+r*(-std::cos(yaw+dtheta)+std::cos(yaw));
out_yaw=day32_rpp::normalize_angle(yaw+dtheta);
}

AnalyticCscPath compute_dubins_forward_csc(
const day32_rpp::Pose2D& start,
const day32_rpp::Pose2D& goal,
double min_radius,
bool mark_reverse
) {
AnalyticCscPath best;
const double dx=goal.x-start.x;
const double dy=goal.y-start.y;
const double dist=std::hypot(dx,dy);
const double d=dist/min_radius;
const double theta=(dist>1e-9)?std::atan2(dy,dx):start.yaw;
const double alpha=mod2pi(start.yaw-theta);
const double beta=mod2pi(goal.yaw-theta);

const double sa=std::sin(alpha);
const double sb=std::sin(beta);
const double ca=std::cos(alpha);
const double cb=std::cos(beta);
const double c_ab=std::cos(alpha-beta);

auto try_update=[&](CscType type,double t_norm,double p_norm,double q_norm) {
if(!std::isfinite(t_norm)||!std::isfinite(p_norm)||!std::isfinite(q_norm)) {
return;
}
if(t_norm<0.0||p_norm<0.0||q_norm<0.0) {
return;
}
const double len=(t_norm+p_norm+q_norm)*min_radius;
if(!best.valid||len<best.total_length) {
best.valid=true;
best.reverse=mark_reverse;
best.type=type;
best.seg_t=t_norm*min_radius;
best.seg_p=p_norm*min_radius;
best.seg_q=q_norm*min_radius;
best.total_length=len;
best.min_radius=min_radius;
}
};

// 1. LSL
{
const double tmp0=d+sa-sb;
const double p_sq=2.0+d*d-2.0*c_ab+2.0*d*(sa-sb);
if(p_sq>=0.0) {
const double tmp1=std::atan2(cb-ca,tmp0);
const double t=mod2pi(-alpha+tmp1);
const double p=std::sqrt(p_sq);
const double q=mod2pi(beta-tmp1);
try_update(CscType::LSL,t,p,q);
}
}
// 2. RSR
{
const double tmp0=d-sa+sb;
const double p_sq=2.0+d*d-2.0*c_ab+2.0*d*(sb-sa);
if(p_sq>=0.0) {
const double tmp1=std::atan2(ca-cb,tmp0);
const double t=mod2pi(alpha-tmp1);
const double p=std::sqrt(p_sq);
const double q=mod2pi(-beta+tmp1);
try_update(CscType::RSR,t,p,q);
}
}
// 3. LSR
{
const double p_sq=-2.0+d*d+2.0*c_ab+2.0*d*(sa+sb);
if(p_sq>=0.0) {
const double p=std::sqrt(p_sq);
const double tmp2=std::atan2(-ca-cb,d+sa+sb)-std::atan2(-2.0,p);
const double t=mod2pi(-alpha+tmp2);
const double q=mod2pi(-mod2pi(beta)+tmp2);
try_update(CscType::LSR,t,p,q);
}
}
// 4. RSL
{
const double p_sq=d*d-2.0+2.0*c_ab-2.0*d*(sa+sb);
if(p_sq>=0.0) {
const double p=std::sqrt(p_sq);
const double tmp2=std::atan2(ca+cb,d-sa-sb)-std::atan2(2.0,p);
const double t=mod2pi(alpha-tmp2);
const double q=mod2pi(beta-tmp2);
try_update(CscType::RSL,t,p,q);
}
}

return best;
}

void seg_curvatures(
CscType type,
double min_radius,
double& k1,
double& k2,
double& k3
) {
const double k_pos=1.0/min_radius;
const double k_neg=-k_pos;
k2=0.0;
switch(type) {
case CscType::LSL:
k1=k_pos;
k3=k_pos;
break;
case CscType::RSR:
k1=k_neg;
k3=k_neg;
break;
case CscType::LSR:
k1=k_pos;
k3=k_neg;
break;
case CscType::RSL:
k1=k_neg;
k3=k_pos;
break;
}
}

struct NodeRecord {
double x=0.0;
double y=0.0;
double yaw=0.0;
int direction=1;
double curvature=0.0;
double g=0.0;
int parent=-1;
};

struct QueueItem {
int node_id=0;
double f=0.0;
};

struct QueueGreater {
bool operator()(
const QueueItem& a,
const QueueItem& b
) const {
return a.f>b.f;
}
};

}  // namespace

AnalyticCscPath compute_shortest_csc(
const day32_rpp::Pose2D& start,
const day32_rpp::Pose2D& goal,
double min_turning_radius,
bool allow_reverse
) {
AnalyticCscPath empty;
if(!pose_is_finite(start)||!pose_is_finite(goal)) {
return empty;
}
if(!std::isfinite(min_turning_radius)||min_turning_radius<=0.0) {
return empty;
}
AnalyticCscPath best=compute_dubins_forward_csc(start,goal,min_turning_radius,false);
if(allow_reverse) {
// 将前后朝向各翻转 pi 后执行前进 Dubins 等价于全段倒车 Reeds-Shepp CSC
const day32_rpp::Pose2D rev_start{start.x,start.y,day32_rpp::normalize_angle(start.yaw+kPi)};
const day32_rpp::Pose2D rev_goal{goal.x,goal.y,day32_rpp::normalize_angle(goal.yaw+kPi)};
const AnalyticCscPath rev=compute_dubins_forward_csc(rev_start,rev_goal,min_turning_radius,true);
if(rev.valid&&(!best.valid||rev.total_length<best.total_length)) {
best=rev;
}
}
return best;
}

std::vector<HybridPose> sample_csc_path(
const day32_rpp::Pose2D& start,
const AnalyticCscPath& csc,
double sample_step
) {
std::vector<HybridPose> poses;
if(!csc.valid||!pose_is_finite(start)||csc.min_radius<=0.0) {
return poses;
}
const double step=(std::isfinite(sample_step)&&sample_step>0.01)?sample_step:0.12;
const int dir=csc.reverse?-1:1;

double k1=0.0;
double k2=0.0;
double k3=0.0;
seg_curvatures(csc.type,csc.min_radius,k1,k2,k3);
// 反向倒车时 ds 为负，欲使航向变化等价于正向反转 pi 后的曲率符号，需取相反曲率
if(csc.reverse) {
k1=-k1;
k3=-k3;
}

const double seg_lens[3]={csc.seg_t,csc.seg_p,csc.seg_q};
const double seg_ks[3]={k1,k2,k3};

double x=start.x;
double y=start.y;
double yaw=day32_rpp::normalize_angle(start.yaw);
poses.push_back(HybridPose{x,y,yaw,dir,seg_ks[0]});

for(int s=0;s<3;s++) {
const double len=seg_lens[s];
if(len<=1e-9) {
continue;
}
const double curv=seg_ks[s];
const int n_steps=std::max(1,static_cast<int>(std::ceil(len/step)));
const double ds=len/static_cast<double>(n_steps);
for(int i=0;i<n_steps;i++) {
double nx=0.0;
double ny=0.0;
double nyaw=0.0;
integrate_arc(x,y,yaw,dir,curv,ds,nx,ny,nyaw);
x=nx;
y=ny;
yaw=nyaw;
poses.push_back(HybridPose{x,y,yaw,dir,curv});
}
}
return poses;
}

bool verify_path_kinematics(
const std::vector<HybridPose>& path,
double min_turning_radius,
double curvature_tol
) {
if(path.empty()||!std::isfinite(min_turning_radius)||min_turning_radius<=0.0) {
return false;
}
const double max_k=(1.0/min_turning_radius)+std::max(0.0,curvature_tol);
for(const auto& p:path) {
if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.yaw)||!std::isfinite(p.curvature)) {
return false;
}
if(p.direction!=1&&p.direction!=-1) {
return false;
}
if(std::fabs(p.curvature)>max_k) {
return false;
}
}
return true;
}

std::vector<day32_rpp::Pose2D> to_rpp_path(const std::vector<HybridPose>& hybrid_path) {
std::vector<day32_rpp::Pose2D> out;
out.reserve(hybrid_path.size());
for(const auto& p:hybrid_path) {
out.push_back(day32_rpp::Pose2D{p.x,p.y,p.yaw});
}
return out;
}

HybridAStarPlanner::HybridAStarPlanner(const HybridAStarConfig& config)
: cfg_(config) {
valid_=validate_config(cfg_);
}

bool HybridAStarPlanner::validate_config(const HybridAStarConfig& cfg) {
if(!std::isfinite(cfg.min_turning_radius)||cfg.min_turning_radius<=0.05) {
last_error_="最小转弯半径非法（需 > 0.05 m）";
return false;
}
if(cfg.num_heading_bins<8||cfg.num_heading_bins>72) {
last_error_="朝向离散桶数需在 [8, 72] 范围内";
return false;
}
if(!std::isfinite(cfg.step_length)||cfg.step_length<=0.05||cfg.step_length>2.0) {
last_error_="单步弧长非法";
return false;
}
if(!std::isfinite(cfg.reverse_penalty)||cfg.reverse_penalty<1.0||
!std::isfinite(cfg.direction_change_penalty)||cfg.direction_change_penalty<0.0||
!std::isfinite(cfg.steering_penalty)||cfg.steering_penalty<0.0||
!std::isfinite(cfg.costmap_weight)||cfg.costmap_weight<0.0) {
last_error_="搜索代价惩罚参数非法";
return false;
}
if(!std::isfinite(cfg.goal_xy_tolerance)||cfg.goal_xy_tolerance<=0.0||
!std::isfinite(cfg.goal_yaw_tolerance)||cfg.goal_yaw_tolerance<=0.0||
cfg.max_expansions<=0||cfg.analytic_expansion_interval<=0) {
last_error_="终点容差或展开上限参数非法";
return false;
}
last_error_.clear();
return true;
}

bool HybridAStarPlanner::is_valid() const {
return valid_;
}

const std::string& HybridAStarPlanner::last_error() const {
return last_error_;
}

const HybridAStarConfig& HybridAStarPlanner::config() const {
return cfg_;
}

int HybridAStarPlanner::yaw_to_bin(double yaw) const {
const double wrapped=mod2pi(day32_rpp::normalize_angle(yaw));
const double bin_w=kTwoPi/static_cast<double>(cfg_.num_heading_bins);
int bin=static_cast<int>(std::floor(wrapped/bin_w));
if(bin<0) {
bin=0;
}
if(bin>=cfg_.num_heading_bins) {
bin=cfg_.num_heading_bins-1;
}
return bin;
}

bool HybridAStarPlanner::check_arc_collision_free(
const day31_costmap::LayeredCostmap2D& costmap,
double x,
double y,
double yaw,
int direction,
double curvature,
double arc_length,
double& cost_accum_out
) const {
cost_accum_out=0.0;
const double sample_res=std::max(0.05,costmap.config().resolution*0.5);
const int n_sub=std::max(2,static_cast<int>(std::ceil(arc_length/sample_res)));
const double ds=arc_length/static_cast<double>(n_sub);

for(int i=1;i<=n_sub;i++) {
double px=0.0;
double py=0.0;
double pyaw=0.0;
integrate_arc(x,y,yaw,direction,curvature,ds*static_cast<double>(i),px,py,pyaw);
const std::uint8_t c=costmap.get_cost_world(px,py);
if(c>=day31_costmap::COST_INSCRIBED) {
return false;
}
cost_accum_out+=static_cast<double>(c)/static_cast<double>(day31_costmap::COST_MAX_INFLATED);
}
cost_accum_out/=static_cast<double>(n_sub);
return true;
}

bool HybridAStarPlanner::check_poses_collision_free(
const day31_costmap::LayeredCostmap2D& costmap,
const std::vector<HybridPose>& poses,
bool skip_endpoints
) const {
if(poses.empty()) {
return false;
}
const std::size_t begin_idx=skip_endpoints?1:0;
const std::size_t end_idx=(skip_endpoints&&poses.size()>1)?(poses.size()-1):poses.size();
for(std::size_t i=begin_idx;i<end_idx;i++) {
if(!costmap.is_footprint_safe(poses[i].x,poses[i].y)) {
return false;
}
}
return true;
}

HybridPlanResult HybridAStarPlanner::plan(
const day31_costmap::LayeredCostmap2D& costmap,
const day32_rpp::Pose2D& start,
const day32_rpp::Pose2D& goal
) const {
HybridPlanResult result;
if(!valid_) {
result.reason=last_error_;
return result;
}
if(!costmap.is_valid()) {
result.reason="代价地图非法";
return result;
}
if(!pose_is_finite(start)||!pose_is_finite(goal)) {
result.reason="起终点包含 NaN/Inf";
return result;
}
int smx=0;
int smy=0;
int gmx=0;
int gmy=0;
if(!costmap.world_to_map(start.x,start.y,smx,smy)||
!costmap.world_to_map(goal.x,goal.y,gmx,gmy)) {
result.reason="起终点超出代价地图边界";
return result;
}
if(!costmap.is_footprint_safe(start.x,start.y)||!costmap.is_footprint_safe(goal.x,goal.y)) {
result.reason="起终点位于障碍/内切/未知高危区";
return result;
}

result.valid=true;

// 若起终点已在容差内，直接返回单点路径
const double start_goal_dist=std::hypot(goal.x-start.x,goal.y-start.y);
const double start_goal_yaw=std::fabs(day32_rpp::normalize_angle(goal.yaw-start.yaw));
if(start_goal_dist<=cfg_.goal_xy_tolerance&&start_goal_yaw<=cfg_.goal_yaw_tolerance) {
result.success=true;
result.path.push_back(HybridPose{start.x,start.y,day32_rpp::normalize_angle(start.yaw),1,0.0});
result.reason="起点已在目标容差内";
return result;
}

// 优先尝试一次直接 CSC 解析连接（空旷或简单场景立即得平滑最短圆弧路径）
const double csc_sample=std::max(0.06,costmap.config().resolution*0.5);
{
const AnalyticCscPath direct=compute_shortest_csc(start,goal,cfg_.min_turning_radius,cfg_.allow_reverse);
if(direct.valid) {
std::vector<HybridPose> csc_poses=sample_csc_path(start,direct,csc_sample);
if(check_poses_collision_free(costmap,csc_poses,false)) {
result.success=true;
result.used_analytic_expansion=true;
result.path_length=direct.total_length;
for(const auto& p:csc_poses) {
if(std::fabs(p.curvature)>result.max_abs_curvature) {
result.max_abs_curvature=std::fabs(p.curvature);
}
}
result.path=std::move(csc_poses);
result.reason="直接解析 CSC 曲线成功连接起终点";
return result;
}
}
}

const int w=costmap.width();
const int h=costmap.height();
const int bins=cfg_.num_heading_bins;
const std::size_t state_count=static_cast<std::size_t>(w)*static_cast<std::size_t>(h)*static_cast<std::size_t>(bins);

auto state_index=[&](int mx,int my,int yaw_bin)->std::size_t {
return (static_cast<std::size_t>(my)*static_cast<std::size_t>(w)+static_cast<std::size_t>(mx))
*static_cast<std::size_t>(bins)+static_cast<std::size_t>(yaw_bin);
};

std::vector<double> best_g(state_count,std::numeric_limits<double>::infinity());
std::vector<std::uint8_t> closed(state_count,0);
std::vector<NodeRecord> nodes;
nodes.reserve(static_cast<std::size_t>(std::min(cfg_.max_expansions,4096)));

std::priority_queue<QueueItem,std::vector<QueueItem>,QueueGreater> open;

const double k_max=1.0/cfg_.min_turning_radius;
struct Primitive {
int dir;
double curv;
};
std::vector<Primitive> primitives;
primitives.push_back(Primitive{1,0.0});
primitives.push_back(Primitive{1,k_max});
primitives.push_back(Primitive{1,-k_max});
if(cfg_.allow_reverse) {
primitives.push_back(Primitive{-1,0.0});
primitives.push_back(Primitive{-1,k_max});
primitives.push_back(Primitive{-1,-k_max});
}

auto compute_heuristic=[&](double x,double y,double yaw)->double {
const double euclid=std::hypot(goal.x-x,goal.y-y);
const AnalyticCscPath csc=compute_shortest_csc(
day32_rpp::Pose2D{x,y,yaw},
goal,
cfg_.min_turning_radius,
cfg_.allow_reverse
);
return csc.valid?std::max(euclid,csc.total_length):euclid;
};

NodeRecord root;
root.x=start.x;
root.y=start.y;
root.yaw=day32_rpp::normalize_angle(start.yaw);
root.direction=1;
root.curvature=0.0;
root.g=0.0;
root.parent=-1;
nodes.push_back(root);

const std::size_t root_state=state_index(smx,smy,yaw_to_bin(root.yaw));
best_g[root_state]=0.0;
open.push(QueueItem{0,compute_heuristic(root.x,root.y,root.yaw)});

int found_node_id=-1;
std::vector<HybridPose> analytic_tail;

while(!open.empty()&&result.expanded_nodes<cfg_.max_expansions) {
const QueueItem top=open.top();
open.pop();
const NodeRecord cur=nodes[static_cast<std::size_t>(top.node_id)];

int cmx=0;
int cmy=0;
if(!costmap.world_to_map(cur.x,cur.y,cmx,cmy)) {
continue;
}
const std::size_t cstate=state_index(cmx,cmy,yaw_to_bin(cur.yaw));
if(closed[cstate]!=0) {
continue;
}
closed[cstate]=1;
result.expanded_nodes++;

// 检查是否已进入目标位姿容差
const double dist_to_goal=std::hypot(goal.x-cur.x,goal.y-cur.y);
const double yaw_err=std::fabs(day32_rpp::normalize_angle(goal.yaw-cur.yaw));
if(dist_to_goal<=cfg_.goal_xy_tolerance&&yaw_err<=cfg_.goal_yaw_tolerance) {
found_node_id=top.node_id;
break;
}

// 周期性尝试解析 CSC 直连终点，确保末端朝向精准且消除栅格锯齿
if((result.expanded_nodes%cfg_.analytic_expansion_interval)==0||dist_to_goal<cfg_.min_turning_radius*2.5) {
const AnalyticCscPath csc=compute_shortest_csc(
day32_rpp::Pose2D{cur.x,cur.y,cur.yaw},
goal,
cfg_.min_turning_radius,
cfg_.allow_reverse
);
if(csc.valid) {
std::vector<HybridPose> tail=sample_csc_path(
day32_rpp::Pose2D{cur.x,cur.y,cur.yaw},
csc,
csc_sample
);
if(check_poses_collision_free(costmap,tail,true)) {
found_node_id=top.node_id;
analytic_tail=std::move(tail);
result.used_analytic_expansion=true;
break;
}
}
}

for(const auto& prim:primitives) {
double nx=0.0;
double ny=0.0;
double nyaw=0.0;
integrate_arc(cur.x,cur.y,cur.yaw,prim.dir,prim.curv,cfg_.step_length,nx,ny,nyaw);

int nmx=0;
int nmy=0;
if(!costmap.world_to_map(nx,ny,nmx,nmy)) {
continue;
}
const std::size_t nstate=state_index(nmx,nmy,yaw_to_bin(nyaw));
if(closed[nstate]!=0) {
continue;
}

double avg_cost_norm=0.0;
if(!check_arc_collision_free(costmap,cur.x,cur.y,cur.yaw,prim.dir,prim.curv,cfg_.step_length,avg_cost_norm)) {
continue;
}

double step_cost=cfg_.step_length;
if(prim.dir<0) {
step_cost*=cfg_.reverse_penalty;
}
if(top.node_id!=0&&prim.dir!=cur.direction) {
step_cost+=cfg_.direction_change_penalty;
}
if(std::fabs(prim.curv)>1e-9) {
step_cost+=cfg_.steering_penalty*cfg_.step_length;
}
step_cost+=cfg_.costmap_weight*avg_cost_norm*cfg_.step_length;

const double tentative_g=cur.g+step_cost;
if(tentative_g<best_g[nstate]) {
best_g[nstate]=tentative_g;
NodeRecord child;
child.x=nx;
child.y=ny;
child.yaw=nyaw;
child.direction=prim.dir;
child.curvature=prim.curv;
child.g=tentative_g;
child.parent=top.node_id;
const int cid=static_cast<int>(nodes.size());
nodes.push_back(child);
open.push(QueueItem{cid,tentative_g+compute_heuristic(nx,ny,nyaw)});
}
}
}

if(found_node_id<0) {
result.reason="达到展开上限或无可行运动学路径";
return result;
}

// 回溯路径并拼接解析尾段
std::vector<HybridPose> rev_path;
int cur_id=found_node_id;
while(cur_id>=0) {
const NodeRecord& nd=nodes[static_cast<std::size_t>(cur_id)];
rev_path.push_back(HybridPose{nd.x,nd.y,nd.yaw,nd.direction,nd.curvature});
cur_id=nd.parent;
}
std::reverse(rev_path.begin(),rev_path.end());

if(!analytic_tail.empty()) {
// 首点与 found_node_id 重合，从下标 1 开始拼接
for(std::size_t i=1;i<analytic_tail.size();i++) {
rev_path.push_back(analytic_tail[i]);
}
}

// 统计路径长度、换向次数与最大曲率
double total_len=0.0;
double max_k=0.0;
int dir_changes=0;
for(std::size_t i=0;i<rev_path.size();i++) {
if(std::fabs(rev_path[i].curvature)>max_k) {
max_k=std::fabs(rev_path[i].curvature);
}
if(i>0) {
total_len+=std::hypot(rev_path[i].x-rev_path[i-1].x,rev_path[i].y-rev_path[i-1].y);
if(rev_path[i].direction!=rev_path[i-1].direction) {
dir_changes++;
}
}
}

result.success=true;
result.path_length=total_len;
result.max_abs_curvature=max_k;
result.direction_changes=dir_changes;
result.path=std::move(rev_path);
result.reason=result.used_analytic_expansion?"Hybrid A* 搜索 + 解析 CSC 收尾成功":"Hybrid A* 搜索成功";
return result;
}

}  // namespace day37_hybrid_astar
