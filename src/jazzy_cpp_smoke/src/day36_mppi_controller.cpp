#include "jazzy_cpp_smoke/day36_mppi_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace day36_mppi {

namespace {

constexpr double kPi=3.14159265358979323846;
constexpr double kTwoPi=6.28318530717958647692;

double clamp_double(
double val,
double lo,
double hi
) {
if(val<lo) {
return lo;
}
if(val>hi) {
return hi;
}
return val;
}

bool pose_is_finite(const day32_rpp::Pose2D& p) {
return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.yaw);
}

}  // namespace

FixedRng::FixedRng(std::uint64_t seed)
: state_(seed==0ULL?0x9E3779B97F4A7C15ULL:seed),
  has_spare_(false),
  spare_(0.0) {
}

void FixedRng::reseed(std::uint64_t seed) {
state_=(seed==0ULL?0x9E3779B97F4A7C15ULL:seed);
has_spare_=false;
spare_=0.0;
}

std::uint64_t FixedRng::next_u64() {
// SplitMix64：跨平台完全可复现且无堆分配
std::uint64_t z=(state_+=0x9E3779B97F4A7C15ULL);
z=(z^(z>>30))*0xBF58476D1CE4E5B9ULL;
z=(z^(z>>27))*0x94D049BB133111EBULL;
return z^(z>>31);
}

double FixedRng::next_uniform01() {
// 取高 53 位映射到 (0, 1]，确保 log 不遇到 0
const std::uint64_t r=next_u64()>>11;
const double u=(static_cast<double>(r)+0.5)*(1.0/9007199254740992.0);
return clamp_double(u,1e-12,1.0);
}

double FixedRng::next_normal() {
if(has_spare_) {
has_spare_=false;
return spare_;
}
const double u1=next_uniform01();
const double u2=next_uniform01();
const double mag=std::sqrt(-2.0*std::log(u1));
const double theta=kTwoPi*u2;
spare_=mag*std::sin(theta);
has_spare_=true;
return mag*std::cos(theta);
}

bool compute_softmax_weights(
const double* costs,
std::size_t count,
double temperature_lambda,
double* out_weights,
double& out_ess
) {
out_ess=0.0;
if(costs==nullptr||out_weights==nullptr||count==0) {
return false;
}
if(!std::isfinite(temperature_lambda)||temperature_lambda<=0.0) {
return false;
}

double min_cost=std::numeric_limits<double>::infinity();
std::size_t min_idx=0;
for(std::size_t i=0;i<count;i++) {
if(!std::isfinite(costs[i])) {
return false;
}
if(costs[i]<min_cost) {
min_cost=costs[i];
min_idx=i;
}
}

double sum_w=0.0;
for(std::size_t i=0;i<count;i++) {
const double shifted=-(costs[i]-min_cost)/temperature_lambda;
// shifted <= 0，若极端低温导致下溢则平滑置 0，不会发生指数溢出
const double w=(shifted<-700.0)?0.0:std::exp(shifted);
out_weights[i]=w;
sum_w+=w;
}

if(!std::isfinite(sum_w)||sum_w<=1e-300) {
// 极端低温保护：退化为最优样本 one-hot 权重
for(std::size_t i=0;i<count;i++) {
out_weights[i]=(i==min_idx)?1.0:0.0;
}
out_ess=1.0;
return true;
}

double sum_sq=0.0;
for(std::size_t i=0;i<count;i++) {
const double w=out_weights[i]/sum_w;
out_weights[i]=w;
sum_sq+=w*w;
}
out_ess=(sum_sq>1e-300)?(1.0/sum_sq):0.0;
return true;
}

MppiController::MppiController(const MppiConfig& config)
: cfg_(config),
  rng_(config.random_seed) {
valid_=validate_config(cfg_);
if(valid_) {
u_v_.fill(0.0);
u_w_.fill(0.0);
}
}

bool MppiController::validate_config(const MppiConfig& cfg) {
if(cfg.num_samples==0||cfg.num_samples>kMaxSamples) {
last_error_="采样数量必须在 [1, kMaxSamples] 范围内";
return false;
}
if(cfg.horizon_steps==0||cfg.horizon_steps>kMaxHorizon) {
last_error_="预测时域步数必须在 [1, kMaxHorizon] 范围内";
return false;
}
if(!std::isfinite(cfg.dt)||cfg.dt<=0.0||cfg.dt>2.0) {
last_error_="采样时间步 dt 非法";
return false;
}
if(!std::isfinite(cfg.temperature_lambda)||cfg.temperature_lambda<=0.0) {
last_error_="温度参数 lambda 必须大于 0 且有限";
return false;
}
if(!std::isfinite(cfg.noise_std_v)||cfg.noise_std_v<0.0||
!std::isfinite(cfg.noise_std_w)||cfg.noise_std_w<0.0) {
last_error_="噪声标准差不能为负或非有限值";
return false;
}
if(!std::isfinite(cfg.min_linear_vel)||!std::isfinite(cfg.max_linear_vel)||
cfg.min_linear_vel>cfg.max_linear_vel||cfg.max_linear_vel<=0.0) {
last_error_="线速度上下界非法";
return false;
}
if(!std::isfinite(cfg.max_angular_vel)||cfg.max_angular_vel<=0.0) {
last_error_="最大角速度必须大于 0";
return false;
}
if(!std::isfinite(cfg.path_weight)||cfg.path_weight<0.0||
!std::isfinite(cfg.goal_weight)||cfg.goal_weight<0.0||
!std::isfinite(cfg.heading_weight)||cfg.heading_weight<0.0||
!std::isfinite(cfg.smoothness_weight)||cfg.smoothness_weight<0.0||
!std::isfinite(cfg.obstacle_weight)||cfg.obstacle_weight<0.0||
!std::isfinite(cfg.collision_cost)||cfg.collision_cost<0.0||
!std::isfinite(cfg.goal_tolerance)||cfg.goal_tolerance<=0.0) {
last_error_="代价权重或到站容差非法";
return false;
}
last_error_="";
return true;
}

bool MppiController::is_valid() const {
return valid_;
}

const char* MppiController::last_error() const {
return last_error_;
}

const MppiConfig& MppiController::config() const {
return cfg_;
}

void MppiController::reset(std::uint64_t new_seed) {
cfg_.random_seed=new_seed;
rng_.reseed(new_seed);
u_v_.fill(0.0);
u_w_.fill(0.0);
new_u_v_.fill(0.0);
new_u_w_.fill(0.0);
sample_costs_.fill(0.0);
sample_weights_.fill(0.0);
sample_collided_.fill(0);
}

void MppiController::reset() {
reset(cfg_.random_seed);
}

void MppiController::shift_warm_start() {
const std::size_t h=cfg_.horizon_steps;
for(std::size_t t=0;t+1<h;t++) {
u_v_[t]=u_v_[t+1];
u_w_[t]=u_w_[t+1];
}
if(h>1) {
u_v_[h-1]=u_v_[h-2];
u_w_[h-1]=u_w_[h-2];
}
}

double MppiController::compute_min_path_dist_sq(
double x,
double y,
const day32_rpp::Pose2D* path_pts,
std::size_t path_count
) const {
double best_sq=std::numeric_limits<double>::infinity();
const std::size_t capped=(path_count>kMaxPathPoints)?kMaxPathPoints:path_count;
for(std::size_t i=0;i<capped;i++) {
const double dx=x-path_pts[i].x;
const double dy=y-path_pts[i].y;
const double d2=dx*dx+dy*dy;
if(d2<best_sq) {
best_sq=d2;
}
}
return best_sq;
}

double MppiController::warm_linear(std::size_t step) const {
if(step>=kMaxHorizon) {
return 0.0;
}
return u_v_[step];
}

double MppiController::warm_angular(std::size_t step) const {
if(step>=kMaxHorizon) {
return 0.0;
}
return u_w_[step];
}

MppiOutput MppiController::compute_control(
const day32_rpp::Pose2D& robot_pose,
double current_linear_vel,
double current_angular_vel,
const day32_rpp::Pose2D* path_pts,
std::size_t path_count,
const day31_costmap::LayeredCostmap2D* costmap
) {
MppiOutput out;
if(!valid_) {
out.reason=last_error_;
return out;
}
if(!pose_is_finite(robot_pose)||!std::isfinite(current_linear_vel)||!std::isfinite(current_angular_vel)) {
out.reason="机器人状态含 NaN/Inf，已拒绝输出";
return out;
}
if(path_pts==nullptr||path_count==0) {
out.reason="参考路径为空，已安全刹停";
return out;
}
const std::size_t capped_path=(path_count>kMaxPathPoints)?kMaxPathPoints:path_count;
for(std::size_t i=0;i<capped_path;i++) {
if(!std::isfinite(path_pts[i].x)||!std::isfinite(path_pts[i].y)) {
out.reason="参考路径含 NaN/Inf，已安全刹停";
return out;
}
}
if(costmap!=nullptr&&!costmap->is_valid()) {
out.reason="代价地图未就绪，已安全刹停";
return out;
}

const day32_rpp::Pose2D goal=path_pts[capped_path-1];
const double goal_dist=std::hypot(goal.x-robot_pose.x,goal.y-robot_pose.y);
if(goal_dist<=cfg_.goal_tolerance) {
out.valid=true;
out.reached_goal=true;
out.linear_x=0.0;
out.angular_z=0.0;
out.predicted_count=1;
out.predicted_trajectory[0]=robot_pose;
out.reason="已到达目标容差范围";
return out;
}

// 查找最近参考点，挑选一个向前偏置的局部引导目标，避免 MPPI 停在起点原地徘徊
std::size_t closest_idx=0;
double closest_sq=std::numeric_limits<double>::infinity();
for(std::size_t i=0;i<capped_path;i++) {
const double dx=robot_pose.x-path_pts[i].x;
const double dy=robot_pose.y-path_pts[i].y;
const double d2=dx*dx+dy*dy;
if(d2<closest_sq) {
closest_sq=d2;
closest_idx=i;
}
}
const double local_reach=std::max(0.6,cfg_.max_linear_vel*cfg_.dt*static_cast<double>(cfg_.horizon_steps));
std::size_t local_goal_idx=closest_idx;
double accum_len=0.0;
while(local_goal_idx+1<capped_path&&accum_len<local_reach) {
accum_len+=std::hypot(
path_pts[local_goal_idx+1].x-path_pts[local_goal_idx].x,
path_pts[local_goal_idx+1].y-path_pts[local_goal_idx].y
);
local_goal_idx++;
}
const day32_rpp::Pose2D local_goal=path_pts[local_goal_idx];

const std::size_t k_samples=cfg_.num_samples;
const std::size_t h_steps=cfg_.horizon_steps;
const double dt=cfg_.dt;

double cost_sum=0.0;
double min_cost=std::numeric_limits<double>::infinity();
std::size_t collided_cnt=0;

for(std::size_t k=0;k<k_samples;k++) {
double x=robot_pose.x;
double y=robot_pose.y;
double yaw=day32_rpp::normalize_angle(robot_pose.yaw);
double prev_v=current_linear_vel;
double prev_w=current_angular_vel;
double total_cost=0.0;
bool hit_obstacle=false;

for(std::size_t t=0;t<h_steps;t++) {
// 第 0 个样本保留名义序列做确定性锚定，其余样本叠加可控高斯扰动
const double dv=(k==0)?0.0:(rng_.next_normal()*cfg_.noise_std_v);
const double dw=(k==0)?0.0:(rng_.next_normal()*cfg_.noise_std_w);
const double cmd_v=clamp_double(u_v_[t]+dv,cfg_.min_linear_vel,cfg_.max_linear_vel);
const double cmd_w=clamp_double(u_w_[t]+dw,(-cfg_.max_angular_vel),cfg_.max_angular_vel);
eps_v_[k][t]=cmd_v-u_v_[t];
eps_w_[k][t]=cmd_w-u_w_[t];

// 中点运动学前向滚动
const double mid_yaw=yaw+0.5*cmd_w*dt;
x+=cmd_v*std::cos(mid_yaw)*dt;
y+=cmd_v*std::sin(mid_yaw)*dt;
yaw=day32_rpp::normalize_angle(yaw+cmd_w*dt);

// 1. 路径贴合代价
const double d_path_sq=compute_min_path_dist_sq(x,y,path_pts,capped_path);
total_cost+=cfg_.path_weight*d_path_sq;

// 2. 控制平滑正则代价（抑制相邻拍速度/角速度抖动）
const double jump_v=cmd_v-prev_v;
const double jump_w=cmd_w-prev_w;
total_cost+=cfg_.smoothness_weight*(jump_v*jump_v+0.4*jump_w*jump_w);
prev_v=cmd_v;
prev_w=cmd_w;

// 3. 障碍与膨胀代价惩罚
if(costmap!=nullptr) {
const std::uint8_t cell_cost=costmap->get_cost_world(x,y);
if(cell_cost>=day31_costmap::COST_INSCRIBED) {
total_cost+=cfg_.collision_cost;
hit_obstacle=true;
} else if(cell_cost>day31_costmap::COST_FREE) {
const double norm_c=static_cast<double>(cell_cost)/static_cast<double>(day31_costmap::COST_MAX_INFLATED);
total_cost+=cfg_.obstacle_weight*norm_c*norm_c;
}
}
}

// 4. 终端局部目标与航向代价
const double gx=local_goal.x-x;
const double gy=local_goal.y-y;
const double term_dist_sq=gx*gx+gy*gy;
total_cost+=cfg_.goal_weight*term_dist_sq;
const double desired_yaw=(std::sqrt(term_dist_sq)>0.08)?std::atan2(gy,gx):local_goal.yaw;
const double yaw_err=day32_rpp::normalize_angle(desired_yaw-yaw);
total_cost+=cfg_.heading_weight*(yaw_err*yaw_err);

// 若出现绝对值极大或非有限值，安全置为高惩罚
if(!std::isfinite(total_cost)) {
total_cost=cfg_.collision_cost*10.0;
hit_obstacle=true;
}

sample_costs_[k]=total_cost;
sample_collided_[k]=hit_obstacle?1U:0U;
cost_sum+=total_cost;
if(total_cost<min_cost) {
min_cost=total_cost;
}
if(hit_obstacle) {
collided_cnt++;
}
}

out.min_cost=min_cost;
out.mean_cost=cost_sum/static_cast<double>(k_samples);
out.collided_samples=collided_cnt;

double ess=0.0;
if(!compute_softmax_weights(
sample_costs_.data(),
k_samples,
cfg_.temperature_lambda,
sample_weights_.data(),
ess
)) {
out.reason="softmax 权重计算异常，已安全刹停";
return out;
}
out.effective_sample_size=ess;

// 若所有采样轨迹都发生碰撞，fail-closed 输出零速并保留安全诊断
if(collided_cnt==k_samples) {
out.valid=true;
out.all_collided=true;
out.linear_x=0.0;
out.angular_z=0.0;
out.predicted_count=1;
out.predicted_trajectory[0]=robot_pose;
out.reason="所有采样轨迹均发生碰撞，已执行安全刹停";
return out;
}

// 加权融合更新控制序列
for(std::size_t t=0;t<h_steps;t++) {
double delta_v=0.0;
double delta_w=0.0;
for(std::size_t k=0;k<k_samples;k++) {
delta_v+=sample_weights_[k]*eps_v_[k][t];
delta_w+=sample_weights_[k]*eps_w_[k][t];
}
new_u_v_[t]=clamp_double(u_v_[t]+delta_v,cfg_.min_linear_vel,cfg_.max_linear_vel);
new_u_w_[t]=clamp_double(u_w_[t]+delta_w,(-cfg_.max_angular_vel),cfg_.max_angular_vel);
}

for(std::size_t t=0;t<h_steps;t++) {
u_v_[t]=new_u_v_[t];
u_w_[t]=new_u_w_[t];
}

// 输出首拍指令并推演最佳加权预测轨迹
out.linear_x=u_v_[0];
out.angular_z=u_w_[0];
double px=robot_pose.x;
double py=robot_pose.y;
double pyaw=day32_rpp::normalize_angle(robot_pose.yaw);
out.predicted_trajectory[0]=day32_rpp::Pose2D{px,py,pyaw};
for(std::size_t t=0;t<h_steps;t++) {
const double mid=pyaw+0.5*u_w_[t]*dt;
px+=u_v_[t]*std::cos(mid)*dt;
py+=u_v_[t]*std::sin(mid)*dt;
pyaw=day32_rpp::normalize_angle(pyaw+u_w_[t]*dt);
out.predicted_trajectory[t+1]=day32_rpp::Pose2D{px,py,pyaw};
}
out.predicted_count=h_steps+1;

// 防御性检查：避免首拍输出把车直接推进障碍（仅检查最近小步）
if(costmap!=nullptr) {
const double probe_x=robot_pose.x+out.linear_x*std::cos(robot_pose.yaw)*dt;
const double probe_y=robot_pose.y+out.linear_x*std::sin(robot_pose.yaw)*dt;
if(costmap->get_cost_world(probe_x,probe_y)>=day31_costmap::COST_INSCRIBED) {
out.linear_x=0.0;
out.angular_z=clamp_double(out.angular_z,(-cfg_.max_angular_vel),cfg_.max_angular_vel);
out.reason="首拍前瞻落入高危区，已临时降为零线速度";
out.valid=true;
shift_warm_start();
return out;
}
}

// 接近极近终点且角度偏差小，平滑限速防过冲
if(goal_dist<kPi*0.18&&out.linear_x>0.25) {
out.linear_x=std::max(0.05,out.linear_x*(goal_dist/(kPi*0.18)));
}

shift_warm_start();
out.valid=true;
out.reason="MPPI 采样融合完成";
return out;
}

}  // namespace day36_mppi
