#include "jazzy_cpp_smoke/day32_rpp_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace day32_rpp {

namespace {

constexpr double PI=3.14159265358979323846;

bool is_pose_finite(const Pose2D& p) {
return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.yaw);
}

// 求线段 [p1, p2] 与以原点为圆心、半径为 r 的圆的交点（局部坐标）
bool segment_circle_intersection(
const Pose2D& center,
double radius,
const Pose2D& p1,
const Pose2D& p2,
Pose2D& out_point
) {
const double x1=p1.x-center.x;
const double y1=p1.y-center.y;
const double dx=p2.x-p1.x;
const double dy=p2.y-p1.y;
const double a=dx*dx+dy*dy;
if(a<1e-12) {
return false;
}
const double b=2.0*(x1*dx+y1*dy);
const double c=x1*x1+y1*y1-radius*radius;
const double disc=b*b-4.0*a*c;
if(disc<0.0) {
return false;
}
const double sqrt_disc=std::sqrt(disc);
const double t1=(-b-sqrt_disc)/(2.0*a);
const double t2=(-b+sqrt_disc)/(2.0*a);
// 优先取更靠前的有效交点（t2 表示离开前视圆的前方交点）
double t_pick=-1.0;
if(t2>=0.0&&t2<=1.0) {
t_pick=t2;
} else if(t1>=0.0&&t1<=1.0) {
t_pick=t1;
} else {
return false;
}
out_point.x=p1.x+t_pick*dx;
out_point.y=p1.y+t_pick*dy;
out_point.yaw=std::atan2(dy,dx);
return true;
}

}  // namespace

double normalize_angle(double rad) {
if(!std::isfinite(rad)) {
return 0.0;
}
double out=std::remainder(rad,2.0*PI);
if(out<=-PI) {
out+=2.0*PI;
}
return out;
}

RppController::RppController(const RppConfig& config) {
if(!validate_config(config)) {
return;
}
cfg_=config;
valid_=true;
}

bool RppController::validate_config(const RppConfig& cfg) {
if(!std::isfinite(cfg.desired_linear_vel)||cfg.desired_linear_vel<=0.0) {
last_error_="期望线速度必须为有限正数";
return false;
}
if(!std::isfinite(cfg.min_linear_vel)||cfg.min_linear_vel<0.0||cfg.min_linear_vel>cfg.desired_linear_vel) {
last_error_="最小线速度必须在 [0, desired_linear_vel] 范围内";
return false;
}
if(!std::isfinite(cfg.max_angular_vel)||cfg.max_angular_vel<=0.0) {
last_error_="最大角速度必须为有限正数";
return false;
}
if(!std::isfinite(cfg.min_lookahead_dist)||!std::isfinite(cfg.max_lookahead_dist)||cfg.min_lookahead_dist<=0.0||cfg.max_lookahead_dist<cfg.min_lookahead_dist) {
last_error_="前视距离范围非法";
return false;
}
if(!std::isfinite(cfg.lookahead_time)||cfg.lookahead_time<0.0) {
last_error_="前视时间系数必须为非负有限值";
return false;
}
if(!std::isfinite(cfg.regulated_linear_scaling_min_radius)||cfg.regulated_linear_scaling_min_radius<=0.0) {
last_error_="曲率限速最小转弯半径必须为正数";
return false;
}
if(!std::isfinite(cfg.approach_velocity_scaling_dist)||cfg.approach_velocity_scaling_dist<=0.0) {
last_error_="接近目标减速距离必须为正数";
return false;
}
if(!std::isfinite(cfg.goal_tolerance)||cfg.goal_tolerance<=0.0) {
last_error_="到达容差必须为正数";
return false;
}
if(!std::isfinite(cfg.rotate_to_heading_min_angle)||cfg.rotate_to_heading_min_angle<=0.0||cfg.rotate_to_heading_min_angle>PI) {
last_error_="原地旋转阈值角必须在 (0, pi] 内";
return false;
}
if(!std::isfinite(cfg.rotate_to_heading_angular_vel)||cfg.rotate_to_heading_angular_vel<=0.0) {
last_error_="原地旋转角速度必须为正数";
return false;
}
last_error_.clear();
return true;
}

bool RppController::is_valid() const {
return valid_;
}

const std::string& RppController::last_error() const {
return last_error_;
}

const RppConfig& RppController::config() const {
return cfg_;
}

double RppController::compute_lookahead_distance(double current_linear_vel) const {
if(!valid_) {
return 0.0;
}
if(!cfg_.use_velocity_scaled_lookahead||!std::isfinite(current_linear_vel)) {
return cfg_.min_lookahead_dist;
}
const double scaled=std::fabs(current_linear_vel)*cfg_.lookahead_time;
return std::clamp(scaled,cfg_.min_lookahead_dist,cfg_.max_lookahead_dist);
}

int RppController::find_closest_index(
const Pose2D& robot_pose,
const std::vector<Pose2D>& path
) const {
int best_idx=0;
double best_dist_sq=std::numeric_limits<double>::infinity();
for(std::size_t i=0;i<path.size();i++) {
const double dx=path[i].x-robot_pose.x;
const double dy=path[i].y-robot_pose.y;
const double dsq=dx*dx+dy*dy;
if(dsq<best_dist_sq) {
best_dist_sq=dsq;
best_idx=static_cast<int>(i);
}
}
return best_idx;
}

double RppController::compute_remaining_distance(
const Pose2D& robot_pose,
const std::vector<Pose2D>& path,
int closest_idx
) const {
if(path.empty()) {
return 0.0;
}
const std::size_t start=static_cast<std::size_t>(std::max(0,closest_idx));
double total=std::hypot(path[start].x-robot_pose.x,path[start].y-robot_pose.y);
for(std::size_t i=start+1;i<path.size();i++) {
total+=std::hypot(path[i].x-path[i-1].x,path[i].y-path[i-1].y);
}
return total;
}

Pose2D RppController::find_lookahead_point(
const Pose2D& robot_pose,
const std::vector<Pose2D>& path,
int closest_idx,
double lookahead_dist
) const {
const std::size_t start=static_cast<std::size_t>(std::max(0,closest_idx));
for(std::size_t i=start+1;i<path.size();i++) {
Pose2D hit;
if(segment_circle_intersection(robot_pose,lookahead_dist,path[i-1],path[i],hit)) {
return hit;
}
const double dist_i=std::hypot(path[i].x-robot_pose.x,path[i].y-robot_pose.y);
if(dist_i>=lookahead_dist) {
return path[i];
}
}
return path.back();
}

CmdVelOutput RppController::compute_velocity_command(
const Pose2D& robot_pose,
double current_linear_vel,
const std::vector<Pose2D>& path,
double obstacle_dist
) const {
CmdVelOutput out;
if(!valid_) {
out.reason="控制器配置非法";
return out;
}
if(!is_pose_finite(robot_pose)||!std::isfinite(current_linear_vel)) {
out.reason="机器人位姿或当前线速度含 NaN/Inf";
return out;
}
if(path.empty()) {
out.reason="路径为空，安全停车";
return out;
}
for(const auto& p:path) {
if(!is_pose_finite(p)) {
out.reason="路径中存在 NaN/Inf 脏点";
return out;
}
}

out.valid=true;
out.lookahead_dist=compute_lookahead_distance(current_linear_vel);

const Pose2D& goal=path.back();
const double direct_goal_dist=std::hypot(goal.x-robot_pose.x,goal.y-robot_pose.y);
const int closest_idx=find_closest_index(robot_pose,path);
out.remaining_dist=compute_remaining_distance(robot_pose,path,closest_idx);

// 1. 到站判定（可选目标航向对齐）
if(direct_goal_dist<=cfg_.goal_tolerance) {
if(cfg_.enable_goal_yaw_align) {
const double yaw_err=normalize_angle(goal.yaw-robot_pose.yaw);
if(std::fabs(yaw_err)>cfg_.yaw_tolerance) {
const double w_mag=std::min(cfg_.rotate_to_heading_angular_vel,std::max(0.15,1.8*std::fabs(yaw_err)));
out.angular_z=std::clamp((yaw_err>=0.0?w_mag:-w_mag),-cfg_.max_angular_vel,cfg_.max_angular_vel);
out.rotating_to_heading=true;
out.reason="已进位置容差圈，原地对齐目标航向";
return out;
}
}
out.reached_goal=true;
out.linear_x=0.0;
out.angular_z=0.0;
out.reason="已到达目标点";
return out;
}

// 2. 在路径上截取前视点并变换到车体系（base_link）
out.lookahead_point=find_lookahead_point(robot_pose,path,closest_idx,out.lookahead_dist);
const double dx=out.lookahead_point.x-robot_pose.x;
const double dy=out.lookahead_point.y-robot_pose.y;
const double c=std::cos(robot_pose.yaw);
const double s=std::sin(robot_pose.yaw);
const double local_x=dx*c+dy*s;
const double local_y=-dx*s+dy*c;
const double angle_to_target=std::atan2(local_y,local_x);

// 3. 大角度偏差触发原地旋转（防止倒车或划大圈撞墙）
if(std::fabs(angle_to_target)>=cfg_.rotate_to_heading_min_angle) {
const double w_mag=std::min(cfg_.rotate_to_heading_angular_vel,std::max(0.2,1.8*std::fabs(angle_to_target)));
out.linear_x=0.0;
out.angular_z=std::clamp((angle_to_target>=0.0?w_mag:-w_mag),-cfg_.max_angular_vel,cfg_.max_angular_vel);
out.rotating_to_heading=true;
out.reason="航向偏差超阈值，先原地转向";
return out;
}

// 4. Pure Pursuit 曲率计算：kappa = 2 * y_local / L^2
const double dist_sq=local_x*local_x+local_y*local_y;
double kappa=0.0;
if(dist_sq>1e-6) {
kappa=2.0*local_y/dist_sq;
}
out.curvature=kappa;

double v=cfg_.desired_linear_vel;

// 5. 曲率限速（急弯主动降速）
if(std::fabs(kappa)>1e-6) {
const double radius=1.0/std::fabs(kappa);
if(radius<cfg_.regulated_linear_scaling_min_radius) {
const double v_curv=cfg_.desired_linear_vel*(radius/cfg_.regulated_linear_scaling_min_radius);
v=std::min(v,std::max(cfg_.regulated_linear_scaling_min_speed,v_curv));
out.regulated_by_curvature=true;
}
}

// 6. 接近目标平滑减速
const double approach_dist=out.remaining_dist;
if(approach_dist<cfg_.approach_velocity_scaling_dist) {
const double ratio=std::clamp(approach_dist/cfg_.approach_velocity_scaling_dist,0.0,1.0);
const double v_app=std::max(cfg_.min_approach_linear_velocity,cfg_.desired_linear_vel*ratio);
if(v_app<v) {
v=v_app;
out.regulated_by_approach=true;
}
}

// 7. 障碍近距离代价减速（可选）
if(cfg_.use_cost_regulated_linear_velocity&&std::isfinite(obstacle_dist)&&obstacle_dist>=0.0&&obstacle_dist<cfg_.cost_scaling_dist&&cfg_.cost_scaling_dist>0.0) {
const double obs_ratio=std::clamp(obstacle_dist/cfg_.cost_scaling_dist,0.0,1.0);
const double v_obs=std::max(cfg_.min_approach_linear_velocity,cfg_.desired_linear_vel*obs_ratio);
if(v_obs<v) {
v=v_obs;
out.regulated_by_cost=true;
}
}

v=std::clamp(v,cfg_.min_linear_vel,cfg_.desired_linear_vel);
const double w=std::clamp(v*kappa,-cfg_.max_angular_vel,cfg_.max_angular_vel);
if(!std::isfinite(v)||!std::isfinite(w)) {
out.valid=false;
out.linear_x=0.0;
out.angular_z=0.0;
out.reason="控制计算出现非有限值";
return out;
}
out.linear_x=v;
out.angular_z=w;
out.reason="正常 Pure Pursuit 跟踪";
return out;
}

}  // namespace day32_rpp
