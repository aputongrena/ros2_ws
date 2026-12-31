#ifndef JAZZY_CPP_SMOKE_DAY32_RPP_CONTROLLER_HPP
#define JAZZY_CPP_SMOKE_DAY32_RPP_CONTROLLER_HPP

#include <string>
#include <vector>

namespace day32_rpp {

// 二维位姿（世界坐标系下，单位：米 / 弧度）
struct Pose2D {
double x=0.0;
double y=0.0;
double yaw=0.0;
};

// Regulated Pure Pursuit 控制器参数
struct RppConfig {
double desired_linear_vel=0.5;
double min_linear_vel=0.05;
double max_angular_vel=1.2;
double lookahead_time=1.5;
double min_lookahead_dist=0.35;
double max_lookahead_dist=1.2;
bool use_velocity_scaled_lookahead=true;
double rotate_to_heading_angular_vel=0.8;
double rotate_to_heading_min_angle=0.7853981633974483;
double regulated_linear_scaling_min_radius=0.9;
double regulated_linear_scaling_min_speed=0.1;
double approach_velocity_scaling_dist=0.8;
double min_approach_linear_velocity=0.05;
double goal_tolerance=0.12;
double yaw_tolerance=0.15;
bool enable_goal_yaw_align=false;
bool use_cost_regulated_linear_velocity=true;
double cost_scaling_dist=0.6;
};

// 单拍控制指令输出及调试诊断信息
struct CmdVelOutput {
double linear_x=0.0;
double angular_z=0.0;
bool valid=false;
bool reached_goal=false;
bool rotating_to_heading=false;
bool regulated_by_curvature=false;
bool regulated_by_approach=false;
bool regulated_by_cost=false;
double lookahead_dist=0.0;
double curvature=0.0;
double remaining_dist=0.0;
Pose2D lookahead_point;
std::string reason;
};

// 角度归一化到 [-pi, pi]，非有限值兜底返回 0
double normalize_angle(double rad);

// Regulated Pure Pursuit 路径跟踪控制器
class RppController {
public:
explicit RppController(const RppConfig& config=RppConfig{});

bool is_valid() const;
const std::string& last_error() const;
const RppConfig& config() const;

// 自适应前视距离计算
double compute_lookahead_distance(double current_linear_vel) const;

// 计算单拍速度指令（obstacle_dist < 0 表示未启用障碍距离输入）
CmdVelOutput compute_velocity_command(
const Pose2D& robot_pose,
double current_linear_vel,
const std::vector<Pose2D>& path,
double obstacle_dist=-1.0
) const;

private:
bool validate_config(const RppConfig& cfg);

int find_closest_index(
const Pose2D& robot_pose,
const std::vector<Pose2D>& path
) const;

double compute_remaining_distance(
const Pose2D& robot_pose,
const std::vector<Pose2D>& path,
int closest_idx
) const;

Pose2D find_lookahead_point(
const Pose2D& robot_pose,
const std::vector<Pose2D>& path,
int closest_idx,
double lookahead_dist
) const;

RppConfig cfg_;
bool valid_=false;
std::string last_error_;
};

}  // namespace day32_rpp

#endif
