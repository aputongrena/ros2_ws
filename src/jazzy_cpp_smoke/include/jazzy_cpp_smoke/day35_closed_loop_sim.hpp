#ifndef JAZZY_CPP_SMOKE_DAY35_CLOSED_LOOP_SIM_HPP
#define JAZZY_CPP_SMOKE_DAY35_CLOSED_LOOP_SIM_HPP

#include <string>
#include <vector>

#include "jazzy_cpp_smoke/day31_costmap.hpp"
#include "jazzy_cpp_smoke/day32_rpp_controller.hpp"
#include "jazzy_cpp_smoke/day33_se2_odom.hpp"
#include "jazzy_cpp_smoke/day34_behavior_tree.hpp"

namespace day35_sim {

// 闭环仿真采样帧
struct SimSample {
int step=0;
double x=0.0;
double y=0.0;
double yaw=0.0;
double linear_x=0.0;
double angular_z=0.0;
bool in_recovery=false;
std::string note;
};

// 闭环导航仿真参数
struct SimConfig {
int map_width=40;
int map_height=40;
double resolution=0.2;
double dt=0.1;
int max_steps=350;
double start_x=1.0;
double start_y=4.0;
double start_yaw=0.0;
double goal_x=6.4;
double goal_y=4.0;
// 异常卡死注入：在第 inject_step 拍注入动态障碍物；persistent=false 表示幽灵噪点可被 ClearCostmap 清掉
int inject_step=20;
bool inject_dynamic_obstacle=true;
bool persistent_obstacle=false;
double obstacle_x=3.4;
double obstacle_y=4.0;
double obstacle_half_extent=0.25;
// 卡死检测参数
int stuck_window_steps=12;
double stuck_progress_threshold=0.04;
};

// 闭环仿真结果汇总
struct SimResult {
bool valid=false;
bool reached_goal=false;
bool collision_occurred=false;
int total_steps=0;
int recovery_triggers=0;
int clear_costmap_count=0;
int spin_count=0;
int backup_count=0;
int replan_count=0;
double final_dist_to_goal=0.0;
double total_distance=0.0;
double yaw_variance=0.0;
day33_se2::TransformSE2 final_pose;
day33_se2::TransformSE2 final_odom_to_laser;
std::string reason;
std::vector<SimSample> trace;
};

// 基于 Costmap 的 8 邻域轻量 A* 路径规划（用于初始化和持续障碍重规划）
bool plan_path_astar(
const day31_costmap::LayeredCostmap2D& costmap,
const day32_rpp::Pose2D& start,
const day32_rpp::Pose2D& goal,
std::vector<day32_rpp::Pose2D>& out_path
);

// 运行完整闭环仿真：Costmap + RPP + SE(2) Odom/TF + BT 异常卡死恢复 -> 到达目标
SimResult run_closed_loop_navigation(const SimConfig& config=SimConfig{});

}  // namespace day35_sim

#endif
