#ifndef JAZZY_CPP_SMOKE_DAY37_HYBRID_ASTAR_HPP
#define JAZZY_CPP_SMOKE_DAY37_HYBRID_ASTAR_HPP

#include <string>
#include <vector>

#include "jazzy_cpp_smoke/day31_costmap.hpp"
#include "jazzy_cpp_smoke/day32_rpp_controller.hpp"

namespace day37_hybrid_astar {

// Hybrid A* 带方向与曲率的运动学路点
struct HybridPose {
double x=0.0;
double y=0.0;
double yaw=0.0;
int direction=1;       // +1 前进，-1 倒车
double curvature=0.0;  // 1/m，满足 |curvature| <= 1/min_turning_radius
};

// 简化版 Reeds-Shepp / Dubins CSC 圆弧-直线-圆弧原语类型
enum class CscType {
LSL,
RSR,
LSR,
RSL
};

// 单条解析连接曲线描述（每段长度为归一化弧长 × min_turning_radius）
struct AnalyticCscPath {
bool valid=false;
bool reverse=false;
CscType type=CscType::LSL;
double seg_t=0.0;       // 第一段圆弧长度（m）
double seg_p=0.0;       // 中间直线长度（m）
double seg_q=0.0;       // 第三段圆弧长度（m）
double total_length=0.0;
double min_radius=0.0;
};

// Hybrid A* 规划器配置参数
struct HybridAStarConfig {
double min_turning_radius=0.8;
int num_heading_bins=36;
double step_length=0.35;
bool allow_reverse=true;
double reverse_penalty=1.6;
double direction_change_penalty=1.4;
double steering_penalty=0.12;
double costmap_weight=0.5;
double goal_xy_tolerance=0.28;
double goal_yaw_tolerance=0.40;
int max_expansions=12000;
int analytic_expansion_interval=6;
};

// Hybrid A* 规划结果汇总
struct HybridPlanResult {
bool valid=false;
bool success=false;
bool used_analytic_expansion=false;
int expanded_nodes=0;
int direction_changes=0;
double path_length=0.0;
double max_abs_curvature=0.0;
std::vector<HybridPose> path;
std::string reason;
};

// 计算两点间最短解析 CSC（Dubins 前进 / 反向倒车 Reeds-Shepp 简化版）曲线
AnalyticCscPath compute_shortest_csc(
const day32_rpp::Pose2D& start,
const day32_rpp::Pose2D& goal,
double min_turning_radius,
bool allow_reverse=true
);

// 将解析 CSC 曲线按采样间隔展开为连续运动学路点
std::vector<HybridPose> sample_csc_path(
const day32_rpp::Pose2D& start,
const AnalyticCscPath& csc,
double sample_step=0.12
);

// 检查路径是否满足最小转弯半径曲率约束与有限值约束
bool verify_path_kinematics(
const std::vector<HybridPose>& path,
double min_turning_radius,
double curvature_tol=1e-4
);

// 将 HybridPose 转换为通用 Pose2D（供 RPP / MPPI 直接跟踪）
std::vector<day32_rpp::Pose2D> to_rpp_path(const std::vector<HybridPose>& hybrid_path);

// 2D 混合 A* 全局规划器（朝向离散化 + 圆弧原语 + 简化解析直连）
class HybridAStarPlanner {
public:
explicit HybridAStarPlanner(const HybridAStarConfig& config=HybridAStarConfig{});

bool is_valid() const;
const std::string& last_error() const;
const HybridAStarConfig& config() const;

HybridPlanResult plan(
const day31_costmap::LayeredCostmap2D& costmap,
const day32_rpp::Pose2D& start,
const day32_rpp::Pose2D& goal
) const;

int yaw_to_bin(double yaw) const;

private:
bool validate_config(const HybridAStarConfig& cfg);

bool check_arc_collision_free(
const day31_costmap::LayeredCostmap2D& costmap,
double x,
double y,
double yaw,
int direction,
double curvature,
double arc_length,
double& cost_accum_out
) const;

bool check_poses_collision_free(
const day31_costmap::LayeredCostmap2D& costmap,
const std::vector<HybridPose>& poses,
bool skip_endpoints
) const;

HybridAStarConfig cfg_;
bool valid_=false;
std::string last_error_;
};

}  // namespace day37_hybrid_astar

#endif
