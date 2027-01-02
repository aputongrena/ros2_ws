#ifndef JAZZY_CPP_SMOKE_DAY38_POSE_GRAPH_HPP
#define JAZZY_CPP_SMOKE_DAY38_POSE_GRAPH_HPP

#include <cstddef>
#include <string>
#include <unordered_map>
#include <vector>

namespace day38_pose_graph {

// 2D 位姿图节点（世界系位姿 + 是否固定锚点）
struct PoseNode2D {
int id=0;
double x=0.0;
double y=0.0;
double yaw=0.0;
bool fixed=false;
};

// 2D 位姿图约束边（measured 为 from -> to 的局部相对位姿观测）
struct PoseEdge2D {
int from_id=0;
int to_id=0;
double dx=0.0;
double dy=0.0;
double dyaw=0.0;
double info_x=1.0;
double info_y=1.0;
double info_yaw=1.0;
bool is_loop_closure=false;
};

// 高斯-牛顿优化器配置参数
struct OptimizerConfig {
int max_iterations=25;
double step_tolerance=1e-6;
double cost_tolerance=1e-9;
double damping=1e-6;
bool auto_fix_first_node=true;
std::size_t max_nodes=400;
};

// 优化结果统计信息
struct OptimizationResult {
bool valid=false;
bool converged=false;
int iterations=0;
double initial_cost=0.0;
double final_cost=0.0;
double initial_loop_rmse_m=0.0;
double final_loop_rmse_m=0.0;
double last_step_norm=0.0;
std::string reason;
};

// 2D 位姿图轻量高斯-牛顿求解器（纯 C++17，支持里程计边 + 回环约束边）
class PoseGraph2D {
public:
PoseGraph2D()=default;

bool add_node(
int id,
double x,
double y,
double yaw,
bool fixed=false,
std::string* error_out=nullptr
);

bool add_edge(
const PoseEdge2D& edge,
std::string* error_out=nullptr
);

bool has_node(int id) const;
bool get_node(
int id,
PoseNode2D& out_node
) const;

std::size_t node_count() const;
std::size_t edge_count() const;
std::size_t odometry_edge_count() const;
std::size_t loop_closure_edge_count() const;
void clear();

// 计算当前图中所有边的加权总残差代价 F(x) = sum(e^T Omega e)
double compute_total_cost() const;

// 计算回环边平移误差均方根（m），用于衡量闭环累积漂移收敛程度
double compute_loop_closure_rmse() const;

// 计算单条边在当前节点状态下的残差向量 [ex, ey, eyaw]
bool compute_edge_error(
std::size_t edge_index,
double& ex,
double& ey,
double& eyaw
) const;

// 运行高斯-牛顿优化（内置 Cholesky LL^T 分解与自适应阻尼回退保护）
OptimizationResult optimize(const OptimizerConfig& config=OptimizerConfig{});

private:
std::vector<PoseNode2D> nodes_;
std::vector<PoseEdge2D> edges_;
std::unordered_map<int,std::size_t> id_to_index_;
};

}  // namespace day38_pose_graph

#endif
