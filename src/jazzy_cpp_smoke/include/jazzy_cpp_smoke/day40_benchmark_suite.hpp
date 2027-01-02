#ifndef JAZZY_CPP_SMOKE_DAY40_BENCHMARK_SUITE_HPP
#define JAZZY_CPP_SMOKE_DAY40_BENCHMARK_SUITE_HPP

#include <cstddef>
#include <string>
#include <vector>

#include "jazzy_cpp_smoke/day31_costmap.hpp"
#include "jazzy_cpp_smoke/day32_rpp_controller.hpp"

namespace day40_benchmark {

// 基准场景中的矩形静态障碍
struct StaticRectObstacle {
double min_x=0.0;
double min_y=0.0;
double max_x=0.0;
double max_y=0.0;
};

// 对比基准测试场景描述
struct BenchmarkScenario {
std::string name;
int map_width=40;
int map_height=40;
double resolution=0.2;
day32_rpp::Pose2D start{1.0,4.0,0.0};
day32_rpp::Pose2D goal{6.4,4.0,0.0};
double dt=0.1;
int max_steps=320;
double goal_tolerance=0.26;
double min_turning_radius=0.70;
std::vector<StaticRectObstacle> obstacles;
};

// 微秒级延迟分位数统计
struct LatencyStatsUs {
std::size_t sample_count=0;
double min_us=0.0;
double mean_us=0.0;
double p50_us=0.0;
double p95_us=0.0;
double p99_us=0.0;
double max_us=0.0;
};

// 单条导航流水线（规划器 + 控制器）运行结果
struct PipelineRunResult {
std::string scenario_name;
std::string pipeline_name;
bool valid=false;
bool plan_succeeded=false;
bool reached_goal=false;
bool collision_occurred=false;
int total_steps=0;
double plan_time_us=0.0;
double global_path_length_m=0.0;
double executed_distance_m=0.0;
double final_dist_to_goal_m=0.0;
double control_smoothness_rms=0.0;
double max_path_curvature=0.0;
std::size_t path_points=0;
LatencyStatsUs step_latency;
std::string reason;
};

// 单场景双流水线对比结果
struct ScenarioComparison {
std::string scenario_name;
PipelineRunResult astar_rpp;
PipelineRunResult hybrid_astar_mppi;
};

// 完整基准回归套件汇总
struct BenchmarkSuiteResult {
bool all_passed=false;
std::vector<ScenarioComparison> comparisons;
};

// 通用分位数统计（对输入拷贝排序，percentile 范围 [0, 100]，线性插值）
double compute_percentile_us(
const std::vector<double>& samples_us,
double percentile
);

// 汇总单步微秒级耗时统计
LatencyStatsUs summarize_latency_us(const std::vector<double>& samples_us);

// 构建场景对应的分层代价地图
bool build_scenario_costmap(
const BenchmarkScenario& scenario,
day31_costmap::LayeredCostmap2D& out_costmap
);

// 获取默认的 3 个标准端到端回归场景
std::vector<BenchmarkScenario> default_scenarios();

// 分别运行 A* + RPP 或 Hybrid A* + MPPI 单场景仿真
PipelineRunResult run_astar_rpp(
const BenchmarkScenario& scenario,
int repeat_controller_timing=1
);

PipelineRunResult run_hybrid_astar_mppi(
const BenchmarkScenario& scenario,
int repeat_controller_timing=1
);

// 运行完整端到端基准套件
BenchmarkSuiteResult run_day40_benchmark_suite(int repeat_controller_timing=1);

// 格式化中文表格汇报文本（含微秒级 P50/P99）
std::string format_benchmark_report(const BenchmarkSuiteResult& suite);

}  // namespace day40_benchmark

#endif
