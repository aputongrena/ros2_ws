#ifndef JAZZY_CPP_SMOKE_DAY36_MPPI_CONTROLLER_HPP
#define JAZZY_CPP_SMOKE_DAY36_MPPI_CONTROLLER_HPP

#include <array>
#include <cstddef>
#include <cstdint>

#include "jazzy_cpp_smoke/day31_costmap.hpp"
#include "jazzy_cpp_smoke/day32_rpp_controller.hpp"

namespace day36_mppi {

// 固定容量编译期上限（全程无堆分配，确保控制环确定性延迟）
constexpr std::size_t kMaxSamples=128;
constexpr std::size_t kMaxHorizon=24;
constexpr std::size_t kMaxPathPoints=256;

// MPPI 采样局部控制器配置参数
struct MppiConfig {
std::size_t num_samples=64;
std::size_t horizon_steps=14;
double dt=0.1;
double temperature_lambda=1.0;
double noise_std_v=0.18;
double noise_std_w=0.45;
double min_linear_vel=0.0;
double max_linear_vel=0.65;
double max_angular_vel=1.2;
double path_weight=6.0;
double goal_weight=8.0;
double heading_weight=0.8;
double smoothness_weight=1.2;
double obstacle_weight=4.5;
double collision_cost=1000.0;
double goal_tolerance=0.22;
std::uint64_t random_seed=20270102ULL;
};

// 单拍 MPPI 控制输出及诊断指标（无堆分配）
struct MppiOutput {
double linear_x=0.0;
double angular_z=0.0;
bool valid=false;
bool reached_goal=false;
bool all_collided=false;
double min_cost=0.0;
double mean_cost=0.0;
double effective_sample_size=0.0;
std::size_t collided_samples=0;
std::size_t predicted_count=0;
std::array<day32_rpp::Pose2D,kMaxHorizon+1> predicted_trajectory{};
const char* reason="";
};

// 固定容量确定性伪随机数生成器（SplitMix64 + Box-Muller）
class FixedRng {
public:
explicit FixedRng(std::uint64_t seed=1ULL);

void reseed(std::uint64_t seed);
double next_uniform01();
double next_normal();

private:
std::uint64_t next_u64();

std::uint64_t state_=1ULL;
bool has_spare_=false;
double spare_=0.0;
};

// 数值稳定 softmax 权重计算（减去最小代价防指数下溢/上溢，并输出有效样本数 ESS）
bool compute_softmax_weights(
const double* costs,
std::size_t count,
double temperature_lambda,
double* out_weights,
double& out_ess
);

// C++17 无堆分配固定容量 MPPI 局部采样控制器
class MppiController {
public:
explicit MppiController(const MppiConfig& config=MppiConfig{});

bool is_valid() const;
const char* last_error() const;
const MppiConfig& config() const;

// 重置热启动控制序列与随机种子（便于可复现回放）
void reset(std::uint64_t new_seed);
void reset();

// 计算单拍控制指令（costmap 可为 nullptr，path_pts 为连续数组指针，全程零堆分配）
MppiOutput compute_control(
const day32_rpp::Pose2D& robot_pose,
double current_linear_vel,
double current_angular_vel,
const day32_rpp::Pose2D* path_pts,
std::size_t path_count,
const day31_costmap::LayeredCostmap2D* costmap=nullptr
);

// 查看当前内部热启动控制序列（供单测检查平滑性与钳位）
double warm_linear(std::size_t step) const;
double warm_angular(std::size_t step) const;

private:
bool validate_config(const MppiConfig& cfg);
void shift_warm_start();

double compute_min_path_dist_sq(
double x,
double y,
const day32_rpp::Pose2D* path_pts,
std::size_t path_count
) const;

MppiConfig cfg_;
bool valid_=false;
const char* last_error_="";
FixedRng rng_;

// 固定容量工作区（禁止 std::vector 等动态容器）
std::array<double,kMaxHorizon> u_v_{};
std::array<double,kMaxHorizon> u_w_{};
std::array<double,kMaxHorizon> new_u_v_{};
std::array<double,kMaxHorizon> new_u_w_{};
std::array<std::array<double,kMaxHorizon>,kMaxSamples> eps_v_{};
std::array<std::array<double,kMaxHorizon>,kMaxSamples> eps_w_{};
std::array<double,kMaxSamples> sample_costs_{};
std::array<double,kMaxSamples> sample_weights_{};
std::array<std::uint8_t,kMaxSamples> sample_collided_{};
};

}  // namespace day36_mppi

#endif
