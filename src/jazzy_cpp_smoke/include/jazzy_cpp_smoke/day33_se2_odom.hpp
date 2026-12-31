#ifndef JAZZY_CPP_SMOKE_DAY33_SE2_ODOM_HPP
#define JAZZY_CPP_SMOKE_DAY33_SE2_ODOM_HPP

#include <array>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace day33_se2 {

// 二维坐标点（单位：米）
struct Point2D {
double x=0.0;
double y=0.0;
};

// 角度归一化到 [-pi, pi]；若输入为 NaN/Inf 返回 0
double normalize_angle(double rad);

// SE(2) 刚体位姿变换（平移 x/y + 航向角 yaw）
struct TransformSE2 {
double x=0.0;
double y=0.0;
double yaw=0.0;

static TransformSE2 identity();
bool is_finite() const;
TransformSE2 inverse() const;
Point2D transform_point(const Point2D& point) const;
};

// 复合变换：T_ac = T_ab * T_bc
TransformSE2 compose(
const TransformSE2& a_to_b,
const TransformSE2& b_to_c
);

// 3x3 协方差矩阵（行主序，对应 [x, y, yaw]）
struct Covariance3x3 {
std::array<double,9> data{};

static Covariance3x3 zero();
static Covariance3x3 diagonal(
double var_x,
double var_y,
double var_yaw
);

double at(
int row,
int col
) const;

void set(
int row,
int col,
double value
);

bool is_finite() const;
bool is_symmetric(double tol=1e-9) const;
void symmetrize();
};

// SE(2) 坐标系变换链（支持 odom -> base_link -> laser 多级正反向与 LCA 查询）
class TransformChainSE2 {
public:
// 设置 parent -> child 变换；拒绝空帧名、自环、非有限值
bool set_transform(
const std::string& parent_frame,
const std::string& child_frame,
const TransformSE2& tf,
std::string* error_out=nullptr
);

// 查询 target_frame -> source_frame 变换（使 source 点可换算到 target 坐标系）
bool lookup_transform(
const std::string& target_frame,
const std::string& source_frame,
TransformSE2& out_tf,
std::string* error_out=nullptr
) const;

// 直接将 source_frame 下的点转换到 target_frame 下
bool transform_point(
const std::string& target_frame,
const std::string& source_frame,
const Point2D& in_point,
Point2D& out_point,
std::string* error_out=nullptr
) const;

bool has_frame(const std::string& frame) const;
void clear();

private:
struct Edge {
std::string parent;
TransformSE2 tf;
};

bool build_root_chain(
const std::string& start_frame,
std::vector<std::pair<std::string,TransformSE2>>& chain_out,
std::string* error_out
) const;

std::unordered_map<std::string,Edge> child_to_parent_;
};

// SE(2) 里程计积分器（中点航位推算 + 一阶雅可比协方差传播）
class OdomIntegratorSE2 {
public:
OdomIntegratorSE2();

bool reset(
const TransformSE2& initial_pose=TransformSE2::identity(),
const Covariance3x3& initial_cov=Covariance3x3::zero()
);

// 基于速度指令 (v, w, dt) 积分位姿并传播 3x3 协方差
bool update_twist(
double linear_vel,
double angular_vel,
double dt,
double sigma_v=0.02,
double sigma_w=0.03
);

// 基于差速轮左右位移积分位姿并传播协方差
bool update_diff_drive(
double ds_left,
double ds_right,
double wheel_base,
double sigma_wheel=0.01
);

const TransformSE2& pose() const;
const Covariance3x3& covariance() const;
double total_distance() const;
double total_time() const;
int step_count() const;

private:
TransformSE2 pose_;
Covariance3x3 cov_;
double total_distance_=0.0;
double total_time_=0.0;
int step_count_=0;
};

}  // namespace day33_se2

#endif
