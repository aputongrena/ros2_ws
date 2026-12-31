#include "jazzy_cpp_smoke/day33_se2_odom.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace day33_se2 {

namespace {

constexpr double PI=3.14159265358979323846;
constexpr int MAX_CHAIN_HOPS=32;
constexpr double MAX_INTEGRATE_DT=5.0;

Covariance3x3 mat3_mul(
const Covariance3x3& a,
const Covariance3x3& b
) {
Covariance3x3 c=Covariance3x3::zero();
for(int r=0;r<3;r++) {
for(int k=0;k<3;k++) {
const double ark=a.at(r,k);
for(int col=0;col<3;col++) {
c.set(r,col,c.at(r,col)+ark*b.at(k,col));
}
}
}
return c;
}

Covariance3x3 mat3_transpose(const Covariance3x3& a) {
Covariance3x3 t=Covariance3x3::zero();
for(int r=0;r<3;r++) {
for(int c=0;c<3;c++) {
t.set(r,c,a.at(c,r));
}
}
return t;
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

TransformSE2 TransformSE2::identity() {
return TransformSE2{0.0,0.0,0.0};
}

bool TransformSE2::is_finite() const {
return std::isfinite(x)&&std::isfinite(y)&&std::isfinite(yaw);
}

TransformSE2 TransformSE2::inverse() const {
if(!is_finite()) {
return identity();
}
const double c=std::cos(yaw);
const double s=std::sin(yaw);
TransformSE2 inv;
inv.x=-c*x-s*y;
inv.y=s*x-c*y;
inv.yaw=normalize_angle(-yaw);
return inv;
}

Point2D TransformSE2::transform_point(const Point2D& point) const {
const double c=std::cos(yaw);
const double s=std::sin(yaw);
Point2D out;
out.x=x+c*point.x-s*point.y;
out.y=y+s*point.x+c*point.y;
return out;
}

TransformSE2 compose(
const TransformSE2& a_to_b,
const TransformSE2& b_to_c
) {
const double c=std::cos(a_to_b.yaw);
const double s=std::sin(a_to_b.yaw);
TransformSE2 out;
out.x=a_to_b.x+c*b_to_c.x-s*b_to_c.y;
out.y=a_to_b.y+s*b_to_c.x+c*b_to_c.y;
out.yaw=normalize_angle(a_to_b.yaw+b_to_c.yaw);
return out;
}

Covariance3x3 Covariance3x3::zero() {
return Covariance3x3{};
}

Covariance3x3 Covariance3x3::diagonal(
double var_x,
double var_y,
double var_yaw
) {
Covariance3x3 m=zero();
m.set(0,0,var_x);
m.set(1,1,var_y);
m.set(2,2,var_yaw);
return m;
}

double Covariance3x3::at(
int row,
int col
) const {
return data[static_cast<std::size_t>(row*3+col)];
}

void Covariance3x3::set(
int row,
int col,
double value
) {
data[static_cast<std::size_t>(row*3+col)]=value;
}

bool Covariance3x3::is_finite() const {
for(double v:data) {
if(!std::isfinite(v)) {
return false;
}
}
return true;
}

bool Covariance3x3::is_symmetric(double tol) const {
return std::fabs(at(0,1)-at(1,0))<=tol&&std::fabs(at(0,2)-at(2,0))<=tol&&std::fabs(at(1,2)-at(2,1))<=tol;
}

void Covariance3x3::symmetrize() {
for(int r=0;r<3;r++) {
for(int c=r+1;c<3;c++) {
const double avg=0.5*(at(r,c)+at(c,r));
set(r,c,avg);
set(c,r,avg);
}
}
}

bool TransformChainSE2::set_transform(
const std::string& parent_frame,
const std::string& child_frame,
const TransformSE2& tf,
std::string* error_out
) {
if(parent_frame.empty()||child_frame.empty()) {
if(error_out!=nullptr) {
*error_out="坐标系名称不能为空";
}
return false;
}
if(parent_frame==child_frame) {
if(error_out!=nullptr) {
*error_out="不允许设置自环变换";
}
return false;
}
if(!tf.is_finite()) {
if(error_out!=nullptr) {
*error_out="变换矩阵包含 NaN/Inf";
}
return false;
}
// 防止引入有向环：从 parent 向上回溯若能回到 child 则拒绝
std::string cur=parent_frame;
int hops=0;
while(hops<MAX_CHAIN_HOPS) {
auto it=child_to_parent_.find(cur);
if(it==child_to_parent_.end()) {
break;
}
if(it->second.parent==child_frame) {
if(error_out!=nullptr) {
*error_out="检测到坐标系树成环，已拒绝";
}
return false;
}
cur=it->second.parent;
hops++;
}
TransformSE2 norm_tf=tf;
norm_tf.yaw=normalize_angle(tf.yaw);
child_to_parent_[child_frame]=Edge{parent_frame,norm_tf};
return true;
}

bool TransformChainSE2::has_frame(const std::string& frame) const {
if(child_to_parent_.find(frame)!=child_to_parent_.end()) {
return true;
}
for(const auto& kv:child_to_parent_) {
if(kv.second.parent==frame) {
return true;
}
}
return false;
}

void TransformChainSE2::clear() {
child_to_parent_.clear();
}

bool TransformChainSE2::build_root_chain(
const std::string& start_frame,
std::vector<std::pair<std::string,TransformSE2>>& chain_out,
std::string* error_out
) const {
chain_out.clear();
std::unordered_set<std::string> visited;
std::string cur=start_frame;
TransformSE2 cur_to_start=TransformSE2::identity();
chain_out.emplace_back(cur,cur_to_start);
visited.insert(cur);

for(int hops=0;hops<MAX_CHAIN_HOPS;hops++) {
auto it=child_to_parent_.find(cur);
if(it==child_to_parent_.end()) {
return true;
}
const std::string& next_parent=it->second.parent;
if(visited.find(next_parent)!=visited.end()) {
if(error_out!=nullptr) {
*error_out="变换链中检测到环路";
}
return false;
}
// T_{parent -> start} = T_{parent -> cur} * T_{cur -> start}
cur_to_start=compose(it->second.tf,cur_to_start);
cur=next_parent;
visited.insert(cur);
chain_out.emplace_back(cur,cur_to_start);
}
if(error_out!=nullptr) {
*error_out="变换链深度超出上限";
}
return false;
}

bool TransformChainSE2::lookup_transform(
const std::string& target_frame,
const std::string& source_frame,
TransformSE2& out_tf,
std::string* error_out
) const {
if(target_frame.empty()||source_frame.empty()) {
if(error_out!=nullptr) {
*error_out="查询坐标系名称不能为空";
}
return false;
}
if(target_frame==source_frame) {
out_tf=TransformSE2::identity();
return true;
}
if(!has_frame(target_frame)||!has_frame(source_frame)) {
if(error_out!=nullptr) {
*error_out="目标或源坐标系不存在";
}
return false;
}

std::vector<std::pair<std::string,TransformSE2>> src_chain;
std::vector<std::pair<std::string,TransformSE2>> tgt_chain;
if(!build_root_chain(source_frame,src_chain,error_out)) {
return false;
}
if(!build_root_chain(target_frame,tgt_chain,error_out)) {
return false;
}

// 寻找最近公共祖先（LCA）：T_{target -> source} = T_{lca -> target}^{-1} * T_{lca -> source}
for(const auto& s_node:src_chain) {
for(const auto& t_node:tgt_chain) {
if(s_node.first==t_node.first) {
out_tf=compose(t_node.second.inverse(),s_node.second);
return true;
}
}
}
if(error_out!=nullptr) {
*error_out="坐标系之间不连通";
}
return false;
}

bool TransformChainSE2::transform_point(
const std::string& target_frame,
const std::string& source_frame,
const Point2D& in_point,
Point2D& out_point,
std::string* error_out
) const {
if(!std::isfinite(in_point.x)||!std::isfinite(in_point.y)) {
if(error_out!=nullptr) {
*error_out="输入点包含 NaN/Inf";
}
return false;
}
TransformSE2 tf;
if(!lookup_transform(target_frame,source_frame,tf,error_out)) {
return false;
}
out_point=tf.transform_point(in_point);
return true;
}

OdomIntegratorSE2::OdomIntegratorSE2() {
pose_=TransformSE2::identity();
cov_=Covariance3x3::zero();
}

bool OdomIntegratorSE2::reset(
const TransformSE2& initial_pose,
const Covariance3x3& initial_cov
) {
if(!initial_pose.is_finite()||!initial_cov.is_finite()) {
return false;
}
pose_=initial_pose;
pose_.yaw=normalize_angle(initial_pose.yaw);
cov_=initial_cov;
cov_.symmetrize();
total_distance_=0.0;
total_time_=0.0;
step_count_=0;
return true;
}

bool OdomIntegratorSE2::update_twist(
double linear_vel,
double angular_vel,
double dt,
double sigma_v,
double sigma_w
) {
if(!std::isfinite(linear_vel)||!std::isfinite(angular_vel)||!std::isfinite(dt)) {
return false;
}
if(dt<=0.0||dt>MAX_INTEGRATE_DT) {
return false;
}
if(!std::isfinite(sigma_v)||!std::isfinite(sigma_w)||sigma_v<0.0||sigma_w<0.0) {
return false;
}

// 1. 中点航位推算（二阶精度，兼容直线与原地旋转）
const double ds=linear_vel*dt;
const double dtheta=angular_vel*dt;
const double theta_mid=pose_.yaw+0.5*dtheta;
const double c=std::cos(theta_mid);
const double s=std::sin(theta_mid);

pose_.x+=ds*c;
pose_.y+=ds*s;
pose_.yaw=normalize_angle(pose_.yaw+dtheta);

// 2. 状态雅可比 F = d(pose_next)/d(pose)
Covariance3x3 f=Covariance3x3::diagonal(1.0,1.0,1.0);
f.set(0,2,-ds*s);
f.set(1,2,ds*c);

// 3. 过程噪声传播：P' = F * P * F^T + G * Q * G^T
const double var_v=sigma_v*sigma_v;
const double var_w=sigma_w*sigma_w;
const double g00=dt*c;
const double g01=-0.5*ds*dt*s;
const double g10=dt*s;
const double g11=0.5*ds*dt*c;
const double g21=dt;

Covariance3x3 q_world=Covariance3x3::zero();
q_world.set(0,0,g00*g00*var_v+g01*g01*var_w);
q_world.set(0,1,g00*g10*var_v+g01*g11*var_w);
q_world.set(0,2,g01*g21*var_w);
q_world.set(1,0,q_world.at(0,1));
q_world.set(1,1,g10*g10*var_v+g11*g11*var_w);
q_world.set(1,2,g11*g21*var_w);
q_world.set(2,0,q_world.at(0,2));
q_world.set(2,1,q_world.at(1,2));
q_world.set(2,2,g21*g21*var_w);

Covariance3x3 propagated=mat3_mul(mat3_mul(f,cov_),mat3_transpose(f));
for(std::size_t i=0;i<9;i++) {
propagated.data[i]+=q_world.data[i];
}
propagated.symmetrize();
cov_=propagated;

total_distance_+=std::fabs(ds);
total_time_+=dt;
step_count_++;
return true;
}

bool OdomIntegratorSE2::update_diff_drive(
double ds_left,
double ds_right,
double wheel_base,
double sigma_wheel
) {
if(!std::isfinite(ds_left)||!std::isfinite(ds_right)||!std::isfinite(wheel_base)||wheel_base<=0.0) {
return false;
}
if(!std::isfinite(sigma_wheel)||sigma_wheel<0.0) {
return false;
}
const double ds=0.5*(ds_right+ds_left);
const double dtheta=(ds_right-ds_left)/wheel_base;
const double sigma_v=sigma_wheel/std::sqrt(2.0);
const double sigma_w=std::sqrt(2.0)*sigma_wheel/wheel_base;
return update_twist(ds,dtheta,1.0,sigma_v,sigma_w);
}

const TransformSE2& OdomIntegratorSE2::pose() const {
return pose_;
}

const Covariance3x3& OdomIntegratorSE2::covariance() const {
return cov_;
}

double OdomIntegratorSE2::total_distance() const {
return total_distance_;
}

double OdomIntegratorSE2::total_time() const {
return total_time_;
}

int OdomIntegratorSE2::step_count() const {
return step_count_;
}

}  // namespace day33_se2
