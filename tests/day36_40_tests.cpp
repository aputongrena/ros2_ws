#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <new>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "jazzy_cpp_smoke/day31_costmap.hpp"
#include "jazzy_cpp_smoke/day32_rpp_controller.hpp"
#include "jazzy_cpp_smoke/day33_se2_odom.hpp"
#include "jazzy_cpp_smoke/day36_mppi_controller.hpp"
#include "jazzy_cpp_smoke/day37_hybrid_astar.hpp"
#include "jazzy_cpp_smoke/day38_pose_graph.hpp"
#include "jazzy_cpp_smoke/day39_plugin_param_manager.hpp"
#include "jazzy_cpp_smoke/day40_benchmark_suite.hpp"

// 仅在非 ASan/UBSan 构建下接管全局 operator new，验证 Day 36 MPPI 热路径零堆分配
#if !defined(__SANITIZE_ADDRESS__)
static std::atomic<bool> g_track_alloc{false};
static std::atomic<std::size_t> g_alloc_count{0};

__attribute__((noinline))
void* operator new(std::size_t sz) {
if(g_track_alloc.load(std::memory_order_relaxed)) {
g_alloc_count.fetch_add(1,std::memory_order_relaxed);
}
void* p=std::malloc(sz==0?1:sz);
if(p==nullptr) {
throw std::bad_alloc();
}
return p;
}

__attribute__((noinline))
void* operator new[](std::size_t sz) {
if(g_track_alloc.load(std::memory_order_relaxed)) {
g_alloc_count.fetch_add(1,std::memory_order_relaxed);
}
void* p=std::malloc(sz==0?1:sz);
if(p==nullptr) {
throw std::bad_alloc();
}
return p;
}

__attribute__((noinline))
void operator delete(void* p) noexcept {
std::free(p);
}

__attribute__((noinline))
void operator delete(
void* p,
std::size_t
) noexcept {
std::free(p);
}

__attribute__((noinline))
void operator delete[](void* p) noexcept {
std::free(p);
}

__attribute__((noinline))
void operator delete[](
void* p,
std::size_t
) noexcept {
std::free(p);
}
#endif

namespace {

int g_passed=0;
int g_failed=0;

void check_true(
bool cond,
const char* name
) {
if(cond) {
g_passed++;
} else {
g_failed++;
std::cerr<<"[FAIL] "<<name<<std::endl;
}
}

bool near(
double a,
double b,
double tol=1e-6
) {
return std::fabs(a-b)<=tol;
}

day31_costmap::LayeredCostmap2D make_room_costmap(
int w=40,
int h=40,
double res=0.2
) {
day31_costmap::CostmapConfig cfg;
cfg.width=w;
cfg.height=h;
cfg.resolution=res;
cfg.origin_x=0.0;
cfg.origin_y=0.0;
cfg.inscribed_radius=0.22;
cfg.inflation_radius=0.58;
cfg.cost_scaling_factor=4.0;
day31_costmap::LayeredCostmap2D cm(cfg);
for(int x=0;x<w;x++) {
cm.set_static_cell(x,0,day31_costmap::COST_LETHAL);
cm.set_static_cell(x,h-1,day31_costmap::COST_LETHAL);
}
for(int y=0;y<h;y++) {
cm.set_static_cell(0,y,day31_costmap::COST_LETHAL);
cm.set_static_cell(w-1,y,day31_costmap::COST_LETHAL);
}
cm.update_master();
return cm;
}

// ---------- Day 39 测试用插件与普通回调钩子 ----------
class MockNavPlugin: public day39_plugin_params::INavPlugin {
public:
MockNavPlugin(
std::string category,
std::string name,
bool fail_cfg=false,
bool throw_cfg=false,
bool throw_unknown=false
)
: category_(std::move(category)),
  name_(std::move(name)),
  fail_cfg_(fail_cfg),
  throw_cfg_(throw_cfg),
  throw_unknown_(throw_unknown) {
}

std::string name() const override {
return name_;
}

std::string category() const override {
return category_;
}

bool configure(
const day39_plugin_params::NavParamSnapshot& snapshot,
std::string& error_out
) override {
if(throw_unknown_) {
throw 42;
}
if(throw_cfg_) {
throw std::runtime_error("模拟插件 configure 异常");
}
if(fail_cfg_) {
error_out="模拟插件 configure 拒绝";
return false;
}
configured_version_=snapshot.version;
return true;
}

std::uint64_t configured_version() const {
return configured_version_;
}

private:
std::string category_;
std::string name_;
bool fail_cfg_=false;
bool throw_cfg_=false;
bool throw_unknown_=false;
std::uint64_t configured_version_=0;
};

bool hook_reject_all(
const day39_plugin_params::NavParamSnapshot&,
std::string& error_out
) {
error_out="钩子拒绝切换";
return false;
}

bool hook_throw_std_exc(
const day39_plugin_params::NavParamSnapshot&,
std::string&
) {
throw std::runtime_error("模拟提交钩子异常");
}

bool hook_throw_unknown(
const day39_plugin_params::NavParamSnapshot&,
std::string&
) {
throw 99;
}

bool hook_accept_if_slow(
const day39_plugin_params::NavParamSnapshot& candidate,
std::string& error_out
) {
if(candidate.max_linear_vel>2.0) {
error_out="高速模式被安全钩子拦截";
return false;
}
return true;
}

// =========================================================================
// Day 36：无堆分配固定容量 MPPI 采样局部控制器
// =========================================================================
void run_day36_tests() {
using namespace day36_mppi;
const double nan=std::numeric_limits<double>::quiet_NaN();
const double inf=std::numeric_limits<double>::infinity();

// 1. 非法配置拦截
{
MppiConfig bad;
bad.num_samples=0;
check_true(!MppiController(bad).is_valid(),"day36 num_samples=0 rejected");
}
{
MppiConfig bad;
bad.num_samples=kMaxSamples+1;
check_true(!MppiController(bad).is_valid(),"day36 num_samples>max rejected");
}
{
MppiConfig bad;
bad.horizon_steps=0;
check_true(!MppiController(bad).is_valid(),"day36 horizon=0 rejected");
}
{
MppiConfig bad;
bad.horizon_steps=kMaxHorizon+1;
check_true(!MppiController(bad).is_valid(),"day36 horizon>max rejected");
}
{
MppiConfig bad;
bad.dt=0.0;
check_true(!MppiController(bad).is_valid(),"day36 dt=0 rejected");
}
{
MppiConfig bad;
bad.dt=nan;
check_true(!MppiController(bad).is_valid(),"day36 dt=NaN rejected");
}
{
MppiConfig bad;
bad.temperature_lambda=0.0;
check_true(!MppiController(bad).is_valid(),"day36 lambda=0 rejected");
}
{
MppiConfig bad;
bad.temperature_lambda=-1.0;
check_true(!MppiController(bad).is_valid(),"day36 lambda<0 rejected");
}
{
MppiConfig bad;
bad.temperature_lambda=inf;
check_true(!MppiController(bad).is_valid(),"day36 lambda=Inf rejected");
}
{
MppiConfig bad;
bad.noise_std_v=-0.1;
check_true(!MppiController(bad).is_valid(),"day36 negative noise_std_v rejected");
}
{
MppiConfig bad;
bad.min_linear_vel=0.8;
bad.max_linear_vel=0.5;
check_true(!MppiController(bad).is_valid(),"day36 min_v>max_v rejected");
}
{
MppiConfig bad;
bad.max_angular_vel=0.0;
check_true(!MppiController(bad).is_valid(),"day36 max_w=0 rejected");
}
{
MppiConfig bad;
bad.obstacle_weight=-2.0;
check_true(!MppiController(bad).is_valid(),"day36 negative obstacle_weight rejected");
}
{
MppiConfig bad;
bad.goal_tolerance=0.0;
check_true(!MppiController(bad).is_valid(),"day36 zero goal_tolerance rejected");
}

// 2. Softmax 数值稳定性校验
{
double w[4]={};
double ess=0.0;
double costs[4]={0.0,1.0,2.0,3.0};
check_true(!compute_softmax_weights(nullptr,4,1.0,w,ess),"day36 softmax nullptr costs rejected");
check_true(!compute_softmax_weights(costs,0,1.0,w,ess),"day36 softmax count=0 rejected");
check_true(!compute_softmax_weights(costs,4,0.0,w,ess),"day36 softmax lambda=0 rejected");
double bad_costs[2]={0.0,nan};
check_true(!compute_softmax_weights(bad_costs,2,1.0,w,ess),"day36 softmax NaN cost rejected");

double big_costs[4]={1e6,1e6+1.0,1e6+2.0,1e6+3.0};
double w_small[4]={};
double w_big[4]={};
double ess_small=0.0;
double ess_big=0.0;
check_true(compute_softmax_weights(costs,4,1.0,w_small,ess_small),"day36 softmax small costs ok");
check_true(compute_softmax_weights(big_costs,4,1.0,w_big,ess_big),"day36 softmax 1e6 shifted costs ok");
double sum_big=w_big[0]+w_big[1]+w_big[2]+w_big[3];
check_true(near(sum_big,1.0,1e-12),"day36 softmax shifted weights sum to 1");
check_true(near(w_small[0],w_big[0],1e-10)&&near(w_small[3],w_big[3],1e-10),"day36 softmax shift invariance exact");

double neg_costs[3]={-1e6,-1e6+0.5,-1e6+1.0};
double w_neg[3]={};
double ess_neg=0.0;
check_true(compute_softmax_weights(neg_costs,3,0.5,w_neg,ess_neg)&&near(w_neg[0]+w_neg[1]+w_neg[2],1.0,1e-12),"day36 softmax -1e6 costs stable");

double w_cold[4]={};
double ess_cold=0.0;
check_true(compute_softmax_weights(costs,4,1e-12,w_cold,ess_cold),"day36 softmax extreme low temp ok");
check_true(near(w_cold[0],1.0,1e-12)&&near(ess_cold,1.0,1e-9),"day36 softmax extreme low temp selects best one-hot");

double same_costs[4]={5.0,5.0,5.0,5.0};
double w_uni[4]={};
double ess_uni=0.0;
check_true(compute_softmax_weights(same_costs,4,1.0,w_uni,ess_uni),"day36 softmax identical costs ok");
check_true(near(w_uni[0],0.25,1e-12)&&near(ess_uni,4.0,1e-9),"day36 softmax identical costs uniform ESS=N");
}

// 3. 确定性 RNG 与 seed=0 防护
{
FixedRng r0(0);
FixedRng r1(12345ULL);
FixedRng r2(12345ULL);
const double u0=r0.next_uniform01();
check_true(u0>0.0&&u0<=1.0,"day36 rng seed=0 safe uniform");
check_true(near(r1.next_normal(),r2.next_normal(),1e-15),"day36 rng identical seed reproducible");
check_true(near(r1.next_normal(),r2.next_normal(),1e-15),"day36 rng spare gaussian reproducible");
}

// 4. 运行期边界拦截与无堆分配验证
const day32_rpp::Pose2D line_path[5]={
{1.0,4.0,0.0},{2.0,4.0,0.0},{3.0,4.0,0.0},{4.0,4.0,0.0},{5.0,4.0,0.0}
};
auto cm=make_room_costmap();
{
MppiConfig cfg;
cfg.num_samples=48;
cfg.horizon_steps=12;
MppiController ctrl(cfg);
check_true(!ctrl.compute_control({nan,4.0,0.0},0.0,0.0,line_path,5,&cm).valid,"day36 NaN pose rejected");
check_true(!ctrl.compute_control({1.0,4.0,0.0},inf,0.0,line_path,5,&cm).valid,"day36 Inf linear vel rejected");
check_true(!ctrl.compute_control({1.0,4.0,0.0},0.0,0.0,nullptr,5,&cm).valid,"day36 nullptr path rejected");
check_true(!ctrl.compute_control({1.0,4.0,0.0},0.0,0.0,line_path,0,&cm).valid,"day36 empty path rejected");
day32_rpp::Pose2D bad_path[2]={{1.0,4.0,0.0},{nan,4.0,0.0}};
check_true(!ctrl.compute_control({1.0,4.0,0.0},0.0,0.0,bad_path,2,&cm).valid,"day36 NaN path point rejected");

day31_costmap::CostmapConfig bad_cm_cfg;
bad_cm_cfg.width=0;
day31_costmap::LayeredCostmap2D bad_cm(bad_cm_cfg);
check_true(!ctrl.compute_control({1.0,4.0,0.0},0.0,0.0,line_path,5,&bad_cm).valid,"day36 invalid costmap rejected");

auto arrived=ctrl.compute_control({4.95,4.0,0.0},0.3,0.1,line_path,5,&cm);
check_true(arrived.valid&&arrived.reached_goal&&arrived.linear_x==0.0&&arrived.angular_z==0.0,"day36 reached goal stops cleanly");

// 零堆分配验证（非 ASan 构建直接计数 operator new）
ctrl.reset(777ULL);
#if !defined(__SANITIZE_ADDRESS__)
g_alloc_count.store(0,std::memory_order_relaxed);
g_track_alloc.store(true,std::memory_order_relaxed);
const auto zout=ctrl.compute_control({1.2,4.0,0.0},0.2,0.0,line_path,5,&cm);
g_track_alloc.store(false,std::memory_order_relaxed);
check_true(zout.valid&&g_alloc_count.load()==0,"day36 zero heap allocation in compute_control");
#else
const auto zout=ctrl.compute_control({1.2,4.0,0.0},0.2,0.0,line_path,5,&cm);
check_true(zout.valid,"day36 compute_control valid under ASan");
#endif
check_true(zout.linear_x>=cfg.min_linear_vel&&zout.linear_x<=cfg.max_linear_vel,"day36 linear vel within bounds");
check_true(std::fabs(zout.angular_z)<=cfg.max_angular_vel,"day36 angular vel within bounds");
check_true(zout.predicted_count==cfg.horizon_steps+1,"day36 predicted trajectory length exact");
check_true(zout.effective_sample_size>=1.0&&zout.effective_sample_size<=static_cast<double>(cfg.num_samples),"day36 ESS within [1, K]");
}

// 5. 同种子可复现与 reset() 还原
{
MppiConfig cfg;
cfg.random_seed=999ULL;
cfg.num_samples=40;
cfg.horizon_steps=10;
MppiController c1(cfg);
MppiController c2(cfg);
const auto o1=c1.compute_control({1.2,4.0,0.0},0.1,0.0,line_path,5,&cm);
const auto o2=c2.compute_control({1.2,4.0,0.0},0.1,0.0,line_path,5,&cm);
check_true(near(o1.linear_x,o2.linear_x,1e-12)&&near(o1.angular_z,o2.angular_z,1e-12),"day36 identical seed identical output");
(void)c1.compute_control({1.5,4.1,0.1},0.3,0.2,line_path,5,&cm);
c1.reset(999ULL);
const auto o3=c1.compute_control({1.2,4.0,0.0},0.1,0.0,line_path,5,&cm);
check_true(near(o1.linear_x,o3.linear_x,1e-12)&&near(o1.angular_z,o3.angular_z,1e-12),"day36 reset reproduces exact output");
check_true(c1.warm_linear(kMaxHorizon+2)==0.0&&c1.warm_angular(kMaxHorizon+2)==0.0,"day36 warm accessor out-of-range safe");
}

// 6. 平滑正则与障碍全包围 fail-closed 刹停
{
MppiConfig low_sm;
low_sm.random_seed=2027ULL;
low_sm.smoothness_weight=0.0;
low_sm.num_samples=48;
MppiConfig high_sm=low_sm;
high_sm.smoothness_weight=20.0;
MppiController c_low(low_sm);
MppiController c_high(high_sm);
const auto o_low=c_low.compute_control({1.2,4.0,0.0},0.0,0.0,line_path,5,&cm);
const auto o_high=c_high.compute_control({1.2,4.0,0.0},0.0,0.0,line_path,5,&cm);
double tv_low=std::fabs(o_low.linear_x)+std::fabs(o_low.angular_z);
double tv_high=std::fabs(o_high.linear_x)+std::fabs(o_high.angular_z);
for(std::size_t t=1;t+1<low_sm.horizon_steps;t++) {
tv_low+=std::fabs(c_low.warm_linear(t)-c_low.warm_linear(t-1))+
std::fabs(c_low.warm_angular(t)-c_low.warm_angular(t-1));
tv_high+=std::fabs(c_high.warm_linear(t)-c_high.warm_linear(t-1))+
std::fabs(c_high.warm_angular(t)-c_high.warm_angular(t-1));
}
check_true(tv_high<tv_low,"day36 higher smoothness weight reduces horizon total variation");

auto boxed=make_room_costmap();
for(int mx=18;mx<=22;mx++) {
for(int my=18;my<=22;my++) {
if(!(mx==20&&my==20)) {
boxed.set_static_cell(mx,my,day31_costmap::COST_LETHAL);
}
}
}
boxed.update_master();
MppiConfig cfg;
cfg.num_samples=32;
cfg.horizon_steps=10;
MppiController c_box(cfg);
const day32_rpp::Pose2D target_far[2]={{4.1,4.1,0.0},{6.0,4.1,0.0}};
const auto o_box=c_box.compute_control({4.1,4.1,0.0},0.0,0.0,target_far,2,&boxed);
check_true(o_box.valid&&o_box.all_collided&&o_box.linear_x==0.0&&o_box.angular_z==0.0,"day36 all-collided box triggers zero-speed fail-closed");
}

// 7. 直线路径闭环跟随到达终点
{
MppiConfig cfg;
cfg.num_samples=48;
cfg.horizon_steps=12;
cfg.goal_tolerance=0.25;
cfg.random_seed=42ULL;
MppiController ctrl(cfg);
day33_se2::OdomIntegratorSE2 odom;
odom.reset(day33_se2::TransformSE2{1.0,4.0,0.15});
bool reached=false;
bool hit=false;
double v=0.0;
double w=0.0;
for(int s=0;s<160;s++) {
const auto p=odom.pose();
const auto o=ctrl.compute_control({p.x,p.y,p.yaw},v,w,line_path,5,&cm);
if(o.reached_goal) {
reached=true;
break;
}
v=o.linear_x;
w=o.angular_z;
odom.update_twist(v,w,0.1);
if(cm.get_cost_world(odom.pose().x,odom.pose().y)==day31_costmap::COST_LETHAL) {
hit=true;
}
}
check_true(reached&&!hit,"day36 MPPI closed-loop reaches goal collision-free");
}
}

// =========================================================================
// Day 37：2D Hybrid A*（Reeds-Shepp/圆弧原语简化版）
// =========================================================================
void run_day37_tests() {
using namespace day37_hybrid_astar;
const double nan=std::numeric_limits<double>::quiet_NaN();
const double pi=3.14159265358979323846;

// 1. 非法配置拦截
{
HybridAStarConfig bad;
bad.min_turning_radius=0.01;
check_true(!HybridAStarPlanner(bad).is_valid(),"day37 too-small radius rejected");
}
{
HybridAStarConfig bad;
bad.min_turning_radius=nan;
check_true(!HybridAStarPlanner(bad).is_valid(),"day37 NaN radius rejected");
}
{
HybridAStarConfig bad;
bad.num_heading_bins=4;
check_true(!HybridAStarPlanner(bad).is_valid(),"day37 bins<8 rejected");
}
{
HybridAStarConfig bad;
bad.num_heading_bins=100;
check_true(!HybridAStarPlanner(bad).is_valid(),"day37 bins>72 rejected");
}
{
HybridAStarConfig bad;
bad.step_length=0.0;
check_true(!HybridAStarPlanner(bad).is_valid(),"day37 step_length=0 rejected");
}
{
HybridAStarConfig bad;
bad.reverse_penalty=0.5;
check_true(!HybridAStarPlanner(bad).is_valid(),"day37 reverse_penalty<1 rejected");
}
{
HybridAStarConfig bad;
bad.max_expansions=0;
check_true(!HybridAStarPlanner(bad).is_valid(),"day37 max_expansions=0 rejected");
}

// 2. 朝向离散桶映射边界
{
HybridAStarPlanner planner;
check_true(planner.yaw_to_bin(0.0)==0,"day37 yaw_to_bin(0)==0");
check_true(planner.yaw_to_bin(2.0*pi)>=0&&planner.yaw_to_bin(2.0*pi)<36,"day37 yaw_to_bin(2pi) in range");
check_true(planner.yaw_to_bin(-1e-4)==35,"day37 yaw_to_bin(-eps) wraps to last bin");
check_true(planner.yaw_to_bin(nan)==0,"day37 yaw_to_bin(NaN) falls back safely");
}

// 3. 解析 CSC（Dubins 前进 + 简化版 Reeds-Shepp 倒车）几何精度
{
const double r=0.8;
check_true(!compute_shortest_csc({nan,0.0,0.0},{2.0,0.0,0.0},r).valid,"day37 CSC NaN start rejected");
check_true(!compute_shortest_csc({0.0,0.0,0.0},{2.0,0.0,0.0},0.0).valid,"day37 CSC zero radius rejected");

const day32_rpp::Pose2D fwd_cases[4][2]={
{{0.0,0.0,0.0},{3.0,0.0,0.0}},
{{0.0,0.0,0.0},{2.5,2.0,pi*0.5}},
{{0.0,0.0,0.0},{2.5,-2.0,-pi*0.5}},
{{0.0,0.0,pi*0.5},{3.0,0.5,-pi*0.25}}
};
bool all_fwd_exact=true;
for(int i=0;i<4;i++) {
const auto csc=compute_shortest_csc(fwd_cases[i][0],fwd_cases[i][1],r,false);
const auto pts=sample_csc_path(fwd_cases[i][0],csc,0.08);
if(!csc.valid||csc.reverse||pts.empty()||!verify_path_kinematics(pts,r,1e-4)) {
all_fwd_exact=false;
break;
}
const auto& end_p=pts.back();
const double pe=std::hypot(end_p.x-fwd_cases[i][1].x,end_p.y-fwd_cases[i][1].y);
const double ye=std::fabs(day32_rpp::normalize_angle(end_p.yaw-fwd_cases[i][1].yaw));
if(pe>1e-3||ye>1e-3) {
all_fwd_exact=false;
}
}
check_true(all_fwd_exact,"day37 all 4 forward CSC maneuvers hit goal & satisfy R_min");

// 倒车直线与倒车弯弧
const auto rev_straight=compute_shortest_csc({3.0,2.0,0.0},{1.0,2.0,0.0},r,true);
const auto rev_s_pts=sample_csc_path({3.0,2.0,0.0},rev_straight,0.08);
check_true(rev_straight.valid&&rev_straight.reverse&&near(rev_straight.total_length,2.0,1e-3),"day37 reverse straight CSC shortest");
check_true(!rev_s_pts.empty()&&near(rev_s_pts.back().x,1.0,1e-3)&&near(rev_s_pts.back().y,2.0,1e-3),"day37 reverse straight CSC endpoint exact");

const day32_rpp::Pose2D rs_s{3.0,3.0,0.0};
const day32_rpp::Pose2D rs_g{1.2,1.8,0.45};
const auto rev_curve=compute_shortest_csc(rs_s,rs_g,r,true);
const auto rev_c_pts=sample_csc_path(rs_s,rev_curve,0.08);
check_true(rev_curve.valid&&verify_path_kinematics(rev_c_pts,r,1e-4),"day37 reverse curved CSC kinematics valid");
check_true(!rev_c_pts.empty()&&std::hypot(rev_c_pts.back().x-rs_g.x,rev_c_pts.back().y-rs_g.y)<1e-3&&
std::fabs(day32_rpp::normalize_angle(rev_c_pts.back().yaw-rs_g.yaw))<1e-3,"day37 reverse curved CSC endpoint exact");
}

// 4. Hybrid A* 规划边界检查
auto cm=make_room_costmap();
HybridAStarConfig cfg;
cfg.min_turning_radius=0.75;
cfg.allow_reverse=true;
HybridAStarPlanner planner(cfg);
{
day31_costmap::CostmapConfig bad_cfg;
bad_cfg.width=0;
day31_costmap::LayeredCostmap2D bad_cm(bad_cfg);
check_true(!planner.plan(bad_cm,{1.0,1.0,0.0},{3.0,3.0,0.0}).valid,"day37 invalid costmap rejected");
check_true(!planner.plan(cm,{nan,1.0,0.0},{3.0,3.0,0.0}).valid,"day37 NaN start rejected");
check_true(!planner.plan(cm,{-1.0,1.0,0.0},{3.0,3.0,0.0}).valid,"day37 out-of-bounds start rejected");
check_true(!planner.plan(cm,{0.05,0.05,0.0},{3.0,3.0,0.0}).valid,"day37 lethal wall start rejected");

const auto same=planner.plan(cm,{2.0,2.0,0.0},{2.05,2.05,0.05});
check_true(same.valid&&same.success&&same.path.size()==1,"day37 start within goal tolerance returns 1-pose success");
}

// 5. 空旷解析直连与障碍隔板运动学绕行
{
const auto open_res=planner.plan(cm,{1.4,2.0,pi*0.5},{5.8,5.4,0.0});
check_true(open_res.success&&open_res.used_analytic_expansion,"day37 open space uses analytic CSC shortcut");
check_true(verify_path_kinematics(open_res.path,cfg.min_turning_radius,1e-4),"day37 open space path obeys min_turning_radius");

// 仅前进模式绝不生成倒车段
HybridAStarConfig fwd_cfg=cfg;
fwd_cfg.allow_reverse=false;
HybridAStarPlanner fwd_planner(fwd_cfg);
auto wall_cm=make_room_costmap();
for(int my=1;my<=19;my++) {
wall_cm.set_static_cell(19,my,day31_costmap::COST_LETHAL);
}
wall_cm.update_master();
const auto det=fwd_planner.plan(wall_cm,{1.4,2.0,0.0},{6.2,2.0,0.0});
check_true(det.valid&&det.success,"day37 baffle detour succeeds in forward-only mode");
bool no_rev=true;
bool no_hit=true;
for(const auto& p:det.path) {
if(p.direction<0) {
no_rev=false;
}
if(!wall_cm.is_footprint_safe(p.x,p.y)) {
no_hit=false;
}
}
check_true(no_rev,"day37 allow_reverse=false never emits reverse poses");
check_true(no_hit,"day37 detour path strictly clears all obstacles & inscribed");
check_true(verify_path_kinematics(det.path,fwd_cfg.min_turning_radius,1e-4),"day37 detour obeys curvature limit");
check_true(to_rpp_path(det.path).size()==det.path.size(),"day37 to_rpp_path preserves point count");

// 目标完全封死时返回 valid=true, success=false
auto trap_cm=make_room_costmap();
for(int mx=28;mx<=34;mx++) {
trap_cm.set_static_cell(mx,28,day31_costmap::COST_LETHAL);
trap_cm.set_static_cell(mx,34,day31_costmap::COST_LETHAL);
}
for(int my=28;my<=34;my++) {
trap_cm.set_static_cell(28,my,day31_costmap::COST_LETHAL);
trap_cm.set_static_cell(34,my,day31_costmap::COST_LETHAL);
}
trap_cm.update_master();
HybridAStarConfig fast_cfg=fwd_cfg;
fast_cfg.max_expansions=1500;
const auto blocked=HybridAStarPlanner(fast_cfg).plan(trap_cm,{1.4,1.4,0.0},{6.2,6.2,0.0});
check_true(blocked.valid&&!blocked.success,"day37 walled-off goal cleanly fails");
}
}

// =========================================================================
// Day 38：2D 位姿图优化轻量高斯-牛顿求解器
// =========================================================================
void run_day38_tests() {
using namespace day38_pose_graph;
const double nan=std::numeric_limits<double>::quiet_NaN();
const double inf=std::numeric_limits<double>::infinity();
const double pi=3.14159265358979323846;

// 1. 节点/边校验拦截
{
PoseGraph2D g;
check_true(!g.add_node(0,nan,0.0,0.0),"day38 NaN node rejected");
check_true(g.add_node(0,0.0,0.0,0.0,true),"day38 add valid node 0");
check_true(!g.add_node(0,1.0,0.0,0.0),"day38 duplicate node id rejected");
check_true(g.add_node(1,1.0,0.0,0.0),"day38 add valid node 1");
check_true(!g.add_edge({0,0,0.0,0.0,0.0,1.0,1.0,1.0,false}),"day38 self-loop edge rejected");
check_true(!g.add_edge({0,99,1.0,0.0,0.0,1.0,1.0,1.0,false}),"day38 missing endpoint rejected");
check_true(!g.add_edge({0,1,inf,0.0,0.0,1.0,1.0,1.0,false}),"day38 Inf edge measurement rejected");
check_true(!g.add_edge({0,1,1.0,0.0,0.0,0.0,1.0,1.0,false}),"day38 zero info weight rejected");
check_true(!g.add_edge({0,1,1.0,0.0,0.0,1.0,-1.0,1.0,false}),"day38 negative info weight rejected");
check_true(g.add_edge({0,1,1.0,0.0,0.0,10.0,10.0,20.0,false}),"day38 valid odom edge accepted");
check_true(g.has_node(1)&&g.node_count()==2&&g.odometry_edge_count()==1&&g.loop_closure_edge_count()==0,"day38 counts accurate");
g.clear();
check_true(g.node_count()==0&&g.edge_count()==0,"day38 clear empties graph");
}

// 2. 优化器异常配置与特殊图
{
PoseGraph2D empty_g;
check_true(!empty_g.optimize().valid,"day38 empty graph rejected");
empty_g.add_node(0,0.0,0.0,0.0,false);
empty_g.add_node(1,1.0,0.0,0.0,false);
OptimizerConfig bad;
bad.max_iterations=0;
check_true(!empty_g.optimize(bad).valid,"day38 max_iterations=0 rejected");
OptimizerConfig maxn;
maxn.max_nodes=1;
check_true(!empty_g.optimize(maxn).valid,"day38 max_nodes exceeded rejected");
check_true(empty_g.optimize().converged,"day38 edge-free graph converges immediately");
empty_g.add_edge({0,1,1.0,0.0,0.0,5.0,5.0,5.0,false});
OptimizerConfig no_fix;
no_fix.auto_fix_first_node=false;
check_true(!empty_g.optimize(no_fix).valid,"day38 unanchored graph without auto_fix rejected");

PoseGraph2D fixed_g;
fixed_g.add_node(0,0.0,0.0,0.0,true);
fixed_g.add_node(1,1.5,0.2,0.1,true);
fixed_g.add_edge({0,1,1.0,0.0,0.0,1.0,1.0,1.0,false});
const auto rf=fixed_g.optimize();
check_true(rf.valid&&rf.converged&&rf.iterations==0,"day38 all-fixed graph terminates with 0 iters");
}

// 3. 单边与 ±pi 角度回环收敛检验
{
PoseGraph2D g;
g.add_node(0,0.0,0.0,0.0,true);
g.add_node(1,1.4,-0.3,0.4,false);
g.add_edge({0,1,1.0,0.0,0.0,10.0,10.0,10.0,false});
const auto r=g.optimize();
PoseNode2D n1;
g.get_node(1,n1);
check_true(r.converged&&r.final_cost<1e-10&&near(n1.x,1.0,1e-5)&&near(n1.y,0.0,1e-5)&&near(n1.yaw,0.0,1e-5),"day38 single edge converges exactly");

PoseGraph2D gw;
gw.add_node(0,0.0,0.0,pi-0.02,true);
gw.add_node(1,0.5,0.0,-pi+0.3,false);
gw.add_edge({0,1,1.0,0.0,0.04,10.0,10.0,20.0,false});
const auto rw=gw.optimize();
PoseNode2D nw;
gw.get_node(1,nw);
const double yaw_diff=std::fabs(day32_rpp::normalize_angle((nw.yaw-(pi-0.02))-0.04));
check_true(rw.converged&&yaw_diff<1e-5,"day38 wrap-around +-pi angle edge converges cleanly");
}

// 4. 16 节点方形闭环累计漂移修正（核心 SLAM 验收）
{
PoseGraph2D g;
const int n=16;
const double side_step=1.0;
// 生成带明显系统偏置漂移的里程计初值（每步 dx 多 0.03m, dyaw 偏 0.04 rad）
double cx=0.0;
double cy=0.0;
double cyaw=0.0;
g.add_node(0,0.0,0.0,0.0,true);
for(int i=1;i<n;i++) {
const double true_turn=((i-1)%4==3)?(pi*0.5):0.0;
const double noisy_dx=side_step+0.03;
const double noisy_dy=0.015;
const double noisy_dyaw=true_turn+0.045;
cx+=std::cos(cyaw)*noisy_dx-std::sin(cyaw)*noisy_dy;
cy+=std::sin(cyaw)*noisy_dx+std::cos(cyaw)*noisy_dy;
cyaw=day32_rpp::normalize_angle(cyaw+noisy_dyaw);
g.add_node(i,cx,cy,cyaw,false);
g.add_edge({i-1,i,noisy_dx,noisy_dy,noisy_dyaw,10.0,10.0,20.0,false});
}
// 真实闭环约束：15 -> 0（走完 4×4 方形后回到原点朝东）
g.add_edge({15,0,side_step,0.0,pi*0.5,200.0,200.0,400.0,true});

const double init_rmse=g.compute_loop_closure_rmse();
const auto res=g.optimize();
PoseNode2D anchor;
g.get_node(0,anchor);
check_true(init_rmse>0.4,"day38 square loop starts with significant drift >0.4m");
check_true(res.valid&&res.converged,"day38 square loop Gauss-Newton converges");
check_true(res.final_cost<res.initial_cost*0.05,"day38 total residual cost drops >95%");
check_true(res.final_loop_rmse_m<0.05,"day38 loop closure RMSE corrected to <0.05m");
check_true(near(anchor.x,0.0,1e-12)&&near(anchor.y,0.0,1e-12)&&near(anchor.yaw,0.0,1e-12),"day38 anchor node stays strictly fixed");
check_true(g.odometry_edge_count()==15&&g.loop_closure_edge_count()==1,"day38 edge breakdown accurate");

double ex=0.0;
double ey=0.0;
double eyaw=0.0;
check_true(!g.compute_edge_error(999,ex,ey,eyaw),"day38 out-of-range edge index returns false");
}

// 5. 高信息权回环主导测试
{
PoseGraph2D g;
g.add_node(0,0.0,0.0,0.0,true);
g.add_node(1,2.0,0.0,0.0,false);
g.add_edge({0,1,2.0,0.0,0.0,1.0,1.0,1.0,false});
g.add_edge({0,1,1.0,0.0,0.0,1000.0,1000.0,1000.0,true});
const auto res=g.optimize();
PoseNode2D n1;
g.get_node(1,n1);
check_true(res.converged&&std::fabs(n1.x-1.0)<0.01,"day38 high-weight loop edge dominates estimate");
}
}

// =========================================================================
// Day 39：线程安全导航插件工厂与参数热更新管理器
// =========================================================================
void run_day39_tests() {
using namespace day39_plugin_params;
const double nan=std::numeric_limits<double>::quiet_NaN();
const double inf=std::numeric_limits<double>::infinity();

// 1. 插件工厂注册、列表与异常拦截
{
NavPluginFactory factory;
check_true(!factory.register_plugin("","rpp",[](){ return std::make_unique<MockNavPlugin>("controller","rpp"); }),"day39 empty category rejected");
check_true(!factory.register_plugin("controller","",[](){ return std::make_unique<MockNavPlugin>("controller","rpp"); }),"day39 empty name rejected");
check_true(!factory.register_plugin("controller","null",nullptr),"day39 null creator rejected");
check_true(factory.register_plugin("controller","rpp",[](){ return std::make_unique<MockNavPlugin>("controller","rpp"); }),"day39 register rpp ok");
check_true(!factory.register_plugin("controller","rpp",[](){ return std::make_unique<MockNavPlugin>("controller","rpp"); },false),"day39 duplicate without overwrite rejected");
check_true(factory.register_plugin("controller","rpp",[](){ return std::make_unique<MockNavPlugin>("controller","rpp"); },true),"day39 overwrite=true ok");
check_true(factory.register_plugin("controller","mppi",[](){ return std::make_unique<MockNavPlugin>("controller","mppi"); }),"day39 register mppi ok");
const auto list=factory.list_plugins("controller");
check_true(list.size()==2&&list[0]=="mppi"&&list[1]=="rpp","day39 list_plugins sorted");
check_true(factory.has_plugin("controller","rpp")&&!factory.has_plugin("controller","missing"),"day39 has_plugin accurate");
check_true(factory.create_plugin("controller","missing")==nullptr,"day39 unknown plugin returns nullptr");

// 构造/返回空/configure 失败与抛异常全部拦截
factory.register_plugin("controller","throw_ctor",[]()->std::unique_ptr<INavPlugin>{ throw std::runtime_error("boom"); });
factory.register_plugin("controller","ret_null",[]()->std::unique_ptr<INavPlugin>{ return nullptr; });
factory.register_plugin("controller","fail_cfg",[](){ return std::make_unique<MockNavPlugin>("controller","fail_cfg",true,false,false); });
factory.register_plugin("controller","throw_cfg",[](){ return std::make_unique<MockNavPlugin>("controller","throw_cfg",false,true,false); });
factory.register_plugin("controller","throw_unk",[](){ return std::make_unique<MockNavPlugin>("controller","throw_unk",false,false,true); });
NavParamSnapshot snap;
check_true(factory.create_plugin("controller","throw_ctor")==nullptr,"day39 throwing creator caught");
check_true(factory.create_plugin("controller","ret_null")==nullptr,"day39 nullptr creator return caught");
check_true(factory.create_and_configure("controller","fail_cfg",snap)==nullptr,"day39 configure failure cleans up");
check_true(factory.create_and_configure("controller","throw_cfg",snap)==nullptr,"day39 configure std::exception caught");
check_true(factory.create_and_configure("controller","throw_unk",snap)==nullptr,"day39 configure unknown exception caught");
}

// 2. 热更新参数范围校验、类型校验与原子回滚
{
NavParamSnapshot bad_init;
bad_init.max_linear_vel=99.0;
ParameterHotReloadManager mgr(bad_init);
check_true(mgr.get_snapshot()!=nullptr&&near(mgr.get_snapshot()->max_linear_vel,0.6,1e-9),"day39 invalid initial snapshot sanitized to defaults");
check_true(mgr.apply_updates({})&&mgr.version()==1,"day39 empty updates noop");

check_true(mgr.apply_updates({
{"max_linear_vel",3.0},
{"min_linear_vel",0.0},
{"inflation_radius",3.0},
{"inscribed_radius",0.05},
{"mppi_temperature",0.01},
{"control_rate_hz",std::int64_t{200}}
}),"day39 exact boundary values accepted");
check_true(mgr.version()==2&&mgr.commit_count()==1,"day39 version monotonic after commit");

const auto before=mgr.get_snapshot();
check_true(!mgr.apply_updates({{"",1.0}}),"day39 empty param name rejected");
check_true(!mgr.apply_updates({{"unknown_x",1.0}}),"day39 unknown param rejected");
check_true(!mgr.apply_updates({{"max_linear_vel",std::int64_t{1}}}),"day39 wrong type int for double rejected");
check_true(!mgr.apply_updates({{"control_rate_hz",10.0}}),"day39 wrong type double for int64 rejected");
check_true(!mgr.apply_updates({{"enable_recovery",std::string("true")}}),"day39 wrong type string for bool rejected");
check_true(!mgr.apply_updates({{"max_linear_vel",nan}}),"day39 NaN param rejected");
check_true(!mgr.apply_updates({{"inflation_radius",inf}}),"day39 Inf param rejected");
check_true(!mgr.apply_updates({{"max_linear_vel",3.01}}),"day39 max_linear_vel>3.0 rejected");
check_true(!mgr.apply_updates({{"min_linear_vel",2.0},{"max_linear_vel",1.0}}),"day39 cross-field min_v>max_v rejected");
check_true(!mgr.apply_updates({{"inscribed_radius",0.8},{"inflation_radius",0.8}}),"day39 cross-field inscribed>=inflation rejected");

// 原子批量回滚：先合法后非法，旧快照完全不受污染
check_true(!mgr.apply_updates({
{"max_linear_vel",0.9},
{"mppi_temperature",-5.0}
}),"day39 mixed invalid batch rejected");
check_true(mgr.version()==2&&near(mgr.get_snapshot()->max_linear_vel,3.0,1e-9),"day39 atomic rollback preserves old snapshot");
// 读线程先前持有的不可变快照依然完好无损
check_true(before->version==2&&mgr.rejected_count()==11,"day39 rejected count exact");

// 提交钩子拒绝与异常自动回滚
mgr.set_commit_hook(hook_reject_all);
check_true(!mgr.apply_updates({{"max_linear_vel",0.8}}),"day39 hook reject triggers rollback");
check_true(mgr.version()==2&&mgr.rollback_count()==1,"day39 hook reject keeps version & counts rollback");
mgr.set_commit_hook(hook_throw_std_exc);
check_true(!mgr.apply_updates({{"max_linear_vel",0.8}}),"day39 hook exception triggers rollback");
mgr.set_commit_hook(hook_throw_unknown);
check_true(!mgr.apply_updates({{"max_linear_vel",0.8}}),"day39 hook unknown exception triggers rollback");
check_true(mgr.rollback_count()==3&&mgr.version()==2,"day39 all hook failures counted and rolled back");
mgr.set_commit_hook(nullptr);

check_true(mgr.rollback_to_previous()&&mgr.version()==1,"day39 explicit rollback returns v1");
check_true(!mgr.rollback_to_previous(),"day39 second rollback rejected when no history");
}

// 3. 插件工厂联动原子热切换
{
NavPluginFactory factory;
factory.register_plugin("planner","astar",[](){ return std::make_unique<MockNavPlugin>("planner","astar"); });
factory.register_plugin("planner","hybrid_astar",[](){ return std::make_unique<MockNavPlugin>("planner","hybrid_astar"); });
factory.register_plugin("controller","rpp",[](){ return std::make_unique<MockNavPlugin>("controller","rpp"); });
factory.register_plugin("controller","mppi",[](){ return std::make_unique<MockNavPlugin>("controller","mppi"); });
factory.register_plugin("controller","bad_mppi",[](){ return std::make_unique<MockNavPlugin>("controller","bad_mppi",false,true,false); });

ParameterHotReloadManager mgr;
auto active_p=factory.create_and_configure("planner","astar",*mgr.get_snapshot());
auto active_c=factory.create_and_configure("controller","rpp",*mgr.get_snapshot());
check_true(mgr.reload_with_factory(
factory,
{{"planner_plugin",std::string("hybrid_astar")},{"controller_plugin",std::string("mppi")}},
&active_p,
&active_c
),"day39 atomic reload to hybrid_astar+mppi ok");
check_true(active_p->name()=="hybrid_astar"&&active_c->name()=="mppi"&&mgr.version()==2,"day39 active plugins switched atomically");

check_true(!mgr.reload_with_factory(
factory,
{{"controller_plugin",std::string("bad_mppi")}},
&active_p,
&active_c
),"day39 failing plugin reload rolled back");
check_true(active_p->name()=="hybrid_astar"&&active_c->name()=="mppi"&&mgr.version()==2,"day39 old active plugins untouched on rollback");
}

// 4. 多线程读写锁并发压测（验证快照一致性、无竞争、无泄漏）
{
ParameterHotReloadManager mgr;
mgr.set_commit_hook(hook_accept_if_slow);
std::atomic<bool> stop{false};
std::atomic<bool> invariant_ok{true};
std::atomic<std::uint64_t> reads{0};

std::vector<std::thread> readers;
for(int r=0;r<4;r++) {
readers.emplace_back([&](){
while(!stop.load(std::memory_order_relaxed)) {
auto s=mgr.get_snapshot();
if(!s||s->min_linear_vel>s->max_linear_vel||s->inscribed_radius>=s->inflation_radius) {
invariant_ok.store(false,std::memory_order_relaxed);
}
reads.fetch_add(1,std::memory_order_relaxed);
}
});
}

std::vector<std::thread> writers;
for(int w=0;w<2;w++) {
writers.emplace_back([&,w](){
for(int i=0;i<150;i++) {
if((i%3)==0) {
(void)mgr.apply_updates({{"max_linear_vel",0.4+0.01*static_cast<double>((i+w)%10)}});
} else if((i%3)==1) {
(void)mgr.apply_updates({{"max_linear_vel",2.5}});
} else {
(void)mgr.apply_updates({{"min_linear_vel",2.0},{"max_linear_vel",0.5}});
}
}
});
}

for(auto& t:writers) {
t.join();
}
stop.store(true,std::memory_order_relaxed);
for(auto& t:readers) {
t.join();
}
check_true(invariant_ok.load()&&reads.load()>0&&mgr.commit_count()==100,"day39 multithreaded snapshot invariants intact");
}
}

// =========================================================================
// Day 40：端到端基准与回归套（A*+RPP vs Hybrid A*+MPPI，微秒级 P50/P99）
// =========================================================================
void run_day40_tests() {
using namespace day40_benchmark;
const double nan=std::numeric_limits<double>::quiet_NaN();

// 1. 分位数统计边界校验
check_true(compute_percentile_us({},50.0)==0.0,"day40 empty percentile returns 0");
check_true(compute_percentile_us({nan,-5.0},50.0)==0.0,"day40 invalid-only percentile returns 0");
check_true(near(compute_percentile_us({42.5},99.0),42.5,1e-9),"day40 single-element percentile exact");
const std::vector<double> vals={100.0,10.0,50.0,20.0,40.0,30.0,90.0,60.0,80.0,70.0};
check_true(near(compute_percentile_us(vals,0.0),10.0,1e-9),"day40 p0 exact");
check_true(near(compute_percentile_us(vals,-10.0),10.0,1e-9),"day40 negative p clamped to p0");
check_true(near(compute_percentile_us(vals,50.0),55.0,1e-9),"day40 p50 linear interpolation exact");
check_true(near(compute_percentile_us(vals,100.0),100.0,1e-9),"day40 p100 exact");
check_true(near(compute_percentile_us(vals,150.0),100.0,1e-9),"day40 >100 p clamped to p100");
const auto st=summarize_latency_us(vals);
check_true(st.sample_count==10&&st.min_us<=st.p50_us&&st.p50_us<=st.p95_us&&st.p95_us<=st.p99_us&&st.p99_us<=st.max_us,"day40 latency monotonicity holds");
check_true(near(st.mean_us,55.0,1e-9),"day40 mean_us exact");

// 2. 默认 3 场景合法性与起终点净空
const auto scenarios=default_scenarios();
check_true(scenarios.size()==3,"day40 has 3 default scenarios");
bool sc_ok=true;
for(const auto& sc:scenarios) {
day31_costmap::CostmapConfig tmp;
day31_costmap::LayeredCostmap2D cm(tmp);
if(!build_scenario_costmap(sc,cm)||
!cm.is_footprint_safe(sc.start.x,sc.start.y)||
!cm.is_footprint_safe(sc.goal.x,sc.goal.y)) {
sc_ok=false;
}
}
check_true(sc_ok,"day40 all benchmark scenarios valid with safe start/goal");

// 3. 完整双流水线端到端回归对比
const auto suite=run_day40_benchmark_suite(1);
check_true(suite.comparisons.size()==3,"day40 suite ran 3 comparisons");
check_true(suite.all_passed,"day40 all 3 scenarios reached goal zero-collision on both pipelines");
for(const auto& cmp:suite.comparisons) {
check_true(cmp.astar_rpp.reached_goal&&!cmp.astar_rpp.collision_occurred,"day40 A*+RPP scenario reached zero-collision");
check_true(cmp.hybrid_astar_mppi.reached_goal&&!cmp.hybrid_astar_mppi.collision_occurred,"day40 Hybrid A*+MPPI scenario reached zero-collision");
check_true(cmp.astar_rpp.step_latency.sample_count>0&&cmp.astar_rpp.step_latency.p50_us<=cmp.astar_rpp.step_latency.p99_us,"day40 A*+RPP latency stats ordered");
check_true(cmp.hybrid_astar_mppi.step_latency.sample_count>0&&cmp.hybrid_astar_mppi.step_latency.p50_us<=cmp.hybrid_astar_mppi.step_latency.p99_us,"day40 Hybrid A*+MPPI latency stats ordered");
}

// 4. 固定种子端到端复现校验
const auto rep1=run_hybrid_astar_mppi(scenarios[0],1);
const auto rep2=run_hybrid_astar_mppi(scenarios[0],1);
check_true(rep1.total_steps==rep2.total_steps&&near(rep1.executed_distance_m,rep2.executed_distance_m,1e-9),"day40 Hybrid A*+MPPI end-to-end deterministic");

// 5. 报表输出校验
const std::string report=format_benchmark_report(suite);
check_true(report.find("step_p50_us=")!=std::string::npos&&report.find("step_p99_us=")!=std::string::npos,"day40 report includes P50/P99 fields");
std::cout<<report<<std::flush;
}

}  // namespace

int main() {
run_day36_tests();
run_day37_tests();
run_day38_tests();
run_day39_tests();
run_day40_tests();
std::cout<<"DAY36_40_UNIT_TESTS: passed="<<g_passed<<" failed="<<g_failed<<std::endl;
return g_failed==0?0:1;
}
