#include "jazzy_cpp_smoke/day40_benchmark_suite.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <numeric>
#include <sstream>

#include "jazzy_cpp_smoke/day33_se2_odom.hpp"
#include "jazzy_cpp_smoke/day35_closed_loop_sim.hpp"
#include "jazzy_cpp_smoke/day36_mppi_controller.hpp"
#include "jazzy_cpp_smoke/day37_hybrid_astar.hpp"

namespace day40_benchmark {

namespace {

using SteadyClock=std::chrono::steady_clock;

double elapsed_us(
const SteadyClock::time_point& t0,
const SteadyClock::time_point& t1
) {
const std::chrono::duration<double,std::micro> diff=t1-t0;
return std::max(0.0,diff.count());
}

double compute_path_length(const std::vector<day32_rpp::Pose2D>& path) {
double len=0.0;
for(std::size_t i=1;i<path.size();i++) {
len+=std::hypot(path[i].x-path[i-1].x,path[i].y-path[i-1].y);
}
return len;
}

double compute_polyline_max_curvature(const std::vector<day32_rpp::Pose2D>& path) {
double max_k=0.0;
if(path.size()<3) {
return 0.0;
}
for(std::size_t i=1;i+1<path.size();i++) {
const double ds1=std::hypot(path[i].x-path[i-1].x,path[i].y-path[i-1].y);
const double ds2=std::hypot(path[i+1].x-path[i].x,path[i+1].y-path[i].y);
const double avg_ds=0.5*(ds1+ds2);
if(avg_ds<1e-4) {
continue;
}
const double yaw1=std::atan2(path[i].y-path[i-1].y,path[i].x-path[i-1].x);
const double yaw2=std::atan2(path[i+1].y-path[i].y,path[i+1].x-path[i].x);
const double dyaw=std::fabs(day32_rpp::normalize_angle(yaw2-yaw1));
const double k=dyaw/avg_ds;
if(k>max_k) {
max_k=k;
}
}
return max_k;
}

double probe_forward_clear(
const day31_costmap::LayeredCostmap2D& costmap,
const day33_se2::TransformSE2& pose,
double max_range
) {
const double step=costmap.config().resolution*0.5;
const double c=std::cos(pose.yaw);
const double s=std::sin(pose.yaw);
for(double d=step;d<=max_range+1e-9;d+=step) {
if(!costmap.is_footprint_safe(pose.x+d*c,pose.y+d*s)) {
return d;
}
}
return max_range;
}

}  // namespace

double compute_percentile_us(
const std::vector<double>& samples_us,
double percentile
) {
if(samples_us.empty()||!std::isfinite(percentile)) {
return 0.0;
}
std::vector<double> sorted;
sorted.reserve(samples_us.size());
for(double v:samples_us) {
if(std::isfinite(v)&&v>=0.0) {
sorted.push_back(v);
}
}
if(sorted.empty()) {
return 0.0;
}
std::sort(sorted.begin(),sorted.end());
if(sorted.size()==1) {
return sorted[0];
}
double p=percentile;
if(p<0.0) {
p=0.0;
}
if(p>100.0) {
p=100.0;
}
const double rank=(p/100.0)*static_cast<double>(sorted.size()-1);
const std::size_t lo=static_cast<std::size_t>(std::floor(rank));
const std::size_t hi=static_cast<std::size_t>(std::ceil(rank));
const double frac=rank-static_cast<double>(lo);
return sorted[lo]*(1.0-frac)+sorted[hi]*frac;
}

LatencyStatsUs summarize_latency_us(const std::vector<double>& samples_us) {
LatencyStatsUs stats;
std::vector<double> clean;
clean.reserve(samples_us.size());
for(double v:samples_us) {
if(std::isfinite(v)&&v>=0.0) {
clean.push_back(v);
}
}
if(clean.empty()) {
return stats;
}
std::sort(clean.begin(),clean.end());
stats.sample_count=clean.size();
stats.min_us=clean.front();
stats.max_us=clean.back();
const double sum=std::accumulate(clean.begin(),clean.end(),0.0);
stats.mean_us=sum/static_cast<double>(clean.size());
stats.p50_us=compute_percentile_us(clean,50.0);
stats.p95_us=compute_percentile_us(clean,95.0);
stats.p99_us=compute_percentile_us(clean,99.0);
return stats;
}

bool build_scenario_costmap(
const BenchmarkScenario& scenario,
day31_costmap::LayeredCostmap2D& out_costmap
) {
day31_costmap::CostmapConfig cm_cfg;
cm_cfg.width=scenario.map_width;
cm_cfg.height=scenario.map_height;
cm_cfg.resolution=scenario.resolution;
cm_cfg.origin_x=0.0;
cm_cfg.origin_y=0.0;
cm_cfg.inscribed_radius=0.22;
cm_cfg.inflation_radius=0.58;
cm_cfg.cost_scaling_factor=4.0;
day31_costmap::LayeredCostmap2D cm(cm_cfg);
if(!cm.is_valid()) {
return false;
}
// 外围静态墙
for(int x=0;x<cm_cfg.width;x++) {
cm.set_static_cell(x,0,day31_costmap::COST_LETHAL);
cm.set_static_cell(x,cm_cfg.height-1,day31_costmap::COST_LETHAL);
}
for(int y=0;y<cm_cfg.height;y++) {
cm.set_static_cell(0,y,day31_costmap::COST_LETHAL);
cm.set_static_cell(cm_cfg.width-1,y,day31_costmap::COST_LETHAL);
}
// 填充场景矩形静态障碍
for(const auto& obs:scenario.obstacles) {
for(double wy=obs.min_y;wy<=obs.max_y+1e-9;wy+=cm_cfg.resolution*0.5) {
for(double wx=obs.min_x;wx<=obs.max_x+1e-9;wx+=cm_cfg.resolution*0.5) {
int mx=0;
int my=0;
if(cm.world_to_map(wx,wy,mx,my)) {
cm.set_static_cell(mx,my,day31_costmap::COST_LETHAL);
}
}
}
}
cm.update_master();
out_costmap=std::move(cm);
return true;
}

std::vector<BenchmarkScenario> default_scenarios() {
std::vector<BenchmarkScenario> list;

// 场景 1：单侧隔板绕行（考验绕障平滑度）
{
BenchmarkScenario s;
s.name="corridor_detour";
s.start=day32_rpp::Pose2D{1.2,2.0,0.0};
s.goal=day32_rpp::Pose2D{6.4,5.4,0.0};
s.max_steps=320;
s.obstacles.push_back(StaticRectObstacle{3.5,0.2,3.8,3.4});
list.push_back(s);
}

// 场景 2：大角度起步 + 中心障碍柱（考验运动学圆弧规划）
{
BenchmarkScenario s;
s.name="heading_realign";
s.start=day32_rpp::Pose2D{1.4,4.0,1.5707963267948966};
s.goal=day32_rpp::Pose2D{6.2,4.0,0.0};
s.max_steps=340;
s.obstacles.push_back(StaticRectObstacle{3.6,3.6,4.1,4.3});
list.push_back(s);
}

// 场景 3：S 型错位双挡板（考验连续变向与障碍代价惩罚）
{
BenchmarkScenario s;
s.name="chicane_gate";
s.start=day32_rpp::Pose2D{1.2,4.0,0.0};
s.goal=day32_rpp::Pose2D{6.6,4.0,0.0};
s.max_steps=380;
s.obstacles.push_back(StaticRectObstacle{2.7,0.2,3.0,3.0});
s.obstacles.push_back(StaticRectObstacle{4.8,5.0,5.1,7.8});
list.push_back(s);
}

return list;
}

PipelineRunResult run_astar_rpp(
const BenchmarkScenario& scenario,
int repeat_controller_timing
) {
PipelineRunResult res;
res.scenario_name=scenario.name;
res.pipeline_name="A* + RPP";

if(scenario.dt<=0.0||scenario.max_steps<=0) {
res.reason="场景参数非法";
return res;
}
day31_costmap::CostmapConfig dummy_cfg;
day31_costmap::LayeredCostmap2D costmap(dummy_cfg);
if(!build_scenario_costmap(scenario,costmap)) {
res.reason="代价地图构建失败";
return res;
}

// 1. 规划阶段计时
const auto t_plan0=SteadyClock::now();
std::vector<day32_rpp::Pose2D> path;
const bool planned=day35_sim::plan_path_astar(costmap,scenario.start,scenario.goal,path);
const auto t_plan1=SteadyClock::now();
res.plan_time_us=elapsed_us(t_plan0,t_plan1);
res.valid=true;
res.plan_succeeded=planned;
if(!planned||path.empty()) {
res.reason="A* 规划失败";
return res;
}
res.path_points=path.size();
res.global_path_length_m=compute_path_length(path);
res.max_path_curvature=compute_polyline_max_curvature(path);

// 2. 控制闭环执行与单步微秒耗时采样
day32_rpp::RppConfig rpp_cfg;
rpp_cfg.desired_linear_vel=0.55;
rpp_cfg.min_linear_vel=0.05;
rpp_cfg.max_angular_vel=1.2;
rpp_cfg.min_lookahead_dist=0.45;
rpp_cfg.max_lookahead_dist=1.0;
rpp_cfg.goal_tolerance=scenario.goal_tolerance;
day32_rpp::RppController rpp(rpp_cfg);

day33_se2::OdomIntegratorSE2 odom;
odom.reset(day33_se2::TransformSE2{scenario.start.x,scenario.start.y,scenario.start.yaw});

std::vector<double> step_us;
step_us.reserve(static_cast<std::size_t>(scenario.max_steps));
double prev_v=0.0;
double prev_w=0.0;
double jump_sq_sum=0.0;
const int reps=std::max(1,repeat_controller_timing);

for(int step=1;step<=scenario.max_steps;step++) {
const auto cur=odom.pose();
const double obs_dist=probe_forward_clear(costmap,cur,0.95);
day32_rpp::CmdVelOutput cmd;

const auto t0=SteadyClock::now();
for(int r=0;r<reps;r++) {
cmd=rpp.compute_velocity_command(
day32_rpp::Pose2D{cur.x,cur.y,cur.yaw},
prev_v,
path,
obs_dist
);
}
const auto t1=SteadyClock::now();
step_us.push_back(elapsed_us(t0,t1)/static_cast<double>(reps));

res.total_steps=step;
if(cmd.reached_goal) {
res.reached_goal=true;
res.reason="到达目标点";
break;
}
const double v=cmd.valid?cmd.linear_x:0.0;
const double w=cmd.valid?cmd.angular_z:0.0;
const double dv=v-prev_v;
const double dw=w-prev_w;
jump_sq_sum+=dv*dv+dw*dw;
prev_v=v;
prev_w=w;

odom.update_twist(v,w,scenario.dt);
if(costmap.get_cost_world(odom.pose().x,odom.pose().y)==day31_costmap::COST_LETHAL) {
res.collision_occurred=true;
}
}

res.step_latency=summarize_latency_us(step_us);
res.executed_distance_m=odom.total_distance();
res.final_dist_to_goal_m=std::hypot(scenario.goal.x-odom.pose().x,scenario.goal.y-odom.pose().y);
res.control_smoothness_rms=(res.total_steps>0)?std::sqrt(jump_sq_sum/static_cast<double>(res.total_steps)):0.0;
if(!res.reached_goal&&res.reason.empty()) {
res.reason="达到最大步数未到达";
}
return res;
}

PipelineRunResult run_hybrid_astar_mppi(
const BenchmarkScenario& scenario,
int repeat_controller_timing
) {
PipelineRunResult res;
res.scenario_name=scenario.name;
res.pipeline_name="Hybrid A* + MPPI";

if(scenario.dt<=0.0||scenario.max_steps<=0) {
res.reason="场景参数非法";
return res;
}
day31_costmap::CostmapConfig dummy_cfg;
day31_costmap::LayeredCostmap2D costmap(dummy_cfg);
if(!build_scenario_costmap(scenario,costmap)) {
res.reason="代价地图构建失败";
return res;
}

// 1. 规划阶段计时（Hybrid A* 使用仅前进圆弧原语，便于与前向 MPPI 对齐）
day37_hybrid_astar::HybridAStarConfig ha_cfg;
ha_cfg.min_turning_radius=scenario.min_turning_radius;
ha_cfg.num_heading_bins=36;
ha_cfg.step_length=0.35;
ha_cfg.allow_reverse=false;
ha_cfg.goal_xy_tolerance=0.25;
ha_cfg.goal_yaw_tolerance=0.35;
ha_cfg.max_expansions=10000;
day37_hybrid_astar::HybridAStarPlanner planner(ha_cfg);

const auto t_plan0=SteadyClock::now();
const auto plan_res=planner.plan(costmap,scenario.start,scenario.goal);
const auto t_plan1=SteadyClock::now();
res.plan_time_us=elapsed_us(t_plan0,t_plan1);
res.valid=true;
res.plan_succeeded=plan_res.success;
if(!plan_res.success||plan_res.path.empty()) {
res.reason="Hybrid A* 规划失败: "+plan_res.reason;
return res;
}

const std::vector<day32_rpp::Pose2D> path=day37_hybrid_astar::to_rpp_path(plan_res.path);
res.path_points=path.size();
res.global_path_length_m=plan_res.path_length;
res.max_path_curvature=plan_res.max_abs_curvature;

// 2. MPPI 固定容量无堆分配局部控制闭环与微秒耗时采样
day36_mppi::MppiConfig mppi_cfg;
mppi_cfg.num_samples=48;
mppi_cfg.horizon_steps=12;
mppi_cfg.dt=scenario.dt;
mppi_cfg.temperature_lambda=1.1;
mppi_cfg.noise_std_v=0.18;
mppi_cfg.noise_std_w=0.55;
mppi_cfg.min_linear_vel=0.04;
mppi_cfg.max_linear_vel=0.60;
mppi_cfg.max_angular_vel=1.2;
mppi_cfg.path_weight=7.5;
mppi_cfg.goal_weight=9.5;
mppi_cfg.heading_weight=1.0;
mppi_cfg.smoothness_weight=1.0;
mppi_cfg.obstacle_weight=5.0;
mppi_cfg.collision_cost=1000.0;
mppi_cfg.goal_tolerance=scenario.goal_tolerance;
mppi_cfg.random_seed=20270102ULL;
day36_mppi::MppiController mppi(mppi_cfg);

day33_se2::OdomIntegratorSE2 odom;
odom.reset(day33_se2::TransformSE2{scenario.start.x,scenario.start.y,scenario.start.yaw});

std::vector<double> step_us;
step_us.reserve(static_cast<std::size_t>(scenario.max_steps));
double prev_v=0.0;
double prev_w=0.0;
double jump_sq_sum=0.0;
const int reps=std::max(1,repeat_controller_timing);

for(int step=1;step<=scenario.max_steps;step++) {
const auto cur=odom.pose();
day36_mppi::MppiOutput cmd;

const auto t0=SteadyClock::now();
for(int r=0;r<reps;r++) {
cmd=mppi.compute_control(
day32_rpp::Pose2D{cur.x,cur.y,cur.yaw},
prev_v,
prev_w,
path.data(),
path.size(),
&costmap
);
}
const auto t1=SteadyClock::now();
step_us.push_back(elapsed_us(t0,t1)/static_cast<double>(reps));

res.total_steps=step;
if(cmd.reached_goal) {
res.reached_goal=true;
res.reason="到达目标点";
break;
}
const double v=cmd.valid?cmd.linear_x:0.0;
const double w=cmd.valid?cmd.angular_z:0.0;
const double dv=v-prev_v;
const double dw=w-prev_w;
jump_sq_sum+=dv*dv+dw*dw;
prev_v=v;
prev_w=w;

odom.update_twist(v,w,scenario.dt);
if(costmap.get_cost_world(odom.pose().x,odom.pose().y)==day31_costmap::COST_LETHAL) {
res.collision_occurred=true;
}
}

res.step_latency=summarize_latency_us(step_us);
res.executed_distance_m=odom.total_distance();
res.final_dist_to_goal_m=std::hypot(scenario.goal.x-odom.pose().x,scenario.goal.y-odom.pose().y);
res.control_smoothness_rms=(res.total_steps>0)?std::sqrt(jump_sq_sum/static_cast<double>(res.total_steps)):0.0;
if(!res.reached_goal&&res.reason.empty()) {
res.reason="达到最大步数未到达";
}
return res;
}

BenchmarkSuiteResult run_day40_benchmark_suite(int repeat_controller_timing) {
BenchmarkSuiteResult suite;
suite.all_passed=true;
const auto scenarios=default_scenarios();
for(const auto& sc:scenarios) {
ScenarioComparison cmp;
cmp.scenario_name=sc.name;
cmp.astar_rpp=run_astar_rpp(sc,repeat_controller_timing);
cmp.hybrid_astar_mppi=run_hybrid_astar_mppi(sc,repeat_controller_timing);
if(!cmp.astar_rpp.reached_goal||cmp.astar_rpp.collision_occurred||
!cmp.hybrid_astar_mppi.reached_goal||cmp.hybrid_astar_mppi.collision_occurred) {
suite.all_passed=false;
}
suite.comparisons.push_back(std::move(cmp));
}
return suite;
}

std::string format_benchmark_report(const BenchmarkSuiteResult& suite) {
std::ostringstream oss;
oss<<std::fixed<<std::setprecision(2);
oss<<"=== Day 40 端到端基准对比 (A*+RPP vs Hybrid A*+MPPI) ===\n";
for(const auto& c:suite.comparisons) {
const PipelineRunResult* pair[2]={&c.astar_rpp,&c.hybrid_astar_mppi};
for(const auto* r:pair) {
oss<<"["<<c.scenario_name<<" | "<<r->pipeline_name<<"] "
<<"reached="<<(r->reached_goal?"OK":"FAIL")
<<" collision="<<(r->collision_occurred?"YES":"NO")
<<" steps="<<r->total_steps
<<" plan_us="<<r->plan_time_us
<<" step_p50_us="<<r->step_latency.p50_us
<<" step_p99_us="<<r->step_latency.p99_us
<<" path_m="<<r->global_path_length_m
<<" max_k="<<r->max_path_curvature
<<" smooth_rms="<<r->control_smoothness_rms
<<"\n";
}
}
return oss.str();
}

}  // namespace day40_benchmark
