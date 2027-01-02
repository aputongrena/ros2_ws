#include "jazzy_cpp_smoke/day38_pose_graph.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "jazzy_cpp_smoke/day32_rpp_controller.hpp"

namespace day38_pose_graph {

namespace {

bool is_finite_pose(
double x,
double y,
double yaw
) {
return std::isfinite(x)&&std::isfinite(y)&&std::isfinite(yaw);
}

// Cholesky LL^T 求解对称正定线性方程组 A * x = b（n <= 1200）
bool solve_cholesky(
const std::vector<double>& a,
const std::vector<double>& b,
int n,
std::vector<double>& x_out
) {
if(n<=0) {
return false;
}
const std::size_t ns=static_cast<std::size_t>(n);
if(a.size()!=ns*ns||b.size()!=ns) {
return false;
}
std::vector<double> l(ns*ns,0.0);
for(int i=0;i<n;i++) {
for(int j=0;j<=i;j++) {
double sum=a[static_cast<std::size_t>(i)*ns+static_cast<std::size_t>(j)];
for(int k=0;k<j;k++) {
sum-=l[static_cast<std::size_t>(i)*ns+static_cast<std::size_t>(k)]
*l[static_cast<std::size_t>(j)*ns+static_cast<std::size_t>(k)];
}
if(i==j) {
if(!std::isfinite(sum)||sum<=1e-12) {
return false;
}
l[static_cast<std::size_t>(i)*ns+static_cast<std::size_t>(j)]=std::sqrt(sum);
} else {
const double diag=l[static_cast<std::size_t>(j)*ns+static_cast<std::size_t>(j)];
l[static_cast<std::size_t>(i)*ns+static_cast<std::size_t>(j)]=sum/diag;
}
}
}

// 前代求解 L * y = b
std::vector<double> y(ns,0.0);
for(int i=0;i<n;i++) {
double sum=b[static_cast<std::size_t>(i)];
for(int k=0;k<i;k++) {
sum-=l[static_cast<std::size_t>(i)*ns+static_cast<std::size_t>(k)]*y[static_cast<std::size_t>(k)];
}
y[static_cast<std::size_t>(i)]=sum/l[static_cast<std::size_t>(i)*ns+static_cast<std::size_t>(i)];
}

// 回代求解 L^T * x = y
x_out.assign(ns,0.0);
for(int i=n-1;i>=0;i--) {
double sum=y[static_cast<std::size_t>(i)];
for(int k=i+1;k<n;k++) {
sum-=l[static_cast<std::size_t>(k)*ns+static_cast<std::size_t>(i)]*x_out[static_cast<std::size_t>(k)];
}
const double val=sum/l[static_cast<std::size_t>(i)*ns+static_cast<std::size_t>(i)];
if(!std::isfinite(val)) {
return false;
}
x_out[static_cast<std::size_t>(i)]=val;
}
return true;
}

double compute_cost_for_nodes(
const std::vector<PoseNode2D>& nodes,
const std::vector<PoseEdge2D>& edges,
const std::unordered_map<int,std::size_t>& id_map
) {
double total=0.0;
for(const auto& e:edges) {
const auto it_i=id_map.find(e.from_id);
const auto it_j=id_map.find(e.to_id);
if(it_i==id_map.end()||it_j==id_map.end()) {
continue;
}
const PoseNode2D& ni=nodes[it_i->second];
const PoseNode2D& nj=nodes[it_j->second];
const double dx=nj.x-ni.x;
const double dy=nj.y-ni.y;
const double ci=std::cos(ni.yaw);
const double si=std::sin(ni.yaw);
const double pred_dx=ci*dx+si*dy;
const double pred_dy=-si*dx+ci*dy;
const double pred_dyaw=day32_rpp::normalize_angle(nj.yaw-ni.yaw);
const double ex=pred_dx-e.dx;
const double ey=pred_dy-e.dy;
const double eyaw=day32_rpp::normalize_angle(pred_dyaw-e.dyaw);
total+=e.info_x*ex*ex+e.info_y*ey*ey+e.info_yaw*eyaw*eyaw;
}
return total;
}

}  // namespace

bool PoseGraph2D::add_node(
int id,
double x,
double y,
double yaw,
bool fixed,
std::string* error_out
) {
if(!is_finite_pose(x,y,yaw)) {
if(error_out!=nullptr) {
*error_out="节点位姿含 NaN/Inf";
}
return false;
}
if(id_to_index_.find(id)!=id_to_index_.end()) {
if(error_out!=nullptr) {
*error_out="节点 ID 重复";
}
return false;
}
PoseNode2D node;
node.id=id;
node.x=x;
node.y=y;
node.yaw=day32_rpp::normalize_angle(yaw);
node.fixed=fixed;
id_to_index_[id]=nodes_.size();
nodes_.push_back(node);
return true;
}

bool PoseGraph2D::add_edge(
const PoseEdge2D& edge,
std::string* error_out
) {
if(edge.from_id==edge.to_id) {
if(error_out!=nullptr) {
*error_out="禁止添加自环约束边";
}
return false;
}
if(id_to_index_.find(edge.from_id)==id_to_index_.end()||
id_to_index_.find(edge.to_id)==id_to_index_.end()) {
if(error_out!=nullptr) {
*error_out="边引用了不存在的节点 ID";
}
return false;
}
if(!is_finite_pose(edge.dx,edge.dy,edge.dyaw)) {
if(error_out!=nullptr) {
*error_out="边观测值含 NaN/Inf";
}
return false;
}
if(!std::isfinite(edge.info_x)||edge.info_x<=0.0||
!std::isfinite(edge.info_y)||edge.info_y<=0.0||
!std::isfinite(edge.info_yaw)||edge.info_yaw<=0.0) {
if(error_out!=nullptr) {
*error_out="信息矩阵权重必须大于 0 且有限";
}
return false;
}
PoseEdge2D normalized=edge;
normalized.dyaw=day32_rpp::normalize_angle(edge.dyaw);
edges_.push_back(normalized);
return true;
}

bool PoseGraph2D::has_node(int id) const {
return id_to_index_.find(id)!=id_to_index_.end();
}

bool PoseGraph2D::get_node(
int id,
PoseNode2D& out_node
) const {
const auto it=id_to_index_.find(id);
if(it==id_to_index_.end()) {
return false;
}
out_node=nodes_[it->second];
return true;
}

std::size_t PoseGraph2D::node_count() const {
return nodes_.size();
}

std::size_t PoseGraph2D::edge_count() const {
return edges_.size();
}

std::size_t PoseGraph2D::odometry_edge_count() const {
std::size_t cnt=0;
for(const auto& e:edges_) {
if(!e.is_loop_closure) {
cnt++;
}
}
return cnt;
}

std::size_t PoseGraph2D::loop_closure_edge_count() const {
std::size_t cnt=0;
for(const auto& e:edges_) {
if(e.is_loop_closure) {
cnt++;
}
}
return cnt;
}

void PoseGraph2D::clear() {
nodes_.clear();
edges_.clear();
id_to_index_.clear();
}

bool PoseGraph2D::compute_edge_error(
std::size_t edge_index,
double& ex,
double& ey,
double& eyaw
) const {
if(edge_index>=edges_.size()) {
return false;
}
const PoseEdge2D& e=edges_[edge_index];
const PoseNode2D& ni=nodes_[id_to_index_.at(e.from_id)];
const PoseNode2D& nj=nodes_[id_to_index_.at(e.to_id)];
const double dx=nj.x-ni.x;
const double dy=nj.y-ni.y;
const double ci=std::cos(ni.yaw);
const double si=std::sin(ni.yaw);
const double pred_dx=ci*dx+si*dy;
const double pred_dy=-si*dx+ci*dy;
const double pred_dyaw=day32_rpp::normalize_angle(nj.yaw-ni.yaw);
ex=pred_dx-e.dx;
ey=pred_dy-e.dy;
eyaw=day32_rpp::normalize_angle(pred_dyaw-e.dyaw);
return true;
}

double PoseGraph2D::compute_total_cost() const {
return compute_cost_for_nodes(nodes_,edges_,id_to_index_);
}

double PoseGraph2D::compute_loop_closure_rmse() const {
double sq_sum=0.0;
std::size_t cnt=0;
for(std::size_t k=0;k<edges_.size();k++) {
if(!edges_[k].is_loop_closure) {
continue;
}
double ex=0.0;
double ey=0.0;
double eyaw=0.0;
if(compute_edge_error(k,ex,ey,eyaw)) {
sq_sum+=ex*ex+ey*ey;
cnt++;
}
}
if(cnt==0) {
return 0.0;
}
return std::sqrt(sq_sum/static_cast<double>(cnt));
}

OptimizationResult PoseGraph2D::optimize(const OptimizerConfig& config) {
OptimizationResult result;
if(config.max_iterations<=0||!std::isfinite(config.step_tolerance)||config.step_tolerance<0.0||
!std::isfinite(config.cost_tolerance)||config.cost_tolerance<0.0||
!std::isfinite(config.damping)||config.damping<0.0||config.max_nodes==0) {
result.reason="优化器配置参数非法";
return result;
}
if(nodes_.empty()) {
result.reason="位姿图为空";
return result;
}
if(nodes_.size()>config.max_nodes) {
result.reason="节点数超过轻量稠密求解器上限";
return result;
}
if(edges_.empty()) {
result.valid=true;
result.converged=true;
result.initial_cost=0.0;
result.final_cost=0.0;
result.reason="无约束边，无需迭代";
return result;
}

// 规范自由度锚点：若无固定节点则可选自动锁定首个节点消除全局漂移奇异性
bool has_fixed=false;
for(const auto& n:nodes_) {
if(n.fixed) {
has_fixed=true;
break;
}
}
std::vector<bool> is_fixed(nodes_.size(),false);
for(std::size_t i=0;i<nodes_.size();i++) {
is_fixed[i]=nodes_[i].fixed;
}
if(!has_fixed) {
if(!config.auto_fix_first_node) {
result.reason="图中无固定锚点节点，Hessian 矩阵奇异";
return result;
}
is_fixed[0]=true;
}

// 构建自由变量索引映射（仅对未固定节点分配 3 个自由度 [x, y, yaw]）
std::vector<int> var_offset(nodes_.size(),-1);
int n_vars=0;
for(std::size_t i=0;i<nodes_.size();i++) {
if(!is_fixed[i]) {
var_offset[i]=n_vars;
n_vars+=3;
}
}

result.valid=true;
result.initial_cost=compute_total_cost();
result.final_cost=result.initial_cost;
result.initial_loop_rmse_m=compute_loop_closure_rmse();
result.final_loop_rmse_m=result.initial_loop_rmse_m;

if(n_vars==0) {
result.converged=true;
result.reason="全部节点均已固定";
return result;
}

const std::size_t dim=static_cast<std::size_t>(n_vars);
std::vector<double> h_mat(dim*dim,0.0);
std::vector<double> b_vec(dim,0.0);
std::vector<double> delta_x;

double cur_cost=result.initial_cost;
double damping=std::max(config.damping,1e-9);

for(int iter=1;iter<=config.max_iterations;iter++) {
std::fill(h_mat.begin(),h_mat.end(),0.0);
std::fill(b_vec.begin(),b_vec.end(),0.0);

// 组装高斯-牛顿正规方程：H += J^T Omega J，b += J^T Omega e
for(const auto& e:edges_) {
const std::size_t idx_i=id_to_index_.at(e.from_id);
const std::size_t idx_j=id_to_index_.at(e.to_id);
const PoseNode2D& ni=nodes_[idx_i];
const PoseNode2D& nj=nodes_[idx_j];

const double dx=nj.x-ni.x;
const double dy=nj.y-ni.y;
const double ci=std::cos(ni.yaw);
const double si=std::sin(ni.yaw);

const double pred_dx=ci*dx+si*dy;
const double pred_dy=-si*dx+ci*dy;
const double pred_dyaw=day32_rpp::normalize_angle(nj.yaw-ni.yaw);
const double err[3]={
pred_dx-e.dx,
pred_dy-e.dy,
day32_rpp::normalize_angle(pred_dyaw-e.dyaw)
};
const double omega[3]={e.info_x,e.info_y,e.info_yaw};

// e 对 pose_i = [xi, yi, yawi] 的解析雅可比 A (3x3)
const double jac_a[3][3]={
{-ci,-si,pred_dy},
{si,-ci,-pred_dx},
{0.0,0.0,-1.0}
};
// e 对 pose_j = [xj, yj, yawj] 的解析雅可比 B (3x3)
const double jac_b[3][3]={
{ci,si,0.0},
{-si,ci,0.0},
{0.0,0.0,1.0}
};

const int oi=var_offset[idx_i];
const int oj=var_offset[idx_j];

if(oi>=0) {
for(int r=0;r<3;r++) {
double g_val=0.0;
for(int k=0;k<3;k++) {
g_val+=jac_a[k][r]*omega[k]*err[k];
}
b_vec[static_cast<std::size_t>(oi+r)]+=g_val;
for(int c=0;c<3;c++) {
double h_val=0.0;
for(int k=0;k<3;k++) {
h_val+=jac_a[k][r]*omega[k]*jac_a[k][c];
}
h_mat[static_cast<std::size_t>(oi+r)*dim+static_cast<std::size_t>(oi+c)]+=h_val;
}
}
}

if(oj>=0) {
for(int r=0;r<3;r++) {
double g_val=0.0;
for(int k=0;k<3;k++) {
g_val+=jac_b[k][r]*omega[k]*err[k];
}
b_vec[static_cast<std::size_t>(oj+r)]+=g_val;
for(int c=0;c<3;c++) {
double h_val=0.0;
for(int k=0;k<3;k++) {
h_val+=jac_b[k][r]*omega[k]*jac_b[k][c];
}
h_mat[static_cast<std::size_t>(oj+r)*dim+static_cast<std::size_t>(oj+c)]+=h_val;
}
}
}

if(oi>=0&&oj>=0) {
for(int r=0;r<3;r++) {
for(int c=0;c<3;c++) {
double h_val=0.0;
for(int k=0;k<3;k++) {
h_val+=jac_a[k][r]*omega[k]*jac_b[k][c];
}
const std::size_t row_i=static_cast<std::size_t>(oi+r);
const std::size_t col_j=static_cast<std::size_t>(oj+c);
h_mat[row_i*dim+col_j]+=h_val;
h_mat[col_j*dim+row_i]+=h_val;
}
}
}
}

// 右端项为 -b
std::vector<double> rhs(dim,0.0);
for(std::size_t i=0;i<dim;i++) {
rhs[i]=-b_vec[i];
}

// 尝试求解，若步长使代价上升或 Hessian 非正定则逐步放大阻尼回退
bool accepted=false;
double step_inf=0.0;
double trial_cost=cur_cost;
std::vector<PoseNode2D> trial_nodes;

for(int retry=0;retry<8;retry++) {
std::vector<double> h_damped=h_mat;
for(std::size_t i=0;i<dim;i++) {
h_damped[i*dim+i]+=damping;
}
if(!solve_cholesky(h_damped,rhs,n_vars,delta_x)) {
damping*=10.0;
continue;
}

step_inf=0.0;
for(double v:delta_x) {
if(std::fabs(v)>step_inf) {
step_inf=std::fabs(v);
}
}

trial_nodes=nodes_;
for(std::size_t i=0;i<trial_nodes.size();i++) {
const int off=var_offset[i];
if(off>=0) {
trial_nodes[i].x+=delta_x[static_cast<std::size_t>(off)];
trial_nodes[i].y+=delta_x[static_cast<std::size_t>(off+1)];
trial_nodes[i].yaw=day32_rpp::normalize_angle(
trial_nodes[i].yaw+delta_x[static_cast<std::size_t>(off+2)]
);
}
}

trial_cost=compute_cost_for_nodes(trial_nodes,edges_,id_to_index_);
if(std::isfinite(trial_cost)&&trial_cost<=cur_cost+1e-12) {
accepted=true;
break;
}
damping*=10.0;
}

result.iterations=iter;
if(!accepted) {
result.converged=(cur_cost<=1e-9);
result.reason=result.converged?"已在极小残差附近收敛":"阻尼重试后代价无法继续下降";
break;
}

const double prev_cost=cur_cost;
nodes_=std::move(trial_nodes);
cur_cost=trial_cost;
result.last_step_norm=step_inf;
damping=std::max(config.damping,damping*0.3);

const double cost_drop=std::fabs(prev_cost-cur_cost);
if(step_inf<=config.step_tolerance||cost_drop<=config.cost_tolerance) {
result.converged=true;
result.reason="高斯-牛顿求解器已收敛";
break;
}
}

result.final_cost=cur_cost;
result.final_loop_rmse_m=compute_loop_closure_rmse();
if(result.reason.empty()) {
result.converged=(result.final_cost<result.initial_cost*0.25||result.final_cost<=1e-6);
result.reason=result.converged?"达到迭代上限但残差已大幅收敛":"达到最大迭代次数未完全收敛";
}
return result;
}

}  // namespace day38_pose_graph
