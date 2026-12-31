#include "jazzy_cpp_smoke/day31_costmap.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace day31_costmap {

namespace {

constexpr int MAX_GRID_CELLS=4000000;

// 膨胀队列节点：保存当前栅格与源头致命障碍栅格坐标，确保欧氏距离精确
struct InflationQueueItem {
double dist_sq=0.0;
int mx=0;
int my=0;
int src_x=0;
int src_y=0;
};

struct InflationItemGreater {
bool operator()(
const InflationQueueItem& a,
const InflationQueueItem& b
) const {
return a.dist_sq>b.dist_sq;
}
};

}  // namespace

LayeredCostmap2D::LayeredCostmap2D(const CostmapConfig& config) {
if(!validate_config(config)) {
return;
}
cfg_=config;
const std::size_t total=static_cast<std::size_t>(cfg_.width)*static_cast<std::size_t>(cfg_.height);
static_layer_.assign(total,COST_FREE);
obstacle_layer_.assign(total,COST_FREE);
master_layer_.assign(total,COST_FREE);
rebuild_inflation_lut();
valid_=true;
}

bool LayeredCostmap2D::validate_config(const CostmapConfig& cfg) {
if(cfg.width<=0||cfg.height<=0) {
last_error_="地图宽高必须为正整数";
return false;
}
const long long total=static_cast<long long>(cfg.width)*static_cast<long long>(cfg.height);
if(total>MAX_GRID_CELLS) {
last_error_="地图栅格总数超过安全上限";
return false;
}
if(!std::isfinite(cfg.resolution)||cfg.resolution<=0.0) {
last_error_="地图分辨率必须为有限正数";
return false;
}
if(!std::isfinite(cfg.origin_x)||!std::isfinite(cfg.origin_y)) {
last_error_="地图原点坐标必须为有限值";
return false;
}
if(!std::isfinite(cfg.inscribed_radius)||cfg.inscribed_radius<0.0) {
last_error_="内切半径必须为有限非负数";
return false;
}
if(!std::isfinite(cfg.inflation_radius)||cfg.inflation_radius<cfg.inscribed_radius) {
last_error_="膨胀半径必须为有限值且不小于内切半径";
return false;
}
if(!std::isfinite(cfg.cost_scaling_factor)||cfg.cost_scaling_factor<=0.0) {
last_error_="指数衰减系数必须为有限正数";
return false;
}
if(std::ceil(cfg.inflation_radius/cfg.resolution)>256.0) {
last_error_="膨胀栅格半径超过安全上限 256";
return false;
}
last_error_.clear();
return true;
}

bool LayeredCostmap2D::is_valid() const {
return valid_;
}

const std::string& LayeredCostmap2D::last_error() const {
return last_error_;
}

const CostmapConfig& LayeredCostmap2D::config() const {
return cfg_;
}

int LayeredCostmap2D::width() const {
return valid_?cfg_.width:0;
}

int LayeredCostmap2D::height() const {
return valid_?cfg_.height:0;
}

int LayeredCostmap2D::index_of(
int mx,
int my
) const {
return my*cfg_.width+mx;
}

bool LayeredCostmap2D::in_bounds(
int mx,
int my
) const {
if(!valid_) {
return false;
}
return mx>=0&&mx<cfg_.width&&my>=0&&my<cfg_.height;
}

bool LayeredCostmap2D::world_to_map(
double wx,
double wy,
int& mx,
int& my
) const {
if(!valid_||!std::isfinite(wx)||!std::isfinite(wy)) {
return false;
}
const double fx=(wx-cfg_.origin_x)/cfg_.resolution;
const double fy=(wy-cfg_.origin_y)/cfg_.resolution;
// 先用 double 判定边界，避免超大坐标强转 int 触发未定义行为（UB）
if(!std::isfinite(fx)||!std::isfinite(fy)) {
return false;
}
if(fx<0.0||fy<0.0||fx>=static_cast<double>(cfg_.width)||fy>=static_cast<double>(cfg_.height)) {
return false;
}
const int ix=static_cast<int>(std::floor(fx));
const int iy=static_cast<int>(std::floor(fy));
if(!in_bounds(ix,iy)) {
return false;
}
mx=ix;
my=iy;
return true;
}

bool LayeredCostmap2D::map_to_world(
int mx,
int my,
double& wx,
double& wy
) const {
if(!in_bounds(mx,my)) {
return false;
}
wx=cfg_.origin_x+(static_cast<double>(mx)+0.5)*cfg_.resolution;
wy=cfg_.origin_y+(static_cast<double>(my)+0.5)*cfg_.resolution;
return true;
}

bool LayeredCostmap2D::set_static_cell(
int mx,
int my,
std::uint8_t cost
) {
if(!in_bounds(mx,my)) {
return false;
}
static_layer_[static_cast<std::size_t>(index_of(mx,my))]=cost;
return true;
}

bool LayeredCostmap2D::set_static_grid(const std::vector<std::uint8_t>& grid) {
if(!valid_) {
return false;
}
if(grid.size()!=static_layer_.size()) {
last_error_="静态层输入数组尺寸与地图不匹配";
return false;
}
static_layer_=grid;
return true;
}

void LayeredCostmap2D::clear_static_layer() {
if(!valid_) {
return;
}
std::fill(static_layer_.begin(),static_layer_.end(),COST_FREE);
}

bool LayeredCostmap2D::mark_obstacle_cell(
int mx,
int my
) {
if(!in_bounds(mx,my)) {
return false;
}
obstacle_layer_[static_cast<std::size_t>(index_of(mx,my))]=COST_LETHAL;
return true;
}

bool LayeredCostmap2D::clear_obstacle_cell(
int mx,
int my
) {
if(!in_bounds(mx,my)) {
return false;
}
obstacle_layer_[static_cast<std::size_t>(index_of(mx,my))]=COST_FREE;
return true;
}

bool LayeredCostmap2D::mark_obstacle_world(
double wx,
double wy
) {
int mx=0;
int my=0;
if(!world_to_map(wx,wy,mx,my)) {
return false;
}
return mark_obstacle_cell(mx,my);
}

bool LayeredCostmap2D::clear_obstacle_world(
double wx,
double wy
) {
int mx=0;
int my=0;
if(!world_to_map(wx,wy,mx,my)) {
return false;
}
return clear_obstacle_cell(mx,my);
}

int LayeredCostmap2D::mark_obstacle_batch(const std::vector<ObstaclePoint>& points) {
int marked=0;
for(const auto& pt:points) {
if(mark_obstacle_world(pt.x,pt.y)) {
marked++;
}
}
return marked;
}

void LayeredCostmap2D::clear_obstacle_layer() {
if(!valid_) {
return;
}
std::fill(obstacle_layer_.begin(),obstacle_layer_.end(),COST_FREE);
}

int LayeredCostmap2D::clear_obstacle_window_world(
double center_x,
double center_y,
double half_extent
) {
if(!valid_||!std::isfinite(center_x)||!std::isfinite(center_y)||!std::isfinite(half_extent)||half_extent<0.0) {
return 0;
}
const double d_min_x=std::floor((center_x-half_extent-cfg_.origin_x)/cfg_.resolution);
const double d_max_x=std::floor((center_x+half_extent-cfg_.origin_x)/cfg_.resolution);
const double d_min_y=std::floor((center_y-half_extent-cfg_.origin_y)/cfg_.resolution);
const double d_max_y=std::floor((center_y+half_extent-cfg_.origin_y)/cfg_.resolution);
if(!std::isfinite(d_min_x)||!std::isfinite(d_max_x)||!std::isfinite(d_min_y)||!std::isfinite(d_max_y)) {
return 0;
}
if(d_max_x<0.0||d_max_y<0.0||d_min_x>=static_cast<double>(cfg_.width)||d_min_y>=static_cast<double>(cfg_.height)) {
return 0;
}
const int min_x=static_cast<int>(std::max(0.0,d_min_x));
const int max_x=static_cast<int>(std::min(static_cast<double>(cfg_.width-1),d_max_x));
const int min_y=static_cast<int>(std::max(0.0,d_min_y));
const int max_y=static_cast<int>(std::min(static_cast<double>(cfg_.height-1),d_max_y));
int cleared=0;
for(int my=min_y;my<=max_y;my++) {
for(int mx=min_x;mx<=max_x;mx++) {
const std::size_t idx=static_cast<std::size_t>(index_of(mx,my));
if(obstacle_layer_[idx]!=COST_FREE) {
obstacle_layer_[idx]=COST_FREE;
cleared++;
}
}
}
return cleared;
}

std::uint8_t LayeredCostmap2D::compute_inflation_cost(
double distance_m,
double inscribed_radius,
double inflation_radius,
double cost_scaling_factor
) {
if(!std::isfinite(distance_m)||distance_m<0.0) {
return COST_NO_INFORMATION;
}
if(distance_m==0.0) {
return COST_LETHAL;
}
if(distance_m<=inscribed_radius) {
return COST_INSCRIBED;
}
if(distance_m>inflation_radius) {
return COST_FREE;
}
const double factor=std::exp(-cost_scaling_factor*(distance_m-inscribed_radius));
const int scaled=static_cast<int>(std::lround(static_cast<double>(COST_MAX_INFLATED)*factor));
if(scaled<=0) {
return 0;
}
if(scaled>static_cast<int>(COST_MAX_INFLATED)) {
return COST_MAX_INFLATED;
}
return static_cast<std::uint8_t>(scaled);
}

void LayeredCostmap2D::rebuild_inflation_lut() {
cell_inflation_radius_=static_cast<int>(std::ceil(cfg_.inflation_radius/cfg_.resolution));
if(cell_inflation_radius_<0) {
cell_inflation_radius_=0;
}
const std::size_t side=static_cast<std::size_t>(cell_inflation_radius_+1);
inflation_lut_.assign(side*side,COST_FREE);
for(int dy=0;dy<=cell_inflation_radius_;dy++) {
for(int dx=0;dx<=cell_inflation_radius_;dx++) {
const double dist=std::hypot(static_cast<double>(dx),static_cast<double>(dy))*cfg_.resolution;
inflation_lut_[static_cast<std::size_t>(dy)*side+static_cast<std::size_t>(dx)]=compute_inflation_cost(
dist,
cfg_.inscribed_radius,
cfg_.inflation_radius,
cfg_.cost_scaling_factor
);
}
}
}

void LayeredCostmap2D::compute_inflation_bfs(const std::vector<std::uint8_t>& base_layer) {
master_layer_=base_layer;
if(cell_inflation_radius_<=0) {
return;
}
const std::size_t total=master_layer_.size();
const std::size_t side=static_cast<std::size_t>(cell_inflation_radius_+1);
const double max_dist_sq=(cfg_.inflation_radius/cfg_.resolution)*(cfg_.inflation_radius/cfg_.resolution);
std::vector<std::uint8_t> seen(total,0);
std::priority_queue<InflationQueueItem,std::vector<InflationQueueItem>,InflationItemGreater> pq;

// 将所有致命障碍格作为多源起点压入优先队列
for(int my=0;my<cfg_.height;my++) {
for(int mx=0;mx<cfg_.width;mx++) {
const std::size_t idx=static_cast<std::size_t>(index_of(mx,my));
if(base_layer[idx]==COST_LETHAL) {
seen[idx]=1;
pq.push(InflationQueueItem{0.0,mx,my,mx,my});
}
}
}

static const int kDx[4]={1,-1,0,0};
static const int kDy[4]={0,0,1,-1};

while(!pq.empty()) {
const InflationQueueItem cur=pq.top();
pq.pop();
const int adx=std::abs(cur.mx-cur.src_x);
const int ady=std::abs(cur.my-cur.src_y);
if(adx<=cell_inflation_radius_&&ady<=cell_inflation_radius_) {
const std::uint8_t inf_cost=inflation_lut_[static_cast<std::size_t>(ady)*side+static_cast<std::size_t>(adx)];
const std::size_t idx=static_cast<std::size_t>(index_of(cur.mx,cur.my));
const std::uint8_t existing=master_layer_[idx];
if(existing==COST_NO_INFORMATION) {
if(inf_cost>=COST_INSCRIBED) {
master_layer_[idx]=inf_cost;
}
} else if(inf_cost>existing) {
master_layer_[idx]=inf_cost;
}
}

for(int k=0;k<4;k++) {
const int nx=cur.mx+kDx[k];
const int ny=cur.my+kDy[k];
if(!in_bounds(nx,ny)) {
continue;
}
const std::size_t nidx=static_cast<std::size_t>(index_of(nx,ny));
if(seen[nidx]!=0) {
continue;
}
const int ndx=nx-cur.src_x;
const int ndy=ny-cur.src_y;
const double dsq=static_cast<double>(ndx*ndx+ndy*ndy);
if(dsq>max_dist_sq+1e-9) {
continue;
}
seen[nidx]=1;
pq.push(InflationQueueItem{dsq,nx,ny,cur.src_x,cur.src_y});
}
}
}

void LayeredCostmap2D::update_master() {
if(!valid_) {
return;
}
std::vector<std::uint8_t> merged(static_layer_.size(),COST_FREE);
for(std::size_t i=0;i<merged.size();i++) {
const std::uint8_t s=static_layer_[i];
const std::uint8_t o=obstacle_layer_[i];
if(s==COST_LETHAL||o==COST_LETHAL) {
merged[i]=COST_LETHAL;
} else if(s==COST_NO_INFORMATION||o==COST_NO_INFORMATION) {
merged[i]=cfg_.track_unknown_space?COST_NO_INFORMATION:COST_FREE;
} else {
merged[i]=std::max(s,o);
}
}
compute_inflation_bfs(merged);
}

std::uint8_t LayeredCostmap2D::get_static_cost(
int mx,
int my
) const {
if(!in_bounds(mx,my)) {
return COST_NO_INFORMATION;
}
return static_layer_[static_cast<std::size_t>(index_of(mx,my))];
}

std::uint8_t LayeredCostmap2D::get_obstacle_cost(
int mx,
int my
) const {
if(!in_bounds(mx,my)) {
return COST_NO_INFORMATION;
}
return obstacle_layer_[static_cast<std::size_t>(index_of(mx,my))];
}

std::uint8_t LayeredCostmap2D::get_cost_cell(
int mx,
int my
) const {
if(!in_bounds(mx,my)) {
return COST_NO_INFORMATION;
}
return master_layer_[static_cast<std::size_t>(index_of(mx,my))];
}

std::uint8_t LayeredCostmap2D::get_cost_world(
double wx,
double wy
) const {
int mx=0;
int my=0;
if(!world_to_map(wx,wy,mx,my)) {
return COST_NO_INFORMATION;
}
return get_cost_cell(mx,my);
}

bool LayeredCostmap2D::is_footprint_safe(
double wx,
double wy,
std::uint8_t max_allowed_cost
) const {
int mx=0;
int my=0;
if(!world_to_map(wx,wy,mx,my)) {
return false;
}
const std::uint8_t cost=get_cost_cell(mx,my);
if(cost==COST_NO_INFORMATION) {
return !cfg_.track_unknown_space;
}
return cost<=max_allowed_cost&&cost<COST_INSCRIBED;
}

int LayeredCostmap2D::count_lethal_cells() const {
if(!valid_) {
return 0;
}
int cnt=0;
for(std::size_t i=0;i<static_layer_.size();i++) {
if(static_layer_[i]==COST_LETHAL||obstacle_layer_[i]==COST_LETHAL) {
cnt++;
}
}
return cnt;
}

}  // namespace day31_costmap
