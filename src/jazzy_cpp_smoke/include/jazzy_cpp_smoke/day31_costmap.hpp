#ifndef JAZZY_CPP_SMOKE_DAY31_COSTMAP_HPP
#define JAZZY_CPP_SMOKE_DAY31_COSTMAP_HPP

#include <cstdint>
#include <string>
#include <vector>

namespace day31_costmap {

// 代价地图标准栅格语义（对齐 Nav2 costmap_2d）
constexpr std::uint8_t COST_FREE=0;
constexpr std::uint8_t COST_MAX_INFLATED=252;
constexpr std::uint8_t COST_INSCRIBED=253;
constexpr std::uint8_t COST_LETHAL=254;
constexpr std::uint8_t COST_NO_INFORMATION=255;

// 分层 2D 代价地图配置参数
struct CostmapConfig {
int width=40;
int height=40;
double resolution=0.2;
double origin_x=0.0;
double origin_y=0.0;
double inscribed_radius=0.25;
double inflation_radius=0.65;
double cost_scaling_factor=4.0;
bool track_unknown_space=false;
};

// 世界坐标系下的二维障碍点
struct ObstaclePoint {
double x=0.0;
double y=0.0;
};

// 分层 2D Costmap：Static + Obstacle + Exponential Inflation
class LayeredCostmap2D {
public:
explicit LayeredCostmap2D(const CostmapConfig& config);

bool is_valid() const;
const std::string& last_error() const;
const CostmapConfig& config() const;
int width() const;
int height() const;

// 坐标换算与越界保护（含 NaN/Inf/溢出防护）
bool in_bounds(
int mx,
int my
) const;

bool world_to_map(
double wx,
double wy,
int& mx,
int& my
) const;

bool map_to_world(
int mx,
int my,
double& wx,
double& wy
) const;

// 静态层操作（不会被动态清理误删）
bool set_static_cell(
int mx,
int my,
std::uint8_t cost
);

bool set_static_grid(const std::vector<std::uint8_t>& grid);
void clear_static_layer();

// 动态障碍层操作（支持单点更新、批量更新与局部窗口清理）
bool mark_obstacle_cell(
int mx,
int my
);

bool clear_obstacle_cell(
int mx,
int my
);

bool mark_obstacle_world(
double wx,
double wy
);

bool clear_obstacle_world(
double wx,
double wy
);

int mark_obstacle_batch(const std::vector<ObstaclePoint>& points);
void clear_obstacle_layer();
int clear_obstacle_window_world(
double center_x,
double center_y,
double half_extent
);

// 重新合成静态层 + 障碍层 + 指数膨胀层
void update_master();

// 查询主代价地图（越界统一返回 COST_NO_INFORMATION，体现 fail-closed）
std::uint8_t get_static_cost(
int mx,
int my
) const;

std::uint8_t get_obstacle_cost(
int mx,
int my
) const;

std::uint8_t get_cost_cell(
int mx,
int my
) const;

std::uint8_t get_cost_world(
double wx,
double wy
) const;

// 足迹安全检查：越界、NaN/Inf、致命、内切（以及启用未知追踪时的未知格）均为不安全
bool is_footprint_safe(
double wx,
double wy,
std::uint8_t max_allowed_cost=COST_MAX_INFLATED
) const;

// 计算当前静态+障碍层中的致命栅格数量（用于测试与自检）
int count_lethal_cells() const;

// 计算单格距离的指数膨胀代价（供外部与单元测试校验公式）
static std::uint8_t compute_inflation_cost(
double distance_m,
double inscribed_radius,
double inflation_radius,
double cost_scaling_factor
);

private:
int index_of(
int mx,
int my
) const;

bool validate_config(const CostmapConfig& cfg);
void rebuild_inflation_lut();
void compute_inflation_bfs(const std::vector<std::uint8_t>& base_layer);

CostmapConfig cfg_;
bool valid_=false;
std::string last_error_;
int cell_inflation_radius_=0;
std::vector<std::uint8_t> static_layer_;
std::vector<std::uint8_t> obstacle_layer_;
std::vector<std::uint8_t> master_layer_;
std::vector<std::uint8_t> inflation_lut_;
};

}  // namespace day31_costmap

#endif
