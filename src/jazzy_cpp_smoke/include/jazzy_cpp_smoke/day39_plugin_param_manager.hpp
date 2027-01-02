#ifndef JAZZY_CPP_SMOKE_DAY39_PLUGIN_PARAM_MANAGER_HPP
#define JAZZY_CPP_SMOKE_DAY39_PLUGIN_PARAM_MANAGER_HPP

#include <cstdint>
#include <functional>
#include <memory>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>

namespace day39_plugin_params {

// 导航参数不可变快照（读者通过 shared_ptr 无锁读取旧快照，写者拷贝修改后原子切换）
struct NavParamSnapshot {
std::string controller_plugin="rpp";
std::string planner_plugin="astar";
double max_linear_vel=0.6;
double min_linear_vel=0.05;
double max_angular_vel=1.2;
double inscribed_radius=0.25;
double inflation_radius=0.65;
double mppi_temperature=1.0;
double min_turning_radius=0.8;
double goal_tolerance=0.18;
bool enable_recovery=true;
std::int64_t control_rate_hz=10;
std::uint64_t version=1;
};

using ParamValue=std::variant<std::int64_t,double,bool,std::string>;

// 单条参数热更新指令
struct ParamUpdate {
std::string name;
ParamValue value;
};

// 导航插件统一抽象接口
class INavPlugin {
public:
virtual ~INavPlugin()=default;
virtual std::string name() const=0;
virtual std::string category() const=0;
virtual bool configure(
const NavParamSnapshot& snapshot,
std::string& error_out
)=0;
};

using PluginCreator=std::function<std::unique_ptr<INavPlugin>()>;

// 热更新提交前校验钩子（普通函数指针风格，可返回 false 或抛异常触发回滚）
using CommitHook=bool (*)(
const NavParamSnapshot& candidate,
std::string& error_out
);

// 线程安全导航插件工厂（std::shared_mutex 保护注册表，工厂创建异常全拦截）
class NavPluginFactory {
public:
bool register_plugin(
const std::string& category,
const std::string& name,
PluginCreator creator,
bool overwrite=false,
std::string* error_out=nullptr
);

bool has_plugin(
const std::string& category,
const std::string& name
) const;

std::vector<std::string> list_plugins(const std::string& category) const;

std::unique_ptr<INavPlugin> create_plugin(
const std::string& category,
const std::string& name,
std::string* error_out=nullptr
) const;

// 创建并按快照配置插件；配置失败或抛异常时自动销毁半成品返回 nullptr
std::unique_ptr<INavPlugin> create_and_configure(
const std::string& category,
const std::string& name,
const NavParamSnapshot& snapshot,
std::string* error_out=nullptr
) const;

private:
static std::string make_key(
const std::string& category,
const std::string& name
);

mutable std::shared_mutex rw_mutex_;
std::unordered_map<std::string,PluginCreator> registry_;
};

// 线程安全参数热更新管理器（读写锁快照切换 + 范围/跨字段校验 + 事务回滚）
class ParameterHotReloadManager {
public:
explicit ParameterHotReloadManager(const NavParamSnapshot& initial=NavParamSnapshot{});

// O(1) 获取当前不可变快照副本（拿完即放锁，读者使用快照期间完全无锁）
std::shared_ptr<const NavParamSnapshot> get_snapshot() const;

// 设置或清空提交钩子（可用于模拟异常回滚或注入业务级校验）
void set_commit_hook(CommitHook hook);

// 校验参数快照本身的合法性（含数值范围、NaN/Inf、跨字段约束）
static bool validate_snapshot(
const NavParamSnapshot& snapshot,
std::string& error_out
);

// 批量事务热更新：任一参数非法、越界、类型错误或钩子失败/抛异常均完整回滚
bool apply_updates(
const std::vector<ParamUpdate>& updates,
std::string* error_out=nullptr
);

// 与插件工厂联动的原子热更新：新参数 + 新规划/控制插件全部 configure 成功才切换
bool reload_with_factory(
const NavPluginFactory& factory,
const std::vector<ParamUpdate>& updates,
std::unique_ptr<INavPlugin>* active_planner_out,
std::unique_ptr<INavPlugin>* active_controller_out,
std::string* error_out=nullptr
);

// 显式回滚到上一个已提交快照
bool rollback_to_previous(std::string* error_out=nullptr);

std::uint64_t version() const;
std::uint64_t commit_count() const;
std::uint64_t rollback_count() const;
std::uint64_t rejected_count() const;

private:
static bool apply_single_update(
NavParamSnapshot& candidate,
const ParamUpdate& upd,
std::string& error_out
);

mutable std::shared_mutex rw_mutex_;
std::shared_ptr<const NavParamSnapshot> current_;
std::shared_ptr<const NavParamSnapshot> previous_;
CommitHook commit_hook_=nullptr;
std::uint64_t commit_count_=0;
std::uint64_t rollback_count_=0;
std::uint64_t rejected_count_=0;
};

}  // namespace day39_plugin_params

#endif
