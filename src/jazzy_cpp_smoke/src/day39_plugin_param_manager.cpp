#include "jazzy_cpp_smoke/day39_plugin_param_manager.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <mutex>

namespace day39_plugin_params {

namespace {

bool in_range_finite(
double val,
double lo,
double hi
) {
return std::isfinite(val)&&val>=lo&&val<=hi;
}

}  // namespace

std::string NavPluginFactory::make_key(
const std::string& category,
const std::string& name
) {
return category+"::"+name;
}

bool NavPluginFactory::register_plugin(
const std::string& category,
const std::string& name,
PluginCreator creator,
bool overwrite,
std::string* error_out
) {
if(category.empty()||name.empty()) {
if(error_out!=nullptr) {
*error_out="插件类别和名称不能为空";
}
return false;
}
if(!creator) {
if(error_out!=nullptr) {
*error_out="插件构造函数为空";
}
return false;
}
const std::string key=make_key(category,name);
std::unique_lock<std::shared_mutex> lock(rw_mutex_);
if(!overwrite&&registry_.find(key)!=registry_.end()) {
if(error_out!=nullptr) {
*error_out="插件已注册且未开启覆盖: "+key;
}
return false;
}
registry_[key]=std::move(creator);
return true;
}

bool NavPluginFactory::has_plugin(
const std::string& category,
const std::string& name
) const {
std::shared_lock<std::shared_mutex> lock(rw_mutex_);
return registry_.find(make_key(category,name))!=registry_.end();
}

std::vector<std::string> NavPluginFactory::list_plugins(const std::string& category) const {
const std::string prefix=category+"::";
std::vector<std::string> names;
std::shared_lock<std::shared_mutex> lock(rw_mutex_);
for(const auto& kv:registry_) {
if(kv.first.rfind(prefix,0)==0) {
names.push_back(kv.first.substr(prefix.size()));
}
}
std::sort(names.begin(),names.end());
return names;
}

std::unique_ptr<INavPlugin> NavPluginFactory::create_plugin(
const std::string& category,
const std::string& name,
std::string* error_out
) const {
PluginCreator creator;
{
std::shared_lock<std::shared_mutex> lock(rw_mutex_);
const auto it=registry_.find(make_key(category,name));
if(it==registry_.end()) {
if(error_out!=nullptr) {
*error_out="未找到已注册插件: "+category+"::"+name;
}
return nullptr;
}
creator=it->second;
}
// 锁外调用构造函数，避免长时间持锁或构造重入死锁
try {
auto inst=creator();
if(!inst) {
if(error_out!=nullptr) {
*error_out="插件工厂返回空实例: "+category+"::"+name;
}
return nullptr;
}
return inst;
} catch(const std::exception& ex) {
if(error_out!=nullptr) {
*error_out=std::string("创建插件抛出异常: ")+ex.what();
}
return nullptr;
} catch(...) {
if(error_out!=nullptr) {
*error_out="创建插件抛出未知异常";
}
return nullptr;
}
}

std::unique_ptr<INavPlugin> NavPluginFactory::create_and_configure(
const std::string& category,
const std::string& name,
const NavParamSnapshot& snapshot,
std::string* error_out
) const {
auto inst=create_plugin(category,name,error_out);
if(!inst) {
return nullptr;
}
std::string cfg_err;
try {
if(!inst->configure(snapshot,cfg_err)) {
if(error_out!=nullptr) {
*error_out=cfg_err.empty()?("插件配置失败: "+category+"::"+name):cfg_err;
}
return nullptr;
}
} catch(const std::exception& ex) {
if(error_out!=nullptr) {
*error_out=std::string("插件 configure 抛出异常: ")+ex.what();
}
return nullptr;
} catch(...) {
if(error_out!=nullptr) {
*error_out="插件 configure 抛出未知异常";
}
return nullptr;
}
return inst;
}

ParameterHotReloadManager::ParameterHotReloadManager(const NavParamSnapshot& initial) {
NavParamSnapshot sanitized=initial;
std::string err;
if(!validate_snapshot(sanitized,err)) {
sanitized=NavParamSnapshot{};
}
if(sanitized.version==0) {
sanitized.version=1;
}
current_=std::make_shared<const NavParamSnapshot>(sanitized);
}

std::shared_ptr<const NavParamSnapshot> ParameterHotReloadManager::get_snapshot() const {
std::shared_lock<std::shared_mutex> lock(rw_mutex_);
return current_;
}

void ParameterHotReloadManager::set_commit_hook(CommitHook hook) {
std::unique_lock<std::shared_mutex> lock(rw_mutex_);
commit_hook_=hook;
}

bool ParameterHotReloadManager::validate_snapshot(
const NavParamSnapshot& s,
std::string& error_out
) {
if(s.controller_plugin.empty()||s.planner_plugin.empty()) {
error_out="规划器或控制器插件名不能为空";
return false;
}
if(!in_range_finite(s.max_linear_vel,0.05,3.0)) {
error_out="max_linear_vel 必须在 [0.05, 3.0] 范围内";
return false;
}
if(!in_range_finite(s.min_linear_vel,0.0,3.0)) {
error_out="min_linear_vel 必须在 [0.0, 3.0] 范围内";
return false;
}
if(s.min_linear_vel>s.max_linear_vel) {
error_out="跨字段约束失败：min_linear_vel 不能大于 max_linear_vel";
return false;
}
if(!in_range_finite(s.max_angular_vel,0.1,5.0)) {
error_out="max_angular_vel 必须在 [0.1, 5.0] 范围内";
return false;
}
if(!in_range_finite(s.inscribed_radius,0.05,2.0)) {
error_out="inscribed_radius 必须在 [0.05, 2.0] 范围内";
return false;
}
if(!in_range_finite(s.inflation_radius,0.2,3.0)) {
error_out="inflation_radius 必须在 [0.2, 3.0] 范围内";
return false;
}
if(s.inscribed_radius>=s.inflation_radius) {
error_out="跨字段约束失败：inscribed_radius 必须小于 inflation_radius";
return false;
}
if(!in_range_finite(s.mppi_temperature,0.01,50.0)) {
error_out="mppi_temperature 必须在 [0.01, 50.0] 范围内";
return false;
}
if(!in_range_finite(s.min_turning_radius,0.1,5.0)) {
error_out="min_turning_radius 必须在 [0.1, 5.0] 范围内";
return false;
}
if(!in_range_finite(s.goal_tolerance,0.01,2.0)) {
error_out="goal_tolerance 必须在 [0.01, 2.0] 范围内";
return false;
}
if(s.control_rate_hz<1||s.control_rate_hz>200) {
error_out="control_rate_hz 必须在 [1, 200] 范围内";
return false;
}
error_out.clear();
return true;
}

bool ParameterHotReloadManager::apply_single_update(
NavParamSnapshot& candidate,
const ParamUpdate& upd,
std::string& error_out
) {
if(upd.name.empty()) {
error_out="参数名不能为空";
return false;
}
if(upd.name=="controller_plugin") {
const auto* v=std::get_if<std::string>(&upd.value);
if(v==nullptr) {
error_out="controller_plugin 类型必须为 string";
return false;
}
candidate.controller_plugin=*v;
return true;
}
if(upd.name=="planner_plugin") {
const auto* v=std::get_if<std::string>(&upd.value);
if(v==nullptr) {
error_out="planner_plugin 类型必须为 string";
return false;
}
candidate.planner_plugin=*v;
return true;
}
if(upd.name=="max_linear_vel") {
const auto* v=std::get_if<double>(&upd.value);
if(v==nullptr) {
error_out="max_linear_vel 类型必须为 double";
return false;
}
candidate.max_linear_vel=*v;
return true;
}
if(upd.name=="min_linear_vel") {
const auto* v=std::get_if<double>(&upd.value);
if(v==nullptr) {
error_out="min_linear_vel 类型必须为 double";
return false;
}
candidate.min_linear_vel=*v;
return true;
}
if(upd.name=="max_angular_vel") {
const auto* v=std::get_if<double>(&upd.value);
if(v==nullptr) {
error_out="max_angular_vel 类型必须为 double";
return false;
}
candidate.max_angular_vel=*v;
return true;
}
if(upd.name=="inscribed_radius") {
const auto* v=std::get_if<double>(&upd.value);
if(v==nullptr) {
error_out="inscribed_radius 类型必须为 double";
return false;
}
candidate.inscribed_radius=*v;
return true;
}
if(upd.name=="inflation_radius") {
const auto* v=std::get_if<double>(&upd.value);
if(v==nullptr) {
error_out="inflation_radius 类型必须为 double";
return false;
}
candidate.inflation_radius=*v;
return true;
}
if(upd.name=="mppi_temperature") {
const auto* v=std::get_if<double>(&upd.value);
if(v==nullptr) {
error_out="mppi_temperature 类型必须为 double";
return false;
}
candidate.mppi_temperature=*v;
return true;
}
if(upd.name=="min_turning_radius") {
const auto* v=std::get_if<double>(&upd.value);
if(v==nullptr) {
error_out="min_turning_radius 类型必须为 double";
return false;
}
candidate.min_turning_radius=*v;
return true;
}
if(upd.name=="goal_tolerance") {
const auto* v=std::get_if<double>(&upd.value);
if(v==nullptr) {
error_out="goal_tolerance 类型必须为 double";
return false;
}
candidate.goal_tolerance=*v;
return true;
}
if(upd.name=="enable_recovery") {
const auto* v=std::get_if<bool>(&upd.value);
if(v==nullptr) {
error_out="enable_recovery 类型必须为 bool";
return false;
}
candidate.enable_recovery=*v;
return true;
}
if(upd.name=="control_rate_hz") {
const auto* v=std::get_if<std::int64_t>(&upd.value);
if(v==nullptr) {
error_out="control_rate_hz 类型必须为 int64";
return false;
}
candidate.control_rate_hz=*v;
return true;
}
error_out="未知参数名: "+upd.name;
return false;
}

bool ParameterHotReloadManager::apply_updates(
const std::vector<ParamUpdate>& updates,
std::string* error_out
) {
if(updates.empty()) {
return true;
}
std::unique_lock<std::shared_mutex> lock(rw_mutex_);
NavParamSnapshot candidate=*current_;
std::string err;
for(const auto& upd:updates) {
if(!apply_single_update(candidate,upd,err)) {
rejected_count_++;
if(error_out!=nullptr) {
*error_out=err;
}
return false;
}
}
if(!validate_snapshot(candidate,err)) {
rejected_count_++;
if(error_out!=nullptr) {
*error_out=err;
}
return false;
}
candidate.version=current_->version+1;

if(commit_hook_!=nullptr) {
try {
if(!commit_hook_(candidate,err)) {
rollback_count_++;
if(error_out!=nullptr) {
*error_out=err.empty()?"提交钩子拒绝切换，已保持旧快照":err;
}
return false;
}
} catch(const std::exception& ex) {
rollback_count_++;
if(error_out!=nullptr) {
*error_out=std::string("提交钩子抛出异常，已自动回滚: ")+ex.what();
}
return false;
} catch(...) {
rollback_count_++;
if(error_out!=nullptr) {
*error_out="提交钩子抛出未知异常，已自动回滚";
}
return false;
}
}

previous_=current_;
current_=std::make_shared<const NavParamSnapshot>(std::move(candidate));
commit_count_++;
return true;
}

bool ParameterHotReloadManager::reload_with_factory(
const NavPluginFactory& factory,
const std::vector<ParamUpdate>& updates,
std::unique_ptr<INavPlugin>* active_planner_out,
std::unique_ptr<INavPlugin>* active_controller_out,
std::string* error_out
) {
std::shared_ptr<const NavParamSnapshot> base;
CommitHook hook=nullptr;
{
std::shared_lock<std::shared_mutex> lock(rw_mutex_);
base=current_;
hook=commit_hook_;
}

NavParamSnapshot candidate=*base;
std::string err;
for(const auto& upd:updates) {
if(!apply_single_update(candidate,upd,err)) {
std::unique_lock<std::shared_mutex> lock(rw_mutex_);
rejected_count_++;
if(error_out!=nullptr) {
*error_out=err;
}
return false;
}
}
if(!validate_snapshot(candidate,err)) {
std::unique_lock<std::shared_mutex> lock(rw_mutex_);
rejected_count_++;
if(error_out!=nullptr) {
*error_out=err;
}
return false;
}
candidate.version=base->version+1;

// 先在写锁外创建并配置候选插件，失败或抛异常则直接丢弃候选，线上对象零影响
auto new_planner=factory.create_and_configure("planner",candidate.planner_plugin,candidate,&err);
if(!new_planner) {
std::unique_lock<std::shared_mutex> lock(rw_mutex_);
rollback_count_++;
if(error_out!=nullptr) {
*error_out="规划器热切换失败已回滚: "+err;
}
return false;
}
auto new_controller=factory.create_and_configure("controller",candidate.controller_plugin,candidate,&err);
if(!new_controller) {
std::unique_lock<std::shared_mutex> lock(rw_mutex_);
rollback_count_++;
if(error_out!=nullptr) {
*error_out="控制器热切换失败已回滚: "+err;
}
return false;
}

if(hook!=nullptr) {
try {
if(!hook(candidate,err)) {
std::unique_lock<std::shared_mutex> lock(rw_mutex_);
rollback_count_++;
if(error_out!=nullptr) {
*error_out=err.empty()?"热切换钩子拒绝提交，已回滚":err;
}
return false;
}
} catch(const std::exception& ex) {
std::unique_lock<std::shared_mutex> lock(rw_mutex_);
rollback_count_++;
if(error_out!=nullptr) {
*error_out=std::string("热切换钩子异常已回滚: ")+ex.what();
}
return false;
} catch(...) {
std::unique_lock<std::shared_mutex> lock(rw_mutex_);
rollback_count_++;
if(error_out!=nullptr) {
*error_out="热切换钩子未知异常已回滚";
}
return false;
}
}

// 两阶段提交：确保基准版本未并发变化，防止覆盖其他写者提交
{
std::unique_lock<std::shared_mutex> lock(rw_mutex_);
if(current_->version!=base->version) {
rollback_count_++;
if(error_out!=nullptr) {
*error_out="检测到并发版本冲突，本次热切换已回滚";
}
return false;
}
previous_=current_;
current_=std::make_shared<const NavParamSnapshot>(std::move(candidate));
commit_count_++;
}

if(active_planner_out!=nullptr) {
*active_planner_out=std::move(new_planner);
}
if(active_controller_out!=nullptr) {
*active_controller_out=std::move(new_controller);
}
return true;
}

bool ParameterHotReloadManager::rollback_to_previous(std::string* error_out) {
std::unique_lock<std::shared_mutex> lock(rw_mutex_);
if(!previous_) {
if(error_out!=nullptr) {
*error_out="没有可回滚的历史快照";
}
return false;
}
current_=previous_;
previous_.reset();
rollback_count_++;
return true;
}

std::uint64_t ParameterHotReloadManager::version() const {
std::shared_lock<std::shared_mutex> lock(rw_mutex_);
return current_->version;
}

std::uint64_t ParameterHotReloadManager::commit_count() const {
std::shared_lock<std::shared_mutex> lock(rw_mutex_);
return commit_count_;
}

std::uint64_t ParameterHotReloadManager::rollback_count() const {
std::shared_lock<std::shared_mutex> lock(rw_mutex_);
return rollback_count_;
}

std::uint64_t ParameterHotReloadManager::rejected_count() const {
std::shared_lock<std::shared_mutex> lock(rw_mutex_);
return rejected_count_;
}

}  // namespace day39_plugin_params
