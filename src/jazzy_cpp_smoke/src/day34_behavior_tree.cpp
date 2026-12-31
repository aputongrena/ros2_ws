#include "jazzy_cpp_smoke/day34_behavior_tree.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "jazzy_cpp_smoke/day31_costmap.hpp"

namespace day34_bt {

const char* status_name(BtStatus status) {
switch(status) {
case BtStatus::IDLE:
return "IDLE";
case BtStatus::RUNNING:
return "RUNNING";
case BtStatus::SUCCESS:
return "SUCCESS";
case BtStatus::FAILURE:
return "FAILURE";
default:
return "UNKNOWN";
}
}

void Blackboard::record(const std::string& message) {
event_log.push_back(message);
}

BtNode::BtNode(std::string name)
: name_(std::move(name)) {
}

BtStatus BtNode::tick(Blackboard& bb) {
last_status_=on_tick(bb);
return last_status_;
}

void BtNode::reset() {
last_status_=BtStatus::IDLE;
}

const std::string& BtNode::name() const {
return name_;
}

BtStatus BtNode::last_status() const {
return last_status_;
}

SequenceNode::SequenceNode(std::string name)
: BtNode(std::move(name)) {
}

void SequenceNode::add_child(BtNodePtr child) {
if(child!=nullptr) {
children_.push_back(std::move(child));
}
}

void SequenceNode::reset() {
current_idx_=0;
for(auto& c:children_) {
c->reset();
}
BtNode::reset();
}

BtStatus SequenceNode::on_tick(Blackboard& bb) {
if(children_.empty()) {
return BtStatus::SUCCESS;
}
while(current_idx_<children_.size()) {
const BtStatus s=children_[current_idx_]->tick(bb);
if(s==BtStatus::RUNNING) {
return BtStatus::RUNNING;
}
if(s==BtStatus::FAILURE) {
reset();
return BtStatus::FAILURE;
}
current_idx_++;
}
reset();
return BtStatus::SUCCESS;
}

ReactiveSequenceNode::ReactiveSequenceNode(std::string name)
: BtNode(std::move(name)) {
}

void ReactiveSequenceNode::add_child(BtNodePtr child) {
if(child!=nullptr) {
children_.push_back(std::move(child));
}
}

void ReactiveSequenceNode::reset() {
for(auto& c:children_) {
c->reset();
}
BtNode::reset();
}

BtStatus ReactiveSequenceNode::on_tick(Blackboard& bb) {
if(children_.empty()) {
return BtStatus::SUCCESS;
}
for(std::size_t i=0;i<children_.size();i++) {
const BtStatus s=children_[i]->tick(bb);
if(s==BtStatus::RUNNING) {
return BtStatus::RUNNING;
}
if(s==BtStatus::FAILURE) {
// 前提失效，立刻重置后续子节点避免残留旧进度
for(std::size_t j=i+1;j<children_.size();j++) {
children_[j]->reset();
}
return BtStatus::FAILURE;
}
}
reset();
return BtStatus::SUCCESS;
}

FallbackNode::FallbackNode(std::string name)
: BtNode(std::move(name)) {
}

void FallbackNode::add_child(BtNodePtr child) {
if(child!=nullptr) {
children_.push_back(std::move(child));
}
}

void FallbackNode::reset() {
current_idx_=0;
for(auto& c:children_) {
c->reset();
}
BtNode::reset();
}

BtStatus FallbackNode::on_tick(Blackboard& bb) {
if(children_.empty()) {
return BtStatus::FAILURE;
}
while(current_idx_<children_.size()) {
const BtStatus s=children_[current_idx_]->tick(bb);
if(s==BtStatus::RUNNING) {
return BtStatus::RUNNING;
}
if(s==BtStatus::SUCCESS) {
reset();
return BtStatus::SUCCESS;
}
current_idx_++;
}
reset();
return BtStatus::FAILURE;
}

RetryNode::RetryNode(
std::string name,
BtNodePtr child,
int max_attempts
)
: BtNode(std::move(name)),
  child_(std::move(child)),
  max_attempts_(std::max(1,max_attempts)) {
}

void RetryNode::reset() {
attempts_used_=0;
if(child_!=nullptr) {
child_->reset();
}
BtNode::reset();
}

int RetryNode::attempts_used() const {
return attempts_used_;
}

int RetryNode::max_attempts() const {
return max_attempts_;
}

BtStatus RetryNode::on_tick(Blackboard& bb) {
if(child_==nullptr) {
return BtStatus::FAILURE;
}
if(attempts_used_>=max_attempts_) {
return BtStatus::FAILURE;
}
const BtStatus s=child_->tick(bb);
if(s==BtStatus::RUNNING) {
return BtStatus::RUNNING;
}
if(s==BtStatus::SUCCESS) {
attempts_used_=0;
return BtStatus::SUCCESS;
}
attempts_used_++;
child_->reset();
if(attempts_used_<max_attempts_) {
bb.record(name_+": 第"+std::to_string(attempts_used_)+"次失败，准备重试");
return BtStatus::RUNNING;
}
bb.record(name_+": 达到最大尝试次数"+std::to_string(max_attempts_)+"，放弃");
return BtStatus::FAILURE;
}

InverterNode::InverterNode(
std::string name,
BtNodePtr child
)
: BtNode(std::move(name)),
  child_(std::move(child)) {
}

void InverterNode::reset() {
if(child_!=nullptr) {
child_->reset();
}
BtNode::reset();
}

BtStatus InverterNode::on_tick(Blackboard& bb) {
if(child_==nullptr) {
return BtStatus::FAILURE;
}
const BtStatus s=child_->tick(bb);
if(s==BtStatus::SUCCESS) {
return BtStatus::FAILURE;
}
if(s==BtStatus::FAILURE) {
return BtStatus::SUCCESS;
}
return BtStatus::RUNNING;
}

ConditionNode::ConditionNode(
std::string name,
ConditionFunc func
)
: BtNode(std::move(name)),
  func_(func) {
}

BtStatus ConditionNode::on_tick(Blackboard& bb) {
if(func_==nullptr) {
return BtStatus::FAILURE;
}
return func_(bb)?BtStatus::SUCCESS:BtStatus::FAILURE;
}

ActionNode::ActionNode(
std::string name,
ActionFunc func
)
: BtNode(std::move(name)),
  func_(func) {
}

BtStatus ActionNode::on_tick(Blackboard& bb) {
if(func_==nullptr) {
return BtStatus::FAILURE;
}
return func_(bb);
}

ClearCostmapAction::ClearCostmapAction(
std::string name,
double half_extent_m
)
: BtNode(std::move(name)),
  half_extent_m_(std::max(0.0,half_extent_m)) {
}

BtStatus ClearCostmapAction::on_tick(Blackboard& bb) {
bb.last_cmd_linear=0.0;
bb.last_cmd_angular=0.0;
if(bb.costmap==nullptr||!bb.costmap->is_valid()) {
bb.record(name_+": 未挂载有效代价地图");
return BtStatus::FAILURE;
}
const double extent=bb.clear_window_half_extent>0.0?bb.clear_window_half_extent:half_extent_m_;
const int cleared=bb.costmap->clear_obstacle_window_world(bb.robot_x,bb.robot_y,extent);
bb.costmap->update_master();
bb.costmap_cleared=true;
bb.clear_costmap_count++;
bb.record(name_+": 已清理动态障碍格="+std::to_string(cleared));
return BtStatus::SUCCESS;
}

SpinRecoveryAction::SpinRecoveryAction(
std::string name,
double target_angle_rad,
double angular_speed_rad_s,
double dt_s,
int max_ticks
)
: BtNode(std::move(name)),
  target_angle_rad_(std::max(0.01,std::fabs(target_angle_rad))),
  angular_speed_rad_s_(std::max(0.05,std::fabs(angular_speed_rad_s))),
  dt_s_(std::max(0.01,dt_s)),
  max_ticks_(std::max(1,max_ticks)) {
}

void SpinRecoveryAction::reset() {
ticks_=0;
accumulated_angle_=0.0;
BtNode::reset();
}

double SpinRecoveryAction::accumulated_angle() const {
return accumulated_angle_;
}

BtStatus SpinRecoveryAction::on_tick(Blackboard& bb) {
if(ticks_>=max_ticks_) {
bb.last_cmd_linear=0.0;
bb.last_cmd_angular=0.0;
bb.record(name_+": 旋转恢复超时失败");
reset();
return BtStatus::FAILURE;
}
ticks_++;
bb.last_cmd_linear=0.0;
bb.last_cmd_angular=angular_speed_rad_s_;
accumulated_angle_+=angular_speed_rad_s_*dt_s_;
if(accumulated_angle_>=target_angle_rad_) {
bb.last_cmd_angular=0.0;
bb.spin_count++;
bb.record(name_+": 原地旋转脱困完成");
reset();
return BtStatus::SUCCESS;
}
return BtStatus::RUNNING;
}

BackUpRecoveryAction::BackUpRecoveryAction(
std::string name,
double target_dist_m,
double backup_speed_m_s,
double dt_s,
int max_ticks
)
: BtNode(std::move(name)),
  target_dist_m_(std::max(0.01,std::fabs(target_dist_m))),
  backup_speed_m_s_(std::max(0.02,std::fabs(backup_speed_m_s))),
  dt_s_(std::max(0.01,dt_s)),
  max_ticks_(std::max(1,max_ticks)) {
}

void BackUpRecoveryAction::reset() {
ticks_=0;
accumulated_dist_=0.0;
BtNode::reset();
}

double BackUpRecoveryAction::accumulated_dist() const {
return accumulated_dist_;
}

BtStatus BackUpRecoveryAction::on_tick(Blackboard& bb) {
if(bb.obstacle_blocking_backup) {
bb.last_cmd_linear=0.0;
bb.last_cmd_angular=0.0;
bb.record(name_+": 后方存在障碍，禁止倒车");
reset();
return BtStatus::FAILURE;
}
if(ticks_>=max_ticks_) {
bb.last_cmd_linear=0.0;
bb.last_cmd_angular=0.0;
bb.record(name_+": 后退恢复超时失败");
reset();
return BtStatus::FAILURE;
}
ticks_++;
bb.last_cmd_linear=-backup_speed_m_s_;
bb.last_cmd_angular=0.0;
accumulated_dist_+=backup_speed_m_s_*dt_s_;
if(accumulated_dist_>=target_dist_m_) {
bb.last_cmd_linear=0.0;
bb.backup_count++;
bb.record(name_+": 安全后退脱困完成");
reset();
return BtStatus::SUCCESS;
}
return BtStatus::RUNNING;
}

BtNodePtr build_default_recovery_sequence(
double clear_half_extent_m,
double backup_dist_m,
double spin_angle_rad
) {
auto seq=std::make_shared<SequenceNode>("Nav2RecoverySequence");
seq->add_child(std::make_shared<ClearCostmapAction>("ClearCostmap",clear_half_extent_m));
seq->add_child(std::make_shared<BackUpRecoveryAction>("BackUp",backup_dist_m,0.15,0.1,40));
seq->add_child(std::make_shared<SpinRecoveryAction>("Spin",spin_angle_rad,0.8,0.1,60));
return seq;
}

}  // namespace day34_bt
