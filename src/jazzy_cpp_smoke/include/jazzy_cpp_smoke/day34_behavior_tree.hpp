#ifndef JAZZY_CPP_SMOKE_DAY34_BEHAVIOR_TREE_HPP
#define JAZZY_CPP_SMOKE_DAY34_BEHAVIOR_TREE_HPP

#include <memory>
#include <string>
#include <vector>

namespace day31_costmap {
class LayeredCostmap2D;
}

namespace day34_bt {

// 行为树节点返回状态
enum class BtStatus {
IDLE,
RUNNING,
SUCCESS,
FAILURE
};

const char* status_name(BtStatus status);

// 行为树黑板（共享状态与恢复账本，免用异常和 std::any）
struct Blackboard {
double robot_x=0.0;
double robot_y=0.0;
double robot_yaw=0.0;
double last_cmd_linear=0.0;
double last_cmd_angular=0.0;
bool goal_reached=false;
bool stuck_detected=false;
bool obstacle_blocking_backup=false;
bool costmap_cleared=false;
bool recovery_succeeded=false;
int clear_costmap_count=0;
int spin_count=0;
int backup_count=0;
int total_recovery_triggers=0;
double clear_window_half_extent=1.5;
day31_costmap::LayeredCostmap2D* costmap=nullptr;
std::vector<std::string> event_log;

void record(const std::string& message);
};

// 普通函数回调签名（优先使用普通函数指针，避免复杂 lambda）
using ActionFunc=BtStatus (*)(Blackboard& bb);
using ConditionFunc=bool (*)(Blackboard& bb);

// 行为树节点基类
class BtNode {
public:
explicit BtNode(std::string name);
virtual ~BtNode()=default;

BtStatus tick(Blackboard& bb);
virtual void reset();

const std::string& name() const;
BtStatus last_status() const;

protected:
virtual BtStatus on_tick(Blackboard& bb)=0;

std::string name_;
BtStatus last_status_=BtStatus::IDLE;
};

using BtNodePtr=std::shared_ptr<BtNode>;

// Sequence 顺序节点（AND：全成功才成功；某节点 RUNNING 时记忆下标）
class SequenceNode : public BtNode {
public:
explicit SequenceNode(std::string name);
void add_child(BtNodePtr child);
void reset() override;

protected:
BtStatus on_tick(Blackboard& bb) override;

private:
std::vector<BtNodePtr> children_;
std::size_t current_idx_=0;
};

// ReactiveSequence 响应式顺序节点（每拍从头检查条件，前提失效立刻重置后续节点）
class ReactiveSequenceNode : public BtNode {
public:
explicit ReactiveSequenceNode(std::string name);
void add_child(BtNodePtr child);
void reset() override;

protected:
BtStatus on_tick(Blackboard& bb) override;

private:
std::vector<BtNodePtr> children_;
};

// Fallback 兜底选择节点（OR：任一成功即成功；全失败才失败）
class FallbackNode : public BtNode {
public:
explicit FallbackNode(std::string name);
void add_child(BtNodePtr child);
void reset() override;

protected:
BtStatus on_tick(Blackboard& bb) override;

private:
std::vector<BtNodePtr> children_;
std::size_t current_idx_=0;
};

// Retry 装饰节点（最多允许尝试 max_attempts 次，失败后重置子节点并返回 RUNNING 供下拍重试）
class RetryNode : public BtNode {
public:
RetryNode(
std::string name,
BtNodePtr child,
int max_attempts
);

void reset() override;
int attempts_used() const;
int max_attempts() const;

protected:
BtStatus on_tick(Blackboard& bb) override;

private:
BtNodePtr child_;
int max_attempts_=1;
int attempts_used_=0;
};

// Inverter 装饰节点（SUCCESS 与 FAILURE 互换）
class InverterNode : public BtNode {
public:
InverterNode(
std::string name,
BtNodePtr child
);

void reset() override;

protected:
BtStatus on_tick(Blackboard& bb) override;

private:
BtNodePtr child_;
};

// 通用条件节点
class ConditionNode : public BtNode {
public:
ConditionNode(
std::string name,
ConditionFunc func
);

protected:
BtStatus on_tick(Blackboard& bb) override;

private:
ConditionFunc func_=nullptr;
};

// 通用动作节点
class ActionNode : public BtNode {
public:
ActionNode(
std::string name,
ActionFunc func
);

protected:
BtStatus on_tick(Blackboard& bb) override;

private:
ActionFunc func_=nullptr;
};

// Nav2 恢复策略 1：清理动态代价地图局部窗口
class ClearCostmapAction : public BtNode {
public:
ClearCostmapAction(
std::string name,
double half_extent_m=1.5
);

protected:
BtStatus on_tick(Blackboard& bb) override;

private:
double half_extent_m_=1.5;
};

// Nav2 恢复策略 2：原地旋转脱困
class SpinRecoveryAction : public BtNode {
public:
SpinRecoveryAction(
std::string name,
double target_angle_rad=1.5707963267948966,
double angular_speed_rad_s=0.8,
double dt_s=0.1,
int max_ticks=60
);

void reset() override;
double accumulated_angle() const;

protected:
BtStatus on_tick(Blackboard& bb) override;

private:
double target_angle_rad_=1.5707963267948966;
double angular_speed_rad_s_=0.8;
double dt_s_=0.1;
int max_ticks_=60;
int ticks_=0;
double accumulated_angle_=0.0;
};

// Nav2 恢复策略 3：安全后退脱困
class BackUpRecoveryAction : public BtNode {
public:
BackUpRecoveryAction(
std::string name,
double target_dist_m=0.30,
double backup_speed_m_s=0.15,
double dt_s=0.1,
int max_ticks=40
);

void reset() override;
double accumulated_dist() const;

protected:
BtStatus on_tick(Blackboard& bb) override;

private:
double target_dist_m_=0.30;
double backup_speed_m_s_=0.15;
double dt_s_=0.1;
int max_ticks_=40;
int ticks_=0;
double accumulated_dist_=0.0;
};

// 构造标准 Nav2 恢复子树：依次执行 ClearCostmap -> BackUp -> Spin
BtNodePtr build_default_recovery_sequence(
double clear_half_extent_m=1.5,
double backup_dist_m=0.30,
double spin_angle_rad=1.5707963267948966
);

}  // namespace day34_bt

#endif
