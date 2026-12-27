# ROS2 Day 30 挖空练习指南：迷你 Nav2 闭环节点综合实战

> 导航：[Day 26](day26_practice_guide.md) · [Day 27](day27_practice_guide.md) · [Day 28](day28_practice_guide.md) · [Day 29](day29_practice_guide.md) · **Day 30** · [总手册与架构图](day26_30_handbook_and_faq.md) · [离线复习台](day26_30_study_hub.html)  
> 配套骨架文件：`src/jazzy_cpp_smoke/src/mini_nav2_day30_template.cpp`  
> 参考基线：Day 1–25 全部文件保持原样，本阶段不改动现有 `CMakeLists.txt`。

---

## 1. 练习目标与大白话比喻（“四合一迷你代驾内核”）

Day 30 把前面 4 天的硬核考点拧成一股绳，写出一个**麻雀虽小、五脏俱全的迷你 Nav2 核心节点**：

| 融合模块 | 来自哪一天 | 在迷你 Nav2 里的职责 |
| :--- | :--- | :--- |
| `LifecycleNode` 四态总闸 | Day 26 | 未激活前一律拒单、输出零速；停用/清理/关机/出错时先刹车再收资源。 |
| 抢占式 Goal / Cancel / 到站状态机 | Day 27 | `IDLE` / `NAVIGATING` / `CANCELING` / `ESTOP` / `ERROR` 严格流转，支持新单顶旧单与主动取消刹车。 |
| 隔离双 `MutuallyExclusive` 回调组 | Day 28 | `leida_zu_`（雷达快线）与 `renwu_zu_`（任务慢线）彻底隔离，防止导航决策卡死避障雷达。 |
| 零拷贝 `RingBuffer<ScanPtr>` | Day 29 | 独占雷达帧移动入队、只消费最新鲜一帧，过滤 `NaN`/`Inf` 脏点，超 1.0 秒失联立刻急停。 |

---

## 2. 迷你 Nav2 闭环架构图（Mermaid）

```mermaid
flowchart LR
    subgraph LC["Lifecycle 总闸 (Day 26)"]
        ST["Unconfigured / Inactive / Active / Finalized"]
    end
    subgraph CB["CallbackGroup 隔离 (Day 28)"]
        G1["leida_zu_ (高频雷达)"]
        G2["renwu_zu_ (任务/控制)"]
    end
    subgraph BUF["零拷贝缓冲 (Day 29)"]
        RB["RingBuffer<ScanPtr> (取最新帧)"]
    end
    subgraph FSM["安全控制状态机 (Day 27+30)"]
        SM["IDLE <-> NAVIGATING -> CANCELING / ESTOP / ERROR"]
        OUT["/cmd_vel (异常/急停/停用强制归零)"]
    end
    G1 -->|"std::move"| RB
    RB -->|"最新障碍距离与新鲜度"| SM
    G2 -->|"Goal / Cancel / 抢占"| SM
    ST -.->|"未 Active 禁接单且强制零速"| SM
    SM --> OUT
```

---

## 3. 六处 TODO 分步提示卡与验收标准

### TODO(Day30) #1：创建隔离双回调组与雷达缓冲
- **提示**：构造函数里用 `create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)` 建 `leida_zu_` 和 `renwu_zu_`，成员里放固定容量 `RingBuffer`（如 `leida_huancun_(8)`）。
- **验收**：两组指针都非空且互相不相等（`leida_zu_!=renwu_zu_`）。

### TODO(Day30) #2：`on_configure` 初始化资源
- **提示**：创建 `LifecyclePublisher<Twist>`，清空缓冲并置 `yipeizhi_=true`、`zhuangtai_=IDLE`。
- **验收**：配置成功进入 `Inactive`，但此时发目标仍必须被拒绝。

### TODO(Day30) #3：`on_activate` 放行运行
- **提示**：校验 `yipeizhi_` 与发布者有效后，调用 `sudu_fabuzhe_->on_activate()`，置 `yijihuo_=true`、`zhuangtai_=IDLE`。
- **验收**：进入 `Active` 后允许受理合法目标。

### TODO(Day30) #4：`on_deactivate` / `on_cleanup` / `on_shutdown` / `on_error` 全量刹车收尾
- **提示**：任何下线或出错路径一律先清零速度并置 `yijihuo_=false`、清空当前目标与雷达缓冲。
- **验收**：从 `NAVIGATING` 途中突然调用 `deactivate()`，速度瞬间归零且状态回到 `IDLE`。

### TODO(Day30) #5：`shouli_mubiao` 接管与抢占
- **提示**：依次检查 `yijihuo_==true`、目标坐标与超时秒数有限且合法（坐标 `[-20,20]`、超时 `[1,300]`）、`xianzai_miao` 有限；若原状态是 `NAVIGATING` 则 `qiangzhan_cishu++`；切换到 `NAVIGATING` 并记录开始时刻 `kaishi_miao_`。
- **验收**：未激活、在 `ERROR`、传 `NaN` 或负超时都被拒绝；运行中新单触发抢占。

### TODO(Day30) #6：`zhixing_yigepai` 六级安全守卫
- **提示**：按严格优先级判定：
  1. 未激活 → 输出零速（`IDLE`）；
  2. `CANCELING` → 刹车并退回 `IDLE`；
  3. `ESTOP`/`ERROR` → 持续锁定零速；
  4. 任务耗时超过 `chaoshi_miao` → 转入 `ESTOP` 急停；
  5. 最新雷达缺失、全脏点或超时 `>1.0s` → 转入 `ESTOP` 急停；
  6. 最近障碍 `<0.35m` → 转入 `ESTOP` 急停；
  7. 距离目标 `<0.15m` → 刹车退回 `IDLE`（到站成功）；
  8. 否则输出限幅巡航线速度（`0.10 ~ 0.50 m/s`）。
- **验收**：每一条安全守卫都有对应单测断言，并且提供 `fuwei_jiting()` 仅在雷达新鲜且前方空旷时允许人工从 `ESTOP` 复位到 `IDLE`。

---

## 4. 常见编译 / 运行报错排查表

| 报错 / 现象 | 常见原因 | 解决动作 |
| :--- | :--- | :--- |
| 节点明明停用了还在往外发速度 | `shouli_mubiao` 或 `zhixing_yigepai` 忘了守卫 `yijihuo_` | 所有控制入口第一行先判激活态，否则返回零速。 |
| 雷达拔线了小车还继续盲开 | 只检查了 `zuijin_zhangai<0.35`，忘了检查雷达时间戳新鲜度 | `xianzai_miao - zuixin_shijian > 1.0s` 立刻触发 `ESTOP`。 |
| 急停后障碍物刚挪开一瞬间就突然猛冲 | 没有锁存 `ESTOP` 状态，下一拍又自动切回 `NAVIGATING` | `ESTOP` 必须锁存零速，直到调用显式复位 `fuwei_jiting()` 且体检通过。 |
| 雷达全 `NaN` 导致 `<0.35` 判断为 `false` 误冲 | `NaN` 与任何数比大小都是 `false` | 过滤无效点后若 `youxiao==false`，直接按传感器失效进 `ESTOP`。 |
| 两个回调组写成了同一组指针 | 误把 `leida_zu_` 重复赋给 `renwu_zu_` | 务必分别调用两次 `create_callback_group` 并断言指针不等。 |

---

## 5. 完整参考实现（逐行下方中文注释，已通过 ROS 2 Jazzy 实测）

```cpp
#include <iostream>
// 这行预处理器命令引入标准输入输出库，用于打印迷你 Nav2 闭环决策日志。
#include <string>
// 这行预处理器命令引入字符串库，用于记录拒单理由与状态说明。
#include <memory>
// 这行预处理器命令引入智能指针库，提供 unique_ptr 和生命周期发布者托管。
#include <mutex>
// 这行预处理器命令引入互斥锁库，保护跨回调组共享的缓冲和状态机。
#include <optional>
// 这行预处理器命令引入 C++17 可选值类型，表达空缓冲读取结果。
#include <vector>
// 这行预处理器命令引入动态数组容器，支撑内部固定容量环形缓冲。
#include <cmath>
// 这行预处理器命令引入数学库，用于 std::isfinite、std::fabs、std::hypot。
#include <cstdint>
// 这行预处理器命令引入定宽整数类型库。
#include <cstddef>
// 这行预处理器命令引入 std::size_t 下标类型。
#include <utility>
// 这行预处理器命令引入 std::move 支持零拷贝雷达帧转交。
#include <rclcpp/rclcpp.hpp>
// 这行预处理器命令引入 ROS 2 C++ 核心库。
#include <rclcpp_lifecycle/lifecycle_node.hpp>
// 这行预处理器命令引入 LifecycleNode 生命周期节点基类。
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
// 这行预处理器命令引入受生命周期门禁保护的发布者。
#include <lifecycle_msgs/msg/state.hpp>
// 这行预处理器命令引入生命周期主状态枚举常量。
#include <geometry_msgs/msg/twist.hpp>
// 这行预处理器命令引入底盘速度指令消息定义。
#include <sensor_msgs/msg/laser_scan.hpp>
// 这行预处理器命令引入激光雷达扫描消息定义。

using CallbackReturn=rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
// 这条别名声明把生命周期回调返回值枚举缩短为 CallbackReturn。

using ScanPtr=std::unique_ptr<sensor_msgs::msg::LaserScan>;
// 这条别名声明把独占激光帧指针缩短为 ScanPtr。

enum class DaohangZhuangtai {
// 这个强类型枚举定义了迷你 Nav2 控制状态机的全部状态。
IDLE,
// 这个状态表示空闲待命，速度严格为零。
NAVIGATING,
// 这个状态表示正在执行活跃导航任务并受雷达避障保护。
CANCELING,
// 这个状态表示收到取消请求，将在本拍完成刹车并回到 IDLE。
ESTOP,
// 这个状态表示因超时、雷达失联或障碍过近而锁存急停零速。
ERROR
// 这个状态表示遇到严重错误锁死，等待生命周期回滚清理。
};
// 这个右大括号结束 DaohangZhuangtai 枚举定义。

struct MubiaoShuju {
// 这个结构体封装单次迷你导航目标坐标与超时秒数。
double x=0.0;
// 这个字段保存目标点横坐标（米）。
double y=0.0;
// 这个字段保存目标点纵坐标（米）。
double chaoshi_miao=30.0;
// 这个字段保存允许的最长执行时间（秒）。
};
// 这个右大括号结束 MubiaoShuju 结构体定义。

struct LeidaKuaizhao {
// 这个结构体保存环形缓冲里最近一帧经体检后的障碍物摘要。
float zuijin_zhangai=0.0f;
// 这个字段记录本帧最近的合法障碍物距离（米）。
bool youxiao=false;
// 这个字段标记本帧是否至少包含一个合法激光点。
double shijian_miao=0.0;
// 这个字段记录本帧采集时刻（秒）。
};
// 这个右大括号结束 LeidaKuaizhao 结构体定义。

struct KongzhiShuchu {
// 这个结构体代表控制器单拍运行后产生的状态与安全速度决策。
DaohangZhuangtai zhuangtai=DaohangZhuangtai::IDLE;
// 这个字段反映本拍结束后的状态机新状态。
double xian_sudu=0.0;
// 这个字段保存应发给底盘的前进线速度（米/秒）。
double jiao_sudu=0.0;
// 这个字段保存应发给底盘的角速度（弧度/秒）。
std::string shuoming;
// 这个字段保存本拍决策的中文可读理由。
};
// 这个右大括号结束 KongzhiShuchu 结构体定义。

constexpr double ditu_banjing=20.0;
// 这个常量规定允许派单的最大地图坐标绝对值（米）。

constexpr double anquan_jiting_juli=0.35;
// 这个常量规定最近障碍小于 0.35 米时立刻急停。

constexpr double leida_guoqishijian=1.0;
// 这个常量规定雷达超过 1.0 秒没更新即按失联急停处理。

constexpr double daoda_rongcha=0.15;
// 这个常量规定距目标小于 0.15 米视为安全到站。

constexpr double zuida_xunhang=0.50;
// 这个常量规定正常航行的最高限幅线速度（米/秒）。

const char* daohang_zhuangtai_ming(DaohangZhuangtai z) {
// 这个辅助函数把状态机枚举翻译成通俗中文名。
switch(z) {
// 这行代码根据枚举值分流返回标签。
case DaohangZhuangtai::IDLE:
// 这个分支匹配空闲态。
return "IDLE(空闲待命)";
// 这条语句返回空闲中文名。
case DaohangZhuangtai::NAVIGATING:
// 这个分支匹配行驶态。
return "NAVIGATING(导航执行中)";
// 这条语句返回行驶中文名。
case DaohangZhuangtai::CANCELING:
// 这个分支匹配取消态。
return "CANCELING(取消刹车中)";
// 这条语句返回取消中文名。
case DaohangZhuangtai::ESTOP:
// 这个分支匹配急停锁存态。
return "ESTOP(安全急停)";
// 这条语句返回急停中文名。
case DaohangZhuangtai::ERROR:
// 这个分支匹配严重错误态。
return "ERROR(故障锁定)";
// 这条语句返回错误中文名。
default:
// 这个默认分支防御未知枚举值。
return "UNKNOWN(未知)";
// 这条语句返回兜底标签。
}
// 这个右大括号结束 switch 分支。
}
// 这个右大括号结束 daohang_zhuangtai_ming 函数定义。

class JianyiHuanxingHuanchong {
// 这个内聚环形缓冲器以零拷贝方式托管最多固定容量的激光扫描快照。
public:
// 这个访问说明符公开构造、写入、取最新与清空接口。
explicit JianyiHuanxingHuanchong(std::size_t rongliang)
// 这个显式构造函数接收固定缓冲槽位数。
: rongliang_(rongliang==0?1:rongliang),
// 这行代码把零容量兜底钳制为 1。
  shuju_(rongliang==0?1:rongliang) {
// 这行代码预分配底层槽位向量。
}
// 这个右大括号结束构造函数定义。

bool xieru_zhen(ScanPtr&& zhen,double shijian_miao) {
// 这个方法把独占雷达帧经体检后存入缓冲（零点云拷贝），返回是否发生满队覆写。
if(!zhen||!std::isfinite(shijian_miao)) {
// 这行拦截空指针或非有限时间戳，避免污染缓存。
return false;
// 这条语句拒绝写入非法帧。
}
// 这个右大括号结束输入合法性检查分支。
LeidaKuaizhao kuaizhao;
// 这个快照结构记录体检结果。
kuaizhao.shijian_miao=shijian_miao;
// 这行代码保存本帧采集时刻。
bool zhaodao=false;
// 这个标记记录是否找到至少一个合法测距点。
float zuixiao=0.0f;
// 这个变量记录最小合法障碍距离。
for(std::size_t i=0;i<zhen->ranges.size();i++) {
// 这个循环过滤雷达点云中的脏点并求最近障碍物。
float d=zhen->ranges[i];
// 这行代码读取第 i 个距离采样值。
if(std::isfinite(d)&&d>=zhen->range_min&&d<=zhen->range_max) {
// 这行仅接受有限且在量程内的合法点。
if(!zhaodao||d<zuixiao) {
// 这行更新最近障碍距离。
zuixiao=d;
// 这行代码记录新的最小值。
zhaodao=true;
// 这行代码标记本帧存在合法测距点。
}
// 这个右大括号结束最小值比较分支。
}
// 这个右大括号结束合法点过滤分支。
}
// 这个右大括号结束点云遍历循环。
kuaizhao.youxiao=zhaodao;
// 这行代码写入本帧有效标记。
kuaizhao.zuijin_zhangai=zhaodao?zuixiao:0.0f;
// 这行代码写入最近障碍距离。
bool fugai=false;
// 这个标记记录是否触发了最老帧覆写淘汰。
if(geshu_==rongliang_) {
// 这行检查缓冲是否已满。
diuzhen_++;
// 这行代码累加满队丢帧计数。
fugai=true;
// 这行代码标记发生覆写。
} else {
// 这个 else 分支处理缓冲未满情况。
geshu_++;
// 这行代码累加当前有效帧数。
}
// 这个右大括号结束满队判别分支。
shuju_[wei_]=kuaizhao;
// 这行代码把最新摘要写进环形槽位。
wei_=(wei_+1)%rongliang_;
// 这行代码环形推进写指针。
zhen.reset();
// 这行代码释放已消费完的独占指针，保证零滞留内存。
return fugai;
// 这条语句返回是否触发覆写。
}
// 这个右大括号结束 xieru_zhen 方法定义。

std::optional<LeidaKuaizhao> duqu_zuixin() const {
// 这个只读方法返回缓冲中最新写入的雷达快照而不破坏历史。
if(geshu_==0) {
// 这行检查是否还没收到过雷达帧。
return std::nullopt;
// 这条语句返回空可选值。
}
// 这个右大括号结束空缓冲判断分支。
std::size_t xiaobiao=(wei_+rongliang_-1)%rongliang_;
// 这行代码用安全写法避免无符号下标下溢。
return shuju_[xiaobiao];
// 这条语句返回最新一帧快照。
}
// 这个右大括号结束 duqu_zuixin 方法定义。

void qingkong() {
// 这个方法清空已存雷达快照并把写入状态复位。
wei_=0;
// 这行代码把写指针归零。
geshu_=0;
// 这行代码把有效帧数归零。
}
// 这个右大括号结束 qingkong 方法定义。

std::size_t diuzhen_shu() const {
// 这个方法返回累计满队覆写丢帧次数。
return diuzhen_;
// 这条语句返回丢帧总数。
}
// 这个右大括号结束 diuzhen_shu 方法定义。

private:
// 这个访问说明符隐藏内部环形存储细节。
std::size_t rongliang_=1;
// 这个字段记录固定槽位容量。
std::vector<LeidaKuaizhao> shuju_;
// 这个向量保存固定数量的雷达快照槽位。
std::size_t wei_=0;
// 这个索引指向下一个写入位置。
std::size_t geshu_=0;
// 这个字段记录当前有效快照数。
std::size_t diuzhen_=0;
// 这个字段记录满队覆写次数。
};
// 这个右大括号结束 JianyiHuanxingHuanchong 类定义。

class MiniNav2Jiedian : public rclcpp_lifecycle::LifecycleNode {
// 这个综合类融合生命周期、回调组隔离、零拷贝雷达缓存与安全急停闭环状态机。
public:
// 这个访问说明符公开节点构造、任务驱动和状态观测接口。
explicit MiniNav2Jiedian(const std::string& mingzi)
// 这个显式构造函数接收迷你 Nav2 节点名。
: rclcpp_lifecycle::LifecycleNode(mingzi),
// 这行初始化列表调用 LifecycleNode 基类构造。
  leida_huancun_(8) {
// 这行初始化列表创建容量为 8 的固定雷达快照缓冲。
leida_zu_=this->create_callback_group(
// 这行代码创建专用于高频激光雷达的互斥回调组。
rclcpp::CallbackGroupType::MutuallyExclusive
// 这个参数确保雷达回调组内部串行且与任务组物理隔离。
);
// 这行结束雷达回调组创建。
renwu_zu_=this->create_callback_group(
// 这行代码创建专用于任务接管与控制周期的独立互斥回调组。
rclcpp::CallbackGroupType::MutuallyExclusive
// 这个参数保证任务决策不会卡住高频雷达避障通道。
);
// 这行结束任务回调组创建。
}
// 这个右大括号结束构造函数定义。

CallbackReturn on_configure(const rclcpp_lifecycle::State& shangyige) override {
// 这个生命周期回调在配置阶段创建发布者并复位缓冲与账本。
(void)shangyige;
// 这条语句显式忽略前驱状态参数。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁保护内部状态切换。
if(!sudu_fabuzhe_) {
// 这行避免重复配置时重复创建发布者。
sudu_fabuzhe_=this->create_publisher<geometry_msgs::msg::Twist>(
// 这行代码创建受生命周期门禁保护的 /cmd_vel 发布者。
"cmd_vel",
// 这个参数指定速度话题名。
10
// 这个参数指定队列深度为 10。
);
// 这行结束发布者创建调用。
}
// 这个右大括号结束发布者创建分支。
leida_huancun_.qingkong();
// 这行代码清空可能残留的旧雷达帧。
yipeizhi_=true;
// 这行代码记录配置已完成。
yijihuo_=false;
// 这行代码确保配置阶段绝不放行运行。
zhuangtai_=DaohangZhuangtai::IDLE;
// 这行代码将内部控制状态复位为空闲待命。
return CallbackReturn::SUCCESS;
// 这条语句允许节点迁入 Inactive。
}
// 这个右大括号结束 on_configure 回调定义。

CallbackReturn on_activate(const rclcpp_lifecycle::State& shangyige) override {
// 这个生命周期回调只有在完成配置后才拉开速度闸门允许接单。
(void)shangyige;
// 这条语句显式忽略前驱状态参数。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁保证激活操作原子完成。
if(!yipeizhi_||!sudu_fabuzhe_) {
// 这行拦截未配置就强行激活的非法场景。
return CallbackReturn::FAILURE;
// 这条语句拒绝进入 Active。
}
// 这个右大括号结束前提校验分支。
sudu_fabuzhe_->on_activate();
// 这行代码正式放行 /cmd_vel 生命周期发布者。
yijihuo_=true;
// 这行代码置位节点激活标记。
zhuangtai_=DaohangZhuangtai::IDLE;
// 这行代码确保激活起点处于静止空闲态。
return CallbackReturn::SUCCESS;
// 这条语句允许节点迁入 Active。
}
// 这个右大括号结束 on_activate 回调定义。

CallbackReturn on_deactivate(const rclcpp_lifecycle::State& shangyige) override {
// 这个生命周期回调停用时强制发零速刹车并清空活跃任务。
(void)shangyige;
// 这条语句显式忽略前驱状态参数。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁执行停用刹车。
anquan_shache_wusuo();
// 这行代码先发零速刹车并关闭发布者闸门。
yijihuo_=false;
// 这行代码清除激活运行标记。
zhuangtai_=DaohangZhuangtai::IDLE;
// 这行代码把内部状态复位回 IDLE。
return CallbackReturn::SUCCESS;
// 这条语句允许节点退回 Inactive。
}
// 这个右大括号结束 on_deactivate 回调定义。

CallbackReturn on_cleanup(const rclcpp_lifecycle::State& shangyige) override {
// 这个生命周期回调彻底释放速度发布者并清空缓存。
(void)shangyige;
// 这条语句显式忽略前驱状态参数。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁保护清理过程。
anquan_shache_wusuo();
// 这行代码兜底先停用刹车。
sudu_fabuzhe_.reset();
// 这行代码释放生命周期发布者智能指针。
leida_huancun_.qingkong();
// 这行代码清空雷达缓冲。
yipeizhi_=false;
// 这行代码清除已配置标记。
yijihuo_=false;
// 这行代码清除已激活标记。
zhuangtai_=DaohangZhuangtai::IDLE;
// 这行代码复位状态机为空闲。
return CallbackReturn::SUCCESS;
// 这条语句允许节点退回 Unconfigured。
}
// 这个右大括号结束 on_cleanup 回调定义。

CallbackReturn on_shutdown(const rclcpp_lifecycle::State& shangyige) override {
// 这个生命周期回调在关机终结前执行安全刹车与全量资源释放。
(void)shangyige;
// 这条语句显式忽略前驱状态参数。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁保证关机原子收尾。
anquan_shache_wusuo();
// 这行代码执行刹车与关闸。
sudu_fabuzhe_.reset();
// 这行代码释放发布者资源。
leida_huancun_.qingkong();
// 这行代码清空雷达缓冲。
yipeizhi_=false;
// 这行代码清除配置标记。
yijihuo_=false;
// 这行代码清除激活标记。
zhuangtai_=DaohangZhuangtai::IDLE;
// 这行代码复位内部状态。
return CallbackReturn::SUCCESS;
// 这条语句允许节点落入 Finalized。
}
// 这个右大括号结束 on_shutdown 回调定义。

CallbackReturn on_error(const rclcpp_lifecycle::State& shangyige) override {
// 这个生命周期回调在严重错误时急停刹车并退回安全可清理状态。
(void)shangyige;
// 这条语句显式忽略前驱状态参数。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁执行故障急停。
anquan_shache_wusuo();
// 这行代码立即刹车关闸。
sudu_fabuzhe_.reset();
// 这行代码释放发布者避免带病运行。
leida_huancun_.qingkong();
// 这行代码清空雷达缓冲。
yipeizhi_=false;
// 这行代码清除配置标记。
yijihuo_=false;
// 这行代码清除激活标记。
zhuangtai_=DaohangZhuangtai::ERROR;
// 这行代码把内部状态锁定为 ERROR 等待重新配置。
return CallbackReturn::SUCCESS;
// 这条语句允许生命周期退回 Unconfigured。
}
// 这个右大括号结束 on_error 回调定义。

bool weiru_leida(ScanPtr&& zhen,double shijian_miao) {
// 这个接口模拟雷达回调组以零拷贝方式把最新扫描帧送入缓冲区。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁避免与控制拍同时读写缓冲。
return leida_huancun_.xieru_zhen(std::move(zhen),shijian_miao);
// 这条语句通过移动语义转交雷达帧并返回是否发生覆写。
}
// 这个右大括号结束 weiru_leida 接口定义。

bool shouli_mubiao(const MubiaoShuju& mubiao,double xianzai_miao,std::string& yuanyin) {
// 这个接口在 Active 态下校验并接管新目标，支持抢占正在执行的旧任务。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁确保状态检查与目标切换是原子的。
if(!yijihuo_) {
// 这行拦截未激活状态下的一切导航接单请求。
yuanyin="节点未处于 Active 激活状态，拒绝接单";
// 这行代码写入拒单理由。
return false;
// 这条语句拒绝目标。
}
// 这个右大括号结束激活守卫分支。
if(zhuangtai_==DaohangZhuangtai::ESTOP||zhuangtai_==DaohangZhuangtai::ERROR) {
// 这行禁止在未人工复位的急停或故障锁定态盲目再发单。
yuanyin="当前处于急停/故障锁定态，请先体检复位";
// 这行代码写入拒单理由。
return false;
// 这条语句拒绝目标。
}
// 这个右大括号结束锁存保护分支。
if(!std::isfinite(mubiao.x)||!std::isfinite(mubiao.y)||!std::isfinite(mubiao.chaoshi_miao)||!std::isfinite(xianzai_miao)) {
// 这行拦截任何 NaN 或 Inf 异常数值。
yuanyin="目标坐标、超时或时间戳含非法 NaN/Inf";
// 这行代码写入拒单理由。
return false;
// 这条语句拒绝目标。
}
// 这个右大括号结束有限性检查分支。
if(std::fabs(mubiao.x)>ditu_banjing||std::fabs(mubiao.y)>ditu_banjing) {
// 这行拦截超出地图安全半径的越界坐标。
yuanyin="目标坐标超出地图安全半径 [-20, 20] 米";
// 这行代码写入拒单理由。
return false;
// 这条语句拒绝目标。
}
// 这个右大括号结束地图边界检查分支。
if(mubiao.chaoshi_miao<1.0||mubiao.chaoshi_miao>300.0) {
// 这行拦截过短或过长的异常超时阈值。
yuanyin="目标超时时间必须在 [1, 300] 秒范围内";
// 这行代码写入拒单理由。
return false;
// 这条语句拒绝目标。
}
// 这个右大括号结束超时范围检查分支。
if(zhuangtai_==DaohangZhuangtai::NAVIGATING) {
// 这行检测是否顶掉了正在执行中的旧导航任务。
qiangzhan_cishu_++;
// 这行代码把单活抢占计数加 1。
}
// 这个右大括号结束抢占计数分支。
dangqian_mubiao_=mubiao;
// 这行代码保存新目标数据。
kaishi_miao_=xianzai_miao;
// 这行代码记录本单起跑时刻用于超时监控。
zhuangtai_=DaohangZhuangtai::NAVIGATING;
// 这行代码切换到导航执行态。
yuanyin="";
// 这行代码清空拒绝原因。
return true;
// 这条语句确认接单成功。
}
// 这个右大括号结束 shouli_mubiao 接口定义。

bool qingqiu_quxiao() {
// 这个接口接收外部 Cancel 退单请求并立刻切入 CANCELING 安全刹车态。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁保护状态迁移。
if(zhuangtai_!=DaohangZhuangtai::NAVIGATING) {
// 这行只在正在导航时才需要受理取消。
return false;
// 这条语句告诉调用方当前没有可取消的任务。
}
// 这个右大括号结束状态检查分支。
zhuangtai_=DaohangZhuangtai::CANCELING;
// 这行代码把状态切到 CANCELING 等待下一拍立刻刹车结单。
return true;
// 这条语句确认取消请求已受理。
}
// 这个右大括号结束 qingqiu_quxiao 接口定义。

bool fuwei_jiting(double xianzai_miao) {
// 这个安全复位接口只有在雷达新鲜且前方空旷时才允许解除 ESTOP 锁存。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁保护复位体检。
if(zhuangtai_!=DaohangZhuangtai::ESTOP||!yijihuo_||!std::isfinite(xianzai_miao)) {
// 这行限定复位只能在激活态的 ESTOP 锁存状态下执行。
return false;
// 这条语句拒绝非法复位。
}
// 这个右大括号结束前提检查分支。
auto zuixin=leida_huancun_.duqu_zuixin();
// 这行代码查看最新雷达快照。
if(!zuixin.has_value()||!zuixin->youxiao) {
// 这行拒绝在雷达缺失或全脏点时盲目解除急停。
return false;
// 这条语句保持急停锁存。
}
// 这个右大括号结束雷达有效性检查分支。
double shijiancha=xianzai_miao-zuixin->shijian_miao;
// 这行代码计算雷达数据延迟（秒）。
if(shijiancha<0.0||shijiancha>leida_guoqishijian||zuixin->zuijin_zhangai<anquan_jiting_juli) {
// 这行拒绝在雷达过期、未来时间戳异常或前方仍贴着障碍物时复位。
return false;
// 这条语句保持急停锁存。
}
// 这个右大括号结束安全距离与新鲜度检查分支。
zhuangtai_=DaohangZhuangtai::IDLE;
// 这行代码安全解除急停锁存并回到空闲待命态。
return true;
// 这条语句确认急停已解除。
}
// 这个右大括号结束 fuwei_jiting 接口定义。

KongzhiShuchu zhixing_yigepai(double xianzai_miao,double dangqian_x,double dangqian_y) {
// 这个核心闭环节拍函数按严格安全优先级依次执行守卫并发布速度。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁保证决策与状态更新一致。
KongzhiShuchu shuchu;
// 这个输出对象默认携带安全零速。
if(!yijihuo_) {
// 第 1 道守卫：只要不在 Active 激活态，一律保持零速禁止行驶。
shuchu.zhuangtai=zhuangtai_;
// 这行代码返回当前非激活状态。
shuchu.shuoming="节点未激活，强制零速";
// 这行代码写入保护说明。
return shuchu;
// 这条语句立即返回零速。
}
// 这个右大括号结束未激活守卫分支。
if(zhuangtai_==DaohangZhuangtai::CANCELING) {
// 第 2 道守卫：收到取消请求时立即刹车并结算退回 IDLE。
fabu_sudu_wusuo(0.0,0.0);
// 这行代码发布零速停车指令。
jiting_cishu_++;
// 这行代码记录一次安全刹车。
zhuangtai_=DaohangZhuangtai::IDLE;
// 这行代码退回空闲待命态。
shuchu.zhuangtai=zhuangtai_;
// 这行代码写入最新状态。
shuchu.shuoming="取消任务完成，已零速刹车回到 IDLE";
// 这行代码写入说明文字。
return shuchu;
// 这条语句返回零速取消结果。
}
// 这个右大括号结束取消守卫分支。
if(zhuangtai_!=DaohangZhuangtai::NAVIGATING) {
// 第 3 道守卫：IDLE/ESTOP/ERROR 态全部锁死零速等待外部指令或复位。
fabu_sudu_wusuo(0.0,0.0);
// 这行代码确保静止状态速度恒为零。
shuchu.zhuangtai=zhuangtai_;
// 这行代码填入当前状态。
shuchu.shuoming=daohang_zhuangtai_ming(zhuangtai_);
// 这行代码填入中文状态标签。
return shuchu;
// 这条语句返回零速。
}
// 这个右大括号结束非行驶态守卫分支。
if(!std::isfinite(xianzai_miao)||!std::isfinite(dangqian_x)||!std::isfinite(dangqian_y)) {
// 第 4 道守卫（异常输入）：时间或自身定位含 NaN/Inf 立即触发 ESTOP。
return jinru_jiting_wusuo("定位或时钟出现 NaN/Inf，触发安全急停");
// 这条语句锁存急停并返回零速。
}
// 这个右大括号结束定位异常守卫分支。
if((xianzai_miao-kaishi_miao_)>dangqian_mubiao_.chaoshi_miao) {
// 第 5 道守卫：单次导航超时未到立刻急停锁存防止原地耗死。
return jinru_jiting_wusuo("导航任务超时，触发安全急停");
// 这条语句锁存急停并返回零速。
}
// 这个右大括号结束超时守卫分支。
auto zuixin=leida_huancun_.duqu_zuixin();
// 这行代码从环形缓冲获取最新一帧雷达快照。
if(!zuixin.has_value()||!zuixin->youxiao) {
// 第 6 道守卫：没有收到雷达或全帧都是脏点时严禁盲开。
return jinru_jiting_wusuo("无有效激光雷达数据，触发安全急停");
// 这条语句锁存急停并返回零速。
}
// 这个右大括号结束雷达有效性守卫分支。
double yanchi=xianzai_miao-zuixin->shijian_miao;
// 这行代码计算最新雷达距离当前拍的陈旧延迟（秒）。
if(yanchi<0.0||yanchi>leida_guoqishijian) {
// 第 7 道守卫：雷达帧过期（失联超过 1.0 秒）或时间倒流立刻急停。
return jinru_jiting_wusuo("激光雷达数据超时失联，触发安全急停");
// 这条语句锁存急停并返回零速。
}
// 这个右大括号结束雷达新鲜度守卫分支。
if(zuixin->zuijin_zhangai<anquan_jiting_juli) {
// 第 8 道守卫：前方障碍逼近 0.35 米红线立即锁存急停。
return jinru_jiting_wusuo("前方障碍物过近（<0.35m），触发安全急停");
// 这条语句锁存急停并返回零速。
}
// 这个右大括号结束近障急停守卫分支。
double shengyu=std::hypot(dangqian_mubiao_.x-dangqian_x,dangqian_mubiao_.y-dangqian_y);
// 这行代码计算小车当前位置到目标点的直线剩余距离。
if(shengyu<=daoda_rongcha) {
// 第 9 道守卫：进入到达容差圈后平稳刹车并结算完成回到 IDLE。
fabu_sudu_wusuo(0.0,0.0);
// 这行代码到站刹车清零速度。
wancheng_cishu_++;
// 这行代码累加到站成功计数。
zhuangtai_=DaohangZhuangtai::IDLE;
// 这行代码退回空闲待命态。
shuchu.zhuangtai=zhuangtai_;
// 这行代码记录新状态。
shuchu.shuoming="安全到达目标点，已停车回到 IDLE";
// 这行代码写入成功说明。
return shuchu;
// 这条语句返回零速到站结果。
}
// 这个右大括号结束到站结算分支。
double xian_sudu=shengyu*0.5;
// 这行代码按剩余距离做简单比例减速。
if(xian_sudu>zuida_xunhang) {
// 这行代码把最高巡航线速度限幅在 0.50 m/s 以内。
xian_sudu=zuida_xunhang;
// 这行代码执行上限钳制。
}
// 这个右大括号结束速度上限分支。
if(xian_sudu<0.10) {
// 这行代码给靠近目标前的低速蠕行设置下限 0.10 m/s。
xian_sudu=0.10;
// 这行代码执行下限钳制。
}
// 这个右大括号结束速度下限分支。
fabu_sudu_wusuo(xian_sudu,0.0);
// 这行代码向底盘生命周期发布者发送安全巡航速度。
shuchu.zhuangtai=zhuangtai_;
// 这行代码填入保持中的 NAVIGATING 状态。
shuchu.xian_sudu=xian_sudu;
// 这行代码输出本拍巡航线速度。
shuchu.shuoming="雷达健康且无近障，安全巡航推进";
// 这行代码写入正常运行说明。
return shuchu;
// 这条语句返回巡航决策输出。
}
// 这个右大括号结束 zhixing_yigepai 方法定义。

bool liangzu_yigeli() const {
// 这个只读自检方法确认雷达与任务确实分配在两个不同的回调组指针上。
return leida_zu_!=nullptr&&renwu_zu_!=nullptr&&leida_zu_!=renwu_zu_;
// 这条语句在两组非空且地址不同时返回 true。
}
// 这个右大括号结束 liangzu_yigeli 方法定义。

DaohangZhuangtai dangqian_zhuangtai() const {
// 这个只读方法线程安全地返回当前导航状态机枚举。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁读取一致状态。
return zhuangtai_;
// 这条语句返回状态枚举。
}
// 这个右大括号结束 dangqian_zhuangtai 方法定义。

int chakan_qiangzhan() const {
// 这个只读方法返回累计抢占接管次数。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁读取统计。
return qiangzhan_cishu_;
// 这条语句返回抢占次数。
}
// 这个右大括号结束 chakan_qiangzhan 方法定义。

int chakan_jiting() const {
// 这个只读方法返回累计急停与取消刹车次数。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁读取统计。
return jiting_cishu_;
// 这条语句返回急停次数。
}
// 这个右大括号结束 chakan_jiting 方法定义。

int chakan_wancheng() const {
// 这个只读方法返回累计安全到站次数。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁读取统计。
return wancheng_cishu_;
// 这条语句返回完成次数。
}
// 这个右大括号结束 chakan_wancheng 方法定义。

double chakan_zuihou_sudu() const {
// 这个只读方法返回最近一次实际下发的速度指令线速度。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁读取最后速度记录。
return zuihou_xian_sudu_;
// 这条语句返回最后线速度。
}
// 这个右大括号结束 chakan_zuihou_sudu 方法定义。

std::size_t chakan_diuzhen() const {
// 这个只读方法返回雷达环形缓冲累计覆写丢帧数。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁读取丢帧计数。
return leida_huancun_.diuzhen_shu();
// 这条语句返回丢帧总数。
}
// 这个右大括号结束 chakan_diuzhen 方法定义。

private:
// 这个访问说明符隐藏内部无锁辅助方法与状态成员。
void fabu_sudu_wusuo(double xian,double jiao) {
// 这个内部方法假设调用方已持锁，负责更新速度记录并向激活发布者发消息。
zuihou_xian_sudu_=xian;
// 这行代码记录最近一次目标线速度。
if(sudu_fabuzhe_&&sudu_fabuzhe_->is_activated()) {
// 这行仅在生命周期发布者处于 Active 时真正发话题。
geometry_msgs::msg::Twist cmd;
// 这个速度消息对象承载目标速度。
cmd.linear.x=xian;
// 这行代码写入线速度。
cmd.angular.z=jiao;
// 这行代码写入角速度。
sudu_fabuzhe_->publish(cmd);
// 这行代码发布速度指令。
}
// 这个右大括号结束发布分支。
}
// 这个右大括号结束 fabu_sudu_wusuo 函数定义。

void anquan_shache_wusuo() {
// 这个内部方法在锁内执行刹车清零并关闭发布者闸门。
fabu_sudu_wusuo(0.0,0.0);
// 这行代码发出一帧零速指令。
if(sudu_fabuzhe_&&sudu_fabuzhe_->is_activated()) {
// 这行只在发布者亮着时才计入一次刹车并关闸。
jiting_cishu_++;
// 这行代码累加急停/刹车次数。
sudu_fabuzhe_->on_deactivate();
// 这行代码关闭生命周期发布者闸门。
}
// 这个右大括号结束关闸分支。
}
// 这个右大括号结束 anquan_shache_wusuo 函数定义。

KongzhiShuchu jinru_jiting_wusuo(const char* yuanyin) {
// 这个内部方法统一把状态锁存为 ESTOP、发布零速并返回说明。
fabu_sudu_wusuo(0.0,0.0);
// 这行代码强制输出零速停车。
jiting_cishu_++;
// 这行代码累加急停次数。
zhuangtai_=DaohangZhuangtai::ESTOP;
// 这行代码锁存急停状态等待人工体检复位。
KongzhiShuchu shuchu;
// 这个输出对象默认零速。
shuchu.zhuangtai=zhuangtai_;
// 这行代码填写 ESTOP 状态。
shuchu.shuoming=yuanyin;
// 这行代码填写急停触发原因。
return shuchu;
// 这条语句返回急停输出。
}
// 这个右大括号结束 jinru_jiting_wusuo 函数定义。

mutable std::mutex suo_;
// 这个互斥锁串行保护综合节点内的缓冲、目标和状态机。
rclcpp::CallbackGroup::SharedPtr leida_zu_;
// 这个回调组隔离高频激光雷达输入。
rclcpp::CallbackGroup::SharedPtr renwu_zu_;
// 这个回调组隔离导航任务接管与控制节拍。
rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr sudu_fabuzhe_;
// 这个生命周期发布者在未激活态物理封锁速度输出。
JianyiHuanxingHuanchong leida_huancun_;
// 这个固定容量缓冲保存零拷贝提取的雷达快照。
bool yipeizhi_=false;
// 这个标记指示节点是否已完成 Configure。
bool yijihuo_=false;
// 这个标记指示节点是否处于 Active 运行态。
DaohangZhuangtai zhuangtai_=DaohangZhuangtai::IDLE;
// 这个字段记录内部导航状态机当前状态。
MubiaoShuju dangqian_mubiao_;
// 这个结构体保存当前正在跟踪的导航目标。
double kaishi_miao_=0.0;
// 这个字段保存当前目标的起跑时刻（秒）。
double zuihou_xian_sudu_=0.0;
// 这个字段保存最近一次下发的线速度便于审计测试。
int qiangzhan_cishu_=0;
// 这个计数器累计新单顶掉旧单的抢占次数。
int jiting_cishu_=0;
// 这个计数器累计触发安全刹车/急停的次数。
int wancheng_cishu_=0;
// 这个计数器累计成功到站的次数。
};
// 这个右大括号结束 MiniNav2Jiedian 类定义。

int main(int a,char* b[]) {
// 这个主函数是 Day 30 迷你 Nav2 闭环参考实现的独立演示入口。
rclcpp::init(a,b);
// 这行代码初始化 ROS 2 运行环境。

auto jiedian=std::make_shared<MiniNav2Jiedian>(
// 这行代码创建迷你 Nav2 综合节点实例。
"mini_nav2_day30_node"
// 这个参数指定节点名称。
);
// 这行结束节点创建调用。

(void)jiedian->configure();
// 这行代码触发配置迁移进入 Inactive。
(void)jiedian->activate();
// 这行代码触发激活迁移进入 Active。

auto zhen=std::make_unique<sensor_msgs::msg::LaserScan>();
// 这行代码创建一帧模拟激光扫描数据。
zhen->range_min=0.12f;
// 这行代码设置最小有效量程。
zhen->range_max=12.0f;
// 这行代码设置最大有效量程。
zhen->ranges.assign(360,2.0f);
// 这行代码填充 360 个安全空旷距离点（2.0 米）。
(void)jiedian->weiru_leida(std::move(zhen),1.0);
// 这行代码以零拷贝移动语义喂入雷达帧。

std::string yuanyin;
// 这个字符串接收接单校验反馈。
MubiaoShuju mubiao;
// 这个目标结构体指定前往 (1.0, 0.0)。
mubiao.x=1.0;
// 这行代码设置目标横坐标。
mubiao.y=0.0;
// 这行代码设置目标纵坐标。
mubiao.chaoshi_miao=20.0;
// 这行代码设置超时秒数。
(void)jiedian->shouli_mubiao(mubiao,1.0,yuanyin);
// 这行代码受理合法目标进入 NAVIGATING。

auto out=jiedian->zhixing_yigepai(1.2,0.0,0.0);
// 这行代码执行一拍控制决策。
std::cout<<"状态="<<daohang_zhuangtai_ming(out.zhuangtai)<<"，速度="<<out.xian_sudu<<"，理由="<<out.shuoming<<std::endl;
// 这行代码打印当前控制输出。

(void)jiedian->deactivate();
// 这行代码停用节点并自动刹车。
(void)jiedian->cleanup();
// 这行代码彻底清理资源。
(void)jiedian->shutdown();
// 这行代码安全终结节点。

rclcpp::shutdown();
// 这行代码关闭 ROS 2 上下文。

return 0;
// 这条语句以退出码 0 结束主函数。
}
// 这个右大括号结束 main 主函数定义。
```

---

## 6. 留空手敲版（盖住参考答案，手填 6 处核心空位）

```cpp
// 空①：分别为雷达和任务创建隔离的互斥回调组
leida_zu_=this->create_callback_group(rclcpp::CallbackGroupType::______(1)______);
renwu_zu_=this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

// 空②：只有节点处于 Active 激活态才允许受理目标
if(!______(2)______) {
yuanyin="节点未激活";
return false;
}

// 空③：雷达失联超过红线立即锁存急停
if(yanchi<0.0||yanchi>______(3)______) {
return jinru_jiting_wusuo("激光雷达数据超时失联");
}

// 空④：最近障碍小于安全距离立刻急停
if(zuixin->zuijin_zhangai<______(4)______) {
return jinru_jiting_wusuo("前方障碍物过近");
}

// 空⑤：急停复位前必须检查雷达仍新鲜且前方空旷
if(zhuangtai_!=DaohangZhuangtai::______(5)______||!yijihuo_) {
return false;
}

// 空⑥：以移动语义零拷贝喂入激光帧
(void)jiedian->weiru_leida(std::______(6)______(zhen),1.0);
```

<details>
<summary>点击展开填空答案对照</summary>

1. `MutuallyExclusive`
2. `yijihuo_`
3. `leida_guoqishijian`
4. `anquan_jiting_juli`
5. `ESTOP`
6. `move`

</details>

---

## 7. 30 秒秋招模拟面试追问

**追问 1：让你从零设计一个“迷你 Nav2 导航节点”，你会在架构上守住哪 4 条底线？**
- **30 秒答法**：① 用 `LifecycleNode` 拆开配置与激活，未激活绝不接单也不发速度；② 用抢占式 Action 状态机管单活任务，支持取消与新单抢占先刹车再切换；③ 用 `MultiThreadedExecutor` 配隔离回调组，绝不让慢速规划堵死高频雷达和取消回调；④ 用有界零拷贝 `RingBuffer` 接雷达，并给超时、传感器失联和近障统一上锁存 `ESTOP`。

**追问 2：为什么触发 `ESTOP` 后不能“障碍一挪开就自动继续开车”？**
- **30 秒答法**：因为真实机器人环境中障碍物可能只是被传感器偶发遮挡或漏检，自动恢复极易在边界反复抽搐甚至撞人。工程上必须对 `ESTOP` 做**锁存保护**，持续输出零速，直到上层或人工显式调用 `fuwei_jiting()` 且实时体检确认雷达新鲜无近障才允许回到 `IDLE` 重新发单。

**追问 3：你写的 `zhixing_yigepai` 里为什么把“雷达新鲜度”排在“障碍距离”和“到站判定”前面？**
- **30 秒答法**：盲开比停下更危险！如果雷达已经断联或全帧是 `NaN`，拿过期甚至无效的距离去算障碍或推进到站完全不可信。所以必须先确认感知健康（时间新鲜且点数有效），再判障碍红线，最后才允许推进或结算到达。

**追问 4：这套迷你 Nav2 节点如果要接进真机或 Gazebo，还需要补哪几步？**
- **30 秒答法**：① 把 `weiru_leida` 挂到 `leida_zu_` 下的 `/scan` 订阅回调，把 `zhixing_yigepai` 挂到 `renwu_zu_` 下的 20Hz 定时器；② 在 `renwu_zu_` 上创建 Day 27 的 `rclcpp_action::Server<NavigateToPose>` 对接 `shouli_mubiao` 和 `qingqiu_quxiao`；③ 接入 TF2（Day 25）实时提供 `map -> base_link` 位姿；④ 补上路径规划器（A*/Smac）与局部跟踪控制器（DWB/MPPI）计算角速度与避障轨迹。
