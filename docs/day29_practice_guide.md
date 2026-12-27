# ROS2 Day 29 挖空练习指南：高频传感器数据流的现代 C++17 实践与零拷贝环形缓冲

> 导航：[Day 26](day26_practice_guide.md) · [Day 27](day27_practice_guide.md) · [Day 28](day28_practice_guide.md) · **Day 29** · [Day 30](day30_practice_guide.md) · [总手册与架构图](day26_30_handbook_and_faq.md) · [离线复习台](day26_30_study_hub.html)  
> 配套骨架文件：`src/jazzy_cpp_smoke/src/ringbuffer_day29_template.cpp`  
> 参考基线：Day 1–25 全部文件保持原样，本阶段不改动现有 `CMakeLists.txt`。

---

## 1. 练习目标与大白话比喻（“传送带上的快递箱”）

激光雷达 20Hz～40Hz、相机 30fps 狂吐数据。如果每次转交都在内存里把整张图像或整圈点云“复印”一遍，CPU 和内存带宽很快就被吃光。  
Day 29 用现代 C++17 三件套打造**零拷贝快递传送带**：

| 概念 | 快递传送带大白话比喻 | 工程价值 |
| :--- | :--- | :--- |
| `std::unique_ptr<LaserScan>` | **全仓库唯一取件单** | 同一时刻只有一个拥有者，离开作用域自动销毁释放内存，零泄漏。 |
| `std::move` 移动语义 | **把箱子所有权直接递给下一个人** | 只挪动一个 8 字节指针，**不复印**里面几千个浮点距离点！原指针自动置空防误用。 |
| `RingBuffer<T>` 环形缓冲 | **固定 6 个格子的圆盘传送带** | 内存启动时一次性预分配好，满盘时新货自动顶掉最老的货，防止无限涨内存 OOM。 |
| `duchu_zuixin_qingkong()` | **跳过积压旧包裹，直接拆最新鲜那一单** | 控制闭环最怕吃到半秒前的陈旧雷达数据，丢弃旧帧比滞后撞墙安全得多。 |
| `std::shared_ptr<const T>` | **多部门共看的只读传阅件** | 需要“规划 + 避障 + 建图”同时读同一帧点云时，用引用计数安全共享零拷贝。 |

---

## 2. 环形缓冲区指针运转图（Mermaid）

```mermaid
flowchart LR
    subgraph RB["RingBuffer (容量=4, 固定连续内存)"]
        S0["槽位 0 (tou_ 最老帧)"]
        S1["槽位 1"]
        S2["槽位 2"]
        S3["槽位 3 (wei_ 下一写入)"]
    end
    PUB["雷达生产线程 (std::make_unique)"] -->|"xieru_yidong(std::move(ptr))"| S3
    S0 -->|"duchu_zuilao() 零拷贝移出"| CON["控制消费线程"]
    S3 -.->|"满队覆写: tou_ 前移, diuzhen_shu_++"| S0
```

---

## 3. 六处 TODO 分步提示卡与验收标准

### TODO(Day29) #1：`xieru_yidong` 满队覆写与移动入队
- **提示**：先 `std::lock_guard<std::mutex>` 加锁；若 `dangqian_shu_==rongliang_` 则 `tou_=(tou_+1)%rongliang_`、`diuzhen_shu_++`、`fugai=true`；否则 `dangqian_shu_++`；用 `huancun_[wei_]=std::move(xin_yuansu)` 放入新帧并推进 `wei_`。
- **验收**：容量为 4 连写 6 帧后，`dangqian_shuliang()==4`、`diuzhen_zongshu()==2`，且源 `unique_ptr` 被移走后等于 `nullptr`。

### TODO(Day29) #2：`duchu_zuilao` FIFO 零拷贝出队
- **提示**：空队返回 `std::nullopt`；非空时 `T jieguo=std::move(huancun_[tou_])`，推进 `tou_`、减 `dangqian_shu_`，返回 `std::optional<T>(std::move(jieguo))`。
- **验收**：取出后堆地址与入队前完全一致（零拷贝实证！），按先进先出顺序读出。

### TODO(Day29) #3：`duchu_zuixin_qingkong` 取最新帧清旧积压
- **提示**：计算最新槽位 `(wei_+rongliang_-1)%rongliang_` 并移动取出；被跳过的 `dangqian_shu_-1` 帧计入 `diuzhen_shu_`；清空全部其余槽位并复位 `tou_=wei_=dangqian_shu_=0`。
- **验收**：队列里有 4 帧时一次调用拿到第 4 帧、队列归零、丢帧计数加 `3`。

### TODO(Day29) #4：`fenxi_leida_zhen` 脏点过滤与最近障碍提取
- **提示**：判空指针；遍历 `ranges`，仅接受 `std::isfinite(d) && d>=range_min && d<=range_max` 的合法点，求最小距离；全无效点时 `youxiao_dianshu=0`、`zuijin_juli=0.0f`。
- **验收**：混合 `NaN`/`Inf`/`-Inf`/`0.01`/`99.9` 和合法点时准确算出唯一最小合法距离。

### TODO(Day29) #5：验证零拷贝与满队覆写统计
- **提示**：记录写入前 `raw_ptr=zhen.get()`，执行 `huancun.xieru_yidong(std::move(zhen))` 后确认 `zhen==nullptr`；取出后对比指针地址与 `raw_ptr` 完全相等。
- **验收**：零字节复制证明通过，原指针安全置空防悬垂。

### TODO(Day29) #6：多线程生产-消费并发压力校验
- **提示**：启动生产者线程高速写入 `unique_ptr` 帧，消费者线程并发读取并调用 `fenxi_leida_zhen`，结束时断言“已消费 + 队列剩余 + 丢帧总计 == 总写入”。
- **验收**：多线程高并发下满足帧数守恒定律、零崩溃、零泄漏。

---

## 4. 常见编译 / 运行报错排查表

| 报错 / 现象 | 常见原因 | 解决动作 |
| :--- | :--- | :--- |
| `use of deleted function unique_ptr(const unique_ptr&)` | 试图按值拷贝 `unique_ptr` 入队 | 必须显式写 `std::move(zhen)` 转移所有权。 |
| 移动后又继续解引用原 `zhen->ranges` 导致段错误 | `std::move` 后源 `unique_ptr` 已变为空指针 | 移交所有权后严禁再读原变量，或用 `const ScanPtr&` 先读完再移动。 |
| 模板容量传 `0` 触发 `Floating point exception`（除零） | `% rongliang_` 取模遇到除数 0 | 在构造函数里把 `rongliang==0?1:rongliang` 兜底钳制为 1。 |
| `const` 成员函数里 `std::lock_guard` 编译报错 | `suo_` 没加 `mutable` 修饰 | 把成员锁声明为 `mutable std::mutex suo_;`。 |
| 队尾下标回绕计算 `(wei_-1)%rongliang_` 溢出 | `std::size_t` 是无符号数，`0-1` 变超大数 | 必须写成 `(wei_+rongliang_-1)%rongliang_`。 |

---

## 5. 完整参考实现（逐行下方中文注释，已通过 ROS 2 Jazzy 实测）

```cpp
#include <iostream>
// 这行预处理器命令引入标准输入输出库，用于打印缓冲统计和零拷贝校验结果。
#include <vector>
// 这行预处理器命令引入动态数组容器，作为环形缓冲区的底层预分配内存。
#include <memory>
// 这行预处理器命令引入智能指针库，提供 unique_ptr 和 shared_ptr。
#include <mutex>
// 这行预处理器命令引入互斥锁库，确保多线程生产消费安全无竞争。
#include <optional>
// 这行预处理器命令引入 C++17 可选值类型，优雅表达“队列为空无数据”。
#include <cstddef>
// 这行预处理器命令引入 std::size_t 尺寸下标类型。
#include <cstdint>
// 这行预处理器命令引入定宽整数类型库，用于时间戳与序号。
#include <cmath>
// 这行预处理器命令引入数学库，用于 std::isfinite 过滤激光脏点。
#include <utility>
// 这行预处理器命令引入 std::move 移动语义工具函数。
#include <chrono>
// 这行预处理器命令引入时间库，用于配合性能与时间戳演示。
#include <rclcpp/rclcpp.hpp>
// 这行预处理器命令引入 ROS 2 C++ 核心库。
#include <sensor_msgs/msg/laser_scan.hpp>
// 这行预处理器命令引入激光雷达扫描消息定义。

using ScanPtr=std::unique_ptr<sensor_msgs::msg::LaserScan>;
// 这条别名声明把独占激光帧智能指针缩短为 ScanPtr。

using ConstScanSharedPtr=std::shared_ptr<const sensor_msgs::msg::LaserScan>;
// 这条别名声明把只读共享激光帧智能指针缩短为 ConstScanSharedPtr，适合多订阅方广播。

struct LeidaZhaiyao {
// 这个结构体保存单帧激光雷达经轻量体检后的汇总指标。
std::size_t youxiao_dianshu=0;
// 这个字段记录本帧落在有效量程内的合法点数。
float zuijin_juli=0.0f;
// 这个字段记录本帧最近的合法障碍物距离（米）。
int64_t xuhao=0;
// 这个字段记录本帧在流水线中的顺序编号。
};
// 这个右大括号结束 LeidaZhaiyao 结构体定义。

template <typename T>
// 这行模板声明让环形缓冲器通用于独占指针、共享指针及普通轻量结构体。
class RingBuffer {
// 这个模板类实现线程安全、固定容量、支持移动语义与覆写淘汰的环形缓冲区。
public:
// 这个访问说明符公开构造、写入、读取、清空和统计查询方法。
explicit RingBuffer(std::size_t rongliang)
// 这个显式构造函数接收环形缓冲槽位数量。
: rongliang_(rongliang==0?1:rongliang),
// 这行代码把零容量非法输入安全钳制为 1，避免后续取模除零崩溃。
  huancun_(rongliang==0?1:rongliang) {
// 这行代码一次性预分配连续槽位数组，减少运行期频繁堆分配。
}
// 这个右大括号结束 RingBuffer 构造函数定义。

bool xieru_yidong(T&& xin_yuansu) {
// 这个成员函数移动接管右值帧写入队列，满队时覆写最老帧并返回 true。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁保护读写索引、存储槽和计数。
bool fugai=false;
// 这个局部变量标记本次写入是否触发了满队覆写淘汰。
if(dangqian_shu_==rongliang_) {
// 这行判断是否已经塞满整个圆盘缓冲。
tou_=(tou_+1)%rongliang_;
// 这行代码把队头读指针前移一格，主动淘汰最老的一帧。
diuzhen_shu_++;
// 这行代码把累计丢帧总数加 1。
fugai=true;
// 这行代码记录本次写入发生了覆写。
} else {
// 这个 else 分支处理队列尚有空槽位的常规情况。
dangqian_shu_++;
// 这行代码把当前有效帧数量加 1。
}
// 这个右大括号结束满队判别分支。
huancun_[wei_]=std::move(xin_yuansu);
// 这行代码通过移动赋值零拷贝接管新帧，源对象被自动移空。
wei_=(wei_+1)%rongliang_;
// 这行代码把队尾写指针环形推进一格。
return fugai;
// 这条语句告诉调用方本次是否发生了最老帧淘汰。
}
// 这个右大括号结束 xieru_yidong 函数定义。

std::optional<T> duchu_zuilao() {
// 这个成员函数按先进先出顺序零拷贝移出最老的一帧。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁确保多线程消费不与写入冲突。
if(dangqian_shu_==0) {
// 这行检查队列是否为空。
return std::nullopt;
// 这条语句返回空可选值提示暂无新帧。
}
// 这个右大括号结束空队检查分支。
T jieguo=std::move(huancun_[tou_]);
// 这行代码通过移动语义取出队头元素，不拷贝底层数据数组。
huancun_[tou_]=T{};
// 这行代码顺手把已移出的槽位恢复默认空状态，彻底释放残余引用。
tou_=(tou_+1)%rongliang_;
// 这行代码把队头读指针环形推进一格。
dangqian_shu_--;
// 这行代码把有效帧数量减 1。
return std::optional<T>(std::move(jieguo));
// 这条语句继续以移动语义把结果交还给调用者。
}
// 这个右大括号结束 duchu_zuilao 函数定义。

std::optional<T> duchu_zuixin_qingkong() {
// 这个成员函数跳过所有积压旧帧，零拷贝取走最新鲜的一帧并清零队列。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁确保读最新与清旧帧的原子性。
if(dangqian_shu_==0) {
// 这行检查队列是否为空。
return std::nullopt;
// 这条语句返回空可选值。
}
// 这个右大括号结束空队检查分支。
std::size_t zuixin_xiaobiao=(wei_+rongliang_-1)%rongliang_;
// 这行代码用加 rongliang_ 再减 1 的安全写法防无符号整数下溢。
T jieguo=std::move(huancun_[zuixin_xiaobiao]);
// 这行代码移动取出最新写入的那一帧。
if(dangqian_shu_>1) {
// 这行判断是否还有被跳过的陈旧积压帧。
diuzhen_shu_+=(dangqian_shu_-1);
// 这行代码把跳过的旧帧数量如实累加进丢帧账本。
}
// 这个右大括号结束跳帧计数分支。
for(std::size_t i=0;i<rongliang_;i++) {
// 这个循环清空全部槽位，立刻释放过期智能指针内存。
huancun_[i]=T{};
// 这行代码复位第 i 个槽位。
}
// 这个右大括号结束清空循环。
tou_=0;
// 这行代码把读指针归零。
wei_=0;
// 这行代码把写指针归零。
dangqian_shu_=0;
// 这行代码把有效帧数清零。
return std::optional<T>(std::move(jieguo));
// 这条语句零拷贝返回最新帧。
}
// 这个右大括号结束 duchu_zuixin_qingkong 函数定义。

void qingkong() {
// 这个成员函数重置读写索引并释放所有缓存帧（保留历史 diuzhen_shu_）。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁保证重置期间线程安全。
tou_=0;
// 这行代码把队头指针归零。
wei_=0;
// 这行代码把队尾指针归零。
dangqian_shu_=0;
// 这行代码把有效帧数清零。
for(std::size_t i=0;i<rongliang_;i++) {
// 这个循环释放每一个槽位持有的对象资源。
huancun_[i]=T{};
// 这行代码把第 i 个槽位恢复默认空状态。
}
// 这个右大括号结束槽位清理循环。
}
// 这个右大括号结束 qingkong 函数定义。

std::size_t dangqian_shuliang() const {
// 这个只读查询方法返回当前队列内积压的有效帧数。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁读取一致快照。
return dangqian_shu_;
// 这条语句返回当前有效帧数。
}
// 这个右大括号结束 dangqian_shuliang 方法定义。

std::size_t zong_rongliang() const {
// 这个只读查询方法返回固定容量。
return rongliang_;
// 这条语句直接返回不变容量值。
}
// 这个右大括号结束 zong_rongliang 方法定义。

std::size_t diuzhen_zongshu() const {
// 这个只读查询方法返回累计因满队覆写或跳帧而丢弃的总帧数。
std::lock_guard<std::mutex> suobing(suo_);
// 这行代码加锁读取一致丢帧数。
return diuzhen_shu_;
// 这条语句返回累计丢帧数。
}
// 这个右大括号结束 diuzhen_zongshu 方法定义。

private:
// 这个访问说明符封装缓冲区同步锁、槽位数组和内部统计。
mutable std::mutex suo_;
// 这个可修改互斥锁允许 const 查询方法也能安全加锁。
std::size_t rongliang_=1;
// 这个字段保存固定缓冲容量（至少为 1）。
std::vector<T> huancun_;
// 这个向量容器提供连续预分配的底层环形槽位。
std::size_t tou_=0;
// 这个下标指向最老有效帧。
std::size_t wei_=0;
// 这个下标指向下一个写入槽位。
std::size_t dangqian_shu_=0;
// 这个字段记录当前有效元素总数。
std::size_t diuzhen_shu_=0;
// 这个字段记录历史累计丢帧总数。
};
// 这个右大括号结束 RingBuffer 模板类定义。

ScanPtr zhizao_leida_zhen(std::size_t dianshu,float moren_juli,int64_t shijian_ms) {
// 这个工厂函数分配独占激光帧并以移动语义返回，模拟传感器零拷贝生产端。
ScanPtr zhen=std::make_unique<sensor_msgs::msg::LaserScan>();
// 这行代码使用 make_unique 创建激光扫描帧对象。
zhen->header.frame_id="laser_link";
// 这行代码标注坐标连杆为本仓库小车的 laser_link。
int64_t anquan_ms=shijian_ms<0?0:shijian_ms;
// 这行代码把负数时间戳钳制为零，避免无符号纳秒溢出。
zhen->header.stamp.sec=(int32_t)(anquan_ms/1000);
// 这行代码拆分整秒填入消息头。
zhen->header.stamp.nanosec=(uint32_t)((anquan_ms%1000)*1000000);
// 这行代码拆分纳秒填入消息头。
zhen->range_min=0.12f;
// 这行代码设置雷达最近有效量程为 0.12 米。
zhen->range_max=12.0f;
// 这行代码设置雷达最远有效量程为 12.0 米。
zhen->ranges.assign(dianshu,moren_juli);
// 这行代码按指定点数填充初始扫描距离。
return zhen;
// 这条语句通过移动返回独占指针，零数组拷贝。
}
// 这个右大括号结束 zhizao_leida_zhen 函数定义。

ConstScanSharedPtr zhuanyi_weishared(ScanPtr&& duzhan_zhen) {
// 这个零拷贝桥接函数把独占 unique_ptr 原地升格为只读 shared_ptr 供多模块共享。
if(!duzhan_zhen) {
// 这行防御传入空独占指针。
return nullptr;
// 这条语句返回空共享指针。
}
// 这个右大括号结束空指针检查分支。
return ConstScanSharedPtr(std::move(duzhan_zhen));
// 这条语句直接转移底层堆对象所有权给只读 shared_ptr，不发生点云拷贝。
}
// 这个右大括号结束 zhuanyi_weishared 函数定义。

LeidaZhaiyao fenxi_leida_zhen(const ScanPtr& zhen,int64_t xuhao) {
// 这个分析函数以只读引用扫描激光帧，过滤脏点并提取最近合法障碍物距离。
LeidaZhaiyao zhaiyao;
// 这个摘要对象存放本帧扫描结果。
zhaiyao.xuhao=xuhao;
// 这行代码记录流水线序号。
if(!zhen) {
// 这行拦截空指针防止崩溃。
return zhaiyao;
// 这条语句返回空摘要。
}
// 这个右大括号结束判空分支。
bool you_zuidazhi=false;
// 这个局部标记指示是否至少发现了一个有效激光采样点。
float zuixiao=0.0f;
// 这个变量记录目前发现的最小合法距离。
for(std::size_t i=0;i<zhen->ranges.size();i++) {
// 这个循环遍历激光帧里的全部距离采样点。
float juli=zhen->ranges[i];
// 这行代码取出第 i 个激光点距离。
if(!std::isfinite(juli)) {
// 这行过滤 NaN、+Inf 和 -Inf 异常采样点。
continue;
// 这条语句跳过异常点继续看下一个。
}
// 这个右大括号结束非有限值过滤分支。
if(juli<zhen->range_min||juli>zhen->range_max) {
// 这行过滤小于盲区或超出最大量程的无效测距点。
continue;
// 这条语句跳过越界点。
}
// 这个右大括号结束量程过滤分支。
zhaiyao.youxiao_dianshu++;
// 这行代码把有效点数加 1。
if(!you_zuidazhi||juli<zuixiao) {
// 这行在首个有效点或遇到更近障碍时刷新最小值。
zuixiao=juli;
// 这行代码更新最小距离。
you_zuidazhi=true;
// 这行代码标记已存在有效最小值。
}
// 这个右大括号结束最小值更新分支。
}
// 这个右大括号结束激光点遍历循环。
zhaiyao.zuijin_juli=you_zuidazhi?zuixiao:0.0f;
// 这行代码在全帧无效时把最近距离安全归零。
return zhaiyao;
// 这条语句返回本帧体检摘要。
}
// 这个右大括号结束 fenxi_leida_zhen 函数定义。

int main(int a,char* b[]) {
// 这个主函数是 Day 29 零拷贝环形缓冲参考实现的独立演示入口。
rclcpp::init(a,b);
// 这行代码初始化 ROS 2 运行环境。

RingBuffer<ScanPtr> huancun(4);
// 这行代码创建容量为 4 帧的独占雷达指针环形缓冲区。
for(int i=1;i<=6;i++) {
// 这个循环连续制造 6 帧数据测试满队覆写淘汰。
ScanPtr zhen=zhizao_leida_zhen(360,1.0f+(float)i*0.1f,i*100);
// 这行代码制造第 i 帧激光数据。
(void)huancun.xieru_yidong(std::move(zhen));
// 这行代码以移动语义零拷贝入队。
}
// 这个右大括号结束写入测试循环。
std::cout<<"当前积压="<<huancun.dangqian_shuliang()<<"，累计丢帧="<<huancun.diuzhen_zongshu()<<std::endl;
// 这行代码打印积压与丢帧统计（预期为 4 和 2）。

auto zuixin=huancun.duchu_zuixin_qingkong();
// 这行代码跳过积压旧帧直接取出最新一帧。
if(zuixin.has_value()) {
// 这行确认成功拿到有效帧后再进行分析。
auto zhaiyao=fenxi_leida_zhen(*zuixin,6);
// 这行代码零拷贝分析最新雷达帧。
std::cout<<"最新帧有效点="<<zhaiyao.youxiao_dianshu<<"，最近障碍="<<zhaiyao.zuijin_juli<<" 米"<<std::endl;
// 这行代码输出分析结果。
}
// 这个右大括号结束最新帧输出分支。

rclcpp::shutdown();
// 这行代码关闭 ROS 2 上下文并释放资源。

return 0;
// 这条语句以退出码 0 结束主函数。
}
// 这个右大括号结束 main 主函数定义。
```

---

## 6. 留空手敲版（盖住参考答案，手填 6 处核心空位）

```cpp
// 空①：满队列时淘汰最老帧并推进读指针
if(dangqian_shu_==rongliang_) {
tou_=(tou_+1)%rongliang_;
diuzhen_shu_++;
}
// 空②：用移动语义零拷贝放入槽位
huancun_[wei_]=std::______(1)______(xin_yuansu);

// 空③：空队列返回 C++17 空可选值
if(dangqian_shu_==0) {
return std::______(2)______;
}

// 空④：防无符号下溢计算最新槽位下标
std::size_t zuixin_xiaobiao=(wei_+______(3)______-1)%rongliang_;

// 空⑤：const 查询函数内允许加锁的修饰词
______(4)______ std::mutex suo_;

// 空⑥：过滤 NaN/Inf 激光异常点并安全转移为只读共享指针
if(!std::______(5)______(juli)) { continue; }
return ConstScanSharedPtr(std::______(6)______(duzhan_zhen));
```

<details>
<summary>点击展开填空答案对照</summary>

1. `move`
2. `nullopt`
3. `rongliang_`
4. `mutable`
5. `isfinite`
6. `move`

</details>

---

## 7. 30 秒秋招模拟面试追问

**追问 1：`std::move` 真的把内存“搬家”了吗？为什么说它适合高频雷达/图像？**
- **30 秒答法**：没有搬家，它只是把左值转成右值引用，让接收方调用移动构造函数“偷走”内部的堆内存指针和长度字段（O(1) 常数开销），再把原对象置空。对于含数万像素或数千激光点的 `std::vector`，能把原本 O(N) 的整块拷贝降为 0 字节拷贝。

**追问 2：什么时候用 `std::unique_ptr`，什么时候用 `std::shared_ptr<const T>`？**
- **30 秒答法**：遵循“默认独占、按需共享”。单生产者单消费者流水线优先 `unique_ptr`（零原子引用计数开销、所有权唯一清晰）；只有当一帧点云要同时扇出给规划、避障、录制等多个并行模块只读消费时，才用 `std::move` 原地升格为 `std::shared_ptr<const T>`。

**追问 3：机器人高频数据流为什么更爱“固定容量覆写型 RingBuffer”而不是无限 `std::queue`？**
- **30 秒答法**：如果下游规划线程偶尔卡顿，无限增长的队列会把内存吃爆引发 OOM，而且恢复后消费的都是几秒前的过期数据，反而让小车乱打方向。固定容量 `RingBuffer` 预分配内存零抖动、天然有界防爆内存，并且支持“覆写最老帧 / 取最新帧清旧帧”保证控制实时性。

**追问 4：ROS 2 底层还有哪些零拷贝优化思路？**
- **30 秒答法**：同一进程内开启 `Intra-Process Communication`（用 `unique_ptr` 发布订阅实现进程内指针直传，不走序列化）；跨进程通信下可结合 DDS Loaned Messages（如 CycloneDDS + iceoryx 共享内存池）跳过序列化与 Socket 拷贝。
