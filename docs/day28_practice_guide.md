# ROS2 Day 28 挖空练习指南：MultiThreadedExecutor 与 CallbackGroup 防死锁隔离

> 导航：[Day 26](day26_practice_guide.md) · [Day 27](day27_practice_guide.md) · **Day 28** · [Day 29](day29_practice_guide.md) · [Day 30](day30_practice_guide.md) · [总手册与架构图](day26_30_handbook_and_faq.md) · [离线复习台](day26_30_study_hub.html)  
> 配套骨架文件：`src/jazzy_cpp_smoke/src/executor_day28_template.cpp`  
> 参考基线：Day 1–25 全部文件保持原样，本阶段不改动现有 `CMakeLists.txt`。

---

## 1. 练习目标与大白话比喻（“医院窗口排号”）

很多同学写完 ROS 2 节点一调 `rclcpp::spin(node)` 就以为万事大吉，结果一遇到“回调里等服务返回”或“慢速路径规划拖死 20Hz 雷达回调”直接原地死锁。  
把执行器和回调组想象成**“医院诊室与窗口”**：

| 组合配置 | 医院大白话比喻 | 并发特性与死锁风险 |
| :--- | :--- | :--- |
| `SingleThreadedExecutor` | **整个医院只有 1 个医生** | 任何回调内部同步等另一回调 → **100% 自己等自己死锁**；慢活直接卡死高频雷达。 |
| `MultiThreadedExecutor` + 同一个 `MutuallyExclusive` 组 | **多个医生，但规定同科室一次只能进 1 个病人** | 组内绝对串行免加锁，但组内回调 A 同步等组内回调 B → **依然死锁**！ |
| `MultiThreadedExecutor` + **不同** `MutuallyExclusive` 组 | **高频急诊室与慢速门诊彻底分开** | 急诊室内部串行安全，门诊慢活不卡急诊，两室可同时并跑且不会自我死锁。 |
| `MultiThreadedExecutor` + `Reentrant` 组 | **大厅开放式接诊，同一科室可多人同时进** | 并发度最高、不会因组互斥死锁，但**所有共享容器/非原子变量必须自己加锁**！ |

---

## 2. 并发与隔离决策图（Mermaid）

```mermaid
flowchart TD
    Q1{"执行器是多线程吗?"}
    Q1 -->|"否 SingleThreadedExecutor"| D1["回调内同步等待必死锁 / 高低频互相阻塞"]
    Q1 -->|"是 MultiThreadedExecutor"| Q2{"A 与 B 在同一 MutuallyExclusive 组吗?"}
    Q2 -->|"是"| D2["组内串行: 同步等待必死锁 / 慢活阻塞快活"]
    Q2 -->|"否 (不同组 或 Reentrant)"| Q3{"多个回调会读写同一份非原子数据吗?"}
    Q3 -->|"是"| D3["安全并发: 必须配 std::mutex / std::atomic"]
    Q3 -->|"否"| D4["安全并发: 零锁隔离, 延迟最低"]
```

---

## 3. 六处 TODO 分步提示卡与验收标准

### TODO(Day28) #1：`panduan_shifou_sisuo` 死锁判定表
- **提示**：`if(shi_danxiancheng) return true;`；`if(tongyi_huchizu&&!shiyong_kechongru) return true;`；其余返回 `false`。
- **验收**：覆盖全部 8 种布尔组合真值表 100% 吻合。

### TODO(Day28) #2：`gaopin_leida_huidiao` 高频并发采样
- **提示**：进入回调先 `dangqian_bingfa.fetch_add(1)+1` 调 `gengxin_bingfa_fengzhi()` 更新历史峰值，累加 `gaopin_cishu`，模拟 2ms 轻量处理，退出时 `fetch_sub(1)`。
- **验收**：与慢速回调分属不同组时，高频回调累计次数远大于慢速回调且不会被卡住。

### TODO(Day28) #3：`mansu_guihua_huidiao` 慢速耗时模拟
- **提示**：同样统计瞬时并发峰值，睡眠 30ms 模拟路径规划重活，退出前减回 `dangqian_bingfa`。
- **验收**：放入独立 `MutuallyExclusive` 组后可观测到 `bingfa_zuidazhi>=2`。

### TODO(Day28) #4：创建隔离双 `MutuallyExclusive` 回调组
- **提示**：`jiedian->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)` 建两组，分别传给两个 `create_wall_timer` 的第 3 个参数。
- **验收**：单组下峰值固定为 `1`；双组下多线程执行器实测峰值 `>=2`。

### TODO(Day28) #5：`Reentrant` 组重入与互斥保护
- **提示**：创建 `CallbackGroupType::Reentrant` 组，多个慢速/快节奏定时回调共享同一个 `std::vector<int>` 时务必加 `std::lock_guard<std::mutex>`。
- **验收**：并发重入峰值 `>=2`，且受保护容器元素个数与总执行次数严格相等、零数据竞争。

### TODO(Day28) #6：用 `MultiThreadedExecutor` 托管并短时运行
- **提示**：构造 `rclcpp::executors::MultiThreadedExecutor zhixingqi(rclcpp::ExecutorOptions(),4);`，调用 `zhixingqi.add_node(jiedian)`，在工作线程运行 `zhixingqi.spin()` 并在超时后 `zhixingqi.cancel()` 收工。
- **验收**：不会阻塞主线程或测试进程，能够稳定干净地停机回收。

---

## 4. 常见编译 / 运行报错排查表

| 报错 / 现象 | 常见原因 | 解决动作 |
| :--- | :--- | :--- |
| 明明建了两个回调组，还是串行不并发 | 主程序还是用了 `rclcpp::spin(jiedian)`（默认单线程） | 改为 `rclcpp::executors::MultiThreadedExecutor` 并 `add_node`。 |
| 回调里调 `client->async_send_request` 后 `future.get()` 卡死 | ① 单线程执行器 ② 客户端与当前回调同处默认 `MutuallyExclusive` 组 | 切多线程执行器并把客户端放到独立回调组（或改用异步回调不阻塞 `get()`）。 |
| 改用 `Reentrant` 后偶发段错误崩溃 | 共享 `std::vector`/`std::map` 没加 `std::mutex` | 标量用 `std::atomic`，复合容器用 `std::lock_guard<std::mutex>`。 |
| 节点销毁时报错 `Node has already been added to an executor` | 同一节点重复 `add_node` 到多个执行器 | 确保节点只托管在一个执行器里，或先 `remove_node`。 |
| 高频雷达还是抖动严重 | 执行器线程数太少（例如只开了 2 线程但有 3 个慢活） | 给高频雷达留独立组且保证执行器线程数 `>=` 并发重活数 + 1。 |

---

## 5. 完整参考实现（逐行下方中文注释，已通过 ROS 2 Jazzy 实测）

```cpp
#include <iostream>
// 这行预处理器命令引入标准输入输出库，用于输出并发峰值与隔离实验报告。
#include <vector>
// 这行预处理器命令引入动态数组容器，用于验证 Reentrant 组互斥锁保护效果。
#include <chrono>
// 这行预处理器命令引入时间库，用于定时器周期与耗时模拟。
#include <memory>
// 这行预处理器命令引入智能指针库，用于托管节点和定时器句柄。
#include <atomic>
// 这行预处理器命令引入原子类型库，实现无锁计数和并发峰值刷新。
#include <thread>
// 这行预处理器命令引入线程库，用于后台运行执行器并按时取消。
#include <mutex>
// 这行预处理器命令引入互斥锁库，在 Reentrant 模式下保护共享容器。
#include <string>
// 这行预处理器命令引入字符串库，用于命名节点和实验标签。
#include <rclcpp/rclcpp.hpp>
// 这行预处理器命令引入 ROS 2 C++ 核心库。
#include <rclcpp/executors/multi_threaded_executor.hpp>
// 这行预处理器命令引入 ROS 2 多线程执行器头文件。

struct ZhixingqiZhibiao {
// 这个结构体集中保存回调组隔离与重入实验的线程安全统计指标。
std::atomic<int> gaopin_cishu{0};
// 这个原子计数器记录高频雷达回调完成执行的次数。
std::atomic<int> mansu_cishu{0};
// 这个原子计数器记录慢速规划回调完成执行的次数。
std::atomic<int> dangqian_bingfa{0};
// 这个原子变量实时追踪此刻正在回调体内并发运行的线程数。
std::atomic<int> bingfa_zuidazhi{0};
// 这个原子变量记录整个实验过程中出现过的最高并发线程峰值。
std::mutex rongqi_suo;
// 这个互斥锁专门保护共享容器 shuju_jilu，防止 Reentrant 重入写坏内存。
std::vector<int> shuju_jilu;
// 这个共享动态数组用来检验并发写入后条目总数是否零丢失。
};
// 这个右大括号结束 ZhixingqiZhibiao 结构体定义。

ZhixingqiZhibiao quanju_zhibiao;
// 这个全局指标对象供普通定时器回调函数直接访问。

void chongzhi_zhibiao() {
// 这个辅助函数在每次实验开始前干净清零全部统计计数和共享容器。
quanju_zhibiao.gaopin_cishu.store(0);
// 这行代码把高频回调计数清零。
quanju_zhibiao.mansu_cishu.store(0);
// 这行代码把慢速回调计数清零。
quanju_zhibiao.dangqian_bingfa.store(0);
// 这行代码把瞬时并发计数清零。
quanju_zhibiao.bingfa_zuidazhi.store(0);
// 这行代码把并发峰值清零。
std::lock_guard<std::mutex> suobing(quanju_zhibiao.rongqi_suo);
// 这行代码加锁保护共享数组清空。
quanju_zhibiao.shuju_jilu.clear();
// 这行代码清空历史记录条目。
}
// 这个右大括号结束 chongzhi_zhibiao 函数定义。

void gengxin_bingfa_fengzhi(std::atomic<int>& dangqian,std::atomic<int>& fengzhi) {
// 这个无锁函数用 CAS 循环把瞬时并发数刷新进历史峰值变量。
int zhi=dangqian.load();
// 这行代码读取最新的瞬时并发数。
int jiu_fengzhi=fengzhi.load();
// 这行代码读取目前已记录到的最高峰值。
while(zhi>jiu_fengzhi&&!fengzhi.compare_exchange_weak(jiu_fengzhi,zhi)) {
// 这个 CAS 自旋循环保证多线程同时刷新最大值时不会互相覆盖写小。
}
// 这个右大括号结束 CAS 循环。
}
// 这个右大括号结束 gengxin_bingfa_fengzhi 函数定义。

bool panduan_shifou_sisuo(
// 这个纯判定函数根据执行器与回调组配置给出是否会发生回调同步等待死锁的结论。
bool shi_danxiancheng,
// 这个参数表示执行器是不是单线程 SingleThreadedExecutor。
bool tongyi_huchizu,
// 这个参数表示发起等待的回调与被等待的回调是不是同属一个互斥组。
bool shiyong_kechongru
// 这个参数表示回调组类型是不是 Reentrant 可重入组。
) {
// 这行结束参数列表并开启函数体。
if(shi_danxiancheng) {
// 这行拦截单线程执行器：无论怎么分组，单一线程同步等自己都会 100% 死锁。
return true;
// 这条语句判定必死锁。
}
// 这个右大括号结束单线程判定分支。
if(tongyi_huchizu&&!shiyong_kechongru) {
// 这行拦截“多线程 + 同一个 MutuallyExclusive 组”的经典自我互锁坑。
return true;
// 这条语句判定必死锁。
}
// 这个右大括号结束同互斥组判定分支。
return false;
// 这条语句表示多线程配合不同组或 Reentrant 组时不会因组锁而死锁。
}
// 这个右大括号结束 panduan_shifou_sisuo 函数定义。

void gaopin_leida_huidiao() {
// 这个普通回调函数模拟高频雷达数据处理（短耗时、低延迟）。
int jinru_shi=quanju_zhibiao.dangqian_bingfa.fetch_add(1)+1;
// 这行代码原子递增瞬时并发线程数并拿到进入后的新值。
(void)jinru_shi;
// 这行代码显式消除未使用临时变量警告。
gengxin_bingfa_fengzhi(quanju_zhibiao.dangqian_bingfa,quanju_zhibiao.bingfa_zuidazhi);
// 这行代码尝试刷新并发线程峰值。
std::this_thread::sleep_for(std::chrono::milliseconds(15));
// 这行代码模拟 15 毫秒雷达处理耗时，让并发窗口容易被观测到。
int bianhao=quanju_zhibiao.gaopin_cishu.fetch_add(1)+1;
// 这行代码原子累加高频执行次数并得到唯一编号。
{
// 这个局部块缩小互斥锁持有范围。
std::lock_guard<std::mutex> suobing(quanju_zhibiao.rongqi_suo);
// 这行代码加锁保护共享数组追加写入。
quanju_zhibiao.shuju_jilu.push_back(bianhao);
// 这行代码记录高频处理序号。
}
// 这个右大括号结束局部锁作用域。
quanju_zhibiao.dangqian_bingfa.fetch_sub(1);
// 这行代码在回调离开前原子扣减瞬时并发线程数。
}
// 这个右大括号结束 gaopin_leida_huidiao 函数定义。

void mansu_guihua_huidiao() {
// 这个普通回调函数模拟耗时更长的路径规划或代价地图重算任务。
quanju_zhibiao.dangqian_bingfa.fetch_add(1);
// 这行代码原子递增瞬时并发线程数。
gengxin_bingfa_fengzhi(quanju_zhibiao.dangqian_bingfa,quanju_zhibiao.bingfa_zuidazhi);
// 这行代码尝试刷新并发线程峰值。
std::this_thread::sleep_for(std::chrono::milliseconds(35));
// 这行代码模拟 35 毫秒慢速规划重活，用于验证隔离效果。
int bianhao=quanju_zhibiao.mansu_cishu.fetch_add(1)+1;
// 这行代码原子累加慢速执行次数。
{
// 这个局部块缩小互斥锁持有范围。
std::lock_guard<std::mutex> suobing(quanju_zhibiao.rongqi_suo);
// 这行代码加锁安全写入共享容器。
quanju_zhibiao.shuju_jilu.push_back(-bianhao);
// 这行代码用负编号区分慢速任务写入的记录。
}
// 这个右大括号结束局部锁作用域。
quanju_zhibiao.dangqian_bingfa.fetch_sub(1);
// 这行代码在退出时原子扣减瞬时并发线程数。
}
// 这个右大括号结束 mansu_guihua_huidiao 函数定义。

void yunxing_geli_shiyan(bool fenkai_huchizu,bool shiyong_kechongru,int chixu_ms) {
// 这个实验驱动函数用真实 ROS 2 Jazzy MultiThreadedExecutor 对比三种回调组模式。
chongzhi_zhibiao();
// 这行代码先把上一轮实验的统计计数清零。
auto jiedian=rclcpp::Node::make_shared(
// 这行代码创建临时实验节点。
"executor_day28_exp_node"
// 这个参数指定节点名称。
);
// 这行结束节点创建调用。
rclcpp::CallbackGroupType zuleixing=shiyong_kechongru
// 这行代码决定实验使用的是 Reentrant 还是 MutuallyExclusive 回调组。
?rclcpp::CallbackGroupType::Reentrant
// 这个分支选择可重入组，允许同组多回调甚至同回调自己并发执行。
:rclcpp::CallbackGroupType::MutuallyExclusive;
// 这个分支选择互斥组，保证组内同时最多只有一个回调在跑。

auto zu_a=jiedian->create_callback_group(zuleixing);
// 这行代码创建第一个回调组 zu_a 托管高频定时器。
auto zu_b=fenkai_huchizu
// 这行代码按开关决定慢速定时器是否隔离到第二个独立回调组 zu_b。
?jiedian->create_callback_group(zuleixing)
// 这个分支创建独立的 zu_b 实现高低频彻底隔离。
:zu_a;
// 这个分支故意共用 zu_a，用来复现同组互斥串行阻塞现象。

auto dingshi_gaopin=jiedian->create_wall_timer(
// 这行代码创建 10 毫秒周期的高频雷达模拟定时器。
std::chrono::milliseconds(10),
// 这个参数设置定时周期为 10 毫秒。
gaopin_leida_huidiao,
// 这个参数绑定普通函数高频回调。
zu_a
// 这个参数把高频定时器挂载到 zu_a 回调组。
);
// 这行结束高频定时器创建。

auto dingshi_mansu=jiedian->create_wall_timer(
// 这行代码创建 15 毫秒周期触发的慢速规划模拟定时器。
std::chrono::milliseconds(15),
// 这个参数设置定时周期为 15 毫秒。
mansu_guihua_huidiao,
// 这个参数绑定普通函数慢速回调。
zu_b
// 这个参数把慢速定时器挂载到 zu_b（可能是同一组或隔离组）。
);
// 这行结束慢速定时器创建。

(void)dingshi_gaopin;
// 这行代码保活高频定时器句柄。
(void)dingshi_mansu;
// 这行代码保活慢速定时器句柄。

rclcpp::executors::MultiThreadedExecutor zhixingqi(
// 这行代码创建带 4 个工作线程的真实 ROS 2 多线程执行器。
rclcpp::ExecutorOptions(),
// 这个参数传入默认执行器选项。
4
// 这个参数分配 4 个并发工作线程。
);
// 这行结束多线程执行器创建调用。

zhixingqi.add_node(jiedian);
// 这行代码把实验节点托管进多线程执行器。

std::thread zhixing_xiancheng(
// 这行代码在后台线程启动执行器事件循环，主线程负责按时长收工。
static_cast<void(rclcpp::executors::MultiThreadedExecutor::*)()>(&rclcpp::executors::MultiThreadedExecutor::spin),
// 这个成员函数指针显式选定无参 spin() 重载。
&zhixingqi
// 这个参数传入执行器对象地址。
);
// 这行结束后台线程启动调用。

std::this_thread::sleep_for(std::chrono::milliseconds(chixu_ms));
// 这行代码让实验按指定毫秒数充分运转并采集并发峰值。
zhixingqi.cancel();
// 这行代码发出停止信号通知多线程执行器退出 spin()。
zhixing_xiancheng.join();
// 这行代码等待后台执行器线程安全收工退出。
zhixingqi.remove_node(jiedian);
// 这行代码从执行器卸载节点，确保析构顺序干净无警告。
}
// 这个右大括号结束 yunxing_geli_shiyan 函数定义。

int main(int a,char* b[]) {
// 这个主函数是 Day 28 多线程执行器与回调组对比实验的入口。
rclcpp::init(a,b);
// 这行代码初始化 ROS 2 运行环境。

yunxing_geli_shiyan(false,false,160);
// 这行代码运行“同组 MutuallyExclusive”对照实验。
std::cout<<"同组互斥峰值="<<quanju_zhibiao.bingfa_zuidazhi.load()<<std::endl;
// 这行代码打印同组互斥峰值（预期为 1）。

yunxing_geli_shiyan(true,false,160);
// 这行代码运行“隔离双 MutuallyExclusive”对比实验。
std::cout<<"隔离双组峰值="<<quanju_zhibiao.bingfa_zuidazhi.load()<<std::endl;
// 这行代码打印双组隔离峰值（预期 >= 2）。

yunxing_geli_shiyan(false,true,160);
// 这行代码运行“同组 Reentrant”对比实验。
std::cout<<"可重入组峰值="<<quanju_zhibiao.bingfa_zuidazhi.load()<<std::endl;
// 这行代码打印可重入组峰值（预期 >= 2）。

rclcpp::shutdown();
// 这行代码关闭 ROS 2 上下文并释放资源。

return 0;
// 这条语句以退出码 0 正常结束主函数。
}
// 这个右大括号结束 main 主函数定义。
```

---

## 6. 留空手敲版（盖住参考答案，手填 6 处核心空位）

```cpp
// 空①：创建隔离的高低频互斥回调组
auto gaopin_zu=jiedian->______(1)______(rclcpp::CallbackGroupType::______(2)______);

// 空②：创建允许同组并发重入的回调组
auto kechongru_zu=jiedian->create_callback_group(rclcpp::CallbackGroupType::______(3)______);

// 空③：绑定定时器到指定回调组
auto dingshi=jiedian->create_wall_timer(
std::chrono::milliseconds(10),
gaopin_leida_huidiao,
______(4)______
);

// 空④：使用多线程执行器托管节点
rclcpp::executors::______(5)______ zhixingqi(rclcpp::ExecutorOptions(),4);
zhixingqi.______(6)______(jiedian);
```

<details>
<summary>点击展开填空答案对照</summary>

1. `create_callback_group`
2. `MutuallyExclusive`
3. `Reentrant`
4. `gaopin_zu`
5. `MultiThreadedExecutor`
6. `add_node`

</details>

---

## 7. 30 秒秋招模拟面试追问

**追问 1：在 ROS 2 里“回调 A 里面同步等服务 B 返回”为什么经常死锁？怎么根治？**
- **30 秒答法**：如果节点跑在默认 `SingleThreadedExecutor` 上，唯一线程卡在等 future，永远腾不出手去执行服务回包回调；就算切了 `MultiThreadedExecutor`，只要 A 和 B 还在同一个默认的 `MutuallyExclusive` 组里，组锁照样会挡住 B。根治方法是切多线程执行器 + 把 A 和 B 放到不同回调组（或 `Reentrant` 组），生产代码里更推荐异步回调不阻塞等待。

**追问 2：既然 `Reentrant` 并发度最高，为什么不把所有回调都设成 `Reentrant`？**
- **30 秒答法**：因为 `Reentrant` 放弃了 ROS 2 帮你做的“组内自动串行”，甚至同一个回调自己都可能重入并发执行，所有非原子成员变量和容器都必须手动加锁，很容易引入死锁、数据竞争和偶发崩溃。工程里一般对互不干扰的高/低频业务优先用**多个独立的 `MutuallyExclusive` 组**，既隔离延迟又减少手动锁复杂度。

**追问 3：`MultiThreadedExecutor` 的线程数开得越多越好吗？**
- **30 秒答法**：不是。线程数远超 CPU 核数只会带来无谓的上下文切换和缓存抖动；而且 DDS 接收、锁竞争也会变慢。经验值是按“关键实时任务 + 阻塞/耗时任务数 + 1”合理配置，并配合 CPU 核数做压测调优。

**追问 4：高频 `/scan` 和慢速路径规划放在两个 `MutuallyExclusive` 组里，还需要考虑线程安全吗？**
- **30 秒答法**：需要！组互斥只保证“同组内部不并发”，不同组之间恰恰是并发运行的。如果高频雷达回调往共享对象里写最新扫描帧、慢速规划回调同时读取，就必须使用 `std::atomic`、`std::mutex` 或 Day 29 的线程安全 `RingBuffer` 隔离读写。
