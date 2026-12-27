#include <iostream>
#include <vector>
#include <chrono>
#include <memory>
#include <atomic>
#include <thread>
#include <mutex>
#include <string>
#include <cstdint>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <std_msgs/msg/header.hpp>

struct ZhixingqiZhibiao {
// 这个结构体用来汇总回调组并发测试中的执行次数、重叠次数和最大延迟。
std::atomic<int> gaopin_cishu{0};
// 这个原子计数器记录高频雷达回调累计执行了多少次。
std::atomic<int> mansu_cishu{0};
// 这个原子计数器记录慢速规划/服务回调累计执行了多少次。
std::atomic<int> bingfa_zuidazhi{0};
// 这个原子变量记录同一时刻正在并发执行的回调线程峰值数量。
std::atomic<int> dangqian_bingfa{0};
// 这个原子变量实时追踪当前正在回调体内部运行的线程总数。
std::atomic<int> shangci_jiancha_ms{0};
// 这个原子变量记录高频回调观测到的最差执行耗时或抖动（毫秒）。
};
// 这个右大括号结束 ZhixingqiZhibiao 结构体定义。

ZhixingqiZhibiao quanju_zhibiao;
// 这个全局指标账本供各普通回调函数并发更新统计数据。

std::atomic<int> quanju_zuida_zhengshu{0};
// 这个原子变量记录业务层累计处理完成的请求序号。

void gengxin_bingfa_fengzhi(std::atomic<int>& dangqian,std::atomic<int>& fengzhi) {
// 这个无锁辅助函数安全地把并发瞬时值刷新到历史峰值变量中。
int zhi=dangqian.load();
// 这行代码先读取当前瞬时并发线程数。
int jiu_fengzhi=fengzhi.load();
// 这行代码先读取目前已经记录到的历史峰值。
while(zhi>jiu_fengzhi&&!fengzhi.compare_exchange_weak(jiu_fengzhi,zhi)) {
// 这个 CAS 自旋循环保证多线程同时刷新峰值时绝不丢失最大值。
}
// 这个右大括号结束 CAS 峰值刷新循环。
}
// 这个右大括号结束 gengxin_bingfa_fengzhi 函数定义。

bool panduan_shifou_sisuo(
// 这个分析函数用来在工程自检中判断给定的等待模式与回调组配置是否会导致死锁。
bool shi_danxiancheng,
// 这个参数表示执行器是不是 SingleThreadedExecutor 单线程执行器。
bool tongyi_huchizu,
// 这个参数表示“发请求并同步 wait 的回调”和“响应服务回调”是否放在同一 MutuallyExclusive 组。
bool shiyong_kechongru
// 这个参数表示回调组类型是否已经改为 Reentrant 可重入组。
) {
// 这行结束参数列表并开启函数体。
// TODO(Day28) #1: 判断在回调内部同步等待另一回调完成时，当前执行器配置会不会死锁
// 提示：1. 单线程执行器无论什么回调组都会卡死自己（返回 true）；
//      2. 多线程执行器下，如果两者同处一个 MutuallyExclusive 且非 Reentrant，也会互相锁死（返回 true）；
//      3. 多线程 + 不同 MutuallyExclusive 组 或 Reentrant 组才能安全放行（返回 false）。
(void)shi_danxiancheng;
// 这行占位语句忽略未使用参数，确保骨架通过 -Werror 检查。
(void)tongyi_huchizu;
// 这行占位语句忽略未使用参数，确保骨架通过 -Werror 检查。
(void)shiyong_kechongru;
// 这行占位语句忽略未使用参数，确保骨架通过 -Werror 检查。
return true;
// 这条占位返回保守假定会死锁，提醒练习者完成判断逻辑。
}
// 这个右大括号结束 panduan_shifou_sisuo 函数定义。

void gaopin_leida_huidiao() {
// 这个普通回调函数模拟 20Hz～50Hz 高频激光雷达数据处理任务。
// TODO(Day28) #2: 统计当前并发数、更新峰值并累加 gaopin_cishu
// 提示：进入时 dangqian_bingfa.fetch_add(1)+1 并调用 gengxin_bingfa_fengzhi，
//      累加 gaopin_cishu，模拟 2ms 轻量计算后退出时 fetch_sub(1)。
quanju_zhibiao.gaopin_cishu.fetch_add(1);
// 这条占位语句仅累加高频执行次数，完成 TODO #2 后请补齐并发峰值统计。
}
// 这个右大括号结束 gaopin_leida_huidiao 函数定义。

void mansu_guihua_huidiao() {
// 这个普通回调函数模拟耗时 80ms 以上的路径规划或地图更新重活。
// TODO(Day28) #3: 把重活放进独立的 MutuallyExclusive 回调组并记录并发峰值
// 提示：进入时更新并发峰值，累加 mansu_cishu，睡眠模拟耗时后退出时减回并发计数，
//      配合 MultiThreadedExecutor 观察高频回调不会被慢速回调拖垮。
quanju_zhibiao.mansu_cishu.fetch_add(1);
// 这条占位语句仅累加慢速执行次数，完成 TODO #3 后请补齐并发峰值与耗时模拟。
}
// 这个右大括号结束 mansu_guihua_huidiao 函数定义。

int main(int a,char* b[]) {
// 这个主函数是 Day 28 多线程执行器与回调组隔离练习程序的入口。
rclcpp::init(a,b);
// 这行代码初始化 ROS 2 运行环境。

auto jiedian=rclcpp::Node::make_shared(
// 这行代码创建实验节点 executor_day28_node。
"executor_day28_node"
// 这个参数指定节点名称。
);
// 这行结束节点创建调用。

// TODO(Day28) #4: 创建两个独立的 MutuallyExclusive 回调组分别托管高频与慢速定时器
// 提示：auto gaopin_zu=jiedian->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
//      auto mansu_zu=jiedian->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
//      并把各自组指针传给 create_wall_timer 的第 3 个参数。

// TODO(Day28) #5: 用 Reentrant 回调组验证同一回调可并发重入且必须保护共享数据
// 提示：共享非原子容器时务必配合 std::mutex 加锁，单标量用 std::atomic。

// TODO(Day28) #6: 创建 MultiThreadedExecutor(rclcpp::ExecutorOptions(), 4) 托管节点并短时 spin
// 提示：注意不要只调 rclcpp::spin(jiedian)，因为那默认是 SingleThreadedExecutor！

std::cout<<"Day28 占位运行：高频="<<quanju_zhibiao.gaopin_cishu.load()<<"，慢速="<<quanju_zhibiao.mansu_cishu.load()<<"，峰值="<<quanju_zhibiao.bingfa_zuidazhi.load()<<std::endl;
// 这行代码打印当前指标摘要，方便练习前后对比单线程与多线程差别。

(void)jiedian;
// 这行占位语句防止未接定时器前触发闲置警告。

rclcpp::shutdown();
// 这行代码关闭 ROS 2 运行环境并清理资源。

return 0;
// 这条语句以正常状态返回退出码 0。
}
// 这个右大括号结束 main 主函数定义。
