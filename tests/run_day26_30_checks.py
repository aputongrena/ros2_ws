#!/usr/bin/env python3
"""
ROS 2 Day 26-30 自动化验收脚本（独立脚本，不改动 Day 1-25 验收文件与 CMakeLists.txt）
功能：
1. 对 Day 26-30 模板与练习指南中的完整参考实现执行 ROS 2 Jazzy C++17 严格语法校验（-Werror）；
2. 直接从文档抽取参考实现函数/类，链接真实 ROS 2 Jazzy 动态库，运行 ≥ 60 条单元测试；
3. 校验 Day 26-30 Markdown 代码围栏、相对链接、Mermaid 架构图以及离线复习台零外链 / 无障碍 / JS 语法；
4. 对全仓做隐私 / IP / 密钥脱敏扫描。
"""
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FENCE = "`" * 3


def extract_cpp_blocks(md_path: Path):
    text = md_path.read_text(encoding="utf-8")
    parts = text.split(FENCE + "cpp\n")[1:]
    return [p.split(FENCE)[0] for p in parts]


def extract_ref_code(md_path: Path) -> str:
    blocks = extract_cpp_blocks(md_path)
    if not blocks:
        raise RuntimeError(f"未在 {md_path} 中找到 cpp 代码块")
    return max(blocks, key=len)


def split_includes_and_body(code: str):
    includes = []
    body_lines = []
    for line in code.splitlines():
        if line.lstrip().startswith("#include "):
            includes.append(line)
        else:
            body_lines.append(line)
    body = "\n".join(body_lines)
    idx = body.find("int main(")
    if idx == -1:
        raise RuntimeError("参考实现代码中未找到 int main(")
    return includes, body[:idx]


def collect_jazzy_flags():
    inc_root = Path("/opt/ros/jazzy/include")
    if not inc_root.is_dir():
        raise RuntimeError("未检测到 /opt/ros/jazzy/include，请在已安装 ROS 2 Jazzy 的 WSL 环境运行")
    incs = []
    for d in sorted(inc_root.iterdir()):
        if d.is_dir():
            incs.extend(["-isystem", str(d)])
    return ["-std=c++17", "-Wall", "-Wextra", "-Wpedantic", "-Werror"] + incs


def run_syntax_checks(base_flags):
    print("\n[1/4] C++17 / ROS 2 Jazzy 严格语法校验（全部 -Werror）")
    templates = [
        ROOT / "src/jazzy_cpp_smoke/src/lifecycle_day26_template.cpp",
        ROOT / "src/jazzy_cpp_smoke/src/action_server_day27_template.cpp",
        ROOT / "src/jazzy_cpp_smoke/src/executor_day28_template.cpp",
        ROOT / "src/jazzy_cpp_smoke/src/ringbuffer_day29_template.cpp",
        ROOT / "src/jazzy_cpp_smoke/src/mini_nav2_day30_template.cpp",
    ]
    for path in templates:
        cmd = ["g++"] + base_flags + ["-fsyntax-only", str(path)]
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"模板语法校验失败: {path}\n{res.stderr}")
        print(f"  OK (-Werror): {path.relative_to(ROOT)}")

    refs = [
        ROOT / "docs/day26_practice_guide.md",
        ROOT / "docs/day27_practice_guide.md",
        ROOT / "docs/day28_practice_guide.md",
        ROOT / "docs/day29_practice_guide.md",
        ROOT / "docs/day30_practice_guide.md",
    ]
    for md in refs:
        code = extract_ref_code(md)
        cmd = ["g++"] + base_flags + ["-fsyntax-only", "-x", "c++", "-"]
        res = subprocess.run(cmd, input=code, capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"参考实现语法校验失败: {md}\n{res.stderr}")
        print(f"  OK (-Werror): {md.relative_to(ROOT)} [完整参考实现]")


def build_unit_test_source():
    inc26, body26 = split_includes_and_body(extract_ref_code(ROOT / "docs/day26_practice_guide.md"))
    inc27, body27 = split_includes_and_body(extract_ref_code(ROOT / "docs/day27_practice_guide.md"))
    inc28, body28 = split_includes_and_body(extract_ref_code(ROOT / "docs/day28_practice_guide.md"))
    inc29, body29 = split_includes_and_body(extract_ref_code(ROOT / "docs/day29_practice_guide.md"))
    inc30, body30 = split_includes_and_body(extract_ref_code(ROOT / "docs/day30_practice_guide.md"))

    all_includes = []
    for inc in inc26 + inc27 + inc28 + inc29 + inc30 + [
        "#include <limits>",
        "#include <sstream>",
        "#include <vector>",
        "#include <thread>",
        "#include <atomic>",
        "#include <cstring>",
    ]:
        if inc not in all_includes:
            all_includes.append(inc)

    harness = r'''
static int g_passed=0;
static int g_failed=0;

static void check_true(bool cond,const char* name) {
if(cond) {
g_passed++;
} else {
g_failed++;
std::cerr<<"[FAIL] "<<name<<std::endl;
}
}

static void run_day26_tests() {
using namespace day26_ns;
using lifecycle_msgs::msg::State;
guzhang_zhuru_peizhi=false;
guzhang_zhuru_peizhi_cuowu=false;
guzhang_zhuru_jihuo=false;
guzhang_zhuru_yanzhong_cuowu=false;
guzhang_zhuru_qinglei=false;

check_true(std::string(zhuangtai_ming(State::PRIMARY_STATE_UNCONFIGURED)).find("Unconfigured")!=std::string::npos,"day26 label Unconfigured");
check_true(std::string(zhuangtai_ming(State::PRIMARY_STATE_ACTIVE)).find("Active")!=std::string::npos,"day26 label Active");
check_true(std::string(zhuangtai_ming(250)).find("Unknown")!=std::string::npos,"day26 label Unknown fallback");

auto node=std::make_shared<ShengmingzhouqiJiedian>("test_lc_d26");
check_true(node->get_current_state().id()==State::PRIMARY_STATE_UNCONFIGURED,"day26 initial state Unconfigured");
check_true(!node->anquan_fasu(0.3,0.0),"day26 publish blocked in Unconfigured");

node->activate();
check_true(node->get_current_state().id()==State::PRIMARY_STATE_UNCONFIGURED,"day26 illegal jump Unconfigured->Active rejected");

auto s_inact=node->configure();
check_true(s_inact.id()==State::PRIMARY_STATE_INACTIVE,"day26 configure enters Inactive");
check_true(node->fabuzhe_cunzai()&&!node->fabuzhe_yijihuo(),"day26 pub created but gated in Inactive");
check_true(!node->anquan_fasu(0.3,0.0),"day26 publish blocked in Inactive");

guzhang_zhuru_jihuo=true;
auto s_act_fail=node->activate();
check_true(s_act_fail.id()==State::PRIMARY_STATE_INACTIVE,"day26 activate FAILURE stays Inactive");
check_true(!node->fabuzhe_yijihuo()&&node->chakan_zhangben().huigun_cishu==1,"day26 activate FAILURE rollback counted");
guzhang_zhuru_jihuo=false;

auto s_act=node->activate();
check_true(s_act.id()==State::PRIMARY_STATE_ACTIVE,"day26 activate enters Active");
check_true(node->fabuzhe_yijihuo()&&node->anquan_fasu(0.3,0.1),"day26 publish allowed in Active");

auto s_deact=node->deactivate();
check_true(s_deact.id()==State::PRIMARY_STATE_INACTIVE,"day26 deactivate returns Inactive");
check_true(!node->fabuzhe_yijihuo(),"day26 pub gated after deactivate");
check_true(node->chakan_zhangben().shache_cishu==1&&node->chakan_zhangben().zuihou_shache_sudu==0.0,"day26 deactivate brakes to zero");

guzhang_zhuru_qinglei=true;
auto s_cln_fail=node->cleanup();
check_true(s_cln_fail.id()==State::PRIMARY_STATE_INACTIVE,"day26 cleanup FAILURE stays Inactive");
guzhang_zhuru_qinglei=false;

auto s_cln=node->cleanup();
check_true(s_cln.id()==State::PRIMARY_STATE_UNCONFIGURED,"day26 cleanup returns Unconfigured");
check_true(!node->fabuzhe_cunzai(),"day26 cleanup frees publisher");

auto s_reconf=node->configure();
check_true(s_reconf.id()==State::PRIMARY_STATE_INACTIVE&&node->chakan_zhangben().peizhi_cishu==2,"day26 reconfigure cycle works");
node->cleanup();

guzhang_zhuru_peizhi=true;
auto s_cfg_fail=node->configure();
check_true(s_cfg_fail.id()==State::PRIMARY_STATE_UNCONFIGURED&&!node->fabuzhe_cunzai(),"day26 configure FAILURE rolls back cleanly");
guzhang_zhuru_peizhi=false;

guzhang_zhuru_peizhi_cuowu=true;
auto s_cfg_err=node->configure();
check_true(s_cfg_err.id()==State::PRIMARY_STATE_UNCONFIGURED,"day26 configure ERROR recovers via on_error to Unconfigured");
guzhang_zhuru_peizhi_cuowu=false;

node->configure();
node->activate();
auto s_sd=node->shutdown();
check_true(s_sd.id()==State::PRIMARY_STATE_FINALIZED&&!node->fabuzhe_cunzai(),"day26 active shutdown frees publisher and finalizes");
check_true(node->chakan_zhangben().shache_cishu==2,"day26 active shutdown brakes before destroy");

node->configure();
check_true(node->get_current_state().id()==State::PRIMARY_STATE_FINALIZED,"day26 Finalized rejects reconfigure");

auto node_fatal=std::make_shared<ShengmingzhouqiJiedian>("test_lc_fatal");
guzhang_zhuru_peizhi_cuowu=true;
guzhang_zhuru_yanzhong_cuowu=true;
auto s_fatal=node_fatal->configure();
check_true(s_fatal.id()==State::PRIMARY_STATE_FINALIZED,"day26 unrecoverable on_error enters Finalized");
guzhang_zhuru_peizhi_cuowu=false;
guzhang_zhuru_yanzhong_cuowu=false;
}

static day27_ns::Nav::Goal make_goal(const std::string& frame,double x,double y,double qx,double qy,double qz,double qw) {
day27_ns::Nav::Goal g;
g.pose.header.frame_id=frame;
g.pose.pose.position.x=x;
g.pose.pose.position.y=y;
g.pose.pose.orientation.x=qx;
g.pose.pose.orientation.y=qy;
g.pose.pose.orientation.z=qz;
g.pose.pose.orientation.w=qw;
return g;
}

static void run_day27_tests() {
using namespace day27_ns;
chongzhi_renwu_zhangben();
std::string reason;

check_true(jiaoyan_mubiao_hefa(make_goal("map",2.0,-3.0,0,0,0,1),reason),"day27 valid goal accepted");
check_true(!jiaoyan_mubiao_hefa(make_goal("",1.0,1.0,0,0,0,1),reason),"day27 empty frame rejected");
check_true(!jiaoyan_mubiao_hefa(make_goal("odom",1.0,1.0,0,0,0,1),reason),"day27 non-map frame rejected");
check_true(!jiaoyan_mubiao_hefa(make_goal("map",std::numeric_limits<double>::quiet_NaN(),1.0,0,0,0,1),reason),"day27 NaN x rejected");
check_true(!jiaoyan_mubiao_hefa(make_goal("map",1.0,std::numeric_limits<double>::infinity(),0,0,0,1),reason),"day27 Inf y rejected");
check_true(!jiaoyan_mubiao_hefa(make_goal("map",20.001,0.0,0,0,0,1),reason),"day27 out-of-bounds x rejected");
check_true(!jiaoyan_mubiao_hefa(make_goal("map",0.0,-20.001,0,0,0,1),reason),"day27 out-of-bounds y rejected");
check_true(jiaoyan_mubiao_hefa(make_goal("map",20.0,-20.0,0,0,0,1),reason),"day27 exact boundary goal accepted");
check_true(!jiaoyan_mubiao_hefa(make_goal("map",1.0,1.0,0,0,0,0),reason),"day27 zero quaternion rejected");
check_true(!jiaoyan_mubiao_hefa(make_goal("map",1.0,1.0,0,0,std::numeric_limits<double>::quiet_NaN(),1),reason),"day27 NaN quaternion rejected");

rclcpp_action::GoalUUID uuid{};
check_true(mubiao_shenhe_huidiao(uuid,nullptr)==GoalResponse::REJECT,"day27 nullptr goal rejected");
auto bad_ptr=std::make_shared<Nav::Goal>(make_goal("map",99.0,0.0,0,0,0,1));
check_true(mubiao_shenhe_huidiao(uuid,bad_ptr)==GoalResponse::REJECT,"day27 callback rejects out-of-bounds goal");
auto ok_ptr=std::make_shared<Nav::Goal>(make_goal("map",2.0,3.0,0,0,0,1));
check_true(mubiao_shenhe_huidiao(uuid,ok_ptr)==GoalResponse::ACCEPT_AND_EXECUTE,"day27 callback accepts valid goal");

bool preempt=false;
uint64_t seq1=jieguan_xin_renwu(1.0,1.0,preempt);
check_true(seq1==1&&!preempt,"day27 first task gets seq=1 without preemption");
uint64_t seq2=jieguan_xin_renwu(4.0,2.0,preempt);
check_true(seq2==2&&preempt&&quanju_renwu.qiangzhan_cishu==1,"day27 second task preempts first task");
check_true(renwu_beijieguan(seq1)&&!renwu_beijieguan(seq2),"day27 preemption visibility accurate");

jieshu_renwu_tuichu(seq1,false);
check_true(quanju_renwu.you_renwu,"day27 old task exit does not clear new active flag");

auto b_pre=bujin_jisuan(2.0,0.5,false,seq1);
check_true(b_pre.yi_zhongduan&&b_pre.xian_sudu==0.0,"day27 preempted seq stops immediately");

auto b_step=bujin_jisuan(2.0,0.5,false,seq2);
check_true(!b_step.yi_zhongduan&&!b_step.yi_daoda&&std::fabs(b_step.shengyu_juli-1.5)<1e-9,"day27 normal step advances remaining distance");

auto b_neg=bujin_jisuan(1.0,-2.0,false,seq2);
check_true(std::fabs(b_neg.shengyu_juli-0.75)<1e-9,"day27 negative step falls back to 0.25m");

auto b_arr=bujin_jisuan(0.08,0.5,false,seq2);
check_true(b_arr.yi_daoda&&b_arr.xian_sudu==0.0&&b_arr.shengyu_juli==0.0,"day27 arrival within tolerance stops");

auto b_nan=bujin_jisuan(std::numeric_limits<double>::quiet_NaN(),0.5,false,seq2);
check_true(b_nan.yi_zhongduan&&!b_nan.yi_daoda&&b_nan.xian_sudu==0.0,"day27 NaN remaining distance triggers estop interrupt");

auto b_can=bujin_jisuan(1.5,0.5,true,seq2);
check_true(b_can.yi_zhongduan&&b_can.xian_sudu==0.0,"day27 cancel triggers immediate zero speed");

int before_jiting=quanju_renwu.jiting_cishu;
check_true(quxiao_shenhe_huidiao(nullptr)==CancelResponse::ACCEPT,"day27 cancel callback accepts");
check_true(quanju_renwu.jiting_cishu==before_jiting+1&&quanju_renwu.zuihou_sudu.linear.x==0.0,"day27 cancel callback brakes immediately");

jieshu_renwu_tuichu(seq2,true);
check_true(!quanju_renwu.you_renwu&&quanju_renwu.wancheng_cishu==1,"day27 active task exit clears flag and records completion");

auto srv_node=rclcpp::Node::make_shared("test_act_srv_d27");
auto srv=rclcpp_action::create_server<Nav>(
srv_node,
"test_nav_d27",
mubiao_shenhe_huidiao,
quxiao_shenhe_huidiao,
shouli_qidong_huidiao
);
auto cli=rclcpp_action::create_client<Nav>(srv_node,"test_nav_d27");
check_true(srv!=nullptr&&cli!=nullptr,"day27 Jazzy action server and client created cleanly");
}

static void run_day28_tests() {
using namespace day28_ns;
check_true(panduan_shifou_sisuo(true,false,false),"day28 single+split+mutex deadlocks");
check_true(panduan_shifou_sisuo(true,true,false),"day28 single+same+mutex deadlocks");
check_true(panduan_shifou_sisuo(true,false,true),"day28 single+split+reent deadlocks");
check_true(panduan_shifou_sisuo(true,true,true),"day28 single+same+reent deadlocks");
check_true(panduan_shifou_sisuo(false,true,false),"day28 multi+same+mutex deadlocks");
check_true(!panduan_shifou_sisuo(false,false,false),"day28 multi+split+mutex safe");
check_true(!panduan_shifou_sisuo(false,true,true),"day28 multi+same+reent safe");
check_true(!panduan_shifou_sisuo(false,false,true),"day28 multi+split+reent safe");

{
std::atomic<int> cur{0};
std::atomic<int> peak{0};
std::vector<std::thread> ts;
for(int i=0;i<8;i++) {
ts.emplace_back([&](){
for(int k=0;k<50;k++) {
cur.fetch_add(1);
gengxin_bingfa_fengzhi(cur,peak);
cur.fetch_sub(1);
}
});
}
for(auto& t:ts) {
t.join();
}
check_true(cur.load()==0&&peak.load()>=1&&peak.load()<=8,"day28 CAS peak tracker invariant holds");
}

yunxing_geli_shiyan(false,false,160);
int same_total=quanju_zhibiao.gaopin_cishu.load()+quanju_zhibiao.mansu_cishu.load();
check_true(same_total>0,"day28 same MutuallyExclusive executed callbacks");
check_true(quanju_zhibiao.bingfa_zuidazhi.load()==1,"day28 same MutuallyExclusive strictly serialized peak==1");
check_true((int)quanju_zhibiao.shuju_jilu.size()==same_total,"day28 same group container count exact");

yunxing_geli_shiyan(true,false,220);
int split_total=quanju_zhibiao.gaopin_cishu.load()+quanju_zhibiao.mansu_cishu.load();
check_true(split_total>0&&quanju_zhibiao.gaopin_cishu.load()>0&&quanju_zhibiao.mansu_cishu.load()>0,"day28 split groups both timers fired");
check_true(quanju_zhibiao.bingfa_zuidazhi.load()>=2,"day28 split MutuallyExclusive runs concurrently peak>=2");
check_true((int)quanju_zhibiao.shuju_jilu.size()==split_total,"day28 split groups mutex container zero loss");

yunxing_geli_shiyan(false,true,220);
int reent_total=quanju_zhibiao.gaopin_cishu.load()+quanju_zhibiao.mansu_cishu.load();
check_true(reent_total>0&&quanju_zhibiao.bingfa_zuidazhi.load()>=2,"day28 Reentrant group runs concurrently peak>=2");
check_true((int)quanju_zhibiao.shuju_jilu.size()==reent_total,"day28 Reentrant mutex container zero loss");
}

static void run_day29_tests() {
using namespace day29_ns;
RingBuffer<ScanPtr> zero_rb(0);
check_true(zero_rb.zong_rongliang()==1,"day29 zero capacity clamped to 1");
check_true(!zero_rb.duchu_zuilao().has_value(),"day29 empty pop oldest returns nullopt");
check_true(!zero_rb.duchu_zuixin_qingkong().has_value(),"day29 empty pop latest returns nullopt");

auto z1=zhizao_leida_zhen(10,1.5f,-50);
check_true(z1->header.stamp.sec==0&&z1->header.stamp.nanosec==0,"day29 negative timestamp clamped to 0");
auto* raw1=z1.get();
bool ov1=zero_rb.xieru_yidong(std::move(z1));
check_true(!ov1&&z1==nullptr,"day29 move push clears source unique_ptr");
auto out1=zero_rb.duchu_zuilao();
check_true(out1.has_value()&&out1->get()==raw1,"day29 zero-copy raw heap address identical");

RingBuffer<ScanPtr> rb(4);
for(int i=1;i<=6;i++) {
auto f=zhizao_leida_zhen(16,(float)i*0.5f,i*100);
bool ov=rb.xieru_yidong(std::move(f));
check_true(ov==(i>4),i>4?"day29 overwrite signaled when full":"day29 no overwrite before full");
}
check_true(rb.dangqian_shuliang()==4&&rb.diuzhen_zongshu()==2,"day29 full ring holds 4 and dropped 2");
auto old1=rb.duchu_zuilao();
check_true(old1.has_value()&&std::fabs((*old1)->ranges[0]-1.5f)<1e-6f,"day29 FIFO yields frame #3 after #1/#2 dropped");

auto latest=rb.duchu_zuixin_qingkong();
check_true(latest.has_value()&&std::fabs((*latest)->ranges[0]-3.0f)<1e-6f,"day29 pop latest returns frame #6");
check_true(rb.dangqian_shuliang()==0&&rb.diuzhen_zongshu()==4,"day29 pop latest drops 2 stale frames and empties");

auto p_null=zhuanyi_weishared(nullptr);
check_true(p_null==nullptr,"day29 unique->shared nullptr safe");
auto u_sh=zhizao_leida_zhen(8,2.0f,200);
const auto* sh_raw=u_sh.get();
auto s_sh=zhuanyi_weishared(std::move(u_sh));
check_true(u_sh==nullptr&&s_sh.get()==sh_raw,"day29 unique->shared zero-copy preserves address");

rb.xieru_yidong(zhizao_leida_zhen(4,1.0f,300));
rb.qingkong();
check_true(rb.dangqian_shuliang()==0&&rb.diuzhen_zongshu()==4,"day29 qingkong clears items but keeps drop counter");

auto sum_null=fenxi_leida_zhen(nullptr,9);
check_true(sum_null.youxiao_dianshu==0&&sum_null.xuhao==9,"day29 analyze nullptr safe");

auto dirty=zhizao_leida_zhen(0,0.0f,400);
dirty->ranges={
std::numeric_limits<float>::quiet_NaN(),
std::numeric_limits<float>::infinity(),
-std::numeric_limits<float>::infinity(),
0.05f,
15.0f,
2.5f,
0.8f,
4.2f
};
auto sum_dirty=fenxi_leida_zhen(dirty,10);
check_true(sum_dirty.youxiao_dianshu==3&&std::fabs(sum_dirty.zuijin_juli-0.8f)<1e-5f,"day29 analyze filters dirty points and finds 0.8m");

auto all_bad=zhizao_leida_zhen(0,0.0f,500);
all_bad->ranges={std::numeric_limits<float>::quiet_NaN(),0.01f,99.0f};
auto sum_bad=fenxi_leida_zhen(all_bad,11);
check_true(sum_bad.youxiao_dianshu==0&&sum_bad.zuijin_juli==0.0f,"day29 analyze all-invalid returns 0");

RingBuffer<ScanPtr> mt_rb(8);
std::atomic<int> consumed{0};
const int total_prod=200;
std::thread prod([&](){
for(int i=0;i<total_prod;i++) {
mt_rb.xieru_yidong(zhizao_leida_zhen(12,1.2f,i));
if((i%10)==0) {
std::this_thread::yield();
}
}
});
std::thread cons([&](){
for(int i=0;i<total_prod;i++) {
auto item=mt_rb.duchu_zuilao();
if(item.has_value()) {
(void)fenxi_leida_zhen(*item,i);
consumed.fetch_add(1);
}
std::this_thread::yield();
}
});
prod.join();
cons.join();
std::size_t conserved=(std::size_t)consumed.load()+mt_rb.dangqian_shuliang()+mt_rb.diuzhen_zongshu();
check_true(conserved==(std::size_t)total_prod,"day29 multithreaded frame conservation invariant exact");
}

static day29_ns::ScanPtr make_scan(float dist,std::size_t count=36) {
auto s=std::make_unique<sensor_msgs::msg::LaserScan>();
s->range_min=0.12f;
s->range_max=12.0f;
s->ranges.assign(count,dist);
return s;
}

static void run_day30_tests() {
using namespace day30_ns;
auto node=std::make_shared<MiniNav2Jiedian>("test_mini_nav2_d30");
check_true(node->liangzu_yigeli(),"day30 two MutuallyExclusive callback groups distinct");
check_true(node->dangqian_zhuangtai()==DaohangZhuangtai::IDLE,"day30 initial state IDLE");

std::string reason;
MubiaoShuju g{2.0,0.0,10.0};
check_true(!node->shouli_mubiao(g,1.0,reason),"day30 rejects goal when Unconfigured");
auto o_un=node->zhixing_yigepai(1.0,0.0,0.0);
check_true(o_un.xian_sudu==0.0,"day30 zero speed when Unconfigured");

node->configure();
check_true(!node->shouli_mubiao(g,1.0,reason),"day30 rejects goal when Inactive");
node->activate();

check_true(!node->shouli_mubiao({std::numeric_limits<double>::quiet_NaN(),0.0,10.0},1.0,reason),"day30 rejects NaN goal");
check_true(!node->shouli_mubiao({25.0,0.0,10.0},1.0,reason),"day30 rejects out-of-bounds goal");
check_true(!node->shouli_mubiao({1.0,0.0,0.5},1.0,reason),"day30 rejects timeout <1s");
check_true(!node->shouli_mubiao({1.0,0.0,301.0},1.0,reason),"day30 rejects timeout >300s");

check_true(node->shouli_mubiao(g,1.0,reason),"day30 accepts valid goal in Active");
check_true(node->dangqian_zhuangtai()==DaohangZhuangtai::NAVIGATING,"day30 enters NAVIGATING");

check_true(node->shouli_mubiao({3.0,0.0,10.0},1.0,reason)&&node->chakan_qiangzhan()==1,"day30 new goal preempts active goal");

auto o_noscan=node->zhixing_yigepai(1.1,0.0,0.0);
check_true(o_noscan.zhuangtai==DaohangZhuangtai::ESTOP&&o_noscan.xian_sudu==0.0,"day30 missing radar triggers ESTOP");
check_true(!node->shouli_mubiao(g,1.2,reason),"day30 ESTOP rejects new goal before reset");
check_true(!node->fuwei_jiting(1.2),"day30 reset refused without radar");

node->weiru_leida(make_scan(std::numeric_limits<float>::quiet_NaN()),1.3);
check_true(!node->fuwei_jiting(1.3),"day30 reset refused on all-NaN radar");

node->weiru_leida(make_scan(0.25f),1.4);
check_true(!node->fuwei_jiting(1.4),"day30 reset refused when obstacle <0.35m");

node->weiru_leida(make_scan(2.0f),1.5);
check_true(!node->fuwei_jiting(3.0),"day30 reset refused when radar stale >1.0s");
check_true(node->fuwei_jiting(2.0)&&node->dangqian_zhuangtai()==DaohangZhuangtai::IDLE,"day30 reset succeeds when radar fresh & clear");

node->shouli_mubiao({2.0,0.0,10.0},2.0,reason);
auto o_run=node->zhixing_yigepai(2.2,0.0,0.0);
check_true(o_run.zhuangtai==DaohangZhuangtai::NAVIGATING&&o_run.xian_sudu>=0.10&&o_run.xian_sudu<=0.50,"day30 cruises safely with clamped speed");

auto o_stale=node->zhixing_yigepai(3.5,0.5,0.0);
check_true(o_stale.zhuangtai==DaohangZhuangtai::ESTOP&&o_stale.xian_sudu==0.0,"day30 stale radar triggers ESTOP");

node->weiru_leida(make_scan(2.0f),4.0);
node->fuwei_jiting(4.1);
node->shouli_mubiao({2.0,0.0,5.0},4.1,reason);
node->weiru_leida(make_scan(2.0f),9.5);
auto o_to=node->zhixing_yigepai(9.6,0.5,0.0);
check_true(o_to.zhuangtai==DaohangZhuangtai::ESTOP&&o_to.xian_sudu==0.0,"day30 task timeout triggers ESTOP");

node->weiru_leida(make_scan(2.0f),10.0);
node->fuwei_jiting(10.0);
node->shouli_mubiao({2.0,0.0,10.0},10.0,reason);
node->weiru_leida(make_scan(0.20f),10.2);
auto o_obs=node->zhixing_yigepai(10.2,0.5,0.0);
check_true(o_obs.zhuangtai==DaohangZhuangtai::ESTOP&&o_obs.xian_sudu==0.0,"day30 near obstacle triggers ESTOP");

node->weiru_leida(make_scan(2.0f),10.3);
auto o_latch=node->zhixing_yigepai(10.3,0.5,0.0);
check_true(o_latch.zhuangtai==DaohangZhuangtai::ESTOP&&o_latch.xian_sudu==0.0,"day30 ESTOP remains latched until explicit reset");

node->fuwei_jiting(10.4);
node->shouli_mubiao({1.0,0.0,10.0},10.4,reason);
check_true(node->qingqiu_quxiao(),"day30 cancel accepted in NAVIGATING");
auto o_can=node->zhixing_yigepai(10.5,0.5,0.0);
check_true(o_can.zhuangtai==DaohangZhuangtai::IDLE&&o_can.xian_sudu==0.0,"day30 canceling brakes to IDLE");

node->shouli_mubiao({1.0,0.0,10.0},10.6,reason);
node->weiru_leida(make_scan(2.0f),10.7);
auto o_done=node->zhixing_yigepai(10.7,0.95,0.0);
check_true(o_done.zhuangtai==DaohangZhuangtai::IDLE&&o_done.xian_sudu==0.0&&node->chakan_wancheng()==1,"day30 arrival stops and records completion");

node->shouli_mubiao({5.0,0.0,10.0},11.0,reason);
node->deactivate();
check_true(node->dangqian_zhuangtai()==DaohangZhuangtai::IDLE&&node->chakan_zuihou_sudu()==0.0,"day30 deactivate brakes navigating task to IDLE");

node->cleanup();
node->configure();
node->activate();
std::size_t before_drop=node->chakan_diuzhen();
for(int i=0;i<10;i++) {
node->weiru_leida(make_scan(2.0f),12.0+i*0.05);
}
check_true(node->chakan_diuzhen()==before_drop+2,"day30 internal laser ringbuffer tracks 2 overwrites");

node->deactivate();
node->cleanup();
node->shutdown();
check_true(node->chakan_zuihou_sudu()==0.0,"day30 deactivate+cleanup+shutdown keeps zero speed");
}

int main() {
rclcpp::init(0,nullptr);
run_day26_tests();
run_day27_tests();
run_day28_tests();
run_day29_tests();
run_day30_tests();
rclcpp::shutdown();
std::cout<<"DAY26_30_UNIT_TESTS: passed="<<g_passed<<" failed="<<g_failed<<std::endl;
return g_failed==0?0:1;
}
'''

    pieces = list(all_includes)
    pieces.append("namespace day26_ns {\n" + body26 + "\n}")
    pieces.append("namespace day27_ns {\n" + body27 + "\n}")
    pieces.append("namespace day28_ns {\n" + body28 + "\n}")
    pieces.append("namespace day29_ns {\n" + body29 + "\n}")
    pieces.append("namespace day30_ns {\n" + body30 + "\n}")
    pieces.append(harness)
    return "\n".join(pieces)


def run_unit_tests(base_flags):
    print("\n[2/4] Day 26-30 自动化 C++17 单元测试（链接真实 ROS 2 Jazzy 库，-Werror）")
    src = build_unit_test_source()
    bin_path = ROOT / "tests" / ".tmp_day26_30_tests"
    try:
        cmd = (
            ["g++"] + base_flags + [
                "-x", "c++", "-",
                "-o", str(bin_path),
                "-L/opt/ros/jazzy/lib",
                "-Wl,-rpath,/opt/ros/jazzy/lib",
                "-Wl,-rpath-link,/opt/ros/jazzy/lib",
                "-lrclcpp",
                "-lrclcpp_lifecycle",
                "-lrcl_lifecycle",
                "-lrclcpp_action",
                "-lrcl_action",
                "-lrcl",
                "-lrmw",
                "-lrcutils",
                "-ltracetools",
                "-lrosidl_runtime_c",
                "-lrosidl_typesupport_cpp",
                "-llifecycle_msgs__rosidl_typesupport_cpp",
                "-laction_msgs__rosidl_typesupport_cpp",
                "-lunique_identifier_msgs__rosidl_typesupport_cpp",
                "-lbuiltin_interfaces__rosidl_typesupport_cpp",
                "-lstd_msgs__rosidl_typesupport_cpp",
                "-lgeometry_msgs__rosidl_typesupport_cpp",
                "-lsensor_msgs__rosidl_typesupport_cpp",
                "-lnav2_msgs__rosidl_typesupport_cpp",
                "-lpthread",
            ]
        )
        res = subprocess.run(cmd, input=src, capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"Day 26-30 单元测试编译失败:\n{res.stderr}")
        run = subprocess.run([str(bin_path)], capture_output=True, text=True)
        print("  " + run.stdout.strip().replace("\n", "\n  "))
        if run.stderr.strip():
            print("  STDERR:\n  " + run.stderr.strip().replace("\n", "\n  "))
        if run.returncode != 0:
            raise RuntimeError("Day 26-30 单元测试存在失败用例")
        m = re.search(r"passed=(\d+)\s+failed=(\d+)", run.stdout)
        if not m or int(m.group(2)) != 0 or int(m.group(1)) < 60:
            raise RuntimeError(f"单元测试数量或通过率不达标: {run.stdout.strip()}")
    finally:
        if bin_path.exists():
            bin_path.unlink()


def run_docs_and_html_checks():
    print("\n[3/4] Day 26-30 Markdown 围栏/链接/Mermaid 与离线复习台校验")
    md_files = sorted((ROOT / "docs").glob("day2[6-9]*.md")) + sorted((ROOT / "docs").glob("day30*.md"))
    if len(md_files) < 6:
        raise RuntimeError(f"预期至少 6 份 Day 26-30 文档，实际仅 {len(md_files)}")
    for md in md_files:
        raw = md.read_text(encoding="utf-8")
        lines = raw.splitlines()
        in_fence = False
        fence_char = ""
        for line in lines:
            stripped = line.lstrip()
            if not in_fence and (stripped.startswith("```") or stripped.startswith("````")):
                in_fence = True
                fence_char = stripped[:4] if stripped.startswith("````") else stripped[:3]
            elif in_fence and stripped.startswith(fence_char):
                in_fence = False
        if in_fence:
            raise RuntimeError(f"Markdown 代码围栏未闭合: {md.relative_to(ROOT)}")
        if "```mermaid" not in raw:
            raise RuntimeError(f"缺少 Mermaid 架构/状态图: {md.relative_to(ROOT)}")
        for link in re.findall(r"\]\(([^)#]+)\)", raw):
            if link.startswith(("http://", "https://", "file://", "mailto:")):
                continue
            target = (md.parent / link).resolve()
            if not target.exists():
                raise RuntimeError(f"发现失效相对链接: {md.relative_to(ROOT)} -> {link}")
        print(f"  OK (fence/links/mermaid): {md.relative_to(ROOT)}")

    hub = ROOT / "docs/day26_30_study_hub.html"
    if not hub.exists():
        raise RuntimeError("缺少 docs/day26_30_study_hub.html")
    html = hub.read_text(encoding="utf-8")
    assert "http://" not in html and "https://" not in html, "离线复习台不应包含任何外部网络 URL"
    for marker in ['role="tablist"', 'aria-live="polite"', "@media", ":focus-visible", "prefers-reduced-motion"]:
        assert marker in html, f"离线复习台缺少无障碍/响应式标记: {marker}"
    scripts = re.findall(r"<script>(.*?)</script>", html, re.S)
    assert len(scripts) == 1, "期望内联单个 script 块"
    node_bin = None
    for cand in ["node", "/mnt/c/Program Files/nodejs/node.exe"]:
        try:
            chk = subprocess.run([cand, "-v"], capture_output=True, text=True)
            if chk.returncode == 0:
                node_bin = cand
                break
        except FileNotFoundError:
            pass
    if not node_bin:
        raise RuntimeError("未找到 node 用于校验 study hub JS 语法")
    js_tmp = ROOT / "tests" / ".tmp_d26_30_hub_check.js"
    try:
        js_tmp.write_text(scripts[0], encoding="utf-8")
        chk_path = str(js_tmp)
        if node_bin.endswith(".exe"):
            chk_path = subprocess.check_output(["wslpath", "-w", str(js_tmp)], text=True).strip()
        res = subprocess.run([node_bin, "--check", chk_path], capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"JS 语法校验失败:\n{res.stderr}")
        print("  OK (HTML/a11y/offline/JS): docs/day26_30_study_hub.html")
    finally:
        if js_tmp.exists():
            js_tmp.unlink()


def run_privacy_scan():
    print("\n[4/4] 全仓隐私 / IP / 密钥脱敏扫描")
    res = subprocess.run(
        ["git", "-C", str(ROOT), "ls-files", "--cached", "--others", "--exclude-standard"],
        capture_output=True, text=True, check=True,
    )
    exts = {".md", ".cpp", ".hpp", ".h", ".py", ".yaml", ".yml", ".xml", ".txt", ".urdf", ".html", ".js"}
    patterns = [
        ("ip", re.compile(r"\b(?:[0-9]{1,3}\.){3}[0-9]{1,3}\b")),
        ("token", re.compile(r"ghp_[A-Za-z0-9]{20,}|github_pat_[A-Za-z0-9_]{20,}|sk-[A-Za-z0-9]{20,}|AKIA[0-9A-Z]{16}")),
        ("key", re.compile(r"BEGIN (?:RSA|OPENSSH|EC|PRIVATE)")),
        ("local_path", re.compile(r"C:\\Users\\|/home/[A-Za-z0-9_-]+|\b12709\b")),
        ("email", re.compile(r"[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}")),
    ]
    unexpected = []
    allowed_count = 0
    loopback_ip = ".".join(["127", "0", "0", "1"])
    for rel in res.stdout.splitlines():
        p = ROOT / rel
        if p.suffix not in exts or not p.is_file():
            continue
        if rel in ("tests/run_all_checks.py", "tests/run_day26_30_checks.py"):
            continue
        for lineno, line in enumerate(p.read_text(encoding="utf-8", errors="ignore").splitlines(), 1):
            for kind, pat in patterns:
                for m in pat.finditer(line):
                    val = m.group(0)
                    if kind == "ip" and val == loopback_ip and (
                        "wsl2_cyclonedds_troubleshooting.md" in rel or "cyclonedds_utils.py" in rel
                    ):
                        allowed_count += 1
                        continue
                    if kind == "email" and val.endswith("@users.noreply.github.com") and rel.endswith("package.xml"):
                        allowed_count += 1
                        continue
                    unexpected.append(f"{rel}:{lineno} [{kind}] {val}")
    if unexpected:
        raise RuntimeError("发现未允许的隐私/IP命中:\n" + "\n".join(unexpected))
    print(f"  OK: 未允许隐私/IP命中=0（既有白名单={allowed_count}）")


def main():
    base_flags = collect_jazzy_flags()
    run_syntax_checks(base_flags)
    run_unit_tests(base_flags)
    run_docs_and_html_checks()
    run_privacy_scan()
    print("\nDAY26_30_ALL_CHECKS_PASSED")


if __name__ == "__main__":
    main()
