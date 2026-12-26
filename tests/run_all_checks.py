#!/usr/bin/env python3
"""
ROS 2 Day 23-25 自动化验收脚本（仅在仓库内运行，不改动 CMakeLists.txt 与已有节点）
功能：
1. 对 Day 23/24/25 模板与文档中的完整参考答案执行 ROS 2 Jazzy C++17 严格语法校验；
2. 直接从文档抽取参考答案函数，链接真实 ROS 2 Jazzy 动态库，运行极端边界条件单元测试；
3. 校验 Day 24 YAML 示例结构与数值范围；
4. 校验 Markdown 代码围栏与（如存在）离线交互复习台的 JS 语法 / 无障碍属性；
5. 对全仓做隐私 / IP / 密钥脱敏扫描。
"""
import os
import re
import subprocess
import sys
import tempfile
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
        raise RuntimeError("参考答案代码中未找到 int main(")
    return includes, body[:idx]


def collect_jazzy_flags():
    inc_root = Path("/opt/ros/jazzy/include")
    if not inc_root.is_dir():
        raise RuntimeError("未检测到 /opt/ros/jazzy/include，请在已安装 ROS 2 Jazzy 的 WSL 环境运行")
    incs = []
    for d in sorted(inc_root.iterdir()):
        if d.is_dir():
            incs.extend(["-isystem", str(d)])
    return ["-std=c++17", "-Wall", "-Wextra", "-Wpedantic"] + incs


def run_syntax_checks(base_flags):
    print("\n[1/5] C++17 / ROS 2 Jazzy 严格语法校验")
    templates = [
        (ROOT / "src/jazzy_cpp_smoke/src/patrol_day23_template.cpp", False),
        (ROOT / "src/jazzy_cpp_smoke/src/patrol_day24_params_template.cpp", True),
        (ROOT / "src/jazzy_cpp_smoke/src/tf2_guard_day25_template.cpp", True),
    ]
    for path, strict in templates:
        cmd = ["g++"] + base_flags + (["-Werror"] if strict else []) + ["-fsyntax-only", str(path)]
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"语法校验失败: {path}\n{res.stderr}")
        mode = "-Werror" if strict else "允许骨架未使用变量"
        print(f"  OK ({mode}): {path.relative_to(ROOT)}")

    refs = [
        ROOT / "docs/day23_hints_and_faq.md",
        ROOT / "docs/day24_practice_guide.md",
        ROOT / "docs/day25_practice_guide.md",
    ]
    for md in refs:
        code = extract_ref_code(md)
        cmd = ["g++"] + base_flags + ["-Werror", "-fsyntax-only", "-x", "c++", "-"]
        res = subprocess.run(cmd, input=code, capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"参考答案语法校验失败: {md}\n{res.stderr}")
        print(f"  OK (-Werror): {md.relative_to(ROOT)} [完整参考答案]")


def build_edge_test_source():
    inc23, body23 = split_includes_and_body(extract_ref_code(ROOT / "docs/day23_hints_and_faq.md"))
    inc24, body24 = split_includes_and_body(extract_ref_code(ROOT / "docs/day24_practice_guide.md"))
    inc25, body25 = split_includes_and_body(extract_ref_code(ROOT / "docs/day25_practice_guide.md"))

    all_includes = []
    for inc in inc23 + inc24 + inc25 + [
        "#include <cassert>",
        "#include <limits>",
        "#include <sstream>",
        "#include <functional>",
        "#include <tf2/LinearMath/Quaternion.hpp>",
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

static std::string capture_stdout(std::function<void()> fn) {
std::ostringstream oss;
std::streambuf* old=std::cout.rdbuf(oss.rdbuf());
fn();
std::cout.rdbuf(old);
return oss.str();
}

static geometry_msgs::msg::TransformStamped make_tf(
const std::string& parent,
const std::string& child,
double x,
double y,
double qx,
double qy,
double qz,
double qw,
int64_t sec
) {
geometry_msgs::msg::TransformStamped t;
t.header.frame_id=parent;
t.child_frame_id=child;
t.header.stamp.sec=(int32_t)sec;
t.header.stamp.nanosec=0;
t.transform.translation.x=x;
t.transform.translation.y=y;
t.transform.translation.z=0.0;
t.transform.rotation.x=qx;
t.transform.rotation.y=qy;
t.transform.rotation.z=qz;
t.transform.rotation.w=qw;
return t;
}

static void run_day23_tests() {
using namespace day23_ns;
shangci_dayin=std::chrono::steady_clock::time_point::min();
dayin_jiange=1.0;

std::string out_null=capture_stdout([](){
jindu_huidiao(nullptr,nullptr);
});
check_true(out_null.empty(),"day23 nullptr feedback ignored");
check_true(shangci_dayin==std::chrono::steady_clock::time_point::min(),"day23 nullptr keeps timestamp");

auto fb=std::make_shared<Nav::Feedback>();
fb->distance_remaining=2.50f;
std::string out1=capture_stdout([&](){
jindu_huidiao(nullptr,fb);
});
check_true(out1.find("2.50")!=std::string::npos,"day23 first feedback prints 2.50");

std::string out2=capture_stdout([&](){
jindu_huidiao(nullptr,fb);
});
check_true(out2.empty(),"day23 immediate second feedback throttled");

shangci_dayin=std::chrono::steady_clock::time_point::min();
fb->distance_remaining=std::numeric_limits<float>::quiet_NaN();
std::string out_nan=capture_stdout([&](){
jindu_huidiao(nullptr,fb);
});
check_true(out_nan.find("异常")!=std::string::npos,"day23 NaN distance caught");

shangci_dayin=std::chrono::steady_clock::time_point::min();
fb->distance_remaining=std::numeric_limits<float>::infinity();
std::string out_inf=capture_stdout([&](){
jindu_huidiao(nullptr,fb);
});
check_true(out_inf.find("异常")!=std::string::npos,"day23 Inf distance caught");

shangci_dayin=std::chrono::steady_clock::time_point::min();
fb->distance_remaining=-0.05f;
std::string out_neg=capture_stdout([&](){
jindu_huidiao(nullptr,fb);
});
check_true(out_neg.find("0.00")!=std::string::npos,"day23 negative distance clamped to 0.00");

dayin_jiange=-5.0;
shangci_dayin=std::chrono::steady_clock::time_point::min();
fb->distance_remaining=3.0f;
(void)capture_stdout([&](){
jindu_huidiao(nullptr,fb);
});
std::string out_bad_interval=capture_stdout([&](){
jindu_huidiao(nullptr,fb);
});
check_true(out_bad_interval.empty(),"day23 negative interval falls back to throttle");

dayin_jiange=std::numeric_limits<double>::quiet_NaN();
shangci_dayin=std::chrono::steady_clock::time_point::min();
(void)capture_stdout([&](){
jindu_huidiao(nullptr,fb);
});
std::string out_nan_interval=capture_stdout([&](){
jindu_huidiao(nullptr,fb);
});
check_true(out_nan_interval.empty(),"day23 NaN interval falls back to throttle");
}

static void run_day24_tests() {
using namespace day24_ns;
dongtai_zonglunshu.store(2);
dongtai_chaoshi.store(45);
dongtai_jiange.store(1.0);

auto r_ok_min=canshu_huidiao({
rclcpp::Parameter("zonglunshu",1),
rclcpp::Parameter("chaoshi_miao",5),
rclcpp::Parameter("dayin_jiange",0.2)
});
check_true(r_ok_min.successful,"day24 lower boundaries accepted");
check_true(dongtai_zonglunshu.load()==1&&dongtai_chaoshi.load()==5&&std::fabs(dongtai_jiange.load()-0.2)<1e-9,"day24 lower boundaries stored");

auto r_ok_max=canshu_huidiao({
rclcpp::Parameter("zonglunshu",100),
rclcpp::Parameter("chaoshi_miao",300),
rclcpp::Parameter("dayin_jiange",10.0)
});
check_true(r_ok_max.successful,"day24 upper boundaries accepted");
check_true(dongtai_zonglunshu.load()==100&&dongtai_chaoshi.load()==300&&std::fabs(dongtai_jiange.load()-10.0)<1e-9,"day24 upper boundaries stored");

dongtai_zonglunshu.store(2);
dongtai_chaoshi.store(45);
dongtai_jiange.store(1.0);

check_true(!canshu_huidiao({rclcpp::Parameter("zonglunshu",0)}).successful,"day24 zonglunshu=0 rejected");
check_true(!canshu_huidiao({rclcpp::Parameter("zonglunshu",101)}).successful,"day24 zonglunshu=101 rejected");
check_true(!canshu_huidiao({rclcpp::Parameter("zonglunshu",-3)}).successful,"day24 zonglunshu=-3 rejected");
check_true(!canshu_huidiao({rclcpp::Parameter("chaoshi_miao",4)}).successful,"day24 chaoshi=4 rejected");
check_true(!canshu_huidiao({rclcpp::Parameter("chaoshi_miao",301)}).successful,"day24 chaoshi=301 rejected");
check_true(!canshu_huidiao({rclcpp::Parameter("dayin_jiange",0.199)}).successful,"day24 jiange=0.199 rejected");
check_true(!canshu_huidiao({rclcpp::Parameter("dayin_jiange",10.001)}).successful,"day24 jiange=10.001 rejected");
check_true(!canshu_huidiao({rclcpp::Parameter("dayin_jiange",std::numeric_limits<double>::quiet_NaN())}).successful,"day24 jiange=NaN rejected");
check_true(!canshu_huidiao({rclcpp::Parameter("dayin_jiange",std::numeric_limits<double>::infinity())}).successful,"day24 jiange=+Inf rejected");
check_true(!canshu_huidiao({rclcpp::Parameter("dayin_jiange",-std::numeric_limits<double>::infinity())}).successful,"day24 jiange=-Inf rejected");

check_true(!canshu_huidiao({rclcpp::Parameter("zonglunshu",2.0)}).successful,"day24 zonglunshu wrong double type rejected");
check_true(!canshu_huidiao({rclcpp::Parameter("zonglunshu",std::string("2"))}).successful,"day24 zonglunshu wrong string type rejected");
check_true(!canshu_huidiao({rclcpp::Parameter("chaoshi_miao",true)}).successful,"day24 chaoshi wrong bool type rejected");
check_true(!canshu_huidiao({rclcpp::Parameter("dayin_jiange",2)}).successful,"day24 jiange wrong int type rejected");

check_true(!canshu_huidiao({rclcpp::Parameter("luxian_x",std::vector<double>{1.0})}).successful,"day24 luxian_x locked rejected");
check_true(!canshu_huidiao({rclcpp::Parameter("luxian_y",std::vector<double>{2.0})}).successful,"day24 luxian_y locked rejected");

auto r_atomic=canshu_huidiao({
rclcpp::Parameter("zonglunshu",50),
rclcpp::Parameter("chaoshi_miao",1)
});
check_true(!r_atomic.successful,"day24 mixed invalid batch rejected");
check_true(dongtai_zonglunshu.load()==2,"day24 atomic rollback keeps zonglunshu=2");
check_true(dongtai_chaoshi.load()==45,"day24 atomic rollback keeps chaoshi=45");

auto r_dup=canshu_huidiao({
rclcpp::Parameter("zonglunshu",20),
rclcpp::Parameter("zonglunshu",0)
});
check_true(!r_dup.successful,"day24 duplicate batch with invalid tail rejected");
check_true(dongtai_zonglunshu.load()==2,"day24 duplicate rollback keeps zonglunshu=2");

auto r_unknown=canshu_huidiao({rclcpp::Parameter("unrelated_flag",true)});
check_true(r_unknown.successful,"day24 unknown param safely ignored");

shangci_dayin=std::chrono::steady_clock::time_point::min();
dongtai_jiange.store(0.0);
auto fb=std::make_shared<Nav::Feedback>();
fb->distance_remaining=std::numeric_limits<float>::quiet_NaN();
std::string out_nan=capture_stdout([&](){
jindu_huidiao(nullptr,fb);
});
check_true(out_nan.find("异常")!=std::string::npos,"day24 NaN feedback caught");
}

static void run_day25_tests() {
using namespace day25_ns;
auto clock=std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
tf2_ros::Buffer buf(clock);

Weizi w;
std::string o_empty=capture_stdout([&](){
check_true(!duqu_xiaoche_weizi(buf,"","base_link",0.0,w),"day25 empty target frame rejected");
check_true(!duqu_xiaoche_weizi(buf,"map","",0.0,w),"day25 empty source frame rejected");
});
check_true(o_empty.find("不能为空")!=std::string::npos,"day25 empty frame message printed");

std::string o_lookup=capture_stdout([&](){
check_true(!duqu_xiaoche_weizi(buf,"map","base_typo",0.0,w),"day25 LookupException returns false");
});
check_true(o_lookup.find("TF 断树/缺帧")!=std::string::npos,"day25 LookupException categorized");

buf.setTransform(make_tf("map","odom",0.0,0.0,0.0,0.0,0.0,1.0,10),"test",true);
buf.setTransform(make_tf("island_a","island_b",1.0,2.0,0.0,0.0,0.0,1.0,10),"test",true);
std::string o_conn=capture_stdout([&](){
check_true(!duqu_xiaoche_weizi(buf,"map","island_b",0.0,w),"day25 ConnectivityException returns false");
});
check_true(o_conn.find("TF 不连通")!=std::string::npos,"day25 ConnectivityException categorized");

const double angles[]={0.0,90.0,-90.0,45.0,-135.0,179.5,-179.5};
const double pi=3.14159265358979323846;
for(int k=0;k<7;k++) {
tf2_ros::Buffer b2(clock);
double rad=angles[k]*pi/180.0;
tf2::Quaternion q;
q.setRPY(0.0,0.0,rad);
b2.setTransform(make_tf("map","base_link",2.0,-3.5,q.x(),q.y(),q.z(),q.w(),20),"test",true);
Weizi out;
bool ok=duqu_xiaoche_weizi(b2,"map","base_link",-5.0,out);
check_true(ok,"day25 valid transform with clamped negative timeout succeeds");
check_true(std::fabs(out.x-2.0)<1e-6&&std::fabs(out.y+3.5)<1e-6,"day25 translation exact");
check_true(std::fabs(out.yaw_du-angles[k])<1e-3,"day25 yaw degree exact");
}

{
tf2_ros::Buffer b_zero(clock);
bool inserted=b_zero.setTransform(make_tf("map","base_link",0.0,0.0,0.0,0.0,0.0,0.0,20),"test",true);
check_true(!inserted,"day25 Jazzy Buffer itself rejects zero quaternion");
Weizi out;
std::string oz=capture_stdout([&](){
check_true(!duqu_xiaoche_weizi(b_zero,"map","base_link",0.0,out),"day25 zero quaternion lookup returns false");
});
check_true(oz.find("脏数据")!=std::string::npos||oz.find("TF 断树/缺帧")!=std::string::npos,"day25 zero quaternion safely diagnosed");
}

{
tf2_ros::Buffer b_nan(clock);
bool inserted=b_nan.setTransform(make_tf("map","base_link",std::numeric_limits<double>::quiet_NaN(),0.0,0.0,0.0,0.0,1.0,20),"test",true);
check_true(!inserted,"day25 Jazzy Buffer itself rejects NaN translation");
Weizi out;
std::string on=capture_stdout([&](){
check_true(!duqu_xiaoche_weizi(b_nan,"map","base_link",0.0,out),"day25 NaN translation lookup returns false");
});
check_true(on.find("脏数据")!=std::string::npos||on.find("TF 断树/缺帧")!=std::string::npos,"day25 NaN translation safely diagnosed");
}

{
tf2_ros::Buffer b_ok(clock);
b_ok.setTransform(make_tf("map","base_link",1.25,-0.75,0.0,0.0,0.0,1.0,20),"test",true);
Weizi out;
check_true(!dengdai_tf_jiuxu(b_ok,"map","base_link",0.0,0,out),"day25 gate zuida_cishu=0 false");
check_true(!dengdai_tf_jiuxu(b_ok,"map","base_link",0.0,-2,out),"day25 gate zuida_cishu=-2 false");
std::string og=capture_stdout([&](){
check_true(dengdai_tf_jiuxu(b_ok,"map","base_link",0.0,3,out),"day25 gate succeeds on valid TF");
});
check_true(og.find("TF 就绪")!=std::string::npos,"day25 gate prints ready pose");
}

kexing_dengdai_haomiao(0);
kexing_dengdai_haomiao(-100);
check_true(true,"day25 interruptible sleep handles 0 and negative");

shangci_dayin=std::chrono::steady_clock::time_point::min();
auto fb=std::make_shared<Nav::Feedback>();
fb->distance_remaining=1.2f;
fb->number_of_recoveries=3;
std::string ofb=capture_stdout([&](){
jindu_huidiao(nullptr,fb);
});
check_true(ofb.find("Nav2自愈次数=3")!=std::string::npos,"day25 feedback logs recoveries");
fb->distance_remaining=std::numeric_limits<float>::quiet_NaN();
shangci_dayin=std::chrono::steady_clock::time_point::min();
std::string ofb_nan=capture_stdout([&](){
jindu_huidiao(nullptr,fb);
});
check_true(ofb_nan.find("异常")!=std::string::npos&&ofb_nan.find("Nav2自愈次数=3")!=std::string::npos,"day25 feedback NaN keeps recoveries");
}

int main() {
rclcpp::init(0,nullptr);
run_day23_tests();
run_day24_tests();
run_day25_tests();
rclcpp::shutdown();
std::cout<<"UNIT_TESTS: passed="<<g_passed<<" failed="<<g_failed<<std::endl;
return g_failed==0?0:1;
}
'''

    pieces = list(all_includes)
    pieces.append("namespace day23_ns {\n" + body23 + "\n}")
    pieces.append("namespace day24_ns {\n" + body24 + "\n}")
    pieces.append("namespace day25_ns {\n" + body25 + "\n}")
    pieces.append(harness)
    return "\n".join(pieces)


def run_edge_unit_tests(base_flags):
    print("\n[2/5] 极端边界条件自动化 C++17 单元测试（直接链接真实 ROS 2 Jazzy 库）")
    src = build_edge_test_source()
    bin_path = ROOT / "tests" / ".tmp_edge_tests"
    try:
        cmd = (
            ["g++"] + base_flags + [
                "-Werror",
                "-x", "c++", "-",
                "-o", str(bin_path),
                "-L/opt/ros/jazzy/lib",
                "-Wl,-rpath,/opt/ros/jazzy/lib",
                "-Wl,-rpath-link,/opt/ros/jazzy/lib",
                "-lrclcpp",
                "-lrclcpp_action",
                "-lrcl",
                "-lrmw",
                "-lrcutils",
                "-ltracetools",
                "-lrosidl_runtime_c",
                "-lrosidl_typesupport_cpp",
                "-ltf2",
                "-ltf2_ros",
                "-ltf2_msgs__rosidl_typesupport_cpp",
                "-lbuiltin_interfaces__rosidl_typesupport_cpp",
                "-lgeometry_msgs__rosidl_typesupport_cpp",
                "-lrcl_interfaces__rosidl_typesupport_cpp",
                "-lnav2_msgs__rosidl_typesupport_cpp",
            ]
        )
        res = subprocess.run(cmd, input=src, capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"单元测试编译失败:\n{res.stderr}")
        run = subprocess.run([str(bin_path)], capture_output=True, text=True)
        print("  " + run.stdout.strip().replace("\n", "\n  "))
        if run.stderr.strip():
            print("  STDERR:\n  " + run.stderr.strip().replace("\n", "\n  "))
        if run.returncode != 0:
            raise RuntimeError("单元测试存在失败用例")
    finally:
        if bin_path.exists():
            bin_path.unlink()


def run_yaml_checks():
    print("\n[3/5] Day 24 YAML 配置示例校验")
    import yaml
    text = (ROOT / "docs/day24_practice_guide.md").read_text(encoding="utf-8")
    blocks = [p.split(FENCE)[0] for p in text.split(FENCE + "yaml\n")[1:]]
    if not blocks:
        raise RuntimeError("未找到 Day 24 YAML 示例块")
    data = yaml.safe_load(blocks[0])
    assert "patrol_day24_node" in data, "YAML 根节点名必须是 patrol_day24_node"
    params = data["patrol_day24_node"]["ros__parameters"]
    assert isinstance(params["zonglunshu"], int) and 1 <= params["zonglunshu"] <= 100
    assert isinstance(params["chaoshi_miao"], int) and 5 <= params["chaoshi_miao"] <= 300
    assert isinstance(params["dayin_jiange"], float) and 0.2 <= params["dayin_jiange"] <= 10.0
    lx, ly = params["luxian_x"], params["luxian_y"]
    assert isinstance(lx, list) and isinstance(ly, list) and len(lx) > 0 and len(lx) == len(ly)
    print(f"  OK: patrol_params.yaml 结构合法，点数={len(lx)}")


def run_docs_and_html_checks():
    print("\n[4/5] Markdown 代码围栏与离线交互复习台校验")
    for md in sorted((ROOT / "docs").glob("*.md")):
        lines = md.read_text(encoding="utf-8").splitlines()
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
        if md.name.startswith(("day23", "day24", "day25")):
            raw = md.read_text(encoding="utf-8")
            for link in re.findall(r"\]\(([^)#]+)\)", raw):
                if link.startswith(("http://", "https://", "file://", "mailto:")):
                    continue
                target = (md.parent / link).resolve()
                if not target.exists():
                    raise RuntimeError(f"发现失效相对链接: {md.relative_to(ROOT)} -> {link}")
        print(f"  OK (fence/links): {md.relative_to(ROOT)}")

    hub = ROOT / "docs/day23_25_study_hub.html"
    if hub.exists():
        html = hub.read_text(encoding="utf-8")
        assert "http://" not in html and "https://" not in html, "离线复习台不应包含外部网络请求"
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
        js_tmp = ROOT / "tests" / ".tmp_hub_check.js"
        try:
            js_tmp.write_text(scripts[0], encoding="utf-8")
            chk_path = str(js_tmp)
            if node_bin.endswith(".exe"):
                chk_path = subprocess.check_output(["wslpath", "-w", str(js_tmp)], text=True).strip()
            res = subprocess.run([node_bin, "--check", chk_path], capture_output=True, text=True)
            if res.returncode != 0:
                raise RuntimeError(f"JS 语法校验失败:\n{res.stderr}")
            print("  OK (HTML/a11y/offline/JS): docs/day23_25_study_hub.html")
        finally:
            if js_tmp.exists():
                js_tmp.unlink()
    else:
        print("  SKIP: docs/day23_25_study_hub.html 尚未创建（第 2 轮深化创建）")


def run_privacy_scan():
    print("\n[5/5] 全仓隐私 / IP / 密钥脱敏扫描")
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
    for rel in res.stdout.splitlines():
        p = ROOT / rel
        if p.suffix not in exts or not p.is_file():
            continue
        if rel == "tests/run_all_checks.py":
            continue
        for lineno, line in enumerate(p.read_text(encoding="utf-8", errors="ignore").splitlines(), 1):
            for kind, pat in patterns:
                for m in pat.finditer(line):
                    val = m.group(0)
                    if kind == "ip" and val == "127.0.0.1" and (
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
    print(f"  OK: 未允许隐私/IP命中=0（白名单回环与 noreply 邮箱={allowed_count}）")


def main():
    base_flags = collect_jazzy_flags()
    run_syntax_checks(base_flags)
    run_edge_unit_tests(base_flags)
    run_yaml_checks()
    run_docs_and_html_checks()
    run_privacy_scan()
    print("\nALL_CHECKS_PASSED")


if __name__ == "__main__":
    main()
