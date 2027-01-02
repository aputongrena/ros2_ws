#!/usr/bin/env python3
"""
ROS 2 Day 36-40 Nav2 / SLAM 进阶 C++17 模块自动化验收脚本
功能：
1. 使用 WSL GCC 13.3 + ROS 2 Jazzy 头文件路径，对 Day 36-40 全部头文件与实现执行
   `-std=c++17 -Wall -Wextra -Werror -pedantic` 零告警编译校验；
2. 以 `-O2` 编译并运行独立单元测试 `tests/day36_40_tests.cpp`（校验新增 >= 100 项断言且 0 失败，
   同时输出 Day 40 端到端基准 A*+RPP vs Hybrid A*+MPPI 微秒级 P50/P99 耗时）；
3. 加跑 ASan + UBSan（`-fsanitize=address,undefined -fno-omit-frame-pointer`）验证零内存错误/零 UB/零泄漏；
4. 校验纯离线零外链中文复习页 `docs/day36_40_study_hub.html`（零外链、无障碍、JS 语法）并做全仓隐私/IP扫描。
"""
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
INCLUDE_DIR = ROOT / "src/jazzy_cpp_smoke/include"
DEP_SRCS = [
    ROOT / "src/jazzy_cpp_smoke/src/day31_costmap.cpp",
    ROOT / "src/jazzy_cpp_smoke/src/day32_rpp_controller.cpp",
    ROOT / "src/jazzy_cpp_smoke/src/day33_se2_odom.cpp",
    ROOT / "src/jazzy_cpp_smoke/src/day34_behavior_tree.cpp",
    ROOT / "src/jazzy_cpp_smoke/src/day35_closed_loop_sim.cpp",
]
NEW_SRCS = [
    ROOT / "src/jazzy_cpp_smoke/src/day36_mppi_controller.cpp",
    ROOT / "src/jazzy_cpp_smoke/src/day37_hybrid_astar.cpp",
    ROOT / "src/jazzy_cpp_smoke/src/day38_pose_graph.cpp",
    ROOT / "src/jazzy_cpp_smoke/src/day39_plugin_param_manager.cpp",
    ROOT / "src/jazzy_cpp_smoke/src/day40_benchmark_suite.cpp",
]
TEST_SRC = ROOT / "tests/day36_40_tests.cpp"
STRICT_FLAGS = ["-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic"]


def collect_jazzy_includes():
    inc_root = Path("/opt/ros/jazzy/include")
    if not inc_root.is_dir():
        raise RuntimeError("未检测到 /opt/ros/jazzy/include，请在 WSL ROS 2 Jazzy 环境中运行")
    incs = []
    for d in sorted(inc_root.iterdir()):
        if d.is_dir():
            incs.extend(["-isystem", str(d)])
    return incs


def run_strict_compile_check(jazzy_incs):
    print("\n[1/4] GCC 13.3 + ROS 2 Jazzy 零告警严格编译校验 (-Wall -Wextra -Werror -pedantic)")
    for src in NEW_SRCS + [TEST_SRC]:
        cmd = ["g++"] + STRICT_FLAGS + ["-I", str(INCLUDE_DIR)] + jazzy_incs + ["-fsyntax-only", str(src)]
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"严格编译失败: {src.relative_to(ROOT)}\n{res.stderr}")
        print(f"  OK (-Werror -pedantic): {src.relative_to(ROOT)}")


def run_unit_tests():
    print("\n[2/4] Day 36-40 独立 C++17 单元测试与 -O2 基准计时（要求新增 >= 100 项断言）")
    bin_path = ROOT / "tests" / ".tmp_day36_40_tests"
    try:
        cmd = (
            ["g++"]
            + STRICT_FLAGS
            + ["-O2", "-I", str(INCLUDE_DIR)]
            + [str(p) for p in DEP_SRCS + NEW_SRCS]
            + [str(TEST_SRC), "-lpthread", "-o", str(bin_path)]
        )
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"单元测试编译失败:\n{res.stderr}")
        run = subprocess.run([str(bin_path)], capture_output=True, text=True)
        print("  " + run.stdout.strip().replace("\n", "\n  "))
        if run.stderr.strip():
            print("  STDERR:\n  " + run.stderr.strip().replace("\n", "\n  "))
        if run.returncode != 0:
            raise RuntimeError("单元测试存在失败用例")
        m = re.search(r"passed=(\d+)\s+failed=(\d+)", run.stdout)
        if not m or int(m.group(2)) != 0 or int(m.group(1)) < 100:
            raise RuntimeError(f"断言数量或通过率不达标（要求 >=100 且 failed=0）: {run.stdout.strip()}")
    finally:
        if bin_path.exists():
            bin_path.unlink()


def run_asan_ubsan_tests():
    print("\n[3/4] Day 36-40 ASan / UBSan 内存与未定义行为检测")
    bin_path = ROOT / "tests" / ".tmp_day36_40_asan"
    try:
        cmd = (
            ["g++"]
            + STRICT_FLAGS
            + [
                "-O1",
                "-g",
                "-fno-omit-frame-pointer",
                "-fsanitize=address,undefined",
                "-I",
                str(INCLUDE_DIR),
            ]
            + [str(p) for p in DEP_SRCS + NEW_SRCS]
            + [str(TEST_SRC), "-lpthread", "-o", str(bin_path)]
        )
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"ASan/UBSan 编译失败:\n{res.stderr}")
        run = subprocess.run([str(bin_path)], capture_output=True, text=True)
        tail = run.stdout.strip().splitlines()[-1] if run.stdout.strip() else ""
        print("  " + tail)
        if run.stderr.strip():
            raise RuntimeError(f"ASan/UBSan 报告异常:\n{run.stderr}")
        if run.returncode != 0:
            raise RuntimeError("ASan/UBSan 运行失败")
        print("  OK: ASan + UBSan 零报错、零泄漏、零未定义行为")
    finally:
        if bin_path.exists():
            bin_path.unlink()


def run_html_and_privacy_checks():
    print("\n[4/4] 离线学习复盘页校验与全仓隐私 / IP / 密钥脱敏扫描")
    hub = ROOT / "docs/day36_40_study_hub.html"
    if not hub.exists():
        raise RuntimeError("缺少 docs/day36_40_study_hub.html")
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
    js_tmp = ROOT / "tests" / ".tmp_d36_40_hub_check.js"
    try:
        js_tmp.write_text(scripts[0], encoding="utf-8")
        chk_path = str(js_tmp)
        if node_bin.endswith(".exe"):
            chk_path = subprocess.check_output(["wslpath", "-w", str(js_tmp)], text=True).strip()
        res = subprocess.run([node_bin, "--check", chk_path], capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"JS 语法校验失败:\n{res.stderr}")
        print("  OK (HTML/a11y/offline/JS): docs/day36_40_study_hub.html")
    finally:
        if js_tmp.exists():
            js_tmp.unlink()

    res = subprocess.run(
        ["git", "-C", str(ROOT), "ls-files", "--cached", "--others", "--exclude-standard"],
        capture_output=True, text=True, check=True,
    )
    exts = {".md", ".cpp", ".hpp", ".h", ".py", ".yaml", ".yml", ".xml", ".txt", ".urdf", ".html", ".js"}
    patterns = [
        ("ip", re.compile(r"\b(?:[0-9]{1,3}\.){3}[0-9]{1,3}\b")),
        ("token", re.compile("ghp" + r"_[A-Za-z0-9]{20,}|github_pat" + r"_[A-Za-z0-9_]{20,}|sk" + r"-[A-Za-z0-9]{20,}|AKIA[0-9A-Z]{16}")),
        ("key", re.compile("BEGIN (?:RSA|OPENSSH|EC|PRIVATE)")),
        ("local_path", re.compile("C:" + r"\\Users\\|/ho" + r"me/[A-Za-z0-9_-]+|\b" + "127" + "09\b")),
        ("email", re.compile(r"[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}")),
    ]
    unexpected = []
    allowed_count = 0
    loopback_ip = ".".join(["127", "0", "0", "1"])
    skip_scripts = {
        "tests/run_all_checks.py",
        "tests/run_day26_30_checks.py",
        "tests/run_day31_35_checks.py",
        "tests/run_day36_40_checks.py",
    }
    for rel in res.stdout.splitlines():
        p = ROOT / rel
        if p.suffix not in exts or not p.is_file():
            continue
        if rel in skip_scripts:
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
    jazzy_incs = collect_jazzy_includes()
    run_strict_compile_check(jazzy_incs)
    run_unit_tests()
    run_asan_ubsan_tests()
    run_html_and_privacy_checks()
    print("\nDAY36_40_ALL_CHECKS_PASSED")


if __name__ == "__main__":
    main()
