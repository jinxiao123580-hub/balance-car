#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""编译并运行 batch3.1 主机纯逻辑故障注入测试（g++，无 HAL）。
用法: python test/run_batch3_host_tests.py [firmware_dir]
输出: 编译命令、编译/运行日志、exit code（0=全过）。"""
import os
import shutil
import subprocess
import sys

fw = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.abspath(".")
src = os.path.join(fw, "src")
test = os.path.join(fw, "test", "batch3_host", "batch3_logic_test.cpp")
outdir = os.path.join(fw, "test", "batch3_host", "build")
os.makedirs(outdir, exist_ok=True)

gxx = shutil.which("g++") or shutil.which("g++-13") or shutil.which("g++-12")
if not gxx:
    print("FAIL: g++ not found")
    sys.exit(2)
exe = os.path.join(outdir, "batch3_logic_test.exe")
cmd = [gxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-I", src, test, "-o", exe]
print("BUILD:", " ".join(cmd))
build = subprocess.run(cmd, capture_output=True)
print(build.stdout.decode("utf-8", "replace"), end="")
print(build.stderr.decode("utf-8", "replace"), end="")
if build.returncode != 0:
    print(f"BUILD FAILED exit={build.returncode}")
    sys.exit(build.returncode)
run = subprocess.run([exe], capture_output=True)
print(run.stdout.decode("utf-8", "replace"), end="")
print(run.stderr.decode("utf-8", "replace"), end="")
print(f"TEST EXIT CODE = {run.returncode}")
sys.exit(run.returncode)
