"""Compile real attitude.cpp; compare pre-change snapshot and the current estimator."""
from pathlib import Path
import re
import subprocess
import sys
import json
import hashlib

root = Path(__file__).resolve().parents[1]
project = root.parents[1]
fixture = root / 'test/attitude_host'
build = project / 'tmp/attitude-guard-regressions'
build.mkdir(parents=True, exist_ok=True)
# 场景数：原 13 例 + 2026-11-29 加速度模长判据低通新增 3 例（振动 / DC 线性加速度 / 振动下零偏学习）
expected_cases = 16
versions = {'current': root / 'src'}
before = project / 'tmp/imu-minimal-before'
if before.exists():
    versions = {'before': before, **versions}
results = {}
for name, source in versions.items():
    exe = build / (name + '.exe')
    flags = ['-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
             '-I' + str(fixture), '-I' + str(source), '-I' + str(root / 'src')]
    # 低通状态复位钩子只有当前源码提供；历史快照没有该符号，不能定义此宏（否则链接失败）。
    # 历史快照仍跑同一套 16 例：新用例在旧逻辑下失败正是"用例有判别力"的证据。
    if name == 'current':
        flags.append('-DACCEL_MAG_LPF_HOST_TEST_HOOK')
    subprocess.run(['g++', *flags,
                    str(source / 'control/attitude.cpp'),
                    str(fixture / 'attitude_guard_test.cpp'), '-o', str(exe)], check=True)
    result = subprocess.run([str(exe)], capture_output=True, text=True,
                            encoding='utf-8', errors='replace')
    (build / (name + '.log')).write_text(result.stdout + result.stderr, encoding='utf-8')
    print(name + ':\n' + result.stdout)
    summary = re.search(r'SUMMARY failures=(\d+) cases=(\d+)', result.stdout)
    results[name] = {
        'exit_code': result.returncode,
        'failures': int(summary.group(1)) if summary else None,
        'cases': int(summary.group(2)) if summary else None,
        'source_sha256': hashlib.sha256((source / 'control/attitude.cpp').read_bytes()).hexdigest(),
    }
(build / 'results.json').write_text(json.dumps(results, indent=2), encoding='utf-8')
current = results['current']
if current['exit_code']:
    raise SystemExit('current estimator regression failed')
if current['failures'] != 0 or current['cases'] != expected_cases:
    raise SystemExit('current SUMMARY mismatch: expected 0 failures / '
                     f"{expected_cases} cases, got {current['failures']} / {current['cases']}")
if 'before' in results and not results['before']['exit_code']:
    raise SystemExit('old defects were not reproduced')
print(f'PASS: current actual source passed {expected_cases} scenarios; pre-change failures reproduced')
