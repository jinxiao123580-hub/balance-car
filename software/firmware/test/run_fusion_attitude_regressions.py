"""Compile production Fusion as C and the actual BMI270 attitude adapter as C++."""
from pathlib import Path
import hashlib
import json
import re
import shutil
import subprocess

root = Path(__file__).resolve().parents[1]
repo = root.parents[1]
fixture = root / 'test/attitude_host'
lib = root / 'lib/Fusion'
out = repo / 'tmp/fusion-attitude-regressions'
out.mkdir(parents=True, exist_ok=True)
gcc = shutil.which('gcc') or r'C:\G++\mingw64\bin\gcc.exe'
gpp = shutil.which('g++') or r'C:\G++\mingw64\bin\g++.exe'

upstream = json.loads((lib / 'upstream.json').read_text(encoding='utf-8'))
for name, digest in upstream['files'].items():
    assert hashlib.sha256((lib/name).read_bytes()).hexdigest() == digest, name
assert hashlib.sha256((lib/'LICENSE.md').read_bytes()).hexdigest() == upstream['license_sha256']

obj = out / 'FusionAhrs.o'
subprocess.run([gcc, '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror',
                '-I'+str(lib/'src'), '-c', str(lib/'src/FusionAhrs.c'),
                '-o', str(obj)], check=True)
exe = out / 'fusion_attitude.exe'
subprocess.run([gpp, '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                '-I'+str(fixture), '-I'+str(root/'src'), '-I'+str(lib/'src'),
                str(root/'src/control/attitude.cpp'),
                str(fixture/'fusion_attitude_test.cpp'), str(obj), '-o', str(exe)], check=True)
result = subprocess.run([str(exe)], capture_output=True, text=True)
(out/'results.log').write_text(result.stdout+result.stderr, encoding='utf-8')
print(result.stdout)
summary = re.search(r'SUMMARY failures=(\d+) cases=(\d+)', result.stdout)
assert result.returncode == 0 and summary and summary.groups() == ('0', '17'), 'Fusion regression failed'
(out/'results.json').write_text(json.dumps({
    'upstream_commit': upstream['commit'], 'cases': 17, 'failures': 0,
    'attitude_sha256': hashlib.sha256((root/'src/control/attitude.cpp').read_bytes()).hexdigest(),
    'scope': 'host numerical scenarios, no physical plant or vehicle validation',
}, indent=2), encoding='utf-8')
print('PASS: production Fusion and adapter, 17 behavioral scenarios; upstream hashes verified')
