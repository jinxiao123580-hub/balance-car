#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""确定性时序/顺序检查（batch3.1 固件，源码静态断言）：
  1) 故障路径统一走 driverFaultStop()（内部 EN 先断 → STEP 后停），不再手写"先 stop 后 trip"；
  2) 倒地分支同样走 driverFaultStop()；
  3) 电源故障闸门走 driverFaultStop(code)；
  4) driver_enable.cpp 的 driverFaultStop() 体内 trip 必须先于 stopBothMotors；
  5) 故障日志打印必须在 driverEnableStateChanged() 跳变守卫内（400Hz 不刷屏）。
用法: python tools/check_fault_order.py [.]
exit: 0 = 全部通过；1 = 有失败。"""
import os
import re
import sys

fw = sys.argv[1] if len(sys.argv) > 1 else "."
main = open(os.path.join(fw, "src/main.cpp"), encoding="utf-8", errors="replace").read()
drv = open(os.path.join(fw, "src/control/driver_enable.cpp"), encoding="utf-8", errors="replace").read()

checks = []


def check(cond, msg):
    checks.append((bool(cond), msg))


# 1) IMU 故障：必须用 driverFaultStop(IMU_COMM)，禁止旧顺序（裸 stop + 清故障 + 拉低 balanceOutput）
check("control::driverFaultStop(control::DRIVER_FAULT_IMU_COMM)" in main,
      "IMU 故障分支调用 driverFaultStop(IMU_COMM)")
check(not re.search(r"control::stopBothMotors\(\);\s*\n\s*clearControlOutputDiagnostics\(\);\s*\n\s*balanceOutput = 0\.0f;", main),
      "IMU 故障分支不再手写 stopBothMotors → clear → 清零 的旧顺序")

# 2) 倒地：driverFaultStop(FALL) 且不再有"先 stop 再 trip"
check("control::driverFaultStop(control::DRIVER_FAULT_FALL)" in main,
      "倒地分支调用 driverFaultStop(FALL)")
check(not re.search(r"control::stopBothMotors\(\);\s*\n\s*clearControlOutputDiagnostics\(\);\s*\n\s*fallStopCount\+\+", main),
      "倒地分支不再先 stopBothMotors 再 trip（顺序由 driverFaultStop 封装）")
check("control::driverFaultTrip(control::DRIVER_FAULT_FALL);" not in main,
      "倒地分支不绕过 driverFaultStop 直接 trip")

# 3) 电源故障闸门：driverFaultStop(code)
check("control::driverFaultStop(code)" in main, "电源故障闸门调用 driverFaultStop(code)")

# 4) driverFaultStop 函数体内顺序：driverFaultTrip 在 stopBothMotors 之前
m = re.search(r"void driverFaultStop\(DriverFault code\)\s*\{(.*?)\n\}", drv, re.S)
if not m:
    check(False, "找到 driverFaultStop() 实现")
else:
    body = m.group(1)
    idx_trip = body.find("driverFaultTrip(code);")
    idx_stop = body.find("control::stopBothMotors();")
    check(idx_trip >= 0 and idx_stop >= 0 and idx_trip < idx_stop,
          "driverFaultStop() 体内顺序 = driverFaultTrip(EN 先断) → stopBothMotors(STEP 后停)")

# 5) 故障日志只在跳变时打印
m2 = re.search(r'if \(control::driverEnableStateChanged\(\)\) \{\s*\n\s*BTSerial\.print\("FAULT EN=OFF code="\);', main)
check(m2 is not None, "FAULT 日志在 driverEnableStateChanged() 跳变守卫内（400Hz 不刷屏）")

print("==== batch3.1 fault-order checks ====")
fails = 0
for ok, msg in checks:
    print(("PASS  " if ok else "FAIL  ") + msg)
    if not ok:
        fails += 1
print(f"==== {len(checks) - fails} passed, {fails} failed ====")
sys.exit(0 if fails == 0 else 1)
