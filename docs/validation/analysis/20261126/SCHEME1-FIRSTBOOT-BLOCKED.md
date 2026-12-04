# scheme 1（Wangshucai 串级迁移）烧录 + 首启安全核对 — BLOCKED（硬件不在线）

- 时间：2026-11-26 15:42–15:50（本地）；执行：wsc-flash（fixer）
- 工程：`D:\AI项目总库\02_机器人与机械工程\PlatformIO项目\pinghengche\balance-car-showcase`
- 结论：**编译通过且体积与预期逐字节一致；烧录失败（ST-Link 不在线）；未连 BLE、未发任何命令。**
  首启核对（`?` / `!` / 10s 遥测）全部未做，因为步 2 依赖"车上是 scheme 1"这个前提，而车没烧进去。

---

## 1. 编译：PASS（体积与 brief 预期完全一致）

命令：`pio run -d software/firmware -e wsc`（env `wsc` = `-DCONTROL_SCHEME=1`）

```
RAM:   [=         ]   6.4% (used 8452 bytes from 131072 bytes)
Flash: [=         ]   8.8% (used 92776 bytes from 1048576 bytes)
wsc            SUCCESS   00:00:12.603
```

- 预期 Flash≈92776 / RAM≈8452 → **实测 92776 / 8452，完全吻合**（说明 wsc env 的 scheme 1 代码就是预期那一版）。
- 产物：`C:\Users\10905\.platformio\build\pinghengche\wsc\firmware.elf`（已在构建目录，ST-Link 接上后重跑 upload 即可，无需再等编译）。

## 2. 烧录：FAIL（Blocking）

命令：`pio run -d software/firmware -e wsc -t upload`

```
Uploading C:\Users\10905\.platformio\build\pinghengche\wsc\firmware.elf
xPack Open On-Chip Debugger 0.12.0-01004-g9ea7f3d64-dirty
hla_swd
Error: open failed
in procedure 'program'
** OpenOCD init failed **
shutdown command invoked
*** [upload] Error 1
```

复现 2 次（15:44、15:45），同一 `Error: open failed`。原始日志：`wsc_upload_20261126_1545.log`。

无 `Programming Finished` / `Verified OK`。**车上的固件没有变。**

### 旁证（PC 侧硬件枚举，均为只读）
- 无 ST-Link：`Get-PnpDevice -PresentOnly` 共 23 个 USB 设备，**无 VID_0483 / 无 ST-Link/STM32 名称**（只有键鼠、集线器、摄像头、Intel 蓝牙等）。
- 无虚拟串口：`Win32_SerialPort` 与 `[System.IO.Ports.SerialPort]::GetPortNames()` 均返回空（无 COMx）。
- 无 BLE 占用：无 `ble_tune_panel` / python 进程在跑（14:22 那个面板 PID 26936/29252 已不在）。
- 车未广播：10s 被动扫描（**只扫不连**）共 23 个设备，`E1:6F:42:A7:FF:36` / 名字含 JDY 的 **0 个** → 车大概率没上电或没广播。
  日志：`wsc_blescan_20261126_1547.log`（TARGET_FOUND False / JDY_NAME_FOUND []）。

## 3. 未执行 / 未触碰

- 未连 BLE、未发 `?` `!` `ST` `SP` `K` 或任何运动命令（`G`/`^`/`J`/`MS` 一律未发）。
- 未改任何参数；未杀任何进程；未抢 BLE。
- 物理前提 1（人手扶住/垫起）**无法从本机确认**，本机也没有任何摄像头/传感器证据 → 按 brief 不冒险。
- 首启遥测统计表（pitch 均值/p2p/稳态 Δ、pos 变化、自走/振荡判定、是否触发 ST）**全部为空**，因无 scheme 1 数据可抓。

## 4. 续跑前置（全部满足才能开测）

1. ST-Link（或板载 SWD 调试器）USB 插回本机 —— 判据：设备管理器出现 VID_0483，或 upload 不再报 `Error: open failed`。
2. 车已上电、JDY-23 广播可见（判据：扫描到 `E1:6F:42:A7:FF:36`；当前扫不到）。
3. **用户确认已用手扶住 / 轮子垫起架空** —— 不可省：scheme 1 `Kd=0`（`WSC_BALANCE_KD=0`），
   角度环 `Angle_PWM = 350*(pitch − O)`，1° 偏差 = 350 PWM ≈ **910 Hz** STEP，输出限幅 `±5000 PWM`
   （≈±13000 Hz，再由面板 `L` 默认 1750 Hz 截顶）。车若倒在 20° 上电，第一拍就是**满速**。
4. 用户面板/调参脚本不得占用 BLE（当前空闲）。

## 5. 续跑命令（按顺序，一条一条来）

```bat
set PIO=C:\Users\10905\.platformio\penv\Scripts\pio.exe
set PY=C:\Users\10905\miniconda3\envs\kalman_ble\python.exe
set PROJ=D:\AI项目总库\02_机器人与机械工程\PlatformIO项目\pinghengche\balance-car-showcase
set DIR=%PROJ%\docs\validation\analysis\20261126

"%PIO%" run -d %PROJ%\software\firmware -e wsc -t upload
:: 必须看到 Programming Finished + Verified OK，然后等 3s

"%PY%" %PROJ%\software\analysis\ble_send.py --cmd "?" --cmd "!" --listen 0
:: 先只回读，不发 SP/^/J/MS
```

## 6. 待 lead 裁决的两个口径

1. **brief 内部矛盾**：步 4 说收尾 `K 0`，步 5 又说"K 不用改，不要动"。
   代码事实：scheme 1 的控制输出完全由 `scheme_wsc::update()` 覆盖（`balance.cpp:233-248`），
   速度环用它自己内部的 `s_encoder/s_integral`，**不读面板 `K`**；面板 `K`(speedKp) 只喂给被覆盖的 cascade 通路。
   → 建议：**K 保持原值不动**（按步 5）。
2. **`?` 里 scheme 1 真正生效的参数只有两个**：`O`（作 ZHONGZHI 平衡点）与 `L`（`BALANCE_OUTPUT_LIMIT_HZ` 最终限幅）。
   `P/D/K/I/N/X/MS/SP` 在 scheme 1 下不参与控制（`SP` 仅作为 Movement 前馈，静止=0 时无影响）。
   首启判据 `|pitch−O|` 里的 O 必须用本次 `?` 回读值，不能用历史值（O 每次上电掉回闪存值，历史可漂 1.25°）。

## 7. 本目录新增文件

- `SCHEME1-FIRSTBOOT-BLOCKED.md`（本文件）
- `wsc_upload_20261126_1545.log`（upload 原始输出，含 `Error: open failed`）
- `wsc_blescan_20261126_1547.log`（10s 被动扫描，TARGET_FOUND False）
