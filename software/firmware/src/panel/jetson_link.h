#pragma once
// ============================================================
// panel/jetson_link.{h,cpp} —— Jetson 有线串口（第二条串口）
//
// 规格: docs/ros/ROS-INTEGRATION-SPEC.md §5.3 B1 / §5.6 / §6
// 编译开关（core/cfg.h）:
//   JETSON_UART       : 0=关闭（默认）/ 2=USART2 PA2,TX PA3,RX / 6=USART6 PC6,PC7 / 1=USART1 PA9,PA10
//   JETSON_FRAME_MODE : 0=D/G 文本帧镜像（默认，Jetson 现成 R1 桥接包直接可用）/ 1=协议 v1 二进制帧 25Hz
// 两者都为 0（默认）时本文件展开为空：默认 env 与 `-e wsc` 的代码/体积逐字节不变。
//
// 一、两种帧模式（编译期互斥，同一时刻只能一种）
//   模式 0（文本，默认）：本模块不组帧，只在 telemetry.cpp 的 flushTelemetryTx() 出口
//     **逐字节镜像** BLE 正在写出的同一个字节（D 帧 1Hz/74 列、G 帧 4Hz/8 列、命令回显、`?` 回复）。
//     UART 上的字节流与 BLE 完全一致（行尾也相同，不做任何改写/重新格式化），
//     Jetson 侧 balance_car_bridge（R1）按行解析，零代码改动即可用。
//   模式 1（二进制）：本模块自己组 SPEC §6.3 的 v1 帧（0xAA 0x55 | ver | len | seq | payload | crc16，
//     35 B），默认 25Hz（100Hz 外环内 ÷4），独立非阻塞环形缓冲，写不进就丢整帧并计数。
//   **互斥断言**：文本字节与二进制帧绝不能同时出现在同一 UART 上，否则 Jetson 解析器会混乱；
//   两条通路分别在 JETSON_FRAME_MODE==0 / ==1 下编译，编译期即互斥（见 cfg.h 的 #error 兜底）。
//
// 二、RX（两种模式相同）
//   文本命令行 → panel::handleLine()（与 BLE 同一命令集：ST / SP / ~id,delta / ? / 参数…），
//   因此 Jetson 可以直接复用现有固件命令语义，无需新协议。
//
// 三、仲裁（重要，接线前必读）
//   * 固件**不做仲裁**：Jetson 与 BLE 的命令都直接进同一个 panel::handleLine()；
//   * **同一时间只应有一路在发运动命令**（SP / ^ / ~）。两路同时发运动命令时以“后到者”为准；
//   * 后续正式仲裁策略见 SPEC §6（以及 §5.7 的 SP 链路超时看门狗：N ms 无新 SP → speedCmd=0）。
//
// 四、与 BLE 的关系
//   * 不碰 BTSerial / USART3 / D/G 帧格式 / 800 B/s 预算；文本模式只是在同一出口旁路复制字节。
//   * 文本模式下 Jetson 也能看到 BLE 的事件回显（`SP ok`/`ERR…`），便于联调；R1 桥接包会把
//     非 D/G 行当 echo 统计（不参与遥测）。
// ============================================================
#include <Arduino.h>

#include "core/cfg.h"

#if JETSON_UART

namespace jetson_link {

#if JETSON_FRAME_MODE == 0
// pushMirrorByte —— 文本模式：把 BLE 出口正在写出的**同一个字节**镜像到本串口。
// 调用者: telemetry.cpp flushTelemetryTx()（BTSerial.write 的紧邻下一行）。
// 返回: void。边界:
//   * 无缓冲、无等待：availableForWrite()==0 时丢该字节并置 inDroppedLine，
//     本行剩余字节（直到 '\n'）全部丢弃（txDropped/txLineDropped++）——
//     绝不阻塞控制环；行首就发不出去时等于整行干净丢弃，不会推出半行毒化 Jetson 解析器；
//   * 行中途才发不出去（极端情况，UART2 256B TX 缓冲排空只需约 22ms）会留下半行前缀，
//     接收端把它与下一行拼成一条坏行后自行重新同步，属可接受降级（已计入 txLineDropped）。
void pushMirrorByte(uint8_t b);
#else
// sendFrame() —— 二进制模式：组一帧 v1 遥测并整帧入队（非阻塞，绝不等待/部分发送）。
// 调用者: main.cpp 的 100Hz 外环分支按 FRAME_DIVIDER_100HZ 分频（默认 25Hz）。
void sendFrame();

// 100Hz 外环内的分频数：÷4 = 25Hz 默认（÷2=50Hz、÷5=20Hz，均在上限 20~50Hz 内）。
constexpr uint8_t FRAME_DIVIDER_100HZ = 4;
#endif

// begin() —— 初始化串口（115200 8N1），清缓冲/计数。调用者: main.cpp setup() 一次。
// 边界: 只做 begin + 清状态，不等待（无 delay），不影响控制环启动时序。
void begin();

// poll() —— 每圈调用（main.cpp loop() 里紧邻 panel::poll()）。
// 作用: ① 二进制模式下把 TX 环形缓冲能发的帧推给 UART（非阻塞）；② 最多读 32 B 拼文本行 →
//       panel::handleLine()。边界: 绝不等待 UART；超长行（≥47 字符）整行丢弃并计 badLines。
void poll();

// 计数器（供 `!` 诊断读取；两种模式共用一个结构，语义按模式区分）：
//   FRAME_MODE=0 文本：txFrames=已镜像字节数(B)、txDropped=丢弃字节数(B)、txLineDropped=整行丢弃数
//   FRAME_MODE=1 二进制：txFrames=成功入队帧数、txDropped=整帧丢弃数、txLineDropped=0
//   rxFrames / badLines 两种模式相同：已分发命令行数 / 超长整行丢弃行数。
struct Counters {
  uint32_t txFrames;
  uint32_t txDropped;
  uint32_t txLineDropped;
  uint32_t rxFrames;
  uint32_t badLines;
};
Counters counters();

}  // namespace jetson_link

#endif  // JETSON_UART
