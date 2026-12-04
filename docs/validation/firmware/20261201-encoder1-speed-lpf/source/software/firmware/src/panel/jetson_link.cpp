#include "panel/jetson_link.h"

#if JETSON_UART

#include <math.h>

#include "core/state.h"
#include "panel/cmd.h"
#include "remote/remote_control.h"

#if JETSON_FRAME_MODE == 1
#include "panel/jetson_frame.h"
#endif

namespace jetson_link {
namespace {

// ============================================================
// 一、外设/引脚映射（按 JETSON_UART 编译期选择，互斥）
// ============================================================
// 构造方式（依据已核实的核心源码，不是猜的）：
//   * STM32duino cores/arduino/WSerial.h:65-96 把 SERIAL_UART_INSTANCE 映射成 ENABLE_HWSERIALn、
//     再（同文件 :149/:174）映射成 HAVE_HWSERIALn；
//   * cores/arduino/HardwareSerial.cpp:37-71 只在 `#if defined(HAVE_HWSERIALn)` 下实例化
//     `HardwareSerial Serialn(USARTn)`；本板 variant_BLACK_F407ZX.h:238 的
//     SERIAL_UART_INSTANCE=1 ⇒ **只有 Serial1（= 通用 Serial 宏）有定义体**，
//     Serial2/Serial6 只有 extern 声明（HardwareSerial.h:204/216）→ 直接引用会链接失败。
//   * 因此这里统一用 `HardwareSerial(USARTx)` 显式构造（void* 外设构造，HardwareSerial.cpp:133），
//     并只在对应 JETSON_UART 宏下实例化，避免无用对象占 RAM；引脚在 begin() 里显式 setRx/setTx，
//     不依赖 pinmap 的“第一个出现”顺序。
//   * 重要坑：HardwareSerial 的 (rx, tx) 次序是**先 RX 后 TX**；setRx/setTx 也分别独立。
//
// 接线（车端 ↔ Jetson 40-pin，3.3V，必须共地，不接 VCC）：
//   车 TX → Jetson pin 10 (UART RX)；车 RX ← Jetson pin 8 (UART TX)。
//   USART2: RX=PA3（接 pin8）、TX=PA2（接 pin10）
//   USART6: RX=PC7（接 pin8）、TX=PC6（接 pin10）
//   USART1: RX=PA10（接 pin8）、TX=PA9（接 pin10）
// ============================================================
#if JETSON_UART == 2
// USART2: RX=PA3, TX=PA2（PA2 接 Jetson pin10，PA3 接 pin8）
// 板级证据 PeripheralPins_BLACK_F407ZX.c:207 {PA_2, USART2, AF7} / :225 {PA_3, USART2, AF7}。
// TMC2209 半双工 UART 也用过 USART2/PA2，但整段在 #if !TMC_STANDALONE_STEP_DIR 内，当前
// TMC_STANDALONE_STEP_DIR=1 ⇒ 不编译，无冲突（改成 TMC UART 模式时必须二选一）。
// **坑**：本板 variant 里 `PA3`/`PA2` 是 Arduino 数字脚号宏（PA3=PIN_A7，int），不是 PinName；
//   PinName 必须用带下划线的内核枚举名 `PA_3`/`PA_2`（PinNames.h），否则 constexpr 初始化报
//   “invalid conversion from 'int' to 'PinName'”。HardwareSerial 的 (rx,tx) 次序是先 RX 后 TX。
constexpr PinName kJetsonRxPin = PA_3;
constexpr PinName kJetsonTxPin = PA_2;
#define JETSON_UART_PERIPH USART2
#elif JETSON_UART == 6
// USART6: RX=PC7, TX=PC6（PC6 接 Jetson pin10，PC7 接 pin8）
// 板级证据 PeripheralPins_BLACK_F407ZX.c:211 {PC_6, USART6, AF8} / :229 {PC_7, USART6, AF8}；
// PC6 的 SDIO_D6 映射在同文件 :474 被注释 ⇒ 无 SDIO 冲突。
// 同上：PinName 用 PC_7/PC_6（不是 Arduino 数字脚号 PC7/PC6）。
constexpr PinName kJetsonRxPin = PC_7;
constexpr PinName kJetsonTxPin = PC_6;
#define JETSON_UART_PERIPH USART6
#elif JETSON_UART == 1
// USART1: RX=PA10, TX=PA9（PA9 接 Jetson pin10，PA10 接 pin8）
// 板级证据 PeripheralPins_BLACK_F407ZX.c:208 {PA_9, USART1, AF7} / :226 {PA_10, USART1, AF7}。
// 注意本板 variant SERIAL_UART_INSTANCE=1 ⇒ 内核通用 Serial/Serial1 也映射 USART1，但固件从不
// 调用通用 Serial.begin()，本实例是唯一在收发的 USART1；部分同类板 PA9/PA10 接板载 USB-TTL，需实物确认。
// 同上：PinName 用 PA_10/PA_9。
constexpr PinName kJetsonRxPin = PA_10;
constexpr PinName kJetsonTxPin = PA_9;
#define JETSON_UART_PERIPH USART1
#else
#error "JETSON_UART must be 0 (off), 2 (USART2 PA2/PA3), 6 (USART6 PC6/PC7) or 1 (USART1 PA9/PA10)"
#endif

// 仅在本宏下实例化（=0 时整段不编译）
HardwareSerial JetsonSerial(JETSON_UART_PERIPH);

// ============================================================
// 二、计数器与状态
// ============================================================
// 文本模式（FRAME_MODE=0）：txFrames_ = 已镜像字节数(B)，txDropped_ = 丢弃字节数(B)
// 二进制模式（FRAME_MODE=1）：txFrames_ = 成功入队帧数，txDropped_ = 整帧丢弃数
uint32_t txFrames_ = 0;
uint32_t txDropped_ = 0;
uint32_t txLineDropped_ = 0;
uint32_t rxFrames_ = 0;
uint32_t badLines_ = 0;

// ============================================================
// 三、RX 行缓冲（两种模式共用；语义与 panel::poll() 完全一致：48 B、超长整行丢弃）
// ============================================================
constexpr uint8_t RX_LINE_MAX = 48;
char rxLine[RX_LINE_MAX];
uint8_t rxLineLen = 0;
bool rxOverflow = false;

#if JETSON_FRAME_MODE == 0
// ============================================================
// 四（文本模式）、逐字节镜像
// ============================================================
// inDroppedLine：本行已发生过“发不出去”的丢弃 → 丢弃到行尾 '\n' 为止。
// 文本行在 txPushLine() 里以 '\n' 结尾，所以 '\n' 就是行边界；行首丢 ⇒ 整行干净丢弃。
bool inDroppedLine = false;

#else
// ============================================================
// 四（二进制模式）、非阻塞 TX 环形缓冲 + v1 帧组包
// ============================================================
// 与 BLE 的 txPushLine 同一思路：整帧原子入队；空间不足就丢整帧并计数，绝不阻塞控制环。
// 容量 256 B 可放 7 整帧（35 B/帧）；115200 下 25Hz 只需 875 B/s，正常远不会满。
constexpr uint16_t TX_RING = 256;
uint8_t txRing[TX_RING];
uint16_t txHead = 0;
uint16_t txTail = 0;
uint8_t txSeq = 0;

// flags bit0 fallen 闩锁：fallStopCount 增加 → 置 1；ST（estopCount 增加）或重启 → 清 0。
uint32_t fallCountSeen = 0;
uint32_t estopCountSeen = 0;
bool fallenLatched = false;

inline uint16_t txUsed() {
  return (uint16_t) ((txHead + TX_RING - txTail) % TX_RING);
}
inline uint16_t txFree() {
  return (uint16_t) (TX_RING - 1 - txUsed());  // 环形留一格，区分空/满
}
inline void ringPush(uint8_t b) {
  txRing[txHead] = b;
  txHead = (uint16_t) ((txHead + 1) % TX_RING);
}
inline uint8_t ringPop() {
  const uint8_t b = txRing[txTail];
  txTail = (uint16_t) ((txTail + 1) % TX_RING);
  return b;
}

// 数值 → 定点（饱和 + 四舍五入）
// float→整型越界是 UB，必须先钳再转；用可被 float 精确表示的安全边界，避免 INT32_MAX 舍入成 2^31。
int32_t satI32(float value) {
  if (!(value == value)) return 0;  // NaN 挡掉（不用 isfinite：主机回归里没有该声明）
  if (value >= 2.0e9f) return 2147483647;
  if (value <= -2.0e9f) return (-2147483647 - 1);
  return (int32_t) (value >= 0.0f ? value + 0.5f : value - 0.5f);
}
int16_t satI16(float value) {
  if (!(value == value)) return 0;
  if (value >= 32000.0f) return 32767;
  if (value <= -32000.0f) return -32768;
  return (int16_t) (value >= 0.0f ? value + 0.5f : value - 0.5f);
}

// payload 组包（字段顺序/缩放严格按 SPEC §6.3，见 jetson_frame.h 表）
void fillPayload(uint8_t * p) {
  noInterrupts();
  const int32_t enc1 = encoder1Count;
  const int32_t enc2 = encoder2Count;
  interrupts();

  jetson_frame::putU32(p + 0, (uint32_t) millis());                    // ms
  jetson_frame::putI32(p + 4, enc1);                                   // enc1 count
  jetson_frame::putI32(p + 8, enc2);                                   // enc2 count
  jetson_frame::putI32(p + 12, satI32(vehiclePosition * 100.0f));      // pos    0.01 count
  jetson_frame::putI16(p + 16, satI16(vehicleSpeed * 100.0f));         // speed  0.01 count/50ms
  jetson_frame::putI16(p + 18, satI16(pitch * 100.0f));                // pitch  0.01°
  jetson_frame::putI16(p + 20, satI16(gyroPitchRate * 100.0f));        // rate   0.01°/s
  jetson_frame::putI16(p + 22, satI16(targetBalanceAngle * 100.0f));   // target 0.01°
  jetson_frame::putI16(p + 24, satI16(finalBalanceOutput));            // hz     1 Hz（最终输出）

  // flags（SPEC §6.3 位定义）
  if (fallStopCount != fallCountSeen) {
    fallCountSeen = fallStopCount;
    fallenLatched = true;
  }
  if (estopCount != estopCountSeen) {
    estopCountSeen = estopCount;
    fallenLatched = false;  // ST 清倒地位（SPEC：“需 ST/重启清”）
  }
  uint16_t flags = 0;
  if (fallenLatched) flags |= (uint16_t) (1u << 0);
  const uint8_t trust = rawSpeedEncoderMode;
  flags |= (uint16_t) ((trust & 0x03u) << 1);
  if (remote::isActive()) flags |= (uint16_t) (1u << 3);           // ^/@ 手动通路占用中
  if (outerLoopAuthority < 0.2f) flags |= (uint16_t) (1u << 4);    // 大角度外环权限衰减
  if (fabsf(speedError) > 8.0f) flags |= (uint16_t) (1u << 5);     // 速度环角修正饱和
  jetson_frame::putU16(p + 26, flags);
}

void flushTx() {
  // 每圈尽量把环形缓冲推空；UART 发送缓冲满就立刻返回，不等待（控制环绝不阻塞）。
  while (txHead != txTail) {
    if (JetsonSerial.availableForWrite() <= 0) return;
    JetsonSerial.write(ringPop());
  }
}
#endif  // JETSON_FRAME_MODE

}  // namespace

// -------- 对外接口 --------

void begin() {
  // 重要：先显式指定引脚再 begin（HardwareSerial 的 (rx,tx) 次序是先 RX 后 TX，这里用 setRx/setTx 分开写，
  // 不会接反）。USART2/6/1 由 JETSON_UART 编译期选择，115200 8N1（HardwareSerial::begin 默认 SERIAL_8N1）。
  JetsonSerial.setRx(kJetsonRxPin);
  JetsonSerial.setTx(kJetsonTxPin);
  JetsonSerial.begin(JETSON_BAUD);

  rxLineLen = 0;
  rxOverflow = false;
  txFrames_ = 0;
  txDropped_ = 0;
  txLineDropped_ = 0;
  rxFrames_ = 0;
  badLines_ = 0;
#if JETSON_FRAME_MODE == 0
  inDroppedLine = false;
#else
  txHead = 0;
  txTail = 0;
  txSeq = 0;
  fallCountSeen = fallStopCount;
  estopCountSeen = estopCount;
  fallenLatched = false;
#endif
}

#if JETSON_FRAME_MODE == 0
void pushMirrorByte(uint8_t b) {
  if (inDroppedLine) {
    // 本行已决定整行丢弃：丢弃到行尾 '\n'，保持与接收端的行边界对齐。
    txDropped_++;
    if (b == '\n') inDroppedLine = false;
    return;
  }
  if (JetsonSerial.availableForWrite() <= 0) {
    // 发不出去：丢该字节并进入“丢本行剩余”状态（不等待、不阻塞控制环）。
    // 行首丢 ⇒ 该行一个字节都不会出现在 UART 上（干净整行丢弃）；行中途丢属极端降级（见头文件说明）。
    inDroppedLine = true;
    txDropped_++;
    txLineDropped_++;
    return;
  }
  JetsonSerial.write(b);
  txFrames_++;  // 文本模式：已镜像字节数(B)
}
#else
void sendFrame() {
  uint8_t payload[jetson_frame::PAYLOAD_LEN];
  fillPayload(payload);
  if (txFree() < jetson_frame::FRAME_LEN) {
    txDropped_++;  // 空间不足：丢整帧（绝不部分发送、绝不阻塞）
    return;
  }
  uint8_t frame[jetson_frame::FRAME_LEN];
  jetson_frame::encodeFrame(frame, txSeq, payload);
  txSeq++;  // u8 自然回绕
  for (uint8_t i = 0; i < jetson_frame::FRAME_LEN; ++i) ringPush(frame[i]);
  txFrames_++;
}
#endif

void poll() {
#if JETSON_FRAME_MODE == 1
  flushTx();
#endif
  // 单次最多消费 32 B（与 panel::poll 的 readBudget 一致）：115200 下文本命令远达不到，
  // 上限保证即使对端灌数据也不会在单圈里占用过长时间。
  uint8_t readBudget = 32;
  while (readBudget-- && JetsonSerial.available() > 0) {
    const char c = (char) JetsonSerial.read();
    if (c == '\n' || c == '\r') {
      if (!rxOverflow) {
        if (rxLineLen > 0) {
          // 复用 BLE 的同一套命令分发（ST/SP/MS/SV/EG/~/&/^/参数/?/! 语义完全一致）
          panel::handleLine(rxLine, rxLineLen);
          rxFrames_++;
        }
      } else {
        badLines_++;  // 超长整行丢弃（与 panel::poll 的 btCmdOverflow 行为一致）
      }
      rxOverflow = false;
      rxLineLen = 0;
    } else if (rxLineLen < (uint8_t) (sizeof(rxLine) - 1)) {
      rxLine[rxLineLen++] = c;
    } else {
      rxOverflow = true;
    }
  }
}

Counters counters() {
  Counters c;
  c.txFrames = txFrames_;
  c.txDropped = txDropped_;
  c.txLineDropped = txLineDropped_;
  c.rxFrames = rxFrames_;
  c.badLines = badLines_;
  return c;
}

}  // namespace jetson_link

#endif  // JETSON_UART
