#pragma once
// ============================================================
// panel/jetson_frame.h —— 协议 v1 二进制遥测帧的纯函数编解码（CRC16 / 打包 / 校验）
//
// 为什么单独一个头：本文件**不依赖 Arduino / 不依赖任何全局状态**，
//   因此可以在主机上用 g++ 直接编译做回环单测（CRC 与样例帧编解码往返），
//   设备端 panel/jetson_link.cpp 只负责取数、打包 payload、入队发送。
//
// 帧结构（docs/ros/ROS-INTEGRATION-SPEC.md §6.3，小端）：
//   偏移 0   : 0xAA            帧头 1
//   偏移 1   : 0x55            帧头 2
//   偏移 2   : ver = 0x01      协议版本
//   偏移 3   : len = 28        payload 字节数（上限 64，留扩展）
//   偏移 4   : seq             u8 回绕帧序号
//   偏移 5..32: payload(28 B)  字段表见下
//   偏移 33..34: crc16         小端 u16，CRC16-CCITT-FALSE，覆盖 ver,len,seq,payload（offset 2..32，共 31 B）
// 帧总长 35 B。
//
// payload 字段表（SPEC §6.3，"<IiiihhhhhH"）：
//   偏移 0  u32 ms          设备毫秒
//   偏移 4  i32 enc1        编码器1 累计 count
//   偏移 8  i32 enc2        编码器2 累计 count
//   偏移 12 i32 pos         0.01 count（D 帧列 23 vehiclePosition ×100）
//   偏移 16 i16 speed       0.01 count/50ms（D 帧列 17 vehicleSpeed ×100）
//   偏移 18 i16 pitch       0.01°（D 帧列 2）
//   偏移 20 i16 pitch_rate  0.01°/s（D 帧列 3 gyroPitchRate）
//   偏移 22 i16 target      0.01°（D 帧列 4 targetBalanceAngle）
//   偏移 24 i16 hz          1 Hz（D 帧列 15 finalBalanceOutput）
//   偏移 26 u16 flags       位图，见 SPEC §6.3 flags 位定义
// ============================================================
#include <stdint.h>
#include <string.h>

namespace jetson_frame {

constexpr uint8_t FRAME_VER = 0x01;
constexpr uint8_t PAYLOAD_LEN = 28;
constexpr uint8_t FRAME_LEN = 35;
constexpr uint8_t HEAD0 = 0xAA;
constexpr uint8_t HEAD1 = 0x55;

// crc16CcittFalse —— CRC16-CCITT-FALSE（多项式 0x1021，初值 0xFFFF，不反射、无结束异或）。
// 参数: data/len = 待校验字节；返回: 16 位 CRC。边界: len 为 0 时返回初值 0xFFFF。
// 标准校验值: crc16CcittFalse("123456789", 9) == 0x29B1（主机单测里断言这个值）。
inline uint16_t crc16CcittFalse(const uint8_t * data, uint16_t len) {
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < len; ++i) {
    crc ^= (uint16_t) data[i] << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000u) ? (uint16_t) ((crc << 1) ^ 0x1021u) : (uint16_t) (crc << 1);
    }
  }
  return crc;
}

// 小端打包辅助（payload 字段顺序固定，见文件头表）
inline void putU16(uint8_t * p, uint16_t v) {
  p[0] = (uint8_t) (v & 0xFFu);
  p[1] = (uint8_t) ((v >> 8) & 0xFFu);
}
inline void putU32(uint8_t * p, uint32_t v) {
  p[0] = (uint8_t) (v & 0xFFu);
  p[1] = (uint8_t) ((v >> 8) & 0xFFu);
  p[2] = (uint8_t) ((v >> 16) & 0xFFu);
  p[3] = (uint8_t) ((v >> 24) & 0xFFu);
}
inline void putI16(uint8_t * p, int16_t v) {
  putU16(p, (uint16_t) v);
}
inline void putI32(uint8_t * p, int32_t v) {
  putU32(p, (uint32_t) v);
}

// encodeFrame —— 把 payload 封装成 35 B 完整帧（含两个帧头与 CRC）。
// 参数: out 至少 FRAME_LEN 字节；seq 帧序号；payload 至少 PAYLOAD_LEN 字节。
// 返回: void。边界: 不做任何等待/IO，纯内存操作。
inline void encodeFrame(uint8_t * out, uint8_t seq, const uint8_t * payload) {
  out[0] = HEAD0;
  out[1] = HEAD1;
  out[2] = FRAME_VER;
  out[3] = PAYLOAD_LEN;
  out[4] = seq;
  memcpy(out + 5, payload, PAYLOAD_LEN);
  // CRC 覆盖 ver,len,seq,payload 共 3+28 = 31 B（offset 2..32）
  const uint16_t crc = crc16CcittFalse(out + 2, (uint16_t) (3 + PAYLOAD_LEN));
  out[FRAME_LEN - 2] = (uint8_t) (crc & 0xFFu);         // 低字节在前（小端）
  out[FRAME_LEN - 1] = (uint8_t) ((crc >> 8) & 0xFFu);  // 高字节在后
}

// decodeFrame —— 校验并拆出 payload/seq（主机单测与 Jetson 侧参考解析同构）。
// 参数: in 至少 FRAME_LEN 字节；payloadOut/seqOut 可为 nullptr（不关心时）。
// 返回: true = 帧头/版本/长度/CRC 全部通过；false = 不是本协议帧或已损坏。
inline bool decodeFrame(const uint8_t * in, uint8_t * payloadOut, uint8_t * seqOut) {
  if (in[0] != HEAD0 || in[1] != HEAD1) return false;
  if (in[2] != FRAME_VER || in[3] != PAYLOAD_LEN) return false;
  const uint16_t crc = crc16CcittFalse(in + 2, (uint16_t) (3 + PAYLOAD_LEN));
  const uint16_t got = (uint16_t) (in[FRAME_LEN - 2] | ((uint16_t) in[FRAME_LEN - 1] << 8));
  if (crc != got) return false;
  if (payloadOut != nullptr) memcpy(payloadOut, in + 5, PAYLOAD_LEN);
  if (seqOut != nullptr) * seqOut = in[4];
  return true;
}

}  // namespace jetson_frame
