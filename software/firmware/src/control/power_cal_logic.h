#pragma once
// ============================================================
// control/power_cal_logic.h — 校准记录/槽位扫描的纯逻辑（无 Arduino/HAL 依赖，可在主机单元测试）
//
// 为什么要抽出来：原先 load 只扫前 512 槽、save 扫全部 4096 槽，第 513 次保存后重启会加载
// 陈旧校准（Codex 复核项 1）。现在读写共用 CAL_SLOT_COUNT 与同一套 recordValid，主机测试可直接
// 用 uint32_t 数组模拟 flash（含半写坏槽、旧版本记录、511/512/513 边界）注入验证。
//
// 记录布局（32B = 8 字，4 字节对齐、无填充）：
//   magic(4) / version|words(4) / seq(4) / voltRatio(4) / zeroVolt(4) / voltPerAmp(4) / reserved(4) / crc(4)
// crc 覆盖前 28B（IEEE 802.3 反射多项式 0xEDB88320）。
// ============================================================
#include <cstdint>
#include <cstring>

namespace power {

// CAL_MAGIC = "BCAL"（小端字节 'B','C','A','L' → 0x4C414342）。
constexpr uint32_t CAL_MAGIC = 0x4C414342u;
// 格式版本：v2 = batch3.1 分压 115/15。**旧 v1（ratio=6.0）记录必须失效**，不能当同硬件校准加载。
constexpr uint16_t CAL_VERSION = 2u;
// 每条记录 8 个 32bit 字 = 32B。
constexpr uint32_t CAL_WORDS_PER_RECORD = 8u;
// 读写统一槽位范围：只用扇区前 512 槽（16KB）。load/save 都必须遵守，禁止写第 512 号槽（0-based）。
constexpr uint32_t CAL_SLOT_COUNT = 512u;
// 擦除态字（NOR flash 擦后全 1）。
constexpr uint32_t CAL_ERASED_WORD = 0xFFFFFFFFu;

struct CalRecord {
  uint32_t magic;
  uint16_t version;
  uint16_t words;      // 本记录 32bit 字数（=8）
  uint32_t seq;
  float voltRatio;     // 电压分压比（batch3.1 标称 7.6666667）
  float zeroVolt;      // 电流零点（V，已知参考电流法标定；不是"ED 下的假零"）
  float voltPerAmp;    // 电流增益（V/A，标称 0.200）
  uint32_t reserved;
  uint32_t crc;        // 覆盖前 28B
};
static_assert(sizeof(CalRecord) == CAL_WORDS_PER_RECORD * 4u, "CalRecord 必须是 32B(8 字)");

// calCrc32 — IEEE 802.3 反射多项式 0xEDB88320（逐位实现，32B 量级不查表）。
inline uint32_t calCrc32(const uint8_t * data, uint32_t len) {
  uint32_t crc = 0xFFFFFFFFu;
  for (uint32_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8u; ++b) crc = (crc & 1u) ? (crc >> 1) ^ 0xEDB88320u : (crc >> 1);
  }
  return ~crc;
}

// calRecordValid — 一条记录是否可当"当前硬件"的有效校准：
//   magic / version（旧 v1 作废）/ words / CRC / 数值有限且落在 batch3.1 合法窗（分压 7.0…8.5）。
// 边界：半写记录（magic 对但 CRC 错）→ false；旧 v1 ratio=6.0 → false（即使 CRC 正确）。
inline bool calRecordValid(const CalRecord & rec) {
  if (rec.magic != CAL_MAGIC) return false;
  if (rec.version != CAL_VERSION) return false;
  if (rec.words != CAL_WORDS_PER_RECORD) return false;
  if (calCrc32(reinterpret_cast<const uint8_t *>(&rec), sizeof(CalRecord) - 4u) != rec.crc) return false;
  if (!(rec.voltRatio >= 7.0f && rec.voltRatio <= 8.5f)) return false;   // 旧 6.0 必被拒
  if (!(rec.zeroVolt >= 0.0f && rec.zeroVolt <= 3.3f)) return false;
  if (!(rec.voltPerAmp >= 0.05f && rec.voltPerAmp <= 0.5f)) return false;
  return true;
}

// calSlotAllErased — 槽位是否全为擦除态（只有全擦除槽才能编程；半写槽跳过）。
inline bool calSlotAllErased(const uint32_t * words, uint32_t slot) {
  const uint32_t base = slot * CAL_WORDS_PER_RECORD;
  for (uint32_t k = 0; k < CAL_WORDS_PER_RECORD; ++k) {
    if (words[base + k] != CAL_ERASED_WORD) return false;
  }
  return true;
}

// CalSlotScan — 扫描结果：加载槽（seq 最大且有效）、第一个空槽、最大 seq。
struct CalSlotScan {
  int32_t loadSlot;    // -1 = 无有效记录
  int32_t freeSlot;    // -1 = 范围内无空槽（需擦扇区后写 slot0）
  uint32_t maxSeq;     // 仅当 haveSeq=true 有意义
  bool haveSeq;
};

// calScanSlots — 统一扫描入口（load 与 save 共用，范围由调用方传 CAL_SLOT_COUNT）。
// 参数: words = 扇区起始地址的 uint32_t 视图；slotCount = 允许的槽数（必须 <= 物理槽数）。
// 返回: 见 CalSlotScan。边界: 越界/坏的半写槽被跳过；越出 slotCount 的槽**不参与**（避免第 513 条被加载）。
inline CalSlotScan calScanSlots(const uint32_t * words, uint32_t slotCount) {
  CalSlotScan r = {-1, -1, 0u, false};
  if (words == nullptr) return r;
  for (uint32_t i = 0; i < slotCount; ++i) {
    if (calSlotAllErased(words, i)) {
      if (r.freeSlot < 0) r.freeSlot = (int32_t) i;
      continue;
    }
    const CalRecord & rec = *reinterpret_cast<const CalRecord *>(words + i * CAL_WORDS_PER_RECORD);
    if (!calRecordValid(rec)) continue;   // 半写/坏 CRC/旧版本 → 跳过，绝不当作有效
    if (!r.haveSeq || rec.seq >= r.maxSeq) {
      r.maxSeq = rec.seq;
      r.loadSlot = (int32_t) i;
      r.haveSeq = true;
    }
  }
  return r;
}

}  // namespace power
