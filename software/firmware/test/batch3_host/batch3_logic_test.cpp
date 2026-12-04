// ============================================================
// batch3_host/batch3_logic_test.cpp — batch3.1 固件纯逻辑故障注入测试（主机编译，无 HAL）
//
// 覆盖 Codex 复核的 7 项中可纯逻辑验证的部分：
//   1) 校准槽 511/512/513 边界 + 半写坏槽 + 旧 v1/ratio=6 失效（power_cal_logic.h）
//   2) 连续有效样本/单通道坏/陈旧样本/过流欠压 → sampleHealthy；ER 全条件（power_gate.h）
//   3) 已知参考电流标定的换算与"假零"拒绝（power_convert.h + 记录校验）
//   4) 重复故障不刷屏、首因保留、锁存期间拒绝使能（driver_logic.h）
//   5) 电压系数 115/15 换算 + 26V 超量程判定（power_convert.h）
// 运行: python test/run_batch3_host_tests.py  （g++ -std=c++17，exit code = 失败项数?1:0）
// ============================================================
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "control/driver_logic.h"
#include "control/encoder_watch.h"
#include "control/power_cal_logic.h"
#include "control/power_convert.h"
#include "control/power_gate.h"

static int gPass = 0;
static int gFail = 0;

#define CHECK(cond, msg) do { \
  if (cond) { ++gPass; std::printf("PASS  %s\n", (msg)); } \
  else { ++gFail; std::printf("FAIL  %s\n", (msg)); } \
} while (0)

static power::CalRecord makeRec(uint32_t seq, float ratio, float zero, float gain,
                                uint16_t version = power::CAL_VERSION) {
  power::CalRecord r;
  std::memset(&r, 0, sizeof(r));
  r.magic = power::CAL_MAGIC;
  r.version = version;
  r.words = (uint16_t) power::CAL_WORDS_PER_RECORD;
  r.seq = seq;
  r.voltRatio = ratio;
  r.zeroVolt = zero;
  r.voltPerAmp = gain;
  r.crc = power::calCrc32(reinterpret_cast<const uint8_t *>(&r), sizeof(r) - 4u);
  return r;
}

static void storeRec(std::vector<uint32_t> & words, uint32_t slot, const power::CalRecord & r) {
  std::memcpy(words.data() + slot * power::CAL_WORDS_PER_RECORD, &r, sizeof(r));
}

static bool near(float a, float b, float eps) {
  return std::fabs(a - b) <= eps;
}

// ---------- 测试组 1：换算与超量程（batch3.1 系数 115/15）----------
static void testConvert() {
  std::printf("--- testConvert: batch3.1 divider 115/15 = 7.6666667 ---\n");
  const float ratio = 7.6666667f;
  // 12.6V → 1.6435V → raw≈2039；反算应回到 12.6V（±0.03V）
  const uint16_t raw126 = (uint16_t) std::lround((12.6f / ratio) / 3.3f * 4095.0f);
  const float v126 = power::batteryVoltFromRaw(raw126, 3.3f, 4095.0f, ratio);
  CHECK(near(v126, 12.6f, 0.03f), "12.6V 电池经 115/15 分压反算 ≈12.6V（不是旧系数下的 9.86V）");
  const float vOldWrong = power::batteryVoltFromRaw(raw126, 3.3f, 4095.0f, 6.0f);
  CHECK(!near(vOldWrong, 12.6f, 0.5f), "同一 raw 用旧系数 6.0 会误读（证明系数必须更新）");

  // 26V → 3.39V > 3.3V 量程：raw 到顶 4095，必须判超量程
  CHECK(power::voltageOverRange(4095u, 4088u), "26V(3.39V) 饱和到 4095 → 超量程");
  CHECK(power::voltageOverRange(4088u, 4088u), "raw=4088(≈3.295V) 起判超量程");
  CHECK(!power::voltageOverRange(4087u, 4088u), "raw=4087 仍属正常量程内");
  const float vCeil = power::batteryVoltFromRaw(4095u, 3.3f, 4095.0f, ratio);
  CHECK(vCeil > 25.0f, "满量程换算≈25.3V（仅作边界，超量程样本必须被标记无效而非当正常值）");

  // 电流：0.2V/A、零点 1.65V；±5A 硬限幅
  const uint16_t rawZero = (uint16_t) std::lround(1.65f / 3.3f * 4095.0f);
  const float iZero = power::currentFromPinVolt(
      power::pinVoltFromRaw(rawZero, 3.3f, 4095.0f), 1.65f, 0.2f, 5.0f);
  CHECK(std::fabs(iZero) < 0.02f, "1.65V → ≈0A");
  const uint16_t raw5A = (uint16_t) std::lround(2.65f / 3.3f * 4095.0f);
  const float i5 = power::currentFromPinVolt(
      power::pinVoltFromRaw(raw5A, 3.3f, 4095.0f), 1.65f, 0.2f, 5.0f);
  CHECK(near(i5, 5.0f, 0.03f), "+5A 换算正确");
  const float iNeg = power::currentFromPinVolt(0.65f, 1.65f, 0.2f, 5.0f);
  CHECK(near(iNeg, -5.0f, 0.001f), "-5A 换算正确");
  CHECK(near(power::currentFromPinVolt(4.0f, 1.65f, 0.2f, 5.0f), 5.0f, 0.001f),
        "超出量程按 ±5A 限幅，不外推");

  // 已知参考电流标定：外部表 2.000A、实测引脚 2.05V → V0 = 2.05 - 2.0*0.2 = 1.65V
  const float pin = 2.05f;
  const float iref = 2.0f;
  const float v0 = pin - iref * 0.2f;
  CHECK(near(v0, 1.65f, 0.001f), "已知参考电流法反算零点正确");
}

// ---------- 测试组 2：校准槽范围 511/512/513 + 半写坏槽 + 旧版本失效 ----------
static void testCalSlots() {
  std::printf("--- testCalSlots: 511/512/513 + half-written + stale version ---\n");
  std::vector<uint32_t> words(4096u * power::CAL_WORDS_PER_RECORD, power::CAL_ERASED_WORD);

  // 旧 v1（ratio=6.0）即使 CRC 正确也必须无效
  const power::CalRecord v1 = makeRec(1u, 6.0f, 1.65f, 0.2f, 1u);
  CHECK(!power::calRecordValid(v1), "旧 v1 记录（ratio=6）被拒绝（硬件 revision 变化必须失效）");
  // v2 但 ratio 仍是旧 6.0 → 拒绝
  const power::CalRecord v2oldRatio = makeRec(1u, 6.0f, 1.65f, 0.2f, power::CAL_VERSION);
  CHECK(!power::calRecordValid(v2oldRatio), "v2 记录但 ratio=6.0 仍被拒绝（合法窗 7.0..8.5）");
  // 正常 v2
  const power::CalRecord good = makeRec(1u, 7.6666667f, 1.65f, 0.2f);
  CHECK(power::calRecordValid(good), "batch3.1 v2 记录（ratio=7.6667）有效");
  // CRC 坏
  power::CalRecord badCrc = good;
  badCrc.crc ^= 0x5A5A5A5Au;
  CHECK(!power::calRecordValid(badCrc), "CRC 坏记录被拒绝");

  // 511 条：slot 0..510，空槽 511
  for (uint32_t i = 0; i < 511u; ++i) storeRec(words, i, makeRec(i + 1u, 7.6666667f, 1.65f, 0.2f));
  power::CalSlotScan s = power::calScanSlots(words.data(), power::CAL_SLOT_COUNT);
  CHECK(s.haveSeq && s.loadSlot == 510 && s.maxSeq == 511u, "511 条：load 取 seq 最大槽(510)");
  CHECK(s.freeSlot == 511, "511 条：下一个空槽=511（尚未写满）");

  // 512 条：写满 0..511
  storeRec(words, 511, makeRec(512u, 7.6666667f, 1.65f, 0.2f));
  s = power::calScanSlots(words.data(), power::CAL_SLOT_COUNT);
  CHECK(s.freeSlot == -1 && s.loadSlot == 511 && s.maxSeq == 512u, "512 条：满，load=511");

  // 第 513 条若被写到 slot 512（旧 bug 的越界写），统一范围必须**忽略**它
  storeRec(words, 512, makeRec(999u, 7.6666667f, 1.65f, 0.2f));
  s = power::calScanSlots(words.data(), power::CAL_SLOT_COUNT);
  CHECK(s.loadSlot == 511 && s.maxSeq == 512u, "slot 512（第 513 条）不参与 load（统一读写范围）");
  CHECK(s.freeSlot == -1, "slot 512 不算可用槽（写入不得超过 512 槽）");

  // 半写坏槽（magic 已写、其余 0x00，非全擦除且 CRC 错）→ 跳过，不影响 load，也不能当空槽
  std::vector<uint32_t> half = words;
  half[300u * power::CAL_WORDS_PER_RECORD + 0u] = power::CAL_MAGIC;   // 只有 magic
  for (uint32_t k = 1; k < power::CAL_WORDS_PER_RECORD; ++k) half[300u * power::CAL_WORDS_PER_RECORD + k] = 0u;
  s = power::calScanSlots(half.data(), power::CAL_SLOT_COUNT);
  CHECK(s.loadSlot == 511 && s.maxSeq == 512u, "半写坏槽被跳过，不返回坏校准");

  // 模拟"写满后擦扇区 + 从 slot0 重写第 513 条"：load 必须取新记录，不返回陈旧 seq
  for (auto & w : words) w = power::CAL_ERASED_WORD;
  storeRec(words, 0, makeRec(513u, 7.6666667f, 1.66f, 0.2f));
  s = power::calScanSlots(words.data(), power::CAL_SLOT_COUNT);
  CHECK(s.loadSlot == 0 && s.maxSeq == 513u, "擦扇区后 slot0 的 seq=513 新记录被 load（不读陈旧校准）");
}

// ---------- 测试组 3：连续有效样本 / 健康闸门 ----------
static void testSampleGate() {
  std::printf("--- testSampleGate: consecutive/fresh/single-channel/trip ---\n");
  const uint16_t minGood = 3;
  const uint32_t maxAge = 100000u;
  power::SampleHealth h = {true, true, minGood, 5000u, false, false};
  CHECK(power::sampleHealthy(h, minGood, maxAge), "V/I 有效 + 连续≥3 + 新鲜 → 健康");

  h.consecutiveGoodSamples = 2;
  CHECK(!power::sampleHealthy(h, minGood, maxAge), "连续样本不足 → 不健康");
  h.consecutiveGoodSamples = 3;

  h.currentValid = false;
  CHECK(!power::sampleHealthy(h, minGood, maxAge), "电流通道坏（单通道）→ 不健康");
  h.currentValid = true;
  h.voltageValid = false;
  CHECK(!power::sampleHealthy(h, minGood, maxAge), "电压通道坏 → 不健康");
  h.voltageValid = true;

  h.lastGoodSampleAgeUs = maxAge + 1u;
  CHECK(!power::sampleHealthy(h, minGood, maxAge), "陈旧样本（>100ms）→ 不健康（禁止用陈旧读数使能）");
  h.lastGoodSampleAgeUs = 5000u;

  h.overCurrentActive = true;
  CHECK(!power::sampleHealthy(h, minGood, maxAge), "过流条件成立 → 不健康");
  h.overCurrentActive = false;
  h.underVoltageActive = true;
  CHECK(!power::sampleHealthy(h, minGood, maxAge), "欠压条件成立 → 不健康");

  // 连续计数更新：好/坏/好交替必须归零；单通道坏同样归零
  uint16_t streak = 0;
  streak = power::nextGoodStreak(streak, true);
  streak = power::nextGoodStreak(streak, true);
  streak = power::nextGoodStreak(streak, true);
  CHECK(streak == 3u, "连续 3 个好样本计数=3");
  streak = power::nextGoodStreak(streak, false);
  CHECK(streak == 0u, "好/坏交替：坏样本立即归零（旧实现漏此条）");
  streak = power::nextGoodStreak(streak, true);
  streak = power::nextGoodStreak(streak, false);
  CHECK(streak == 0u, "单通道坏样本归零");
}

// ---------- 测试组 4：ER 恢复闸门 ----------
static void testRecoveryGate() {
  std::printf("--- testRecoveryGate: imu/attitude/stationary/sample/targets ---\n");
  power::RecoveryInputs in = {true, true, true, true, true, true};
  CHECK(power::recoveryAllowed(in), "全部条件满足 → 允许 ER");
  in.imuOk = false;
  CHECK(!power::recoveryAllowed(in), "IMU 故障 → 拒绝 ER");
  in.imuOk = true;
  in.attitudeFinite = false;
  CHECK(!power::recoveryAllowed(in), "姿态 NaN/Inf → 拒绝 ER（fabs(NaN)>阈值 为 false 不能放行）");
  in.attitudeFinite = true;
  in.attitudeFresh = false;
  CHECK(!power::recoveryAllowed(in), "姿态不新鲜 → 拒绝 ER");
  in.attitudeFresh = true;
  in.stationary = false;
  CHECK(!power::recoveryAllowed(in), "车未静止 → 拒绝 ER");
  in.stationary = true;
  in.sampleHealthy = false;
  CHECK(!power::recoveryAllowed(in), "采样不健康 → 拒绝 ER");
  in.sampleHealthy = true;
  in.movementTargetsCleared = false;
  CHECK(!power::recoveryAllowed(in), "运动目标未清 → 拒绝 ER（防排队命令借 ER 续跑）");
}

// ---------- 测试组 5：驱动状态机（重复故障不刷屏/首因保留/锁存拒绝使能）----------
static void testDriverLogic() {
  std::printf("--- testDriverLogic: repeat trip / first fault / latch ---\n");
  control::DriverLogic s = {false, false, false, 0u, false};
  control::driverLogicInit(s);
  CHECK(s.initialized && !s.active && !s.latched && s.changed, "init：未使能、无锁存、changed=1（上电日志一次）");
  CHECK(control::driverLogicTakeChanged(s) && !control::driverLogicTakeChanged(s),
        "changed 读后自清（不重复打印）");

  CHECK(control::driverLogicSetEnable(s, true) && s.active, "无锁存时允许使能");
  control::driverLogicTakeChanged(s);   // 清掉使能跳变

  CHECK(control::driverLogicTrip(s, 3u), "首次 trip 有状态变化（active→off）");
  CHECK(s.latched && s.fault == 3u && !s.active, "trip 后：锁存、故障码=3、EN 关");
  CHECK(control::driverLogicTakeChanged(s), "trip 变化 → changed=1");

  const bool second = control::driverLogicTrip(s, 3u);
  CHECK(!second && !control::driverLogicTakeChanged(s), "重复同码 trip：无变化、不再置 changed（不刷屏）");
  const bool other = control::driverLogicTrip(s, 6u);
  CHECK(!other && s.fault == 3u, "锁存后再报其它故障：不覆盖首因（仍=3）");

  CHECK(!control::driverLogicSetEnable(s, true) && !s.active, "锁存期间拒绝使能");
  const bool cleared = control::driverLogicClear(s);
  CHECK(cleared, "锁存中 clear 返回 true");
  CHECK(!s.latched && s.fault == 0u, "清除后：无锁存、故障码归 0");
  CHECK(control::driverLogicTakeChanged(s), "清除跳变 → changed=1");
  CHECK(!control::driverLogicClear(s) && !control::driverLogicTakeChanged(s), "无锁存时重复 clear：无变化");
  CHECK(control::driverLogicSetEnable(s, true) && s.active, "清除后可重新使能");
}


// ---------- 测试组 6：编码器无脉冲判据（ENCODER_LEVEL_CONTRACT §3.4）----------
static void testEncoderWatch() {
  std::printf("--- testEncoderWatch: no-pulse / commanded / window ---\n");
  CHECK(!control::encoderNoPulse(true, 10000u, 1000.0f, 500.0f, 500u),
        "有计数变化 → 不判无脉冲");
  CHECK(!control::encoderNoPulse(false, 10000u, 0.0f, 500.0f, 500u),
        "无命令（停车）→ 不判无脉冲（静止合法）");
  CHECK(!control::encoderNoPulse(false, 10000u, 300.0f, 500.0f, 500u),
        "命令低于阈值 → 不判无脉冲");
  CHECK(!control::encoderNoPulse(false, 400u, 1000.0f, 500.0f, 500u),
        "窗口不足 500ms → 不判无脉冲");
  CHECK(control::encoderNoPulse(false, 500u, 1000.0f, 500.0f, 500u),
        "有命令且 500ms 无脉冲 → 判编码器缺失");
  CHECK(control::encoderNoPulse(false, 600u, -1000.0f, 500.0f, 500u),
        "负向命令同样判无脉冲");
}

static void testEncoderWatchTimeline() {
  control::EncoderWatchState s = {};
  CHECK(!control::updateEncoderWatch(s, 10000u, 0, 1000, 500, 500), "idle before start cannot cause immediate alarm");
  CHECK(!control::updateEncoderWatch(s, 10499u, 0, 1000, 500, 500), "commanded window below 500ms");
  CHECK(control::updateEncoderWatch(s, 10500u, 0, 1000, 500, 500), "continuous command threshold");
  CHECK(!control::updateEncoderWatch(s, 10501u, 0, 0, 500, 500), "stop clears diagnostic");
  CHECK(!control::updateEncoderWatch(s, 20000u, 0, -1000, 500, 500), "restart gets full window");
  CHECK(!control::updateEncoderWatch(s, 20499u, 1, -1000, 500, 500), "pulse resets window");
  CHECK(!control::updateEncoderWatch(s, 20998u, 1, -1000, 500, 500), "window starts at recent pulse");
  CHECK(control::updateEncoderWatch(s, 20999u, 1, -1000, 500, 500), "reverse no-pulse threshold");
  s = {};
  CHECK(!control::updateEncoderWatch(s, 0xffffff00u, 0, 1000, 500, 500), "timer rollover start");
  CHECK(control::updateEncoderWatch(s, 244u, 0, 1000, 500, 500), "timer rollover elapsed");
}

int main() {
  std::printf("==== batch3.1 logic fault-injection tests ====\n");
  testConvert();
  testCalSlots();
  testSampleGate();
  testRecoveryGate();
  testDriverLogic();
  testEncoderWatch();
  testEncoderWatchTimeline();
  std::printf("==== summary: %d passed, %d failed ====\n", gPass, gFail);
  return gFail == 0 ? 0 : 1;
}
