// Profile v7: 11 active SI parameters in the unchanged 22-slot flash record; retired slots stay zero.
#include "panel/params.h"

#include "remote/remote_control.h"

#include "panel/param_store.h"
#ifdef STM32F4xx
#include "panel/param_flash_f4.h"
#endif
namespace panel {
static const struct ParamSlotDef {
  char key;
  float * ptr;
}
paramSlots[ParamStore::PARAM_COUNT] = {
  { 'P', & balanceKp },
  { 'D', & balanceKd },
  { 'O', & balanceAngleOffset },
  { 'Z', & BALANCE_ANGLE_DEADBAND_DEG },
  { 'L', & BALANCE_OUTPUT_LIMIT_HZ },
  { 'S', & MAX_WHEEL_ACCEL_MPS2 },
  { 'R', & BALANCE_ACCEL_SCALE },
  { 'B', & HIGH_SPEED_ACCEL_START_HZ },
  { 'H', & HIGH_SPEED_ACCEL_LIMIT_HZ },
  { 'K', & speedKp },
  { 'I', & speedKi },
  { 'N', & MAX_SPEED_ANGLE },
  { 'W', & SPEED_INTEGRAL_LIMIT },
  { 'J', & SPEED_ERROR_DEADBAND },
  { 'E', & speedKd },
  { 'X', & positionKp },
  { 'Y', & MAX_POSITION_RETURN_SPEED },
  { 'M', & POSITION_DEADBAND_COUNT },
  { 'F', & OUTER_FULL_ANGLE_DEG },
  { 'G', & OUTER_DISABLE_ANGLE_DEG },
  { 'T', & turnKp },
  { 'U', & turnKd },
};
static float paramDefaults[ParamStore::PARAM_COUNT];  // 编译默认值（开机先抄一份）
static bool paramDirty = true;  // 当前 RAM 值 != flash 里已保存的记录
static bool paramSaved = false;  // flash 里有可 LOAD 的有效记录
static ParamStore::Store::Scan paramScan;
#ifdef STM32F4xx
static Stm32F4FlashPort paramFlashPort;
static ParamStore::FlashPort & paramPort = paramFlashPort;
#endif
static int paramSlotIndexOf(char key) {
  char upper = (char) toupper((unsigned char) key);
  for (uint8_t i = 0; i < ParamStore::PARAM_COUNT;++i) {
    if (paramSlots[i].key == upper) return (int) i;
  }
  return - 1;
}
static void paramCollect(float * values) {
  for (uint8_t i = 0; i < ParamStore::PARAM_COUNT;++i) values[i] = * paramSlots[i].ptr;
}
static void paramApply(const float *values) {
  for(uint8_t i=0;i<ParamStore::PARAM_COUNT;++i){
    const char key=paramSlots[i].key;
    if(!strchr("PDOLSKINXYMTU",key)){*paramSlots[i].ptr=0;continue;}
    if(isfinite(values[i]))*paramSlots[i].ptr=values[i];
  }
  balanceKp=clampf(balanceKp,0,200);balanceKd=clampf(balanceKd,0,50);
  balanceAngleOffset=clampf(balanceAngleOffset,-30,30);
  BALANCE_OUTPUT_LIMIT_HZ=clampf(BALANCE_OUTPUT_LIMIT_HZ,0,MAX_STEP_HZ);
  MAX_WHEEL_ACCEL_MPS2=clampf(MAX_WHEEL_ACCEL_MPS2,.01f,10);
  speedKp=clampf(speedKp,0,50);speedKi=clampf(speedKi,0,50);MAX_SPEED_ANGLE=clampf(MAX_SPEED_ANGLE,.1f,10);positionKp=clampf(positionKp,0,10);
  MAX_POSITION_RETURN_SPEED=clampf(MAX_POSITION_RETURN_SPEED,0,112);
  POSITION_DEADBAND_COUNT=clampf(POSITION_DEADBAND_COUNT,0,100);
}
static bool paramApplyStored(const float *values,uint16_t version) {
  if(version==ParamStore::FORMAT_VERSION){paramApply(values);const bool changed=balanceKd!=1;balanceKd=1;return changed;}
  if(version==7 || version==8){
    paramApply(values);
    // Preserve saved P/D/O and position gains. Convert the old acceleration
    // feedback K to an equivalent proportional target angle (when P > 0).
    speedKp = balanceKp > .0001f ? clampf(values[paramSlotIndexOf('K')]/balanceKp*57.295779513f,0,50) : 6.8754935f;
    balanceKd = 1; // user requested D=1 for this motion test
    speedKi = 6.8754935f;
    MAX_SPEED_ANGLE = 3;
    return true;
  }
  const float oldO=values[paramSlotIndexOf('O')];
  paramApply(paramDefaults);
  (void)oldO;
  balanceKd=1;balanceAngleOffset=1;
  return true; // RAM only; never erase or auto-SAVE old profiles
}
bool paramWriteAllowed() {
  return !remote::isActive() && !positionJog.active && imuFailCount == 0;
}
enum ParamWordCommand {
  PARAM_WORD_NONE = 0, PARAM_WORD_SAVE, PARAM_WORD_LOAD, PARAM_WORD_DEF
};
static ParamWordCommand paramWordCommand(const char * cmd, uint8_t len) {
  char word[8];
  uint8_t n = 0;
  bool truncated = false;
  while (len > 0 && (* cmd == ' ' || * cmd == '\t')) {
    ++cmd;
    --len;
  }
  while (len > 0 && * cmd != ' ' && * cmd != '\t' && * cmd != '\r' && * cmd != '\n') {
    if (n + 1u < sizeof (word)) word[n++] = (char) toupper((unsigned char) * cmd);
    else truncated = true;
    ++cmd;
    --len;
  }
  word[n] = '\0';
  while (len > 0 && (* cmd == ' ' || * cmd == '\t' || * cmd == '\r' || * cmd == '\n')) {
    ++cmd;
    --len;
  }
  if (truncated || n == 0 || len != 0) return PARAM_WORD_NONE;
  if (!strcmp(word, "SAVE")) return PARAM_WORD_SAVE;
  if (!strcmp(word, "LOAD")) return PARAM_WORD_LOAD;
  if (!strcmp(word, "DEF")) return PARAM_WORD_DEF;
  return PARAM_WORD_NONE;
}
bool handleParamWord(const char * cmd, uint8_t len, QueuedBtReply & reply) {
  switch (paramWordCommand(cmd, len)) {
    case PARAM_WORD_SAVE:
      {
        if (!paramWriteAllowed()) {
          reply.println("ERR:SAVE needs idle vehicle");
          return true;
      }
      float values[ParamStore::PARAM_COUNT];
      paramCollect(values);
      bool erasedSector = false;
      bool eraseDeferred = false;
      bool ok = ParamStore::Store().save(paramPort, values, paramScan, erasedSector,
                                         /*allowErase=*/false, eraseDeferred);
      paramSaved = ok;
      paramDirty = !ok;
      if (!ok) {
        if (eraseDeferred) reply.println("ERR:SAVE needs power-cycle (sector erase deferred)");
        else reply.println("ERR:save failed");
        return true;
      }
      reply.print("SAVED OK seq=");
      reply.print((unsigned long) paramScan.seq);
      if (erasedSector) reply.print(" sectorErased=1");
      reply.println();
      return true;
    }
    case PARAM_WORD_LOAD:
      {
        if (!paramWriteAllowed()) {
          reply.println("ERR:LOAD needs idle vehicle");
          return true;
      }
      float values[ParamStore::PARAM_COUNT];
      ParamStore::Store::Scan sc = ParamStore::Store().scan(paramPort, values);
      paramScan = sc;
      if (!sc.found) {
        reply.println("ERR:no saved params");
        return true;
      }
      paramDirty = paramApplyStored(values, sc.version);
      paramSaved = true;
      reply.print("LOAD OK seq=");
      reply.println((unsigned long) sc.seq);
      return true;
    }
    case PARAM_WORD_DEF:
      {
        if (!paramWriteAllowed()) {
          reply.println("ERR:DEF needs idle vehicle");
          return true;
      }
      paramApply(paramDefaults);
      paramDirty = true;
      reply.println("DEF OK ram-only (SAVE to persist) SAVED=0");
      return true;
    }
    default:
      break;
  }

  return false;
}
void markDirtyIfParam(char key) {
  if (paramSlotIndexOf(key) >= 0) paramDirty = true;  // 改过就要提示"未保存"
}
int savedFlag() {
  return paramDirty ? 0: (paramSaved ? 1: 0);
}
void paramsBoot() {
  for (uint8_t i = 0; i < ParamStore::PARAM_COUNT;++i) {
    paramDefaults[i] = * paramSlots[i].ptr;
  }
  float values[ParamStore::PARAM_COUNT];
  paramScan = ParamStore::Store().scan(paramPort, values);
  paramSaved = paramScan.found;
  paramDirty = !paramScan.found;
  if (paramScan.found) {
    paramDirty = paramApplyStored(values, paramScan.version);
    BTSerial.print("PARAMS: loaded from flash seq=");
    BTSerial.print((unsigned long) paramScan.seq);
    BTSerial.print(" sector=");
    BTSerial.println((int) paramScan.sector);
    if (paramDirty) BTSerial.println("PARAMS: speed PI profile v9 imported; P/D/O preserved for v7/v8; SAVE to persist");
    ParamStore::Store().prepare(paramPort, paramScan);
  } else {
    BTSerial.println("PARAMS: compiled defaults");
  }
}

}  // namespace panel
