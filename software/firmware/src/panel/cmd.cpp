// PID_STEP commands: SP(+backward), MS(count/50ms), SV(K in deg/(m/s)), 13 active parameters.
#include "panel/cmd.h"
#include "panel/jetson_link.h"

#if BATCH3_BOARD
// batch3 新硬件命令（仅 BATCH3_BOARD=1 编译；旧板不引入任何新代码）
#include "control/driver_enable.h"
#include "control/power_sense.h"
#include "control/power_gate.h"
#include "remote/remote_control.h"
#endif
namespace panel {
static char btCmdBuf[48];
static uint8_t btCmdLen = 0;
static bool btCmdOverflow = false;
static bool handleTunableCommand(const char *cmd, uint8_t len, QueuedBtReply &reply) {
  while(len&&(*cmd==' '||*cmd=='\t')){++cmd;--len;}
  if(len<2)return false;
  const bool sp=toupper(cmd[0])=='S'&&toupper(cmd[1])=='P';
  const bool sv=toupper(cmd[0])=='S'&&toupper(cmd[1])=='V';
  const bool ms=toupper(cmd[0])=='M'&&toupper(cmd[1])=='S';
  const bool eg=toupper(cmd[0])=='E'&&toupper(cmd[1])=='G';
  if((!sp&&!sv&&!ms&&!eg)||(len>2&&cmd[2]!=' '&&cmd[2]!='\t'))return false;
  if(eg){reply.println("ERR:EG retired; PID uses K");return true;}
  // UART reuses a counted buffer: never parse stale bytes beyond this line.
  char valueText[48];
  const uint8_t valueLen=len-2;
  if(valueLen>=sizeof(valueText)){reply.println("ERR:value too long");return true;}
  for(uint8_t i=0;i<valueLen;++i)valueText[i]=cmd[i+2];
  valueText[valueLen]='\0';
  char *end=nullptr;const float value=strtof(valueText,&end);
  if(end==valueText||!isfinite(value)){reply.println("ERR:SP/SV/MS need a number");return true;}
  while(*end==' '||*end=='\t'||*end=='\r'||*end=='\n')++end;
  if(*end){reply.println("ERR:invalid value");return true;}
  if(sp){
    const float next=clampf(-value,-MAX_TARGET_FORWARD_SPEED,MAX_TARGET_FORWARD_SPEED);
    if(positionJog.active)remote::stopPositionJog(PositionJog::STOP);
    if(control::positionLoopActive()&&((speedCmd==0)!=(next==0)))remote::captureCurrentPositionTarget();
    speedCmd=next;lastSpeedCmdMs=millis();reply.print("SP ok ");reply.println(-speedCmd,3);
  }else if(ms){
    MAX_TARGET_FORWARD_SPEED=clampf(value,.5f,60);
    speedCmd=clampf(speedCmd,-MAX_TARGET_FORWARD_SPEED,MAX_TARGET_FORWARD_SPEED);
    reply.print("MS ok ");reply.println(MAX_TARGET_FORWARD_SPEED,3);
  }else{
    speedKp=clampf(value,0,50);markDirtyIfParam('K');reply.print("SV ok ");reply.println(speedKp,3);
  }
  return true;
}
static bool handleEstopCommand(const char * cmd, uint8_t len, QueuedBtReply & reply) {
  uint8_t lead = 0;
  while (lead < len && (cmd[lead] == ' ' || cmd[lead] == '\t'))++lead;
  if (len < lead + 2) return false;
  const char a = (char) toupper((unsigned char) cmd[lead]);
  const char b = (char) toupper((unsigned char) cmd[lead + 1]);
  if (a != 'S' || b != 'T') return false;
  uint8_t i = lead + 2;
  while (i < len && (cmd[i] == ' ' || cmd[i] == '\t' || cmd[i] == '\r' || cmd[i] == '\n'))++i;
  if (i != len) {
    reply.println("ERR:ST takes no argument");
    return true;
  }
  speedCmd = 0.0f;                   // ① 撤销速度指令（内部正=前进；0=停车）
  control::clearMotionIntegrator();  // ② 清速度积分 + 位置斜坡参考锁到当前位置
  control::stopBothMotors();         // ③ 两路 STEP 立即停（下一拍直立 PD 重新接管保持平衡）
  estopCount++;                      // ④ 事件计数（不主动发 BLE）
  reply.println("ST ok");
  return true;
}
#if BATCH3_BOARD
static bool handleBatch3Command(const char * cmd, uint8_t len, QueuedBtReply & reply) {
  uint8_t lead = 0;
  while (lead < len && (cmd[lead] == ' ' || cmd[lead] == '\t'))++lead;
  if (len < lead + 2) return false;
  const char a = (char) toupper((unsigned char) cmd[lead]);
  const char b = (char) toupper((unsigned char) cmd[lead + 1]);
  const bool isPb = (a == 'P' && b == 'B');
  const bool isPk = (a == 'P' && b == 'K');
  const bool isPz = (a == 'P' && b == 'Z');
  const bool isPg = (a == 'P' && b == 'G');
  const bool isVg = (a == 'V' && b == 'G');
  const bool isPs = (a == 'P' && b == 'S');
  const bool isPr = (a == 'P' && b == 'R');
  const bool isEd = (a == 'E' && b == 'D');
  const bool isEr = (a == 'E' && b == 'R');
  if (!isPb && !isPk && !isPz && !isPg && !isVg && !isPs && !isPr && !isEd && !isEr) return false;
  if (lead + 2 < len && cmd[lead + 2] != ' ' && cmd[lead + 2] != '\t') return false;

  uint8_t vstart = lead + 2;
  while (vstart < len && (cmd[vstart] == ' ' || cmd[vstart] == '\t'))++vstart;
  const bool hasValue = (vstart < len);
  float value = 0.0f;
  if (hasValue) {
    char vbuf[16];
    uint8_t vlen = 0;
    for (uint8_t i = vstart; i < len && vlen + 1u < sizeof(vbuf);++i) {
      const char c = cmd[i];
      if (c == ' ' || c == '\t' || c == '\r' || c == '\n') continue;
      vbuf[vlen++] = c;
    }
    vbuf[vlen] = '\0';
    char * end = nullptr;
    value = strtof(vbuf, &end);
    if (end == vbuf || *end != '\0' || !(value > -1.0e6f && value < 1.0e6f)) {
      reply.println("ERR:batch3 command needs a number");
      return true;
    }
  }
  const bool wantsValue = isPk || isPg || isVg;
  if (wantsValue && !hasValue) {
    reply.println("ERR:PK/PG/VG need a number");
    return true;
  }
  if (!wantsValue && hasValue) {
    reply.println("ERR:batch3 command takes no argument");
    return true;
  }

  if (isPb) {
    const power::Sample s = power::sample();
    reply.print("PB V=");
    reply.print(s.voltage, 2);
    reply.print(" I=");
    reply.print(s.current, 3);
    reply.print(" EN=");
    reply.print(control::driverEnableActive() ? 1 : 0);
    reply.print(" LATCH=");
    reply.print(control::driverFaultLatched() ? 1 : 0);
    reply.print(" FLT=");
    reply.print(control::driverFaultName(control::driverFaultCode()));
    reply.print(" VOK=");
    reply.print(s.voltageValid ? 1 : 0);
    reply.print(" IOK=");
    reply.print(s.currentValid ? 1 : 0);
    reply.print(" OVR=");
    reply.print(s.voltageOverRange ? 1 : 0);
    reply.print(" SAGE=");
    reply.print((unsigned long) power::lastGoodSampleAgeUs());
    reply.print(" V0=");
    reply.print(power::currentZeroVolt(), 4);
    reply.print(" G=");
    reply.print(power::currentGainVoltsPerAmp(), 4);
    reply.print(" CAL=");
    reply.print(power::calibrationStored() ? "flash" : (s.calibrated ? "ram" : "nominal"));
    reply.println();
    return true;
  }

  // ---- PK：已知参考电流标定（拒绝假零）----
  if (isPk) {
    if (control::driverEnableActive()) {
      reply.println("ERR:PK needs drivers off (send ED first)");
      return true;
    }
    float zero = 0.0f;
    if (!power::knownReferenceCalibrateCurrent(value, &zero)) {
      reply.println("ERR:PK invalid (need |Iref| 0.05..5A, stable load, no rail)");
      return true;
    }
    reply.print("PK ok V0=");
    reply.print(zero, 4);
    reply.println(" V (save with PS)");
    return true;
  }

  // ---- PZ 已退役：ED 下不是零电流 ----
  if (isPz) {
    reply.println("ERR:PZ retired; use PK <Iref> with external ammeter (ED is not zero current)");
    return true;
  }

  if (isPg) {
    if (!power::setCurrentGain(value)) {
      reply.println("ERR:PG range 0.05..0.5 V/A");
      return true;
    }
    reply.print("PG ok ");
    reply.print(power::currentGainVoltsPerAmp(), 4);
    reply.println(" V/A");
    return true;
  }
  if (isVg) {
    if (!power::setVoltageRatio(value)) {
      reply.println("ERR:VG range 7.0..8.5 (batch3.1 divider 115/15)");
      return true;
    }
    reply.print("VG ok ");
    reply.print(power::voltageRatio(), 4);
    reply.println(" x");
    return true;
  }
  if (isPs) {
    if (control::driverEnableActive()) {
      reply.println("ERR:PS needs drivers off (send ED first)");
      return true;
    }
    if (!panel::paramWriteAllowed()) {
      reply.println("ERR:PS needs idle vehicle");
      return true;
    }
    if (!power::saveCalibration()) {
      reply.println("ERR:PS flash write refused (image overlaps cal sector or write failed)");
      return true;
    }
    reply.println("PS ok calibration stored");
    return true;
  }
  if (isPr) {
    power::resetCalibration();
    reply.println("PR ok calibration = nominal (UNCALIBRATED)");
    return true;
  }
  if (isEd) {
    control::driverFaultStop(control::DRIVER_FAULT_MANUAL);   // EN 先断 → STEP 后停
    reply.println("ED ok EN=OFF latched; recover with ER");
    return true;
  }
  if (isEr) {
    // 恢复闸门：IMU / 姿态有限且新鲜 / 静止 / 采样新鲜健康 / 先清运动目标 —— 全过才放行。
    const bool imuOk = (imuFailCount == 0);
    const bool attitudeFinite = isfinite(pitch) && isfinite(balanceAngleOffset);
    const bool attitudeFresh = imuOk;   // tick400 每 2.5ms 更新；imuOk 即最近一次成功
    const bool stationary = (fabsf(vehicleSpeed) <= BATCH3_RECOVER_MAX_SPEED) &&
                            (!remote::isActive()) && (!positionJog.active);
    const bool sampleOk = power::selfCheck();
    // 先清运动目标/积分（防止 ED 前的排队命令借 ER 续跑），再判定"已清"
    speedCmd = 0.0f;
    targetForwardSpeed = 0.0f;
    control::clearMotionIntegrator();
    const bool targetsCleared = (speedCmd == 0.0f) && (targetForwardSpeed == 0.0f);
    power::RecoveryInputs in = {};
    in.imuOk = imuOk;
    in.attitudeFinite = attitudeFinite;
    in.attitudeFresh = attitudeFresh;
    in.stationary = stationary;
    in.sampleHealthy = sampleOk;
    in.movementTargetsCleared = targetsCleared;
    if (!power::recoveryAllowed(in)) {
      reply.print("ERR:ER gate imu=");
      reply.print(imuOk ? 1 : 0);
      reply.print(" att=");
      reply.print(attitudeFinite ? 1 : 0);
      reply.print(" still=");
      reply.print(stationary ? 1 : 0);
      reply.print(" sample=");
      reply.print(sampleOk ? 1 : 0);
      reply.println(" (see PB)");
      return true;
    }
    if (fabsf(pitch - balanceAngleOffset) > BATCH3_RECOVER_MAX_TILT_DEG) {
      reply.println("ERR:ER tilt too large; stand the car up first");
      return true;
    }
    if (!control::driverFaultClear()) {
      reply.println("ERR:ER not available on this build");
      return true;
    }
    if (!control::driverEnableSet(true)) {
      reply.println("ERR:ER enable refused");
      return true;
    }
    reply.println("ER ok EN=ON");
    return true;
  }
  return false;
}
#endif  // BATCH3_BOARD

void poll() {
  uint8_t readBudget = 32;
  while (readBudget--&& BTSerial.available() > 0) {
    char c = (char) BTSerial.read();
    btRxBytes++;
    if (c == '\n' || c == '\r') {
      if (!btCmdOverflow) {
        btCmdBuf[btCmdLen]='\0';
        handleLine(btCmdBuf, btCmdLen);
      }
      btCmdOverflow = false;
      btCmdLen = 0;
    } else if (btCmdLen < sizeof (btCmdBuf) - 1) {
      btCmdBuf[btCmdLen++] = c;
    } else {
      btCmdOverflow = true;
    }
  }
}
void handleLine(char * cmd, uint8_t len) {
  if(len==0)return; // blank keepalive / second byte of CRLF is not a command
  QueuedBtReply reply;
  if (handleTunableCommand(cmd, len, reply)) return;
  if (handleEstopCommand(cmd, len, reply)) return;
#if BATCH3_BOARD
  // batch3 新硬件整词命令：必须在单字母解析之前拦。
  if (handleBatch3Command(cmd, len, reply)) return;
#endif
  if (handleParamWord(cmd, len, reply)) return;  // SAVE / LOAD / DEF
  while (len > 0 && (* cmd == ' ' || * cmd == '\t')) {
    cmd++;
    len--;
  }
  if (len == 0) return;
  char key = * cmd;
  cmd++;
  len--;
  while (len > 0 && (* cmd == ' ' || * cmd == '\t')) {
    cmd++;
    len--;
  }
  uint8_t vlen = len;
  while (vlen > 0 && (cmd[vlen - 1] == ' ' || cmd[vlen - 1] == '\r' || cmd[vlen - 1] == '\n')) vlen--;
  if (key == '?') {
    reply.print("PAR: CTRL=PID_STEP PROFILE=9 TURN=2 MOVE=7 MOTION=3 DIST=1 SPEEDPI=1 MAXDIST=1000 ENC=1 VEL=ENC1_LPF IMUT=1 SPEEDRAMP=1 BRAKEENV=2 PIHEAD=1 CMDLEN=1 FIXGOAL=1 FW=20261202F");
    const char keys[]="PDOLSKINXYMTU";
    const float values[]={balanceKp,balanceKd,balanceAngleOffset,BALANCE_OUTPUT_LIMIT_HZ,
      MAX_WHEEL_ACCEL_MPS2,speedKp,speedKi,MAX_SPEED_ANGLE,positionKp,MAX_POSITION_RETURN_SPEED,POSITION_DEADBAND_COUNT,turnKp,turnKd};
    for(unsigned i=0;i<sizeof(keys)-1;++i){reply.print(' ');reply.print(keys[i]);reply.print('=');reply.print(values[i],4);}
    reply.print(" SAVED=");reply.print(savedFlag());reply.print(" SP=");reply.print(-speedCmd,3);
    reply.print(" MS=");reply.println(MAX_TARGET_FORWARD_SPEED,3);
    return;
  }
  if (key == '!' && len == 1) {
    reply.print("PID_STEP pitch=");reply.print(pitch,3);reply.print(" O=");reply.print(balanceAngleOffset,3);
    reply.print(" vref=");reply.print(targetForwardSpeed,3);reply.print(" v=");reply.print(vehicleSpeed,3);
    reply.print(" accel=");reply.print(balanceAccelLimitedOutput,4);reply.print(" STEP=");reply.println(finalBalanceOutput,1);

#if BATCH3_BOARD
    reply.print(" ENC1NP=");reply.print(control::encoderNoPulseDetected()?1:0);
#endif
    return;
  }
  if (vlen == 0) return;
  char vbuf[32];
  if (vlen >= sizeof (vbuf)) {
    reply.println("ERR:value too long");
    return;
  }
  for (uint8_t i = 0; i < vlen; i++) vbuf[i] = cmd[i];
  vbuf[vlen] = '\0';
  if (key == '!') {reply.println("ERR:JOGCFG retired; use X/Y/M");return;}
  if (key == '~' || key == '&') {
    uint32_t id = 0;
    float delta = 0;
    const char * rest = nullptr;
    if (key == '&') {
      if (parseJogId(vbuf, id, rest) && * rest == '\0') positionJog.heartbeat(id, millis());
      return;
    }
    if (!parseJogFrame(vbuf, id, delta)) {
      reply.println("ERR:invalid jog");
      return;
    }
    if (positionJog.newer(id)) {
      if (delta != 0 && (remote::isActive() || positionHoldSuspended || positionJog.active || imuFailCount != 0 || fabsf(pitch - balanceAngleOffset) > 5 || speedKp <= 0.000001f || !control::positionLoopActive() || !encoder1Trusted)) {
        reply.println("ERR:jog needs upright idle vehicle");
        return;
      }
      if (delta == 0) {
        positionJog.start(id, 0, vehiclePosition, rawSpeedEncoderMode, millis());
        remote::captureCurrentPositionTarget();
      } else {
        remote::positionHold();
        speedCmd = 0.0f;
        remote::captureCurrentPositionTarget();
        if (!positionJog.start(id, delta, vehiclePosition, rawSpeedEncoderMode, millis())) {
          reply.println("ERR:distance unsupported");
          return;
        }
        targetVehiclePosition = positionJog.reference;
        positionHoldWasEnabled = positionKp > 0.000001f;
      }
    }
    if (id == positionJog.sequence) positionJog.heartbeat(id, millis());
    reply.print("JOG ");
    reply.print((unsigned long) positionJog.sequence);
    reply.print(' ');
    reply.print((int) positionJog.active);
    reply.print(' ');
    reply.println(positionJog.reason);
    return;
  }
  if (key == '^' || key == '@') {
    float turn, forward;
    if (!remote::parseManualMotion(vbuf, turn, forward)) {
      reply.println("ERR:invalid motion");
      return;
    }
    if (key == '@' && (turn != 0 || forward != 0)) {
      reply.println("ERR:use fixed-angle ^ command");
      return;
    }
    if (forward != 0 && fabsf(forward) > ManualPitchControl::maxAngle) {
      reply.println("ERR:forward gear out of range");
      return;
    }
    if (turn != 0 && positionJog.active) remote::stopPositionJog(PositionJog::STOP);
    if (forward != 0 && !manualForward.busy(millis())) {
      float currentOffset = targetBalanceAngle - balanceAngleOffset;
      if (manualForward.needsZero || imuFailCount != 0 || fabsf(pitch - balanceAngleOffset) > 5 || !isfinite(currentOffset) || fabsf(currentOffset) > ManualPitchControl::maxAngle) {
        reply.println("ERR:angle hold needs upright ready vehicle");
        return;
      }
      manualForward.seed(currentOffset);  // no jump from the current normal-loop target
    }
    uint32_t now = millis();
    manualTurn.command(turn, now);
    manualForward.command(forward, now);
    reply.println("MOTION OK");
    return;
  }
  {
    char c0 = vbuf[0];
    if (!((c0 >= '0' && c0 <= '9') || c0 == '-' || c0 == '.')) return;
  }
  char * valueEnd = nullptr;
  float val = strtof(vbuf, & valueEnd);
  if (valueEnd == vbuf || * valueEnd != '\0' || !isfinite(val)) {
    reply.println("ERR:invalid value");
    return;
  }
  switch(toupper((unsigned char)key)) {
    case 'P':balanceKp=val=clampf(val,0,200);break;
    case 'D':balanceKd=val=clampf(val,0,50);break;
    case 'O':balanceAngleOffset=val=clampf(val,-30,30);break;
    case 'L':BALANCE_OUTPUT_LIMIT_HZ=val=clampf(val,0,MAX_STEP_HZ);break;
    case 'S':MAX_WHEEL_ACCEL_MPS2=val=clampf(val,.01f,10);break;
    case 'K':speedKp=val=clampf(val,0,50);break;
    case 'I':speedKi=val=clampf(val,0,50);break;
    case 'N':MAX_SPEED_ANGLE=val=clampf(val,.1f,10);break;
    case 'X':{
      const bool enabled=control::positionLoopActive();
      positionKp=val=clampf(val,0,10);
      if(enabled!=control::positionLoopActive())remote::captureCurrentPositionTarget();
      break;
    }
    case 'Y':MAX_POSITION_RETURN_SPEED=val=clampf(val,0,112);break;
    case 'M':POSITION_DEADBAND_COUNT=val=clampf(val,0,100);break;
    case 'T':turnKp=val;break;
    case 'U':turnKd=val;break;
    case 'V':manualTurn.command(val,millis());break;
    case 'C':
      remote::captureCurrentPositionTarget();
      positionJog.goal=targetVehiclePosition; // explicit user request to replace the endpoint
      break;
    default:reply.println("ERR:retired or unknown parameter; PID uses P/D/O/L/S/K/I/N/X/Y/M/T/U");return;
  }
  markDirtyIfParam(key);  // 改过就要提示"未保存"
  prepareCommandResponse();
  reply.print(key);
  reply.print("=");
  reply.print(val, 3);
  reply.println(" OK");
}

}  // namespace panel
