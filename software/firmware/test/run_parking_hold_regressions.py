"""Exercise actual cascade, SP command and capture functions with host fixtures."""
from pathlib import Path
import re
import subprocess

root = Path(__file__).resolve().parents[1]
repo = root.parents[1]
src = root / 'src'
out = repo / 'tmp/parking-hold-regressions'
out.mkdir(parents=True, exist_ok=True)
state = (src / 'core/state.h').read_text(encoding='utf-8-sig')
globals_ = '\n'.join(t + ' ' + n + '{};' for t, n in re.findall(
    r'^extern\s+(?:volatile\s+)?(float|bool|int|uint32_t|uint16_t|uint8_t|int32_t)\s+(\w+)\s*;', state, re.M))


def extract(source, name):
    start = re.search(r'^(?:static )?(?:bool|void) ' + name + r'\(', source, re.M).start()
    end = source.index('{', start) + 1
    depth = 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


program = r'''
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cctype>
#include <cstring>
using std::isfinite;
GLOBALS
uint32_t nowMs=100;
uint32_t millis(){return nowMs;}
void noInterrupts(){} void interrupts(){}
float clampf(float x,float lo,float hi){return fmaxf(lo,fminf(x,hi));}
constexpr float CONTROL_DT=.0025f,MOTION_RAMP_DT_RATIO=.2f,POS_ERR_CLAMP=60;
constexpr float POSITION_RETURN_DECEL=10;
constexpr float SPEED_ANGLE_SLEW_DEG_PER_UPDATE=.1f,SPEED_INTEGRAL_DECAY_BIG_ANGLE=.95f;
constexpr uint32_t SP_CMD_TIMEOUT_MS=500;
struct {float errorGain=0;} motionLean;
struct {bool active=false;void cancel(int){active=false;}} positionJog;
struct PositionJog {enum {STOP=1};};
struct {float applied=0;} positionSpeedReference;
float odomPosition=0;
struct {float update(int32_t,int32_t,int){return odomPosition;}} positionOdom;
struct QueuedBtReply {
 template<typename T> void print(T){} template<typename T> void print(T,int){}
 template<typename T> void println(T){} template<typename T> void println(T,int){}
 void println(){}
};
namespace remote { CAPTURE REMOTE_STOP }
namespace control {
float speedMeasTauS=0;
void clearMotionIntegrator();
FUNCTIONS
}
COMMAND
void command(const char* s){QueuedBtReply reply;handleTunableCommand(s,strlen(s),reply);}
void step(){control::outerLoop(false,false,false,false,0);}
void reset(){
 speedKp=.1f;speedKi=speedKd=0;speedLoopDirection=-1;
 speedCmd=targetForwardSpeed=vehicleSpeed=vehicleSpeedFiltered=0;
 vehiclePosition=rampTargetCount=targetVehiclePosition=odomPosition=0;
 positionKp=.02f;SPEED_ERROR_DEADBAND=.5f;
 MAX_TARGET_FORWARD_SPEED=30;MAX_SPEED_ANGLE=.8f;SPEED_INTEGRAL_LIMIT=50;
 POSITION_DEADBAND_COUNT=2;MAX_POSITION_RETURN_SPEED=2;
 outerLoopAuthority=1;balanceAngleOffset=pitch=0;
 OUTER_FULL_ANGLE_DEG=5;OUTER_DISABLE_ANGLE_DEG=10;
 nowMs=lastSpeedCmdMs=100;encoder1Trusted=true;encoder2Trusted=false;
 control::clearSpeedLoopForMotionBypass();
}
int failures=0,checks=0;
void check(bool ok,const char* name){++checks;if(!ok){++failures;printf("FAIL: %s\n",name);}}
bool near(float a,float b){return fabsf(a-b)<.00001f;}
int main(){
 reset();targetVehiclePosition=rampTargetCount=100;vehiclePosition=140;
 for(int i=0;i<100;i++)step();
 check(near(rampTargetCount,100)&&near(targetVehiclePosition,100),"stationary reference survives repeated ticks");
 check(targetForwardSpeed>0&&speedAngleCorrection<0,"backward displacement requests forward return");
 reset();targetVehiclePosition=rampTargetCount=100;vehiclePosition=60;step();
 check(targetForwardSpeed<0&&speedAngleCorrection>0,"forward displacement requests backward return");
 reset();targetVehiclePosition=rampTargetCount=100;vehiclePosition=400;step();
 check(near(rampTargetCount,100)&&near(targetVehiclePosition,100),"large displacement does not drag parking anchor");
 check(fabsf(targetForwardSpeed)<=MAX_POSITION_RETURN_SPEED,"return speed remains bounded");
 reset();vehiclePosition=1;step();check(near(targetForwardSpeed,0),"position deadband retained");
 reset();vehicleSpeed=.6f;step();check(speedAngleCorrection<0,"reduced J responds above 0.5");
 reset();vehicleSpeed=.4f;step();check(near(speedAngleCorrection,0),"reduced J still suppresses small noise");
 reset();odomPosition=vehiclePosition=75;command("SP -2");step();
 check(near(rampTargetCount,74.6f)&&targetForwardSpeed>=2,"forward command seeds current position and advances correct direction");
 reset();odomPosition=vehiclePosition=75;command("SP 2");step();
 check(near(rampTargetCount,75.4f)&&targetForwardSpeed<= -2,"backward command seeds current position and advances correct direction");
 odomPosition=vehiclePosition=93;command("SP 0");step();
 check(near(targetVehiclePosition,93)&&near(rampTargetCount,93),"stop captures actual position once");
 odomPosition=vehiclePosition=130;command("SP 0");step();
 check(near(targetVehiclePosition,93)&&near(rampTargetCount,93),"repeated stop heartbeat does not recapture");
 reset();odomPosition=vehiclePosition=250;targetVehiclePosition=rampTargetCount=10;
 remote::captureCurrentPositionTarget();
 check(near(targetVehiclePosition,250)&&near(rampTargetCount,250),"enable and C capture synchronize both references");
 reset();targetVehiclePosition=rampTargetCount=10;vehiclePosition=250;
 control::clearMotionIntegrator();step();
 check(near(targetVehiclePosition,250)&&near(rampTargetCount,250)&&near(targetForwardSpeed,0),"fault reset does not chase old reference");
 reset();targetVehiclePosition=rampTargetCount=10;vehiclePosition=250;
 speedCmd=2;lastSpeedCmdMs=1;nowMs=1000;step();
 check(near(speedCmd,0)&&near(targetVehiclePosition,250)&&near(rampTargetCount,250),"SP timeout captures new parking position");
 reset();targetVehiclePosition=rampTargetCount=10;vehiclePosition=250;
 targetVehiclePosition=250;step(); // existing remote manual-release capture
 check(near(rampTargetCount,250)&&near(targetForwardSpeed,0),"manual handoff consumes refreshed parking reference");
 reset();odomPosition=vehiclePosition=300;command("SP -30");
 for(int i=0;i<100;i++)step();
 check(near(rampTargetCount,240),"motion reference retains blocked-motion clamp");
 printf("%d failures / %d checks\n",failures,checks);return failures?1:0;
}
'''

for tag, base in [('before', repo / 'tmp/parking-hold-before'), ('current', src)]:
    cascade = (base / 'control/cascade.cpp').read_text(encoding='utf-8-sig')
    command = (base / 'panel/cmd.cpp').read_text(encoding='utf-8-sig')
    position = (base / 'remote/position_jog.cpp').read_text(encoding='utf-8-sig')
    code = program.replace('GLOBALS', globals_).replace('CAPTURE', extract(position, 'captureCurrentPositionTarget'))
    code = code.replace('REMOTE_STOP', extract(position, 'stopPositionJog'))
    code = code.replace('FUNCTIONS', '\n'.join(extract(cascade, n) for n in [
        'positionLoopActive', 'outerLoop', 'clearSpeedLoopForMotionBypass', 'clearMotionIntegrator']))
    code = code.replace('COMMAND', extract(command, 'handleTunableCommand'))
    cpp, exe = out / (tag + '.cpp'), out / (tag + '.exe')
    cpp.write_text(code, encoding='utf-8')
    subprocess.run(['C:/G++/mingw64/bin/g++.exe', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    '-static', str(cpp), '-o', str(exe)], check=True)
    result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=15)
    (out / (tag + '.log')).write_text(result.stdout + result.stderr, encoding='utf-8')
    print(tag + ':\n' + result.stdout)
    if (tag == 'current' and result.returncode) or (tag == 'before' and not result.returncode):
        raise SystemExit('Regression fixture expectation failed')
print('PASS: prior source reproduces parking defects; current source passes host checks')
