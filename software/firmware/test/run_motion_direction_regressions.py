"""Run old and corrected actual cascade functions against physical direction checks."""
from pathlib import Path
import re,subprocess,tempfile
root=Path(__file__).resolve().parents[1];src=root/'src'
state=(src/'core/state.h').read_text(encoding='utf-8')
globals_='\n'.join(t+' '+n+'{};' for t,n in re.findall(r'^extern\s+(?:volatile\s+)?(float|bool|int|uint32_t|uint16_t|uint8_t|int32_t)\s+(\w+)\s*;',state,re.M))
def extract(s,name):
 a=re.search(r'^(?:bool|void) '+name+r'\(',s,re.M).start();b=s.index('{',a);end=b+1;depth=1
 while depth:depth+=(s[end]=='{')-(s[end]=='}');end+=1
 return s[a:end]
program=r"""
#include <cmath>
#include <cstdio>
#include <cstdint>
using std::isfinite;
GLOBALS
uint32_t millis(){return 100;}
float clampf(float x,float lo,float hi){return fmaxf(lo,fminf(x,hi));}
constexpr float CONTROL_DT=.0025f,MOTION_RAMP_DT_RATIO=.2f,POS_ERR_CLAMP=200;
constexpr float POSITION_RETURN_DECEL=10;
constexpr float SPEED_ANGLE_SLEW_DEG_PER_UPDATE=.1f,SPEED_INTEGRAL_DECAY_BIG_ANGLE=.95f;
constexpr uint32_t SP_CMD_TIMEOUT_MS=500;
namespace control {
float speedMeasTauS=0;
void clearMotionIntegrator();
FUNCTIONS
}
void reset(){
 speedKp=.1f;speedKi=speedKd=0;speedLoopDirection=-1;
 speedCmd=targetForwardSpeed=vehicleSpeed=vehicleSpeedFiltered=0;
 positionKp=vehiclePosition=rampTargetCount=0;SPEED_ERROR_DEADBAND=0;
 MAX_TARGET_FORWARD_SPEED=30;MAX_SPEED_ANGLE=.8f;SPEED_INTEGRAL_LIMIT=50;
 POSITION_DEADBAND_COUNT=0;MAX_POSITION_RETURN_SPEED=2;
 outerLoopAuthority=1;balanceAngleOffset=1.1f;pitch=1.1f;
 OUTER_FULL_ANGLE_DEG=5;OUTER_DISABLE_ANGLE_DEG=10;lastSpeedCmdMs=100;
 control::clearSpeedLoopForMotionBypass();
}
void step(){control::outerLoop(false,false,false,false,0);}
int main(){
 int failures=0;
 // Independent empirical plant mapping: legacy v>0 is backward; target angle above O drives backward.
 reset();vehicleSpeed=8;step();if(!(speedAngleCorrection<0))++failures;
 reset();vehicleSpeed=-8;step();if(!(speedAngleCorrection>0))++failures;
 // Desired reverse velocity: external SP +2 -> internal -2, angle must be above O.
 reset();speedCmd=-2;step();if(!(speedAngleCorrection>0))++failures;
 // Reverse overspeed must produce forward braking, not more reverse drive.
 reset();speedCmd=-2;vehicleSpeed=8;step();if(!(speedAngleCorrection<0))++failures;
 reset();speedCmd=2;vehicleSpeed=-8;step();if(!(speedAngleCorrection>0))++failures;
 // A forward ramp must decrement legacy position; its trim must reinforce forward motion.
 reset();positionKp=.02f;speedCmd=2;step();if(!(rampTargetCount<0&&targetForwardSpeed>2))++failures;
 // Total target includes FF/manual contribution, and must remain within N both ways.
 reset();speedAngleCorrection=.8f;control::updateAuthority(1,.48f);
 if(fabsf(targetBalanceAngle-balanceAngleOffset)>.80001f)++failures;
 reset();speedAngleCorrection=-.8f;control::updateAuthority(1,-.48f);
 if(fabsf(targetBalanceAngle-balanceAngleOffset)>.80001f)++failures;
 // Reset must seed the filter in the same coordinate used during normal feedback.
 reset();vehicleSpeed=8;control::clearMotionIntegrator();if(vehicleSpeedFiltered!=-8)++failures;
 // SP zero at nonzero speed must request a braking angle, including after a filter reset.
 reset();vehicleSpeed=8;control::clearMotionIntegrator();step();if(!(speedAngleCorrection<0))++failures;
 printf("direction/total-angle checks: %d failures / 10\n",failures);
 return failures;
}
""".replace('GLOBALS',globals_)
versions={'before':subprocess.check_output(['git','show','HEAD:software/firmware/src/control/cascade.cpp'],cwd=root.parents[1]).decode('utf-8'),
          'after':(src/'control/cascade.cpp').read_text(encoding='utf-8')}
with tempfile.TemporaryDirectory() as d:
 for tag,source in versions.items():
  code=program.replace('FUNCTIONS','\n'.join(extract(source,n) for n in ['positionLoopActive','outerLoop','updateAuthority','clearSpeedLoopForMotionBypass','clearMotionIntegrator']))
  cpp=Path(d)/(tag+'.cpp');exe=Path(d)/(tag+'.exe');cpp.write_text(code,encoding='utf-8')
  subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror',str(cpp),'-o',str(exe)],check=True)
  result=subprocess.run([str(exe)],capture_output=True,text=True)
  print(tag+': '+result.stdout.strip())
  if tag=='before' and result.returncode==0:raise SystemExit('fixture did not reproduce old defect')
  if tag=='after' and result.returncode!=0:raise SystemExit('corrected source failed')
print('PASS: defect reproduced on original source; corrected source passed all 10 checks')
