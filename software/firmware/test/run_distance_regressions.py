"""Actual distance parser/planner/cascade integration on host; no hardware claim."""
from pathlib import Path
import re, subprocess
root=Path(__file__).resolve().parents[1];src=root/'src';out=root.parents[1]/'tmp/distance-regressions'
out.mkdir(parents=True,exist_ok=True)
def block(s,start):
    end=s.index('{',start)+1;depth=1
    while depth:depth+=(s[end]=='{')-(s[end]=='}');end+=1
    return s[start:end]
def fn(s,name):return block(s,re.search(r'^(?:static |inline )?(?:bool|void|float) '+name+r'\(',s,re.M).start())
def struct(s,name):return block(s,s.index('struct '+name+' {'))+';'
state=(src/'core/state.h').read_text(encoding='utf-8-sig')
globals_='\n'.join(t+' '+n+'{};' for t,n in re.findall(r'^extern\s+(?:volatile\s+)?(float|bool|int|uint32_t|uint16_t|uint8_t|int32_t)\s+(\w+)\s*;',state,re.M))
header=(src/'remote/position_jog.h').read_text(encoding='utf-8-sig')
cascade=(src/'control/cascade.cpp').read_text(encoding='utf-8-sig')
position=(src/'remote/position_jog.cpp').read_text(encoding='utf-8-sig')
remote=(src/'remote/remote_control.cpp').read_text(encoding='utf-8-sig')
cmd=(src/'panel/cmd.cpp').read_text(encoding='utf-8-sig')
program=r'''
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cerrno>
#include <cctype>
#include <cstring>
#include <cstdio>
#include <cassert>
#include <initializer_list>
using std::isfinite;
GLOBALS
constexpr float CONTROL_DT=.0025f,MOTION_RAMP_DT_RATIO=.2f,POS_ERR_CLAMP=60;
constexpr float POSITION_RETURN_DECEL=10;
constexpr float SPEED_ANGLE_SLEW_DEG_PER_UPDATE=.1f,SPEED_INTEGRAL_DECAY_BIG_ANGLE=.95f;
constexpr float BODY_FORWARD_SIGN=-1,kLeanFF=.06f;
constexpr uint32_t SP_CMD_TIMEOUT_MS=500;
float clampf(float x,float lo,float hi){return fmaxf(lo,fminf(x,hi));}
struct ManualTurnControl{static float clamp(float x,float lo,float hi){return clampf(x,lo,hi);}};
CLASSES
PARSERS
PositionJog positionJog;
PositionLeanControl positionLean;
PositionSpeedReference positionSpeedReference;
struct {float applied=0,errorGain=0;}motionLean;
uint32_t nowMs=100;
uint32_t millis(){return nowMs;}
void noInterrupts(){}void interrupts(){}
float odomPosition=0;
struct {float update(int32_t,int32_t,int){return odomPosition;}}positionOdom;
bool manualBusy=false;int errors=0;
struct QueuedBtReply {
 void println(const char* s){if(std::strncmp(s,"ERR:",4)==0)++errors;}
 template<typename T>void print(T){} template<typename T>void print(T,int){}
 template<typename T>void println(T){}template<typename T>void println(T,int){}
 void println(){}
};
namespace control {
float speedMeasTauS=0;void clearMotionIntegrator();
CONTROL
}
namespace remote {
void captureCurrentPositionTarget();void stopPositionJog(int);
bool isActive(){return manualBusy;}
void positionHold(){vehiclePosition=odomPosition;}
bool motionDriveTick(){return false;}
float motionLeanFeedForward(){return BODY_FORWARD_SIGN*kLeanFF*speedCmd;}
REMOTE
}
COMMAND
void jog(char key,const char* vbuf){QueuedBtReply reply;JOG_BRANCH}
void sp(const char* s){QueuedBtReply reply;handleTunableCommand(s,strlen(s),reply);}
void reset(){
 positionJog=PositionJog();positionLean=PositionLeanControl();positionSpeedReference.reset();
 positionKp=.02f;speedKp=.1f;speedKi=speedKd=0;speedLoopDirection=-1;
 speedCmd=vehiclePosition=odomPosition=rampTargetCount=targetVehiclePosition=0;
 targetForwardSpeed=vehicleSpeed=vehicleSpeedFiltered=0;SPEED_ERROR_DEADBAND=.5f;
 MAX_TARGET_FORWARD_SPEED=30;MAX_SPEED_ANGLE=.8f;SPEED_INTEGRAL_LIMIT=50;
 POSITION_DEADBAND_COUNT=2;MAX_POSITION_RETURN_SPEED=2;
 balanceAngleOffset=pitch=0;outerLoopAuthority=1;OUTER_FULL_ANGLE_DEG=5;OUTER_DISABLE_ANGLE_DEG=10;
 nowMs=lastSpeedCmdMs=100;encoder1Trusted=true;encoder2Trusted=false;rawSpeedEncoderMode=1;
 positionHoldSuspended=manualBusy=false;motionLean.applied=0;errors=0;
 control::clearSpeedLoopForMotionBypass();
}
void tick(){bool jp=false,ja=false;remote::tick100(jp,ja);control::outerLoop(jp,ja,false,false,remote::jogLeanOffset());}
int main(){
 reset();jog('~',"1,108");assert(positionJog.active&&positionJog.goal==108&&errors==0);
 nowMs+=10;tick();assert(targetForwardSpeed<0&&remote::leanOffset()>0&&positionLean.applied==0);
 float ref=positionJog.reference;jog('~',"1,108");assert(positionJog.reference==ref&&positionJog.goal==108);
 jog('~',"2,108");assert(errors==1&&positionJog.sequence==1); // no overlapping new move
 sp("SP 0");assert(!positionJog.active&&positionJog.reason==PositionJog::STOP);
 reset();jog('~',"1,-108");nowMs+=10;tick();assert(targetForwardSpeed>0&&remote::leanOffset()<0);
 reset();positionKp=0;jog('~',"1,108");assert(!positionJog.active&&errors==1);
 reset();manualBusy=true;jog('~',"1,108");assert(!positionJog.active&&errors==1);
 reset();jog('~',"1,201");assert(!positionJog.active&&errors==1);
 reset();jog('~',"1,108");nowMs+=1001;tick();assert(!positionJog.active&&positionJog.reason==PositionJog::LINK_LOST&&targetVehiclePosition==vehiclePosition);
 reset();jog('~',"1,108");encoder1Trusted=false;encoder2Trusted=true;nowMs+=10;tick();assert(!positionJog.active&&positionJog.reason==PositionJog::SOURCE_CHANGED);
 reset();jog('~',"1,108");odomPosition=vehiclePosition=30;jog('~',"2,0");assert(!positionJog.active&&targetVehiclePosition==30);
 reset();targetVehiclePosition=4;control::outerLoop(true,false,false,false,0);
 assert(targetForwardSpeed<0&&speedAngleCorrection>0); // tiny position trim survives J
 reset();targetVehiclePosition=4;control::outerLoop(false,false,false,false,0);
 assert(targetForwardSpeed<0&&speedAngleCorrection>0); // same fine correction after arrival/parking
 for(float delta:{108.f,-108.f,194.4f,-194.4f}){
   reset();assert(positionJog.start(1,delta,0,1,nowMs));float previousRef=0;
   for(unsigned n=0;n<1100&&positionJog.active;n++){
     nowMs+=10;positionJog.heartbeat(1,nowMs);vehiclePosition=odomPosition=positionJog.reference;
     float oldV=positionJog.referenceSpeed;tick();
     assert(fabsf(positionJog.reference-previousRef)<=.601f);
     assert(fabsf(positionJog.referenceSpeed-oldV)<=.0301f||!positionJog.active);
     assert(positionLean.applied==0);previousRef=positionJog.reference;
   }
   assert(!positionJog.active&&positionJog.reason==PositionJog::ARRIVED);
   assert(fabsf(targetVehiclePosition-delta)<.001f&&fabsf(rampTargetCount-delta)<.001f);
 }
 reset();positionJog.start(1,108,0,1,nowMs);positionJog.reference=positionJog.goal;
 // Small accepted center error must not redefine the requested endpoint as actual position.
 odomPosition=vehiclePosition=110;
 for(int i=0;i<210&&positionJog.active;i++){nowMs+=10;positionJog.heartbeat(1,nowMs);tick();}
 assert(positionJog.reason==PositionJog::ARRIVED&&targetVehiclePosition==108);
 JogArrivalWindow window;
 for(int n=0;n<200;n++)assert(!window.update(100,100,0,float(n),0,.01f));
 window.reset();bool arrived=false;
 for(int n=0;n<220&&!arrived;n++)arrived=window.update(100,100,0,100+20*std::sin(n*.01f*4*3.14159265f),999,.01f);
 assert(arrived); // settle by position windows, not an instantaneous speed sample
 reset();positionJog.start(1,108,0,1,nowMs);nowMs+=15001;positionJog.heartbeat(1,nowMs);tick();
 assert(!positionJog.active&&positionJog.reason==PositionJog::TIMEOUT&&targetVehiclePosition==vehiclePosition);
 // 2026-11-27 实测回放：烧录后静置位置（4 Hz、48 点=12 s、p2p 167 count）。
 // goal 取该段均值（模拟"已停在中心"）。旧判据(|err|<=5, net<=10, p2p<=60)永不成立；
 // 新判据应在 ~6 s（24 个采样）内判定到位。这是本次改阈值的直接证据。
 {
  const float realPos[48]={-2171,-2221,-2190,-2111,-2060,-2054,-2094,-2126,-2105,-2103,-2145,-2136,
    -2103,-2130,-2157,-2125,-2121,-2155,-2151,-2113,-2136,-2182,-2168,-2151,-2185,-2200,-2177,-2177,
    -2210,-2178,-2135,-2146,-2169,-2143,-2114,-2128,-2134,-2104,-2134,-2170,-2149,-2123,-2144,-2160,
    -2124,-2120,-2166,-2144};
  const float goal=-2142.5f;
  JogArrivalWindow wNew;bool arrivedNew=false;
  for(int rep=0;rep<4&&!arrivedNew;rep++)
   for(int i=0;i<48;i++){if(wNew.update(goal,goal,0,realPos[i],0,.25f)){arrivedNew=true;break;}}
  assert(arrivedNew);
  // 同一数据按旧阈值复算：必须永不成立（证明旧判据与实测摆幅矛盾）。
  bool oldArrived=false;int good=0;float elapsed=0,sum=0,first=0,low=0,high=0;bool init=false;
  for(int rep=0;rep<4&&!oldArrived;rep++)
   for(int i=0;i<48;i++){
    const float p=realPos[i];
    if(!init){first=low=high=p;init=true;}
    low=fminf(low,p);high=fmaxf(high,p);elapsed+=.25f;sum+=p*.25f;
    if(elapsed<.9999f)continue;
    const float err=goal-sum/elapsed;
    const bool g=fabsf(err)<=5&&fabsf((p-first)*.05f/elapsed)<=1&&fabsf(p-first)<=10&&high-low<=60;
    good=g?good+1:0;elapsed=sum=0;init=false;
    if(good>=2)oldArrived=true;
   }
  assert(!oldArrived);
 }
 puts("PASS: actual hybrid parser/planner/cascade: +/- distance, retry, heartbeat/stop/source/timeout guards, one position controller, endpoint retention and window arrival");
}
'''
program=program.replace('GLOBALS',globals_).replace('CLASSES','\n'.join(struct(header,n) for n in ['PositionSpeedReference','PositionLeanControl','JogArrivalWindow','PositionJog']))
program=program.replace('PARSERS','\n'.join(fn(header,n) for n in ['parseJogId','parseJogFrame']))
program=program.replace('\nCONTROL\n','\n'+'\n'.join(fn(cascade,n) for n in ['positionLoopActive','outerLoop','clearSpeedLoopForMotionBypass','clearMotionIntegrator'])+'\n')
program=program.replace('REMOTE','\n'.join(fn(position,n) for n in ['captureCurrentPositionTarget','stopPositionJog','positionJogTick','positionHold100'])+'\n'+'\n'.join(fn(remote,n) for n in ['tick100','leanOffset','jogLeanOffset']))
program=program.replace('COMMAND',fn(cmd,'handleTunableCommand')).replace('JOG_BRANCH',block(cmd,cmd.index("  if (key == '~' || key == '&') {")))
cpp=out/'distance.cpp';exe=out/'distance.exe';cpp.write_text(program,encoding='utf-8')
subprocess.run(['C:/G++/mingw64/bin/g++.exe','-std=c++17','-Wall','-Wextra','-Werror','-DCONTROL_SCHEME=1','-DWSC_INTERNAL_VELOCITY_LOOP=0',str(cpp),'-o',str(exe)],check=True)
result=subprocess.run([str(exe)],capture_output=True,text=True)
(out/'results.log').write_text(result.stdout+result.stderr,encoding='utf-8');print(result.stdout+result.stderr)
if result.returncode:raise SystemExit(result.returncode)
orig=program[:program.index('int main(){')]+'''int main(){reset();jog('~',"1,108");assert(!positionJog.active&&errors==1);puts("PASS: original WSC mode rejects external distance control");}'''
cpp=out/'wsc-original.cpp';exe=out/'wsc-original.exe';cpp.write_text(orig,encoding='utf-8')
subprocess.run(['C:/G++/mingw64/bin/g++.exe','-std=c++17','-Wall','-Wextra','-Werror','-DCONTROL_SCHEME=1','-DWSC_INTERNAL_VELOCITY_LOOP=1',str(cpp),'-o',str(exe)],check=True)
subprocess.run([str(exe)],check=True)
