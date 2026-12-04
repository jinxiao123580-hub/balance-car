"""Actual PID/reference/capture functions and a nominal pendulum model; no hardware."""
from pathlib import Path
import re, subprocess, ast, json
fw=Path(__file__).resolve().parents[1];src=fw/'src';repo=fw.parents[1]
out=repo/'tmp/direct-pid-regressions';out.mkdir(parents=True,exist_ok=True)
def read(p):return (src/p).read_text(encoding='utf-8-sig')
def block(s,start):
 end=s.index('{',start)+1;d=1
 while d:d+=(s[end]=='{')-(s[end]=='}');end+=1
 return s[start:end]
def fn(s,name):return block(s,re.search(r'^(?:static |inline )?(?:bool|void|float) '+name+r'\(',s,re.M).start())
def struct(s,name):return block(s,s.index('struct '+name+' {'))+';'
def run(name,code):
 cpp=out/(name+'.cpp');exe=out/(name+'.exe');cpp.write_text(code,encoding='utf-8')
 subprocess.run(['C:/G++/mingw64/bin/g++.exe','-std=c++17','-O2','-Wall','-Wextra','-Werror','-static',
                 '-I'+str(src/'control'),'-I'+str(src/'panel'),str(cpp),'-o',str(exe)],check=True)
 p=subprocess.run([str(exe)],capture_output=True,text=True,timeout=25)
 (out/(name+'.log')).write_text(p.stdout+p.stderr,encoding='utf-8');print(p.stdout+p.stderr)
 assert p.returncode==0,name

balance=read('control/balance.cpp');cascade=read('control/cascade.cpp');position=read('remote/position_jog.cpp')
combined=balance+cascade
defined=set(re.findall(r'^(?:float|int|uint\d+_t|bool)\s+(\w+)\s*=',combined,re.M))
declarations=re.findall(r'^extern\s+(?:volatile\s+)?(float|bool|int|uint32_t|uint16_t|uint8_t|int32_t)\s+(\w+)\s*;',read('core/state.h'),re.M)
globals_='\n'.join('extern '+t+' '+n+';' for t,n in declarations)+'\n'
globals_+='\n'.join(t+' '+n+'{};' for t,n in declarations if n not in defined)
cfg=read('core/cfg.h')
constants='\n'.join(re.search(r'^const (?:float|uint32_t) '+n+r'\s*=\s*[^;]+;',cfg,re.M).group(0) for n in ['CONTROL_DT','MOTION_RAMP_DT_RATIO','POS_ERR_CLAMP','SP_CMD_TIMEOUT_MS','MAX_STEP_HZ'])
bare=lambda s:re.sub(r'^#include[^\n]*\n','',s,flags=re.M)
header=read('remote/position_jog.h')
classes='\n'.join(struct(header,n) for n in ['PositionOdometry','JogArrivalWindow','PositionJog'])
manual=struct(read('remote/manual_pitch.h'),'ManualPitchControl')
remote=read('remote/remote_control.cpp')
fixture=r'''
#define CONTROL_SCHEME 3
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <initializer_list>
#include <algorithm>
#include <string>
#include "step_pid.h"
using std::isfinite;
GLOBALS
CONSTANTS
uint32_t nowMs=100;uint32_t millis(){return nowMs;}
void noInterrupts(){}void interrupts(){}
float clampf(float x,float lo,float hi){return fmaxf(lo,fminf(x,hi));}
struct ManualTurnControl{static float clamp(float x,float lo,float hi){return clampf(x,lo,hi);}void clear(){}bool busy(uint32_t){return false;}};
CLASSES
MANUAL
PositionOdometry positionOdom;PositionJog positionJog;ManualPitchControl manualForward;ManualTurnControl manualTurn;
bool dirty=false;
namespace control {void outerLoop(bool,float=0);void clearMotionIntegrator();void resetSpeedEstimator(){}bool positionLoopActive();void resetWheelController();}
namespace remote {bool isActive();void captureCurrentPositionTarget();void stopPositionJog(int);}
BALANCE
CASCADE
namespace remote {
POSITION
REMOTE
}
struct QueuedBtReply{
 std::string last;
 template<class T>void print(T){}template<class T>void print(T,int){}
 void println(const char*s){last=s;}template<class T>void println(T){}template<class T>void println(T,int){}
};
void markDirtyIfParam(char){dirty=true;}
COMMAND
int failures=0,checks=0;
void check(bool ok,const char*s){++checks;if(!ok){++failures;printf("FAIL %s\n",s);}}
bool near(float a,float b,float tolerance=.00001f){return fabsf(a-b)<tolerance;}
void reset(){
 balanceKp=50;balanceKd=1;balanceAngleOffset=2;speedKp=6.8754935f;speedKi=6.8754935f;MAX_SPEED_ANGLE=3;MAX_WHEEL_ACCEL_MPS2=4;BALANCE_OUTPUT_LIMIT_HZ=9999;
 positionKp=1;MAX_POSITION_RETURN_SPEED=50;POSITION_DEADBAND_COUNT=.1f;MAX_TARGET_FORWARD_SPEED=30;
 speedCmd=vehiclePosition=rampTargetCount=targetVehiclePosition=vehicleSpeed=0;
 pitch=2;gyroPitchRate=0;encoder1Count=encoder2Count=0;encoder1Trusted=true;encoder2Trusted=false;
 nowMs=lastSpeedCmdMs=100;positionJog=PositionJog();positionOdom.reset(0,0);manualForward.clear();
 control::clearOutputDiagnostics();dirty=false;
}
'''
parts={'GLOBALS':globals_,'CONSTANTS':constants,'CLASSES':classes,'MANUAL':manual,
       'BALANCE':bare(balance),'CASCADE':bare(cascade),
       'POSITION':'\n'.join(fn(position,n) for n in ['positionHold','captureCurrentPositionTarget','stopPositionJog','positionJogTick']),
       'REMOTE':'static bool manualWasActive=false;\n'+'\n'.join(fn(remote,n) for n in ['isActive','tick','tick100','manualSpeed','resetFault']),
       'COMMAND':fn(read('panel/cmd.cpp'),'handleTunableCommand')}
for token,value in parts.items():fixture=fixture.replace('\n'+token+'\n','\n'+value+'\n')
fixture+='\nnamespace control {void setMotor1(float x){motor1LastCommandHz=x;}void setMotor2(float x){motor2LastCommandHz=x;}\n'+fn(read('control/motor.cpp'),'mixMotors')+'\n}\n'
code=fixture+r'''
int main(){
 reset();pitch=3;control::updateBalance();
 const float expected=50*.017453292519943295f*CONTROL_DT/.0000625f;
 check(near(finalBalanceOutput,expected,.001f),"degree->radian->acceleration->STEP conversion");
 check(near(targetBalanceAngle,balanceAngleOffset),"zero speed error leaves the mechanical baseline unchanged");
 reset();vehicleSpeed=10;control::updateBalance();
 check(finalBalanceOutput>0&&speedPContribution<0&&targetBalanceAngle<balanceAngleOffset,"backward overspeed requests opposite lean and balances through the single PD path");
 reset();targetForwardSpeed=10;control::updateBalance();
 check(finalBalanceOutput>0,"forward request initially moves wheels under the centre of mass");
 reset();pitch=32;control::updateBalance();
 check(near(balanceAccelLimitedOutput,4)&&near(finalBalanceOutput,160,.001f),"single physical acceleration cap integrates at 400Hz");
 BALANCE_OUTPUT_LIMIT_HZ=100;for(int i=0;i<400;i++)control::updateBalance();
 check(near(finalBalanceOutput,100),"maximum wheel speed bounds the sole integrator");
 pitch=-28;control::updateBalance();check(finalBalanceOutput<100,"reversal immediately releases the saturated wheel command");
 control::clearMotionIntegrator();check(finalBalanceOutput==0&&integratedMotorSpeedCommand==0,"ST/fault reset clears the actual wheel integrator");
 reset();vehiclePosition=108;control::outerLoop(false);
 check(near(targetForwardSpeed,.216f,.001f),"position correction enters the common bounded speed ramp");
 check(targetVehiclePosition==0&&rampTargetCount==0,"parking goal stays fixed after displacement");
 vehiclePosition=-108;control::outerLoop(false);check(near(targetForwardSpeed,0),"reversal first decelerates the speed request to zero");
 control::outerLoop(false);check(targetForwardSpeed<0,"reverse position correction follows the common ramp");
 reset();vehiclePosition=.5f;vehicleSpeed=10;control::outerLoop(false);control::updateBalance();
 check(targetForwardSpeed==0&&finalBalanceOutput>0,"inside position tolerance, velocity braking remains active");
 reset();positionKp=0;speedCmd=2;control::outerLoop(false);check(near(targetForwardSpeed,.216f),"X=0 retains the common speed ramp");
 reset();QueuedBtReply reply;handleTunableCommand("SP -2",5,reply);control::outerLoop(false);
 check(speedCmd==2&&rampTargetCount==vehiclePosition&&targetForwardSpeed>0&&targetForwardSpeed<2,"SP velocity mode uses a ramp without chasing a second position trajectory");
 handleTunableCommand("SP 0",4,reply);control::outerLoop(false);const float anchor=targetVehiclePosition;
 encoder1Count=-100;remote::positionHold();handleTunableCommand("SP 0",4,reply);
 check(targetVehiclePosition==anchor,"repeated stop heartbeats do not drag the parking anchor");
 handleTunableCommand("SV 6",4,reply);check(speedKp==6&&dirty,"SV accepts the new SI gain and marks it dirty");
 handleTunableCommand("SP 1junk",9,reply);check(reply.last=="ERR:invalid value","invalid motion packet is rejected atomically");
 reset();manualForward.command(2,nowMs);remote::tick(CONTROL_DT);control::outerLoop(false,remote::manualSpeed());
 check(near(remote::manualSpeed(),5)&&targetForwardSpeed>0&&targetForwardSpeed<5,"manual input uses the same velocity/reference controller");
 nowMs+=400;remote::tick(CONTROL_DT);control::outerLoop(false,remote::manualSpeed());
 check(remote::manualSpeed()==0&&near(targetVehiclePosition,vehiclePosition),"manual expiry captures one parking goal");
 for(float delta:{108.f,-108.f,540.f,-540.f,1080.f,-1080.f,10800.f,-10800.f}){
  reset();check(positionJog.start(1,delta,0,1,nowMs),"distance planner accepts both directions");
  for(int i=0;i<25000&&positionJog.active;i++){
   nowMs+=10;positionJog.heartbeat(1,nowMs);vehiclePosition=positionJog.reference;
   positionOdom.position=vehiclePosition;bool jog=false;remote::tick100(jog);control::outerLoop(jog);
  }
  check(positionJog.reason==PositionJog::ARRIVED&&near(targetVehiclePosition,delta,.001f),"arrival keeps the commanded endpoint");
 }
 control::StepPid c;const float a400=c.update(.01f,0,0,0,50,5,6,4,1,.0025f);
 c.reset();const float a500=c.update(.01f,0,0,0,50,5,6,4,1,.002f);
 check(near(a400/a500,1.25f),"integrator explicitly accounts for 400 vs 500Hz");
 c.update(NAN,0,0,0,50,5,6,4,1,.0025f);check(c.velocity==0,"invalid input cannot poison wheel state");


 reset();targetForwardSpeed=-3;control::outerLoop(true);control::updateBalance();
 check(motionFeedforwardSpeed==0&&targetBalanceAngle>balanceAngleOffset,"distance request reaches dynamic tilt without a direct STEP offset");
 const float first=targetBalanceAngle;
 for(int i=0;i<400;i++)control::updateBalance();
 check(targetBalanceAngle>first,"persistent speed error builds additional tilt through PI");
 reset();targetForwardSpeed=3;control::updateBalance();
 check(targetBalanceAngle<balanceAngleOffset,"reverse request reverses the target lean");
 reset();speedKi=0;vehicleSpeed=3;targetForwardSpeed=-3;control::updateBalance();
 check(near(targetBalanceAngle,balanceAngleOffset),"matching measured speed removes proportional lean");
 reset();speedKi=0;targetForwardSpeed=3;vehicleSpeed=-6;control::updateBalance();
 check(targetBalanceAngle>balanceAngleOffset,"overspeed asks for braking lean before the endpoint");
 reset();targetForwardSpeed=-3;for(int i=0;i<20000;i++)control::updateBalance();
 check(fabsf(speedAngleCorrection)<=2*MAX_SPEED_ANGLE&&fabsf(speedIContribution)<=MAX_SPEED_ANGLE,
       "P and I have independent bounded budgets during a blocked request");
 control::clearMotionIntegrator();control::updateBalance();
 check(near(speedIContribution,0)&&near(targetBalanceAngle,balanceAngleOffset),"reset clears both PI and wheel-speed state");
 // Replay the observed O=3, I=-2.9 deg case using the actual balance wrapper.
 reset();balanceAngleOffset=3;pitch=0;
 control::wheelController.speedIntegral=-2.9f/speedKi;
 targetForwardSpeed=10.8f;control::updateBalance();
 check(targetBalanceAngle<0&&speedPContribution<0,
       "recorded O3/I-2.9 state can command a negative forward tilt at 20mm/s");
 check(speedIContribution< -2.9f&&speedIContribution>=-MAX_SPEED_ANGLE,
       "speed integral still updates dynamically across the old shared angle boundary");
 for(float bias:{-2.9f,2.9f}){
  control::StepPid positive,negative;
  positive.speedIntegral=negative.speedIntegral=bias/6.8754935f;
  positive.update(0,0,0,.05f,50,1,6.8754935f,4,1,.0025f,6.8754935f,3);
  negative.update(0,0,0,-.05f,50,1,6.8754935f,4,1,.0025f,6.8754935f,3);
  check(near(positive.tiltDeg+negative.tiltDeg,2*bias,.0001f)&&
        positive.tiltDeg>bias&&negative.tiltDeg<bias,
        "mirrored requests retain equal opposite headroom at either integral bias");
  check(near(positive.tiltDeg-positive.speedI,-(negative.tiltDeg-negative.speedI),.0001f),
        "P headroom is symmetric independently of dynamic integral changes");
 }
 for(float direction:{-1.f,1.f}){
  control::StepPid limited;limited.speedIntegral=direction*3/6.8754935f;
  limited.update(0,0,0,direction*1,50,1,6.8754935f,4,1,.0025f,6.8754935f,3);
  check(near(limited.speedI,direction*3,.0001f)&&near(limited.tiltDeg,direction*6,.0001f),
        "integral at either bound leaves the full N-degree proportional allowance");
  check(fabsf(limited.acceleration)<=4&&fabsf(limited.velocity)<=1,
        "expanded angle allocation still uses the original actuator limits");
  limited.rawAcceleration=0;limited.velocity=0;
  limited.update(0,0,0,-direction*.02f,50,1,6.8754935f,4,1,.0025f,6.8754935f,3);
  check(fabsf(limited.speedI)<3,"opposite error immediately unwinds a bounded integral");
  control::StepPid saturated;saturated.speedIntegral=direction*.1f/6.8754935f;
  saturated.rawAcceleration=-direction*4;
  const float frozen=saturated.speedIntegral;
  saturated.update(0,0,0,direction*.02f,50,1,6.8754935f,4,1,.0025f,6.8754935f,3);
  check(near(saturated.speedIntegral,frozen),"acceleration saturation still blocks outward integral growth");
  saturated.rawAcceleration=-direction*4;saturated.velocity=0;
  saturated.update(0,0,0,-direction*.02f,50,1,6.8754935f,4,1,.0025f,6.8754935f,3);
  check(fabsf(saturated.speedIntegral)<fabsf(frozen),"acceleration saturation allows integral unwinding");
  saturated.rawAcceleration=0;saturated.velocity=-direction*1;
  const float speedFrozen=saturated.speedIntegral;
  saturated.update(0,0,0,direction*.02f,50,1,6.8754935f,4,1,.0025f,6.8754935f,3);
  check(near(saturated.speedIntegral,speedFrozen),"wheel-speed saturation still blocks outward integral growth");
 }
 control::StepPid resize;resize.speedIntegral=3/6.8754935f;resize.rawAcceleration=4;
 resize.update(0,0,0,0,50,1,6.8754935f,4,1,.0025f,6.8754935f,1);
 check(fabsf(resize.speedI)<=1.00001f,"reducing N enforces the new integral bound even at actuator saturation");
 resize.rawAcceleration=4;
 resize.update(0,0,0,0,50,1,6.8754935f,4,1,.0025f,20,1);
 check(fabsf(resize.speedI)<=1.00001f,"changing Ki preserves its independent angular bound");
 resize.update(0,0,0,1,50,1,6.8754935f,4,1,.0025f,0,3);
 check(resize.speedI==0&&resize.speedIntegral==0&&near(resize.tiltDeg,3),
       "I=0 leaves only the symmetric bounded proportional request");
 reset();QueuedBtReply speedReply;handleTunableCommand("SP -20",6,speedReply);
 float prior=0;bool bounded=true;
 for(int i=0;i<100;i++){
  nowMs+=10;lastSpeedCmdMs=nowMs;control::outerLoop(false);
  bounded=bounded&&fabsf(targetForwardSpeed-prior)<=.21601f;prior=targetForwardSpeed;
 }
 check(bounded&&near(targetForwardSpeed,20),"velocity ramp reaches the request beyond the retired 3-count cap");
 handleTunableCommand("SP 20",5,speedReply);bool crossed=false;
 for(int i=0;i<200;i++){
  nowMs+=10;lastSpeedCmdMs=nowMs;control::outerLoop(false);
  bounded=bounded&&fabsf(targetForwardSpeed-prior)<=.21601f;
  crossed=crossed||(prior>=0&&targetForwardSpeed<=0);prior=targetForwardSpeed;
 }
 check(bounded&&crossed&&near(targetForwardSpeed,-20),"reversal decelerates through zero at the same bounded rate");
 handleTunableCommand("SP 0",4,speedReply);control::outerLoop(false);
 check(targetForwardSpeed<0&&targetForwardSpeed>-20,"normal stop decelerates without a target-speed step");
 control::clearMotionIntegrator();control::outerLoop(false);
 check(targetForwardSpeed==0,"explicit reset clears the actual speed-request ramp");
 reset();MAX_TARGET_FORWARD_SPEED=10.8f;targetVehiclePosition=540;
 for(int i=0;i<100;i++){targetForwardSpeed=-10.8f;control::outerLoop(true);}
 check(near(targetForwardSpeed,-10.8f),"distance mode shares the selected 20mm/s range");
 reset();pitch=3;control::updateBalance();const float wheelBefore=integratedMotorSpeedCommand;
 speedCmd=5;lastSpeedCmdMs=0;nowMs=1000;control::outerLoop(false);
 check(speedCmd==0&&integratedMotorSpeedCommand==wheelBefore,"SP watchdog withdraws motion without clearing the live balance integrator");
 reset();speedCmd=5;finalBalanceOutput=2;control::mixMotors(0);
 check(motor1LastCommandHz==2&&motor2LastCommandHz==2,"velocity mode does not activate the legacy minimum-frequency jump");
 check(near(control::brakingSpeedForDistance(54),10.8f,.001f),"5mm remaining uses 40mm/s2: speed limit 20mm/s");
 check(near(control::brakingSpeedForDistance(337.5f),27,.001f),"50mm/s braking starts at 31.25mm, not 0.3125mm");
 for(float direction:{-1.f,1.f}){
  reset();MAX_TARGET_FORWARD_SPEED=27;positionJog.active=true;
  positionJog.goal=direction*540;vehiclePosition=direction*486;
  targetVehiclePosition=vehiclePosition; // no position correction: test the trajectory channel too
  for(int i=0;i<200;i++){targetForwardSpeed=-direction*27;control::outerLoop(true);}
  const float limit=control::brakingSpeedForDistance(54-1.08f);
  check(near(fabsf(targetForwardSpeed),limit,.001f)&&targetForwardSpeed*direction<0,
        "stationary endpoint envelope bounds the full request without feeding back its previous limit");
  MAX_WHEEL_ACCEL_MPS2=10;targetForwardSpeed=-direction*27;control::outerLoop(true);
  check(near(fabsf(targetForwardSpeed),limit,.001f),"inner wheel-acceleration limit does not change the endpoint envelope");
  reset();MAX_TARGET_FORWARD_SPEED=27;positionJog.active=true;positionJog.goal=direction*540;
  vehiclePosition=direction*550;targetVehiclePosition=vehiclePosition;
  targetForwardSpeed=-direction*27;control::outerLoop(true);
  check(targetForwardSpeed==0,"overshot endpoint withdraws an outward trajectory request");
  reset();MAX_TARGET_FORWARD_SPEED=27;positionJog.active=true;positionJog.goal=direction*540;
  vehiclePosition=positionJog.goal;targetVehiclePosition=vehiclePosition;
  targetForwardSpeed=-direction*27;control::outerLoop(true);
  check(targetForwardSpeed==0,"inside endpoint tolerance the trajectory cannot keep driving through");
 }
 reset();MAX_TARGET_FORWARD_SPEED=27;positionJog.active=true;positionJog.goal=10800;
 for(int i=0;i<200;i++){targetForwardSpeed=-27;control::outerLoop(true);}
 const float beforeBrake=targetForwardSpeed;vehiclePosition=10799;targetVehiclePosition=vehiclePosition;
 targetForwardSpeed=-27;control::outerLoop(true);
 check(near(targetForwardSpeed-beforeBrake,.216f,.001f),"unexpected near-end displacement brakes at the common slew, without a target-speed step");
 check(near(control::anticipatedEndpointSpeed(54,0,0),10.8f,.001f),"stationary planner retains the original zero-reserve envelope");
 check(control::anticipatedEndpointSpeed(43*10.8f,80*.54f,20*.54f)==0,
       "recorded 80mm/s overspeed withdraws a 20mm/s request 43mm before the goal");
 check(control::anticipatedEndpointSpeed(79*10.8f,115*.54f,50*.54f)==0,
       "recorded 115mm/s overspeed withdraws a 50mm/s request 79mm before the goal");
 check(control::anticipatedEndpointSpeed(10*10.8f,20*.54f,20*.54f)<20*.54f,
       "response reserve starts braking before the old 5mm boundary at 20mm/s");
 check(near(control::anticipatedEndpointSpeed(43*10.8f,-80*.54f,20*.54f),
            control::anticipatedEndpointSpeed(43*10.8f,0,20*.54f)),
       "velocity away from the endpoint does not consume inward stopping distance");
 for(float direction:{-1.f,1.f}){
  reset();MAX_TARGET_FORWARD_SPEED=10.8f;positionJog.active=true;positionJog.goal=direction*10800;
  for(int i=0;i<100;i++){targetForwardSpeed=-direction*10.8f;control::outerLoop(true);}
  const float previous=targetForwardSpeed;
  vehiclePosition=positionJog.goal-direction*43*10.8f;targetVehiclePosition=vehiclePosition;
  vehicleSpeed=direction*80*.54f;
  targetForwardSpeed=-direction*10.8f;control::outerLoop(true);
  check(near((targetForwardSpeed-previous)*direction,.216f,.001f),
        "measured overspeed starts smooth braking before the goal in both directions");
  for(int i=0;i<60;i++){targetForwardSpeed=-direction*10.8f;control::outerLoop(true);}
  check(near(targetForwardSpeed,0),"sustained endpoint overspeed fully withdraws the motion request");
 }
 reset();MAX_TARGET_FORWARD_SPEED=10.8f;positionJog.active=true;positionJog.goal=10800;
 vehicleSpeed=80*.54f;speedCmd=10.8f;
 for(int i=0;i<100;i++){lastSpeedCmdMs=nowMs;control::outerLoop(false);}
 check(near(targetForwardSpeed,10.8f),"distance-only anticipation leaves SP velocity mode unchanged");
 reset();pitch=3;control::updateBalance();const float priorWheel=integratedMotorSpeedCommand;
 const float priorIntegral=speedIntegral;positionJog.active=true;positionJog.goal=43*10.8f;
 vehicleSpeed=80*.54f;targetForwardSpeed=-10.8f;control::outerLoop(true);
 check(integratedMotorSpeedCommand==priorWheel&&speedIntegral==priorIntegral,
       "anticipatory braking does not reset wheel or speed PI state");
 for(float direction:{-1.f,1.f}){
  reset();positionJog.start(1,direction*540,0,1,nowMs);
  vehiclePosition=positionOdom.position=direction*108;
  positionJog.reference=direction*300;
  targetVehiclePosition=rampTargetCount=positionJog.reference;
  nowMs=positionJog.started+positionJog.timeoutMs+10;
  positionJog.heartbeat(1,nowMs);bool jog=true;remote::tick100(jog);
  check(jog&&positionJog.active&&positionJog.reason==PositionJog::TIMEOUT,
        "timeout reports overtime while retaining an active cancellable goal");
  check(near(targetVehiclePosition,direction*540)&&
        near(positionError,direction*432),"timeout retains the original control endpoint in both directions");
  control::outerLoop(jog);
  check(targetForwardSpeed*direction<0&&near(rampTargetCount,direction*540),
        "position correction keeps requesting travel toward the timed-out endpoint");
  vehiclePosition=positionOdom.position=direction*216;remote::positionHold();
  check(near(targetVehiclePosition,direction*540),"moving after timeout cannot drag the endpoint along");
  remote::stopPositionJog(PositionJog::STOP);
  check(near(targetVehiclePosition,vehiclePosition)&&near(positionJog.goal,direction*540),
        "explicit stop captures a parking point while retaining the original command record");
  reset();positionJog.start(1,direction*540,0,1,nowMs);
  vehiclePosition=positionOdom.position=direction*108;
  nowMs=positionJog.started+positionJog.timeoutMs+10;
  positionJog.heartbeat(1,nowMs);remote::tick100(jog);
  nowMs=positionJog.lastHeartbeat+PositionJog::JOG_HEARTBEAT_TIMEOUT_MS+10;
  remote::tick100(jog);
  check(positionJog.reason==PositionJog::LINK_LOST&&near(targetVehiclePosition,vehiclePosition),
        "lost heartbeat still cancels an overtime move at the current position");
  reset();positionJog.start(1,direction*540,0,1,nowMs);
  nowMs=positionJog.started+positionJog.timeoutMs+10;
  vehiclePosition=positionOdom.position=direction*540;
  for(int i=0;i<210&&positionJog.active;i++){
    nowMs+=10;positionJog.heartbeat(1,nowMs);remote::tick100(jog);
  }
  check(positionJog.reason==PositionJog::ARRIVED&&near(targetVehiclePosition,direction*540),
        "an overtime move can later satisfy arrival and retain the original goal");
 }
 printf("firmware PID: %d failures / %d checks\n",failures,checks);return failures?1:0;
}
'''
run('firmware',code)

# Nominal plant from reference mechanics, with its D=5 (not the vehicle D=1).
# This is a regression of the algorithm, not a validation of the vehicle gains.
code=fixture+r'''
int main(){
 for(int scenario=0;scenario<5;++scenario){
  reset();balanceKd=5;QueuedBtReply reply;handleTunableCommand("SP 0",4,reply);
  double x=0,v=0,theta=scenario==0?.0523598776:0,omega=0,maxTilt=0;
  double goal=scenario==1?.1:(scenario==2?-.1:0);
  targetVehiclePosition=rampTargetCount=goal*10800;
  for(int i=0;i<24000;++i){
   const double dt=CONTROL_DT;
   if(scenario==3&&i==2000){x+=.05;v+=.1;}
   encoder1Count=-std::lround(x*10800);remote::positionHold();
   vehicleSpeed=v*540;pitch=balanceAngleOffset+theta*57.295779513;gyroPitchRate=omega*57.295779513;
   if(i%4==0)control::outerLoop(false);
   control::updateBalance();
   const double requested=finalBalanceOutput*.0000625;
   const double actualAcceleration=(requested-v)/.035;
   const double angularAcceleration=51.9330535*(theta-(scenario==4?.0034906585:0))-5.72985343*omega-5.29569766*actualAcceleration;
   v+=actualAcceleration*dt;x+=v*dt;omega+=angularAcceleration*dt;theta+=omega*dt;
   maxTilt=std::max(maxTilt,std::fabs(theta));
  }
  printf("model %d: goal %.4fm final %.4fm speed %.5fm/s tilt %.4fdeg peak %.3fdeg\n",scenario,goal,x,v,theta*57.295779513,maxTilt*57.295779513);
  check(std::fabs(x-goal)<.005,"nominal model reaches/restores parking position within 5mm");
  check(std::fabs(v)<.005&&std::fabs(theta-(scenario==4?.0034906585:0))<.01,"nominal model reaches near-zero speed and upright");
  check(maxTilt<.35,"nominal model remains within 20deg");
 }
 printf("nominal model: %d failures / %d checks; not vehicle validation\n",failures,checks);
 return failures?1:0;
}
'''
run('nominal-model',code)

# Real flash scanner and actual import function; no writes to hardware.
tree=ast.parse((fw/'test/run_param_store_regressions.py').read_text(encoding='utf-8-sig'))
store=ast.literal_eval(next(n.value for n in tree.body if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='PROGRAM' for t in n.targets)))
store=store[:store.index('int main() {')]
params=read('panel/params.cpp');a=params.index('static const struct ParamSlotDef');b=params.index('static float paramDefaults',a)
helpers='#include <cctype>\nusing std::isfinite;\n'+globals_+'\n'+ '\n'.join(re.findall(r'^(?:float|int|uint\d+_t|bool)\s+\w+\s*=\s*[^;]+;',combined,re.M))
# Conditional historical definitions were removed, so every global occurs once.
helpers+='\nstatic constexpr float MAX_STEP_HZ=20000;\nfloat clampf(float x,float lo,float hi){return fmaxf(lo,fminf(x,hi));}\n'
helpers+=params[a:b]+'\nstatic float paramDefaults[ParamStore::PARAM_COUNT];\n'
# paramSlotIndexOf returns int; extract it directly.
start=re.search(r'^static int paramSlotIndexOf\(',params,re.M).start()
helpers+=block(params,start)+'\n'+fn(params,'paramApply')+'\n'+fn(params,'paramApplyStored')
store=store.replace('int main() {','int main() {')+helpers+r'''
int main(){
 for(unsigned i=0;i<PARAM_COUNT;i++)paramDefaults[i]=*paramSlots[i].ptr;
 for(unsigned version:{4u,5u,6u}){
  FakePort port(4*sizeof(Record),2);Record old={};old.magic=RECORD_MAGIC;old.version=version;old.count=PARAM_COUNT;old.seq=10;
  for(unsigned i=0;i<PARAM_COUNT;i++)old.values[i]=999;
  old.values[paramSlotIndexOf('O')]=1.23f;
  old.crc=crc32(&old,RECORD_PAYLOAD_BYTES);memcpy(port.raw(0),&old,sizeof(old));
  Store st;float values[PARAM_COUNT];auto scan=st.scan(port,values);
  assert(scan.found&&scan.version==version&&paramApplyStored(values,scan.version));
  assert(balanceKp==50&&balanceKd==1&&speedKp>6&&MAX_WHEEL_ACCEL_MPS2==4);
  assert(balanceAngleOffset==1&&speedKi>0&&MAX_SPEED_ANGLE==3);
  assert(port.eraseCount==0);
 }
 float values[PARAM_COUNT];fill(values,0);for(unsigned i=0;i<PARAM_COUNT;i++)values[i]=paramDefaults[i];
 values[paramSlotIndexOf('P')]=100;values[paramSlotIndexOf('K')]=.1f;
 values[paramSlotIndexOf('D')]=5;values[paramSlotIndexOf('O')]=2;
 assert(paramApplyStored(values,7)&&balanceKp==100&&fabsf(speedKp-.05729578f)<.00001f&&balanceKd==1&&balanceAngleOffset==2&&speedKi>0);
 assert(paramApplyStored(values,8)&&balanceKd==1&&balanceAngleOffset==2&&speedKi>0&&MAX_SPEED_ANGLE==3);
 values[paramSlotIndexOf('D')]=1;
 values[paramSlotIndexOf('P')]=45;values[paramSlotIndexOf('O')]=-.7f;values[paramSlotIndexOf('I')]=99;
 assert(!paramApplyStored(values,FORMAT_VERSION)&&balanceKp==45&&balanceAngleOffset==-.7f&&speedKi==50);
 puts("PASS profile v9: v4/v5/v6 gains migrated, v7/v8 K converted with O preserved and D=1, v9 tuning restored with D=1; no auto-SAVE");
}
'''
run('profile',store)
print('PASS: direct PID behavior, reference/command/arrival integration, nominal model and profile migration')

# Actual estimator tick: encoder 2 activity must never change either feedback.
est=read('control/speed_est.cpp')
extra='\n'.join(re.search(r'^const (?:float|uint\d+_t) '+n+r'\s*=\s*[^;]+;',cfg,re.M).group(0) for n in ['ENCODER_SPEED_LPF_ALPHA','POS_DIFF_WINDOW_S','SPEED_MISMATCH_TOL_BASE','SPEED_MISMATCH_CONFIRM'])
code=fixture.replace('void resetSpeedEstimator(){}','void resetSpeedEstimator();')+'\n'+extra+r'''
namespace control {
static float posDiffSpeed=0,posDiffRef=0;
static uint8_t posDiffDivider=0,speedMismatchCount=0;
static bool posDiffSeeded=false;
static const uint8_t POS_DIFF_TICKS=(uint8_t)(POS_DIFF_WINDOW_S/(CONTROL_DT*4));
static const float POS_DIFF_JUMP_COUNT=150;
'''+fn(est,'predictVehicleSpeedKalman')+'\n'+fn(est,'correctVehicleSpeedKalman')+'\n'+fn(est,'tick100')+'\n'+fn(est,'resetSpeedEstimator')+r'''
}
int main(){
 reset();QueuedBtReply reply;handleTunableCommand("SV 6",4,reply);
 SPEED_KALMAN_R_LOW_SPEED=.2f;SPEED_KALMAN_R_NORMAL=.08f;speedKalmanP=1;
 encoderSpeed1=encoderSpeed2=vehicleSpeed=0;lastEncoder1Count=lastEncoder2Count=0;
 for(int i=0;i<120;i++){
  encoder2Count+=(i%2?1000:-2000);
  control::tick100();remote::positionHold();
 }
 check(vehiclePosition==0&&rawVehicleSpeed==0&&vehicleSpeed==0,"encoder2 pulses cannot move position or velocity feedback");
 check(rawSpeedEncoderMode==1&&encoder1Trusted&&!encoder2Trusted,"fixed encoder1 source survives stationary encoder1 and active encoder2");
 for(int i=0;i<20;i++){encoder1Count-=1;encoder2Count+=10000;control::tick100();remote::positionHold();}
 check(near(vehiclePosition,20)&&rawVehicleSpeed>4.9f&&rawVehicleSpeed<5.1f,"encoder1 position and velocity retain their full scale, without averaging");
 encoder1Trusted=false;encoder2Trusted=true;remote::captureCurrentPositionTarget();
 check(near(vehiclePosition,20)&&near(targetVehiclePosition,20),"target capture uses encoder1 even if diagnostic flags differ");
 control::tick100();check(rawSpeedEncoderMode==1&&encoder1Trusted&&!encoder2Trusted,"encoder2 never becomes an automatic fallback");
 control::resetSpeedEstimator();
 encoder1Count-=1;control::tick100();
 check(near(rawVehicleSpeed,2)&&near(vehicleSpeed,2),"one encoder pulse uses exactly one alpha=.4 filter, no Kalman delay");
 const float held=vehicleSpeed,oldP=speedKalmanP,oldQ=speedKalmanQ;
 imuForwardAccelFilteredG=100;imuSpeedPredictionTrust=1;balanceOutput=1000000;
 for(int i=0;i<40;i++)control::predictVehicleSpeedKalman();
 check(near(vehicleSpeed,held)&&speedKalmanP==oldP&&speedKalmanQ==oldQ,"IMU and PD output cannot alter PID speed between encoder samples");
 control::tick100();
 check(near(vehicleSpeed,1.2f),"no new pulse decays through only the existing encoder LPF");
 vehicleSpeed=99;control::correctVehicleSpeedKalman(-.5f);
 check(near(vehicleSpeed,-.5f),"already-filtered speed is passed through without another estimator");
 control::resetSpeedEstimator();control::tick100();
 check(vehicleSpeed==0&&encoderSpeed1==0&&rawVehicleSpeed==0,"reset clears filter memory and count baseline without a phantom pulse");
 printf("encoder1 isolation: %d failures / %d checks\n",failures,checks);return failures?1:0;
}
'''
run('encoder1-isolation',code)

# Real serial poll + full command dispatcher. Previous helper-only checks used
# null-terminated literals and missed stale bytes in the reused UART buffer.
cmd=read('panel/cmd.cpp')
serial_fixture=fixture.replace(
 'struct ManualTurnControl{static float clamp(float x,float lo,float hi){return clampf(x,lo,hi);}void clear(){}bool busy(uint32_t){return false;}};',
 struct(read('remote/manual_turn.h'),'ManualTurnControl'))
serial_fixture=serial_fixture.replace('#include <string>', '#include <string>\n#include <vector>\n#include <sstream>\n#include <cerrno>')
reply_begin=serial_fixture.index('struct QueuedBtReply{')
reply_end=serial_fixture.index('\nvoid markDirtyIfParam',reply_begin)
serial_fixture=serial_fixture[:reply_begin]+r'''
std::vector<std::string> replies;
struct QueuedBtReply{
 std::string line,last;
 template<class T>void print(T value){std::ostringstream stream;stream<<value;line+=stream.str();}
 template<class T>void print(T value,int){print(value);}
 void println(const char* value){last=value;print(value);replies.push_back(line);line.clear();}
 template<class T>void println(T value){print(value);replies.push_back(line);line.clear();}
 template<class T>void println(T value,int){println(value);}
};
''' +serial_fixture[reply_end:]
serial_fixture+='\n'+fn(header,'parseJogId')+'\n'+fn(header,'parseJogFrame')
serial_fixture+='\nnamespace remote {\n'+fn(read('remote/manual_pitch.cpp'),'parseManualMotion')+'\n}\n'
serial_fixture+=r'''
namespace control {void stopBothMotors(){motor1LastCommandHz=motor2LastCommandHz=0;}}
bool handleParamWord(const char*,uint8_t,QueuedBtReply&){return false;}
int savedFlag(){return 0;}void prepareCommandResponse(){}
static char btCmdBuf[48];static uint8_t btCmdLen=0;static bool btCmdOverflow=false;
struct SerialInput{
 std::string data;size_t offset=0;
 int available(){return (int)(data.size()-offset);}
 int read(){return data[offset++];}
} BTSerial;
void handleLine(char*,uint8_t);
'''
serial_fixture+='\n'+fn(cmd,'handleEstopCommand')+'\n'+fn(cmd,'handleLine')+'\n'+fn(cmd,'poll')
serial_fixture+=r'''
void feed(const std::string& text){BTSerial.data+=text;while(BTSerial.available())poll();}
void resetStream(){reset();rawSpeedEncoderMode=1;replies.clear();BTSerial=SerialInput();memset(btCmdBuf,0,sizeof(btCmdBuf));btCmdLen=0;btCmdOverflow=false;}
bool noErrors(){for(const auto& text:replies)if(text.rfind("ERR:",0)==0)return false;return true;}
int main(){
 resetStream();feed("~ 1,-4320.000\nMS 10.800\n");
 check(positionJog.active&&near(positionJog.goal,-4320),"actual dispatcher accepts the 400mm jog before a short range command");
 check(near(MAX_TARGET_FORWARD_SPEED,10.8f)&&noErrors(),"short MS after a longer jog packet ignores stale UART bytes");
 resetStream();char counted[]={'M','S',' ','1','0','.','8','0','0','X'};
 handleLine(counted,9);
 check(near(MAX_TARGET_FORWARD_SPEED,10.8f)&&noErrors(),"direct dispatcher consumes only counted MS bytes without a terminator");
 resetStream();feed("SP 5.000\n");const auto commandTime=lastSpeedCmdMs;
 const auto replyCount=replies.size();nowMs+=200;feed("\n\r\n");
 check(lastSpeedCmdMs==commandTime&&replies.size()==replyCount,"empty keepalives never replay a previous SP command");
 nowMs+=400;control::outerLoop(false);
 check(speedCmd==0,"empty keepalives cannot keep an expired speed command alive");
 resetStream();feed("SP 5.000\r\n");
 check(replies.size()==1&&near(speedCmd,-5),"CRLF executes a motion command exactly once");
 resetStream();feed("~ 1,-4320.000\nSP 0.000\n");
 check(!positionJog.active&&speedCmd==0&&noErrors(),"short SP0 after a longer jog packet remains an effective stop");
 resetStream();feed("~ 1,-4320.000\nSV 6.000\n");
 check(near(speedKp,6)&&noErrors(),"short SV after a longer packet ignores stale suffixes");
 resetStream();feed("  MS 10.800  \nMS\n");
 check(near(MAX_TARGET_FORWARD_SPEED,10.8f)&&replies.back()=="ERR:SP/SV/MS need a number","leading/trailing spaces work while a missing number is rejected");
 resetStream();feed("SP 5.000\nSP 1junk\n");
 check(near(speedCmd,-5)&&replies.back()=="ERR:invalid value","a real numeric suffix error is rejected without altering the last command");
 resetStream();feed(std::string(60,'9')+"\nMS 10.800\n");
 check(near(MAX_TARGET_FORWARD_SPEED,10.8f)&&replies.size()==1&&noErrors(),"overflow packet is dropped and the next shorter command recovers");
 resetStream();feed("MS 10.800\n~ 1,-540.000\n& 1\nV 0\n");
 check(positionJog.active&&positionJog.sequence==1&&near(positionJog.goal,-540)&&noErrors(),"actual panel range/start/heartbeat/zero-turn sequence stays active");
 feed("~ 2,0\n");
 check(!positionJog.active&&positionJog.sequence==2&&positionJog.reason==PositionJog::STOP,"an explicit new-sequence cancel still stops the distance operation");
 resetStream();feed("MS 10.800\n~ 1,540.000\n& 1\nV 0\n");
 check(positionJog.active&&positionJog.sequence==1&&near(positionJog.goal,540)&&noErrors(),"the reverse distance packet also survives the complete command stream");
 vehiclePosition=positionOdom.position=108;feed("C 1\n");
 check(!positionJog.active&&near(targetVehiclePosition,108)&&near(positionJog.goal,108),
       "explicit C command replaces both parking target and displayed endpoint");
 resetStream();feed("MS 10.800\n~ 1,-540.000\n");
 nowMs=positionJog.started+positionJog.timeoutMs+10;
 positionJog.heartbeat(1,nowMs);bool overtimeJog=false;remote::tick100(overtimeJog);
 feed("SP 0\n");
 check(!positionJog.active&&positionJog.reason==PositionJog::STOP&&near(targetVehiclePosition,vehiclePosition),
       "SP0 still stops an overtime move through the real command dispatcher");
 printf("command stream: %d failures / %d checks\n",failures,checks);return failures?1:0;
}
'''
run('command-stream',serial_fixture)
