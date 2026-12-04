"""Actual cascade behavior: distance braking, velocity damping, no vehicle model."""
from pathlib import Path
import ast
import re
import subprocess

fw = Path(__file__).resolve().parents[1]
repo = fw.parents[1]
src = fw / 'src'
out = repo / 'tmp/distance-braking-regressions'
out.mkdir(parents=True, exist_ok=True)

def extract(text, name):
    start = re.search(r'^(?:static )?(?:bool|void) ' + name + r'\(', text, re.M).start()
    end = text.index('{', start) + 1
    depth = 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end]

tree = ast.parse((fw / 'test/run_parking_hold_regressions.py').read_text(encoding='utf-8-sig'))
fixture = ast.literal_eval(next(n.value for n in tree.body if isinstance(n, ast.Assign)
                              and any(isinstance(t, ast.Name) and t.id == 'program' for t in n.targets)))
state = (src / 'core/state.h').read_text(encoding='utf-8-sig')
globals_ = '\n'.join(t + ' ' + n + '{};' for t, n in re.findall(
    r'^extern\s+(?:volatile\s+)?(float|bool|int|uint32_t|uint16_t|uint8_t|int32_t)\s+(\w+)\s*;', state, re.M))
cfg = (src / 'core/cfg.h').read_text(encoding='utf-8-sig')
decel = re.search(r'const float POSITION_RETURN_DECEL\s*=\s*([^;]+);', cfg).group(1)
code = fixture.replace('constexpr float POSITION_RETURN_DECEL=10;', 'constexpr float POSITION_RETURN_DECEL=' + decel + ';')
position = (src / 'remote/position_jog.cpp').read_text(encoding='utf-8-sig')
cascade = (src / 'control/cascade.cpp').read_text(encoding='utf-8-sig')
cmd = (src / 'panel/cmd.cpp').read_text(encoding='utf-8-sig')
code = code.replace('GLOBALS', globals_).replace('CAPTURE', extract(position, 'captureCurrentPositionTarget'))
code = code.replace('REMOTE_STOP', extract(position, 'stopPositionJog'))
code = code.replace('FUNCTIONS', '\n'.join(extract(cascade, n) for n in (
    'positionLoopActive', 'outerLoop', 'clearSpeedLoopForMotionBypass', 'clearMotionIntegrator')))
code = code.replace('COMMAND', extract(cmd, 'handleTunableCommand'))
code = code[:code.index('int main(){')] + r'''
void bounceReset(){
 reset();positionKp=1;MAX_POSITION_RETURN_SPEED=50;POSITION_DEADBAND_COUNT=0;
 MAX_SPEED_ANGLE=3;control::speedMeasTauS=0;
}
int main(){
 // The logged X=1/Y=50 case must slow over centimetres, rather than only the last 2.8mm.
 bounceReset();float previous=31;
 for(float mm : {100.f,50.f,20.f,10.f,5.f,1.3f,.5f,.1f,0.f}){
  vehiclePosition=mm*10.8f;step();const float v=targetForwardSpeed;
  check(v>=0&&v<=previous,"return request decreases as the true remaining distance shrinks");
  check(v*v<=.1f*POSITION_RETURN_DECEL*vehiclePosition+.0001f,"request obeys stopping-distance envelope");
  printf("distance %.3f mm: request %.3f mm/s\n",mm,v*20/10.8f);previous=v;
 }
 bounceReset();vehiclePosition=1.3f*10.8f;step();
 check(targetForwardSpeed*20/10.8f<7,"logged near-target point requests below 7mm/s instead of 55.6");
 const float forward=targetForwardSpeed;vehiclePosition=-vehiclePosition;step();
 check(near(targetForwardSpeed,-forward),"distance braking is symmetric in both directions");
 bounceReset();vehiclePosition=500;step();const float nearSpeed=targetForwardSpeed;
 vehiclePosition=1000;step();check(targetForwardSpeed>nearSpeed,"distances beyond the old 60count clip remain distinguishable");
 check(targetVehiclePosition==0&&rampTargetCount==0,"distance planning preserves the original parking target");
 bounceReset();vehiclePosition=0;vehicleSpeed=12;speedAngleCorrection=2;step();
 check(near(targetForwardSpeed,0)&&near(speedAngleCorrection,-1.2f),"at target, backward motion gets immediate forward braking");
 vehicleSpeed=-12;step();
 check(near(speedAngleCorrection,1.2f),"velocity braking reverses without the old angle slew history");
 vehicleSpeed=-100;step();check(near(speedAngleCorrection,3),"N still bounds emergency velocity correction");
 bounceReset();vehiclePosition=1000;MAX_POSITION_RETURN_SPEED=5;step();
 check(near(targetForwardSpeed,5),"operator Y still limits return speed");
 MAX_TARGET_FORWARD_SPEED=2;step();check(near(targetForwardSpeed,2),"total MS speed limit remains effective");
 bounceReset();POSITION_DEADBAND_COUNT=2;vehiclePosition=1;vehicleSpeed=10;step();
 check(near(targetForwardSpeed,0)&&speedAngleCorrection<0,"position tolerance does not turn off velocity damping");
 // Continuous velocity motion still has feedforward even at zero tracking error.
 bounceReset();speedCmd=2;vehiclePosition=-.4f;step();
 check(near(targetForwardSpeed,2),"motion feedforward is not incorrectly forced to zero by zero position error");
 printf("distance braking: %d failures / %d checks\n",failures,checks);
 return failures?1:0;
}
'''
code = code.replace('#include <cstring>', '#include <cstring>\n#include <initializer_list>')
cpp, exe = out / 'distance-braking.cpp', out / 'distance-braking.exe'
cpp.write_text(code, encoding='utf-8')
subprocess.run(['C:/G++/mingw64/bin/g++.exe', '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                '-static', str(cpp), '-o', str(exe)], check=True)
result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=15)
(out / 'results.log').write_text(result.stdout + result.stderr, encoding='utf-8')
print(result.stdout + result.stderr)
raise SystemExit(result.returncode)
