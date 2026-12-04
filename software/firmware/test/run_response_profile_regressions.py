"""Behavior checks for response defaults, actual cascade and saved-profile migration.

No plant simulation or vehicle connection. Reuse existing host fixtures, but
compile the actual modified C++ functions and persistence header.
"""
from pathlib import Path
import ast
import json
import math
import re
import subprocess
import configparser

fw=Path(__file__).resolve().parents[1];repo=fw.parents[1];src=fw/'src'
out=repo/'tmp/response-profile-regressions';out.mkdir(parents=True,exist_ok=True)
def literal(path,name):
    tree=ast.parse(path.read_text(encoding='utf-8-sig'))
    return ast.literal_eval(next(n.value for n in tree.body if isinstance(n,ast.Assign)
                                 and any(isinstance(t,ast.Name) and t.id==name for t in n.targets)))
def extract(text,name):
    m=re.search(r'^(?:static )?(?:bool|void|int) '+name+r'\(',text,re.M)
    assert m,name
    end=text.index('{',m.start())+1;depth=1
    while depth:depth+=(text[end]=='{')-(text[end]=='}');end+=1
    return text[m.start():end]
def compile_run(name,code):
    cpp=out/(name+'.cpp');exe=out/(name+'.exe');cpp.write_text(code,encoding='utf-8')
    subprocess.run(['C:/G++/mingw64/bin/g++.exe','-std=c++17','-O2','-Wall','-Wextra','-Werror',
                    '-static',  # host fixture must not require MinGW runtime DLLs on PATH
                    '-I'+str(src/'panel'),str(cpp),'-o',str(exe)],check=True)
    p=subprocess.run([str(exe)],capture_output=True,text=True,timeout=15)
    (out/(name+'.log')).write_text(p.stdout+p.stderr,encoding='utf-8');print(p.stdout+p.stderr)
    assert p.returncode==0,name
    return p.stdout

cfg=(src/'core/cfg.h').read_text(encoding='utf-8-sig')
cascade=(src/'control/cascade.cpp').read_text(encoding='utf-8-sig')
state=(src/'core/state.h').read_text(encoding='utf-8-sig')
params=(src/'panel/params.cpp').read_text(encoding='utf-8-sig')
cmd=(src/'panel/cmd.cpp').read_text(encoding='utf-8-sig')
position=(src/'remote/position_jog.cpp').read_text(encoding='utf-8-sig')
def value(text,name):return float(re.search(r'\b'+name+r'\s*=\s*([.\d]+)f;',text).group(1))
tau=value(cfg,'SPEED_MEAS_TAU_S');x=value(cascade,'positionKp');y=value(cascade,'MAX_POSITION_RETURN_SPEED')
m=value(cascade,'POSITION_DEADBAND_COUNT')
assert (tau,x,y,m)==(.05,.1,5,.1)
expected={'P':600,'D':2,'O':2,'Z':0,'L':9999,'S':100,'B':1000,'H':40,'R':.1,
          'K':.1,'I':0,'N':3,'W':50,'J':.5,'E':0,'X':.1,'Y':5,'M':.1,'F':5,'G':10,'T':0,'U':0}
slots=re.findall(r"\{\s*'([A-Z])',\s*&\s*(\w+)\s*\}",params)
assert len(slots)==22
all_source='\n'.join(p.read_text(encoding='utf-8-sig') for p in sorted(src.rglob('*.cpp')))
# The first definitions of conditional P/D/O are the CONTROL_SCHEME=1 branch,
# also compiled by PlatformIO; compare all 22 production initializers to the request.
defaults={key:re.search(r'^float '+name+r'\s*=\s*([^;]+);',all_source,re.M).group(1).strip() for key,name in slots}
assert {key:float(v.removesuffix('f')) for key,v in defaults.items()}==expected
config=configparser.ConfigParser();config.read(fw/'platformio.ini',encoding='utf-8')
assert config['platformio']['default_envs']=='wsc'
panel=repo/'software/ble-panel/ble_tune_panel.py'
panel_defaults={r[0]:r[2] for r in literal(panel,'PARAMS')}
assert panel_defaults==expected
# Connection implementation is deliberately outside the modified scope.
before=repo/'docs/validation/firmware/20261130-position-response/before/software/ble-panel/ble_tune_panel.py'
def ble_ast(path):
    t=ast.parse(path.read_text(encoding='utf-8-sig'))
    return ast.dump(next(n for n in t.body if isinstance(n,ast.ClassDef) and n.name=='BleClient'))
assert ble_ast(before)==ble_ast(panel)

globals_='\n'.join(t+' '+n+'{};' for t,n in re.findall(
    r'^extern\s+(?:volatile\s+)?(float|bool|int|uint32_t|uint16_t|uint8_t|int32_t)\s+(\w+)\s*;',state,re.M))
code=literal(fw/'test/run_parking_hold_regressions.py','program')
code=code.replace('GLOBALS',globals_).replace('CAPTURE',extract(position,'captureCurrentPositionTarget'))
code=code.replace('REMOTE_STOP',extract(position,'stopPositionJog'))
code=code.replace('FUNCTIONS','\n'.join(extract(cascade,n) for n in (
    'positionLoopActive','outerLoop','clearSpeedLoopForMotionBypass','clearMotionIntegrator')))
code=code.replace('COMMAND',extract(cmd,'handleTunableCommand'))
code=code[:code.index('int main(){')]+r'''
void responseReset(){reset();positionKp=NEW_X;MAX_POSITION_RETURN_SPEED=NEW_Y;POSITION_DEADBAND_COUNT=NEW_M;control::speedMeasTauS=NEW_TAU;}
int main(){
 responseReset();targetVehiclePosition=rampTargetCount=100;vehiclePosition=400;
 for(int i=0;i<20;i++)step();
 check(near(targetForwardSpeed,5)&&near(speedAngleCorrection,-.5f),"large error supplies 0.5deg forward correction");
 check(near(targetVehiclePosition,100)&&near(rampTargetCount,100),"large error preserves parking anchor");
 responseReset();targetVehiclePosition=rampTargetCount=100;vehiclePosition=-200;
 for(int i=0;i<20;i++)step();
 check(near(targetForwardSpeed,-5)&&near(speedAngleCorrection,.5f),"reverse correction has equal bounded authority");
 responseReset();targetVehiclePosition=rampTargetCount=100;vehiclePosition=90;
 step();check(near(speedAngleCorrection,.099f),"small position error remains proportional and survives J");
 responseReset();vehicleSpeed=-10;step();
 check(fabsf(vehicleSpeedFiltered-10.0f/6)<.001f,"50ms filter improves first-step response");
 for(int i=1;i<13;i++)step();
 check(vehicleSpeedFiltered>9,"filtered velocity reaches 90 percent within 130ms");
 vehicleSpeed=0;for(int i=0;i<13;i++)step();
 check(fabsf(vehicleSpeedFiltered)<1,"filter releases previous velocity within 130ms");
 responseReset();double sinPart=0,cosPart=0;
 for(int i=0;i<400;i++){
  const float phase=6.28318530718f*i*.01f;vehicleSpeed=-sinf(phase);step();
  if(i>=300){sinPart+=vehicleSpeedFiltered*sinf(phase);cosPart+=vehicleSpeedFiltered*cosf(phase);}
 }
 const float lag=-atan2f(cosPart,sinPart)*57.2957795f;
 check(lag>15&&lag<20,"1Hz velocity filter lag below 20deg");
 printf("filter lag at 1Hz: %.3f deg\n",lag);
 responseReset();targetVehiclePosition=rampTargetCount=1000;vehicleSpeed=-100;
 for(int i=0;i<100;i++)step();
 check(fabsf(speedAngleCorrection)<=MAX_SPEED_ANGLE+.00001f,"existing N cap remains effective with stronger correction");
 printf("response profile: %d failures / %d checks\n",failures,checks);return failures?1:0;
}
'''
code=code.replace('NEW_X',repr(x)+'f').replace('NEW_Y',repr(y)+'f').replace('NEW_TAU',repr(tau)+'f').replace('NEW_M',repr(m)+'f')
compile_run('cascade-response',code)

store=literal(fw/'test/run_param_store_regressions.py','PROGRAM')
# Reuse only the fake NOR flash fixture; its historical main predates the
# production allowErase/eraseDeferred API and is not the current contract.
store=store[:store.index('int main() {')]+'int main() {\nEXTRA_TESTS\nreturn 0;\n}\n'
slot_start=params.index('static const struct ParamSlotDef')
slot_end=params.index('// 编译默认值快照',slot_start)
helpers='\n#include <cctype>\nusing std::isfinite;\n'+globals_+'\n'+params[slot_start:slot_end]+r'''
static float paramDefaults[ParamStore::PARAM_COUNT];
'''+ '\n'.join(extract(params,n) for n in ('paramSlotIndexOf','paramCollect','paramApply','paramApplyStored'))
helpers+=r'''
static FakePort bootPort(4*sizeof(Record),2);
static FlashPort& paramPort=bootPort;
static Store::Scan paramScan;
static bool paramDirty=true,paramSaved=false;
struct SerialStub {
 template<class T> void print(T){}
 template<class T> void println(T){}
} BTSerial;
'''+extract(params,'paramsBoot')+'\nvoid seedCompiledDefaults(){\n'+ '\n'.join(
    f"*paramSlots[paramSlotIndexOf('{key}')].ptr={v};" for key,v in defaults.items())+'\n}\n'
checks=r'''
#include <cstdlib>
#undef assert
#define assert(expr) do { if (!(expr)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#expr); std::exit(1); } } while(0)
'''
store=store.replace('int main() {',helpers+checks+'\nint main() {',1)
extra=r'''
    assert(crc32("123456789",9)==0xCBF43926u);
    // Run-time append must not erase; initial preparation remains explicit.
    {
        FakePort empty(4*sizeof(Record),2);Store st;Store::Scan scan;
        float vals[PARAM_COUNT];fill(vals,.1f);bool erased=false,deferred=false;
        assert(!st.save(empty,vals,scan,erased,false,deferred));
        assert(deferred&&empty.eraseCount==0);
        assert(st.save(empty,vals,scan,erased,true,deferred));
        const auto erases=empty.eraseCount;
        assert(st.save(empty,vals,scan,erased,false,deferred));
        assert(!erased&&empty.eraseCount==erases&&scan.seq==2);
        // A corrupt newest record falls back to the older valid one.
        empty.raw(0)[RECORD_WORDS+3]^=1;
        auto fallback=st.scan(empty,vals);assert(fallback.found&&fallback.seq==1);
    }
    // Actual paramsBoot: blank storage uses all 22 requested compiled defaults.
    seedCompiledDefaults();paramsBoot();
    assert(!paramSaved&&paramDirty);
    float baseline[PARAM_COUNT];paramCollect(baseline);
    // Actual boot imports v4 and v5 as the requested complete baseline in RAM.
    for (uint16_t legacyVersion : {OLDER_FORMAT_VERSION,LEGACY_FORMAT_VERSION}) {
        memset(bootPort.mem.data(),0xFF,bootPort.mem.size());bootPort.eraseCount=0;
        Store st;
        Record old={};old.magic=RECORD_MAGIC;old.version=LEGACY_FORMAT_VERSION;
        old.version=legacyVersion;
        old.count=PARAM_COUNT;old.seq=42;fill(old.values,.1f);
        const int ix=paramSlotIndexOf('X'),iy=paramSlotIndexOf('Y'),io=paramSlotIndexOf('O');
        old.values[ix]=1;old.values[iy]=2;old.values[io]=1.23f;
        old.crc=crc32(&old,RECORD_PAYLOAD_BYTES);memcpy(bootPort.raw(0),&old,sizeof(old));
        float vals[PARAM_COUNT],actual[PARAM_COUNT];
        seedCompiledDefaults();paramsBoot();paramCollect(actual);
        assert(paramSaved&&paramDirty&&paramScan.version==legacyVersion);
        for(int i=0;i<PARAM_COUNT;i++)assert(actual[i]==baseline[i]);
        assert(bootPort.eraseCount==0&&memcmp(bootPort.raw(0),&old,sizeof(old))==0);
        // SAVE uses v6. Later custom values, including calibrated O, stay intact.
        actual[ix]=.02f;actual[iy]=2;bool erased=false,deferred=false;
        actual[io]=1.23f;
        assert(st.save(bootPort,actual,paramScan,erased,false,deferred));
        assert(!erased&&paramScan.version==FORMAT_VERSION);
        seedCompiledDefaults();paramsBoot();
        assert(!paramDirty&&paramScan.version==FORMAT_VERSION&&paramScan.seq==43);
        paramCollect(actual);
        assert(actual[ix]==.02f&&actual[iy]==2&&actual[io]==1.23f);
        // Newly saved v6 disabled X remains disabled; no forced profile on each boot.
        vals[ix]=0;vals[iy]=2;
        paramCollect(vals);vals[ix]=0;
        assert(!paramApplyStored(vals,FORMAT_VERSION));paramCollect(actual);
        assert(actual[ix]==0&&actual[iy]==2&&actual[io]==1.23f);
        // Compatibility is narrow: CRC-valid unknown future versions stay invalid.
        FakePort invalid(4*sizeof(Record),2);old.version=FORMAT_VERSION+1;
        old.crc=crc32(&old,RECORD_PAYLOAD_BYTES);memcpy(invalid.raw(0),&old,sizeof(old));
        assert(!st.scan(invalid,vals).found);
    }
    puts("PASS: all 22 defaults match request; actual boot imports v4/v5 without flash writes; v6 custom tuning restores");
    puts("PASS: CRC, unknown-version rejection, runtime erase deferral, append and corrupt-record fallback");
'''
extra=extra.replace('NEW_X',repr(x)+'f').replace('NEW_Y',repr(y)+'f')
store=store.replace('EXTRA_TESTS',extra)
compile_run('store-and-profile',store)
(out/'results.json').write_text(json.dumps({'tau_s':tau,'position_kp':x,'position_speed_limit':y,
    'position_angle_limit_at_K01_deg':.5,'compiled_baseline':expected,
    'scope':'host behavior and persistence only; vehicle stability unverified'},indent=2),encoding='utf-8')
print('PASS: response behavior, persistence compatibility, panel defaults and unchanged BLE client')
