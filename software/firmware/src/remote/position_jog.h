// Encoder positions in counts (10.8/mm); planner velocities in count/50ms.
#pragma once
#include <Arduino.h>
#include <cmath>
#include <cstdlib>
#include <cerrno>

#include "core/cfg.h"
#include "core/state.h"
#include "core/util.h"
#include "remote/manual_turn.h"
struct PositionOdometry {
    int32_t last1=0,last2=0;
    float position=0;
    bool initialized=false;
    void reset(int32_t a,int32_t b){last1=a;last2=b;position=0;initialized=true;}
    float update(int32_t a,int32_t b,int mode){
        if(!initialized){reset(a,b);return position;}
        float d1=(int32_t)((uint32_t)a-(uint32_t)last1);
        float d2=(int32_t)((uint32_t)b-(uint32_t)last2);
        last1=a;last2=b;
        position -= mode==0 ? .5f*(d1+d2) : (mode==1 ? d1 : (mode==2 ? d2 : 0));
        return position;
    }
};
struct JogArrivalWindow {
    static constexpr float JOG_ARRIVAL_MEAN_ERR_COUNT = 25.0f;
    static constexpr float JOG_ARRIVAL_NET_COUNT = 25.0f;
    static constexpr float JOG_ARRIVAL_P2P_COUNT = 240.0f;
    float elapsed=0,sumPosition=0,sumSpeed=0,first=0,low=0,high=0,center=0,error=0;
    int goodWindows=0;
    void reset(float position=0){elapsed=sumPosition=sumSpeed=0;first=low=high=center=position;error=0;goodWindows=0;}
    bool update(float goal,float reference,float referenceSpeed,float position,float speed,float dt){
        if(std::fabs(goal-reference)>2 || std::fabs(referenceSpeed)>.2f){reset(position);return false;}
        if(elapsed==0){first=low=high=position;}
        low=std::fmin(low,position);high=std::fmax(high,position);
        elapsed+=dt;sumPosition+=position*dt;sumSpeed+=speed*dt;
        if(elapsed<.9999f)return false;
        center=sumPosition/elapsed;error=goal-center;
        bool good=std::fabs(error)<=JOG_ARRIVAL_MEAN_ERR_COUNT && std::fabs((position-first)*.05f/elapsed)<=1 &&
            std::fabs(position-first)<=JOG_ARRIVAL_NET_COUNT && high-low<=JOG_ARRIVAL_P2P_COUNT;
        goodWindows=good ? goodWindows+1 : 0;
        elapsed=sumPosition=sumSpeed=0;
        return goodWindows>=2;
    }
};
struct PositionJog {
    static constexpr uint32_t JOG_HEARTBEAT_TIMEOUT_MS = 1000;
    static constexpr uint32_t JOG_TIMEOUT_MS = 15000;
    static constexpr float MAX_DISTANCE_COUNT = 10800.0f; // 1000mm; 50mm = 540count
    enum Reason {NONE=0,RUNNING=1,ARRIVED=2,STOP=3,LINK_LOST=4,SOURCE_CHANGED=5,FAULT=6,TIMEOUT=7};
    bool active=false,seen=false;
    uint32_t sequence=0,started=0,lastHeartbeat=0;
    uint32_t timeoutMs=JOG_TIMEOUT_MS;
    int source=0,reason=NONE;
    float goal=0,reference=0,referenceSpeed=0,speed=0,settled=0;
    JogArrivalWindow arrival;
    bool newer(uint32_t id)const{return !seen || (int32_t)(id-sequence)>0;}
    void cancel(int why){active=false;referenceSpeed=speed=settled=0;reason=why;}
    bool start(uint32_t id,float delta,float position,int mode,uint32_t now){
#if CONTROL_SCHEME == 1 && WSC_INTERNAL_VELOCITY_LOOP
        return false;  // 原 WSC 内部速度模式不接外部位置环；混合模式可以使用。
#endif
        if(!newer(id))return false;
        seen=true;sequence=id;
        if(delta==0){cancel(STOP);return true;}
        if(!active){reference=position;referenceSpeed=0;speed=0;}
        goal=position+ManualTurnControl::clamp(delta,-MAX_DISTANCE_COUNT,MAX_DISTANCE_COUNT);
        // Timeout follows the selected speed range, including deceleration and settling.
        timeoutMs=(uint32_t)std::fmax((float)JOG_TIMEOUT_MS,std::fabs(goal-position)/(fmaxf(.5f,MAX_TARGET_FORWARD_SPEED)*20.0f)*1000.0f+8000.0f);
        source=mode;started=lastHeartbeat=now;
        settled=0;arrival.reset(position);active=true;reason=RUNNING;
        return true;
    }
    void heartbeat(uint32_t id,uint32_t now){if(active && id==sequence)lastHeartbeat=now;}
    void update(float position,float measuredSpeed,int mode,uint32_t now,float dt){
        if(!active)return;
        if(!std::isfinite(position)||!std::isfinite(measuredSpeed)||!std::isfinite(dt)||dt<=0){
            cancel(FAULT);return;
        }
        if(mode!=source){cancel(SOURCE_CHANGED);return;}
        if(uint32_t(now-lastHeartbeat)>JOG_HEARTBEAT_TIMEOUT_MS){cancel(LINK_LOST);return;}
        if(uint32_t(now-started)>timeoutMs){
            // Report overtime without replacing the destination. Keep the task
            // active so explicit stop and the existing heartbeat still apply.
            reason=TIMEOUT;reference=goal;referenceSpeed=speed=0;
            if(arrival.update(goal,reference,referenceSpeed,position,measuredSpeed,dt))cancel(ARRIVED);
            return;
        }
        float remaining=goal-reference;
        float direction=remaining>=0 ? 1.0f : -1.0f;
        float wanted=direction*std::fmin(MAX_TARGET_FORWARD_SPEED,.08f*std::fabs(remaining));
        float oldSpeed=referenceSpeed;
        referenceSpeed += ManualTurnControl::clamp(wanted-referenceSpeed,-21.6f*dt,21.6f*dt);
        reference += .5f*(oldSpeed+referenceSpeed)*20.0f*dt;
        speed=0; // MOVE=4/JOGANGLE=1 uses zero-speed damping, not a velocity command.
        if(arrival.update(goal,reference,referenceSpeed,position,measuredSpeed,dt))cancel(ARRIVED);
    }
};
inline bool parseJogId(const char* text,uint32_t& id,const char*& rest){
    if(*text<'0'||*text>'9')return false;
    errno=0;char* end=nullptr;unsigned long value=std::strtoul(text,&end,10);
    if(end==text || errno==ERANGE || value>UINT32_MAX)return false;
    id=(uint32_t)value;rest=end;return true;
}
inline bool parseJogFrame(const char* text,uint32_t& id,float& delta){
    const char* rest=nullptr;if(!parseJogId(text,id,rest)||*rest!=',')return false;
    const char* value=rest+1;char* end=nullptr;float v=std::strtof(value,&end);
    if(end==value||*end!='\0'||!std::isfinite(v)||std::fabs(v)>PositionJog::MAX_DISTANCE_COUNT||(v!=0 && std::fabs(v)<5))return false;
    delta=v;return true;
}
extern PositionOdometry positionOdom;
extern PositionJog positionJog;
extern bool positionHoldWasEnabled;
extern bool positionHoldSuspended;
extern PositionOdometry positionOdom;
extern PositionJog positionJog;
extern bool positionHoldWasEnabled;
extern bool positionHoldSuspended;

namespace remote {
void positionJogTick(bool & jogPositionControl);
void positionHold();
void captureCurrentPositionTarget();
void stopPositionJog(int reason);

}  // namespace remote
