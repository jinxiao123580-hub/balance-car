"""Bounded, nonblocking observer of panel telemetry. Never sends BLE commands."""
from collections import deque
import json
import math
from pathlib import Path
import re
import threading
import time
import urllib.request
import uuid


PARAMETER_KEYS=frozenset(('P','D','O','K','I','N','S','L','X','Y','M','MS','T','U'))
NUMBER=r'[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?'


class ShadowBridge:
    def __init__(self,headers,config_path,start_worker=True):
        self.headers=headers;self.url='';self.session=uuid.uuid4().hex;self.metadata={};self.params={};self.firmware='unknown'
        self.confirmed=False;self.controller_profile={};self.status='实时模型未配置';self.dropped=0
        self.producer=uuid.uuid4().hex;self.sequence=0
        self.queue=deque(maxlen=64);self.lock=threading.Lock();self.wake=threading.Event();self.stop=threading.Event()
        try:
            config=json.loads(Path(config_path).read_text(encoding='utf-8-sig'))
            if config.get('enabled'):self.url=config['url'].rstrip('/')+'/'
        except (OSError,ValueError,KeyError):pass
        if self.url and start_worker:
            self.status='等待蓝牙遥测';threading.Thread(target=self._run,daemon=True).start()

    def new_session(self):
        self.session=uuid.uuid4().hex;self.metadata={};self.params={};self.confirmed=False;self.firmware='unknown';self.controller_profile={}
        with self.lock:self.queue.clear()

    def feed(self,line):
        if not self.url:return
        if line.startswith('PAR:'):
            tokens=dict(re.findall(r'(?:^|\s)([A-Z][A-Z0-9]*)=([^\s]+)',line[4:]))
            self.params={k:float(v) for k,v in tokens.items() if k in PARAMETER_KEYS and re.fullmatch(NUMBER,v) and math.isfinite(float(v))}
            # Keep controller capabilities, but not dynamic SP or persistence
            # state: neither is a controller-configuration boundary.
            self.controller_profile={k:v for k,v in tokens.items() if k not in PARAMETER_KEYS and k not in ('SP','SAVED')}
            self.firmware=tokens.get('FW','unknown')
            self.confirmed=tokens.get('CTRL')=='PID_STEP' and tokens.get('PROFILE')=='9' and 'O' in self.params
            return
        ack=re.fullmatch(r'([A-Z][A-Z0-9]*)=('+NUMBER+r')\s+OK',line)
        # MS has a distinct acknowledgement in the frozen firmware command
        # dispatcher; it does not use the single-letter "P=value OK" syntax.
        ms_ack=re.fullmatch(r'MS\s+ok\s+('+NUMBER+r')',line)
        if ack and ack[1] in PARAMETER_KEYS and math.isfinite(float(ack[2])):
            self.params[ack[1]]=float(ack[2]);return
        if ms_ack and math.isfinite(float(ms_ack[1])):
            self.params['MS']=float(ms_ack[1]);return
        if line.startswith('D,'):
            row=dict(zip(self.headers,line.split(',')[1:]))
            try:
                self.metadata={k:float(row[k]) for k in ('ms','rawSpeedEncoderMode','positionSourceMode','manualControlMode','fallStopCount') if row.get(k) not in ('',None)}
            except ValueError:self.metadata={}
            return
        if not line.startswith('G,'):return
        try:
            values=[float(v) for v in line.split(',')[1:]]
            if len(values)!=8 or not all(math.isfinite(v) for v in values):return
            ms,pos,speed,pitch,target,hz,manual,rx=values
            fresh='ms' in self.metadata and 0<=ms-self.metadata['ms']<=1250
            self.sequence+=1
            packet=dict(session=self.session,producer=self.producer,producer_sequence=self.sequence,transport_dropped=self.dropped,
                source='panel',device_ms=ms,pitch_deg=pitch/100,target_deg=target/100,
                command_m_s=hz*.0000625,position_m=pos/100/10800,reported_speed_m_s=speed/1000*20/10800,
                offset_deg=self.params.get('O',0),params=dict(self.params),params_confirmed=self.confirmed,
                firmware=self.firmware,controller_profile=dict(self.controller_profile),metadata_fresh=fresh,
                sources={k:int(self.metadata[k]) for k in ('rawSpeedEncoderMode','positionSourceMode','manualControlMode') if k in self.metadata},
                fall_count=self.metadata.get('fallStopCount'))
        except (ValueError,OverflowError):return
        with self.lock:
            if len(self.queue)==self.queue.maxlen:self.dropped+=1
            self.queue.append(packet)
        self.wake.set()

    def _run(self):
        opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
        while not self.stop.is_set():
            self.wake.wait(.5);self.wake.clear()
            with self.lock:
                batch=list(self.queue);self.queue.clear()
            if not batch:continue
            try:
                req=urllib.request.Request(self.url+'api/telemetry',data=json.dumps(dict(samples=batch,dropped=self.dropped),allow_nan=False).encode(),headers={'Content-Type':'application/json'})
                with opener.open(req,timeout=1.5) as response:response.read(1024)
                self.status='实时模型已同步'
            except Exception:
                # No replay of stale packets after a long network outage. Timestamp
                # gaps are visible to the model and invalidate those transitions.
                self.dropped+=len(batch);self.status='实时模型离线（蓝牙仍独立运行）'

    def close(self):self.stop.set();self.wake.set()
