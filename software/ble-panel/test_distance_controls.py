"""Distance-mode GUI protocol and stop checks, with BLE disabled."""
import os
os.environ['QT_QPA_PLATFORM']='offscreen'
import asyncio,csv,io,time
from pathlib import Path
from PyQt5.QtWidgets import QApplication
from PyQt5.QtCore import Qt,QEvent
from PyQt5.QtGui import QFont,QFontDatabase
from PyQt5.QtTest import QTest
import ble_tune_panel as panel
panel.BleClient.start=lambda self:None
panel.TunePanel.open_csv=lambda self:None
app=QApplication([]);QFontDatabase.addApplicationFont('C:/Windows/Fonts/msyh.ttc');app.setFont(QFont('Microsoft YaHei',9))
w=panel.TunePanel();w.run_coro=lambda coro,label:coro.close();w.resize(1200,850);w.show();app.processEvents()
w.ble.client=type('Connected',(),{'is_connected':True})()
w.on_telem('PAR: TURN=2 SP=0 MS=30 X=0.02 J=0.5')
w.on_telem('G,100,0,0,0,0,0,0,100');w.turn_enable.setChecked(True)
assert not w.forward_button.isEnabled() # running speed-only firmware must stay gated
w.on_telem('PAR: CTRL=PID_STEP PROFILE=8 TURN=2 DIST=1 FFDIST=1 DIRECTSUM=1 MAXDIST=1000 MOTION=3 SP=0 MS=30 X=1 O=0 SAVED=0')
w.turn_enable.setChecked(True)
assert not w.forward_button.isEnabled() # sequence must first synchronize from actual firmware state
w.on_telem('D,'+','.join('0' for _ in panel.TELEM_COLS))
w._last_telemetry=time.monotonic();w._refresh_motion_controls()
assert w.forward_button.isEnabled() and w.forward_strength.value()==50
assert w.forward_strength.maximum()==1000
QTest.mouseClick(w.forward_button,Qt.LeftButton)
assert w._distance_pending and not w._distance_active and w._distance_delta==-540
seq=w._distance_id;assert w.distance_command()==f'~ {seq},-540.000'
# The release from a click must not cancel a latched distance operation.
assert w._distance_pending and not w.forward_button.isEnabled()
w.on_telem(f'JOG {seq} 1 1')
assert w._distance_active and not w._distance_pending and w.distance_command()==f'& {seq}'
before=seq;w.start_distance(-1);assert w._distance_id==before # cannot start twice
w.turn_stop.click();assert not w._distance_active and w._distance_cancel
assert w.distance_command()==f'~ {(seq+1)&0xffffffff},0'
w.on_telem(f'JOG {w._distance_id} 0 3')
assert not w._distance_cancel and w.distance_command() is None
QTest.mouseClick(w.backward_button,Qt.LeftButton)
assert w._distance_delta==540
seq=w._distance_id;w.on_telem(f'JOG {seq} 1 1')
values=['0']*len(panel.TELEM_COLS)
for key,value in {'jogSequence':seq,'jogActive':1,'jogReason':1,'jogGoal100':54000,'pos100':3240}.items():
    values[panel.TELEM_COLS.index(key)]=str(value)
w.on_telem('D,'+','.join(values))
assert w._distance_origin_mm==0 and '已走 3.0 / 50.0 mm' in w.jog_apply_status.text()
w.on_telem('G,200,4320,0,0,0,0,0,101');w.refresh_plot()
assert w.line_pitch.get_ydata()[-1]==4 and w.line_target.get_ydata()[-1]==50
w.plot_mode.setCurrentIndex(1);assert w.line_gyro.get_visible()
w.plot_mode.setCurrentIndex(0);assert not w.line_gyro.get_visible()
w.on_telem(f'JOG {seq} 0 2')
assert not w._distance_active and w.distance_command() is None and '到位' in w._distance_status
w.forward_reverse.setChecked(True);w.start_distance(1);assert w._distance_delta==540
w.stop_motion();w.on_telem(f'JOG {w._distance_id} 0 3');w.forward_reverse.setChecked(False)
w.start_distance(1);w.eventFilter(app,QEvent(QEvent.ApplicationDeactivate))
assert w._distance_cancel and not w.turn_enable.isChecked()
w.on_telem(f'JOG {w._distance_id} 0 3');w.turn_enable.setChecked(True);w.start_distance(1)
w._last_telemetry=0;w.turn_tick();assert w._distance_cancel and not w._distance_active
w.on_telem(f'JOG {w._distance_id} 0 3');w._last_telemetry=time.monotonic();w.turn_enable.setChecked(True)
w.start_distance(1);w.tabs.setCurrentIndex(1);assert w._distance_cancel
w.on_telem(f'JOG {w._distance_id} 0 3');w.tabs.setCurrentIndex(0)
w.start_distance(1);w._distance_sent_at=time.monotonic()-3;w.turn_tick()
assert w._distance_cancel and '未确认' in w._distance_status
w.on_telem(f'JOG {w._distance_id} 0 3')
w._last_telemetry=time.monotonic();w.turn_enable.setChecked(True);w.start_distance(1)
w.on_telem('ERR:jog needs upright idle vehicle');assert w._distance_cancel and '被拒绝' in w._distance_status
w.on_telem(f'JOG {w._distance_id} 0 3')

async def latest_cancel():
    b=panel.BleClient();sent=[]
    class Client:
        is_connected=True
        async def write_gatt_char(self,handle,value,**kwargs):sent.append(value.decode().strip())
    b.client=Client();b.handle=1;b._send_lock=asyncio.Lock();w.ble=b
    w._last_telemetry=time.monotonic();w.turn_enable.setChecked(True);w.start_distance(1)
    await b._send_lock.acquire();task=asyncio.create_task(w._send_motion());await asyncio.sleep(0)
    w.stop_motion();expected=f'~ {w._distance_id},0';b._send_lock.release();await task
    assert sent==[expected,'V 0'],sent
asyncio.run(latest_cancel())

for count in (49,56,57,63,65,71,74):
    output=io.StringIO();w.csv_f=output;w.csv_w=csv.writer(output);w.csv_recording=True
    w.record_line('D,'+','.join('0' for _ in range(count)))
    row=next(csv.reader(io.StringIO(output.getvalue())));assert len(row)==len(panel.CSV_HEADERS)
    w.csv_recording=False;w.csv_f=None;w.csv_w=None
w.close();w=panel.TunePanel();w.run_coro=lambda coro,label:coro.close();w.resize(1200,850)
w.status.setText('定距界面离线预览 · 未连接车辆');w.show();app.processEvents()
out=Path(__file__).resolve().parents[2]/'tmp/distance-panel-preview';out.mkdir(parents=True,exist_ok=True)
for i,name in enumerate(('motion','parameters','diagnostics')):
    w.tabs.setCurrentIndex(i);app.processEvents();w.grab().save(str(out/(name+'.png')))
w.close()
print('PASS: distance capability gating, click latching, units/directions, idempotent request/heartbeat, progress/completion, cancel/focus/stale/tab/ACK timeout/error, latest queued cancel and CSV compatibility')
