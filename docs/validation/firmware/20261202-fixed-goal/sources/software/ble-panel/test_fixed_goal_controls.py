"""Fixed endpoint plot and timeout status checks; real BLE is disabled."""
import os
from pathlib import Path
import time

os.environ['QT_QPA_PLATFORM']='offscreen'
os.environ['MPLCONFIGDIR']=str(Path(__file__).resolve().parents[2]/'tmp/matplotlib-analysis')
from PyQt5.QtWidgets import QApplication
import ble_tune_panel as panel

panel.BleClient.start=lambda self:None
panel.TunePanel.open_csv=lambda self:None
app=QApplication([]);w=panel.TunePanel();w._turn_timer.stop()
w.run_coro=lambda coro,label:coro.close()
w.ble.client=type('OfflineConnected',(),{'is_connected':True})()
caps='PAR: CTRL=PID_STEP PROFILE=9 TURN=2 DIST=1 SPEEDPI=1 SPEEDRAMP=1 MAXDIST=1000 X=1 O=3 '
w.on_telem(caps+'FIXGOAL=1 FW=20261202F')

def telemetry(ms,reference,actual,active,reason,goal=108000,seq=1):
    values=['0']*len(panel.TELEM_COLS)
    for key,value in {'ms':ms,'pos100':actual,'jogTarget100':reference,'jogGoal100':goal,
                      'jogSequence':seq,'jogActive':active,'jogReason':reason}.items():
        values[panel.TELEM_COLS.index(key)]=str(value)
    w.on_telem('D,'+','.join(values))

telemetry(1000,21600,10800,1,1)
assert w._position_target_mm==100 and w._car_position_mm==10
telemetry(2000,108000,16200,1,7)
assert w._position_target_mm==100 and w._car_position_mm==15
assert '继续纠偏到原终点' in w._distance_status and w._distance_active
telemetry(3000,108000,21600,1,7)
assert list(w._position_target)==[100,100,100]
w.on_telem('G,3000,21600,0,0,0,0,0,1')
w.refresh_plot()
assert all(v==100 for v in w.line_target.get_ydata())
assert w.line_target.get_label()=='命令终点'
# A stop changes control parking reference, not the historical command destination.
w.stop_motion()
assert w._distance_cancel and w.distance_command()=='~ 2,0'
telemetry(4000,27000,27000,0,3,seq=2)
assert w._position_target_mm==100
# Only an explicitly replaced/new endpoint changes the goal line.
telemetry(5000,27000,27000,0,3,goal=27000,seq=2)
assert w._position_target_mm==25
# Velocity mode still plots its parking reference; it has no distance destination.
w.drive_mode.setCurrentIndex(1)
telemetry(6000,32400,32400,0,3,goal=108000)
assert w._position_target_mm==30 and w.line_target.get_label()=='驻车参考'
w.drive_mode.setCurrentIndex(0)
w.on_telem(caps+'FW=20261202E')
telemetry(7000,21600,21600,1,1)
telemetry(8000,27000,27000,0,7)
assert '当前位置驻车' in w._distance_status and '继续纠偏' not in w._distance_status
w._distance_delta=540;w._distance_origin_mm=0;w._distance_goal_mm=50
w.capture_position()
assert w._distance_delta==0 and w._distance_origin_mm is None and w._distance_goal_mm is None
w.close()
print('PASS: fixed command-goal plot, timeout status capability, retained stop record, explicit endpoint replacement and velocity-mode reference')
