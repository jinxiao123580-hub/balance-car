"""PID unit/profile checks with an offscreen panel and disabled BLE transport."""
import os
os.environ['QT_QPA_PLATFORM']='offscreen'
import ast
from pathlib import Path
from PyQt5.QtWidgets import QApplication
import ble_tune_panel as panel

panel.BleClient.start=lambda self:None
panel.TunePanel.open_csv=lambda self:None
app=QApplication([]);w=panel.TunePanel();scheduled=[]
def close_only(coro,label):scheduled.append(label);coro.close()
w.run_coro=close_only
assert len(panel.PARAMS)==11 and {p[0] for p in panel.PARAMS}==set('PDOLSKXYMTU')
w.send_code('P');assert not scheduled and '单位不匹配' in w.status.text()
w.on_telem('PAR: TURN=2 DIST=1 P=600 D=2 K=0.1 X=1 SAVED=1')
assert not w._pid_compatible and not w._distance_supported
w.send_all();assert not any('顺序下发' in x for x in scheduled)
w.on_telem('PAR: CTRL=PID_STEP PROFILE=8 TURN=2 DIST=1 FFDIST=1 DIRECTSUM=1 MAXDIST=1000 MOTION=3 FW=20261201P P=50 D=5 K=6 X=1 S=4 Y=50 M=0.1 O=1.23 SAVED=0')
assert w._pid_compatible and w._distance_supported and w.car_param_val['P']==50 and w.car_param_val['O']==1.23
scheduled.clear();w.send_code('P');assert scheduled==['P 50.00']
defaults={p[0]:p[2] for p in panel.PARAMS}
assert defaults['P']==50 and defaults['D']==1 and defaults['K']==6 and defaults['S']==4
repo=Path(__file__).resolve().parents[2]
before=repo/'docs/validation/firmware/20261201-panel-50mm/before/software/ble-panel/ble_tune_panel.py'
def ble_class(path):
 tree=ast.parse(path.read_text(encoding='utf-8-sig'))
 return ast.dump(next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='BleClient'))
assert ble_class(before)==ble_class(Path(panel.__file__))
w.close()
print('PASS: 11 SI controls, old-profile writes blocked, PID profile echo/values, unchanged BLE client AST')
