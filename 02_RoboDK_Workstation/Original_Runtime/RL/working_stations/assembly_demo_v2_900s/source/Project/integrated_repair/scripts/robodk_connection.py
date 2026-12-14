"""Local RoboDK API connection; no hardware driver or controller endpoints."""
from contextlib import contextmanager
import socket,sys,pathlib
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parent))
from repair_common import ROOT,STATION,station,assert_package_path,CFG
from robodk.robolink import Robolink,RUNMODE_SIMULATE
@contextmanager
def offline_connection():
 with socket.create_connection(('127.0.0.1',int(CFG['api_port'])),timeout=3):pass
 Robolink.TIMEOUT=180
 r=Robolink(robodk_ip='localhost',port=int(CFG['api_port']))
 try:
  r.TIMEOUT=180;r.COM.settimeout(180)
  if r.RunMode()!=RUNMODE_SIMULATE:raise RuntimeError('Refusing non-simulation run mode')
  assert_package_path(r)
  station(r)
  r.COM.settimeout(180)
  yield r
 finally:r.Disconnect()
if __name__=='__main__':
 from station_inspector import snapshot
 import json
 with offline_connection() as r:data=snapshot(r)
 (ROOT/'data/VSCode_Connection_Test.json').write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf8')
 print(json.dumps(data,ensure_ascii=False,indent=2))
 print('API_DISCONNECTED')
