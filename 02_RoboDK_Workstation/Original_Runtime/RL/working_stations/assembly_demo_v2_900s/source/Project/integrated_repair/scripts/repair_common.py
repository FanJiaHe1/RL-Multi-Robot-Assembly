import pathlib,json,sys,time,math,numpy as np
sys.dont_write_bytecode=True
from robodk.robolink import *
import socket
class RL_EofSocket(socket.socket):
 def recv(self,size,flags=0):
  data=super().recv(size,flags)
  if size and not data:raise ConnectionResetError("RoboDK EOF")
  return data
from robodk.robomath import *
ROOT=pathlib.Path(__file__).resolve().parents[1]
STATION='Group14_3Robot_Repaired'
sys.path.insert(0,str(ROOT.parents[1]/'Environment'))
from portable_config import settings
CFG=settings()
def connect():
 # A full collision refresh can exceed the API's default 10 s handshake timeout.
 # Set the documented class timeout before construction, not only afterwards.
 Robolink.TIMEOUT=int(CFG['api_timeout_seconds'])
 r=Robolink(robodk_ip=CFG['api_host'],port=int(CFG['api_port']),com_object=RL_EofSocket);r.TIMEOUT=180;r.COM.settimeout(180);assert r.RunMode()==RUNMODE_SIMULATE,'Offline simulation only'
 assert_package_path(r)
 station(r)
 r.COM.settimeout(180);return r
def station(r):
 # 5.9.0.25042: G_ActiveStn is followed by timeouts on this installation.
 # Require the sole open station to be the named repair copy; do not select or
 # mutate a source station as a side effect of connecting.
 names=r.ItemList(ITEM_TYPE_STATION,True)
 assert names==[STATION],('Only the repair copy may be open',names)
 return item(r,STATION)
def item(r,name):
 o=r.Item(name);assert o.Valid() and o.Name()==name,('Missing exact item',name);return o
def read(name):return json.loads((ROOT/'data'/name).read_text(encoding='utf8'))
def dump(name,data):(ROOT/'data'/name).write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf8')
def update(r):
 # Verified on this installation: one Update refreshes the geometric bounds
 # (API_Refresh_Profiling.json). Avoid a second ~13 s full scene refresh.
 r.Update()
def contacts(r):
 update(r);return [[a.Name(),b.Name(),i,j] for a,b,i,j in r.CollisionPairs()] if r.Collisions() else []
def shape(r,name,vertices,parent=None,color=(.5,.55,.6,1)):
 o=r.AddShape(Mat(np.asarray(vertices).tolist()).tr());o.setName(name)
 if parent:o.setParent(parent);o.setPose(eye(4))
 o.setColor(list(color));return o
def box_mesh(size,center=(0,0,0)):
 p=np.array([[x,y,z] for z in [-.5,.5] for y in [-.5,.5] for x in [-.5,.5]])*size+center
 return np.vstack([p[list(ids)] for ids in [(0,1,3),(0,3,2),(4,6,7),(4,7,5),(0,4,5),(0,5,1),(2,3,7),(2,7,6),(0,2,6),(0,6,4),(1,5,7),(1,7,3)]])
def box(r,name,size,pose,parent=None,color=(.5,.55,.6,1)):
 o=shape(r,name,box_mesh(size),parent,color);o.setPose(pose);return o
def capture(r,name,view=None):
 if view is not None:r.setViewPose(view)
 r.Render(True);r.Update();time.sleep(.5);r.Command('Snapshot',str(ROOT/'evidence'/name));r.Render(False)


def assert_package_path(r):
 opened=pathlib.Path(r.getParam('PATH_OPENSTATION')).resolve()
 assert opened==ROOT.resolve(),('Open the main RDK in this package before running',str(opened),str(ROOT))
