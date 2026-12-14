"""Kinematic demonstration trunnion. No claim of a manufactured fixture."""
from .concept_tool import cylinder
from .common import *
import math

POST='Demo_Trunnion_Lift_Column'
SUPPORTS=['Fixture_Carrier_CONCEPT','Fixture_Left_Locator_CONCEPT','Fixture_Right_Locator_CONCEPT']
class Positioner:
    def __init__(self,r):self.r=r;self.height=15
    def prepare(self):
        r=self.r;fixture=r.Item('Central_Fixture_Product_Datum')
        r.Update()
        for name in SUPPORTS:
            obj=r.Item(name)
            if obj.Parent().item!=fixture.item:obj.setParentStatic(fixture)
        post=r.Item(POST)
        if not post.Valid():
            post=r.AddShape(Mat(np.asarray(cylinder([0,0,0],[0,0,15],10,16)).T.tolist()));post.setName(POST)
            post.setParent(r.ItemList(ITEM_TYPE_STATION)[0]);post.setPose(transl(2150,0,750));post.setColor([.3,.45,.55,1])
            states=[];aa=[];bb=[];ii=[];jj=[]
            for obj in r.ItemList():
                if obj.Type() not in [2,4,5] or obj.item==post.item:continue
                count=(6 if obj.Name()=='RA1_RobotiQ_2F85_Mechanism' else len(obj.Joints().list())) if obj.Type()==2 else 0
                for link in range(count+1):
                    excluded=obj.Name().startswith(('Envelope_VisualRotationMarker_','Boundary_Display','SafetyZone_')) or obj.Name()=='Legacy6_Worm_Combined_REFERENCE_ONLY'
                    mount=obj.Name() in ['Fixture_Carrier_CONCEPT','Central_Worktable_OFFICIAL_LIBRARY_400x360x750']
                    states.append(int(not excluded and not mount));aa.append(post);bb.append(obj);ii.append(0);jj.append(link)
            r.setCollisionActivePairList(states,aa,bb,ii,jj)
        self.post=post
    def set(self,pose):
        self.r.Item('Central_Fixture_Product_Datum').setPoseAbs(pose)
        pivot=pose*transl(0,0,-15);height=max(15,pivot[2,3]-750)
        self.post.setPose(transl(pivot[0,3]+150,pivot[1,3],750))
        if abs(height-self.height)>1e-8:self.post.Scale([1,1,height/self.height]);self.height=height
        self.r.Update()

def tilted_fixture(original,lift=250,angle=math.pi/2):
    return transl(0,0,lift)*original*transl(0,0,-15)*rotx(angle)*transl(0,0,15)
