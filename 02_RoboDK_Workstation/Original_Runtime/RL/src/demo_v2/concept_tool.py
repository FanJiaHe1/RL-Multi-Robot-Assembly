"""Explicit exchanged H2.5 angled demonstration tool, never a hardware claim."""
from .common import *
import math

ROOT_NAME='Demo_H2P5_Holder'
BIT_NAME='Demo_H2P5_Bit_AF2p5'
BODY_NAME='Demo_H2P5_Angled_Body'
MOUNT='RA3_Kolver_KDS_MT1_5_OfficialCAD_CONCEPT_Mount'

def cylinder(a,b,radius,facets=16):
    a=np.asarray(a,float);b=np.asarray(b,float);z=b-a;z/=np.linalg.norm(z)
    x=np.cross(z,[0,0,1] if abs(z[2])<.9 else [0,1,0]);x/=np.linalg.norm(x);y=np.cross(z,x)
    rings=[[p+radius*(math.cos(t)*x+math.sin(t)*y) for t in np.linspace(0,2*math.pi,facets,endpoint=False)] for p in [a,b]]
    tris=[]
    for i in range(facets):
        j=(i+1)%facets
        for tri in [(rings[0][i],rings[0][j],rings[1][i]),(rings[1][i],rings[0][j],rings[1][j]),(a,rings[0][j],rings[0][i]),(b,rings[1][i],rings[1][j])]:tris.extend(tri)
    return tris

class ConceptExchange:
    def __init__(self,r):
        self.r=r;self.rb=r.Item('RA3_PiPER');self.mount=r.Item(MOUNT)
        self.original_pose=self.mount.Pose();self.original_parent=self.mount.Parent();self.active=False
    def select(self,tool=None,geometry=None):
        r=self.r
        root=r.Item(ROOT_NAME)
        if root.Valid():root.Delete()
        if tool is None:
            if self.active:self.mount.setParent(self.original_parent);self.mount.setPose(self.original_pose)
            self.rb.setPoseTool(r.Item('Screwdriver_TCP'));self.active=False;r.Update();return
        tool=Mat(tool) if isinstance(tool,list) else tool
        if not self.active:
            park=r.Item('Demo_Exchanged_Driver_Park')
            if not park.Valid():park=r.AddFrame('Demo_Exchanged_Driver_Park',r.ItemList(ITEM_TYPE_STATION)[0])
            park.setPoseAbs(transl(1450,-950,650));park.setVisible(False)
            self.mount.setParent(park)
        self.active=True
        root=r.AddFrame(ROOT_NAME,self.rb);root.setPose(eye(4));root.setVisible(False)
        tip=np.array(tool.Pos());z=np.array(tool.VZ());elbow=tip-50*z;neck=tip-20*z
        # A 300mm vertical stem and a 50mm angled driver. The last 20mm
        # is the actual 2.5mm AF hexagonal bit. No load or stiffness claim.
        if geometry:
            mesh=[]
            for a,b,radius in zip(geometry['path'],geometry['path'][1:],geometry['radii']):mesh+=cylinder(a,b,radius)
        else:mesh=cylinder([0,0,0],elbow,8)+cylinder(elbow,neck,3)
        body=r.AddShape(Mat(np.asarray(mesh).T.tolist()));body.setName(BODY_NAME);body.setParent(root);body.setPose(eye(4));body.setColor([.2,.45,.65,1])
        spin=r.AddFrame('Demo_H2P5_Spindle',root);spin.setPose(tool);spin.setVisible(False)
        bit_length=geometry['bit_length'] if geometry else 20
        bit=r.AddShape(Mat(np.asarray(cylinder([0,0,-bit_length],[0,0,0],2.5/math.sqrt(3),6)).T.tolist()));bit.setName(BIT_NAME);bit.setParent(spin);bit.setPose(eye(4));bit.setColor([.8,.8,.82,1])
        self.rb.setPoseTool(tool)
        states=[];aa=[];bb=[];ii=[];jj=[]
        for own in [body,bit]:
            for obj in r.ItemList():
                if obj.Type() not in [2,4,5] or obj.item==own.item:continue
                count=(6 if obj.Name()=='RA1_RobotiQ_2F85_Mechanism' else len(obj.Joints().list())) if obj.Type()==2 else 0
                for link in range(count+1):
                    display=obj.Name().startswith(('Envelope_VisualRotationMarker_','Boundary_Display','SafetyZone_')) or obj.Name()=='Legacy6_Worm_Combined_REFERENCE_ONLY'
                    mate=obj.Name() in [BODY_NAME,BIT_NAME] or (own.item==body.item and obj.item==self.rb.item and link==6)
                    states.append(int(not display and not mate));aa.append(own);bb.append(obj);ii.append(0);jj.append(link)
        r.setCollisionActivePairList(states,aa,bb,ii,jj);r.Update()
        return spin

def angled_tool(target,height=300,offset=50):
    tip=np.array(target.Pos());outward=-np.array(target.VZ())
    flange=transl(*(tip+offset*outward+[0,0,height]))*rotx(math.pi)
    return invH(flange)*target

def low_profile_clamp_tool(target):
    back=target*transl(0,0,-12);stem=np.array(back.Pos());stem[1]=160
    flange=transl(*(stem+[0,0,300]))*rotx(math.pi)
    path=[[0,0,0],(invH(flange)*transl(*stem)).Pos(),(invH(flange)*back).Pos()]
    return invH(flange)*target,{'path':path,'radii':[8,2],'bit_length':12,
        'status':'SIMULATION_ASSUMED low-profile side-entry H2.5 concept; 6mm axial approach above base; load/stiffness NOT_VALIDATED'}

EXTENSION='Demo_H4_Extension_AF4'
ADAPTER='Demo_Driver_30deg_Adapter_CONCEPT'
ADAPTER_FRAME='Demo_Driver_Angled_Mount'
def driver_adapter(r,pose=None):
    mount=r.Item(MOUNT);frame=r.Item(ADAPTER_FRAME);part=r.Item(ADAPTER)
    if pose is None:
        if frame.Valid():mount.setParent(r.Item('RA3_PiPER'));frame.Delete()
        if part.Valid():part.Delete()
        return
    pose=Mat(pose) if isinstance(pose,list) else pose
    if frame.Valid() and max(pose_error(frame.Pose(),pose))<1e-8:return
    if not frame.Valid():frame=r.AddFrame(ADAPTER_FRAME,r.Item('RA3_PiPER'))
    frame.setPose(pose);frame.setVisible(False);mount.setParent(frame)
    if part.Valid():part.Delete()
    bottom=[np.array([12*math.cos(a),12*math.sin(a),0.]) for a in np.linspace(0,2*math.pi,16,endpoint=False)]
    top=[np.array(pose.Pos())+np.array(pose.rows)[:3,:3]@p for p in bottom];mesh=[]
    for i in range(16):
        j=(i+1)%16
        for tri in [(bottom[i],bottom[j],top[i]),(top[i],bottom[j],top[j]),(np.zeros(3),bottom[j],bottom[i]),(np.array(pose.Pos()),top[i],top[j])]:mesh.extend(tri)
    part=r.AddShape(Mat(np.asarray(mesh).T.tolist()));part.setName(ADAPTER);part.setParent(r.Item('RA3_PiPER'));part.setPose(eye(4));part.setColor([.3,.5,.65,1])
    states=[];aa=[];bb=[];ii=[];jj=[]
    for obj in r.ItemList():
        if obj.Type() not in [2,4,5] or obj.item==part.item:continue
        count=(6 if obj.Name()=='RA1_RobotiQ_2F85_Mechanism' else len(obj.Joints().list())) if obj.Type()==2 else 0
        for link in range(count+1):
            display=obj.Name().startswith(('Envelope_VisualRotationMarker_','Boundary_Display','SafetyZone_')) or obj.Name()=='Legacy6_Worm_Combined_REFERENCE_ONLY'
            mate=obj.Name()==MOUNT or (obj.Name()=='RA3_PiPER' and link==6)
            states.append(int(not display and not mate));aa.append(part);bb.append(obj);ii.append(0);jj.append(link)
    r.setCollisionActivePairList(states,aa,bb,ii,jj);r.Update()

def driver_extension(r,extension,hex_mm=3):
    """Change only the concept H3 shaft length; keep its true 3mm AF profile.

    Source install_repaired_tools.py defines its local Z range 283.781..333.781.
    Scaling about the fixed root lengthens that shaft and changes TCP together.
    """
    current=float(r.getParam('Demo_H3_Extension_mm') or 0)
    h3_extension=extension if hex_mm==3 else 0
    if abs(h3_extension-current)>1e-8:
        shaft=r.Item('H3_Central_Shaft_CONCEPT')
        shaft.Scale([1,1,(50+h3_extension)/(50+current)])
        shaft.setPose(transl(0,0,-283.78177643*h3_extension/50))
    old=r.Item(EXTENSION)
    if old.Valid():old.Delete()
    if hex_mm==4 and extension:
        mesh=np.asarray(cylinder([0,0,333.78177643],[0,0,333.78177643+extension],4/math.sqrt(3),6))
        mesh=(np.array(rotz(math.pi/6).rows)[:3,:3]@mesh.T).T
        part=r.AddShape(Mat(mesh.T.tolist()));part.setName(EXTENSION);part.setParent(r.Item('Screwdriver_Axis'));part.setPose(eye(4));part.setColor([.2,.8,.45,1])
        states=[];aa=[];bb=[];ii=[];jj=[]
        for obj in r.ItemList():
            if obj.Type() not in [2,4,5] or obj.item==part.item:continue
            count=(6 if obj.Name()=='RA1_RobotiQ_2F85_Mechanism' else len(obj.Joints().list())) if obj.Type()==2 else 0
            for link in range(count+1):
                display=obj.Name().startswith(('Envelope_VisualRotationMarker_','Boundary_Display','SafetyZone_')) or obj.Name()=='Legacy6_Worm_Combined_REFERENCE_ONLY'
                mate=obj.Name()=='H3_Central_Shaft_CONCEPT' or (obj.Name()=='H4_Telescopic_Sleeve_CONCEPT' and link==1)
                states.append(int(not display and not mate));aa.append(part);bb.append(obj);ii.append(0);jj.append(link)
        r.setCollisionActivePairList(states,aa,bb,ii,jj)
    frame=r.Item(ADAPTER_FRAME);mount_pose=frame.Pose() if frame.Valid() else eye(4)
    tcp=r.Item('Screwdriver_TCP');tcp.setPoseTool(mount_pose*transl(0,0,333.78177643+extension))
    r.Item('RA3_PiPER').setPoseTool(tcp);r.setParam('Demo_H3_Extension_mm',str(h3_extension));r.Update()
