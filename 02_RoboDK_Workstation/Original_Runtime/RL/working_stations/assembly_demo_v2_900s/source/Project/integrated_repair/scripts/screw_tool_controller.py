"""Research concept H3/H4/H5 selection. Kinematic latches are not physical sensors."""
from repair_common import *
class ScrewToolController:
 def __init__(self,r):self.r=r;self.modes={x['mode']:x for x in read('Adaptive_Tool_Modes.json')}
 def select(self,mode,zone_clear,animate=True):
  if mode not in self.modes:raise ValueError('Unsupported hex size')
  if not zone_clear:raise RuntimeError('Tool mode change requires verified clearance')
  if float(self.r.getParam('SPINDLE_RPM') or 0)!=0:raise RuntimeError('Stop spindle before selector motion')
  self.r.setParam('BIT_MODE_READY','0');self.r.setParam('AXIAL_LOCK_SIMULATED','0')
  m=self.modes[mode]
  try:
   # Retract H5 before H4; extend H4 before H5, preventing an invalid nesting sequence.
   h4=item(self.r,'H4_Telescopic_Sleeve_CONCEPT');h5=item(self.r,'H5_Telescopic_Sleeve_CONCEPT')
   order=[(h5,0),(h4,m['h4_extension_mm']),(h5,m['h5_extension_mm'])]
   for o,q in order:
    for a in np.linspace(o.Joints().list()[0],q,max(2,math.ceil(abs(q-o.Joints().list()[0]))+1)):
     o.setJoints([float(a)]);update(self.r)
     if animate:self.r.Render(False)
   if abs(h4.Joints().list()[0]-m['h4_extension_mm'])>.001 or abs(h5.Joints().list()[0]-m['h5_extension_mm'])>.001:raise RuntimeError('Mode position not reached')
   self.r.setParam('Bit_Mode_State',mode);self.r.setParam('AXIAL_LOCK_SIMULATED','1');self.r.setParam('BIT_MODE_READY','1')
   return {'mode':mode,'h4_mm':h4.Joints().list()[0],'h5_mm':h5.Joints().list()[0],'latch':'Software position check only'}
  except Exception:
   self.r.setParam('BIT_MODE_READY','0');self.r.setParam('AXIAL_LOCK_SIMULATED','0');self.r.setParam('ERROR','1');raise
 def match_bom(self,screw):
  if screw.get('head_type')!='ISO 4762 socket head cap screw':raise RuntimeError('Actual screw head is not approved for H3/H4/H5')
  desired='MODE_H'+str(int(screw['hex_bit_mm']))
  if self.r.getParam('Bit_Mode_State')!=desired or str(self.r.getParam('BIT_MODE_READY')) not in ['1','1.0']:raise RuntimeError('Bit/BOM mismatch or selector not ready')
  return self.modes[desired]
 @staticmethod
 def thread_frames(pitch_mm,advance_mm,angle_step_deg=30):
  if pitch_mm<=0 or advance_mm<=0 or not 0<angle_step_deg<=30:raise ValueError('Invalid threading parameters')
  total=360*advance_mm/pitch_mm;n=math.ceil(total/angle_step_deg)
  return [{'angle_deg':float(t),'advance_mm':float(pitch_mm*t/360)} for t in np.linspace(0,total,n+1)]
 def spindle_stop(self):self.r.setParam('SPINDLE_RPM','0')
