"""Derive only two local clearances in revision meshes. Keep the original STEP."""
from pathlib import Path
import sys

from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.StlAPI import StlAPI_Writer
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.gp import gp_Pnt

source, revision = map(Path,sys.argv[1:])
out = revision/'01_CAD_Imported'/'simplified'
out.mkdir(exist_ok=True,parents=True)
doc=TDocStd_Document(TCollection_ExtendedString('MDTV-XCAF'))
reader=STEPCAFControl_Reader()
assert reader.ReadFile(str(source))==IFSelect_RetDone and reader.Transfer(doc)
assembly=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
number=0
trays={21:300,31:540,41:780,51:1020,61:1260,71:1500}


def visit(label, location):
    global number
    reference=TDF_Label()
    if assembly.GetReferredShape_s(label,reference):
        location=location.Multiplied(assembly.GetLocation_s(label))
        label=reference
    number+=1
    if number in trays or number==80:
        placed=assembly.GetShape_s(label).Moved(location)
        if number in trays:
            # The two-axis indexing uses the existing continuous tray deck.
            # The old raised stop blocks are flush-trimmed to that deck.
            cut=BRepPrimAPI_MakeBox(gp_Pnt(-410,trays[number]+32,-335),820,28,670).Shape()
        else:
            # Remove only the idle overhang past the present lift mast feet.
            # World clearance to the frozen FR5 pedestal is now 10 mm.
            cut=BRepPrimAPI_MakeBox(gp_Pnt(580,-5,-1055),125,30,510).Shape()
        action=BRepAlgoAPI_Cut(placed,cut)
        assert action.IsDone()
        shape=action.Shape()
        BRepMesh_IncrementalMesh(shape,.15,False,.25,True)
        writer=StlAPI_Writer()
        writer.ASCIIMode=False
        assert writer.Write(shape,str(out/f'{number:03}.stl'))
    children=TDF_LabelSequence()
    assembly.GetComponents_s(label,children)
    for index in range(1,children.Length()+1):
        visit(children.Value(index),location)


roots=TDF_LabelSequence()
assembly.GetFreeShapes(roots)
for index in range(1,roots.Length()+1):
    visit(roots.Value(index),TopLoc_Location())
assert number==115
