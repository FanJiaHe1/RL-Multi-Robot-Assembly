import csv
import json
import sys
from pathlib import Path

from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_DocumentTool


source, output = map(Path, sys.argv[1:])
doc = TDocStd_Document(TCollection_ExtendedString('MDTV-XCAF'))
reader = STEPCAFControl_Reader()
assert reader.ReadFile(str(source)) == IFSelect_RetDone, source
assert reader.Transfer(doc)
shapes = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
rows = []
leaves = []


def visit(label, location, parent):
    reference = TDF_Label()
    if shapes.GetReferredShape_s(label, reference):
        location = location.Multiplied(shapes.GetLocation_s(label))
        label = reference
    attribute = TDataStd_Name()
    name = attribute.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attribute) else ''
    children = TDF_LabelSequence()
    shapes.GetComponents_s(label, children)
    placed = shapes.GetShape_s(label).Moved(location)
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(placed, box, False, False)
    extents = tuple(round(x, 3) for x in box.Get())
    occurrence = len(rows) + 1
    row = dict(id=occurrence, parent=parent, name=name, children=children.Length(),
               xmin=extents[0], ymin=extents[1], zmin=extents[2],
               xmax=extents[3], ymax=extents[4], zmax=extents[5])
    rows.append(row)
    if not children.Length():
        leaves.append((occurrence, placed))
    for i in range(1, children.Length() + 1):
        visit(children.Value(i), location, occurrence)


roots = TDF_LabelSequence()
shapes.GetFreeShapes(roots)
for i in range(1, roots.Length() + 1):
    visit(roots.Value(i), TopLoc_Location(), None)
with output.open('w', encoding='utf-8-sig', newline='') as stream:
    writer = csv.DictWriter(stream, list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
mesh_dir = output.parent / '01_CAD_Imported' / 'step_occurrences'
mesh_dir.mkdir(parents=True, exist_ok=True)
for occurrence, shape in leaves:
    BRepMesh_IncrementalMesh(shape, 0.15, False, 0.25, True)
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    assert writer.Write(shape, str(mesh_dir / f'{occurrence:03}.stl'))
    if occurrence in (21, 98, 99, 101, 105, 106):
        exp = TopExp_Explorer(shape, TopAbs_FACE)
        data = []
        while exp.More():
            face = TopoDS.Face_s(exp.Current())
            bounds = Bnd_Box()
            BRepBndLib.AddOptimal_s(face, bounds, False, False)
            if not bounds.IsVoid():
                data.append([round(x, 3) for x in bounds.Get()])
            exp.Next()
        (mesh_dir.parent / f'face_bounds_{occurrence:03}.json').write_text(json.dumps(data), encoding='utf-8')
print(f'{len(rows)} assembly rows, {len(leaves)} exported leaves')
