"""RoboDK geometry and rigid-attachment helpers."""
from pathlib import Path
from robodk.robomath import Mat, transl
ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / '01_CAD_Imported'

def check(condition, description):
    if not condition:
        raise RuntimeError(description)


def delta(a, b):
    return max(abs(a[i, j] - b[i, j]) for i in range(4) for j in range(4))


def attach_static(item, parent):
    before = item.PoseAbs()
    item.setParentStatic(parent)
    check(item.Parent().item == parent.item, f'Unexpected parent of {item.Name()}')
    check(delta(item.PoseAbs(), before) < 0.001, f'Attachment displaced {item.Name()}')


def frame(link, name, parent, pose=None):
    item = link.AddFrame(name, parent)
    item.setPose(pose if pose is not None else transl(0, 0, 0))
    item.setVisible(False)
    return item


def block(link, parent, name, corners, color):
    x0, y0, z0, x1, y1, z1 = corners
    points = [(x0,y0,z0),(x1,y0,z0),(x1,y1,z0),(x0,y1,z0),
              (x0,y0,z1),(x1,y0,z1),(x1,y1,z1),(x0,y1,z1)]
    faces = ((0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7))
    triangles = [list(points[i]) for a,b,c,d in faces for i in (a,b,c,a,c,d)]
    item = link.AddShape(Mat(triangles).tr())
    item.setName(name)
    item.setParent(parent)
    item.setColor(color)
    item.setVisible(True, False)
    return item


def occurrence(link, row, parent, color, shift=(0, 0, 0), name=None):
    path = CAD / 'step_occurrences' / f"{int(row['id']):03}.stl"
    item = link.AddFile(str(path), parent)
    check(item.Valid(), f'Cannot import {path}')
    item.setName(name or f"CAD_{row['id']}_{row['name']}")
    item.setPose(transl(*shift))
    item.setColor(color)
    item.setVisible(True, False)
    return item


def rigid_group(link, path, parent, color):
    item = link.AddFile(str(path), parent)
    check(item.Valid(), f'Cannot load rigid mesh: {path}')
    item.setPose(transl(0, 0, 0))
    item.setName('CAD_' + path.stem)
    item.setColor(color)
    item.setVisible(True, False)
    return item



