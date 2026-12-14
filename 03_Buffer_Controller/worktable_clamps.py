"""Two short sliding retainers for the frozen central trunnion motion."""
import math
import time

from robodk.robomath import invH, transl

from buffer_controller import block, check, delta, frame

DATUM = 'Central_Fixture_Product_Datum'
BASE = 'Base Plat'
CLAMP_TINT = [.59, .65, .72, 1]
TIP_TINT = [.86, .39, .16, 1]
STROKE = 8
LIP_GAP = .35


class WorktableClamps:
    def __init__(self, link, new=False):
        self.link = link
        self.datum = link.Item(DATUM)
        self.workpiece = link.Item(BASE)
        check(self.datum.Valid() and self.workpiece.Valid(), 'Clamp datums missing')
        self.slides = []
        self.geometries = []
        if new:
            link.Render(False)
        for side in (-1, 1):
            name = f'Worktable_Clamp_{"L" if side < 0 else "R"}'
            if new:
                # Two separate low bodies mount directly to the unmodified
                # carrier; each lip crosses the measured 195 mm base edge.
                y = -53 if side < 0 else 53
                root = frame(link, name, self.datum, transl(112 * side, y, 0))
                block(link, root, name+'_Body', (-7, -6, .2, 7, 6, 6), CLAMP_TINT)
                slide = frame(link, name+'_Slide', root)
                x1, x2 = (-17.7, 3) if side > 0 else (-3, 17.7)
                post_1, post_2 = (-9,-4) if side > 0 else (4,9)
                block(link, slide, name+'_Short_Lip', (x1,-3,10+LIP_GAP,x2,3,13), TIP_TINT)
                block(link, slide, name+'_Stem', (post_1,-3,4,post_2,3,12), TIP_TINT)
                slide.setPose(transl(side*STROKE, 0, 0))
            else:
                slide = link.Item(name+'_Slide')
            check(slide.Valid(), f'Clamp slide missing: {name}')
            self.slides.append((slide, side))
            self.geometries.extend(link.Item(name + suffix) for suffix in ('_Body','_Short_Lip','_Stem'))
        self.locked = False
        self.events = []
        self.held_pose = None
        if new:
            self.link.Render(True)
            self.link.Update()

    def at_flat(self):
        world = self.datum.PoseAbs()
        return abs(world[2, 2] - 1) <= 1e-6

    def switch(self, locked, *, motion_check=None):
        if self.locked == locked:
            return
        if locked:
            check(self.workpiece.Parent().item == self.datum.item, 'Original base has not been seated in the worktable')
            self.held_pose = invH(self.datum.PoseAbs()) * self.workpiece.PoseAbs()
        else:
            check(self.at_flat(), 'A tilted worktable may not unlock')
        start = time.perf_counter()
        for sample in range(1, 9):
            distance = STROKE * ((1 - sample / 8) if locked else sample / 8)
            for part, sign in self.slides:
                part.setPose(transl(sign * distance, 0, 0))
            self.link.Update()
            if motion_check:
                motion_check('CLAMP_CLOSING' if locked else 'CLAMP_OPENING')
            time.sleep(.022)
        self.locked = locked
        self.events.append({'state': 'LOCKED' if locked else 'OPEN',
                            'stroke_mm': STROKE, 'wall_s': time.perf_counter() - start,
                            'fixture_pose': self.datum.PoseAbs().rows})

    def verify_holding(self):
        check(self.locked and self.workpiece.Parent().item == self.datum.item, 'Fixture product is not locked to the worktable')
        measured = invH(self.datum.PoseAbs()) * self.workpiece.PoseAbs()
        value = delta(measured, self.held_pose)
        check(value <= .001, 'Product shifted relative to the fixture during its original rotation')
        return value
