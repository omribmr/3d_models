"""Wall-socket cover: Omri's Fusion model plus two screw ears on the 110 mm sides.

Axes as in the source STEP: Y = depth (0 = front face, 110 = open rim, against the wall),
X = 110 mm width, Z = 160 mm height. Printed front face down, so +Y is up.
Needs: pip install cadquery
"""
from pathlib import Path
import cadquery as cq

HERE = Path(__file__).parent
SOURCE = HERE / "כיסוי שקע חשמל.step"

DEPTH = 110.0        # rim plane, touches the wall
HALF_H = 80.0        # outer face of the top / bottom walls
EAR_OUT = 15.0       # how far the ear sticks out of the wall
EAR_LIP = 4.5        # full-thickness edge of the ear, before the 45 deg slope
EAR_BASE = 46.0      # ear width where it leaves the wall
EAR_TIP_R = 9.0      # rounding of the ear tip
SCREW_OFF = 8.5      # screw axis to outer wall face
SCREW_D = 3.4        # clearance hole for a 3 mm screw
SEAT_T = 4.0         # solid plastic under the countersink
HEAD_D = 7.5         # opening for the screw head and the driver tip
SINK = 1.0           # overlap into the wall for a clean union


def ear():
    """Top ear (at +Z). The bottom one is its mirror image."""
    # outline seen from the front (X, Z): flares into the wall, round tip
    import math
    cy, r = HALF_H + EAR_OUT - EAR_TIP_R, EAR_TIP_R
    bx, bz = EAR_BASE / 2, HALF_H
    d = math.hypot(bx, bz - cy)
    a = math.atan2(bz - cy, bx) + math.acos(r / d)       # tangent point on the tip circle
    tx, tz = r * math.cos(a), cy + r * math.sin(a)
    outline = (cq.Workplane("XZ", origin=(0, DEPTH, 0))
               .moveTo(-bx, HALF_H - SINK).lineTo(-bx, bz).lineTo(-tx, tz)
               .threePointArc((0, cy + r), (tx, tz)).lineTo(bx, bz).lineTo(bx, HALF_H - SINK).close()
               .extrude(EAR_LIP + EAR_OUT + SINK))       # XZ normal is -Y, toward the front
    # side profile (Y, Z): 45 deg slope from the wall to the ear edge, so no supports
    z0, z1 = HALF_H - SINK, HALF_H + EAR_OUT
    slope = (cq.Workplane("YZ").polyline([(DEPTH, z0), (DEPTH, z1), (DEPTH - EAR_LIP, z1),
                                          (DEPTH - EAR_LIP - EAR_OUT - SINK, z0)]).close()
             .extrude(EAR_BASE, both=True))
    return outline.intersect(slope)


def screw_cut():
    """Hole + 90 deg countersink + head channel, all along Y: no flat ceiling to bridge."""
    r, h = SCREW_D / 2, HEAD_D / 2
    y1 = DEPTH - SEAT_T
    y2 = y1 - (h - r)
    z = HALF_H + SCREW_OFF
    return (cq.Workplane("XY", origin=(0, 0, z))
            .polyline([(0, DEPTH + 1), (r, DEPTH + 1), (r, y1), (h, y2), (h, DEPTH - 30), (0, DEPTH - 30)]).close()
            .revolve(360, (0, 0, 0), (0, 1, 0)))


def build():
    e = ear().cut(screw_cut())
    body = cq.importers.importStep(str(SOURCE))
    return body.union(e).union(e.mirror("XY"))


def main():
    cover = build()
    # small test print: the top ear with the piece of wall behind it
    test = cover.intersect(cq.Workplane("XY").box(56, 30, 30).translate((0, DEPTH - 15, HALF_H + 5)))
    for name, part in (("socket_cover", cover), ("screw_test", test)):
        up = part.rotate((0, 0, 0), (1, 0, 0), 90)       # print orientation: front face down
        up = up.translate((0, 0, -up.val().BoundingBox().zmin))
        cq.exporters.export(part if name == "socket_cover" else up, str(HERE / "step" / f"{name}.step"))
        cq.exporters.export(up, str(HERE / "stl" / f"{name}.stl"), tolerance=0.02, angularTolerance=0.1)
        b = up.val().BoundingBox()
        print(name, f"{b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f}", "solids", up.solids().size(),
              "valid", up.val().isValid(), "cm3", round(up.val().Volume() / 1000, 1))


if __name__ == "__main__":
    main()
