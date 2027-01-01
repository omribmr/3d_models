"""Wall-socket cover: Omri's Fusion model plus two screw ears on the 110 mm sides
(top right and bottom left seen from the front) and a Wi-Fi sign cut in the front.

Axes as in the source STEP: Y = depth (0 = front face, 110 = open rim, against the wall),
X = 110 mm width, Z = 160 mm height. Printed front face down, so +Y is up.
Needs: pip install cadquery
"""
import math
from pathlib import Path
import cadquery as cq

HERE = Path(__file__).parent
SOURCE = HERE / "כיסוי שקע חשמל.step"

DEPTH = 110.0        # rim plane, touches the wall
HALF_H = 80.0        # outer face of the top / bottom walls
EAR_OUT = 15.0       # how far the ear sticks out of the wall
EAR_LIP = 4.5        # full-thickness edge of the ear, before the 45 deg slope
EAR_FLARE = 23.0     # screw axis to where the inner side of the ear meets the wall
EAR_TIP_R = 9.0      # rounding of the ear tip
SCREW_X = 46.0       # screw axis from the centre line; 55 - EAR_TIP_R keeps the ear flush with the side
SCREW_OFF = 8.5      # screw axis to outer wall face
SCREW_D = 3.4        # clearance hole for a 3 mm screw
SEAT_T = 4.0         # solid plastic under the countersink
HEAD_D = 7.5         # opening for the screw head and the driver tip
# Wi-Fi sign in the front: arcs open toward +X, so it reads upright when the box is mounted lying down
WIFI_R = (54.0, 37.0, 20.0)  # arc radii, large to small (slot centre line)
WIFI_X = -34.0       # common centre of the arcs
WIFI_HALF = 50.0     # half opening angle, degrees
WIFI_W = 4.0         # slot width, round ends
LIGHT_WALL = 1.2     # wall and front thickness of the light version (original: 2.5)
SINK = 1.0           # overlap into the wall for a clean union


def ear():
    """Top ear, flush with the +X side of the cover. The bottom one is the same ear turned 180 deg."""
    # outline seen from the front (X, Z): straight outer side, round tip, inner side flares into the wall
    cz, r = HALF_H + EAR_OUT - EAR_TIP_R, EAR_TIP_R
    bx, bz = -EAR_FLARE, HALF_H                          # relative to the screw axis
    a = math.atan2(bz - cz, bx) - math.acos(r / math.hypot(bx, bz - cz))
    tx, tz = r * math.cos(a), cz + r * math.sin(a)       # tangent point on the tip circle
    outline = (cq.Workplane("XZ", origin=(SCREW_X, DEPTH, 0))
               .moveTo(r, HALF_H - SINK).lineTo(r, cz)
               .threePointArc((r * math.cos(math.pi / 4), cz + r * math.sin(math.pi / 4)), (0, cz + r))
               .threePointArc((r * math.cos((a % math.tau + math.pi / 2) / 2), cz + r * math.sin((a % math.tau + math.pi / 2) / 2)), (tx, tz))
               .lineTo(bx, bz).lineTo(bx, HALF_H - SINK).close()
               .extrude(EAR_LIP + EAR_OUT + SINK))       # XZ normal is -Y, toward the front
    # side profile (Y, Z): 45 deg slope from the wall to the ear edge, so no supports
    z0, z1 = HALF_H - SINK, HALF_H + EAR_OUT
    slope = (cq.Workplane("YZ").polyline([(DEPTH, z0), (DEPTH, z1), (DEPTH - EAR_LIP, z1),
                                          (DEPTH - EAR_LIP - EAR_OUT - SINK, z0)]).close()
             .extrude(100, both=True))
    return outline.intersect(slope)


def screw_cut():
    """Hole + 90 deg countersink + head channel, all along Y: no flat ceiling to bridge."""
    r, h = SCREW_D / 2, HEAD_D / 2
    y1 = DEPTH - SEAT_T
    y2 = y1 - (h - r)
    z = HALF_H + SCREW_OFF
    round_cut = (cq.Workplane("XY", origin=(SCREW_X, 0, z))
            .polyline([(0, DEPTH + 1), (r, DEPTH + 1), (r, y1), (h, y2), (h, DEPTH - 30), (0, DEPTH - 30)]).close()
                 .revolve(360, (0, 0, 0), (0, 1, 0)))

    # the far side of the opening is a 45 deg V (teardrop), so the slope closes around it without support
    def tear(y, rad):
        k = rad / math.sqrt(2)
        return cq.Wire.makePolygon([cq.Vector(SCREW_X + a, y, z + b) for a, b in
                                    ((0, 0), (k, k), (0, 2 * k), (-k, k))], close=True)

    channel = cq.Solid.makeLoft([tear(DEPTH - 30, h), tear(y2, h)], True)
    r2 = r / math.sqrt(2)                                # here the V point lies on the screw hole itself
    taper = cq.Solid.makeLoft([tear(y2, h), tear(y2 + h - r2, r2)], True)
    return round_cut.union(cq.Workplane(obj=channel)).union(cq.Workplane(obj=taper))


def wifi_cut():
    def pt(r, deg):                                      # angle measured from +X toward +Z
        t = math.radians(deg)
        return WIFI_X + r * math.cos(t), r * math.sin(t)

    cut = cq.Workplane("XY")
    h, w = WIFI_HALF, WIFI_W / 2
    for r in WIFI_R:
        ex, ez = pt(r, h)
        t = math.radians(h)
        tip = (ex - w * math.sin(t), ez + w * math.cos(t))
        slot = (cq.Workplane("XZ", origin=(0, 5, 0))
                .moveTo(*pt(r + w, -h)).threePointArc(pt(r + w, 0), pt(r + w, h))
                .threePointArc(tip, pt(r - w, h))
                .threePointArc(pt(r - w, 0), pt(r - w, -h))
                .threePointArc((tip[0], -tip[1]), pt(r + w, -h)).close().extrude(10))
        cut = cut.add(slot)
    return cut.combine()


def build(wall=None):
    """wall: thin the walls from the inside to this thickness; outside, slots and ears stay the same."""
    e = ear().cut(screw_cut())
    body = cq.importers.importStep(str(SOURCE))
    body = body.union(e).union(e.rotate((0, 0, 0), (0, 1, 0), 180))
    body = body.cut(wifi_cut())
    if wall:
        inside = (cq.Workplane("XY").box(110 - 2 * wall, DEPTH + 30, 2 * (HALF_H - wall))
                  .translate((0, wall + (DEPTH + 30) / 2, 0)).faces("<Y").edges().fillet(3))
        body = body.cut(inside)
    return body


def main():
    cover = build()
    # small test print: the top ear with the piece of wall behind it
    test = cover.intersect(cq.Workplane("XY").box(44, 30, 30).translate((SCREW_X + 9 - 22, DEPTH - 15, HALF_H + 5)))
    for name, part in (("socket_cover", cover), ("socket_cover_light", build(LIGHT_WALL)),
                       ("screw_test", test)):
        up = part.rotate((0, 0, 0), (1, 0, 0), 90)       # print orientation: front face down
        up = up.translate((0, 0, -up.val().BoundingBox().zmin))
        cq.exporters.export(up if name == "screw_test" else part, str(HERE / "step" / f"{name}.step"))
        cq.exporters.export(up, str(HERE / "stl" / f"{name}.stl"), tolerance=0.02, angularTolerance=0.1)
        b = up.val().BoundingBox()
        print(name, f"{b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f}", "solids", up.solids().size(),
              "valid", up.val().isValid(), "cm3", round(up.val().Volume() / 1000, 1))


if __name__ == "__main__":
    main()
