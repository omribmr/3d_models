"""CNC dust shoe for an 80 mm spindle: clamp body + magnetic brush ring.

Run:  pip install cadquery && python dust_shoe.py
Writes STEP and STL files next to this script. All dimensions in mm.
Origin: spindle axis, Z=0 is the joint between body and brush ring, Z up.
"""
import math
from pathlib import Path
import cadquery as cq

# ---- Parameters ------------------------------------------------------
SPINDLE_D = 80.0      # known: spindle outer diameter
SPINDLE_CLR = 0.4     # on diameter; closed by the clamp
HOSE_ID = 40.0        # ASSUMPTION: inner diameter of the vacuum hose
HOSE_CLR = 0.4        # on diameter; the port goes inside the hose
PORT_WALL = 2.8
PORT_X = 75.0         # spindle axis to port axis
PORT_TOP = 96.0
DUCT_TOP = 54.0       # hose stop
WALL = 4.8            # body wall
BODY_H = 72.0
FLANGE_ID = 68.0      # opening below the spindle
FLANGE_T = 7.8
FLOOR = 5.0           # duct floor
SLIT_Z = 38.0         # horizontal relief slit: 38..40
SLIT_H = 2.0
SLIT_GAP = 3.0        # vertical clamp slit
CLAMP_ANG = 135.0     # clamp ears, degrees from the hose port
SLIT_HALF = 95.0      # the relief slit spans CLAMP_ANG +/- this
EAR_T, EAR_L = 10.0, 21.0
BOLT_P, BOLT_Z, BOLT_D = 12.0, 63.0, 6.6      # M6
NUT_AF, NUT_T = 10.3, 5.5
MAG_D, MAG_H, MAG_N = 8.2, 3.2, 6             # 8x3 magnets
MAG_R, MAG_A0 = 39.3, 30.0
RING_H = 15.0
RING_ID = 63.0
LIP_H, LIP_CLR = 3.0, 0.25                    # locating lip, per side
GROOVE_W, GROOVE_H, GROOVE_R = 5.4, 10.0, 39.5  # strip-brush backing
SUPPORT_GAP = 0.2     # one layer between built-in fins and the clamp band

BORE_R = (SPINDLE_D + SPINDLE_CLR) / 2
OUT_R = BORE_R + WALL
PORT_R = (HOSE_ID - HOSE_CLR) / 2
PORT_RI = PORT_R - PORT_WALL


def cyl(r, h, z=0.0, x=0.0):
    return cq.Workplane("XY", origin=(x, 0, z)).circle(r).extrude(h)


def tube(ro, ri, h, z=0.0):
    return cq.Workplane("XY", origin=(0, 0, z)).circle(ro).circle(ri).extrude(h)


def slot_wire(x1, r1, x2, r2, z):
    """Outline of the hull of two circles, always four edges (for lofting)."""
    a = math.acos((r1 - r2) / (x2 - x1))
    p = lambda x, r, t: cq.Vector(x + r * math.cos(t), r * math.sin(t), z)
    V = cq.Edge
    return cq.Wire.assembleEdges([
        V.makeThreePointArc(p(x1, r1, a), p(x1, r1, math.pi), p(x1, r1, -a)),
        V.makeLine(p(x1, r1, -a), p(x2, r2, -a)),
        V.makeThreePointArc(p(x2, r2, -a), p(x2, r2, 0), p(x2, r2, a)),
        V.makeLine(p(x2, r2, a), p(x1, r1, a))])


def duct(r1, r2, z0, z1):
    """Flat underneath, roof rising at >45 deg to the port: no supports."""
    return cq.Workplane(obj=cq.Solid.makeLoft([
        slot_wire(34, r1, PORT_X, r2, z0),
        slot_wire(PORT_X - 0.5, r2 - 0.01, PORT_X, r2, z1)], True))


def at_clamp(w):
    return w.rotate((0, 0, 0), (0, 0, 1), CLAMP_ANG)


def sector(r, a0, a1, h, z):
    pts = [(0, 0)] + [(r * math.cos(math.radians(a0 + (a1 - a0) * i / 12)),
                       r * math.sin(math.radians(a0 + (a1 - a0) * i / 12)))
                      for i in range(13)]
    return cq.Workplane("XY", origin=(0, 0, z)).polyline(pts).close().extrude(h)


def magnets(z):
    return (cq.Workplane("XY", origin=(0, 0, z))
            .polarArray(MAG_R, MAG_A0, 360, MAG_N).circle(MAG_D / 2).extrude(MAG_H))


def make_body():
    band_z = SLIT_Z + SLIT_H
    b = cyl(OUT_R, BODY_H).faces("<Z or >Z").edges().chamfer(0.6)
    b = b.union(duct(32, PORT_R + 2.2, 0, DUCT_TOP))
    b = b.union(cyl(PORT_R, PORT_TOP - DUCT_TOP + 1, DUCT_TOP - 1, PORT_X)
                .faces(">Z").edges().chamfer(1.0))
    # Clamp ears: 45 deg underside
    ear = (cq.Workplane("XZ", origin=(0, EAR_T + SLIT_GAP / 2, 0))
           .polyline([(OUT_R - 3, band_z), (OUT_R, band_z),
                      (OUT_R + EAR_L, band_z + EAR_L),
                      (OUT_R + EAR_L, BODY_H), (OUT_R - 3, BODY_H)]).close()
           .extrude(2 * EAR_T + SLIT_GAP))
    ear = ear.faces(">X").edges("|Z").fillet(3)
    b = b.union(at_clamp(ear))
    # Bore, flange opening and the 45 deg cone between them
    fr = FLANGE_ID / 2
    prof = (cq.Workplane("XZ").polyline([
        (0, -1), (fr, -1), (fr, FLANGE_T), (BORE_R, FLANGE_T + BORE_R - fr),
        (BORE_R, BODY_H + 1), (0, BODY_H + 1)]).close()
        .revolve(360, (0, 0, 0), (0, 1, 0)))
    b = b.cut(prof)
    # Air path. The inner loft stops at the flange opening, in the bore.
    b = b.cut(duct(28, PORT_RI - 0.3, FLOOR, DUCT_TOP))
    b = b.cut(cyl(PORT_RI, PORT_TOP, DUCT_TOP - 0.5, PORT_X))
    b = b.cut(magnets(0))
    # Relief slit under the band, then the vertical slit
    b = b.cut(sector(80, CLAMP_ANG - SLIT_HALF, CLAMP_ANG + SLIT_HALF, SLIT_H, SLIT_Z)
              .intersect(tube(OUT_R + 1, BORE_R - 1, SLIT_H, SLIT_Z)))
    b = b.cut(at_clamp(cq.Workplane("XY", origin=(OUT_R, 0, SLIT_Z))
                       .rect(60, SLIT_GAP).extrude(BODY_H)))
    # Built-in fins carry the band while printing; they stay in place
    fins = None
    for i in range(-10, 11):
        f = (cq.Workplane("XY", origin=((OUT_R + BORE_R) / 2, 0, SLIT_Z - 0.4))
             .rect(WALL - 1.2, 1.2).extrude(SLIT_H + 0.4 - SUPPORT_GAP)
             .rotate((0, 0, 0), (0, 0, 1), CLAMP_ANG + (i + 0.5) * 8.8))
        fins = f if fins is None else fins.union(f)
    b = b.union(fins)
    # M6 through hole and nut trap
    bolt = (cq.Workplane("XZ", origin=(OUT_R + BOLT_P, 40, BOLT_Z))
            .circle(BOLT_D / 2).extrude(80))
    nut = (cq.Workplane("XZ", origin=(OUT_R + BOLT_P, EAR_T + SLIT_GAP / 2 + 1, BOLT_Z))
           .polygon(6, NUT_AF / math.cos(math.pi / 6)).extrude(NUT_T + 1))
    return b.cut(at_clamp(bolt)).cut(at_clamp(nut))


def make_ring():
    r = cyl(OUT_R, RING_H, -RING_H).faces("<Z or >Z").edges().chamfer(0.6)
    r = r.union(cyl(FLANGE_ID / 2 - LIP_CLR, LIP_H + 1, -1)
                .faces(">Z").edges().chamfer(0.6))
    tab = (cq.Workplane("XY", origin=(OUT_R + 3, 0, -RING_H)).rect(12, 14)
           .extrude(8).edges("|Z and >X").fillet(3))
    r = r.union(at_clamp(tab))
    r = r.cut(cyl(RING_ID / 2, 60, -40))
    r = r.cut(tube(GROOVE_R + GROOVE_W / 2, GROOVE_R - GROOVE_W / 2, GROOVE_H, -RING_H))
    return r.cut(magnets(-MAG_H))


def make_fit_test():
    """Quick 1:1 check of the two unknown fits: spindle bore and hose port."""
    a = tube(BORE_R + 2.4, BORE_R, 8)
    b = tube(PORT_R, PORT_RI, 15)
    return a.union(b)


if __name__ == "__main__":
    out = Path(__file__).parent
    parts = {"body": make_body(), "brush_ring": make_ring(), "fit_test": make_fit_test()}
    for name, w in parts.items():
        for ext in ("step", "stl"):
            d = out / ext
            d.mkdir(exist_ok=True)
            kw = dict(tolerance=0.02, angularTolerance=0.08) if ext == "stl" else {}
            cq.exporters.export(w, str(d / f"{name}.{ext}"), **kw)
        bb = w.val().BoundingBox()
        print(f"{name}: solids={w.solids().size()} valid={w.val().isValid()} "
              f"size={bb.xlen:.1f}x{bb.ylen:.1f}x{bb.zlen:.1f} vol={w.val().Volume()/1000:.1f}cm3")
