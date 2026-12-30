"""Fixes the three extension-rod parts: snap-in ball socket, coarse support-free threads.

Run: python fix_parts.py   (needs cadquery, trimesh). Reads original/, writes step/ and stl/.
"""
import math
from pathlib import Path

import cadquery as cq
import trimesh

HERE = Path(__file__).parent

# --- parameters (mm) ---
SOCKET_SHALLOWER = 1.0      # how much the socket depth is reduced
BALL_R = 17.5               # ball and socket radius, as in the originals
SOCKET_GAP = 0.2            # radial gap between ball and socket
BORE_GAP = 0.3              # radial gap of the rigid mouth between the fingers
SNAP = 0.5                  # how far each finger lip reaches over the ball, radially
FINGER_AT = (90, 180, 270)  # degrees around the socket axis; 0 is the mounting-plate side
FINGER_HALF = 22            # half width of a finger, degrees
SLOT_HALF = 28              # half width of its window, degrees
FINGER_R = 20.5             # outer radius of the fingers
LIP_TOP = 6.1               # finger tip, measured from the ball centre
WINDOW_FLOOR = -14.0        # bottom of the finger windows, measured from the ball centre

THREAD_D = 20.0             # trapezoidal, right-handed, 45-degree flanks: no supports
PITCH = 5.0
THREAD_DEPTH = 1.75
CREST = 0.8                 # flat width of the thread crest
CLEARANCE = 0.25            # radial, on EACH part. Raise to 0.35 if tight
THREAD_LEN = 25.0           # stud length
HOLE_EXTRA = 1.0            # hole is deeper than the stud, so the shoulders meet
JOINT_Z = 100.0             # face where the rods meet, in both original files

# Socket axis, read from the original file: sphere centre, and direction out of the opening
SOCKET_C = cq.Vector(-67.2141770732397, -59.9319332264376, 0)
SOCKET_N = cq.Vector(-0.9903734301856401, -0.13842134511096602, 0)
SOCKET_FACE = 5.5           # sphere centre to opening plane


def load(name):
    return cq.importers.importStep(str(HERE / "original" / name)).val()


def cyl(r, h, z=0.0):
    return cq.Solid.makeCylinder(r, h, cq.Vector(0, 0, z))


def thread_solid(length, dr):
    """Trapezoidal threaded cylinder from z=0 up, every radius offset by dr."""
    p = PITCH
    major = THREAD_D / 2 + dr
    minor = major - THREAD_DEPTH
    sink = 0.1              # ridge root is buried in the core for a clean union
    half_crest = CREST / 2
    half_root = half_crest + THREAD_DEPTH + sink
    turns = length + 2 * p

    def helix(r, dz):
        return cq.Wire.makeHelix(p, turns, r).moved(cq.Location(cq.Vector(0, 0, dz - p))).Edges()[0]

    ri = minor - sink
    e = [helix(ri, -half_root), helix(major, -half_crest),
         helix(major, half_crest), helix(ri, half_root)]
    sides = [cq.Face.makeRuledSurface(e[i], e[(i + 1) % 4]) for i in range(4)]
    caps = [cq.Face.makeFromWires(cq.Wire.makePolygon([x.positionAt(t) for x in e], close=True))
            for t in (0, 1)]
    ridge = cq.Solid.makeSolid(cq.Shell.makeShell(sides + caps))
    if ridge.Volume() < 0:
        ridge = cq.Solid(ridge.wrapped.Reversed())
    core = cyl(minor, length + 4 * p, -2 * p)
    return core.fuse(ridge).intersect(cyl(major + 1, length)), major, minor


def cone(r1, r2, h, z):
    return cq.Solid.makeCone(r1, r2, h, cq.Vector(0, 0, z))


def fix_ball_rod():
    """Part 1: fill the old hole and cut the new thread, with a 45-degree roof."""
    s = load("part1_ball_rod.step")
    depth = THREAD_LEN + HOLE_EXTRA
    s = s.fuse(cyl(9.5, 27, JOINT_Z - 27))
    tool, major, minor = thread_solid(depth, CLEARANCE)
    s = s.cut(tool.moved(cq.Location(cq.Vector(0, 0, JOINT_Z - depth))))
    s = s.cut(cone(0, major, major, JOINT_Z - depth - major))
    c = major + 0.4 - minor
    return s.cut(cone(minor, major + 0.4, c, JOINT_Z - c)).clean()


def fix_handle_rod():
    """Part 2: replace the old stud with the new thread."""
    s = load("part2_handle_rod.step")
    s = s.cut(cyl(12, THREAD_LEN + 5, JOINT_Z))
    stud, major, minor = thread_solid(THREAD_LEN, -CLEARANCE)
    top, tip = major + 0.5, minor - 0.25        # lead-in chamfer at the stud tip
    c = top - tip
    env = (cq.Workplane("XZ").polyline([(0, 0), (top, 0), (top, THREAD_LEN - c),
                                        (tip, THREAD_LEN), (0, THREAD_LEN)])
           .close().revolve(360, (0, 0, 0), (0, 1, 0)).val())
    stud = stud.intersect(env).moved(cq.Location(cq.Vector(0, 0, JOINT_Z)))
    # short overlap into the body so the union is a single solid
    return s.fuse(stud, cyl(minor - 0.5, 2, JOINT_Z - 1)).clean()


def finger(phi):
    """Snap finger in socket coordinates (origin at ball centre, z out of the opening)."""
    rs, lip = BALL_R + SOCKET_GAP, BALL_R - SNAP
    z_lip = math.sqrt(BALL_R**2 - lip**2) + 0.05        # just past the seated ball
    z_in = math.sqrt(rs**2 - (lip + 0.25) ** 2) - 0.75
    r = lambda rad, z: math.sqrt(rad**2 - z**2)
    zb = WINDOW_FLOOR - 1.0                             # buried in the body
    prof = (cq.Workplane("XZ").moveTo(r(rs, zb), zb)
            .threePointArc((r(rs, -5), -5), (r(rs, z_in), z_in))
            .lineTo(lip, z_lip).lineTo(lip, z_lip + 0.3)
            .lineTo(lip + LIP_TOP - z_lip - 0.3, LIP_TOP)
            .lineTo(FINGER_R - 0.5, LIP_TOP).lineTo(FINGER_R, LIP_TOP - 0.5).lineTo(FINGER_R, 0)
            .threePointArc((r(FINGER_R, -6), -6), (r(FINGER_R, -12), -12))
            .lineTo(r(FINGER_R, -12) + 2, WINDOW_FLOOR).lineTo(r(FINGER_R, -12) + 2, zb).close())
    return centred(prof.revolve(2 * FINGER_HALF, (0, 0, 0), (0, 1, 0)).val(), phi)


def centred(solid, phi):
    """Turn a sector so that its middle sits at angle phi, whichever way it was revolved."""
    c = solid.Center()
    return solid.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1),
                        phi - math.degrees(math.atan2(c.y, c.x)))


def window(phi):
    """Cut-out that frees a finger: its slot on both sides and the space behind it."""
    prof = cq.Workplane("XZ").moveTo(0, WINDOW_FLOOR).lineTo(32, WINDOW_FLOOR).lineTo(32, 12).lineTo(0, 12).close()
    return centred(prof.revolve(2 * SLOT_HALF, (0, 0, 0), (0, 1, 0)).val(), phi)


def fix_socket():
    """Part 3: fill the old socket, recut it 1 mm shallower with three snap fingers."""
    s = load("part3_socket.step")
    face = SOCKET_C + SOCKET_N * SOCKET_FACE
    ball = cq.Workplane("XY").sphere(BALL_R + 0.1).val().moved(cq.Location(SOCKET_C))
    front = cq.Solid.makeCylinder(60, 60, face, SOCKET_N)
    plug = ball.cut(front).fuse(
        cq.Solid.makeCylinder(BALL_R - 0.1, SOCKET_FACE, SOCKET_C, SOCKET_N))
    s = s.fuse(plug).clean()

    centre = SOCKET_C + SOCKET_N * SOCKET_SHALLOWER
    up = cq.Vector(SOCKET_N.y, -SOCKET_N.x, 0)          # towards the mounting plate
    loc = cq.Plane(origin=centre, xDir=up, normal=SOCKET_N).location
    for phi in FINGER_AT:
        s = s.cut(window(phi).moved(loc))
    for phi in FINGER_AT:
        s = s.fuse(finger(phi).moved(loc))

    # rigid mouth: straight bore with a lead-in, kept away from the fingers
    mouth_z = SOCKET_FACE - SOCKET_SHALLOWER
    bore_r = BALL_R + BORE_GAP
    bore = cyl(bore_r, mouth_z + 1).fuse(cone(bore_r, bore_r + 1.8, 1.8, mouth_z - 0.8))
    for phi in FINGER_AT:
        bore = bore.cut(window(phi))
    s = s.cut(bore.moved(loc))
    seat = cq.Workplane("XY").sphere(BALL_R + SOCKET_GAP).val()
    # below the equator only: above it the bore and the finger lips define the shape
    seat = seat.cut(cyl(40, 40))
    return s.cut(seat.moved(loc))


def fit_test():
    """Small coupon with the real joints: socket, ball, nut and stud, each on its flat face."""
    centre = SOCKET_C + SOCKET_N * SOCKET_SHALLOWER
    up = cq.Vector(SOCKET_N.y, -SOCKET_N.x, 0)
    loc = cq.Plane(origin=centre, xDir=up, normal=SOCKET_N).location
    socket = fix_socket().moved(loc.inverse).intersect(cyl(25, 40, -21)).translate(cq.Vector(0, 0, 21))
    rod = fix_ball_rod()
    ball = rod.intersect(cyl(30, 48, -38))
    nut = rod.intersect(cyl(30, 18, JOINT_Z - 18))
    flip = lambda x, z: x.rotate(cq.Vector(), cq.Vector(1, 0, 0), 180).translate(cq.Vector(0, 0, z))
    stud = fix_handle_rod().intersect(cyl(17.5, 33, JOINT_Z - 8)).translate(cq.Vector(0, 0, 8 - JOINT_Z))
    parts = [socket, flip(ball, 10), flip(nut, JOINT_Z), stud]
    return [p.translate(cq.Vector(x, y, 0)) for p, (x, y) in zip(parts, [(0, 0), (52, 0), (0, 52), (52, 52)])]


PARTS = {"part1_ball_rod": fix_ball_rod, "part2_handle_rod": fix_handle_rod,
         "part3_socket": fix_socket}

def write_stl(shapes, name):
    meshes = []
    for shape in shapes:
        verts, faces = shape.tessellate(0.01, 0.1)
        mesh = trimesh.Trimesh([v.toTuple() for v in verts], faces)
        mesh.merge_vertices()
        mesh.update_faces(mesh.nondegenerate_faces())   # sphere poles give zero-area triangles
        assert mesh.is_watertight, f"{name}: STL not watertight"
        meshes.append(mesh)
    trimesh.util.concatenate(meshes).export(HERE / "stl" / f"{name}.stl")


if __name__ == "__main__":
    import sys
    for name in sys.argv[1:] or [*PARTS, "fit_test"]:
        shapes = fit_test() if name == "fit_test" else [PARTS[name]()]
        for shape in shapes:
            assert shape.isValid() and len(shape.Solids()) == 1, f"{name}: bad solid"
        if name != "fit_test":
            cq.exporters.export(cq.Workplane(obj=shapes[0].Solids()[0]), str(HERE / "step" / f"{name}.step"))
        write_stl(shapes, name)
        print(name, "volume", [round(x.Volume()) for x in shapes])
