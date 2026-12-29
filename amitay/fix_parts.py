"""Fixes the three extension-rod parts: shallower ball socket, printable matching threads.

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
RIM_FILLET = 0.5            # rounding of the socket rim

THREAD_D = 16.0             # M16x2, right-handed (the original was M15x1)
PITCH = 2.0
CLEARANCE = 0.15            # radial, on EACH part. Raise to 0.2 if tight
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
    """ISO 60-degree threaded cylinder from z=0 up, every radius offset by dr."""
    p = PITCH
    h = p * math.sqrt(3) / 2
    major = THREAD_D / 2 + dr
    minor = THREAD_D / 2 - 0.625 * h + dr
    sink = 0.1              # ridge root is buried in the core for a clean union
    half_crest = p / 16
    half_root = half_crest + (major - minor + sink) * math.tan(math.radians(30))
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
    """Part 1: fill the old M15x1 hole and cut an M16x2 one."""
    s = load("part1_ball_rod.step")
    depth = THREAD_LEN + HOLE_EXTRA
    s = s.fuse(cyl(9.5, depth + 1, JOINT_Z - depth - 1))
    tool, major, minor = thread_solid(depth, CLEARANCE)
    s = s.cut(tool.moved(cq.Location(cq.Vector(0, 0, JOINT_Z - depth))))
    c = major + 0.4 - minor
    return s.cut(cone(minor, major + 0.4, c, JOINT_Z - c)).clean()


def fix_handle_rod():
    """Part 2: replace the old M15x1 stud with an M16x2 one."""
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


def fix_socket():
    """Part 3: fill the old socket and recut it closer to the opening."""
    s = load("part3_socket.step")
    face = SOCKET_C + SOCKET_N * SOCKET_FACE
    ball = cq.Workplane("XY").sphere(BALL_R + 0.1).val().moved(cq.Location(SOCKET_C))
    front = cq.Solid.makeCylinder(60, 60, face, SOCKET_N)
    plug = ball.cut(front).fuse(
        cq.Solid.makeCylinder(BALL_R - 0.1, SOCKET_FACE, SOCKET_C, SOCKET_N))
    s = s.fuse(plug).clean()
    new_c = SOCKET_C + SOCKET_N * SOCKET_SHALLOWER
    s = s.cut(cq.Workplane("XY").sphere(BALL_R).val().moved(cq.Location(new_c)))
    rim_r = math.sqrt(BALL_R**2 - (SOCKET_FACE - SOCKET_SHALLOWER) ** 2)
    rim = [e for e in s.Edges() if e.geomType() == "CIRCLE" and abs(e.radius() - rim_r) < 1e-3
           and (e.arcCenter() - face).Length < 1e-3]
    s = s.fillet(RIM_FILLET, rim)
    return s


PARTS = {"part1_ball_rod": fix_ball_rod, "part2_handle_rod": fix_handle_rod,
         "part3_socket": fix_socket}

if __name__ == "__main__":
    import sys
    for name in sys.argv[1:] or PARTS:
        shape = PARTS[name]()
        solids = shape.Solids()
        assert shape.isValid() and len(solids) == 1, f"{name}: bad solid ({len(solids)})"
        wp = cq.Workplane(obj=solids[0])
        cq.exporters.export(wp, str(HERE / "step" / f"{name}.step"))
        verts, faces = solids[0].tessellate(0.01, 0.1)
        mesh = trimesh.Trimesh([v.toTuple() for v in verts], faces)
        mesh.merge_vertices()
        mesh.update_faces(mesh.nondegenerate_faces())   # sphere poles give zero-area triangles
        assert mesh.is_watertight, f"{name}: STL not watertight"
        mesh.export(HERE / "stl" / f"{name}.stl")
        print(name, "volume", round(solids[0].Volume()), "original", round(load(name + ".step").Volume()))
