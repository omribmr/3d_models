"""Preview renders from the STL files. Needs: pip install vtk"""
import math
from pathlib import Path
import vtk

HERE = Path(__file__).parent


def load(name, dz=0.0, clip=False):
    r = vtk.vtkSTLReader()
    r.SetFileName(str(HERE / "stl" / f"{name}.stl"))
    return finish(r, dz, clip)


def finish(src, dz=0.0, clip=False):
    t = vtk.vtkTransform(); t.Translate(0, 0, dz)
    f = vtk.vtkTransformPolyDataFilter(); f.SetTransform(t); f.SetInputConnection(src.GetOutputPort())
    if clip:
        pl = vtk.vtkPlane(); pl.SetNormal(0, 1, 0); pl.SetOrigin(0, 0, 0)
        pc = vtk.vtkPlaneCollection(); pc.AddItem(pl)
        c = vtk.vtkClipClosedSurface(); c.SetClippingPlanes(pc); c.SetInputConnection(f.GetOutputPort())
        f = c
    n = vtk.vtkPolyDataNormals(); n.SetFeatureAngle(30); n.SetInputConnection(f.GetOutputPort())
    return n


def cyl(r, z0, z1, ri=0):
    d = vtk.vtkDiskSource(); d.SetOuterRadius(r); d.SetInnerRadius(ri); d.SetCircumferentialResolution(96)
    e = vtk.vtkLinearExtrusionFilter(); e.SetInputConnection(d.GetOutputPort())
    e.SetVector(0, 0, 1); e.SetExtrusionTypeToVectorExtrusion(); e.SetScaleFactor(z1 - z0)
    tri = vtk.vtkTriangleFilter(); tri.SetInputConnection(e.GetOutputPort())
    return tri, z0


def scene(items, az, el, name, focus, dist):
    ren = vtk.vtkRenderer(); ren.SetBackground(1, 1, 1)
    for src, col, op in items:
        m = vtk.vtkPolyDataMapper(); m.SetInputConnection(src.GetOutputPort()); m.ScalarVisibilityOff()
        a = vtk.vtkActor(); a.SetMapper(m); p = a.GetProperty()
        p.SetColor(*col); p.SetOpacity(op); p.SetAmbient(.3); p.SetDiffuse(.7); p.SetSpecular(.15)
        if name.startswith("section"):
            p.SetInterpolationToFlat()
        ren.AddActor(a)
    w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.SetMultiSamples(8); w.SetSize(1400, 1200); w.AddRenderer(ren)
    c = ren.GetActiveCamera(); a, e = math.radians(az), math.radians(el)
    c.SetFocalPoint(*focus); c.SetViewUp(0, 0, 1); c.SetViewAngle(25)
    c.SetPosition(focus[0] + dist * math.cos(e) * math.cos(a), focus[1] + dist * math.cos(e) * math.sin(a), focus[2] + dist * math.sin(e))
    ren.ResetCameraClippingRange(); w.Render()
    g = vtk.vtkWindowToImageFilter(); g.SetInput(w); g.ReadFrontBufferOff()
    o = vtk.vtkPNGWriter(); o.SetFileName(str(HERE / "previews" / f"{name}.png")); o.SetInputConnection(g.GetOutputPort()); o.Write()


BODY, RING, STEEL, BRUSH = (.25, .45, .75), (.95, .6, .15), (.75, .77, .8), (.15, .15, .15)


def c(r, z0, z1, ri=0, clip=False):
    s, z = cyl(r, z0, z1, ri)
    return finish(s, z, clip)


if __name__ == "__main__":
    (HERE / "previews").mkdir(exist_ok=True)
    b, r = (BODY, 1), (RING, 1)
    scene([(load("body"), *b), (load("brush_ring"), *r)], 100, 28, "assembled", (20, 0, 40), 460)
    scene([(load("body"), *b), (load("brush_ring", -45), *r)], 160, -25, "exploded_below", (20, 0, 15), 560)
    scene([(load("body", 0, True), *b), (load("brush_ring", 0, True), *r),
           (c(40, 38, 130, 0, True), STEEL, 1), (c(28, 26, 38, 0, True), STEEL, 1),
           (c(16, -11, 26, 0, True), STEEL, 1), (c(3, -39, -11, 0, True), STEEL, 1),
           (c(42, -40, -5, 37, True), BRUSH, 1)], -90, 4, "section_with_spindle", (22, 0, 40), 560)
