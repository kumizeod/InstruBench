from pxr import (
    Usd,
    UsdGeom as G,
    UsdPhysics as P,
    PhysxSchema as X,
    Gf,
    Sdf,
    UsdShade as U,
)
from pathlib import Path
import json, numpy as np, os
from shapely.geometry import box, Point
from shapely import constrained_delaunay_triangles, orient_polygons

os.chdir(Path(__file__).resolve().parent)
data = json.loads(next(Path.cwd().glob("corning*.json")).read_text())
w, d, h = [data["dimensions"][a + "Dimension"] for a in "xyz"]
plate = "/World/Plate"
tray = "/World/XY/XCarrier"


def mat(name, rgb, opacity, rough):
    m = U.Material.Define(s, "/World/Looks/" + name)
    shader = U.Shader.Define(s, str(m.GetPath()) + "/PBR")
    shader.CreateIdAttr("UsdPreviewSurface")
    for k, v in [
        ("diffuseColor", rgb),
        ("opacity", opacity),
        ("roughness", rough),
        ("metallic", 0.08),
    ]:
        shader.CreateInput(
            k,
            Sdf.ValueTypeNames.Color3f
            if isinstance(v, tuple)
            else Sdf.ValueTypeNames.Float,
        ).Set(v)
    m.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return m


def rounded(x, y, r):
    return box(-x / 2 + r, -y / 2 + r, x / 2 - r, y / 2 - r).buffer(r, quad_segs=6)


def extrusion(path, region, lo, hi, material):
    region = orient_polygons(region)
    pts = []
    ids = {}
    faces = []

    def point(x, y, z):
        key = (x, y, z)
        if key not in ids:
            ids[key] = len(pts)
            pts.append((x / 1000, y / 1000, z / 1000))
        return ids[key]

    for triangle in constrained_delaunay_triangles(region).geoms:
        corners = list(orient_polygons(triangle).exterior.coords)[:3]
        faces.append([point(*p, hi) for p in corners])
        faces.append([point(*p, lo) for p in corners[::-1]])
    for ring in [region.exterior, *region.interiors]:
        for a, b in zip(ring.coords, ring.coords[1:]):
            u, v = point(*a, lo), point(*b, lo)
            i, j = point(*a, hi), point(*b, hi)
            faces.extend([[u, v, j], [u, j, i]])
    m = G.Mesh.Define(s, path)
    m.CreatePointsAttr(pts)
    m.CreateSubdivisionSchemeAttr("none")
    m.CreateFaceVertexCountsAttr([3] * len(faces))
    m.CreateFaceVertexIndicesAttr(np.array(faces, dtype=np.int32).flatten())
    U.MaterialBindingAPI.Apply(m.GetPrim()).Bind(material)
    return m


def block(parent, name, x, y, z, a, b, c):
    q = G.Cube.Define(s, parent + "/" + name)
    q.CreateSizeAttr(1)
    q.AddTranslateOp().Set((x * 0.001, y * 0.001, z * 0.001))
    q.AddScaleOp().Set((a * 0.001, b * 0.001, c * 0.001))
    q.CreateVisibilityAttr("invisible")
    P.CollisionAPI.Apply(q.GetPrim())
    api = X.PhysxCollisionAPI.Apply(q.GetPrim())
    api.CreateRestOffsetAttr(0)
    api.CreateContactOffsetAttr(0.00009)


def make_plate():
    p = G.Xform.Define(s, plate)
    p.AddTranslateOp().Set((0, -0.032, 0.297))
    p.AddOrientOp().Set(Gf.Quatf(1))
    P.RigidBodyAPI.Apply(p.GetPrim())
    P.MassAPI.Apply(p.GetPrim()).CreateMassAttr(0.035)
    X.PhysxRigidBodyAPI.Apply(p.GetPrim()).CreateSolverPositionIterationCountAttr(24)
    X.PhysxContactReportAPI.Apply(p.GetPrim()).CreateThresholdAttr(0.0)
    milk = mat("ClearPolymer", (0.53, 0.77, 0.85), 0.245, 0.15)
    edge = mat("BrightEdge", (0.71, 0.89, 0.96), 0.64, 0.17)
    exterior = rounded(w, d, 2.5)
    extrusion(plate + "/Foot", exterior - rounded(w - 4, d - 4, 1), 0, 1.6, edge)
    extrusion(
        plate + "/Sides",
        rounded(w - 1, d - 1, 2) - rounded(w - 3, d - 3, 1),
        1.6,
        h - 2,
        milk,
    )
    top = rounded(w - 0.5, d - 0.5, 2.5)
    for label, well in data["wells"].items():
        x = well["x"] - w / 2
        y = well["y"] - d / 2
        center = Point(x, y)
        r = well["diameter"] / 2
        hole = center.buffer(r, quad_segs=28)
        outer = center.buffer(r + 0.87, quad_segs=28)
        top = top - hole
        extrusion(plate + "/Wall" + label, outer - hole, well["z"], h - 0.45, milk)
        extrusion(plate + "/Rim" + label, outer - hole, h - 0.45, h, edge)
        extrusion(plate + "/Floor" + label, outer, well["z"] - 1, well["z"], milk)
    extrusion(plate + "/Deck", top, h - 2, h - 1, milk)
    # Fit test proxy for the perimeter skirt. The wells are visual only.
    for k in [-1, 1]:
        suffix = "P" if k > 0 else "M"
        block(plate, "Long" + suffix, 0, k * (d / 2 - 1), h / 2, w - 4, 2, h)
        block(plate, "Short" + suffix, k * (w / 2 - 1), 0, h / 2, 2, d - 4, h)


def groove():
    for path in [
        tray + "/Carrier",
        tray + "/CarrierStops",
        "/World/Device/StageRing",
        "/World/Device/ApertureTrim",
    ]:
        s.RemovePrim(path)
    for name in ["SlideTop", "SlideRail", "Spindle", "UpperY", "LowerX"]:
        parent = (
            "/World/XY/YRail/"
            if name in ("SlideTop", "SlideRail", "Spindle")
            else "/World/XY/"
        )
        q = G.Xformable(s.GetPrimAtPath(parent + name))
        if name.startswith("Slide"):
            q.AddTranslateOp().Set((0, 0.017, 0))
        else:
            a = q.GetPrim().GetAttribute("xformOp:translate")
            a.Set(a.Get() + Gf.Vec3d(0, 0.017, 0))
            if name != "Spindle":
                attr = s.GetPrimAtPath(
                    "/World/XY/Joints/" + name + "Turn"
                ).GetAttribute("physics:localPos0")
                attr.Set(attr.Get() + Gf.Vec3f(0, 0.017, 0))
    root = tray + "/Pocket"
    G.Xform.Define(s, root).AddTranslateOp().Set((0, -0.032, 0))
    dark = mat("Anodized", (0.016, 0.019, 0.024), 1, 0.42)
    ledge = mat("Seat", (0.039, 0.045, 0.054), 1, 0.34)
    outer = rounded(163, 117, 5)
    clear = rounded(129.16, 86.87, 2.2)
    for k in [-1, 1]:
        clear = clear.union(Point(64.58 * k, 0).buffer(8.5))
        clear = clear.union(Point(0, 43.435 * k).buffer(9.5))
        for j in [-1, 1]:
            clear = clear.union(Point(k * 62.38, j * 41.235).buffer(2.8))
    extrusion(root + "/Shelf", outer - rounded(119, 76.5, 2), 283.6, 286.6, ledge)
    extrusion(root + "/Recess", outer - clear, 286.6, 291.6, dark)
    for i in [-1, 1]:
        a = "A" if i > 0 else "B"
        block(root, "ShelfX" + a, 0, i * 48.375, 285.1, 160, 20.25, 3)
        block(root, "ShelfY" + a, i * 70, 0, 285.1, 21, 76.5, 3)
        for j in [-1, 1]:
            tag = a + ("P" if j > 0 else "M")
            block(root, "WallX" + tag, j * 35.75, i * 50.935, 289.1, 52.5, 15, 5)
            block(root, "WallY" + tag, i * 72.58, j * 24.5, 289.1, 16, 32, 5)
            block(root, "Corner" + tag, i * 73, j * 51, 289.1, 12, 12, 5)
        block(root, "NotchX" + a, 0, i * 55.7, 289.1, 19, 5.4, 5)
        block(root, "NotchY" + a, i * 77.1, 0, 289.1, 8, 17, 5)


for old in [True, False]:
    src = Usd.Stage.Open("../MI52-N-XY/MI52-N-XY.usdc")
    s = Usd.Stage.CreateNew(
        str(Path("original-test.usdc" if old else "MI52-N-6Well.usdc").resolve())
    )
    Sdf.CopySpec(src.GetRootLayer(), "/World", s.GetRootLayer(), "/World")
    s.SetDefaultPrim(s.GetPrimAtPath("/World"))
    G.SetStageMetersPerUnit(s, 1)
    G.SetStageUpAxis(s, "Z")
    if not old:
        groove()
    make_plate()
    for name, eye, aim, focal in [
        ("Fit", (0.316, -0.202, 0.628), (0, -0.032, 0.289), 37),
        ("Side", (0.44, -0.162, 0.395), (0, -0.032, 0.289), 36),
    ]:
        cam = G.Camera.Define(s, "/World/" + name)
        cam.AddTransformOp().Set(
            Gf.Matrix4d()
            .SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*aim), Gf.Vec3d(0, 0, 1))
            .GetInverse()
        )
        cam.CreateFocalLengthAttr(focal)
        cam.CreateClippingRangeAttr((0.003, 30))
    s.GetRootLayer().Save()
