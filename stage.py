from pxr import Usd, UsdGeom as G, UsdPhysics as P, UsdShade as S, UsdLux, Gf, Vt, Sdf
import numpy as np


def pose(x, item):
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, item.get("xyz", [0, 0, 0]))))
    x.AddRotateXYZOp().Set(
        Gf.Vec3f(*map(float, np.degrees(item.get("rpy", [0, 0, 0]))))
    )


def box(s, path, xyz, size, visible=True):
    b = G.Cube.Define(s, path)
    b.CreateSizeAttr(1)
    b.AddTranslateOp().Set(Gf.Vec3d(*map(float, xyz)))
    b.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
    b.CreateDisplayColorAttr([Gf.Vec3f(0.36, 0.39, 0.43)])
    P.CollisionAPI.Apply(b.GetPrim())
    if not visible:
        b.CreateVisibilityAttr("invisible")


def surface(s, path, m, uv, tex):
    g = G.Mesh.Define(s, path)
    g.CreatePointsAttr(
        Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(m.vertices, np.float32))
    )
    g.CreateFaceVertexCountsAttr(
        Vt.IntArray.FromNumpy(np.full(len(m.faces), 3, np.int32))
    )
    g.CreateFaceVertexIndicesAttr(
        Vt.IntArray.FromNumpy(m.faces.ravel().astype(np.int32))
    )
    g.CreateSubdivisionSchemeAttr("none")
    g.CreateDoubleSidedAttr(True)
    g.CreateNormalsAttr(
        Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(m.vertex_normals, np.float32))
    )
    g.SetNormalsInterpolation("vertex")
    g.CreateDisplayColorAttr([Gf.Vec3f(0.65, 0.68, 0.7)])
    if uv is not None:
        T = Sdf.ValueTypeNames
        st = G.PrimvarsAPI(g).CreatePrimvar("st", T.TexCoord2fArray, "faceVarying")
        st.Set(Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(uv, np.float32)))
        mat = S.Material.Define(s, path + "/Paint")

        def shader(n, kind):
            sh = S.Shader.Define(s, path + "/Paint/" + n)
            sh.CreateIdAttr(kind)
            return sh

        sh = shader("Surface", "UsdPreviewSurface")
        mat.CreateSurfaceOutput().ConnectToSource(sh.CreateOutput("surface", T.Token))
        reader = shader("Coords", "UsdPrimvarReader_float2")
        reader.CreateInput("varname", T.Token).Set("st")
        tx = shader("Photo", "UsdUVTexture")
        tx.CreateInput("file", T.Asset).Set(Sdf.AssetPath("./" + tex))
        tx.CreateInput("sourceColorSpace", T.Token).Set("sRGB")
        tx.CreateInput("st", T.Float2).ConnectToSource(
            reader.CreateOutput("result", T.Float2)
        )
        sh.CreateInput("diffuseColor", T.Color3f).ConnectToSource(
            tx.CreateOutput("rgb", T.Float3)
        )
        sh.CreateInput("roughness", T.Float).Set(0.62)
        S.MaterialBindingAPI.Apply(g.GetPrim()).Bind(mat)
    return g


def create(out, c, views):
    s = Usd.Stage.CreateNew(str(out / "lab.usda"))
    s.SetDefaultPrim(G.Xform.Define(s, "/World").GetPrim())
    G.SetStageUpAxis(s, "Z")
    G.SetStageMetersPerUnit(s, 1.0)
    scene = P.Scene.Define(s, "/World/Physics")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    UsdLux.DomeLight.Define(s, "/World/Light").CreateIntensityAttr(420)
    light = UsdLux.DistantLight.Define(s, "/World/Key")
    light.CreateIntensityAttr(850)
    light.CreateAngleAttr(28)
    light.AddRotateXYZOp().Set(Gf.Vec3f(20, -30, 0))
    box(s, "/World/Table", [0, 0, -c["table"][2] / 2], c["table"])
    w, h = c["resolution"]
    K = np.array(c["K"])
    for v in views:
        cam = G.Camera.Define(s, "/World/" + v["name"])
        a = 25 / K[0, 0]
        b = 25 / K[1, 1]
        cam.CreateFocalLengthAttr(25)
        cam.CreateHorizontalApertureAttr(float(w * a))
        cam.CreateVerticalApertureAttr(float(h * b))
        cam.CreateHorizontalApertureOffsetAttr(float((w / 2 - K[0, 2]) * a))
        cam.CreateVerticalApertureOffsetAttr(float((K[1, 2] - h / 2) * b))
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100))
        T = np.linalg.inv(v["T"]) @ np.diag([1, -1, -1, 1])
        cam.AddTransformOp().Set(Gf.Matrix4d(T.T.tolist()))
    return s


def instrument(s, o, m, uv, tex, out):
    path = "/World/" + o["id"]
    local = Usd.Stage.CreateNew(str(out / (o["id"] + ".usdc")))
    x = G.Xform.Define(local, "/Asset")
    local.SetDefaultPrim(x.GetPrim())
    G.SetStageUpAxis(local, "Z")
    G.SetStageMetersPerUnit(local, 1)
    g = surface(local, "/Asset/Visual", m, uv, tex)
    if o.get("boxes"):
        for i, b in enumerate(o["boxes"]):
            box(local, "/Asset/Collider" + str(i), b[:3], b[3:], False)
    else:
        P.CollisionAPI.Apply(g.GetPrim())
        P.MeshCollisionAPI.Apply(g.GetPrim()).CreateApproximationAttr("none")
    local.GetRootLayer().Save()
    ref = G.Xform.Define(s, path)
    ref.GetPrim().GetReferences().AddReference("./" + o["id"] + ".usdc")
    pose(ref, o)
