"""CT-G165R study model. Appearance only. Source coordinates in mm, exported in metres."""

import hashlib, json, math, shutil
from pathlib import Path
import numpy as np
import trimesh as tm
import manifold3d as md
from PIL import Image
from pxr import Usd, UsdGeom as G, UsdShade as S, Sdf, Gf, Vt, UsdLux
from review import write, load

M = md.Manifold
shell = "C5C9C9"
trim = "455768"
dark = "212D39"
rubber = "1E282C"
metal = "A0ADB7"


def matches(root):
    ids = {1: "c405650c11e80760", 27: "6db513bed2a5d215", 28: "fcb8d733ddadc96d"}
    for i, prefix in ids.items():
        p = root / "raw" / f"view{i:03}.png"
        if not p.exists() or not hashlib.sha256(p.read_bytes()).hexdigest().startswith(
            prefix
        ):
            return False
    return True


def publish(root, scene, fields):
    from verify import check

    out = scene / "display"
    parts = create(root, out, fields)
    write(out / "offline.json", check(out))
    (scene / "说明.txt").write_text(
        "请打开 display/lab.usda 或 display/model.glb 查看照片拟合版。fit.json 记录实际取样和对齐误差。"
        "主体轮廓按 CT-G165R 照片和说明书近似拟合，贴图取自实拍。底板、脚垫、转子内孔、通风槽和铰链等包含推断。"
        "展示版无碰撞、运动或精度认证。根目录 lab.usda 是原始扫描检查版，误差报告仅对应扫描版。"
        "贴图文件包含原始画面，请注意背景隐私。",
        encoding="utf8",
    )
    return parts


def box(size, center, bevel=0):
    if bevel:
        h = np.asarray(size) / 2 - bevel
        sphere = M.sphere(bevel, 12)
        return M.batch_hull(
            [
                sphere.translate(h * np.array([a, b, c]))
                for a in [-1, 1]
                for b in [-1, 1]
                for c in [-1, 1]
            ]
        ).translate(center)
    return M.cube(size, True).translate(center)


def cyl(r, h, x, y, z, n=80):
    return M.cylinder(h, r, quality=n).translate((x, y, z))


def ring(x, y, z, r, inner, h):
    return cyl(r, h, x, y, z, 120) - cyl(inner, h + 2, x, y, z - 1, 120)


def rev(profile, x, y, z):
    return M.revolve(md.CrossSection([profile]), 144).translate((x, y, z))


def cut(m, tools):
    return M.batch_boolean([m] + tools, md.OpType.Subtract)


def combine(parts):
    return M.batch_boolean(parts, md.OpType.Add)


def prism(profile, w):
    return (
        md.CrossSection([profile])
        .extrude(w)
        .transform([[0, 0, 1, -w / 2], [1, 0, 0, 0], [0, 1, 0, 0]])
    )


def side_slot(y, z):
    profile = md.CrossSection.square((25, 1.9), True).offset(2.8, quality=20)
    return profile.extrude(326).transform([[0, 0, 1, -163], [1, 0, 0, y], [0, 1, 0, z]])


def basis(at, up):
    v = np.array(up, float)
    v /= np.linalg.norm(v)
    u = np.array([1.0, 0, 0])
    n = np.cross(u, v)
    return np.column_stack((u, v, n, at))


def rgb(code):
    return np.array(list(bytes.fromhex(code))) / 255.0


def linear(c):
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def create(root, out, fields, *, satin=False, public_asset=False):
    from detail_fit import fit

    out.mkdir(exist_ok=True, parents=True)
    fitdata = fit(root)
    write(out / "fit.json", fitdata)
    usd = Usd.Stage.CreateNew(str(out / "lab.usda"))
    G.SetStageUpAxis(usd, "Z")
    G.SetStageMetersPerUnit(usd, 1.0)
    usd.SetDefaultPrim(G.Xform.Define(usd, "/World").GetPrim())
    UsdLux.DomeLight.Define(usd, "/World/Ambient").CreateIntensityAttr(600)
    key = UsdLux.DistantLight.Define(usd, "/World/Key")
    key.CreateIntensityAttr(700)
    key.AddRotateXYZOp().Set(Gf.Vec3f(35, -30, 0))
    gl = tm.Scene()
    checks = {}

    def add(name, body, col, rough=0.45, metallic=0.0, tex=None):
        assert body.status() == md.Error.NoError and body.volume() > 0, name
        raw = body.to_mesh64()
        pts = np.asarray(raw.vert_properties)[:, :3] / 1000
        tri = np.asarray(raw.tri_verts, dtype=np.int32)
        topo = tm.Trimesh(pts, tri, process=False)
        if not topo.is_watertight or not topo.is_winding_consistent:
            raise ValueError(name + " topology")
        checks[name] = dict(
            closed=True, faces=len(tri), components=int(topo.body_count)
        )
        shaded = body.calculate_normals(38).to_mesh64()
        data = np.asarray(shaded.vert_properties)
        normals = data[:, 3:6].copy()
        f = np.asarray(shaded.tri_verts, dtype=np.int32)
        vertices = data[:, :3] * 0.001
        mesh = tm.Trimesh(vertices, f, vertex_normals=normals, process=False)
        path = "/World/" + name
        G.Xform.Define(usd, path)
        geo = G.Mesh.Define(usd, path + "/Visual")
        geo.CreatePointsAttr(
            Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(pts, np.float32))
        )
        geo.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(tri.ravel()))
        geo.CreateFaceVertexCountsAttr(
            Vt.IntArray.FromNumpy(np.full(len(tri), 3, np.int32))
        )
        geo.CreateSubdivisionSchemeAttr("none")
        assert np.allclose(pts[tri], vertices[f]), name
        geo.CreateNormalsAttr(
            Vt.Vec3fArray.FromNumpy(
                np.ascontiguousarray(normals[f.ravel()], np.float32)
            )
        )
        geo.SetNormalsInterpolation("faceVarying")
        C = linear(rgb(col))
        geo.CreateDisplayColorAttr([Gf.Vec3f(*C.tolist())])
        mat = S.Material.Define(usd, path + "/Material")
        sh = S.Shader.Define(usd, path + "/Material/PBR")
        T = Sdf.ValueTypeNames
        sh.CreateIdAttr("UsdPreviewSurface")
        mat.CreateSurfaceOutput().ConnectToSource(sh.CreateOutput("surface", T.Token))
        sh.CreateInput("roughness", T.Float).Set(rough)
        sh.CreateInput("metallic", T.Float).Set(metallic)
        base = sh.CreateInput("diffuseColor", T.Color3f)
        base.Set(Gf.Vec3f(*C.tolist()))
        texim = None
        uv = None
        if tex:
            source, frame, w, h, corners = tex
            import cv2

            src = root / "raw" / source
            target = name + ".png"
            texim = Image.open(src).convert("RGB")
            xy = ((data[:, :3] - frame[:, 3]) @ frame[:, :2]) / [w, h] + 0.5
            H = cv2.getPerspectiveTransform(
                np.float32([[0, 1], [1, 1], [1, 0], [0, 0]]), np.float32(corners)
            )
            xy = cv2.perspectiveTransform(xy[:, None, :].astype("float64"), H)[:, 0, :]
            if name == "Rotor":
                # Use the dedicated face-on macro, independent of the global view atlas.
                xy = cv2.perspectiveTransform(
                    (data[:, None, :2] - [0, cy]).astype("float64"),
                    np.array(fitdata["face_to_photo"]),
                )[:, 0, :]
                # Keep cylindrical sides, rear faces and inside walls dark.
                # A triangle on an inner wall must never sample the face image.
                # Use split UV vertices for GLB, face-varying UVs for USD.
                faces3 = data[f, :3]
                n = np.cross(faces3[:, 1] - faces3[:, 0], faces3[:, 2] - faces3[:, 0])
                exposed = (n[:, 2] > 0.65 * np.linalg.norm(n, axis=1)) & (
                    faces3[:, :, 2].min(1) > crown - 22
                )
                xy = xy[f].copy()
                xy[~exposed] = [445.0, 231.0]
                xy = xy.reshape(-1, 2)
                ids = f.ravel()
                f = np.arange(len(ids)).reshape(-1, 3)
                mesh = tm.Trimesh(
                    vertices[ids], f, vertex_normals=normals[ids], process=False
                )
            if public_asset:
                # Bake only texels referenced by this part, with a filter margin.
                mask = np.zeros((texim.height, texim.width), np.uint8)
                if name != "DataPlate":
                    for tri_uv in np.rint(xy[f]).astype(np.int32):
                        cv2.fillConvexPoly(mask, tri_uv, 255)
                keep = cv2.dilate(mask, np.ones((9, 9), np.uint8))
                texim = Image.fromarray(np.where(keep[:, :, None], np.asarray(texim), 155))
                texim.save(out / target)
            else:
                shutil.copyfile(src, out / target)
            uv = xy / texim.size
            uv[:, 1] = 1 - uv[:, 1]
            st = G.PrimvarsAPI(geo).CreatePrimvar(
                "st", T.TexCoord2fArray, "faceVarying"
            )
            st.Set(
                Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(uv[f.ravel()], np.float32))
            )
            reader = S.Shader.Define(usd, path + "/Material/UV")
            reader.CreateIdAttr("UsdPrimvarReader_float2")
            reader.CreateInput("varname", T.Token).Set("st")
            tx = S.Shader.Define(usd, path + "/Material/Photo")
            tx.CreateIdAttr("UsdUVTexture")
            tx.CreateInput("file", T.Asset).Set(Sdf.AssetPath("./" + target))
            tx.CreateInput("sourceColorSpace", T.Token).Set("sRGB")
            tx.CreateInput("st", T.Float2).ConnectToSource(
                reader.CreateOutput("result", T.Float2)
            )
            base.ConnectToSource(tx.CreateOutput("rgb", T.Float3))
        S.MaterialBindingAPI.Apply(geo.GetPrim()).Bind(mat)
        pbr = tm.visual.material.PBRMaterial(
            name=name,
            baseColorFactor=np.r_[C, 1.0],
            baseColorTexture=texim,
            roughnessFactor=rough,
            metallicFactor=metallic,
        )
        mesh.visual = tm.visual.TextureVisuals(uv=uv, material=pbr)
        mesh.apply_transform(tm.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))
        gl.add_geometry(mesh, geom_name=name, node_name=name)

    def decal(name, src, frame, w, h, corners):
        add(
            name,
            box([w, h, 0.32], [0, 0, 0]).transform(frame),
            "FFFFFF",
            0.52,
            tex=(src, frame, w, h, corners),
        )

    # Profile traced in the scan frame. The top recess is blind, never cut through the bottom.
    cy = fitdata["axis_y_mm"]
    body = prism(
        [
            (-330, 47),
            (232, 47),
            (232, 240),
            (-280, 240),
            (-363, 141),
            (-337, 74),
            (-330, 72),
        ],
        310,
    )
    if satin:
        # Roll the silhouette edges before cutting vents. The original scan stays intact.
        section=md.CrossSection([[(-330,47),(232,47),(232,240),(-285.4,240),
                                  (-366.8,143),(-337,74),(-330,72)]])
        inner=section.offset(-2.2,quality=24).extrude(305.6)
        body=inner.minkowski_sum(M.sphere(2.2,24)).transform([[0,0,1,-152.8],[1,0,0,0],[0,1,0,0]])
    slots = [side_slot(y, z) for y in [88, 140, 192] for z in range(74, 232, 12)]
    slots += [
        side_slot(y, z)
        for y in [36, -234]
        for z in range(82, 219, 12)
        if not (y < 0 and 141 < z < 163)
    ]
    # Shallow dark vent recesses; the central enclosure is sealed.
    slots = [slot - box([292, 800, 500], [0, 0, 180]) for slot in slots]
    back_slots = [
        side_slot(0, z).rotate((0, 0, 90)).translate((x, 230, 0))
        for x in range(-126, 127, 42)
        for z in range(65, 230, 12)
    ]
    back_mask = box([300, 16, 200], [0, 232, 145])
    rear_cuts = combine(back_slots) ^ back_mask
    add("RearSlots", rear_cuts ^ box([300, 1, 200], [0, 230, 145]), dark)
    add("Housing", cut(body, [cyl(105, 190, 0, cy, 86, 144), rear_cuts] + slots), "D2D6D5" if satin else shell,.56)
    if satin:
        # Narrow side break lines, recessed hardware and a continuous lower sill.
        joints=[]
        for side_sign in [-1,1]:
            joints.append(box([.34,.72,181],[side_sign*154.96,-272,143],.12))
            joints.append(box([.34,.62,184],[side_sign*154.96,86,143],.12))
        add("PanelJoints",combine(joints),"929C9E",.65)
        add("Sill",box([308,3,21],[0,-330,59],1.1),"BCC3C3",.54)
        add("DeckScrewRims",combine([ring(x,y,240,4.7,3.98,.56) for x in [-130,130] for y in [-213,-9]]),"828D8E",.44,.2)
        add("DeckScrewMarks",combine([box([4,.82,.17],[x,y,241.39]) for x in [-130,130] for y in [-213,-9]]),"4C555A")
        add("LatchBezels",combine([rev([(7,241),(9,241),(8.6,242.7),(7,243)],x,-226,0) for x in [-107,107]]),"475458",.28,.44)
        add("LatchInserts",combine([ring(x,-226,240.9,5.9,3.7,.93) for x in [-107,107]]),"838B90",.28,.49)
        add("LowerLip",box([303,1.3,1.25],[0,-328.2,46.5],.44),"283740")
    # Dark inset floors do not protrude over the side panels.
    inserts = []
    for sign in (-1, 1):
        plate = box([1.0, 590, 250], [sign * 153.35, -50, 158])
        inserts.append(combine(slots) ^ plate)
    add("VentInsets", combine(inserts), "202B34")
    add("BottomPlate", box([307, 557, 29], [0, -49.5, 32.5], 3), trim)
    add("Underside", box([287, 529, 5], [0, -49.5, 16], 2), "424F59")
    feet = []
    screws = []
    for x in [-119, 119]:
        for y in [-284, 184]:
            feet.append(cyl(17, 14, x, y, 0))
            screws.append(cyl(5, 1.8, x, y, -0.01, 32))
    add("Feet", combine(feet), rubber)
    add("FootFasteners", combine(screws), metal, 0.24, 0.7)
    add("RearCover", box([309, 142, 40], [0, 161, 260], 3), shell)
    add("RearSeam", box([308, 142, 1.8], [0, 161, 240], 0.65), "87929B")
    front = basis([0, -320.7, 198.0], [0, 83, 99])
    if satin:
        add("ScreenCollar",box([309.8,142,9.5],[0,0,-3],3.1).transform(front),"BAC2C3",.58)
    add("ScreenTrim", box([314, 145, 4], [0, 0, 1.5], 1.7).transform(front), "CDD2D2" if satin else "C6CACA")
    add("Glass", box([292, 116, 2], [0, 0, 4], 0.9).transform(front), "111E30", 0.35)

    def shift(frame, a, b, d):
        t = frame.copy()
        t[:, 3] += t[:, :3] @ np.array([a, b, d])
        return t

    decal(
        "Screen",
        "view028.png",
        shift(front, 0, 1, 5.24),
        153,
        80,
        [(267, 214), (603, 177), (602, 351), (289, 389)],
    )
    decal(
        "PanelCaption",
        "view028.png",
        shift(front, 0, 48, 5.23),
        156,
        10,
        [(260, 185), (609, 144), (609, 171), (264, 210)],
    )
    decal(
        "Brand",
        "view027.png",
        shift(front, 0, -47, 5.23),
        68,
        12,
        [(350, 378), (475, 353), (480, 384), (355, 407)],
    )
    fascia = basis([0,-351.9,108.5],[0,-29.8,69]) if satin else basis([0, -350, 107.5], [0, -26, 67])
    decal(
        "FrontMark",
        "view019.png",
        shift(fascia, 0, 0, 0.35),
        305 if satin else 297,
        74 if satin else 68,
        [(345, 185), (620, 186), (574, 246), (312, 269)],
    )
    side = np.array(
        [[0.0, 0.0, 1.0, 155.21], [1.0, 0.0, 0.0, -114], [0.0, 1.0, 0.0, 190]]
    )
    decal(
        "DataPlate",
        "view013.png",
        side,
        121,
        34,
        [(181, 419), (346, 283), (346, 314), (187, 459)],
    )
    # Ring, chamber and visual rotor are separate solids.
    add(
        "Well",
        rev(
            [
                (0, 0),
                (104.95, 0),
                (104.95, 144),
                (96, 144),
                (96, 30),
                (91, 22),
                (0, 22),
            ],
            0,
            cy,
            86,
        ),
        "818A8D",
        0.33,
        0.36,
    )
    add(
        "Seal",
        rev(
            [
                (96, 227),
                (104, 227),
                (104, 239),
                (110, 240),
                (111, 244),
                (109, 249),
                (106, 251),
                (98, 251),
                (94, 248),
                (94, 236),
            ],
            0,
            cy,
            0,
        ),
        rubber,
    )
    if satin:
        add("SealLip",rev([(97,250),(106,250),(106,251),(105.5,251.7),(104,252),(100,252),(99,251.7),(98,251)],0,cy,0),"333D3E",.58)
        add("GasketLine",ring(0,cy,251.9,101,100.1,.18),"141D20",.64)
    else:
        add("SealLip", ring(0, cy, 250.5, 106, 101, 1), "404B4D", 0.44)
    add("ChamberFloor", cyl(94, 4, 0, cy, 108, 120), "141B24", 0.33, 0.15)

    def spec(name, default):
        return fields.get(name, {}).get("value", default)

    R = spec("rotor_outer_diameter", 120) / 2
    count = int(spec("rotor_hole_count", 12))
    hub = spec("hub_outer_diameter", 31.5) / 2
    depth = spec("hole_effective_axial_depth", 50)
    angle = 90 - spec("hole_axis_angle_to_horizontal", 60)
    assert (
        54 <= R <= 67
        and count == 12
        and 10 < hub < 21
        and 38 < depth < 60
        and 15 <= angle <= 40
    )
    crown = fitdata["rim_z_mm"]
    pitch = fitdata["pitch_mm"]
    mouth = fitdata["mouth_mm"]
    # Visual recesses. Source photos do not constrain the bottom of a bore.
    rotor = rev(
        [
            (0, 112),
            (R - 10, 112),
            (R - 9, 133),
            (R - 2, crown - 20),
            (R, crown - 5),
            (R - 0.4, crown - 2),
            (R - 2, crown),
            (R - 5, crown),
            (R - 7, crown - 1.3),
            (R - 9, crown - 3.6),
            (R - 11, crown - 6),
            (pitch, crown - 10),
            (hub + 10, crown - 16),
            (hub + 5, crown - 19),
            (hub, crown - 20),
            (0, crown - 20),
        ],
        0,
        cy,
        0,
    )
    cuts = []
    for i in range(count):
        az = i * 360 / count
        hole = (
            cyl(mouth, depth + 22, 0, 0, -depth, 56)
            .rotate((0, -angle, 0))
            .translate((pitch, 0, crown - 10))
            .rotate((0, 0, az))
            .translate((0, cy, 0))
        )
        cuts.append(hole)
    # Preserve an outer wall where the inferred axes would run outside the observed shell.
    core = cyl(R - 8, 150, 0, cy, 95, 144)
    rotor = rotor - (combine(cuts) ^ core)
    uvframe = basis([0, cy, crown], [0, 1, 0])
    add(
        "Rotor",
        rotor,
        "FFFFFF",
        0.34,
        0.03,
        tex=(
            "view036.png",
            uvframe,
            120,
            120,
            [(230, 98), (499, 98), (499, 366), (230, 366)],
        ),
    )
    add(
        "RotorRim",
        rev(
            [
                (R - 4, crown - 0.4),
                (R - 3, crown - 0.4),
                (R - 3, crown + 0.45),
                (R - 4, crown + 0.45),
            ],
            0,
            cy,
            0,
        ),
        "4A555B",
        0.22,
        0.67,
    )
    add(
        "CentralHub",
        rev(
            [
                (5, crown - 21),
                (hub + 2, crown - 21),
                (hub + 2, crown - 16),
                (hub, crown - 14),
                (hub, crown - 2),
                (hub - 1, crown),
                (5, crown),
            ],
            0,
            cy,
            0,
        ),
        "272F33",
        0.28,
        0.33,
    )
    add(
        "HubTop",
        ring(0, cy, crown, hub - 0.9, 5.5, 0.22),
        "FFFFFF",
        tex=(
            "view029.png",
            uvframe,
            2 * hub,
            2 * hub,
            [(360, 226), (434, 226), (434, 295), (360, 295)],
        ),
    )
    add("HubTrim", ring(0, cy, crown - 3.2, 5.5, 3.7, 3.2), "B5B4AC", 0.28, 0.64)
    add("HubBolt", cyl(3.8, 2.5, 0, cy, crown - 4.6, 6), "95958B", 0.34, 0.35)
    add("ChamberCollar", ring(0, cy, 112, 79, 73, 16), "797F7C", 0.28, 0.58)
    # World-frame slope measured on the open lid.
    lid = basis([0, fitdata["hinge_y_mm"], 250], [0, fitdata["lid_slope"], 1])

    def onlid(part):
        return part.transform(lid)

    top = box([305, 336, 32], [0, 168, -14], 4)
    top -= cyl(11, 50, 0, 174, -38)
    add("Lid", onlid(top), shell)
    liner = box([292, 320, 4], [0, 168, 2], 1.8) - cyl(11.1, 14, 0, 174, -5)
    add("LidLiner", onlid(liner), "D2D7D9")
    add(
        "UpperSeal",
        onlid(
            rev(
                [
                    (11, 3),
                    (110, 3),
                    (109, 7),
                    (99, 11),
                    (98, 16),
                    (95, 18),
                    (91, 18),
                    (88, 13),
                    (88, 8),
                    (11, 8),
                ],
                0,
                174,
                0,
            )
        ),
        "BEC1C1",
    )
    add("SightGlassRim", onlid(ring(0, 174, 8, 17, 11, 2)), metal, 0.2, 0.63)

    add(
        "LidFasteners",
        onlid(
            combine(
                [
                    cyl(3.9, 2, x, y, 7.9, 36)
                    for x, y in [(0, 104), (0, 244), (-69, 174), (69, 174)]
                ]
            )
        ),
        metal,
        0.24,
        0.63,
    )
    add(
        "LockPins",
        onlid(
            combine(
                [
                    rev(
                        [
                            (0, 4),
                            (11, 4),
                            (11, 7),
                            (8, 7),
                            (8, 26),
                            (9, 26),
                            (9, 32),
                            (7, 34),
                            (0, 34),
                        ],
                        x,
                        298,
                        0,
                    )
                    for x in [-107, 107]
                ]
            )
        ),
        "889099",
        0.23,
        0.76,
    )
    add(
        "Hinges",
        combine(
            [
                cyl(9, 36, 0, 0, 0)
                .rotate((0, 90, 0))
                .translate((x, fitdata["hinge_y_mm"], 249))
                for x in [-129, 93]
            ]
        ),
        metal,
        0.25,
        0.7,
    )
    add(
        "LatchSeats",
        combine([ring(x, -226, 240, 11, 6, 2) for x in [-107, 107]]),
        rubber,
    )
    add(
        "LatchCenters",
        combine([cyl(6, 1, x, -226, 240) for x in [-107, 107]]),
        "0E141C",
    )
    fast = [cyl(4, 1.35, x, y, 240, 32) for x in [-130, 130] for y in [-213, -9]]
    add("DeckFasteners", combine(fast), metal, 0.24, 0.62)
    decal(
        "Caution",
        "view037.png",
        basis([116, 2 if satin else -8, 240.25], [0, 1, 0]),
        64 if satin else 67,
        40 if satin else 42,
        [(510, 46), (634, 83), (619, 174), (483, 130)],
    )
    add("StrutBase", box([21, 42, 4], [-128, -7, 241], 1.9), rubber)
    foot = np.array([-128.0, -9.0, 244.0])
    link = lid @ np.array([-128, 88, 9, 1])

    def stem(r, a, b):
        vec = b - a
        z = vec / np.linalg.norm(vec)
        x = np.array([1.0, 0, 0])
        return M.cylinder(np.linalg.norm(vec), r, quality=40).transform(
            np.column_stack((x, np.cross(z, x), z, a))
        )

    add("LiftSupport", stem(6.8, foot, foot + 0.60 * (link - foot)), dark)
    add(
        "LiftLabel",
        stem(6.95, foot + 0.12 * (link - foot), foot + 0.44 * (link - foot)),
        "D2D0C7",
    )
    add("LiftRod", stem(3.3, foot + 0.58 * (link - foot), link), metal, 0.24, 0.75)
    add("LiftEye", M.sphere(8, 28).translate(link), metal, 0.29, 0.7)
    add("BackRidge", box([295, 2, 1.1], [0, 92, 280], 0.35), "BAC1C4")
    add(
        "PowerSocket",
        cyl(11, 3, 0, 0, 0).rotate((0, 90, 0)).translate((155, -22, 72)),
        rubber,
    )
    add("LidLowerRail", box([277, 14, 6], [0, 50, 243], 1.6), metal)
    add(
        "SocketCollar",
        ring(0, 0, 0, 13, 9, 4).rotate((0, 90, 0)).translate((155, -22, 72)),
        dark,
    )
    add("Switch", box([3, 22, 14], [155, -173, 77], 1.4), dark)
    add("Rocker", box([3, 12, 10], [157, -173, 77], 1.2), "20716D")
    add("DeckSeam", box([309, 0.85, 0.45], [0, -249, 240.08]), "888E91")
    studs = []
    for side in [-1, 1]:
        for y, z in [
            (-268, 112),
            (-268, 206),
            (-218, 32),
            (0, 32),
            (191, 32),
            (36, 226),
        ]:
            studs.append(
                cyl(3.65, 1.9, 0, 0, 0, 32)
                .rotate((0, 90 * side, 0))
                .translate((side * (152.9 if z == 32 else 154.6), y, z))
            )
    add("PanelFasteners", combine(studs), metal, 0.36, 0.55)
    add("LowerSeam", box([305, 555, 1.4], [0, -49, 47], 0.6), "4B5967")
    usd.GetRootLayer().Save()
    gl.export(str(out / "model.glb"))
    write(out / "job.json", dict(cameras=[], robot=None))
    write(
        out / "report.json",
        dict(
            visual_only=True,
            satin_finish=satin,
            independent_validation=False,
            source="CT-G165R scan-guided surface fit with local macro UVs, not measured CAD",
            inferred=[
                "bottom plate",
                "feet",
                "side recesses",
                "lid angle from scan fit",
                "hole size and internal shape",
                "panel transitions",
            ],
            screen="view028",
            rotor_positions=count,
            parts=checks,
            assets_resolved=True,
        ),
    )
    print(
        len(checks), "closed groups", sum(v["faces"] for v in checks.values()), "faces"
    )
    return checks
