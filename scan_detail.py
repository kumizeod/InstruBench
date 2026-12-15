"""Create a separate close-up-enhanced presentation without modifying the measured scene."""

from pathlib import Path
import shutil
import numpy as np
import trimesh as tm
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from pxr import Usd, UsdGeom as G
from PIL import Image
from review import load, write
import stage
from verify import check
from ct_display import matches


def surface(scan, axis):
    s = Usd.Stage.Open(str(scan / "lab.usda"))
    g = G.Mesh.Get(s, "/World/Instrument/Visual")
    A = np.asarray(g.ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
    pos = np.asarray(g.GetPointsAttr().Get()) @ A[:3, :3].T + A[:3, 3]
    faces = np.asarray(g.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
    uv = np.asarray(G.PrimvarsAPI(g).GetPrimvar("st").ComputeFlattened()).reshape(
        -1, 3, 2
    )
    # Retain the observed case, deck, vents and front. Replace only isolated fitted regions.
    centers = pos[faces].mean(1)
    radius = np.linalg.norm(centers[:, :2] - [0, axis * 0.001], axis=1)
    use = (centers[:, 2] > 0.031) & ~((radius < 0.096) & (centers[:, 2] < 0.242))
    x, y, z = centers.T
    use &= (z < 0.288) & ~((z > 0.249) & (y < 0.087) & (y > -0.042) & (radius > 0.115))
    # Thin side fringing outside the robust observed housing width.
    use &= abs(x + 0.002) < 0.169
    f = faces[use]
    uv = uv[use]
    adj = coo_matrix(
        (np.ones(f.size), (f.ravel(), np.roll(f, 1, axis=1).ravel())),
        shape=(len(pos),) * 2,
    )
    _, label = connected_components(adj, directed=False)
    keep = np.bincount(label)[label[f[:, 0]]] >= 250
    f = f[keep]
    uv = uv[keep]
    idx, new = np.unique(f.ravel(), return_inverse=True)
    m = tm.Trimesh(pos[idx], new.reshape(-1, 3), process=False)
    # Smooth only sub-voxel ripples, keep the source UV for every retained triangle.
    e = m.edges_unique
    L = coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(len(idx),) * 2).tocsr()
    L = L + L.T
    count = L.sum(axis=1).A
    orig = m.vertices.copy()
    p = orig.copy()
    for _ in range(5):
        p += 0.46 * ((L @ p) / np.maximum(count, 1) - p)
        diff = p - orig
        p = orig + diff * np.minimum(
            1, 0.0025 / np.maximum(1e-9, np.linalg.norm(diff, axis=1, keepdims=True))
        )
    f = m.faces
    # Fit the planar glass region in the scanner frame before adding the macro panel.
    along = (p[:, 1] + 0.322) * 0.643 + (p[:, 2] - 0.191) * 0.766
    d = -(p[:, 1] + 0.322) * 0.766 + (p[:, 2] - 0.191) * 0.643
    select = (np.abs(p[:, 0]) < 0.157) & (abs(along - 0.007) < 0.073) & (abs(d) < 0.025)
    p[select] -= np.maximum(0, d[select, None] - 0.002) * [0, -0.766, 0.643]

    m.vertices = p
    return m, uv.reshape(-1, 2)


def build_candidate(root, scene, *, satin=False):
    if not matches(root):
        raise ValueError("Source photographs do not match the annotated capture")
    scan = scene / "display"
    fit = scene / "photo_fit"
    out = scene / "detail"
    from ct_display import create

    create(root, fit, load(scene / "registration.json")["manual_fields"], satin=satin)
    write(fit / "offline.json", check(fit))
    if satin:
        (scene / "版本说明.txt").write_text(
            "photo_fit/lab.usda 和 photo_fit/model.glb 为外壳精修展示版。屏幕、铭牌、警示贴和转子使用实拍贴图。外壳为拟合曲面，底面、孔深和内腔含估算。display 保留扫描展示。根目录检查结果仅对应原始扫描。",
            encoding="utf8",
        )
        return fit
    out.mkdir(exist_ok=False)
    info = load(fit / "fit.json")
    m, uv = surface(scan, info["axis_y_mm"])
    keep = {
        "Well",
        "Seal",
        "ChamberFloor",
        "Rotor",
        "RotorRim",
        "CentralHub",
        "HubTop",
        "HubTrim",
        "HubBolt",
        "ChamberCollar",
        "BottomPlate",
        "Underside",
        "Feet",
        "FootFasteners",
        "Lid",
        "LidLiner",
        "UpperSeal",
        "SightGlassRim",
        "LidFasteners",
        "ScreenTrim",
        "Glass",
        "Screen",
        "PanelCaption",
        "Brand",
        "LockPins",
        "Hinges",
        "LiftRod",
        "LiftSupport",
        "LiftLabel",
        "LiftEye",
        "StrutBase",
        "LidLowerRail",
    }
    report = load(fit / "report.json")
    for fn in [
        "lab.usda",
        "job.json",
        "fit.json",
        "Rotor.png",
        "HubTop.png",
        "Screen.png",
        "PanelCaption.png",
        "Brand.png",
    ]:
        shutil.copyfile(fit / fn, out / fn)
    s = Usd.Stage.Open(str(out / "lab.usda"))
    for name in report["parts"]:
        if name not in keep:
            s.RemovePrim("/World/" + name)
    gl = tm.load_scene(str(fit / "model.glb"))
    for n in list(gl.geometry):
        if n not in keep:
            gl.delete_geometry(n)
    if not keep.issubset(gl.geometry):
        raise ValueError("Incomplete component set")
    for label in ["ScanShell", "EstimatedLiner"]:
        if label == "ScanShell":
            shutil.copyfile(scan / "Instrument.jpg", out / "ScanShell.jpg")
            G.Xform.Define(s, "/World/ScanShell")
            stage.surface(s, "/World/ScanShell/Visual", m, uv, "ScanShell.jpg")
            pts = m.faces.ravel()
            obj = tm.Trimesh(
                m.vertices[pts],
                np.arange(len(pts)).reshape(-1, 3),
                vertex_normals=m.vertex_normals[pts],
                process=False,
            )
            obj.visual = tm.visual.TextureVisuals(
                uv=uv,
                material=tm.visual.material.PBRMaterial(
                    baseColorTexture=Image.open(out / "ScanShell.jpg").convert("RGB"),
                    metallicFactor=0,
                    roughnessFactor=0.74,
                ),
            )
        else:
            # Reference the removable backing if the capture has it.
            raw = Usd.Stage.Open(str(scan / "lab.usda"))
            g = G.Mesh.Get(raw, "/World/EstimatedLiner/Visual")
            if not g:
                continue
            obj = tm.Trimesh(
                np.asarray(g.GetPointsAttr().Get()),
                np.asarray(g.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3),
                process=False,
            )
            G.Xform.Define(s, "/World/EstimatedLiner")
            geo = stage.surface(s, "/World/EstimatedLiner/Visual", obj, None, "")
            geo.GetDisplayColorAttr().Set([(0.32, 0.34, 0.35)])
            obj.visual = tm.visual.TextureVisuals(
                material=tm.visual.material.PBRMaterial(
                    baseColorFactor=[0.32, 0.34, 0.35, 1.0],
                    metallicFactor=0.0,
                    roughnessFactor=0.85,
                )
            )
        obj.apply_transform(tm.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))
        gl.add_geometry(obj, geom_name=label, node_name=label)
    s.GetRootLayer().Save()
    gl.export(str(out / "model.glb"))
    write(out / "offline.json", check(out))
    write(
        out / "report.json",
        dict(
            visual_only=True,
            parts=list(gl.geometry),
            source="Registered exterior, fitted lid and macro-fitted rotor, inferred cavity and underside",
            observed_shell_faces=len(m.faces),
            independent_validation=False,
            limitations="Scan exterior remains open and may contain noise. Presentation only. No derived geometry used as measurement.",
        ),
    )
    (scene / "版本说明.txt").write_text(
        "detail 为保留实拍机身的特写融合版，photo_fit 为规则曲面对照版。两者都可以打开 lab.usda 或 model.glb。display 为本次调整前的扫描展示，根目录为留出检查。检查指标不能用于新版本验收。转子编号来自 view036，中心表面来自 view029，孔位参照 view029、032、036。底板、孔深与内腔未独立测量。贴图可能含现场背景。",
        encoding="utf8",
    )
    return out
