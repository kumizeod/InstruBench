from geometry import *
from refine import refine
import stage, argparse, re, rgbd
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
from pxr import UsdUtils, Usd, UsdPhysics


def align(o, views, K):
    by = {v["name"]: v for v in views}
    obs = o.get("points", [])
    if not obs:
        return {}

    def error(p, hold):
        rot = Rotation.from_euler("xyz", p[3:]).as_matrix()
        return np.array(
            [
                project((rot @ a["local"] + p[:3])[None], by[a["view"]], K)[0][0]
                - a["pixel"]
                for a in obs
                if bool(a.get("holdout")) == hold
            ]
        )

    initial = np.r_[o.get("xyz", [0] * 3), o.get("rpy", [0] * 3)]
    if len(error(initial, False)) < 6:
        raise ValueError("Need at least six 3D to pixel pairs")
    result = least_squares(
        lambda p: error(p, False).ravel(), initial, loss="soft_l1", f_scale=2
    )
    if np.linalg.matrix_rank(result.jac) < 6:
        raise ValueError("Pose not observable")
    o.update(xyz=result.x[:3].tolist(), rpy=result.x[3:].tolist())
    return {
        key: float(np.sqrt(np.mean(np.sum(e**2, axis=1))))
        for key, e in [
            ("fit_px", error(result.x, False)),
            ("check_px", error(result.x, True)),
        ]
        if len(e)
    }


def assets(root, o, out):
    src = (root / o["asset"]).resolve()
    if not src.is_file():
        raise FileNotFoundError(src)
    if src.suffix.lower() == ".urdf":
        import xml.etree.ElementTree as ET

        xml = ET.parse(src)
        dest = out / "robot"
        dest.mkdir(exist_ok=True)
        for i, el in enumerate(xml.iter()):
            if el.tag not in ("mesh", "texture") or not el.get("filename"):
                continue
            file = el.get("filename")
            if file.startswith("package://"):
                pkg, rel = file[10:].split("/", 1)
                source = root / o["packages"][pkg] / rel
            else:
                source = src.parent / file
            if source.suffix.lower() not in (
                ".stl",
                ".obj",
                ".dae",
                ".png",
                ".jpg",
                ".jpeg",
            ):
                raise ValueError(str(source))
            name = f"part{i}" + source.suffix
            shutil.copyfile(source, dest / name)
            el.set("filename", name)
        xml.write(dest / "robot.urdf", encoding="utf-8", xml_declaration=True)
        o["asset"] = "robot/robot.urdf"
    else:
        if src.suffix.lower() not in (".usd", ".usda", ".usdc", ".usdz"):
            raise ValueError("Robot must be USD or URDF")
        rs = Usd.Stage.Open(str(src))
        if (
            not rs.GetDefaultPrim()
            or stage.G.GetStageUpAxis(rs) != "Z"
            or abs(stage.G.GetStageMetersPerUnit(rs) - 1) > 1e-6
        ):
            raise ValueError("Need robot USD in meters Z-up with defaultPrim")
        if not UsdUtils.CreateNewUsdzPackage(str(src), str(out / "robot.usdz")):
            raise ValueError("Robot packaging failed")
        o["asset"] = "robot.usdz"
    if o.get("trajectory"):
        import csv

        src = root / o["trajectory"]
        with src.open(encoding="utf-8-sig") as f:
            reader = csv.reader(f)
            head = next(reader)
            rows = np.array(list(reader), float)
        if (
            head[0] != "timestamp"
            or len(head) < 2
            or len(set(head)) != len(head)
            or len(rows) < 2
            or rows.shape[1] != len(head)
            or not np.isfinite(rows).all()
            or np.any(np.diff(rows[:, 0]) <= 0)
        ):
            raise ValueError("Invalid trajectory")
        shutil.copyfile(src, out / "joints.csv")
        o["trajectory"] = "joints.csv"


def mesh_file(path):
    if path.suffix.lower() in [".step", ".stp"]:
        from OCP.STEPControl import STEPControl_Reader
        from OCP.BRepMesh import BRepMesh_IncrementalMesh
        from OCP.StlAPI import StlAPI_Writer
        from tempfile import TemporaryDirectory

        reader = STEPControl_Reader()
        reader.ReadFile(str(path))
        if not reader.TransferRoots():
            raise ValueError(str(path))
        shape = reader.OneShape()
        BRepMesh_IncrementalMesh(shape, 0.15, False, 0.3, True).Perform()
        with TemporaryDirectory() as d:
            p = str(Path(d) / "part.stl")
            StlAPI_Writer().Write(shape, p)
            return tm.load_mesh(p).apply_scale(0.001)
    return tm.load_scene(str(path)).to_mesh()


def build(root, out, c, views, folder, *, display_only=False):
    out.mkdir(parents=True, exist_ok=False)
    qa = out / "qa"
    qa.mkdir()
    K = np.array(c["K"])
    s = stage.create(out, c, views)
    report = dict(
        tag_rms_px={v["name"]: v["tag_rms_px"] for v in views},
        instruments={},
        isaac="pending",
    )
    names = set()
    templates = c.get("programs", {})
    for entry in c["objects"]:
        o = (
            {**templates[entry["program"]], **entry}
            if "program" in entry
            else entry.copy()
        )
        if "program" in o and "points" in templates[o["program"]]:
            raise ValueError("Landmarks must be instance-specific")
        key = o["id"]
        if (
            not re.fullmatch("[a-zA-Z_][a-zA-Z0-9_]*", key)
            or key.lower() in names
            or s.GetPrimAtPath("/World/" + key)
            or key.lower() in ("robot", "lab", "arm")
        ):
            raise ValueError(key)
        names.add(key.lower())
        item = report["instruments"][key] = {}
        data = masks(folder, views, o, c)
        hold = o.get("holdout", c.get("holdout", []))
        train = [(v, mask) for v, mask in data if v["name"] not in hold]
        depth_mode = c.get("rgbd", False)
        test = [(v, mask) for v, mask in data if v["name"] in hold]
        if depth_mode:
            if set(hold) != set(c.get("holdout", [])):
                raise ValueError("Use a single global holdout set")
            if not train or (not test and not display_only):
                raise ValueError(
                    key + " needs separate depth training and holdout masks"
                )
            if not set(hold).issubset({v["name"] for v in views}):
                raise ValueError("Unknown holdout")
            for point in o.get("points", []):
                if point["view"] in hold:
                    point["holdout"] = True
        item["program"] = o.get("program")
        item["assembly"] = o.get("assembly")
        if c.get("refine", True):
            train = [
                (v, refine(image(folder / (v["name"] + ".png")), mask))
                for v, mask in train
            ]
        tex = key + ".jpg"
        uv = None
        if "asset" in o:
            item.update(align(o, views, K))
            m = mesh_file(root / o["asset"]).apply_scale(o.get("scale", 1))
            world = (
                m.copy()
                .apply_transform(
                    tm.transformations.euler_matrix(*o.get("rpy", [0] * 3))
                )
                .apply_translation(o.get("xyz", [0] * 3))
            )
        else:
            if "xyz" in o or "rpy" in o:
                raise ValueError("Hull uses world coordinates")
            if depth_mode:
                world, item["fused_views"] = rgbd.fuse(folder, train, c, o)
            else:
                world = carve(o, c, train)
            item["estimated_bounds"] = o.get("estimated_bounds")
            item["unsupported_face_fraction_removed"] = o.get("removed_fraction")
            if display_only and "appearance" in o:
                item["appearance"] = o["appearance"]
            o["xyz"] = world.bounds.mean(0).tolist()
            m = world.copy().apply_translation(-np.array(o["xyz"]))
        if depth_mode:
            if "asset" in o and o.get("icp", True):
                item["alignment"] = rgbd.refine_pose(folder, train, c, o, world)
            if display_only:
                report["validation"] = (
                    "Display only. Includes prior holdout. No independent check."
                )
            else:
                item["depth_holdout"] = rgbd.check_depth(world, folder, test, c, o, qa)
        if train:
            uv, item["poorly_seen_face_fraction"] = atlas(
                world, train, K, folder, out / tex
            )
        item.update(
            extents_m=world.extents.tolist(),
            xyz=o.get("xyz"),
            rpy=o.get("rpy"),
            views=evaluate(world, data, K, folder, qa, key, hold),
        )
        if "check_size_m" in o:
            item["size_error_mm"] = (
                (world.extents - o["check_size_m"]) * 1000
            ).tolist()
        stage.instrument(s, o, m, uv, tex, out)
    save(out / "parts.json", dict(programs=templates, parts=report["instruments"]))
    robot = c.get("robot")
    if robot:
        for point in robot.get("points", []):
            if point["view"] in c.get("holdout", []):
                point["holdout"] = True
        report["base_alignment"] = align(robot, views, K)
        assets(root, robot, out)
        if robot["asset"].endswith(".usdz"):
            prim = stage.G.Xform.Define(s, "/World/Arm")
            stage.pose(prim, robot)
            s.DefinePrim("/World/Arm/Robot").GetReferences().AddReference(
                "./robot.usdz"
            )
    s.GetRootLayer().Save()
    layers, files, unresolved = UsdUtils.ComputeAllDependencies(str(out / "lab.usda"))
    if unresolved:
        raise ValueError(str(unresolved))
    report["colliders"] = sum(p.HasAPI(UsdPhysics.CollisionAPI) for p in s.Traverse())
    report["assets_resolved"] = True
    if (folder / "model.json").exists():
        report["segmentation"] = read(folder / "model.json")
    save(
        out / "job.json",
        dict(
            robot=robot,
            resolution=c["resolution"],
            cameras=[v["name"] for v in views],
            fps=c.get("fps", 30),
        ),
    )
    save(out / "report.json", report)
    shutil.copyfile(Path(__file__).with_name("isaac_run.py"), out / "isaac_run.py")
    print(out, report["colliders"], "colliders")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("--source")
    p.add_argument("--astra", action="store_true")
    p.add_argument("--out", type=Path)
    a = p.parse_args()
    root = a.root.resolve()
    c = read(root / "cell.json")
    folder = root / "registered"
    if a.source:
        folder.mkdir(exist_ok=True)
        if any(folder.iterdir()):
            raise ValueError("Use a new capture folder")
        if c.get("rgbd"):
            from gemini import register

            register(root / a.source, c, folder)
        else:
            prepare(root / a.source, c, folder)
    views = read(folder / "views.json")["views"]
    if a.astra:
        if c.get("rgbd"):
            if not c.get("holdout"):
                raise ValueError("Set global holdout in cell.json before segmentation")
            for test in [False, True]:
                group = [v for v in views if (v["name"] in c["holdout"]) == test]
                astra(folder, group, c["objects"], prefix="held_" if test else "fit_")
        else:
            astra(folder, views, c["objects"])
    if a.out:
        build(root, a.out.resolve(), c, views, folder)
        from verify import check

        save(a.out / "offline.json", check(a.out.resolve()))
