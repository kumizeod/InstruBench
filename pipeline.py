"""Process one trusted LabCapture ZIP into an editable scene and a design handoff."""

import argparse, zipfile, re, shutil, os
from pathlib import Path
from review import review, load, write


def unpack(archive, root):
    with zipfile.ZipFile(archive) as z:
        if (
            len(z.infolist()) > 2000
            or sum(x.file_size for x in z.infolist()) > 1500 * 1024**2
        ):
            raise ValueError("Archive too large")
        root.mkdir(parents=True, exist_ok=False)
        seen = set()
        for entry in z.infolist():
            n = entry.filename
            if not re.fullmatch(
                r"([A-Za-z0-9_.-]+\.md|pipeline\.json|cell\.json|capture_manifest\.json|measurements\.csv|raw/(camera\.json|view[0-9]{3}(\.png|_z\.npy|\.json))|asset/instrument\.(stl|step|stp))",
                n,
            ):
                continue
            if n.lower() in seen:
                raise ValueError("Duplicate entry")
            seen.add(n.lower())
            path = root / n
            path.parent.mkdir(exist_ok=True)
            with z.open(entry) as f, path.open("xb") as out:
                shutil.copyfileobj(f, out)
    if not (root / "cell.json").exists():
        raise ValueError("缺少 cell.json，请添加实测标定配置")
    cfg = load(root / "pipeline.json")
    if cfg["source"] not in ("scan", "open", "vendor"):
        raise ValueError("Unknown asset source")
    return cfg


def prepare(root, cfg):
    c = load(root / "cell.json")
    if not c.get("rgbd"):
        raise ValueError("需要 Gemini 335 RGB-D 数据")
    if (
        c.get("robot")
        or c.get("programs")
        or any("asset" in o for o in c.get("objects", []))
    ):
        raise ValueError(
            "ZIP 入口仅接受仪器。已有机器人或多 CAD 项目请用可信本地目录和 build.py"
        )
    if cfg["source"] != "scan":
        files = list((root / "asset").glob("instrument.*"))
        if len(files) != 1:
            raise ValueError("请提供一个 STL 或 STEP 文件")
        if len(c.get("objects", [])) > 1:
            raise ValueError("单 CAD 路径要求一个对象")
        if not c.get("objects"):
            c["objects"] = [
                dict(
                    id="Instrument",
                    description="Main stationary instrument housing, exclude table and robot",
                )
            ]
        o = c["objects"][0]
        o.update(
            asset=files[0].relative_to(root).as_posix(),
            scale=cfg["scale"] if files[0].suffix == ".stl" else 1,
            xyz=[float(x) / 1000 for x in cfg["xyz_mm"]],
            rpy=[0, 0, float(cfg["yaw_deg"]) * 3.141592653589793 / 180],
        )
    return c


def run(root, cfg, progress=lambda msg: None, offline=False):
    from gemini import register
    from capture import astra
    from inventory import plan
    from build import build
    from verify import check

    c = prepare(root, cfg)
    folder = root / "registered"
    folder.mkdir(exist_ok=True)
    import mixed

    local = mixed.enabled(root, c, cfg)
    views = (
        mixed.register_mixed(root, c, folder)
        if local
        else register(root / "raw", c, folder)
    )
    ids = [v["name"] for v in views]
    if not c.get("holdout"):
        c["holdout"] = ids[4::5] or ids[-1:]
    if not set(c["holdout"]) <= set(ids) or len(set(ids) - set(c["holdout"])) < 3:
        raise ValueError("检查留出视角与标定结果")
    write(root / "cell.json", c)
    if not c.get("objects"):
        plan(root)
        c = load(root / "proposed.json")
    for test in ([] if local else [False, True]):
        group = [v for v in views if (v["name"] in c["holdout"]) == test]
        astra(folder, group, c["objects"], prefix="held_" if test else "fit_")
    scene = root / "scene"
    progress("融合深度与贴图")
    build(root, scene, c, views, folder)
    progress("留出视角与尺寸检查")
    if local:
        mixed.report(scene, folder, c, cfg)
        progress("保留独立检查结果，合并展示视角")
        mixed.display(root, scene, c, views, folder)
        if cfg.get("photo_detail") is True:
            progress("保留扫描并单独拟合特写")
            from scan_detail import build_candidate
            build_candidate(root, scene, satin=cfg.get("satin_shell") is True)
    write(scene / "offline.json", check(scene))
    write(scene / "pipeline.json", cfg)
    if (root / "measurements.csv").exists():
        shutil.copyfile(root / "measurements.csv", scene / "measurements.csv")
    progress("几何审查")
    review(
        scene,
        cfg,
        offline=offline
        or (
            local
            and not os.getenv("OPENAI_API_KEY")
            and cfg.get("claude", "off") == "off"
        ),
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("zip", type=Path)
    p.add_argument("out", type=Path)
    a = p.parse_args()
    root = a.out.resolve()
    run(root, unpack(a.zip, root))
