"""Analytic two-tier fixture with synthetic depth. No camera, LLM or simulator required."""

from pathlib import Path
import numpy as np, shutil, argparse
from capture import read, save, cv, image
from gemini import aggregate, register
import rgbd, trimesh as tm
from build import build
from verify import check


def reference(uv, K, v):
    origin, dirs = rgbd.rays(uv, K, v["T"])
    z = np.full(len(dirs), np.inf)
    for lo, hi in [
        ([-0.198, -0.166, 0], [0.198, 0.166, 0.206]),
        ([-0.173, -0.143, 0.206], [0.173, 0.143, 0.278]),
    ]:
        with np.errstate(divide="ignore"):
            a = (lo - origin) / dirs
            b = (hi - origin) / dirs
        enter = np.minimum(a, b).max(1)
        leave = np.maximum(a, b).min(1)
        keep = (enter < leave) & (enter > 0)
        z[keep] = np.minimum(z[keep], enter[keep])
    return z


def run(root):
    src = Path(__file__).resolve().parent / "fixture"
    c = read(src / "cell.json")
    c.update(rgbd=True, voxel_m=0.003, refine=False)
    c["objects"][0].update(bounds=[[-0.25, -0.22, -0.01], [0.25, 0.22, 0.34]])
    c["objects"][0].pop("check_size_m", None)
    root.mkdir(parents=True, exist_ok=False)
    raw = root / "raw"
    raw.mkdir()
    folder = root / "registered"
    folder.mkdir()
    save(root / "cell.json", c)
    shutil.copyfile(src / "test.usda", root / "test.usda")
    shutil.copyfile(src / "joints.csv", root / "joints.csv")
    rng = np.random.default_rng(137)
    for v in read(src / "registered/views.json")["views"]:
        name = v["name"]
        file = name + ".png"
        shutil.copyfile(src / "registered" / file, raw / file)
        mask = image(src / "truth" / (name + "_Meter.png"))[:, :, 0] > 127
        y, x = np.where(mask)
        z = reference(np.c_[x, y], np.array(c["K"]), v)
        good = np.isfinite(z) & (rng.random(len(x)) > 0.05)
        arr = np.zeros(mask.shape, np.float32)
        arr[y[good], x[good]] = z[good] + rng.normal(0, 0.001, good.sum())
        np.save(raw / (name + "_z.npy"), arr)
        shutil.copyfile(
            src / "truth" / (name + "_Meter.png"), folder / (name + "_Meter.png")
        )
    views = register(raw, c, folder)
    train = []
    test = []
    for v in views:
        mask = (image(folder / (v["name"] + "_Meter.png"))[:, :, 0] > 127).astype(
            "uint8"
        )
        (test if v["name"] in c["holdout"] else train).append((v, mask))
    assert np.allclose(
        aggregate([[[1, 0]], [[1.001, 0]], [[1.7, 1]]], 0.26, 3, 0.003), [[1.001, 0]]
    )
    out = root / "scene"
    build(root, out, c, views, folder)
    report = read(out / "report.json")["instruments"]["Meter"]
    q = report["depth_holdout"]["view007"]
    assert "view007" not in report["fused_views"] and q["paired_coverage"] > 0.6
    cad = tm.util.concatenate(
        [
            tm.creation.box([0.396, 0.332, 0.206]).apply_translation([0, 0, 0.103]),
            tm.creation.box([0.346, 0.286, 0.072]).apply_translation([0, 0, 0.242]),
        ]
    )
    offset = np.array([0.005, -0.004, 0.003])
    cad.apply_translation(offset)
    o = dict(id="CAD", xyz=offset.tolist())
    result = rgbd.refine_pose(folder, train, c, o, cad)
    assert np.linalg.norm(o["xyz"]) < 0.002, o
    # Isolate a bounded slide on a separate perturbed copy.
    slide = dict(
        id="Slide",
        xyz=[0.004, 0, 0],
        joint=dict(type="slide", axis=[1, 0, 0], pivot=[0, 0, 0], limits=[-0.01, 0.01]),
    )
    fit = rgbd.refine_pose(
        folder, train, c, slide, cad.copy().apply_translation([0.004, 0, 0])
    )
    assert abs(fit["relative_joint"] + 0.004) < 0.002
    stats = dict(
        input="synthetic analytic depth, 1mm Gaussian noise, 5 percent random dropout, poses shared with generator",
        holdout=q,
        initial_offset_mm=(1000 * offset).tolist(),
        residual_offset_mm=(1000 * np.array(o["xyz"])).tolist(),
        slide_correction_mm=fit["relative_joint"] * 1000,
        offline=check(out),
    )
    save(root / "results.json", stats)
    print(stats)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    run(p.parse_args().out.resolve())
