"""Independent surveyed planar patches in world coordinates. No refitting."""

from capture import np, Path, read, save
from rgbd import depth, rays
import argparse


def check(root):
    c = read(root / "cell.json")
    folder = root / "registered"
    views = {v["name"]: v for v in read(folder / "views.json")["views"]}
    results = []
    for patch in read(root / "gauges.json"):
        v = views[patch["view"]]
        x0, y0, x1, y1 = patch["roi"]
        z = depth(folder, v, c)
        if not (0 <= x0 < x1 <= z.shape[1] and 0 <= y0 < y1 <= z.shape[0]):
            raise ValueError(patch)
        y, x = np.where(z[y0:y1, x0:x1] > 0)
        x += x0
        y += y0
        n = np.array(patch["normal"], float)
        if np.linalg.norm(n) < 1.0e-9:
            raise ValueError("Zero normal")
        n /= np.linalg.norm(n)
        center, dirs = rays(np.c_[x, y], np.asarray(c["K"]), v["T"])
        r = 1000 * ((center + dirs * z[y, x, None] - patch["point_m"]) @ n)
        info = dict(
            name=patch["name"],
            view=patch["view"],
            valid=len(r) / ((x1 - x0) * (y1 - y0)),
            pixels=len(r),
        )
        if len(r) > 20:
            info.update(
                bias_mm=float(r.mean()),
                p95_mm=float(np.percentile(abs(r), 95)),
                spread_mm=float(r.std()),
            )
        results.append(info)
    save(root / "gauge_report.json", results)
    print(results)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    check(p.parse_args().root)
