"""Only for the supplied synthetic AstraExample. Does not fit or move the mesh."""

from capture import Path, save, np
from pxr import Usd, UsdGeom as G
import trimesh as tm
from rgbd import ray_scene


def run(root):
    s = Usd.Stage.Open(str(root / "scene/lab.usda"))
    g = G.Mesh.Get(s, "/World/housingA/Visual")
    m = tm.Trimesh(
        np.array(g.GetPointsAttr().Get()),
        np.array(g.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3),
        process=False,
    )
    m.apply_transform(
        np.array(g.ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
    )
    sc = ray_scene(m)
    patches = []
    for w, d, b, t in [(198, 166, 0, 206), (173, 143, 206, 278)]:
        for k in [-1, 1]:
            patches.extend(
                [([k * w, -d, b], [k * w, d, t]), ([-w, k * d, b], [w, k * d, t])]
            )
    for k in [-1, 1]:
        patches.extend(
            [
                ([k * 173, -166, 206], [k * 198, 166, 206]),
                ([-173, k * 143, 206], [173, k * 166, 206]),
            ]
        )
    patches.append(([-173, -143, 278], [173, 143, 278]))
    lo, hi = np.sort(np.array(patches, float), axis=1).transpose(1, 0, 2)
    rng = np.random.default_rng(42)
    area = np.prod(np.where(hi == lo, 1, hi - lo), axis=1)
    idx = rng.choice(len(area), 50000, p=area / area.sum())
    pts = rng.uniform(lo[idx], hi[idx])
    near = (
        sc.compute_closest_points((pts / 1000).astype(np.float32))["points"].numpy()
        * 1000
    )
    d = np.linalg.norm(near - pts, axis=1)
    pred, _ = tm.sample.sample_surface(m, 50000, seed=8)
    pred = 1000 * pred
    rev = np.linalg.norm(np.clip(pred[:, None], lo, hi) - pred[:, None], axis=2).min(1)

    def metrics(a):
        return dict(
            samples=len(a),
            median_mm=float(np.median(a)),
            p95_mm=float(np.percentile(a, 95)),
            within_1mm=float(np.mean(a <= 1)),
        )

    result = dict(
        source="synthetic, no bottom, no additional registration, analytic dimensions used only for scoring",
        size_error_mm=(1000 * m.extents - [396, 332, 278]).tolist(),
        truth_to_mesh=metrics(d),
        ledge_to_mesh=metrics(d[(idx >= 8) & (idx < 12)]),
        mesh_to_truth=metrics(rev),
    )
    save(root / "geometry.json", result)
    print(result)


if __name__ == "__main__":
    run(Path(__file__).resolve().parent / "AstraExample")
