"""Local tests using the included synthetic dataset. No network."""

from build import align, assets
from capture import *
from geometry import project
from tools import compare
from verify import check, benchmark
from tempfile import TemporaryDirectory
from scipy.spatial.transform import Rotation
import xml.etree.ElementTree as ET


def test():
    root = Path(__file__).resolve().parent
    fixture = root / "fixture"
    c = read(fixture / "cell.json")
    K = np.array(c["K"])
    assert len(check(root / "Station")["joints"]) == 3
    with TemporaryDirectory() as tmp:
        d = Path(tmp)
        video = d / "test.mp4"
        writer = cv.VideoWriter(
            str(video), cv.VideoWriter_fourcc(*"mp4v"), 30, tuple(c["resolution"])
        )
        render = d / "render"
        render.mkdir()
        for i, p in enumerate(sorted((fixture / "photos").glob("*.png"))):
            im = image(p)
            writer.write(im)
            cv.imwrite(str(render / f"{i:06}.png"), im)
        writer.release()
        save(d / "job.json", dict(resolution=c["resolution"], fps=30))
        compare(video, render, 0, c)
        assert len(read(render / "edges.json")) == 8
        frames = prepare(video, c, d)
        assert len(frames) >= 4
        obj = dict(points=[], xyz=[0.1, 0, 0.1])
        for j, v in enumerate(frames):
            for point in [[0, 0, 0], [0.12, 0, 0], [0, 0.08, 0], [0, 0, 0.16]]:
                world = Rotation.from_euler("xyz", [0.1, 0.02, -0.15]).apply(point) + [
                    0.12,
                    0.04,
                    0.09,
                ]
                uv, _ = project(world[None], v, K)
                obj["points"].append(
                    dict(local=point, view=v["name"], pixel=uv[0], holdout=j == 0)
                )
        assert align(obj, frames, K)["check_px"] < 0.001
        assert np.allclose(obj["xyz"], [0.12, 0.04, 0.09])
        robot = dict(asset="arm.urdf", trajectory="joints.csv")
        assets(fixture, robot, d)
        assert len(ET.parse(d / robot["asset"]).findall("joint")) == 3
        print(
            "PASS: stage, camera solve, video ingestion, pairing, registration, URDF and CSV"
        )


if __name__ == "__main__":
    test()
