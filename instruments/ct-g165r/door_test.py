from mechanism import support
from pathlib import Path
import json, math


def run(w, d, movie):
    if movie:
        import omni.replicator.core as rep, subprocess, shutil
        from PIL import Image

        prod = rep.create.render_product("/World/Side", (960, 720))
        rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        rgb.attach([prod])
        for _ in range(40):
            w.render()
        ff = shutil.which("ffmpeg") or str(
            next(
                (Path.home() / "miniconda3/envs").glob(
                    "*/lib/python*/site-packages/imageio_ffmpeg/binaries/ffmpeg-linux*"
                )
            )
        )
        pipe = subprocess.Popen(
            [
                ff,
                "-loglevel",
                "error",
                "-y",
                "-f",
                "rawvideo",
                "-pix_fmt",
                "rgb24",
                "-s",
                "960x720",
                "-framerate",
                "24",
                "-i",
                "-",
                "-c:v",
                "libx264",
                "-crf",
                "16",
                "-pix_fmt",
                "yuv420p",
                "-movflags",
                "+faststart",
                "DoorCycle.mp4",
            ],
            stdin=subprocess.PIPE,
        )
    checks = {}
    for i in range(186):
        if i == 18:
            d.release()
        if i == 56:
            d.nudge()
        if i == 121:
            d.close()
        for _ in range(20):
            w.step(render=False)
        support(d.stage, d.angle)
        if movie:
            w.render()
            data = rgb.get_data()
            pipe.stdin.write(data[:, :, :3].tobytes())
            if i in [16, 54, 118]:
                Image.fromarray(data).save(
                    {16: "Closed", 54: "Gap", 118: "Open"}[i] + ".png"
                )
        if i in [16, 44, 54, 65, 118, 185]:
            checks[i] = [d.state, d.angle, 314 * math.sin(math.radians(d.angle))]
            print("DOOR", i, checks[i], flush=True)
    if movie:
        pipe.stdin.close()
        assert pipe.wait() == 0
    Path("door_test.json").write_text(json.dumps(checks, indent=2))
    assert [v[0] for v in checks.values()] == [
        "Locked",
        "Released",
        "Released",
        "Rising",
        "Open",
        "Locked",
    ]
    assert (
        abs(checks[54][1] - 1.65) < 0.02
        and abs(checks[118][1] - 64.475) < 0.1
        and abs(d.angle) < 0.1
    )
