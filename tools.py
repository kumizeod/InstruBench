from capture import *
import argparse


def calibrate(folder, cols, rows, spacing):
    points = []
    pixels = []
    wh = None
    for path in sorted(folder.iterdir()):
        if path.suffix.lower() not in [".png", ".jpg", ".jpeg"]:
            continue
        im = cv.cvtColor(image(path), cv.COLOR_BGR2GRAY)
        if wh and wh != im.shape[::-1]:
            raise ValueError("Mixed resolution")
        wh = im.shape[::-1]
        found, uv = cv.findChessboardCornersSB(im, (cols, rows))
        if not found:
            continue
        xyz = np.zeros((rows * cols, 3), np.float32)
        xyz[:, :2] = np.mgrid[:cols, :rows].T.reshape(-1, 2) * spacing
        points.append(xyz)
        pixels.append(uv)
    if len(points) < 10:
        raise ValueError("Need >=10 valid chessboard images")
    err, K, d, *_ = cv.calibrateCamera(points, pixels, wh, None, None)
    save(
        folder / "camera.json",
        dict(
            resolution=wh,
            K=K.tolist(),
            dist=d.flatten().tolist(),
            rms_px=err,
            count=len(points),
        ),
    )


def compare(video, folder, offset, config):
    import imageio_ffmpeg as ff

    cap = cv.VideoCapture(str(video))
    fps = read(folder.parent / "job.json")["fps"]
    source = cap.get(cv.CAP_PROP_FPS)
    if source <= 0:
        raise ValueError("Video unreadable")
    files = sorted(folder.glob("*.png"))
    if not files:
        raise ValueError("No renders")
    w, h = read(folder.parent / "job.json")["resolution"]
    video_out = folder / "comparison.mp4"
    if video_out.exists():
        raise FileExistsError(video_out)
    writer = ff.write_frames(
        str(video_out), (w, 2 * h), fps=fps, macro_block_size=1, quality=8
    )
    writer.send(None)
    stats = []
    try:
        for i, p in enumerate(files):
            target = round((offset + i / fps) * source)
            if target < 0:
                raise ValueError("Negative source frame")
            cap.set(cv.CAP_PROP_POS_FRAMES, target)
            ok, im = cap.read()
            if not ok:
                raise ValueError("Source truncated")
            sim = image(p)
            if im.shape != sim.shape or im.shape[:2] != (h, w):
                raise ValueError("Camera resolution mismatch")
            im = cv.undistort(
                im,
                np.array(config["K"], float),
                np.array(config.get("dist", [0] * 5), float),
            )
            edges = [
                cv.Canny(cv.cvtColor(m, cv.COLOR_BGR2GRAY), 60, 150) > 0
                for m in (im, sim)
            ]

            def dist(x, y):
                if not x.any() or not y.any():
                    return None
                return float(
                    cv.distanceTransform((~y).astype("uint8"), cv.DIST_L2, 5)[x].mean()
                )

            stats.append(
                dict(
                    sim=i,
                    source=target,
                    real_to_sim_px=dist(*edges),
                    sim_to_real_px=dist(*edges[::-1]),
                )
            )
            for m, txt in [(im, "REAL"), (sim, "ISAAC SIM")]:
                cv.rectangle(m, (10, 10), (158, 46), (42, 33, 24), -1)
                cv.putText(
                    m,
                    txt,
                    (22, 35),
                    cv.FONT_HERSHEY_SIMPLEX,
                    0.64,
                    (210, 235, 183),
                    1,
                    cv.LINE_AA,
                )
            writer.send(np.vstack([im, sim])[:, :, ::-1].tobytes())
    finally:
        cap.release()
        writer.close()
    save(folder / "edges.json", stats)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    sp = p.add_subparsers(dest="cmd", required=True)
    a = sp.add_parser("tags")
    a.add_argument("dir", type=Path)
    a = sp.add_parser("calibrate")
    a.add_argument("dir", type=Path)
    a.add_argument("cols", type=int)
    a.add_argument("rows", type=int)
    a.add_argument("spacing", type=float)
    a = sp.add_parser("compare")
    a.add_argument("video", type=Path)
    a.add_argument("dir", type=Path)
    a.add_argument("config", type=Path)
    a.add_argument("--offset", type=float, default=0)
    a = p.parse_args()
    if a.cmd == "calibrate":
        calibrate(a.dir, a.cols, a.rows, a.spacing)
    elif a.cmd == "compare":
        compare(a.video, a.dir, a.offset, read(a.config))
    else:
        a.dir.mkdir(exist_ok=True)
        for i in range(8):
            marker = cv.copyMakeBorder(
                cv.aruco.generateImageMarker(D, i, 900),
                120,
                120,
                120,
                120,
                cv.BORDER_CONSTANT,
                value=255,
            )
            cv.putText(marker, f"ID {i}   TOP", (450, 77), 0, 1.5, 0, 3)
            cv.imwrite(str(a.dir / f"{i}.png"), marker)
