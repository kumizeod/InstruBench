"""Orbbec SDK v2, static stops. Raw records store D2C depth in metres."""

from capture import cv, np, save, read, Path, image, solve
import argparse, warnings


def aggregate(arr, near, far, max_mad):
    a = np.asarray(arr, np.float32)
    a[(a < near) | (a > far) | ~np.isfinite(a)] = np.nan
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        z = np.nanmedian(a, axis=0)
        mad = np.nanmedian(abs(a - z), axis=0)
    z[(np.isfinite(a).sum(0) < len(a) * 0.65) | (mad > max_mad) | ~np.isfinite(z)] = 0
    return z


def register(src, c, out):
    K = np.array(c["K"], float)
    dist = np.array(c.get("dist", [0] * 5), float)
    w, h = c["resolution"]
    maps = cv.initUndistortRectifyMap(K, dist, None, K, (w, h), cv.CV_32FC1)
    frames = []
    rejected = {}
    for p in sorted(src.glob("view*.png")):
        key = p.stem
        meta = p.with_suffix(".json")
        if meta.is_file() and read(meta).get("detail_only"):
            rejected[key] = "Detail reference only"
            continue
        raw = image(p)
        z = np.load(src / (key + "_z.npy"), allow_pickle=False)
        if raw.shape[:2] != (h, w) or z.shape != (h, w) or z.dtype != np.float32:
            raise ValueError("Invalid D2C pair " + key)
        if not np.isfinite(z).all() or z.min() < 0 or z.max() > 30:
            raise ValueError("Expected metres, zero invalid")
        rgb = cv.remap(raw, *maps, cv.INTER_LINEAR)
        z = cv.remap(z, *maps, cv.INTER_NEAREST)
        z[(z < c.get("near_m", 0.26)) | (z > c.get("far_m", 3.0))] = 0
        try:
            v = solve(rgb, c)
        except ValueError as e:
            rejected[key] = str(e)
            continue
        if not cv.imwrite(str(out / p.name), rgb):
            raise IOError(p)
        np.save(out / (key + "_z.npy"), z)
        frames.append(
            dict(name=key, source=p.name, valid_fraction=float(np.mean(z > 0)), **v)
        )
    save(out / "views.json", dict(views=frames, rejected=rejected))
    if len(frames) < 4:
        raise ValueError("Need >=4 registered RGB-D views. See views.json")
    return frames


def acquire(root, n, burst):
    import pyorbbecsdk as ob

    c = read(root / "cell.json")
    raw = root / "raw"
    pipe = ob.Pipeline()
    cfg = ob.Config()
    color = pipe.get_stream_profile_list(
        ob.OBSensorType.COLOR_SENSOR
    ).get_video_stream_profile(0, 0, ob.OBFormat.RGB, 0)
    depth = pipe.get_stream_profile_list(
        ob.OBSensorType.DEPTH_SENSOR
    ).get_video_stream_profile(1280, 800, ob.OBFormat.Y16, 30)
    cfg.enable_stream(color)
    cfg.enable_stream(depth)
    cfg.set_frame_aggregate_output_mode(
        ob.OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE
    )
    align = ob.AlignFilter(align_to_stream=ob.OBStreamType.COLOR_STREAM)
    pipe.enable_frame_sync()
    pipe.start(cfg)
    try:
        intr = color.get_intrinsic()
        d = color.get_distortion()
        if c.get("factory_intrinsics", True) and d.model not in (
            ob.OBCameraDistortionModel.BROWN_CONRADY,
            ob.OBCameraDistortionModel.BROWN_CONRADY_K6,
            ob.OBCameraDistortionModel.NONE,
        ):
            raise ValueError(
                "Unsupported factory distortion. Use measured OpenCV K/dist with factory_intrinsics=false"
            )
        camera = dict(
            K=[[intr.fx, 0, intr.cx], [0, intr.fy, intr.cy], [0, 0, 1]],
            resolution=[intr.width, intr.height],
            dist=[
                getattr(d, k) for k in ["k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6"]
            ],
        )
        raw.mkdir(exist_ok=False)
        save(raw / "camera.json", camera)
        if c.get("factory_intrinsics", True):
            c.update(camera)
        if c["resolution"] != camera["resolution"]:
            raise ValueError("Check color stream resolution")
        c["rgbd"] = True
        save(root / "cell.json", c)
        i = 0
        while i < n:
            input(f"View {i}: fix the camera, wait for settling and press Enter ")
            for _ in range(12):
                pipe.wait_for_frames(500)
            zs = []
            timestamps = []
            for _ in range(burst * 4):
                frames = pipe.wait_for_frames(1000)
                if not frames:
                    continue
                pair = align.process(frames)
                if not pair:
                    continue
                a, b = pair.get_color_frame(), pair.get_depth_frame()
                if not a or not b:
                    continue
                w, h = a.get_width(), a.get_height()
                if [w, h] != c["resolution"] or (b.get_width(), b.get_height()) != (
                    w,
                    h,
                ):
                    raise ValueError("D2C mismatch")
                rgb = (
                    np.frombuffer(a.get_data(), np.uint8)
                    .reshape(h, w, 3)[:, :, ::-1]
                    .copy()
                )
                mm = float(b.get_depth_scale())
                z = np.frombuffer(b.get_data(), np.uint16).reshape(h, w).astype(
                    np.float32
                ) * (mm / 1000)
                zs.append(z)
                timestamps.append([a.get_timestamp(), b.get_timestamp()])
                if len(zs) == burst:
                    break
            if len(zs) != burst:
                raise RuntimeError("Incomplete burst")
            key = f"view{i:03}"
            z = aggregate(
                zs,
                c.get("near_m", 0.26),
                c.get("far_m", 3),
                c.get("max_mad_mm", 3) / 1000,
            )
            pose = None
            try:
                aligned = cv.undistort(rgb, np.array(c["K"], float), np.array(c["dist"], float))
                pose = solve(aligned, c)
                print("Tags:", pose["tags"], "RMS px:", round(pose["tag_rms_px"], 3))
            except (ValueError, cv.error) as error:
                print("Not registered:", error)
                if input("Enter to retry, d to keep as detail only: ").lower() != "d":
                    continue
            if not cv.imwrite(str(raw / (key + ".png")), rgb):
                raise IOError(key)
            np.save(raw / (key + "_z.npy"), z)
            save(
                raw / (key + ".json"),
                dict(
                    timestamps=timestamps,
                    intrinsics={k:c[k] for k in ("K", "dist", "resolution")},
                    world_to_color=pose,
                    depth_unit="m",
                    aligned_to="color",
                    detail_only=pose is None,
                    depth_scale_mm=mm,
                    valid=float(np.mean(z > 0)),
                ),
            )
            i += 1
            print(key, "valid fraction", round(float(np.mean(z > 0)), 3))
    finally:
        pipe.stop()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("--views", type=int, default=24)
    p.add_argument("--burst", type=int, default=15)
    a = p.parse_args()
    if a.views < 4 or a.burst < 1:
        p.error("Need >=4 views, positive burst")
    acquire(a.root, a.views, a.burst)
