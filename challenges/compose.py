import sys, json, os
from pathlib import Path

group = sys.argv[1]
if group not in ("Home", "Industry"):
    raise ValueError(group)
root = Path(os.getenv("PROBE_OUT", "records/access")).resolve()
home = group == "Home"
from PIL import Image, ImageDraw, ImageFont
import subprocess
import functools
import shutil

out = root / ("InstruBench-" + group + "-Bare.mp4")
out.parent.mkdir(parents=True, exist_ok=True)
ff = os.environ.get("FFMPEG") or shutil.which("ffmpeg")
if not ff:
    from imageio_ffmpeg import get_ffmpeg_exe

    ff = get_ffmpeg_exe()
p = subprocess.Popen(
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
        "1920x1080",
        "-r",
        "30",
        "-i",
        "pipe:0",
        "-c:v",
        "libx264",
        "-preset",
        "veryfast",
        "-threads",
        "8",
        "-crf",
        "16",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        out,
    ],
    stdin=subprocess.PIPE,
)


@functools.lru_cache(None)
def font(n, b):
    return ImageFont.truetype(
        "/usr/share/fonts/opentype/noto/NotoSansCJK-"
        + ("Bold" if b else "Medium")
        + ".ttc",
        n,
        index=2,
    )


white = "#f2f6fe"
dim = "#a0b4c9"
accent = "#60e4d0"
line = "#30475b"


def tx(x, y, s, n=26, c=white, b=False):
    d.text((x, y), s, font=font(n, b), fill=c, anchor="lm")


accent = "#65e7ca" if home else "#ffc477"
tasks = (
    [
        (
            "H1",
            "沙发缝取硬币",
            "夹起坐垫间的硬币",
            "坐垫缝宽",
            "8 mm",
            "刚性坐垫模型",
            "指尖抵住坐垫",
        ),
        (
            "H2",
            "遥控器换电池",
            "取出电池仓内的电池",
            "单侧间隙",
            "1.05 mm",
            "电池直径 14.3 mm",
            "指尖抵住仓沿",
        ),
        (
            "H3",
            "路由器复位",
            "按下孔底的复位键",
            "开口宽度",
            "5 mm",
            "按键藏在面板内",
            "指尖抵住面板",
        ),
    ]
    if home
    else [
        (
            "I1",
            "机床槽取垫圈",
            "取出 T 形槽内的垫圈",
            "槽口宽度",
            "9 mm",
            "垫圈外径 19.6 mm",
            "指尖抵住槽沿",
        ),
        (
            "I2",
            "松开沉孔螺钉",
            "转动一字槽螺钉",
            "螺钉槽宽",
            "1.6 mm",
            "螺钉头低于表面",
            "指尖抵住盖板",
        ),
        (
            "I3",
            "拔出定位销",
            "从夹具中拔出销钉",
            "单侧间隙",
            "1 mm",
            "销钉直径 8 mm",
            "指尖抵住夹具",
        ),
    ]
)
total = 0
for j, (task, title, goal, metric, val, reason, stop) in enumerate(tasks):
    base = root / task
    cut = base
    r = json.loads((base / "result.json").read_text())
    n = r["steps"]
    if (
        n <= 780
        or r["touched"]
        or not r["events"]
        or not r["events"][0]["pair"].startswith("Housing|")
    ):
        raise ValueError(f"{task}: recorded outcome differs from the narrated probe")
    print(task, n, total, flush=True)
    timeline = [(0, "0000.jpg", 50)]
    if task in ["H1", "I1", "H3"]:
        timeline.append((0, cut / "0780.jpg", 46))
    else:
        timeline.append((0, "target.jpg", 46))
    for i in range(0, 780, 12):
        timeline.append((i, f"{i:04}.jpg", 3))
    for i in range(780, n, 12):
        timeline.append((i, cut / f"{i:04}.jpg", 5))
    timeline.append((n, cut / f"{n:04}.jpg", 78))
    for idx, (step, path, count) in enumerate(timeline):
        section = isinstance(path, Path)
        last = step == n
        im = Image.new("RGB", (1920, 1080), "#0b1623")
        im.paste(Image.open(path if section else base / path), (48, 90))
        d = ImageDraw.Draw(im)
        tx(48, 43, "InstruBench", 36, white, True)
        tx(
            298,
            44,
            "/   " + ("家庭场景" if home else "工业场景") + "     ·     二指夹爪挑战",
            27,
            dim,
        )
        tx(1515, 45, "ISAAC SIM 5.1    ·    慢放回看", 24, dim)
        d.rounded_rectangle((1510, 90, 1872, 990), 18, "#132436")
        x = 1540
        tx(x, 151, f"{task}     ·     0{j + 1}  /  03", 28, accent, True)
        tx(x, 231, title, 38, white, True)
        tx(x, 301, goal, 25, dim)
        tx(x, 353, "SR5  +  RG75    /    空爪", 23, accent)
        d.line((x, 405, 1840, 405), line, 2)
        tx(x, 463, metric, 24, dim)
        tx(x, 528, val, 43, white, True)
        tx(x, 596, reason, 24, dim)
        tx(x, 707, "本次尝试" if last else "操作阶段", 24, dim)
        phase = (
            stop
            if last
            else "观察目标"
            if idx < 2
            else "接近目标"
            if step < 216
            else "调整指间距"
            if step < 480
            else "垂直下探"
        )
        tx(x, 772, phase, 34, white, True)
        d.line((x, 865, 1840, 865), line, 6)
        if step:
            d.line((x, 865, x + int(300 * step / n), 865), accent, 6)
        tx(
            x,
            928,
            "受阻  ·  未触及目标"
            if last
            else "任务预览"
            if idx < 2
            else f"仿真时间   {step / 480:.2f} s",
            26,
            accent,
            True,
        )
        for h, (code, label, *_) in enumerate(tasks):
            tx(
                48 + h * 625,
                1034,
                code + "    " + label,
                26,
                accent if j == h else dim,
                h == j,
            )
        if section or idx == 1:
            d.rounded_rectangle((72, 113, 348, 172), 10, "#122131")
            tx(
                90,
                142,
                ("目标剖面示意" if idx == 1 else "接触剖面  ·  侧视")
                if section
                else "目标特写",
                25,
                white,
            )
        packet = im.tobytes()
        for _ in range(count):
            p.stdin.write(packet)
        total += count
p.stdin.close()
if p.wait():
    raise RuntimeError("FFmpeg failed")
print(total, out)
