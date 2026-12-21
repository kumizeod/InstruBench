from PIL import Image, ImageDraw, ImageFont
import json
import subprocess
import functools
import os
import shutil
from pathlib import Path

out = Path(os.environ.get("LAB_MP4", "InstruBench-Lab.mp4")).resolve()
out.parent.mkdir(parents=True, exist_ok=True)
ff = os.environ.get("FFMPEG") or shutil.which("ffmpeg")
if not ff:
    from imageio_ffmpeg import get_ffmpeg_exe

    ff = get_ffmpeg_exe()
os.chdir(os.environ.get("LAB_FRAMES", "frames"))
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


titles = [
    "点击开门键",
    "旋开转子盖",
    "插入离心管",
    "取出离心管",
    "调节载物台",
    "放入六孔板",
    "木块上秤",
]
total = 0
for j, k in enumerate("door lid insert remove stage plate pan".split()):
    data = json.loads(Path(k + ".json").read_text())
    if not data["success"]:
        raise ValueError(k)
    obs = data["trace"]
    last = len(obs) - 1
    pre = ["Touch", "RotorCam", None, None, "Overview", "Overview", "Overview"][j]
    print(k, total, flush=True)
    for i in range(-int(bool(pre)), last + 1):
        a = obs[max(0, i)]
        end = i == last
        pic = Image.open(k + ("_" + pre if i < 0 else f"{i:03d}") + ".jpg").convert(
            "RGB"
        )
        assert pic.size == (1440, 900)
        im = Image.new("RGB", (1920, 1080), "#0b1623")
        im.paste(pic, (48, 90))
        d = ImageDraw.Draw(im)
        d.rounded_rectangle((1510, 90, 1872, 990), 18, "#132436")
        tx(48, 43, "InstruBench", 36, white, True)
        tx(298, 44, "/   实验室交互", 27, dim)
        tx(1515, 45, "ISAAC SIM 5.1    ·    慢放回看", 24, dim)
        x = 1540
        tx(x, 150, f"0{j + 1}   /   07", 30, accent, True)
        tx(x, 230, titles[j], 46, white, True)
        tx(
            x,
            295,
            (
                "离心机  CT-G165R"
                if j < 4
                else "显微镜  MI52"
                if j < 6
                else "电子天平  BCE224"
            ),
            25,
            dim,
        )
        tx(
            x,
            352,
            "虚拟夹持" if j == 3 else "仪器交互脚本",
            23,
            accent,
        )
        d.line((x, 404, 1840, 404), line, 2)
        if j == 0:
            if i < 0:
                d.rounded_rectangle(
                    (773, 754, 937, 846), 14, outline="#ffcc42", width=7
                )
            phase = (
                "底行左起第四键"
                if i < 0
                else "初始关闭"
                if i == 0
                else "解锁弹缝"
                if i <= 13
                else "轻推后自动抬起"
                if not end
                else "舱门已打开"
            )
            vals = ["舱门角度", f"{abs(a['angle_deg']):.1f}°", "开门过程", phase]
            note = "弹缝后补一次轻推"
        elif j == 1:
            vals = [
                "累计旋转",
                f"{a['turns']:.2f} 圈",
                "轴向抬升",
                f"{a['lift_mm']:.2f} mm",
            ]
            note = "目标旋开 3.5 圈"
        elif j == 3:
            vals = [
                "轴向位移",
                f"{a['axial_mm']:.2f} mm",
                "管底高度",
                f"{a['bottom_mm']:.2f} mm",
            ]
            note = "离开孔位并保持悬空" if end else "沿倾斜孔轴取出"
        elif j == 4:
            vals = [
                "左右位移  X",
                f"{a['xy_mm'][0]:+.1f} mm",
                "前后位移  Y",
                f"{a['xy_mm'][1]:+.1f} mm",
            ]
            note = "下旋钮控制 X" if i <= 10 else "上旋钮控制 Y"
        elif j == 6:
            px, py, pz = a["xyz_mm"]
            phase = (
                "秤盘稳定承托"
                if end
                else "秤盘接触"
                if a["supported"]
                else "秤外桌面"
                if not a["picked_outside"]
                else "已松手"
                if not a["held"]
                else "向秤盘下降"
                if abs(px) < 1
                else "从侧门移入"
                if pz > 154
                else "拾起木块"
            )
            vals = ["木块中心高度", f"{pz:.1f} mm", "操作阶段", phase]
            travel = a["doors_mm"]["right_door_slide"]
            if not a["picked_outside"]:
                vals = [
                    "右侧门行程",
                    f"{travel:.1f} mm",
                    "操作阶段",
                    "玻璃门关闭"
                    if i <= 0
                    else "右侧门已打开"
                    if travel > 137.5
                    else "拉开右侧门",
                ]
            note = (
                "虚拟夹持 · 右侧放入" if a["picked_outside"] else "青色线标示右门边缘"
            )
        else:
            val = a["axial_mm"] if j == 2 else a["delta_mm"][2]
            vals = [
                "沿孔轴的偏差" if j == 2 else "距目标高度",
                f"{abs(val):.2f} mm",
                "接触状态",
                "已稳定支撑"
                if end
                else "已接触"
                if a["supported"]
                else "移动中"
                if a["held"]
                else "已释放",
            ]
            note = {2: "沿倾斜孔轴插入", 5: "对齐沉槽后放下", 6: "仅测试放置与支撑"}[j]
        for m in range(2):
            tx(x, 466 + m * 168, vals[2 * m], 24, dim)
            s = vals[2 * m + 1]
            tx(
                x,
                532 + m * 168,
                s,
                42 if s.isascii() or "圈" in s or "°" in s else 32,
                white,
                True,
            )
        tx(x, 814, note, 25, dim)
        d.line((x, 871, 1840, 871), line, 5)
        if i > 0:
            d.line((x, 871, x + int(300 * i / last), 871), accent, 5)
        tx(
            x,
            932,
            "判定通过" if end else "场景预览" if i < 0 else "任务进行中",
            26,
            accent,
            True,
        )
        for h, label in enumerate(
            ["开门", "旋盖", "插管", "取管", "调载物台", "放六孔板", "天平放物"]
        ):
            xx = 48 + h * 262
            tx(xx, 1034, f"0{h + 1}   " + label, 24, accent if j == h else dim, j == h)
        n = (
            44
            if i < 0
            else [3, 2, 3, 4, 6, 7, 3][j]
            + (36 if end else 16 if i == 0 else 22 if j == 0 and i == 13 else 0)
        )

        if j == 6 and i == 21:
            n += 30
        if j == 6 and i == 92:
            n += 15
        if j == 6 and 82.5 <= px <= 105.5 and a["held"]:
            d.rectangle((1524, 770, 1860, 851), fill="#132436")
            tx(x, 814, f"距右门玻璃  {travel - 53 - py - 10:.1f} mm", 25, accent)
        packet = im.tobytes()
        for _ in range(n):
            p.stdin.write(packet)
        total += n
p.stdin.close()
if p.wait():
    raise RuntimeError("FFmpeg failed")
print(total, out)
