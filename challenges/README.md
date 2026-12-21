# 家庭与工业空爪挑战 · Isaac Sim 5.1

[返回项目首页](../README.md)

[三级动态评测](LEVELS.md) 支持标称功能、独立扰动和 RGB-D Agent。下文介绍原有的空爪接近录像。

SR5 搭配 RG75 二指夹爪，沿预设路径从上方接近目标。每个场景只测试一次直接下探。仿真以 480 Hz 采样，指垫与外壳的接触力连续两步达到 0.15 N 时停止，并记录是否触及目标。

|编号|任务意图|几何限制|
|---|---|---|
|H1|从沙发缝中取硬币|刚性坐垫间距 8 mm|
|H2|取出遥控器电池|电池与仓壁单侧间隙 1.05 mm|
|H3|按路由器复位键|开口宽 5 mm|
|I1|取出机床 T 形槽中的垫圈|槽口宽 9 mm|
|I2|松开沉孔内的一字螺钉|一字槽宽 1.6 mm|
|I3|拔出夹具定位销|单侧间隙 1 mm|

## 运行

在 Linux 图形桌面中，使用装有 Isaac Sim 5.1、NumPy、SciPy、OpenCV 的 Python 3.11，从仓库根目录执行。每次使用新的输出目录。

```bash
export PROBE_OUT="records/access-$(date +%Y%m%d-%H%M%S)"
python -m challenges.record
```

仅测试单项可运行 `TASKS=H2 python -m challenges.record`。结果在各场景的 result.json 和 trajectories 目录中。检查 touched、events 和接触路径。基线六项均先触碰外壳，未触及目标，日志中的 abort 表示触发了停止条件。剖面为显示用，碰撞体保持不变。

本组场景仅验证接近阶段。目标关闭重力，未建模软垫形变、螺纹、按键回弹或拔销阻力。该结果不能排除其他姿态和抓取策略。原有[三级评测台架](../tool_eval/DOMAINS.md)是独立实验，编号和评分规则不同。

可选的本地合成需要先录完对应组全部三项，并安装 Pillow、Noto Sans CJK、FFmpeg 或 imageio-ffmpeg。运行 `python -m challenges.compose Home` 或 `python -m challenges.compose Industry`。合成脚本仅适用于上述受阻基线。
