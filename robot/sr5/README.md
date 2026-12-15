# xMate SR5 模型（对齐真机 XMS5-R800-W4G3B4C）

官方来源：[RokaeRobot/rokae_ros2](https://github.com/RokaeRobot/rokae_ros2)，固定提交 `d6a508c38513d4c39b2f10f14275d0e26df7fb43`。
官方文件为 `xMateSR5`（臂展 `400 + 400 = 800 mm`，全直立高度 `1.2315 m`，与实机 `XMS5-R800-W4G3B4C` 标定 `1.2273 m` 吻合）。

- `source/`：未修改的官方 `xMateSR5.urdf.xacro`、`materials.xacro`、14 份 Visual/Collision STL 及 Apache-2.0 LICENSE。
- `source.lock.json`：全部 17 个源文件的字节大小与 SHA-256 校验值。
- `urdf/xMateSR5.urdf`：经 `scripts/prepare_sr5.py` 展开生成的跨平台单臂 URDF（已为 `xMateSR5_base` 补齐正质量与惯量）。
- `../sr5_rg75/urdf/xMateSR5_RG75.urdf`：经 `scripts/prepare_sr5_rg75.py` 拼接钧舵 `RG75-300` 及 `40×18×12 mm` 实物照片直指的 8 自由度组合体 URDF。

## 在 Isaac Sim 6.1（如 5090 服务器）导出 USD

```bash
python3 scripts/prepare_sr5_rg75.py
"$ISAAC_SIM_ROOT/python.sh" scripts/import_sr5.py --with-rg75
```
