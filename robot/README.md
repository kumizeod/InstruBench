# 机器人模型

- [Franka FR3 V2 + BrainCo Revo 2](fr3v2_revo2/README.md) 提供 Isaac Sim 5.1 左右手组合 USD 和 URDF。
- 原有 xMate SR5 + RG75-300 组合见下文。

## xMate SR5 + RG75-300 hand

珞石 xMate SR5 六轴机械臂 + 钧舵 RG75-300 夹爪（含 40×18×12 mm 照片重建黑色直指）的 Isaac Sim 6.1 组合资产。

- USD 入口：`sr5_rg75/usd/xMateSR5_RG75/xMateSR5_RG75.usda`
  - 加载时选择物理变体 `physx`
  - 组合体共 8 自由度：SR5 六轴 + RG75 双指直线关节
  - USD 目录自包含 payload、几何、材质和贴图
- URDF：`sr5_rg75/urdf/xMateSR5_RG75.urdf`
  - 相对网格路径依赖 `sr5/` 与 `rg75/`，已按原目录结构收入本目录
- 参数：`rg75_photo_fingers.json`
- 来源与限制：`sr5/README.md`、`rg75/README.md`
- 上游 Apache-2.0 许可：`sr5/source/LICENSE`、`rg75/source/LICENSE`
