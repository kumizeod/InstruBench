# 离心管 / Solarbio YA1030（闭盖）

- 入口：`YA1030.usdc`（OpenUSD 二进制，米制、Z-up，单文件自包含）
- 型号：Solarbio YA1030 5 mL 圆底连盖离心管，闭盖姿态（`HingedCapClosed`）
- 名义尺寸：管身外径 13.5 mm，含盖长度 56 mm（来源为厂家目录尺寸与图示拟合，非厂家 CAD）
- 物理：单动态刚体 `/Asset/Body`，质量 0.0015 kg（1.5 g，仿真设定），含 `RoundBottom` 与 `HingedCapClosed` 两个碰撞网格；默认非运动学
- 外观：浅蓝灰色显示色，材质路径 `/Asset/PP`
- 来源：`CT_G165R_YA1030/Tube/YA1030.usdc`
- 说明：圆底管没有管架/孔座时在重力下会自然倾倒；开盖版 YA1030 模型不在本包内
