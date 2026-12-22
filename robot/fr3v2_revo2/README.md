# Franka FR3 V2 + BrainCo Revo 2 · Isaac Sim 5.1

| 组合 | Isaac Sim 5.1 入口 | 通用机器人描述 |
| --- | --- | --- |
| FR3 V2 + 右手 | [右手 USD](usd/fr3v2_revo2_right/fr3v2_revo2_right.usda) | [右手 URDF](urdf/fr3v2_revo2_right.urdf) |
| FR3 V2 + 左手 | [左手 USD](usd/fr3v2_revo2_left/fr3v2_revo2_left.usda) | [左手 URDF](urdf/fr3v2_revo2_left.urdf) |

在 Isaac Sim 5.1 中打开一个 USD 入口，保留同级 `configuration/` 子目录。默认选择 `Physics = PhysX`，米制、Z 轴向上、固定基座。URDF 使用相对路径，移动时请同时保留 `meshes/` 目录。两套组合独立使用，现有 SR5 + RG75 场景保持原样。

## 安装与控制

- 采用 Franka Desk 型号 Arm3Rv2 对应的 `fr3v2`。FR3 V2.1 另有模型。
- `revo2_mount` 将 `fr3v2_link8` 与左手或右手的 `hand_base_link` 固定连接。默认平移和旋转为零，未建模实物转接件。若已知转接件尺寸和安装方向，请修改 URDF 的该关节原点后重新导入。
- 机械臂 7 个主动关节，手部 6 个主动关节与 5 个随动关节，共 13 个独立控制量。手部控制拇指 metacarpal 和五指 proximal，distal 按上游 mimic 关系联动。按名称选择关节，勿将所有关节当作独立电机。腕部没有新增转动轴。
- 指尖 touch 几何与碰撞体不提供硬件触觉数据。模型未针对具体实物的摩擦、载荷或控制增益做标定。

## 来源与改动

- [Franka Robotics 官方模型](https://github.com/frankarobotics/franka_description/tree/7aeeddc449edf8d62b594f9e36a81da53e7796f9) 的 `robots/fr3v2/fr3v2.urdf.xacro` 使用 `hand=false`、`include_self_collision_geometry=false` 展开。移除空的 base 辅助坐标系，保留实体 link0 作为根。见 [Apache 2.0 许可](licenses/Franka-LICENSE) 与 [NOTICE](licenses/Franka-NOTICE)。
- [BrainCo 官方模型](https://github.com/BrainCoTech/revo2_description/tree/1ae4522df48e01e4471b7ea6cc67f85a042d289e) 提供左右手 URDF 与 STL。见 [Apache 2.0 许可](licenses/BrainCo-LICENSE)。
- 合并两套描述，增加固定连接，改用相对网格路径。网格文件内容保持上游原样。USD 由 Isaac Sim 5.1 URDF 导入器生成，启用固定基座、惯量及 mimic，关闭自身碰撞。导入时部分固定坐标系会被合并。

## 仿真检查

USD 的机械臂初态按关节 1–7 依次为 0、−40、0、−130、0、90、45 度，使第 4 和第 6 轴处于限位内。导入后调整了驱动阻尼、手指刚度和随动约束，供仿真启动使用。直接从 URDF 导入时请自行设置初态和驱动。

在 Isaac Sim 5.1 的 Python 环境下，从仓库根目录运行 `python robot/fr3v2_revo2/check_isaac51.py`。脚本依次检查两个组合的网格路径、关节名称、静止稳定性和五指弯曲联动，在内存中执行，不改写 USD。
