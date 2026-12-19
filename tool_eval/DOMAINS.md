# 家庭与工业受限空间工具评测

两组各三项，复用 Lab 的 SR5、RG75、独立刚体工具、Trial、配对计划和七项评分。以受限空间为共同实验条件，使用可替换的桌面机构。目标是验证夹爪无法直接触及的操作。没有模拟完整住宅、工厂，或测量常见商品的真实开槽尺寸。

| ID | 用途 | 运动模型 | 连续保持 0.35 s 的目标 |
|---|---|---|---|
| H02 | 拉开收纳盒内滑盖 | 夹持细杆伸到拉钉后方，沿导轨拉动 | 负 X 方向至少 32 mm |
| H04 | 将落入缝隙的垫圈拨到回收区 | 自由刚体，16 段环形碰撞体，接触底板 | 垫圈中心向负 X 移动至少 35 mm |
| H07 | 按住深孔复位按钮 | 弹簧回位 | 下压至少 5 mm |
| I02 | 转动槽头凸轮锁 | 一字槽两侧传力，转动副 | 正向至少 0.70 rad，未模拟螺纹 |
| I03 | 压入带导向的定位销 | 受弹簧阻力的直线副 | 下压至少 10 mm，未模拟材料过盈 |
| I07 | 推送轴承滑座到位 | 沿导轨正向滑移 | 正 X 方向至少 36 mm，未评估轴承内部转动 |

标签及目标见 [domains.json](configs/domains.json)。H、I 编号保留早期方案中相近的操作位置。所有任务须有工具与目标的实际接触，持续夹持工具、无违规及禁碰。滑盖和滑座是带阻尼的被动滑轨，导向目标关闭重力以近似平衡机构。垫圈和工具受重力。几何与控制器只读标称参数，不写目标位姿。当前测试工具 key 的工作段长 87 mm、截面 6 × 3.5 mm，手柄中心到端部 105 mm。测试工具通过夹指接触提起，未焊接。所有参数暂用于开发。

## 为什么裸夹爪够不到

外壳封住两端、侧面和下方，唯一入口的窄边为 9 mm，通道长 30 mm，目标最高点位于面板下 34 mm。RG75 的 collision_2 凸包中有直径 12 mm 的内切球，距该球心最远的顶点约 15.43 mm。无论刚性指尖如何转动，球心均无法穿过 9 mm 入口。球心还在外侧时，指尖任何顶点都无法够到 34 mm 深的目标。此结论限于默认刚性指尖、固定外壳、禁止穿透、指尖直接操作、不借用环境物体的条件。更换资产或尺寸必须重查。

独立裸夹爪试次移除工具和支架，夹爪闭到每侧 1 mm，平移到一根指尖对准槽中心，向目标深度继续下探。若护板触发禁碰立即停止。裸夹爪可触目标，不要求持工具。check_suite 直接检查逐步接触流、机构进度和护板事件，要求指垫碰护板达到 0.15 N 连续两步、没有目标接触且未达目标。bare/log.csv 仅复用内部记录格式，夹持标志不参与对照结论，裸夹爪不进入工具分母。实际只测一个居中接近轨迹。几何约束与探测结果不能外推到所有家庭和工业物品。

## 使用方法

从项目根目录执行，每次使用新输出目录。批量运行建议单个 Kit 进程。

```bash
conda activate labsim
python -m tool_eval run --level 1 --task H02 --tool key --gui
python -m tool_eval run --level 2 --task I02 --tool key --headless
python -m tool_eval.suite --out records/domains
python -m tool_eval.check_suite records/domains
python -m tool_eval.replay records/domains/I02/L2
python -m unittest tool_eval.test_eval tool_eval.test_physical tool_eval.test_levels tool_eval.test_domains
```

suite 默认每任务执行一次 bare、一次 L1、三次 L2，共 30 次。用 --tasks H02 I02 或 --groups bare L1 选择子集。check_suite 需要完整的六任务。原有 T03-out 命令不变。自定义工具用 --config 指向包含 tools 的 JSON，模型需符合 [工具坐标及资产约定](LEVELS.md)，并与控制器的手柄和工作端一致。

- Level 1 使用标称任务几何、竖腕逆解和 480 Hz 关节指令。原有双侧接触、夹偏和滑移判据保留。
- Level 2 在相同轨迹上分别施加 P1 世界 X ±4 mm、P2 世界 Z ±0.05 rad、P3 世界 Y ±1 mm。P3 根据槽宽设置，三类不叠加，种子 3107。各任务按层独立评分。结果 JSON 中的 condition_sr_pct 是分项成功率。原始轨迹用于审核实际位姿变化。
- Level 3 模板为 `python -m tool_eval run --level 3 --task H02 --tool key --agent my_agent:Policy`。需自行提供策略工厂。六个新任务的接口只传任务文本和关节位置，按关节限位校验 Action。未连接相机、力传感器，未实跑 Level 3。不提供特权控制回退。Agent 在同进程运行，只适用于可信代码。

## 资产和许可

六件可动部件引用了 [bd_warehouse 0.4.0](https://pypi.org/project/bd-warehouse/0.4.0/) 的开源参数模型。H02 内六角螺钉作拉钉、H04 平垫圈、H07 圆头件作按钮帽、I02 一字头件作转轴、I03 六角头件作销、I07 深沟球轴承。外壳、滑轨、槽头传力面、回位与评分机构为本项目建模。CAD 用于显示，动力学使用独立的盒体或分段凸体近似，配套硬件目录含 [源参数及导出器](hardware/export.py)、[许可](hardware/LICENSE)。无需另装 CAD 库即可运行评测。以下命令可在独立 Python 3.11 环境重新生成网格并复核夹指。

```bash
python -m pip install bd_warehouse==0.4.0 usd-core scipy
python tool_eval/hardware/export.py
python tool_eval/hardware/access.py
```
