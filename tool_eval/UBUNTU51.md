# Ubuntu 运行与 T03-out 物理验证

## 环境与命令

实测环境为 Ubuntu 22.04.5 LTS、RTX 5090、驱动 580.178.04、Python 3.11.18、Isaac Sim 5.1.0.0。使用已有 5.1 环境，不要混用 6.x 的 Python 包。独立安装可设置 PY 指向安装根目录中的 python.sh，确保其 Python 环境有 NumPy 和 SciPy。新建 pip 环境时先按 [5.1 安装说明](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_python.html) 安装同版本和驱动依赖。请从本仓库根目录运行，输出目录必须尚不存在。带数据包的副本已含 records，重新运行时请把下方所有 records/ 统一换成新目录名，复核已交付数据时只执行 validate 和 replay。

```bash
conda activate labsim
PY=python
# 独立安装版改用 PY="$HOME/isaacsim/python.sh"
"$PY" -m unittest tool_eval.test_eval tool_eval.test_physical
"$PY" -m tool_eval demo
"$PY" tool_eval/smoke_isaac51.py

# 单次可视化。去掉 --gui 即为无界面
"$PY" -m tool_eval.run --task T03-out --tool fork --condition both --case-id 01 --gui --out records/gui
# 单工具小样本与多工具配对
"$PY" -m tool_eval.run --tool fork --all-conditions --num-trials 1 --headless --out records/single
"$PY" -m tool_eval.run --tools fork wide --all-conditions --num-trials 1 --headless --out records/pilot
# 独立负例，含一次故意丢弃传感器读数的试次
"$PY" -m tool_eval.run --validation --out records/controls
"$PY" -m tool_eval.validate records/pilot records/controls
# 两层复算
"$PY" -m tool_eval.replay records/pilot
"$PY" -m tool_eval score records/pilot/plan.csv records/pilot/log.csv --output records/check.csv
cmp records/pilot/results.csv records/check.csv
```

每工况 20 个配对场景的接口为 `"$PY" -m tool_eval.run --tools fork wide --all-conditions --num-trials 20 --headless --out records/dev80`。这将运行 160 次，须先完成工具与传感器标定、安全范围和控制适配预算注册。此命令仅说明批处理接口。禁止把测试叉当作正式工具或把试点当作论文主表。

## 物理链路和公平性

- scene51.py 只在匿名 USD 场景合成。基于 5.1 的 CT-G165R-5.1.usda，保留打开的原外盖和静止转子，内盖不参与。目标为转子 S04，邻管沿孔位编号分别 S05、S03。沿仪器本地 Z 旋转 −90° 安装。World 单位为米。目标孔口世界坐标约 (0.58114,0,0.21063)，外向轴约 (0.5,0,0.866025)。每次从 USD 读取孔位与朝向。采用配套 5 mL 管及其球底，管身和盖用 48 边凸包近似，避免 5.1 在原生圆柱与三角网格接触报告中出现无效面编号。未混用 consumables 的 13.5 mm 管或独立管架。
- 机器人来自 robot/sr5_rg75 下标注 6.1 的组合资产。选择 physx 变体，解实例化，按已知关节姿态在初始化阶段展开嵌套刚体世界变换，设置 resetXformStack，移动 articulation root 到 SR5 根节点，固定机器人基座。复用此前本机 SR5 竖直腕部逆解和重力补偿近似，关闭机器人各连杆重力。工具、管子和参考块受重力，工具与夹指、工具与管子均无固定约束。原资产的内部机器人接触与夹指安装处接触不作为任务禁碰。未验证整机自碰安全。
- 工具初始放在两根固定支柱上。空夹爪从上方接近，闭合后抬升，支柱原地保留。轨迹只下发关节目标。无工具位姿写入、吸附、外力夹持、预绑或直接控制管子。工具为自由刚体。测试叉的柄、偏置臂、叉齿和上挡片同属一个刚体。叉口 fork 为 12.95 mm、wide 为 15.4 mm。使用同一控制程序、限力、质量、质心、显式惯量和采样。两工具均不使用在线姿态真值反馈或试次内调参，适配预算为零。工具几何在开发中调过，不能用于盲测主表。
- 配置在 configs/t03.json，可用 --config 指定冻结副本。场景编号 01 为标称位姿，其余按 seed + case 产生同一夹柄 X 方向亚毫米偏移。配对按工况和编号，固定种子打乱执行顺序。物理求解可能有微小差别，保存每次重置后的实测值。各工况只改变邻管是否存在。增加新的工具几何需在 scene51.py 显式定义碰撞体并登记参数，当前工具表仅支持同族变体。
- 控制与传感器在 episode51.py 连接。每个物理步检查时间、索引、dt 和基座路径跳变。路径参考点固定在 rg75_gripper_base 原点。场景稳定阶段不计时，从第一次指令前记录初始坐标。GUI 只补渲染。采集每步包含完整关节目标和实际关节位置，世界位姿四元数为 xyzw，配置 nominal 及 Isaac Core 输入为 wxyz。
- 接触由 contacts51.py 对每个物理步的原始法向冲量幅值求和再除以 dt，按对象类别对判阈值。与矩阵向量合力的模不同，避免相反法向抵消。记录触发步对应碰撞形状路径和类别对的力。左右指垫与工具、工具与指定管、各管与转子导向、夹取前支架承托、内部机构和隔离参考块与桌面是允许对。碰到其他管、仪器其他表面、工具碰转子、手指直接碰目标管等均进入禁碰检测。初始持稳后重新受支撑另锁存违规。复合碰撞形状的类别合并见 FORBIDDEN。事件力是合并力，路径为当步该类别对的报告实例。
- 监视器检查刚体报告 API、初态支撑、每步远离工作区的 50 g 参考块接触及有限值。采样故障不能默认为零，计划保留、写出 unscorable、拒绝整表评分。参考块证明回调存活，不能证明任意未触发碰撞对均已标定。负例 sensor 故意清空一个真实物理步的报告，单独验证失效保护。验证集故意有缺测，不用于七指标排名。

## 参数及判据（全部 provisional）

| 项目 | 开发设置 |
|---|---|
| 工具与碰撞 | 35 g，工具局部质心 (0,0,−15) mm，对角惯量 (52,58,12) × 10⁻⁶ kg·m²，盒体及半径 0.76 mm、轴长 21.5 mm 的胶囊体。偏置 93 mm。柄宽 24 mm，指垫和工具静摩擦 1.1、动摩擦 0.9、恢复系数 0。刚体材质组合与惯量待标定 |
| 物理 | CPU PhysX，重力 9.81 m/s²，物理和控制各 480 Hz，显示 60 Hz。机器人和动态刚体请求位置/速度迭代 32/8，工具、机器人和支架接触偏移 0.05 mm，管体 0.035 mm。5.1 的 TGS 对速度迭代超过 4 有行为变化告警，数值是请求值，非实测有效迭代 |
| 抓取 | 35 N 每指驱动上限，刚度 4000 N/m，阻尼 80 N·s/m，左右单指位置从 24 mm 到 8 mm。相对位置标称 (0,0,0.17525) m，四元数 (0,0,1,0)。两指各 ≥0.4 N，容差 3 mm、0.07 rad。初始工具离架抬升超过 2 mm 且无支撑，连续 0.25 s 后计 G |
| 时序 | 稳定 96 步，计时后 6 s 截止，终态连续 0.35 s。夹爪基座单步最大位移 6 mm，时钟容差 0.5 ms，检测跳帧与重复帧。随机种子 3107 |
| 终态 | 目标管的盖和管身各用保守包围棱柱，一共 16 个顶点。每个顶点均需沿孔轴越过孔口至少 2 mm，且进入世界系 x 570–650、y −25–25、z 222–320 mm 的检查框。工具接触力 ≥0.002 N、距管参考点 <170 mm，夹持有效且无其他承托。邻管偏移超过 2 mm 锁存违规 |
| 禁碰及失控 | 同一类别对连续 2 步达到 0.15 N 触发事件。碰撞按试次去重。通过持稳后失去工具或重新受支撑均违规。整管越过安全平面后，任一步工具接触不足或退回孔口下方均锁存失控。失控标志是严格的保守代理，短时卸载也会触发，诊断时须区分接触中断和真实掉落 |

其他固定尺寸、导向面与关节模型见 scene51.py 及哈希登记的源资产。配置中的驻留窗口、阈值和摩擦等不得按试次调整。修改配置或工具后重新冻结并使用新目录。测量夹指法向力、管盖尺寸及弹性、摩擦、工具惯性、铰链止点和接触噪声后再设计正式测试。试验不得据成功率自动降低阈值。

## 输出与验证边界

config.json、metadata.json、version.json 和 plan.csv 分别保存参数、SHA-256 指纹、运行版本和执行顺序。log.csv 兼容原格式，events.jsonl 含每次确认步、事件与失败原因。trajectories 保存逐步记录和初始状态。report.md 与 results.csv 为汇总。多工具时间与路径只取共同成功交集的中位数。replay 从原始采样的布尔观测、接触力和路径复算窗口、碰撞、结果及汇总，不做第二次动力学求解。重算整个 T03 判据还需读取姿态和几何。缺测或进程中断时保留现有计划与部分记录，不能将不完整试验发布为完整评分。有完整历史采样时，控制指令异常按 crash 记录，指令期间用户中断按 abort 记录，均保留在 N。第一步前无观测或真实进程被杀且缺失碰撞记录时仅可报告计划数，整表拒绝评分。

## 参考实现

- [ManiSkill 状态接口](https://github.com/mani-skill/ManiSkill/blob/main/mani_skill/envs/sapien_env.py) 和 [回合记录器](https://github.com/mani-skill/ManiSkill/blob/main/mani_skill/utils/wrappers/record.py) 支持分离读数、判据和记录。本实现用 Judge、Trial 和逐步日志分层。
- [ToolHang](https://github.com/ARISE-Initiative/robosuite/blob/master/robosuite/environments/manipulation/tool_hang.py) 联合接触与几何检查。这里把孔轴投影、检查框和受控接触同时作为条件。
- [robomimic](https://github.com/ARISE-Initiative/robomimic/blob/master/robomimic/utils/train_utils.py) 单列子任务与总体成功，[VLMgineer](https://github.com/vlmgineer/vlmgineer/blob/main/scripts/run_benchmark.py) 逐次保存并汇总运行。这里采用预注册配对计划及七项指标。
- [5.1 刚体与关节](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.core.prims/docs/index.html)、[World 与回调](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.core.api/docs/index.html)、[接触传感器](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/sensors/isaacsim_sensors_physics_contact.html)、[SimulationApp](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.simulation_app/docs/index.html) 用于核对接口、采样频率、接触报告和生命周期。
