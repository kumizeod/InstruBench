# 三级工具评测使用指南

请在项目根目录执行。安装环境见 [Ubuntu 与 Isaac Sim 5.1](UBUNTU51.md)。推荐使用三层统一入口 `python -m tool_eval run`。旧入口 `python -m tool_eval.run` 专供复现早期邻管试点和故障注入。旧入口的邻管布置、姿态容差基准和编号抖动均保留，旧数据不能直接合入新协议。

## 快速运行

每次运行创建新目录。下面的路径可以自行修改。省略 --out 时使用带 Level 和 UTC 时间的目录。两个批次请用相同 case 编号，以便复核位姿。

```bash
conda activate labsim
python -m unittest tool_eval.test_eval tool_eval.test_physical tool_eval.test_levels
python -m tool_eval run --task T03-out --level 1 --tool fork --case-id 01 --gui
python -m tool_eval run --task T03-out --level 1 --tools fork wide --num-trials 1 --headless --out records/demo1
python -m tool_eval run --task T03-out --level 2 --tools fork wide --num-trials 1 --headless --out records/demo2
python -m tool_eval score records/demo2/plan.csv records/demo2/log.csv --output records/recomputed.csv
cmp records/demo2/results.csv records/recomputed.csv
python -m tool_eval.replay records/demo2
python -m tool_eval.audit_levels records/demo2 records/demo1
```

独立安装版可以用对应的 python.sh 替换 python。单工具批量可改用 `--tool fork --num-trials 5`。Level 1 每把工具共 5 次，Level 2 每把工具共 15 次。编号表示重复试次，默认标准场景不随编号变化。扰动从配置中的候选集有放回抽样，重复编号以外也可能抽到相同扰动。不能把重复场景当成独立的几何覆盖。

## 三层的控制与判定

| 层 | 输入与控制 | 条件 | 重点 |
|---|---|---|---|
| 1 功能性 | 标称工具、目标、孔轴等特权几何，固定 IK 与关节位置控制 | standard | GSR、CSR、SR |
| 2 鲁棒性 | 同一标称控制器，命令端一次只注入一种扰动 | P1、P2、P3 | 各条件 SR、总体 SR、最低 SR、碰撞率 |
| 3 自主 | 仅开放传感器、任务文本和本体状态，Agent 输出关节目标 | standard | 仅定义接口，尚无真实 Agent 结果 |

同一套 scoring.evaluate 分层调用。GSR 为 G/N，CSR 为 S/G，SR 为 S/N，碰撞率为 H/N。每个条件等量配对，一次试验多次禁碰仍只计一次。N 保留失败，G 保留夹稳后掉落。G=0 时 CSR 未定义。单条件时 Worst SR 沿用 N/A。多条件时取最低 SR。Time 和 Path 只取所有参评工具共同成功场景的模拟时长及夹爪基座累计平移的中位数，交集为空均为 N/A。没有跨层加权。每个目录只有一层，旧 CSV 无层号，请勿手拼多层 CSV。缺测拒绝完整评分。status=ok 仅表示到达终态，只有 Outcome.success 同时通过夹持、目标、碰撞和违规条件才计入 S。

T03 适配器使用双邻管固定场景。配置 layout 仅供任务侧选择静态布置。新入口将夹柄初始随机偏移固定为零。没有改变接触、时间、摩擦和禁碰阈值。Grasp Offset 是工具相对夹爪的位姿与标称值之差。首次脱离支架并具备双指有效接触时锁定实测位姿，Grasp Slip 从此相对该位姿计算，不逐帧重设。对滑移应用原有 3 mm、0.07 rad 的容差，仍需双指各 0.4 N 并连续无承托 0.25 s。夹偏本身不否决 G。该定义不会捕捉锚点之前已经发生的滑动。

## 扰动和记录

[默认配置](configs/t03.json) 中的扰动均为 provisional。方向在各自坐标系内归一化，平移单位米，旋转为旋转向量、单位弧度。frames 为局部到世界的 xyzw 四元数，world 为单位系，task 为绕 Y 转 30°，grasp 为标称夹爪朝向。接口支持一般三维向量，当前 SR5 竖腕 IK 仅执行绕世界 Z 的旋转，其他旋转显式报错。

| 编号 | 默认幅度和方向 | 注入范围 | 读取实际偏差 |
|---|---|---|---|
| P1 | 世界 X 正负 4 mm | 接近夹持点至提起，在转运中退回标称命令 | 闭合末步 432 |
| P2 | 世界 Z 正负 0.05 rad | 与 P1 同时段，仅转腕 | 闭合末步 432 |
| P3 | 任务 X 正负 3 mm | 接近目标时逐步加入，拔出期间持续 | 就位末步 1978 |

固定种子 3107。决定扰动的键只有种子、条件、编号，工具名和执行顺序不参与。nominal 先生成关键点，命令层按阶段插值误差，不读取物体状态、裁判或传感器修正轨迹。关节驱动仍会跟踪下发的目标。以 --config 覆盖默认 JSON 的顶层项，嵌套对象须完整提供。修改幅度用 magnitudes，方向列表用 directions，坐标系用 frame。不同层保持配置一致。

- config.json、metadata.json、version.json、plan.csv 记录冻结配置、散列、版本和执行顺序。samples.json 保存每次计划扰动。
- events.jsonl 内 measured 保存抓取和就位时夹爪基座相对标称指令的误差、工具实测位姿和初始夹偏。逐步轨迹含关节目标、实测关节、offset、slip、接触力和违规。初始夹持锚点不存在时滑移未定义。
- log.csv 沿用原格式。results.csv、results.json 和 report.md 提供七项结果及分条件统计，condition_sr_pct 存放各条件百分比。每次只复算单个目录。
- audit_levels 用配对 L1 实测位姿消除共同跟踪误差，计算带符号世界偏差及其在计划方向上的投影。核验样本一致、另一阶段的检查点关节指令未改动和回放得分相符。此诊断要求两层都运行到对应检查点，不能用缺检查点的记录补零。轨迹回放复核窗口和事件，不重复求解动力学。

## 扩展方法

**新增任务**　在自己的模块实现 [Task 接口](levels.py)，参照 [Extraction](extraction.py)。设置 task 字符串、config 默认 JSON 的 Path 和 assets 资产目录元组。用 `--adapter my_task:MyTask --task MyTask` 指定无参工厂。模块导入时不要提前加载 Kit。run(app,c,key,folder,mode,gui,noise) 负责调用场景、控制和裁判，返回 Outcome 与包含 reason 的事件字典。key 依次为任务、工具、条件、编号。以 [episode51](episode51.py) 为原始记录示例，向 Trial 输入逐步布尔观测、禁碰对和参考点。新任务独立定义成功几何与允许接触。复用 replay 还需产出相同的轨迹字段和参考块监测，其他传感器应实现对应的读数复核。统一评分只依赖 plan 和 log。离线第二任务示例见 [测试](test_levels.py)。

**新增工具**　在 tools 中复制一份 fork，改变名称、gap、mass、com 和 inertia。用 geometry 子项配置 tines 和手柄等尺寸，白名单见 extraction.py。不同拓扑可用 asset 指向仓库相对 USD 路径替代内置叉体。模型需要以米为单位、默认根、夹柄原点、物理碰撞形状，不能含额外刚体和关节。由 tools51 统一加独立刚体和物性。资产须匹配夹具与任务工作端坐标，异形操作方式仍需另写对应控制适配。工具配置不允许覆盖判定规则。外部模型仅提供入口，本轮只实测两把内置叉。

**新增 Agent**　[agent.py](agent.py) 定义 Observation、Action、Agent、Environment 及 rollout。策略工厂无参构造，reset() 后重复调用 act(obs)，返回 Action(joint_targets=...)。输入只含任务文本、本体关节、可选 RGB 字节及尺寸、深度字节与六轴力觉，不传入环境句柄、真值、分割、接触事件或评判状态。动作须与关节限位同维、有限且不越界。可信适配器负责传感器来源和动作限位，接口白名单不等于恶意代码沙箱。

```bash
python -m tool_eval run --level 3 --adapter my_task:MyTask --task MyTask --tool my_tool --agent my_agent:Policy
```

这是扩展命令模板。适配器另提供 environment(app,c,key,folder,gui) 上下文管理器，返回实现 observe、step、finish 的环境。step 在内部推进物理、记录 Trial 并返回是否结束，finish 返回 Outcome 和事件。无有效观测时必须拒评。当前 T03 没有接入公共相机适配器，直接指定 Level 3 会明确停止，不会改用特权控制器。尚未训练、加载或在仿真中验证自主策略。

## 参考实现

参考 [ManiSkill 的 evaluate 和 get_info](https://github.com/mani-skill/ManiSkill/blob/main/mani_skill/envs/sapien_env.py)、[robosuite ToolHang](https://github.com/ARISE-Initiative/robosuite/blob/master/robosuite/environments/manipulation/tool_hang.py) 将任务判定同采集拆开。参考 [robomimic rollout](https://github.com/ARISE-Initiative/robomimic/blob/master/robomimic/utils/train_utils.py) 分离策略和统计，并借鉴 [Isaac Lab EventManager](https://github.com/isaac-sim/IsaacLab/blob/main/source/isaaclab/isaaclab/managers/event_manager.py) 与 [The Colosseum VariationsManager](https://github.com/robot-colosseum/robot-colosseum/blob/main/colosseum/variations/manager.py) 按阶段和因子组织注入。关节动作接口对照 [Isaac Sim 5.1 Articulation Controller](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/robot_simulation/articulation_controller.html)。
