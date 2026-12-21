# 三级工具评测使用指南 · Isaac Sim 5.1

[返回项目首页](../README.md)

在仓库根目录使用安装了 Isaac Sim 5.1、NumPy 和 SciPy 的 Python 3.11 环境。任务编号与机构说明见[家庭与工业六任务](DOMAINS.md)。每次实验请选用新的输出目录。

```bash
python -m tool_eval run --task H02 --level 1 --tool key --headless --out records/H02/L1
python -m tool_eval run --task H02 --level 2 --tool key --headless --out records/H02/L2
```

## 三层的控制与判定

| 层 | 输入与控制 | 条件 | 重点 |
|---|---|---|---|
| 1 功能性 | 标称工具、目标、槽位等特权几何，固定 IK 与关节位置控制 | standard | GSR、CSR、SR |
| 2 鲁棒性 | 同一标称控制器，命令端一次只注入一种扰动 | P1、P2、P3 | 各条件 SR、总体 SR、最低 SR、碰撞率 |
| 3 自主 | 仅开放传感器、任务文本和本体状态，Agent 输出关节目标 | standard | 仅定义接口，尚无真实 Agent 结果 |

同一套 scoring.evaluate 分层调用。GSR 为 G/N，CSR 为 S/G，SR 为 S/N，碰撞率为 H/N。每个条件等量配对，一次试验多次禁碰仍只计一次。N 保留失败，G 保留夹稳后掉落。G=0 时 CSR 未定义。单条件时 Worst SR 沿用 N/A。多条件时取最低 SR。Time 和 Path 只取所有参评工具共同成功场景的模拟时长及夹爪基座累计平移的中位数，交集为空均为 N/A。没有跨层加权。每个目录只有一层，旧 CSV 无层号，请勿手拼多层 CSV。缺测拒绝完整评分。status=ok 仅表示到达终态，只有 Outcome.success 同时通过夹持、目标、碰撞和违规条件才计入 S。

## 扰动和记录

[基础配置](configs/bench.json) 与 [任务参数](domains.py) 定义扰动。P1 是抓取位置偏移，P2 是抓取角度偏移，P3 是就位位置偏移。每次只施加一项。

固定种子 3107。决定扰动的键只有种子、条件、编号，工具名和执行顺序不参与。nominal 先生成关键点，命令层按阶段插值误差，不读取物体状态、裁判或传感器修正轨迹。关节驱动仍会跟踪下发的目标。以 --config 覆盖默认 JSON 的顶层项，嵌套对象须完整提供。修改幅度用 magnitudes，方向列表用 directions，坐标系用 frame。不同层保持配置一致。

- config.json、metadata.json、version.json、plan.csv 记录冻结配置、散列、版本和执行顺序。samples.json 保存每次计划扰动。
- events.jsonl 内 measured 保存抓取和就位时夹爪基座相对标称指令的误差、工具实测位姿和初始夹偏。逐步轨迹含关节目标、实测关节、offset、slip、接触力和违规。初始夹持锚点不存在时滑移未定义。
- log.csv 沿用原格式。results.csv、results.json 和 report.md 提供七项结果及分条件统计，condition_sr_pct 存放各条件百分比。每次只复算单个目录。
- audit_levels 用配对 L1 实测位姿消除共同跟踪误差，计算带符号世界偏差及其在计划方向上的投影。核验样本一致、另一阶段的检查点关节指令未改动和回放得分相符。此诊断要求两层都运行到对应检查点，不能用缺检查点的记录补零。轨迹回放复核窗口和事件，不重复求解动力学。

## 扩展方法


**新增任务**　可参考 [Bench](domains.py) 和 [Task](levels.py) 实现适配器，以 `--adapter 模块名:类名` 加载无参工厂。

**新增工具**　使用 `--config` 指定包含 tools 的 JSON。每个工具提供 mass、com、inertia，默认生成手柄和直杆。自定义 asset 需要提供以米为单位、以夹柄为原点且带碰撞形状的 USD，路径相对于仓库根目录。模型应设置默认根，不能包含额外刚体或关节。

**新增 Agent**　[agent.py](agent.py) 定义 Observation、Action、Agent、Environment 及 rollout。策略工厂无参构造，reset() 后重复调用 act(obs)，返回 Action(joint_targets=...)。输入只含任务文本、本体关节、可选 RGB 字节及尺寸、深度字节与六轴力觉，不传入环境句柄、真值、分割、接触事件或评判状态。动作须与关节限位同维、有限且不越界。可信适配器负责传感器来源和动作限位，接口白名单不等于恶意代码沙箱。

```bash
python -m tool_eval run --level 3 --adapter my_task:MyTask --task MyTask --tool my_tool --agent my_agent:Policy
```
