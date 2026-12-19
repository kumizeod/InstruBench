# InstruBench 工具评测

**新入口**　请先读[三级评测使用指南](LEVELS.md)及[本机实测结果](LEVEL_RESULTS.md)。统一入口为 `python -m tool_eval run`。下文四种邻管布置仅用于复现旧实验。

适用对象为原二指夹爪夹持的独立工具。每行评估一件冻结工具在一个任务方向上的表现。工具生成、筛选成本另记。评分仅依赖 Python 3.11 标准库，采集接口面向 Ubuntu 上的 Isaac Sim 5.1，使用 NumPy 后端和米制场景。现有根目录的几何评测脚本保持独立。

## 复算示例

在仓库根目录执行。输出文件和演示目录必须是新路径，防止覆盖记录。

```bash
python3 -m unittest tool_eval.test_eval
python3 -m tool_eval demo --export records/example
python3 -m tool_eval score records/example/plan.csv records/example/log.csv --output records/check.csv
cmp records/example/results.csv records/check.csv
```

演示生成 80 条**合成**试次。四种工况依次成功 18、17、16、15 次，各 20 次。每种各有一次没夹稳、一次达成目标却触发禁碰。时间和路径为构造的测试值。

```text
T03-out / synthetic
Tool Evaluation Result
──────────────────────────────
GSR                95.00 %
CSR                86.84 %
SR                 82.50 %
Worst SR           75.00 %
Time               12.40 s
Path Length         0.48 m
Collision Rate      5.00 %
──────────────────────────────
N=80  G=76  S=66  H=4  common=66/80
```

## 评分口径

先冻结任务、工具和配对计划。N 为计划试次数，G 为通过初始持稳的次数，S 为全程合格次数，H 为发生过至少一次禁碰的试次数。按同一任务方向内的 SR 比较，保留七个原单位指标。

|指标|算法|
|---|---|
|GSR ↑|100 × G/N。撤去工具支撑且夹持合格连续达到持稳窗口后记入 G。后续掉落保留 G，整次失败。|
|CSR ↑|100 × S/G。G 为零时未定义。|
|SR ↑|100 × S/N。初始持稳通过，终态持续达标，时限内完成，无禁碰和违规且状态为 ok。失败、超时、中止、崩溃都保留在 N 中。|
|Worst SR ↑|预注册工况 SR 的最小值。只有一个工况时未定义。结果 CSV 列出所有并列最差工况和各工况的 [成功数, 总数]。|
|Time ↓|共同成功场景中完成时间的中位数。仿真秒数从统一起始指令计到最终确认，含接近、夹持、重试和保持。最后一个允许步完成算按时。|
|Path Length ↓|同一组场景中各次累计平移路程的中位数。每物理步累加同一夹爪基座参考点在世界系的三维欧氏距离，单位米。纯旋转不计平移以外的角行程。|
|Collision Rate ↓|100 × H/N。同一试次多次、多对禁碰只计一次，且该试次不能计入 S。|

共同成功按同一任务内所有参评工具的 (condition, case_id) 成功集合求交集。单工具时取自己的成功场景，空集时两项均未定义。报告 common_n/N，改变参评工具集合会改变交集。未定义值在终端显示 N/A，在 CSV 留空。保存完整精度，仅在终端格式化两位小数。

### 输入文件

```csv
task,tool,condition,case_id
T03-out,A,empty,01
```

```csv
task,tool,condition,case_id,grip,goal,collision,violation,status,time_s,path_m
T03-out,A,empty,01,1,1,0,0,ok,12.4,0.48
```

- 表头与列序固定，UTF-8。按前四列唯一配对，所有工具共享相同条件和场景编号，各条件样本数相同。日志缺行、多行、重复或字段非法将拒绝计分。
- 四个标志使用 0 或 1。grip 和 goal 是通过持续窗口后的结果。collision 和 violation 是全程锁存标志。status 为 ok、timeout、abort、crash。失败试次也须保留实际时间、路径和碰撞观测。采集缺失时中止核查，不能将未知碰撞填零。导入已有日志时，采集端负责按冻结任务卡判定窗口和时限。
- T03-out 正式方案按 empty、left、right、both 四种邻孔占用各 20 个场景。用同一编号复现对应初态，提前随机化执行顺序。计划首行起即为采集顺序。冻结控制器、适配预算、指垫、力限、频率、阈值、支撑与碰撞规则。保留计划、工具及场景版本和标定记录。

## Ubuntu 与 Isaac Sim 5.1

选择实际安装的 **5.1** 的 Python。独立版可按以下方式做无界面传感器检查，pip 版在对应环境中用 python 运行同一脚本。

```bash
ISAAC_PY="$HOME/isaacsim/python.sh"
"$ISAAC_PY" tool_eval/smoke_isaac51.py
```

该脚本启动 SimulationApp，让立方体自由下落，把地面临时列为禁碰对象，检查自由落体阶段、路径、接触和超时。通过时输出 `InstruBench physics smoke PASS`。该检查不需要机器人资产，也不验证 T03 性能。仓库中的 [CT-G165R](../instruments/ct-g165r/) 可提供仪器场景。接入前应另行确认机器人和工具资产兼容 5.1。

### 实验驱动接入

在启动 SimulationApp 后创建 World 和各个视图。以下示意如何对接自己的控制器，变量由具体场景提供。不要在回调里额外推进时间。

```python
from tool_eval.isaac51 import (
    Sampler, add_contact_view, collect, forces_n, held_by_fingers, relative_pose,
)
from tool_eval.trial import Rules, t03_out

# 在 world.reset() 前注册。每个标签须和过滤器顺序一致。
pads = add_contact_view(world, "pads", tool_body, [left_pad, right_pad])
wall = add_contact_view(world, "wall", tool_body, [wall_collider])

def start_case(key):
    reset_to_case(key)  # 复位、稳定，夹爪尚未闭合，工具有支撑
    rules = Rules(**card["timing_and_collision"])
    sampler = Sampler(world, gripper_base, {("tool->wall",): wall}, rules)

    def observe():
        held = held_by_fingers(
            relative_pose(gripper_base, pads), card["nominal_pose"],
            forces_n(pads, sampler.dt, 2), **card["grip_limits"],
        )
        return dict(unsupported=tool_support_removed(), held=held,
                    goal=t03_out(**tube_observation()), violation=rule_broken())

    return sampler, controller_action, observe

collect("plan.csv", "log.csv", "events.jsonl", start_case)
```

- 每次开始时保存夹爪位置。controller_action(step_index) 在步前发送动作，observe() 在步后提供布尔值。每步只调用一次 world.step(render=False)。以物理步长计时，拒绝跳步、重复采样和变步长。适用于仓库 CT-G165R 使用的 480 Hz 物理步长与 60 Hz 渲染设置。若用图形界面，仍须每物理步采样。
- Rules 要求显式给定 grip_s、goal_s、timeout_s、force_n，可选 contact_steps 默认为 1。时限须为整步。先确认夹持，从下一步起累计目标窗口。重试不重置时钟。已确认夹持后重新受支撑或失去夹持会锁存违规。可在 observe 中传 stop="abort" 或 "crash" 结束有完整遥测的试次。进程断电等缺失数据保留为未完成，评分器会拒绝缺行。
- nominal_pose 为工具相对夹爪的标定位姿 (xyz, wxyz)，grip_limits 给出 min_n、tolerance_m 和 tolerance_rad。两指与工具的接触力均须过阈值，相对位移和转角须在容差内。unsupported 表示工具初始支撑已撤除，正常任务接触不算重新支撑。
- T03-out 的 tube_observation 传入 tube_vertices（包含管盖的保守外包顶点）、hole_origin、outward（孔口外向单位法线）、clearance_m、lower、upper，均按世界系米制定义。全部顶点须越过孔口安全平面并进入检查框。另须从传感数据确认 correct_tube、controlled、no_external_support。错管、掉管、干预等用 violation 锁存。只测取出，无放置步骤。
- 示例仅示范墙面一对。正式实验须覆盖夹爪、工具和目标管涉及的全部禁碰对，排除正常夹持、导向与允许支撑。每个视图使用一个源碰撞形状和精确目标路径。按物理 dt 将冲量换算为法向合力，按物体对分别要求力的模连续达到阈值。事件文件记录触发时刻、对象和力。若是分阶段允许接触或复合碰撞体，先在任务侧分区和过滤，再向 Trial.step 提供完整的逐对读数。矩阵全零也可能是路径配置错误，应逐对做已知接触与非接触校验。

## 源码参考与本项目选择

- [ManiSkill 的 evaluate 与 get_info](https://github.com/mani-skill/ManiSkill/blob/main/mani_skill/envs/sapien_env.py) 和 [轨迹记录](https://github.com/mani-skill/ManiSkill/blob/main/mani_skill/utils/wrappers/record.py) 将任务状态判定与轨迹记录分开。这里也将逐步判定、试次日志和离线统计分开。
- [robosuite ToolHang](https://github.com/ARISE-Initiative/robosuite/blob/master/robosuite/environments/manipulation/tool_hang.py) 把任务成功拆成可检查的几何和接触条件。[robomimic rollout](https://github.com/ARISE-Initiative/robomimic/blob/master/robomimic/utils/train_utils.py) 分别记录整题和子任务成功。这两点用于设计持稳与终态检查。
- [VLMgineer 多次运行汇总](https://github.com/vlmgineer/vlmgineer/blob/main/scripts/run_benchmark.py) 展示按任务保存各次运行和汇总的组织方式。本评测保留所有计划试次。
- [NVIDIA Isaac Sim 5.1 接触示例](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/python_scripting/environment_setup.html) 和 [RigidPrim API](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.core.prims/docs/index.html) 是采集接口依据。

七项指标组合、共同成功交集、禁碰否决和最差工况的具体口径由 InstruBench 自行定义。以上项目提供实现思路。所有物理阈值均需针对工装独立标定。

## 真实物理试点

参见 [Ubuntu 5.1 运行说明](UBUNTU51.md) 和 [实测结果与已知局限](PILOT.md)。开发版的任务驱动在 run.py，试次判定仍复用 Trial，指标仍复用 evaluate。复合碰撞体使用逐物理步的 PhysX 报告，独立落块测试使用 RigidPrim 的过滤力矩阵。两条路径分别验证。可用 replay.py 复核原始逐步观测到试次和指标的计算。

[家庭与工业六任务运行指南](DOMAINS.md) 包括裸夹爪对照、两层仿真和第三层接口。
