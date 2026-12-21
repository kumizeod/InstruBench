# InstruBench v0.1 实验室 · Isaac Sim 5.1

[返回项目首页](../README.md)

Isaac Sim 5.1 上的三台仪器、七项独立交互任务。当前用于核对动作接口、场景动力学和成功判据。参考策略直接使用仿真位姿及目标，成绩不能代表视觉模型或 SR5 机械臂的能力。

## 运行

在 Linux 上从仓库根目录进入 lab 目录。默认使用 ~/miniconda3/envs/labsim/bin/python，也可设置 LABSIM_PYTHON 指向安装了 Isaac Sim 5.1、NumPy、SciPy 的 Python 3.11。复用仓库 instruments 目录的三台仪器和 lab/assets 中的天平场景。无需重建 USD。

```bash
./run.sh --list
./run.sh --task door lid --gui
./run.sh --out results
./run.sh --policy check --seeds 0 5 --out regression
./run.sh --policy example_policy.py --task insert remove --seeds {0..11} --out rotor
./run.sh --policy gentle.py --task insert --seeds {0..11} --out low_release
```

默认无界面、运行参考策略。--gui 在仿真时显示策略执行过程，结束后关闭。--policy check 先运行参考策略再运行反例，任一参考失败或反例通过会触发异常。指定独立 --out 目录可保留各次结果。同路径下的同名记录会更新。

打开输出目录的 index.html 可离线切换策略、任务、种子并逐步回放数值。results.json 记录各回合，summary.json 给出每个任务的成功率、成功平均用时和任务等权平均成功率。每条轨迹记录初始观测和全部控制步的动作、观测、未满足条件、连续合格步数和奖励。可用 `python report.py regression` 从原始记录重新生成报告。包内 verified、slots、gentle 目录依次提供参考与反例对照、全孔位插拔及低位松手的记录。运行 `python combine.py` 可汇总全部回合并生成 index.html。运行 `python test_scores.py` 可离线复核评分，需 NumPy。

## 任务协议

每回合独立加载场景。策略 20 Hz，离心机物理 480 Hz，显微镜及天平 240 Hz。每项所有条件连续满足 6 个控制步即给 1 分并结束。超时记 0 分。位移单位为 mm，角度单位为度，旋盖用圈。时间为控制步数除以 20，不计重置。门键及内盖起点固定，重复种子用于检查复现。各任务等权，避免孔位数影响三台仪器之间的比较。

| ID | 初始条件与动作 | 成功判据 | 上限 |
|---|---|---|---|
| door | 外盖锁定，底排按键从左起 1 到 6，首击有效 | 第 4 键，Released，开角 1.5° 至 1.8° | 40 步 |
| lid | 外盖已开，内盖已紧。逆时针转动 | 距 3.5 圈小于 0.005 圈，距 7 mm 小于 0.05 mm，各采样升程与圈数乘 2 的最大差小于 0.05 mm | 100 步 |
| insert | 已夹住倾斜的管，沿孔轴退出 77 到 87 mm，切向偏移 4 到 8 mm | 松手，转子承托，轴向误差小于 1，径向误差小于 0.8，倾角偏差小于 2° | 60 步 |
| remove | 管已落座。首次移动时建立虚拟夹持 | 保持夹持，沿轴退出超过 64，管底高于 223，无接触 | 60 步 |
| stage | 空台，目标偏移幅度 X 为 6 到 17，Y 为 5 到 14，方向由种子决定 | 上下旋钮转角绝对值各超过 10°，实测两轴误差各小于 0.25 | 60 步 |
| plate | 六孔板已夹住，位于槽上方 20，带水平偏移 | 松手，槽肩承托，水平每轴误差小于 1，高度误差小于 0.2，倾角小于 0.3°，偏航小于 0.8° | 60 步 |
| pan | 三扇滑门初始关闭，20 mm、10 g 木块静置于右侧桌面，中心 X 180–200，Y 40–58，Z 10 | 从桌面拾取，夹持进入罩内，释放后仅由秤盘承托，水平中心距小于 15，高度误差小于 0.5，倾角小于 2° | 180 步 |

四项物体操作还要求速度低于 2 mm/s、角速度低于 3°/s。承托依据对应碰撞体的非零接触冲量，额外检查位置和速度。插拔孔位为 1 + seed % 12。插拔时外盖已开、内盖已移除，以便独立评测。管身和管帽的圆柱碰撞用 48 边凸包近似，保留球形底部，避免 Isaac Sim 5.1 原生圆柱与三角网格报告接触时出现面索引告警。

## 离心机 Level 3 三视角 RGB-D

在仓库根目录放置可导入的 `my_policy.py`，执行以下命令。每次指定新的输出目录，省略 `--task` 时运行全部四项离心机任务。显微镜和天平不使用这套机位。

```bash
./lab/run.sh --level 3 --task door lid insert remove --agent my_policy:Policy --out results-ct-l3
```

Isaac Sim 5.1 在每个控制步暂停物理推进，渲染三路图像。机位按实拍构图近似设置，未使用实机内外参标定。两个外部机位固定，分别从桌面后上方和前侧观察离心机。第三路模拟腕部近景，开门时面向操作面板，其他任务初始面向转子区域，虚拟夹持期间跟随夹持点，释放后保留最后机位。场景沿用虚拟夹持，没有实体机械臂和指尖遮挡。

策略每回合在独立 Python 进程中初始化，调用无参 `reset()`。每步 `act(obs)` 只收到 [三路 RGB-D](ct_level3/__init__.py)。每路包含 640 × 360 的 RGB 和相机到表面的距离。缺帧即停止，不回退到状态策略。示例仅解码图像，返回空动作。

```python
import numpy as np

class Policy:
    def reset(self):
        pass

    def act(self, obs):
        for view in (obs.overhead, obs.side, obs.wrist):
            rgb = np.frombuffer(view.rgb, "u1").reshape(360, 640, 3)
            depth_m = np.frombuffer(view.depth_m, "<f4").reshape(360, 640)
        return {}
```

动作沿用下表中的任务接口。输入通道不传任务文本、编号、种子、关节、位姿、目标、接触、奖励、判定或相机参数。仿真端仍记录状态供评分和离线复核。进程隔离不限制同一用户的文件访问，只运行可信策略，评测时不得读取日志。运行 `python -m unittest lab.test_ct_level3` 可离线检查输入格式与任务范围。

## 原有状态策略接口（非 Level 3）

在自定义 Python 文件中定义 `act(obs)`，每步返回一项 JSON 兼容动作或空字典。模块在每回合重新加载。示例见 example_policy.py。只运行可信代码，当前进程未隔离策略。obs 包含 task、seed、step、目标和相关物理状态，详见 verified 内各任务第一条记录。

| 任务 | 返回值示例 | 约定 |
|---|---|---|
| door | `{"click":4}` | 点击逻辑按键，后续等待可返回空字典 |
| lid | `{"turns":3.5}` | 圈数目标限制在 0 到 3.5，最大每秒 1 圈 |
| stage | `{"knobs_deg":[60,-45]}` | 依次为下旋钮 X、上旋钮 Y，范围 ±150°，最大 240°/s |
| pan | `{"open_right":true}` | 以 140 mm/s 驱动右侧门，观察 doors_mm 读取三扇门的实际位移 |
| pan | `{"grasp":true}` | 木块在秤外桌面接触时建立一次虚拟夹持 |
| 物体操作 | `{"move_mm":[0,49,110]}` | 世界坐标绝对目标，夹持目标最大速度 72 mm/s，姿态由夹持控制器保持 |
| insert、plate、pan | `{"release":true}` | 解除夹持，之后只能等待 |

每一步都应重新发送要继续追踪的目标。空字典保持上一步已推进到的指令值。夹持通过限幅力和力矩实现，运动中不会把物体瞬移到目标。也可在初始化 SimulationApp 后导入 environment.Env，调用 env.reset(task, seed)、env.step(action) 和 env.close()。step 返回观测、奖励、是否结束和诊断字典。

## 范围与来源

CT-G165R 使用双盖版，旋开到行程末端仍由导向约束。2 mm 右旋导程和 3.5 圈是仿真假设。按键任务只评解锁弹缝，未要求继续抬盖。MI52-N 使用沉槽版，六孔板来自随包 Opentrons 定义及许可。BCE224-1CCN 使用原有秤盘和滑门，当前只评放置，不生成称重读数。仪器模型来自用户提供的资产，分发前需另行确认授权。

当前任务采用结构化状态和动作，按键无像素定位，旋钮使用关节命令，抓取已抽象为夹持。暂未评测机械臂逆解、夹爪接触、视觉识别或连续长流程。反例包括按第三键、只转两圈、不释放离心管、取管仅 30 mm、只转下旋钮、孔板在偏移位置释放、关门时尝试将木块放入天平。

## 显微镜位置修订

lab/assets/mi/controls.usda 在原始六孔板场景上覆盖旋钮和导轨。参考侧面照片，将双旋钮轴线移至 X 154 mm，下、上旋钮中心高度各为 105、138 mm，保留 6 mm 握持面间距。转动关节锚点和碰撞体同步调整。以上为图像估计值，未经实物测量。机身调焦轮未移动。原始 instruments 下的独立模型不受影响。

## 任务 7 与视频复现

```bash
./run.sh --task pan --gui
./run.sh --task pan --policy check --seeds 0 5 --out regression
./record.sh
```

任务 7 参考策略先把右侧门打开 138 mm，再将木块升至 Z 155 mm，通过已打开的右侧门横移到秤盘中心，再下降至 Z 110 mm 松手。控制器通过力和力矩移动木块。拾取记录 picked_outside，夹持进入秤盘上方区域记录 entered。反例在闭门状态下执行相同搬运动作，检查玻璃是否阻挡木块。模型把木块简化为棕黄色立方体。门通过关节驱动，未测夹爪开门、木材物性或称重精度。

录制需要图形桌面、OpenCV、Pillow、Noto Sans CJK 字体和 FFmpeg（可通过 FFMPEG 指定程序或安装 imageio-ffmpeg）。运行 `./record.sh`，按七项任务的顺序录制并合成 1080p 慢放视频。LAB_FRAMES 默认为 frames，LAB_MP4 默认为 InstruBench-Lab.mp4。若其他六项已录制，可在同一 Isaac Sim Python 环境中运行 `SCENES=remove python record_lab.py` 和 `python compose_lab.py` 更新第 4 项。

录制和评分均使用本目录的参考策略。第 4 项采用虚拟夹持，沿孔轴取出离心管，显示轴向位移和管底高度。开门在评分后加轻推，载物台分两轴演示。

## 本次记录

verified 中任务 5–7 已按新的旋钮位置和玻璃门流程重新采集，其余保留原有回归记录。两个种子 0、5 共 14 个参考回合通过，14 个反例均未通过。另用 0 到 11 覆盖 12 孔，各孔每种操作一次。example_policy 在轴向距离 6 mm 处松手，插管 11/12、取管 12/12。gentle 在 1 mm 处松手，插管 11/12。前者第 10 孔与后者第 8 孔未在时限内达到连续稳定。降低松手高度未增加本次通过数。每个设置样本有限，不能推断两种策略的一般性能差异。两种策略评测的任务子集不同，横向比较应选同一任务。
