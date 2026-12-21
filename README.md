# InstruBench · Isaac Sim 5.1

Real2Sim 仪器重建工作台。支持 RGB-D 采集、相机配准、几何重建、实拍贴图和 OpenUSD 导出，也可以导入已有的 CAD 模型。

## Isaac Sim 5.1 仿真入口

仿真任务使用 **NVIDIA Isaac Sim 5.1** 和 Python 3.11。原有 Real2Sim 工作台的安装和使用步骤见[开始使用](开始使用.md)。

| 场景 | 任务 | 运行与评分 |
| --- | --- | --- |
| [实验室](lab/README.md) | 离心机、显微镜、天平共七项独立交互，取管使用虚拟夹持。仅离心机四项提供 [Level 3 三视角 RGB-D](lab/README.md#离心机-level-3-三视角-rgb-d) | 在仓库根目录执行 `./lab/run.sh --list` 查看任务，按各项成功判据评分 |
| [家庭空爪挑战](challenges/README.md) | H1 沙发缝取硬币、H2 遥控器取电池、H3 按路由器复位键 | [三级评测](challenges/LEVELS.md) |
| [工业空爪挑战](challenges/README.md) | I1 机床槽取垫圈、I2 松沉孔螺钉、I3 拔夹具定位销 | [三级评测](challenges/LEVELS.md) |
| [原有工具评测台架](tool_eval/DOMAINS.md) | H02、H04、H07、I02、I03、I07，比较裸夹爪和工具操作 | [评分方法](tool_eval/README.md) · [三级评测指南](tool_eval/LEVELS.md) |

家庭和工业空爪挑战均使用 SR5 和 RG75 二指夹爪，不安装工具。Level 1 测试标称条件下的功能，Level 2 对同一控制器施加三种独立扰动。Level 3 提供 RGB-D Agent 接口，尚未实测。

空爪挑战与工具台架的编号各自独立。例如，`H2` 是取电池，`H02` 是拉开收纳盒滑盖。运行时请使用对应目录下的命令。

## 仪器目录

| 仪器 | 入口 |
| --- | --- |
| [MI52-N 倒置显微镜](instruments/mi52-n/) | [六孔板版](instruments/mi52-n/MI52-N-6Well/MI52-N-6Well.usdc) · [空槽版](instruments/mi52-n/MI52-N-6Well/MI52-N-Pocket.usdc) · [演示](instruments/mi52-n/MI52-N-6Well/seating.mp4) |
| [BCE224-1CCN 分析天平](instruments/bce224-1ccn/) | [asset.usda](instruments/bce224-1ccn/asset.usda)，保留整个模型目录 |
| [CT-G165R 离心机](instruments/ct-g165r/) | [12 管场景](instruments/ct-g165r/FinalFull.usda) · [单管场景](instruments/ct-g165r/Final.usda) · [开盖演示](instruments/ct-g165r/DoorCycle.mp4) |

## CT-G165R

![CT-G165R 外盖打开状态](instruments/ct-g165r/Open.png)

[模型目录](instruments/ct-g165r/) · [双盖交互说明](instruments/ct-g165r/README.md) · [开盖演示](instruments/ct-g165r/DoorCycle.mp4)

下载完整的 `instruments/ct-g165r/` 目录并保留内部路径。在安装了 Isaac Sim 5.1 的 Python 环境中进入该目录，运行 `bash run.sh` 启动 12 管场景，或运行 `bash run.sh --gui` 启动单管场景。通过启动脚本可操作外盖和旋转内盖。直接打开 USD 文件可查看初始姿态和物理关节。

## Robot

[珞石 xMate SR5 + 钧舵 RG75-300](robot/README.md) 包含六轴机械臂、双指夹爪和直指模型。请保留整个 `robot/` 目录以解析相对路径。

- [OpenUSD 入口](robot/sr5_rg75/usd/xMateSR5_RG75/xMateSR5_RG75.usda) · 在 Isaac Sim 中选择 `Physics` 变体 `physx`。
- [URDF 入口](robot/sr5_rg75/urdf/xMateSR5_RG75.urdf) · 网格依赖同级资产目录 `sr5/` 和 `rg75/`。

## Consumables

- [Solarbio YA1030 离心管](consumables/centrifuge_tube_YA1030/) · `YA1030.usdc`
- [离心管架](consumables/tube_rack/) · `TubeRack.usda`

## 本地预览

Windows 安装 Python 3.11，运行 Install.cmd 后双击 Start.cmd。也可以在独立的 Python 3.11 环境中运行以下命令。

```sh
python -m pip install -r requirements.txt
python test_instrument.py
python workbench.py
```

工作台默认打开 http://127.0.0.1:8786/ 。预览、下载和 STL 测试无需密钥。STEP 导入另需 cadquery-ocp-novtk，Windows 安装脚本已包含。请只导入可信文件。配置模型服务后，生成或复核可能向服务商发送照片、说明摘要或指标。部署前请阅读[工作台说明](开始使用.md)。

## 数据与复现

- [Gemini 335 采集](Gemini335采集.md)和 [Example335](Example335) 提供采集配置。Sample.zip 和 AstraExample 是合成测试数据。
- pipeline.py 处理采集包，workbench.py 提供本地界面。ct_display.py 和 detail_fit.py 中的特写对应点仅适配本次采集。公开仓库提供成品和代码，未包含私有实拍输入，无法仅凭合成样例重新拟合这台仪器。
- test_instrument.py 检查默认样例、GLB 部件、USD 网格闭合和解压后的贴图依赖。test_viewer.py 检查本地上传、下载、收藏和删除。设计工具及最终评分系统尚未接入。
- 前端改编自 NVIDIA USDCraft Viewer，详见 [NOTICE](NOTICE) 和 [第三方许可](THIRD_PARTY_NOTICES.md)。

## Lab Real2Sim 0.2 | Gemini 335 · Astra 6.3 · OpenUSD

本版集中处理静态外观和几何。输入为多个固定机位停拍的对齐 RGB-D，输出为按部件可编辑的 USD 工作台、相机、可选机器人及逐视角误差报告。工作站部署、URDF、机器人轨迹格式及旧 RGB 路径见 [RGB.md](RGB.md)。本版未运行 MuJoCo 或 Isaac Sim。

## 从样例开始

在 Python 3.11 独立重建环境安装 requirements.txt，以下命令的 python 指该环境解释器。

```sh
python -m pip install -r requirements.txt
python test_rgbd.py Try01
python verify.py Try01/scene
```

Try01 必须是新目录。测试由解析几何生成光轴深度，加入标准差 1 mm 的高斯噪声与 5% 随机缺失，使用已知掩膜，生成与重建共享相机位姿。它同时检查留出视角隔离、CAD 偏移修正和滑移状态拟合。synthetic_test.json 是一次运行记录。fixture 与 Station 仍用于旧 RGB 回归。独立的 AstraExample 是第二组测试，实际运行 Astra 6.3 识别清单和轮廓，用合成深度与自动范围重建。可以直接打开 AstraExample/scene/lab.usda。装配的测试臂来自独立 USD。

## 现场操作

**1. 硬件和坐标。** 复制 Example335 为 Run01。模板中的 tag_m、tags、table 仅是占位例子，必须按现场实测替换。用 Tags 下的 ArUco 4×4_50 标记，TOP 朝 +Y，同一桌面，黑框边长为 tag_m，中心坐标为 tags，全部单位米，桌面为 Z=0。每帧至少两个完整标记，尽量让三到四个分布在设备周围。固定仪器和机器人，拍摄上、中、低视角，侧向补拍开口。移动相机时不记录深度融合帧，不做手持连续 SLAM。

**2. 采集。** 请另建采集环境。Orbbec SDK 的 Python 3.11 依赖和重建环境有版本差异。不要把采集依赖安装到 Isaac 自带 Python。Windows 示例如下。

```powershell
py -3.11 -m venv .camera
.camera\Scripts\python.exe -m pip install "numpy<2" "opencv-python==4.11.0.86" "pyorbbecsdk2==2.1.3"
.camera\Scripts\python.exe gemini.py Run01 --views 12 --burst 15
```

采集脚本请求 1280×800 Y16 深度、30 fps、RGB 彩色流与 SDK 软件 D2C，同步后按设备 depth_scale 换算米。每个机位固定相机后按回车，保存末帧彩色图、一次短时深度中值、时间戳和有效比例。超过 max_mad_mm 的波动点及少于 65% 有效帧的像素置零。采集端仅做中值聚合，不能纠正系统偏差。若设备固件不支持该组合，检查 SDK 的实际 profile。未接入真机测试。factory_intrinsics 为 true 时会用 SDK 彩色参数替换项目中的 K/dist/resolution。非标准畸变模型应单独标定并设为 false。拍摄前应检查 RGB 和深度边缘叠合情况。也可自行导入 raw/view000.png 与 raw/view000_z.npy，后者必须为同分辨率 float32、彩色相机光轴 Z 米值、无效为 0。两个通道都应处于相同的畸变域。

**3. 标定与分组。** 切回重建环境。

```sh
python build.py Run01 --source raw
```

查看 registered/views.json 的 rejected 和 tag_rms_px。确认注册相机覆盖不同角度。将成功机位中的约 20% 填入 cell.json 的 holdout，如 ["view003","view009"]，至少留一张，每个部件还应有至少三张训练图。保留独立测试角度，避免在反复调参中使用最终验收图。采集或标定变化时新建项目。

**4. 资产清单与建模。**

```sh
python inventory.py Run01
# 检查 proposed.json 后，将其中的 objects 复制到 Run01/cell.json，保留实测数据
python build.py Run01 --astra --out Package01
python verify.py Package01
```

inventory.py 从训练视角中选最多六张，生成 registered/inventory.json 和 proposed.json。也可以直接填写已知设备清单。--astra 对训练与留出图分批调用 gpt-6.3-astra 并保留 JSON 和轮廓图，不自动换模型。两条命令会把所选彩色图发送到登录的 Codex 服务，不发送深度或 CAD。预先遮蔽敏感信息。离线时手写 objects 并在 registered 放入同尺寸 view000_部件ID.png 等黑底白色掩膜，去掉 --astra。小部件、遮挡和相似设备要检查轮廓。模型返回结果作为数据处理，不执行生成的代码。

无 CAD 时，可用 {"id":"Housing","assembly":"UnitA","description":"灰色主壳体，不包含前盖"}。未给 bounds 时由训练点估计搜索范围。可显式设 bounds 为世界坐标的两个角点。融合使用截断符号距离场，体素默认 3 mm，截断半宽取四个体素与 4 mm 的较大者。每部件最多 3200 万网格点，超过上限请拆部件或放粗体素。min_support 可增加到 2 以减少孤立观测。没有观测的表面不可靠，输出可能开口，不能直接当成封闭实体。像素轮廓精修可用 refine 开关。

有 CAD 时用相同程序定义多台设备。以下字段合并到 cell.json，实例字段覆盖模板。每个部件独立成一个 USD 资产，assembly 只记录关联。STEP 支持和多视图 points 的定义见 RGB.md。

```json
{
  "programs": {
    "Cover": {"asset":"assets/cover.stl","scale":0.001,"sigma_m":0.012}
  },
  "objects": [
    {"id":"LidA","description":"左侧设备的白色顶盖","program":"Cover","assembly":"UnitA",
     "xyz":[0.12,0.16,0.24],"rpy":[0,0,0],
     "joint":{"type":"hinge","axis":[1,0,0],"pivot":[0.12,0.16,0.24],"limits":[-0.2,1.1]}}
  ]
}
```

默认保持竖直，仅优化平移与偏航。upright=false 可开放六自由度。给定 joint 后只修正绕轴角或 slide 位移，轴与支点为世界坐标，limits 相对初始状态，分别用弧度、米。独立部件拟合不求整棵运动链。icp=false 可保留原位姿。尽量先用 points 或实测给足够近的初值。注册用最近三角面、反向距离、鲁棒点到面残差、阻尼更新与限位。平面或重复结构可能欠约束，需补拍或引入基准。默认不变形 CAD。

**5. 验收。** report.json 中的 depth_holdout 按视角报告传感器有效比例、双边都有深度的像素占掩膜比例、中位数、P95、平均有符号偏差以及 1 mm 内占比。比较项是网格光线交点的 Z 减观测 Z。配对覆盖率低于 85% 先提示覆盖不足，其他按 review_mm 判断是否需要复查。qa/*_depth.png 中灰色为传感器无深度，洋红为有深度但模型未覆盖，冷色至暖色映射 0 到 10 mm 绝对残差。掩膜外多余几何需结合轮廓 IoU 检查。数据来自同一台相机时，留出一致性无法排除共同标定误差。

独立检查用已测位置的平面或量块。按 Example335/gauges.example.json 创建 Run01/gauges.json。roi 是去畸变图的左上与右下像素，右下不包含，全部选在同一平面内部。point_m 是该平面上独立测得的世界点，normal 是法向。执行 python gauge.py Run01，查看 gauge_report.json 的有效率、偏差、P95 与离散度。脚本不重拟合检查平面。至少覆盖不同距离、不同方向和关键区域。单个平面仅约束法向，孔位、边角和尺寸需另外测量。保留检查件的不确定度。1 mm 仅是复查阈值。

## 与论文的关系和边界

按 SimNet++ 第 3 节、附录 A.3 和表 6 组织对象清单、可复用部件、几何优化和验证。单一 Astra 6.3 分阶段完成语义清单和分割。以实测 RGB-D、ArUco、TSDF 和 OpenUSD 代替室内场景的部分模块。没有复现 DINOv3 检索、完整多智能体 Blender 程序生成、非刚性 B 样条反馈、逆向照明、自动循环改模或物理验证。当前输出是几何重建工具和可检查的初始场景。服务器脚本见 RGB.md。

## 合成几何基准

在重建环境执行 python benchmark.py，从 AstraExample/scene/lab.usda 读取网格。基准把解析模型表面按面积采样 50,000 点，排除贴桌底面，不额外做刚体配准，并反向采样网格。输出见 AstraExample/geometry.json。该解析测试的真值到网格 P95 为 0.765 mm，反向为 0.708 mm，外包尺寸误差为 +7.07、+7.38、+1.66 mm。留出视角深度差 P95 为 2.57 mm，配对覆盖率为 91.78%。虽然训练不提供真值尺寸或真值掩膜，模拟深度只在仪器表面有值，背景深度为空，而且姿态与生成器共享，明显比现场容易。不得据此宣称 335 实机达到毫米级。

若要利用缓存重新构建，执行 python build.py AstraExample --out Rebuilt335。拟合采用三近邻观测支持过滤，默认阈值为 max(2 mm, 1.15 × 体素边长)，可通过部件的 support_radius_m 改动。调参后应另留新的测试视角。原始几何和纹理的误差来源不同，最终验收应以独立基准件和关键特征测量值为准。
