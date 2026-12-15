# Lab Real2Sim · 从现场影像到 Isaac Sim

适合固定工作台、多台静止仪器和一台固定基座机械臂。重建在本机完成。把生成目录整体复制到另一台工作站，在 Isaac Sim 里检查场景、回放有时间戳的关节记录，最后将渲染帧带回本机和实拍对比。

## 先看成品

打开 Station/lab.usda。保留同目录的 Meter.usdc、Meter.jpg 和 robot.usdz。场景采用米、右手坐标、Z 向上，包含工作台、合成测试仪器、三轴示例臂、灯光、物理场景和 7 台已配准的相机。Station/qa/truth_view007.jpg 在合成输入上画出已导出网格的投影，蓝色为真值，橙色为预测。它是投影检查图，未经过 Isaac RTX 渲染。

fixture 下有 8 张程序生成的仪器图，机器臂单独以 USD 加入，未出现在照片里。7 张标记解算通过，6 张参与建模，1 张留作检查。Astra 6.3 返回的多边形保存在 registered/batch*.json。示例已给出仪器外包框的位置和尺寸，外包尺寸误差不能当作独立测量。Station/offline.json 记录独立合成真值的轮廓 IoU，report.json 中的 IoU 则使用分割掩膜。约 19% 的网格面缺少合适的观察角度，包括底面。尚无真实工位验收结果。

## 1　安装与复测

用 Python 3.11 独立虚拟环境。在项目根目录执行以下命令。Windows 将 python 换成 .venv\Scripts\python.exe，Linux 换成 .venv/bin/python。

```sh
python -m venv .venv
# 以下命令使用虚拟环境里的 Python
python -m pip install -r requirements.txt
python test_pipeline.py
python build.py fixture --out Rebuilt
python verify.py Rebuilt --fixture
```

若使用 STEP/STP，另装 cadquery-ocp-novtk==8.0.1.1.0。输出目录必须是新目录。已打包样例的复测无需网络。如需从零生成合成输入并再次调用模型，运行 python demo.py Sample2 --astra，再执行 python build.py Sample2 --out Rebuilt2。

## 2　采集现场数据

1. 复制 fixture/cell.json 到新的 Run01/cell.json，按现场改参数。不要复制 registered 缓存。将桌面中心设为原点，桌面高度为零，正前方为 −Y。所有长度用米，rpy 为固定轴 XYZ 弧度。table 是桌板长、宽、厚。
2. 打印 Tags 中的 ArUco 4×4_50 标记并平贴到桌面，所有 TOP 指向 +Y。实际量黑色外框边长填 tag_m，量每张标记中心相对于原点的 x、y 填 tags。标记必须同尺寸、共面，尽量分布在工作台四周。每张照片至少看见两张相距较远的完整标记，推荐三张以上。
3. 使用固定焦距和相同分辨率。已有标定就写入 resolution、K、dist。没有时，从不同倾角和位置拍摄至少 10 张清楚的棋盘格，覆盖画面边缘。例：python tools.py calibrate chess 9 6 0.025，其中 9、6 为内角点数，0.025 为格边长。把 chess/camera.json 的内参与畸变复制到 cell.json。视频防抖、变焦、旋转和裁切会改变内参。
4. 让设备和机械臂在环拍期间静止，机械臂尽量移出要重建的仪器轮廓。建议先拍 12–24 张照片，分低、中、高两到三圈，补拍背面和顶部。也可以用一段缓慢环拍的视频，samples 控制等间距抽帧数，默认 32。运动回放要另外拍固定机位视频，并在注册照片中保留同机位的静态图。只拍一段固定视角操作视频无法恢复背面。
5. 准备设备清单。每项给出唯一英文 id、可区分的 description，以及覆盖该台仪器的世界坐标 bounds，形式是最小点和最大点。粗框可以用来初建，精确实测框可减少轮廓外扩。多台设备各用一个条目。check_size_m 是可选的独立世界轴对齐尺寸。需要独立验收时，不要把用于验收的读数同时作为拟合条件。
6. 没有机械臂模型时先删除 robot 字段，正常重建仪器。可用照片重建静态机械臂外观，但关节轴、运动链、基座关系、驱动参数仍需来自可靠的机器人描述或实测。导入可运动的臂时不要再把它刻进仪器网格。

## 3　生成可编辑的设备资产

```sh
python build.py Run01 --source photos --astra
# 视频输入时改成 --source walk.mp4
python build.py Run01 --out Package01
python verify.py Package01
```

也可以合并成 python build.py Run01 --source photos --astra --out Package01。首次建议分开，先检查 registered/views.json 的相机误差和拒绝记录，从成功列表选至少一张不同角度的图写入 holdout，如 ["view007"]。留出图仍需标记配准和评估掩膜，建模与贴图均排除它。每台仪器至少提供 3 个有效训练轮廓，推荐 6 个以上。

--astra 通过登录的 Codex CLI 明确调用 gpt-6.3-astra，优先使用桌面版 codex.exe。每批发送最多 4 张缩放后的去畸变图和设备描述，可能产生模型使用费用。提前移走敏感屏幕、标签和人员影像。模型只返回多边形，不执行生成的代码，不自动换模型。没有网络或禁止发送时，去掉 --astra，执行第一步后在 registered 中放入与去畸变图同尺寸的黑底白色 PNG，命名为 view000_Meter.png 等。遮挡严重的角度直接省略。重复使用缓存时使用同一项目，不传 --source。变更实拍、标定或对象清单请新建项目。

默认先用 GrabCut 微调掩膜，手工精修后设 refine 为 false。用多视角轮廓求交生成外壳，按表面朝向从训练图分配照片纹理，按对象输出可替换 USDC。voxel_m 控制体素边长，每个包围框上限 2500 万体素。outlier_views 可在单个对象中设为 1，允许一个轮廓投票失败，也可能让外壳变大。反光、玻璃、遮挡、凹槽和内部空间很难由外轮廓恢复，照片贴图会保留部分现场阴影。这里没有估计材质反射率、摩擦、质量和控制器。

### 有精确几何或操作间隙时

仪器条目可改为 {"id":"UnitA","asset":"models/unit.step","xyz":[0.2,0.1,0],"rpy":[0,0,0]}。支持 STEP、STL、OBJ、GLB 等网格，STEP 按毫米转换到米，其余格式若以毫米建模请设 scale 为 0.001。有掩膜时投影现场纹理，无掩膜时使用中性材质。静态三角网格默认参与碰撞。可在条目中写 boxes 数组替代碰撞网格，每项是资产局部坐标 [cx,cy,cz,sx,sy,sz]，尺寸为全长。影像外壳的局部原点在重建包围框中心。抽屉、门、按钮等活动机构需另建关节，本版不从静态外壳推断运动副。

仪器 CAD 与 robot 都可配置 points，用已知局部三维点拟合安装位姿。每项如 {"view":"view000","local":[0.1,0.03,0.15],"pixel":[431,290],"holdout":false}。像素在去畸变图中读取。给接近现场的 xyz/rpy 初值，至少 6 对分布良好的拟合点，建议跨视角、非共面。另给独立 holdout 点检验，查看 fit_px 与 check_px。未提供 points 时直接使用输入位姿。

## 4　接入机械臂

robot.asset 使用相对路径，推荐有 defaultPrim、Z 向上、米制、固定基座及一个 ArticulationRoot 的 USD，也可给展开后的 URDF。USD 应在自身局部原点定义基座，保留自身关节限位。URDF 支持相对路径及 package://，在 robot.packages 中将包名映射到相对于项目根目录的目录。URDF 的独立 mesh 和 texture 文件会复制到工作站包，OBJ 的外部 MTL 和 DAE 内部引用的贴图需单独检查。复杂外观推荐先整理为自包含 USD。

轨迹可选。robot.trajectory 指向 CSV，首列 timestamp 严格递增，以秒计，其余列名使用 Isaac 中实际的自由度名称。旋转用弧度，直线用米。可以只提供部分关节。首个时间戳归零，按 fps 线性插值，未提供轨迹时只渲染一帧。请预先展开跨越 ±π 的连续关节。没有轨迹时不会凭照片推测运动。

## 5　工作站与误差闭环

将 Package01 整个目录复制到有 Isaac Sim 的服务器。脚本面向 Isaac Sim 5.1 standalone API，使用其自带 Python。不要在 Isaac 环境里安装本机 requirements.txt。示例命令如下。

```sh
cd Package01
/path/to/isaac-sim/python.sh isaac_run.py --camera view000
```

Windows 使用安装目录的 python.bat。可加 --gui 查看，或 --frames 1 先做冒烟检查。输出目录 render_view000 必须尚不存在，重复运行前另存旧结果。URDF 在服务器端转换为 USD，首次完整装配结果为 assembled.usda。直接打开本机生成的 lab.usda 时只有 USD 机器人已经入场。服务器脚本读取关节位置并核对回读值，按运动学回放，不验证动力学或闭环控制。工作站端尚未实测，版本不同请核对 URDF 导入扩展、SingleArticulation 和 Camera API。

将含 job.json 和 render_view000 的目录带回本机。在本机运行 python tools.py compare fixed.mp4 Package01/render_view000 Run01/cell.json --offset 0.20。offset 表示轨迹首点在真实恒帧率视频中的秒数，默认 0。两个视频需要相同相机和分辨率。输出 comparison.mp4 上实拍下仿真，edges.json 记录每帧双向边缘距离。背景、标记和阴影都会影响边缘指标，不能直接换算成毫米。

验收顺序建议先看标记重投影，再看未参与拟合的外壳轮廓、独立尺寸与安装点，最后比较真实运动轨迹。全画面同向偏移优先检查相机和标记坐标，单台设备偏移检查其安装位姿，只有运动时偏移检查时间同步和关节顺序。对精细间隙应实测局部几何并单独检查碰撞体。验收容差由现场任务决定。

技术接口可查阅 [URDF 导入](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.asset.importer.urdf/docs/index.html) 和 [相机 API](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.sensors.camera/docs/index.html)。

