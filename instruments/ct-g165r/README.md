# CT-G165R · 双盖交互版 · Isaac Sim 5.1

## 启动

请解压整个目录，在终端进入 CT-G165R-Door51，运行 `bash run.sh`。默认打开 12 管场景 FinalFull.usda。单管场景用 `bash run.sh --gui`。本机复用 ~/miniconda3/envs/labsim/bin/python，其他机器可用 LABSIM_PYTHON 指向安装了 Isaac Sim 5.1 的 Python。

屏幕点击、气撑助力、撑杆姿态和状态切换由 Python 控制。单独打开 Final.usda 或 FinalFull.usda 可以查看初始关闭姿态和物理关节，完整交互请用启动脚本。Threaded 和 CT-G165R-5.1 开头的文件是依赖层，需保留。

## 操作

1. 初始为 Locked。在 Front 视角下点击机身屏幕最下面一行左起第 4 个“开门”键。若文字太小可先切到 Touch，点击后切回 Front。也可使用 Unlock。
2. 在 Released 状态等待，盖子只弹出一条缝。单击外盖前沿浅蓝区域施加一次向上的力，或按 Lift +1.5 N。外力也可直接作用于 /World/Door，超过起升角后将自动上升。Side 可观察撑杆。
3. Open 状态可切到 Detail，用滑块、Loosen CCW 或 Tighten CW 旋转内盖。建议先旋紧内盖，切回 Front，再点 Close 关闭并重新锁定。可重复开关。

## 仿真参数

- 由原始打开姿态恢复外盖及内衬，调整盖边、密封圈、锁销与机身的配合。外盖刚体和绕 X 轴的铰链由 PhysX 求解。以关节驱动模拟锁止、弹簧及助力，关闭外盖也由驱动完成。撑杆为随动显示，锁销和密封圈没有独立的接触变形模型。
- 弹开目标 1.65°，前沿相对关闭位置抬升约 9 mm。轻抬施力 1.5 N，最长 0.125 s，超过 3.15° 后撤力并自动打开至 64.475°。这些参数用于重现两段动作，未经实物测力标定。
- 内盖内径 28 mm。按实物约 3 至 4 圈取 3.5 圈，假定右旋、每圈 2 mm。升程 7 mm，配合牙面设计径向间隙 0.2 mm。旋钮与盖体一同旋转，旋转和直线关节联动。旋松到底仍有导向约束，不模拟脱离、错牙、牙面摩擦或预紧力。

## 复测

- `bash run.sh --full --test` 完成外盖开关、再次开启及 12 管内盖旋接测试。去掉 --full 为单管。用 --door 仅测试外盖，加 --movie 录制外盖视频，需 ffmpeg。
- door_test.json 各帧依次记录状态、角度和前沿相对抬升 mm。gui_test.txt 为鼠标事件测试。one_screw 和 rack_screw 记录旋接目标、实测圈数、升程 mm 及试管位移。geometry.json 为内外牙顶点环间隙抽检。
- 如需重建，在已加载 pxr、PhysxSchema 和 numpy 的环境中依次运行 build51.py、threads.py、door_build.py。audit.py 用于抽检牙型。原始资产说明仅用于溯源。
