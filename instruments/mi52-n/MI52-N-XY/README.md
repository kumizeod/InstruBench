# MI52-N 双旋钮载物台 · Isaac Sim 5.1

解压后在本目录运行 `./run.sh`。脚本默认使用本机 labsim 环境。其他机器可将 LABSIM_PYTHON 设置为带 Isaac Sim 5.1、NumPy 和 Pillow 的 Python 可执行文件路径。

- 在 Controls 视角，按住右侧长杆下方的小旋钮横向拖动，或使用 Lower knob 滑块。样品托架左右移动。
- 按住靠近长杆的上旋钮横向拖动，或使用 Upper knob 滑块。导轨、立杆与托架前后移动。
- Center both axes 将两轴归零。面板显示的 X、Y 为关节实际位置，单位 mm。机身调焦轮不参与此联动。

直接打开 MI52-N-XY.usdc 也可以使用模型。选 /World/Controls 查看近景，/World/Overview 查看全机。播放后在 /World/XY/Joints 下调节 LowerXTurn 或 UpperYTurn 的 Angular Drive Target Position，范围为 -150 到 150 度。鼠标交互面板由启动脚本提供。

本版以视频和原始 photo_fit 模型为参考。在机身固定台面上移动样品托架。原单件 XYControl 替换为带滚花与指示线的两只旋钮和轴杆。两段握持面相隔 6 mm。设下旋钮每 6 度对应 X 方向 1 mm，上旋钮每 7.5 度对应 Y 方向 1 mm。正方向对应机身右侧和后方。尺寸、行程、转向和传动比为仿真设定，未按实机标定。动力学使用 PhysX 转动关节和直线从动关节，机构内部关闭自碰撞。

`./run.sh --test` 做无界面检查。test.json 中 actual 按下旋钮角度、上旋钮角度、X 位移和 Y 位移排列，单位依次为度、度、mm、mm。trace.csv 记录 240 Hz 物理步。运行测试会更新这些文件和截图。演示视频由 --movie 渲染，需要 ffmpeg。
