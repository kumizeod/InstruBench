# MI52-N · Isaac Sim 5.1

MI52-N 显微镜完整工程  |  Isaac Sim 5.1  |  2026-12-17

01  打开最新版
完整解压后，在本目录运行 bash start.sh，打开带六孔板的交互版。
运行 bash start.sh --empty，查看空槽。首次运行可能需要等待着色器编译。
默认使用 ~/miniconda3/envs/labsim/bin/python，也可将 LABSIM_PYTHON 设置为已安装 Isaac Sim 5.1 的 Python 解释器路径。
随包不包含 Isaac Sim、显卡驱动或 Python 环境。

只需模型时，直接在 Isaac Sim 里打开以下独立文件。
MI52-N-6Well/MI52-N-6Well.usdc    带六孔板，按 Play 让孔板落座
MI52-N-6Well/MI52-N-Pocket.usdc   空槽显微镜
鼠标拖动和滑块面板由 start.sh 启动。下旋钮控制左右，上旋钮控制前后。Fit 查看槽口近景，Controls 查看旋钮，Overview 查看全机。

02  先看演示
MI52-N-6Well/seating.mp4        沉槽、落座及双轴移动
MI52-N-XY/MI52-N-motion.mp4     前一版双旋钮联动

03  工程与测试
MI52-N-6Well 是最新版。README.md 记录尺寸假设、开源孔板来源、测试方法及限制。new.json 是十次落座记录，control.json 和 movement.csv 是等高对照和往返轨迹。old.json 是旧版失败记录。
MI52-N-XY 是前一版双旋钮机构及建模源码。早期调试日志保留失败记录。
pair_20261217 是显微镜原始扫描、展示版、拟合版及早期载物台测试。test.py 运行参数为 2。
重建顺序为 pair_20261217/build_microscope.py、MI52-N-XY/build.py、MI52-N-6Well/make.py。前提是已配置 OpenUSD、PhysxSchema、NumPy 和 Shapely 2.1。重建和复测请在副本中执行，以免覆盖已有结果。需要单独重新导出空槽时，可将 empty.usda 展平保存为 MI52-N-Pocket.usdc。
本包用于几何和机械交互仿真。槽尺寸和传动比尚未实机标定。孔板使用裙边碰撞近似，不含光学成像或液体仿真。
公开版将运行日志中的用户主目录替换为 ~。SHA256SUMS 对应处理后的工程文件。
