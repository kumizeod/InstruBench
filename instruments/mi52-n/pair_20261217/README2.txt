MI52-N | Isaac Sim 5.1
解压后打开 test2.usda，视角可选 /World/Overview。USD 只显示测试前场景。
在包含 Isaac Sim 5.1、NumPy 和 Pillow 的 Python 环境运行 python test.py 2，无界面执行并更新结果与截图。
采用 photo_fit 精修外观。原始模型不带碰撞。场景层对 68 个网格添加静态三角网格碰撞，载物台四点落球。未模拟调焦、转盘、光学成像。
物理频率 240 Hz，重力 9.81 m/s²。探针直径 10 mm，质量 2 g。自由下落 300 步，检查射线命中预定表面、球心终高距理论值小于 1 mm、最后 60 步高度极差小于 0.1 mm。测试只覆盖所列点位。
