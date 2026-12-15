# 钧舵 RG75-300 可开合仿真模型

产品参数来源：[钧舵官网 RG 系列](https://www.jodell-robotics.com/product-detail?id=5)。RG75-300 的总行程 75 mm、单指夹持力 40–300 N、本体重量 1.5 kg。

几何与运动链来源：开源 [fiveages-sim/robot-descriptions-common](https://github.com/fiveages-sim/robot-descriptions-common/tree/3464e5484c737af8c8f5b733538c6422d3d9fba7/gripper/jodell_description)，固定提交 `3464e5484c737af8c8f5b733538c6422d3d9fba7`。它是第三方公开模型，**不是钧舵官方 CAD 或实机认证的装配**。上游 Apache-2.0 LICENSE、Xacro、README 与 GLB 原文件保存在 `source/`，SHA256 见 `source.lock.json`。

派生处理：

- 将 GLB 节点变换烘焙为 OBJ，保留各件独立材质目录。Isaac Sim 6.1 的 URDF 导入路径对原 GLB 会生成空占位节点，不能直接使用。
- SR4 的 `xMateSR4_link6` → 12 mm 厚圆形模拟转接盘 → RG75 基座，采用固定关节连接。转接盘半径 31.5 mm，质量 50 g，是工程假设；没有验证实际法兰孔位与紧固件。
- 当前指尖已按用户三张实物照片重建为黑色直指，移除 FiveAges 钩形示例指尖和旧支撑。参数见 `config/rg75_photo_fingers.json`：用户于 2026-11-29 确认外露长 40 mm、指端宽 18 mm、厚 12 mm；根厚 16 mm、斜肩等其余细节仍为照片拟合。夹指根面与本体前端齐平（滑块坐标回退 7 mm），外露长度与几何总长均为 40 mm。每指使用三个凸碰撞段，保留平直夹持面和斜肩。
- 双指各限制为 0–37.5 mm；修正源模型右指错误的 ±π 米限位。去除 mimic，使用两个物理直线关节，由控制器同步给定同一位置。
- 源模型本体 CAD 质量约 4.327 kg，与厂家 1.5 kg 不同。按同一比例缩放本体、滑块的质量和惯量使合计为 1.5 kg；照片指尖及转接盘质量另计。这是仿真质量分配假设，不是辨识结果。
- 设置每指最大驱动力 300 N、速度上限 75 mm/s，采用位置驱动。没有实现厂家力控、Modbus、掉电自锁或抓取反馈算法；自碰撞沿用 SR4 的关闭设置。

接口 `gripper_opening_travel_m` 表示**相对闭合零位的双指总开行程**，范围 0–0.075 m。它不是装上任意指尖后的绝对夹持间距；当前照片指尖预留 0.5 mm 闭合净间距，因此总开行程 75 mm 时净间距约 75.5 mm。

装配资产：`../sr4_rg75/usd/xMateSR4_RG75/xMateSR4_RG75.usda`。保留原单机械臂资产，独立装配不会改写它。

重建（项目根目录，已有 USD 需先移至备份）：

```bash
python3 scripts/fetch_rg75.py
python3 -m pip install --target local_setup/mesh_tools -r requirements-modeling.txt
python3 scripts/convert_rg75_meshes.py
python3 -m scripts.prepare_sr4_rg75
"$ISAAC_SIM_ROOT/python.sh" scripts/import_sr4.py --with-rg75
```

照片直指质量按铝材密度 2700 kg/m³、参数化几何体积估算，惯量按外接长方体近似；材质、密度及安装尺寸均未经实测。40×18×12 mm 由用户确认；材料密度、根部过渡等仍为建模假设，后续可直接调整尺寸 JSON 后重新导入。原始开源 GLB 保留用于追溯，当前装配不再引用 `pad_fiveages`。
