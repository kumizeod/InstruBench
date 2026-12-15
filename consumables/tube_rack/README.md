# 离心管架 / TubeRack（独立版）

- 入口：`TubeRack.usda`（米制、Z-up、静态碰撞体）
- 本地原点：管架**底面中心**，可直接放置到地面或桌面
- 外径 28 mm，内径 18 mm，壁厚 5 mm，底板厚 5 mm，总高 50 mm（底板顶面到架口 45 mm）
- 结构：1 个底板 + 32 段周向壁，共 33 个 Cube；保留原场景的 `PhysicsCollisionAPI` 与 Physx 碰撞偏移（contactOffset 0.1 mm, restOffset 0）
- 恢复原加载场景位姿：平移 `(0.30, 0.30, 0.800) m`（原文件中管架底面在 z=0.800 m，底板上表面/架内底面在 z=0.805 m，架口在 z=0.850 m）
- 来源：`loading.usda` 的 `TubeRack` 节点；尺寸来自 `assets/centrifuge_loading/layout.json`
