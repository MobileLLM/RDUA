# ArmBot 网格资源

[完整英文规格](README.md)

OBJ 网格按用途存放。

- [`meshes/real-hardware/`](meshes/real-hardware/) 存放臂块壳体、关节壳体、电机和夹爪转接件的原始 CAD 导出网格。
- [`meshes/visual/`](meshes/visual/) 存放机器人编辑器和仿真使用的可视网格，包括圆角臂块、关节壳体和输出端饰带，以及从 CAD 导出的渲染网格及其 MTL 文件。仿真碰撞网格位于 [`collision/` 子目录](meshes/visual/collision/)。

[`manifest.json`](manifest.json) 记录网格 ID、相对于本目录的路径和单位缩放比例。
CyberGear、无动力关节和 RobStride 03 共用 `joint_housing.obj` 和
`joint_housing_band.obj`，壳体和饰带可分别着色。CyberGear 和无动力关节
直接使用 100 mm 壳体，RobStride 03 将两份网格等比放大至 1.3 倍，对应 130 mm 壳体。

[`arm_housing.obj`](meshes/real-hardware/arm_housing.obj) 是边长 84 mm 的臂块壳体的 FreeCAD 详细导出网格，对应清单中的 `arm_cell` 条目。当前的仿真和机器人编辑器使用简化网格 [`arm_cell_smooth.obj`](meshes/visual/arm_cell_smooth.obj) 渲染臂块。

硬件 OBJ 网格采用模块局部坐标，以米为单位。`joint_0.obj` 和 `joint_motor.obj`
对应固定侧 `root` 连杆，`joint_1.obj` 对应旋转侧 `moving` 连杆。
`gripper_adapter.obj` 的臂块安装面位于局部 z = 0，夹爪安装面位于局部 z = 10 mm。

[机器人编辑器](../../../../tools/robot_editor/README-zh.md)和仿真共用
`byorobotsim/sim/core/robot.py` 解析出的可视几何和网格路径。
