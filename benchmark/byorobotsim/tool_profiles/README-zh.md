# 模块化末端工具

机器人文档使用 `type: tool` 声明末端工具，支持 `parallel_gripper`、
`polish_pad` 和 `driller` 三个配置。三者使用相同的引擎无关 `manifest.json` 格式与本地
`meshes/` 目录，运行时无需原始夹爪数据集。

```yaml
modules:
  # 在此声明其他机器人模块。
  - id: end_effector
    type: tool
    profile: polish_pad
    mount_face: -x
    mount_twist_deg: 0
connections:
  # 在此声明其他连接。
  - a: wrist_roll_joint_output:+x
    b: end_effector:-x
```

连接中应使用实际存在的腕部模块 ID。法线相反的安装面通过固定关节连接。
每个工具必须恰有一个入连接，没有出连接。配置的局部 +Z 轴由安装面指向工作端。
`mount_face` 选择安装方向，`mount_twist_deg` 绕接近轴旋转工具。
清单中的安装偏移在完成方向对齐后的工具坐标系内应用。

## 工具配置

- `parallel_gripper`：本地化的 Piper 手爪（`piper_hand`）网格、原始固定变换、
  两个移动关节、源惯性参数，以及 0–0.035 m 的关节行程。两个夹指共享一个逻辑
  开合动作，清单保留源数据来源。工作坐标系位于夹指末端。
- `polish_pad`：外径 100 mm 的黄色抛光垫、红色中间层、浅色隔层、黑色背板和
  银色安装壳体。整个组件从安装面向外延伸 114 mm。抛光垫碰撞代理为半径
  0.050 m、半长 0.008 m 的圆柱，中心位于局部 Z = 0.106 m，远端工作平面位于
  Z = 0.114 m。壳体、背板和垫片为独立物理连杆，通过固定关节刚性连接。
  泡棉外观使用刚性碰撞代理，不模拟变形或电动旋转。该工具不增加动作维度。
- `driller`：深色圆柱主轴壳体，配有银色安装法兰、通风细节、银色夹头和直钢杆。
  壳体直径 58 mm、长度 58 mm，与抛光工具的安装尺度一致。末端钢杆直径精确为
  20 mm，从夹头向外延伸 51 mm，范围为局部 Z = 0.089 m 至 Z = 0.140 m，
  端缘带有小倒角。工作坐标系位于远端端面，距离安装面 140 mm。壳体、夹头和
  钢杆为独立物理连杆，通过固定关节刚性连接。钢杆碰撞代理为半径 0.010 m、
  半长 0.0255 m 的圆柱，中心位于局部 Z = 0.1145 m。不模拟电动旋转或材料去除，
  该工具不增加动作维度。

命名语义坐标系 `end_effector/tool0` 可通过
`robot.frame_transform(frame_id, pose)` 查询；请将 `end_effector` 替换为实际模块
ID。对于抛光工具，+Z 为工作面的外法线。垫片连杆和碰撞几何的名称分别为
`end_effector__pad`、`end_effector__pad_collision_0`，任务逻辑可以据此将垫片接触
与壳体、背板接触分开识别。
对于钻具，+Z 沿钢杆指向远端工作端面。钢杆接触使用 `end_effector__rod` 和
`end_effector__rod_collision_0` 标识。

## 自动腕部相机

通过 `CompositeRobot.from_spec()` 或 `CompositeRobot.from_voxel()` 解析机器人时，
每个 `type: tool` 都会自动获得一台相机。机器人 YAML 不再包含 `cameras` 字段。
工具配置中的 `wrist_camera` 使用物理根连杆的坐标，位于 `mount_face` 对齐与
`mount_twist_deg` 旋转之前。相机随腕部和工具安装角度运动，不受夹指开合影响。

相机 ID 为 `<module_id>_wrist_camera`，例如 `end_effector_wrist_camera` 或
`gripper_wrist_camera`。可从 `robot.cameras` 或 `runtime.camera_ids` 查询可用 ID，
通过 `runtime.capture_camera(id)` 获取图像。`<module_id>/wrist_camera` 同时是语义
坐标系：局部 +X 向前、+Y 向左、+Z 向上。两个后端返回的 `CameraFrame` 标定数据
均采用光学坐标：X 向右、Y 向下、Z 向前。

所有相机采用 75° 垂直视场角、640×480 RGB 和 0.005–5 m 裁剪范围。
Gym 环境可以使用已有相机设置覆盖图像尺寸。下表的位置和目标均以米为单位，
表示在工具配置根坐标系中的坐标：

| 工具 | 光学原点 | 观察目标 |
| --- | --- | --- |
| `parallel_gripper` | `[0.000107, -0.071477, 0.055971]` | `[0.000164, 0.003523, 0.185874]` |
| `polish_pad` | `[0.000107, -0.056977, 0.045971]` | `[0.000164, 0.018023, 0.175874]` |
| `driller` | `[0.000107, -0.056977, 0.060971]` | `[0.000164, 0.018023, 0.190874]` |

共享相机几何直接提取自 `gloria_m` 本体的 `base_link_housing.STL`：
保留原始圆角壳体、配套安装托架的实际尺寸及约 30° 的内倾角。相机最大正面平面的
实测法线与中心定义光学方向及基准，光学原点位于该面前方 1 mm，向上方向遵循
壳体侧面的法线。各工具通过独立的径向及轴向偏移，将托架安装到对应壳体侧面，
替代原来的长方体、圆柱镜头与长直支架。

本地化网格和源标定位于 `wrist_camera/`，运行时无需原始 Gloria 资产。
壳体及托架配有凸网格碰撞代理和按网格计算的惯性，分配质量分别保持为 45 g 与 10 g。
平行夹爪另有 12 g 的配套安装垫块，由 `wrist_camera.mount_adapter` 在工具配置根坐标系
中定义。垫块尺寸为 44×26×29 mm，将托架连接到 Piper 壳体，两端连续接触，并与夹指根部
保持间隙。相机不增加动作维度。抛光垫仍会遮挡自身接触面中心，其边缘及邻近工作面可见。

## 清单结构

所有清单均包含 `profile_id`、`root_link`、`mount`、`links`、`joints`、`frames`、
`collision_exclusions`、`controller`、`grip` 和 `wrist_camera`。连杆提供质量、质心、惯性、网格
外观以及可选的基本体碰撞几何。基本体尺寸采用半尺寸：长方体为 `[hx, hy, hz]`，
圆柱为 `[半径, 半长]`，球为 `[半径]`。

被动抛光垫和钻具的 `grip` 为空。平行夹爪的 `grip` 提供相互匹配的 `open`、`closed`
关节目标，`controller` 设置夹指增益和力上限。带夹持驱动的工具仍通过
`robot.gripper_controls` 暴露逻辑夹爪控制；被动工具不会在该映射中注册条目。

使用 `byorobotsim.tool_data.list_available_tool_profiles()` 查询已安装工具，或使用
`byorobotsim.envs.list_available_modules()["tool"]` 查询物理元数据。

## 示例与重建

完整机器人示例位于 `byorobotsim/envs/robot/tool_parallel_gripper.yaml`、
`byorobotsim/envs/robot/tool_polish_pad.yaml` 和
`byorobotsim/envs/robot/tool_driller.yaml`。三者使用相同的机械臂、腕部以及无
自碰撞的初始机械臂姿态。夹爪示例同时声明初始夹指位置。`JointPose` 必须包含所有
可动关节；必要时将部分覆盖值合并到 `robot.joint_pose_zero().positions`。

```bash
uv run python examples/robot/render_tools.py
# 仅重新提取原始 Gloria M 相机并更新工具安装位置：
uv run python examples/robot/build_tool_profiles.py --camera-only
# 仅重建钻具，无需原始夹爪数据集：
uv run python examples/robot/build_tool_profiles.py --profiles driller
# 可选重建全部工具，需要已安装的 piper_hand 源资产：
uv run python examples/robot/build_tool_profiles.py
```

渲染程序使用正式 MuJoCo 序列化器，将完整机器人视图、标有青色光学原点与视锥的
工具特写、原始 `<profile>_wrist.png` 和带注释的腕部图像写入
`runs/render/tool_profiles/`。`comparison.png` 包含三类视图；
`wrist_comparison.png` 将工具特写与对应的腕部视图并排展示。演示工件只出现在
腕部视图中：张开的夹指之间有橙色物体，各工具前方有棋盘格工作面。
渲染程序检查工具和工件均有可见像素，并将相机设置与像素计数写入
`<profile>_camera.json`。所有工具配置同样通过正式 SAPIEN 序列化器与运行时加载。

## 迁移

将模块化文档中的 `type: gripper` 替换为 `type: tool`，将模块配置 `piper_hand`
替换为 `parallel_gripper`。其他数据集夹爪 ID 不属于模块化工具配置。
Python 拓扑类使用 `ToolModule`，物理配置解析器使用 `ToolProfile`。
模块成本配置改用 `tool` 键。导入完整机器人本体时仍保留其现有夹爪控制。

删除机器人级别的 `cameras` 声明，schema 已拒绝该字段。
`RobotSpec.cameras` 与 `RobotCamera` 声明类型已移除。通过 `CompositeRobot.cameras`
查询自动解析的相机，并将视觉观测及录像器中的相机 ID 更新为
`<module_id>_wrist_camera`。桌面与厨房示例现使用真实平行夹爪，替代原来的机械臂占位块。
