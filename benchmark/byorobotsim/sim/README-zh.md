# 仿真器（`sim`）

`sim` 是可复用的模块化机器人仿真包。它将持久化的体素机器人文档解析为具有物理参数的
ArmBot 关节系统，可与工作空间组合，再转换为 MuJoCo 或 SAPIEN 场景，并提供统一的
运行时和 Gymnasium API。

该包将以下职责分开：

- **拓扑**：描述体素模块如何连接，不包含米制尺寸、质量或控制器增益。
- **物理关节系统**：将拓扑解析为连杆、关节、网格、碰撞形状及共享 ArmBot 配置。
- **产物**：在不创建原生仿真器的情况下生成后端描述（MJCF 或 URDF）。
- **运行时**：管理可变的原生物理状态、渲染和控制。

默认后端为 MuJoCo，可在运行时选择 SAPIEN 3，无需修改机器人、工作空间或任务文档。

## 从这里开始

安装仓库环境，然后运行内置任务：

```bash
uv sync
uv run python examples/demo/robosuite.py --task cube_lift --backend mujoco
```

仅包含机器人的 Gymnasium 环境可通过加载机器人文档、解析物理模型来创建，
并使用上下文管理器释放原生资源：

```python
from byorobotsim.sim import (
    CompositeRobot,
    RobotGymnasium,
    RobotGymnasiumConfig,
    RobotSpec,
    SimulationConfig,
)

spec = RobotSpec.from_yaml("byorobotsim/envs/robot/example_robot.yaml")
robot = CompositeRobot.from_spec(spec)

with RobotGymnasium(
    robot,
    sim_config=SimulationConfig(timestep=1.0 / 1000.0, headless=True),
    gym_config=RobotGymnasiumConfig(control_timestep=1.0 / 20.0),
    initial_pose=robot.joint_pose_zero(),
) as environment:
    observation, info = environment.reset(seed=0)
    action = environment.action_space.sample()
    observation, reward, terminated, truncated, info = environment.step(action)
```

使用 `engine="sapien"` 选择 SAPIEN。SAPIEN 支持无窗口 CPU 物理仿真；
相机采集和交互式渲染需要受支持的 Vulkan 渲染设备。

## 概念与职责

下图展示主要概念。除非明确说明，箭头表示拥有、解析或转换关系，而非 Python 继承。

```text
Persisted input
├── robot YAML ──> RobotSpec
│   ├── VoxelRobot                         topology only
│   │   ├── VoxelModule
│   │   │   ├── ArmModule                  rigid grid of equal cubes
│   │   │   ├── JointModule                profiled one-housing revolute joint
│   │   │   └── ToolModule                 terminal profile-backed end effector
│   │   ├── VoxelConnection                directed module-tree edge
│   │   └── VoxelFace / RobotFace          named attachment ports
│   └── initial_pose_rad
│
├── workspace YAML ──> Workspace
│   ├── WorkspaceBody                      static or free rigid body
│   ├── WorkspaceArticulation              placed articulated object
│   │   └── ArticulatedAsset or UrdfAsset
│   │       ├── ArticulatedLink
│   │       └── ArticulatedJoint
│   └── WorkspaceRendering
│       ├── WorkspaceCamera
│       └── WorkspaceLight
│
└── task YAML ──> RobotTaskGymnasium.build_scene()
    ├── chooses one robot and one workspace
    ├── merges task initial_pose_rad over robot defaults
    └── resolves RobotMount records from separate mount bindings

RobotSpec ──> CompositeRobot                resolved immutable robot
├── PhysicalLink + GeometrySpec + InertialSpec
├── PhysicalJoint + JointControlConfig
├── MeshAsset
├── MountedCamera                           automatic tool wrist camera on a fixed base link
└── JointPose                               complete external joint-position map

CompositeRobot + Workspace + RobotMount
    └── Engine ──> RobotDescriptionArtifact / SceneDescriptionArtifact
        └── Runtime ──> mutable native state, controls, contacts, images
            └── RobotGymnasium / RobotTaskGymnasium
```

`VoxelRobot`、`CompositeRobot`、`Workspace`、产物和规格均为不可变值对象。
只有引擎创建原生运行时后，才会产生运行时状态。

## 机器人模型

### `RobotSpec`：持久化机器人输入

`RobotSpec.from_yaml(path)` 使用
[`byorobotsim/schemas/robot.embodiment.schema.yaml`](../schemas/robot.embodiment.schema.yaml)
校验模块化机器人 YAML，再解析为类型化数据。`RobotSpec.from_spec(robot_id, mapping)`
对内存映射执行同样的操作，包含：

- ID；
- `VoxelRobot` 拓扑；
- 可选的默认 `initial_pose_rad` 值。

文档 schema 当前版本为 `6.0`。机器人模块包括机械臂模块、配置化旋转关节和末端工具：

```yaml
{
  "schema_version": "6.0",
  "grid_unit": 0.01,
  "root_module": "base",
  "modules": [
    {"id": "base", "type": "arm", "size_units": [1, 1, 2]},
    {"id": "elbow", "type": "joint", "profile": "cybergear", "rotation_face": "+z"},
    {"id": "forearm", "type": "arm", "size": 5, "size_units": [2, 2, 6]}
  ],
  "connections": [
    {"a": "base:+z", "b": "elbow:-z"},
    {"a": "elbow:+z", "b": "forearm:-z"}
  ],
  "initial_pose_rad": {"elbow": 0.0}
}
```

`arm` 的 `size_units` 是沿 X、Y、Z 轴的三个正整数计数。
可选的 `size` 必须为 `10` 厘米，默认值也是 `10`。
可以通过增加计数构造矩形连杆，例如 `[2, 1, 1]` 表示两个刚性连接的立方体。
`grid_unit` 是厘米网格单位对应的米数，固定为 `0.01`。

`joint` 从中央配置选择尺寸、质量和扭矩 `profile`；`rotation_face` 选择转动面，
该面的外法线定义电机轴。关节在各个面中心提供连接端口。
机械臂体素端口位于所选外表面，各切向方向以第一个立方体为中心（从负端开始计数）。
连接使用 `<module_id>:<face>` 指定法线相反的模块面。连接图必须为一棵连通树，
`root_module` 必须指向已声明模块。

迁移后的示例保留原有各电机，并将原来的转动块替换为独立的 `<joint_id>_output`
机械臂模块，从而保留原来的装配方式。保存的关节角度取反，以匹配新的外向为正轴约定。

内置配置采用标准的 `[cross_x, cross_y, axis_length]` 尺寸。
`rotation_face` 将最后一个维度旋转到请求的轴：

| 配置 | 尺寸单位 | 质量 | 额定扭矩 | 仿真限制 |
| --- | --- | --- | --- | --- |
| `cybergear` | `[10, 10, 10]` | 0.413 kg | 4 N·m | 4 N·m |
| `robstride03` | `[11, 11, 11]` | 1 kg | 20 N·m | 12 N·m |

这些共享仿真配置定义在 `byorobotsim/sim/core/physics_defaults.json`。
机器人文档不能覆盖电机限制或控制器增益。RobStride 的额定值保留为配置元数据，
仿真作用力仍受共享控制器的 12 N·m 限制。

机器人 YAML 不再包含 `cameras` 字段。解析物理机器人时，每个 `type: tool` 都会
自动从工具配置获得一台透视腕部相机。相机固定在工具基座上，随安装方向与扭转角运动，
不受夹指运动影响。相机 ID 为 `<module_id>_wrist_camera`，可通过 `robot.cameras`
查询已解析的相机。默认设置为 640×480 RGB、75° 垂直视场角和 0.005–5 m 裁剪范围。
相机复用原始 Gloria M 壳体与配套托架网格，并增加 55 g 质量；平行夹爪另有 12 g 安装垫块。
`<module_id>/wrist_camera` 暴露 +X 向前的中性相机坐标系。
相机 ID 不能与工作空间相机重复。安装位置、迁移方式和工具注释图及腕部视图的
渲染命令见双语[工具配置指南](../tool_profiles/README-zh.md)。

### `VoxelRobot`：网格单位拓扑

`VoxelRobot` 由 `VoxelRobotSpec` 创建，仅包含连接结构树：

- `VoxelModuleSpec` 和 `VoxelConnectionSpec` 是解析后的拓扑记录。
- `ArmModule` 为每个暴露的完整立方体表面提供一个端口。
- `JointModule` 在根块上提供 `<face>:0` 端口，在转动块上提供 `<face>:1` 端口。
- `ToolModule` 仅暴露其配置的安装面。
- `VoxelConnection` 记录有向父子模块面及其坐标系。
- `VoxelFace` 以体素单位保存面变换，`RobotFace` 是稳定的 `<owner>:<face>` 引用。

该层不包含物理比例、姿态、质量、材质、碰撞数据、关节限制或控制器参数。
使用 `module_faces()`、`children_of()` 和 `connection_transform()` 查询拓扑几何。
静态查看辅助函数 `show_voxel()` 可以在不启动物理仿真的情况下检查此层。

### `CompositeRobot`：物理关节系统

对持久化机器人使用 `CompositeRobot.from_spec(spec)`；仅有拓扑时使用
`CompositeRobot.from_voxel(voxel)`。物理模型采用
`byorobotsim/embodiments/arms/armbot/manifest.json` 中的 ArmBot 连杆物理参数
和共享控制器默认值：

- `cell_size_m` 固定为 `0.1` m。
- `ArmModule` 变为一个刚性 `PhysicalLink`，带长方体碰撞几何及每个单元的可视网格。
- `JointModule` 变为根部和转动 `PhysicalLink`，由旋转 `PhysicalJoint` 连接。
- `ToolModule` 解析其配置的连杆、可选夹指关节和自动腕部相机。
- 模块连接变为固定 `PhysicalJoint` 边。
- `MeshAsset`、`GeometrySpec` 和 `InertialSpec` 在任一后端序列化器运行之前解析。
- `JointControlConfig` 保存共享阻尼、转子惯量、关节及扭矩限制；
  `ControllerProfile` 提供共享 PD 增益。

解析后的图是扁平有序的，并通过 `module_links` 保留模块与坐标系的映射。
它还记录自碰撞检测中必须排除的机械连接对。机器人文档不能覆盖共享的
CyberGear 增益、阻尼或扭矩限制。

`JointPose` 是从所有旋转关节 ID 到弧度的完整映射。`forward_kinematics()`
要求恰好包含全部可动关节、数值有限且满足限制。常用操作如下：

```python
zero = robot.joint_pose_zero()
link_poses = robot.forward_kinematics(zero)
report = robot.check_collisions(zero)       # requires trimesh + python-fcl
robot.require_collision_free(zero)          # raises if collision is found
robot.visualize(zero)                       # static, no physics runtime
```

### 机器人安装

`RobotMount` 表示机器人某个面安装在一个 `WorkspaceFrame` 上；`primary` 安装点
确定机器人根姿态。`load_robot_mount()` 解析安装文档绑定，并校验安装面、相反法线、
直接工作空间表面及可用安装面积。`primary_robot_mount()` 获取唯一主安装点；
`resolve_robot_mount()` 计算机器人固定世界姿态。次安装点必须使用刚性根模块表面，
并解析到同一姿态，从而在不创建闭合运动链的情况下校验额外基座安装位置。

安装清单为各机器人实例选择命名布局区域。所选区域必须为允许 `robot_mount`
且有足够面积容纳机器人安装面的表面。

## 工作空间模型

`Workspace.from_yaml(path)` 使用
[`byorobotsim/schemas/workspace.schema.yaml`](../schemas/workspace.schema.yaml)
校验直接工作空间组合文档，再加载其 `workspace.layout.schema.yaml` 和
`workspace.style.schema.yaml` 来源。紧凑场景也可以使用内联的已解析工作空间。

布局负责几何、分组、绝对姿态、RoboCasa 风格的相对侧面及对齐放置、相机、安装点
和任务点。姿态接受标量在前的四元数、XYZ 欧拉弧度或轴角表示。
样式将语义键映射到基本体外观或配对标准化资产。

长方体和球的 `appearance` 可以包含纹理文件。路径相对于工作空间 YAML 解析，
`repeat` 提供两个正的材质重复系数。MuJoCo 将其序列化为纹理材质；
其他后端保留 `color_rgba` 作为外观回退值。

标准化 `object` 指向 `assets/objects/normalized/` 下同时包含 `model.xml` 和
`model.urdf` 的目录。解析器对该配对校验一次，MuJoCo 后端选择 XML，SAPIEN 选择
URDF，使环境文档无需指定后端相关的资产来源。

```text
Workspace
├── bodies: Mapping[str, WorkspaceBody]
│   └── fixed or dynamic rigid body; visuals, collisions, inertia, world pose
├── articulations: Mapping[str, WorkspaceArticulation]
│   ├── ArticulatedAsset: resolved link/joint tree with meshes
│   └── UrdfAsset: deferred URDF path, package directory, and scale
├── mount_surfaces: Mapping[str, WorkspaceSurface]
│   └── WorkspaceFrame(entity_id, optional link_id, local_pose) + size
├── task_sites: Mapping[str, WorkspaceSurface]
│   └── layout-owned spawn or interaction region
└── rendering: WorkspaceRendering
    ├── ambient light
    ├── WorkspaceCamera (optionally parented to a workspace frame)
    └── WorkspaceLight (directional or point, optionally parented)
```

`WorkspaceBody` 表示静态或动态刚体，动态刚体需要 `InertialSpec`。
`WorkspaceArticulation` 放置 `ArticulatedAsset` 或 `UrdfAsset`，可固定其根部，
并提供被动关节初始位置。`ArticulatedAsset` 校验由 `ArticulatedLink` 和固定、
旋转或移动 `ArticulatedJoint` 构成的单一连通连杆树。
`WorkspaceFrame` 引用一个刚体或关节系统中的命名连杆。
`WorkspaceSurface` 在该坐标系内声明可安装矩形。布局 YAML 通过
`robot_mount_sites` 和 `task_sites` 暴露这些表面。

`WorkspaceRendering.main_camera_id` 选择用于交互查看的已声明工作空间相机。
工作空间相机默认固定在世界坐标系，除非明确指定工作空间父坐标系；
机器人相机跟随其解析后的父连杆。

## 任务组合文档

任务清单由 [`byorobotsim/schemas/task.schema.yaml`](../schemas/task.schema.yaml)
校验。`RobotTaskGymnasium.build_scene()` 使用任务类的 `TASK_ID` 和仓库的
`byorobotsim/envs/` 目录，并约定以下目录结构：

```text
<repository>/byorobotsim/envs/
├── task/<category>/<task_id>.yaml
├── workspace/<workspace_type>/layouts/<layout_id>.yaml
├── workspace/<workspace_type>/styles/<style_id>.yaml
└── robot/<robot_id>.yaml
```

任务声明场景、`workspace_type`、语言和任务区域绑定。
`build_scene(robot_path=..., mount_path=...)` 分别接收硬件与安装配置。
调用方还可提供 `workspace_layout`、`workspace_style` 或随机种子。
结果保持为 `(robot, workspace, mounts, initial_pose)`。

硬件输入是由 `byorobotsim/schemas/robot.embodiment.schema.yaml` 校验的
模块化机器人 YAML：

```yaml
$schema: byorobotsim/schemas/robot.embodiment.schema.yaml
schema_version: '6.0'
grid_unit: 0.01
modules:
    - id: base
      type: arm
      size_units: [1, 1, 1]
connections: []
```

独立的安装清单声明实例、硬件输入键、可选初始关节位置和工作空间区域绑定：

```yaml
schema_version: '1.0'
robots:
    point_reach_arm:
        robot: robot
        mounts:
            ground_plate:
                role: primary
                robot_face: base_yaw_joint:-z
                region: primary_ground_mount
```

单个 `robot_path` 使用硬件键 `robot`。类似
`robot_path={"arm": "hardware/robot.yaml"}` 的映射可提供命名硬件输入。
路径相对于调用方工作目录。安装文档可以声明多个实例；运行时目前明确拒绝多个实例。
示例装配位于 `byorobotsim/envs/setup/point_reach` 和
`byorobotsim/envs/setup/tabletop`。门房和工作站任务没有默认装配，需调用方提供输入。

导入器将 URDF 连杆、关节、限制、几何和可选 SRDF 碰撞排除项标准化为与模块化 DSL
相同的 `CompositeRobot` 表示。缺失的 URDF 惯性参数根据碰撞几何保守估算，
关节作用力上限受共享控制器配置限制。

## 引擎架构

引擎边界负责有状态生命周期，边界之前的处理保持纯转换：

```text
Robot YAML -> RobotSpec -> VoxelRobot ─┐
                                       ├-> CompositeRobot
Embodiment manifest -> URDF/SRDF ──────┘
  -> Engine.serialize_robot() -> RobotDescriptionArtifact
  -> Engine.serialize_scene() -> SceneDescriptionArtifact     (optional task scene)
  -> Engine.create_runtime() -> BaseRuntime
  -> reset / set_targets or set_torques / step / capture / close
```

`get_engine("mujoco")` 或 `get_engine("sapien")` 返回新引擎。
每个引擎拥有当前已解析机器人、机器人产物、可选场景产物和至多一个运行时。

```python
from byorobotsim.sim import SimulationConfig, get_engine

engine = get_engine("mujoco")
robot_artifact = engine.serialize_robot(robot)
print(robot_artifact.format, engine.robot_xml)
runtime = engine.create_runtime(SimulationConfig(headless=True))
try:
    runtime.set_targets({"elbow": 0.25})
    runtime.step(100)
finally:
    engine.close()
```

创建完整任务场景时，在 `serialize_robot()` 之后调用
`serialize_scene(workspace, mounts=...)`。序列化另一机器人会关闭活动运行时，
并替换保留的机器人及产物。只有新的原生运行时成功创建后，才会替换旧运行时。
没有公共编译或准备阶段，原生加载属于 `create_runtime()` 的职责。

### 产物

`RobotDescriptionArtifact` 包含后端 XML、打包的二进制资产、中性 ID 到原生连杆、
关节及执行器名称的稳定映射，以及关节控制元数据。机器人产物不包含重力、时间步长、
安装方式、相机选择、初始姿态或控制模式。

`SceneDescriptionArtifact` 将机器人产物、`Workspace`、后端场景表示、解析后的
机器人根姿态及根部是否固定组合起来。MuJoCo 的机器人和场景均使用 MJCF；
SAPIEN 的机器人产物为 URDF，场景产物负责指引原生 SAPIEN 构造。

### `BaseRuntime` 契约

两个原生运行时提供相同的公共操作：

- `set_targets()` / `set_target()` 接收弧度位置目标。
- `set_torques()` / `set_torque()` 接收以 N·m 为单位的直接扭矩命令。
- `step(steps)` 推进整数物理步；`reset()` 恢复原始原生状态；`close()` 释放资源。
- `joint_ids`、`joint_states`、`get_joint_state()` 和 `get_joint_meta()`
  提供有序、标准化的机器人关节状态。
- `entity_pose()`、`body_state()`、`articulation_joint_state()`、
  `set_entity_pose()` 和 `set_articulation_joint_positions()` 访问工作空间状态。
- `contacts()` 和 `entities_in_contact()` 暴露标准化场景接触。
- `camera_ids` 和 `capture_camera()` 提供 RGB `CameraFrame` 对象。

`SimulationConfig` 提供物理时间步长（默认 `1/1000 s`）、重力、摩擦、PD 增益、
无窗口标志、可选图形请求和交互渲染频率。SAPIEN 推进每个物理步，但仅按
`interactive_render_fps`（默认 `60 Hz`）刷新交互查看器，避免在每个 1 kHz
物理步进行完整 GPU 渲染。目标命令使用共享的限力 PD 计算。直接扭矩命令绕过 PD，
但仍受解析后的物理关节扭矩限制。从仅物理运行时请求图像时抛出
`RenderingUnavailableError`。

## Gymnasium API

`RobotGymnasium` 为仅机器人运行时提供常规 Gymnasium 环境。
`RobotTaskGymnasium` 增加工作空间安装和任务钩子。

### 动作、观测与时序

默认 `joint_action_space="absolute_joint"` 时，机械臂动作使用以机器人实例 ID
为键的 `Dict`，其中各项为 `Box(-1, 1, ...)`。单机器人环境也使用此结构：
独立机器人以 `robot.name` 为键，任务使用安装清单中的实例 ID。
每个值表示线性映射到关节原生限制的**绝对位置目标**。各机器人的向量顺序由
`environment.action_ids_by_robot[robot_id]` 决定，逻辑夹爪控制位于机械臂关节之后。
可将期望目标转换为标准化动作：

```python
action = environment.targets_to_action(targets_rad)
observation, reward, terminated, truncated, info = environment.step(action)
```

`joint_action_space="delta_joint"` 时，机械臂动作表示每个控制步的直接关节增量。
默认范围为 `Box(-0.0625, 0.0625, ...)`：旋转关节单位为弧度，移动关节为米。
通过 `RobotGymnasiumConfig(joint_delta_limit=...)` 设置其他界限。
逻辑夹爪动作始终标准化在 `[-1, 1]` 内。

任务场景可在已声明的工作空间区域安装多个机器人。动作必须恰好包含声明的机器人 ID，
各向量尺寸正确且数值有限。所有机器人的目标均在共享物理时间段开始前应用。
可运行的双机器人示例见 `byorobotsim/envs/setup/README.md`。
`robot_ids`、`joint_ids_by_robot` 和 `action_ids_by_robot` 信息字段表明所属实例，
同时保持扁平的观测数组。

默认观测是字典，按同一关节顺序包含 `float32` 数组：

```text
joint_position          (joint_count,)
joint_velocity          (joint_count,)
joint_effort            (joint_count,)
camera_rgb              optional Dict[camera_id, uint8[height, width, 3]]
camera_depth            optional Dict[camera_id, float32[height, width]]
```

关节位置和速度使用各关节的原生坐标：角关节为弧度及弧度每秒，线性关节为米及米每秒。
角关节作用力为扭矩，线性关节作用力为力。`info["joint_coordinate_types"]`
标明各关节的坐标类型。

`RobotGymnasiumConfig.control_timestep` 必须为 `SimulationConfig.timestep`
的整数倍；每次 `step()` 在对应物理步数内保持目标。
达到 `max_episode_time_sec` 时截断回合。标准 `info` 包含仿真时间、关节 ID
和每动作物理步数；`timestep_info` 报告当前时序参数。

### 相机与视频

需明确启用视觉功能：

```python
from byorobotsim.sim import CameraVideoRecorder, RobotGymnasiumConfig

gym_config = RobotGymnasiumConfig(
    control_timestep=1.0 / 20.0,
    enable_visual=True,
    visual_observation_camera_ids=("door_overview", "end_effector_wrist_camera"),
)

with CameraVideoRecorder(
    environment,
    camera_ids=("door_overview", "end_effector_wrist_camera"),
    output_dir="runs/open_door/trial_001",
) as recorder:
    observation, info = recorder.reset()
    observation, reward, terminated, truncated, info = recorder.step(action)
```

视觉模式会在传入的仿真配置中启用图形。所选相机图像放入
`observation["camera_rgb"]`；`camera_frame(id)` 也可读取任意已声明相机的当前图像。
录像器按控制频率为每个相机 ID 写入一个 MP4，需要安装 `imageio[ffmpeg]`。

### 编写任务环境

仅机器人任务继承 `RobotGymnasium`，场景任务继承 `RobotTaskGymnasium`。
基础控制循环保持不变。常用钩子为 `on_reset()`、`before_step()`、`after_step()`、
`compute_reward()`、`is_terminated()`、`is_truncated()` 和 `get_task_info()`。

`RobotTaskGymnasium` 使用单一方法评估每个完成的控制时间段：

```python
from byorobotsim.sim import RobotTaskGymnasium, TaskEvaluation

class MyTask(RobotTaskGymnasium):
    def evaluate_task(self) -> TaskEvaluation:
        touching = self.runtime.entities_in_contact("target_a", "target_b")
        return TaskEvaluation(
            reward=1.0 if touching else 0.0,
            success=touching,
            metrics={"touching_target": touching},
        )
```

`TaskEvaluation` 包含有限奖励值、成功标志、可选失败标志和任意指标。
成功或失败都会终止回合。任务环境将任务状态与基本关节、相机观测分开保存。
设置 `RobotGymnasiumConfig(allow_privileged_obs=True)`，可将该状态纳入
`observation["privileged_obs"]`，默认省略。声明特权输入时，在初始化期间调用
`extend_observation_space()`，并在 `observe_task()` 中恰好返回这些值。
`JointTargetGymnasium` 是一个小型的仅机器人奖励示例。

## 模块索引

下图列出 `byorobotsim/sim/` 中的实现文件及其职责，保留英文路径与技术标识便于查阅：

```text
byorobotsim/sim/
├── __init__.py                         public package exports
├── core/
│   ├── __init__.py                     public model exports
│   ├── voxel.py                        voxel module/tree specs and topology resolution
│   ├── faces.py                        named port geometry and face-token parsing
│   ├── robot.py                        RobotSpec, physical robot, meshes, collision checks
│   ├── workspace.py                    workspace bodies, articulations, frames, rendering
│   ├── mount.py                        task mount validation and robot-root pose resolution
│   ├── camera.py                       neutral camera projection specs and resolved tool mounts
│   ├── spatial.py                      quaternion, transform, look-at, and inertia helpers
│   ├── types.py                        shared vector, quaternion, transform, and AABB types
│   ├── document_validation.py          YAML loading, schema validation, clear errors
├── engines/
│   ├── __init__.py                     engine public exports
│   ├── registry.py                     `get_engine()` backend factory
│   ├── base/
│   │   ├── __init__.py                 shared engine/runtime public exports
│   │   ├── artifact.py                 robot and scene artifact data contracts
│   │   ├── engine.py                   stateful `BaseEngine` lifecycle contract
│   │   ├── runtime.py                  state/config records and `BaseRuntime` contract
│   │   ├── scene.py                    engine-neutral scene validation
│   │   ├── naming.py                   deterministic backend native names
│   │   └── viewer.py                   minimal interactive-viewer contract
│   ├── mujoco/
│   │   ├── engine.py                   MuJoCo engine implementation
│   │   ├── runtime.py                  MuJoCo native loading, physics, state, cameras
│   │   ├── serializer_robot.py         CompositeRobot -> MJCF artifact
│   │   ├── serializer_scene.py         robot + workspace -> full MJCF scene
│   │   ├── camera.py                   neutral-to-MuJoCo camera pose conversion
│   │   ├── viewer.py                   MuJoCo viewer lifecycle
│   │   └── __init__.py                 MuJoCo exports
│   └── sapien/
│       ├── engine.py                   SAPIEN engine implementation
│       ├── runtime.py                  SAPIEN native physics, scene, state, cameras
│       ├── serializer_robot.py         CompositeRobot -> URDF artifact
│       ├── serializer_scene.py         scene preparation for SAPIEN runtime
│       ├── viewer.py                   SAPIEN viewer lifecycle
│       └── __init__.py                 SAPIEN exports
├── gym/
│   ├── __init__.py                     Gymnasium public exports
│   ├── base.py                         normalized joint-target Gymnasium control loop
│   ├── task.py                         workspace-aware task base and TaskEvaluation
│   └── recording.py                    named-camera MP4 Gym wrapper
└── rendering/
    ├── __init__.py                     rendering package marker
    └── static_viewer.py                topology/robot inspection without native physics
```

## 扩展规则

引擎无关概念放在 `byorobotsim/sim/core/` 或 `byorobotsim/sim/engines/base/`。
后端包可以导入已解析的核心模型和共享契约，但核心层不得导入 MuJoCo 或 SAPIEN。
新后端需实现 `BaseEngine`、转换相同的有序 `CompositeRobot` 图、提供
`BaseRuntime`，并保留中性运行时操作和稳定 ID。

序列化器负责翻译，不应成为第二份物理事实来源。机器人的质量、几何、限制、
控制器默认值、碰撞和相机分辨率均放在已解析核心模型中，由两个后端一致使用。

## 常用命令

```bash
# Entire simulator test suite
uv run python -m unittest discover -s tests -p 'test_*.py'

# One focused module
uv run python -m unittest tests.test_sim_extraction

# Repository-level simulation example
uv run python examples/robot/example.py

# Task examples
uv run python examples/demo/robosuite.py --task cube_stack
uv run python examples/task/wipe_window.py --headless
```

完整的任务构造与运行代码见 `examples/`，权威持久化文档格式见 `byorobotsim/schemas/`。

### 已安装任务的初始化与失败

`RobotTaskGymnasium` 在首个物理步之前及重置时，将机器人关节拟合到次刚性安装点。
求解期间工作空间初始关节固定。有界、确定性的多起点逆运动学纳入被动机器人关节，
将平移和方向误差匹配到 1e-6 米/弧度。配置的 `initial_pose_rad` 是分支选择种子，
并非硬约束。初始电机目标与求解姿态一致。

求解器拒绝机器人自碰撞；运行时还会拒绝报告机器人场景穿透超过 1 mm 的候选分支。
MuJoCo 在设置姿态时刷新接触；SAPIEN 接触描述上一个物理步，因此其步前场景碰撞
检查不能保证无碰撞。对该后端应提供合适的分支种子。L1/S1 门装配提供向外肘部种子，
并拟合到所选任务的门角度。

未找到兼容装配时，`sim.core.mount_initialization` 抛出
`MountInitializationError`（`ValueError`）。这是有界数值搜索，不是不可达证明，
也不是通用无碰撞运动规划器。主安装点仍要求固定的工作空间根部；运动连杆可作为
次安装点目标。直接使用引擎运行时不会触发任务逆运动学。

位置动作始终是有界电机目标，而非运动学瞬移。冲突目标可能产生保持力或移动被动
工作空间关节，单纯不一致并不是错误。每个任务控制时间段之后，如果安装残差非有限，
或分离超过 1 cm / 0.1 弧度，则抛出 `MountConstraintError`（`RuntimeError`），
后续任务步需先重置。这些容差允许数值柔顺性，不表示材料强度或真实安装破坏。
时间段内的失败会在该时间段结束时检测。
