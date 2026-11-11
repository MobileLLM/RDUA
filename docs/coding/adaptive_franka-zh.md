# 带可选模块化基座支架的 Franka

[English](adaptive_franka.md)

通过 `--robot-kind adaptive-franka`，设计智能体可以直接安装已安装的 Franka Panda，
也可以在调整基座位置有助于可达性或避障时，使用现有 arm 模块自由搭建刚性支架。
支架是可选的，在设计阶段改变 Franka 基座位置，
不增加可控制关节；任务仍由标准 Franka 和指定的替换工具执行。

```bash
uv run python -m codesign.coding \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model YOUR_MODEL_ID --robot-kind adaptive-franka
```

启动器导出并调用
[`deploy-adaptive-franka`](../../codesign/coding/.skills/deploy-adaptive-franka/SKILL.md)。
所有任务共享 `robot.yaml`、`mount.yaml` 和一至八个相同的安装实例，
每个任务使用自己的 `controllers/<task_id>.py`。

## Embodiment 与安装

导入机器人 schema 7.0 新增可选的 `base_structure`。参见完整的
[机器人示例](examples/adaptive_franka_robot.yaml)和[安装示例](examples/adaptive_franka_mount.yaml)。
这些示例用于检查加载和控制集成，并非任务解法。

直接安装时，完全省略 `base_structure`，并在主安装绑定中使用 `robot_frame: base`，
参见现有 [Franka 机器人](examples/franka_robot.yaml)和[直接安装](examples/franka_mount.yaml)示例。
无需添加占位支架。需要调整基座位置时，可在以下模块及拓扑约束内自由选择支架形状和尺寸。

| 字段 | 约定 |
| --- | --- |
| `grid_unit` | 固定为 `0.01` 米，与模块化 schema 6.0 相同 |
| `root_module` | 作为整个组合体根部的已声明模块 |
| `modules` | 现有 `arm` 模块，`size_units` 为正整数 |
| `connections` | 现有 `{a, b}` 面连接格式，组成一棵连通树 |
| `robot_attachment.structure_face` | 用于连接导入机械臂的未占用支架面 |
| `robot_attachment.robot_frame` | 导入机器人根安装坐标系；coding 策略要求为 `base` |
| `robot_attachment.mount_yaw` | 可选角度，单位为弧度，绕支架面外法线旋转 |

模块通过相反的带符号面连接。ID 必须唯一，所有模块必须连通，每个面只能使用一次。
机械臂连接使两个接触坐标系原点重合、法线相反，不提供任意平移。
支架复用现有 ArmBot 可视网格、碰撞包络、质量和实际物理间距
（目前每个名义 10 cm 拓扑方块的间距为 84 mm）。多方块模块保留现有端口约定，
在切向轴上以第一个方块定位。规划时应使用实际编译后的几何数据。

使用支架时，组合体以支架根模块为根，其未占用面导出为
`base_structure/<root_module>:<face>` 安装坐标系。在 mount schema 1.0 中通过
`robot_frame` 选择其中一个。已连接的面及连接 Franka 的面不能用于工作空间安装。
原有 `base` 仍属于 Franka 原始根 link，不能用作组合体的主安装点。

工作空间安装中的 `mount_yaw` 绕场景表面外法线旋转整个组合体，同样适用于墙面和天花板。
`robot_attachment.mount_yaw` 则调整 Franka 相对于支架的旋转。
实例 `initial_pose_rad` 继续用于指定复位姿态。固定支架 body 命名为
`base_structure__<module>`；保留的 Franka/工具关节 ID 和控制行为不变。
可移植规划模型包含支架及其碰撞几何。

## 宿主限制与评估

运行配置在接收候选前选定策略，YAML 和技能说明不能切换策略。
仿真尝试及最终提交冻结都调用同一套 `HardwarePolicy.write_candidate` 验证。

| 策略 | 支架规则 |
| --- | --- |
| `modular` | 使用 schema 6.0 和现有模块化机器人约束 |
| `franka` | 使用 schema 7.0；只要出现 `base_structure` 就拒绝 |
| `adaptive-franka` | 使用 schema 7.0；允许直接安装或提供有效的纯 arm 模块支架 |

两种 Franka 策略都要求来源恰为 `source: {embodiment: franka-panda}`，
仅替换 `panda_hand_joint` 且使用套件指定工具，只提交一份 `robot.yaml`，
并允许一至八个实例共享硬件 key `robot`。每个实例必须恰好使用一个主安装点：
无支架时使用 `base`，有支架时使用根模块未占用面。支架最多 256 个模块，每轴最多 100 个尺寸单位，
与模块化实验资源限制相同。空对象和 null 支架无效。

支架 link 使用真实惯性参数，通过固定关节连接。仿真器加载时验证引用、拓扑和安装坐标系。
仍需检查任务可达性、碰撞、工具方向、间隙和真实回合；schema 合法不能证明设计可行或结构强度。

Mobile-Franka 的 `module_cost` 按现有每模块计价规则仅计算支架模块，不包含 Franka
及导入的替换工具，多个安装实例的成本累加，无支架时成本为零。固定 Franka 结果继续省略模块成本。
控制器执行、尝试预算、最终种子和视频沿用现有[仿真器](simulator-zh.md)及
[评估流程](README.md)。
