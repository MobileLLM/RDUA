# 任务套件与观测

`byorobotsim/envs/task/` 下每个目录都是一个任务套件，名称为
`suiteNN-<difficulty>-<number>`，例如 `suite06-medium-2`。`NN` 是工作空间编号；
难度为 `easy`、`medium` 或 `hard`；末尾编号标识该工作空间内的套件。
每个套件只使用一个工作空间，同一工作空间可以拥有多个套件。

每个套件通过 `suite.json` 声明 `id`、`workspace`、`workspace_type`、
`difficulty`、`number`、便于阅读的 `name`，以及必需的末端执行器工具配置
`eef_tool`。套件发现和目录加载会根据
`byorobotsim/schemas/task.suite.schema.yaml` 校验文档，并检查工具是否已安装。
`eef_tool` 是套件内所有任务共享的单个字符串：台面擦拭使用 `polish_pad`，
墙面钻孔使用 `driller`，其他现有套件使用 `parallel_gripper`。例如：

```json
{
    "id": "suite03-easy-1",
    "workspace_type": "counter_wiping",
    "workspace": "03_counter_wiping",
    "eef_tool": "polish_pad",
    "difficulty": "easy",
    "number": 1,
    "name": "Counter Wiping 1"
}
```

套件内所有任务 YAML 必须使用相同的
`workspace_type`。任务 ID 在整个任务库中唯一。每个任务都有同名的 snake-case
Python 模块和 YAML 文档，并注册在所属套件的 `TASK_TYPES` 中。
Python 导入使用下划线，例如 `byorobotsim.envs.task.suite06_medium_2`。
原有工作空间导入路径（如 `byorobotsim.envs.task.parallel_shelves`）汇总该工作空间
的所有套件。工作空间有多个套件时，路径解析必须指定具体套件 ID。

共享私有辅助模块和标准化对象资源可以保存在第一个套件中。其他套件导入共享辅助
模块，并使用相对于各自 YAML 文件的资源路径，避免复制资源。顺序任务评估器在
每个物理时间步采样中间操作，并在重置时清空历史。每个任务对应一个同名 Python
模块和 YAML 真值文档，例如 `open_door.py` 与 `open_door.yaml`。


设置 `RobotGymnasiumConfig(allow_privileged_obs=True)` 后，以下字段出现在
`obs["privileged_obs"]` 中；关闭此选项时不会提供这些字段。
所有值均为 NumPy `float32` 数组。坐标系或位姿的形状为 `(7,)`，按
`[x, y, z, qw, qx, qy, qz]` 排列：前三项为世界坐标中的位置（米），后四项为
WXYZ 四元数。关节字段的形状与单位由 YAML 声明：铰链位置使用弧度，
滑动关节位置使用米。

## YAML 声明

在每个任务的真值 YAML 中声明扩展观测接口：

```yaml
extended_observations:
    door_joint_state:
        shape: [1]
        description: Live angle of the selected door hinge in radians.
    door_joint_target:
        shape: [1]
        description: Desired door hinge angle in radians.
```

映射的键名必须与 `obs["privileged_obs"]` 中返回的键名完全一致。
每项必须包含 `shape` 和 `description`；所有值均为 float32 数组。
形状维度必须为正整数，但第一维可以使用 `N` 表示变长行数（包括零）。
擦拭任务声明为 `shape: [N, 7]`。没有扩展观测的任务可以省略此映射或使用 `{}`。

目录根据这些声明，在展开的任务卡片中显示键名、维度和说明表格。
Python 仍负责定义 Gymnasium 空间并计算实时值。请保持 YAML 与 Python 接口同步；
`examples/task/inspect_observations.py` 除检查观测空间成员关系外，还会根据 YAML
检查键名集合、形状和数据类型是否完全匹配。

## 各套件字段

| 套件 / 操作 | 扩展观测字段 |
| --- | --- |
| 门：打开 / 关闭 | `door_joint_state`、`door_joint_target` |
| 装配线：方块搬运 | `box_frame`、`target_surface_frame` |
| 台面擦拭：全部任务 | `spot_frame`，形状 `(N, 7)` |
| 实验室：培养箱开门 / 关门 | `door_joint_state`、`door_joint_target` |
| 实验室：试管 / 玻璃杯搬运 | `object_pose`、`target_surface_frame` |
| 服务器机柜：全部任务 | `door_joint_state`、`door_joint_target` |
| 服务器机柜：控件序列 | 必需的 `green_button_pose`、`yellow_button_pose` 和/或 `red_switch_pose` |
| 服务器机柜：双红色开关 | 左侧 `red_switch_pose`、`right_red_switch_pose`，以及左柜门状态/目标 |
| 平行货架：罐体搬运 | `object_frame`、`target_surface_frame` |
| 实验室 / 机床照料：顺序操作 | `sequence_state`，以及物体和门/抽屉字段 |
| 机床照料：抽屉任务 | `drawer_joint_state`、`drawer_joint_target` |
| 双腔室：组合操作 | `sequence_stage`、按钮/门的位姿和行程、采样盒/插槽位姿 |
| 墙面钻孔：全部任务 | `hole_frame`，形状 `(N, 7)` |

门的目标值表示期望角度，而非成功容差。门套件使用资产完全打开或完全关闭的
端点；培养箱和机柜的开门目标为 `pi / 3`，关门目标为零。
评估器保留现有端点容差和开门阈值。最终需要关门的机柜序列在记录所需按钮事件后，
将柜门目标从 `pi / 3` 切换为零。

物体坐标系表示当前选中工件根节点的实时位姿；货架搬运任务提供目标罐体，排列任务提供所有罐体及目标的位姿。
目标表面坐标系由承托实体或连杆的实时位姿与区域局部坐标系组合得到，包含方向。
机柜控件位姿（`green_button_pose`、`yellow_button_pose`、`red_switch_pose`）表示资产中
必需移动连杆原点的实时位置与方向，并非末端执行器目标或固定按压方向。
双开关任务使用 `red_switch_pose` 表示左侧摇臂，并额外提供 `right_red_switch_pose`；
继承的柜门状态与目标字段对应左侧机架。
孔位坐标系以孔口为原点：+X 对应面板 +X，
+Y 对应面板 -Z，+Z 沿面板 +Y 指向孔内。钻孔任务按目标顺序提供剩余孔位的各行，
完成的孔会移除；孔 5 退出任务在整根钻杆退出至面板前方 5 mm 前始终保留该行。
全部完成后返回 `(0, 7)`，重置恢复全部目标。

## 擦拭目标

`spot_frame` 提供剩余目标中心的世界坐标系。X/Y 轴沿斜板表面，+Z 指向上表面外侧。
将擦拭垫工作面中心放在目标中心，并使工作面法向朝向斜板，即可覆盖整个目标。
实际接触位姿仍需结合工具几何和机器人运动学；仅到达坐标点而没有擦拭垫物理接触
不会清除目标。

单个色斑在被接触中的擦拭垫完整覆盖前始终提供一行。整面擦拭将现有内缩正方形
划分为边长不超过 `(pad_diameter - 0.02) / sqrt(2)` 米的单元。
每个单元的对角线都能被配套 100 mm 擦拭垫覆盖，垫中心与单元中心重合时至少保留
10 mm 径向余量。只有四个角都位于接触中的擦拭垫圆柱内，单元才会消失。
圆形色斑要求完整圆盘（包括边缘）被覆盖。接触判断允许 1 mm 轴向求解器柔性误差。

已清除的行会移除，其余行保持原有网格顺序。全部清除后返回形状 `(0, 7)` 的
`float32` 空数组。Gymnasium 使用 `spaces.Sequence(frame_space(), stack=True)`
声明此变长数组；调用方必须处理 N 的变化及零行情况。重置恢复所有行，并按种子
复现色斑位置。覆盖率及其他评估诊断保留在 `info` 中，不再作为这些控制器观测字段。

## 查看实时接口

在仓库根目录运行：

```sh
uv run python examples/task/inspect_observations.py
uv run python examples/task/inspect_observations.py --suite suite03-easy-1 --task wipe_red_spot --values
uv run python examples/task/inspect_observations.py --suite suite07-medium-2 --engine sapien
```

示例重置每个选定任务，将初始关节目标保持一个控制步，检查观测是否符合声明的空间及
YAML 声明，并打印字段形状。使用 `--steps 0` 可仅查看重置观测。默认选择 `layout01` / `style01`；
其他布局必须支持示例机器人的安装位。
