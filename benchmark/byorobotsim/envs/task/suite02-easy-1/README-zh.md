# 装配线金属方块搬运任务

本任务集包含五个与机器人硬件无关的任务，使用现有 `02_assembly_line`
工作空间（`workspace_type: assembly_line`）。每个任务各有一个 Python 实现和
一个同名 YAML 场景描述。所有任务共用 `assets/001/` 中的可移植资产。

| 任务 ID | 起始表面 | 目标表面 |
| --- | --- | --- |
| `move_box_left_to_machine` | 左侧传送带 | 机器工作台 |
| `move_box_right_to_machine` | 右侧传送带 | 机器工作台 |
| `move_box_machine_to_right` | 机器工作台 | 右侧传送带 |
| `move_box_machine_to_left` | 机器工作台 | 左侧传送带 |
| `move_box_left_to_right` | 左侧传送带 | 右侧传送带 |

## 工件与精确重置位姿

工件为 0.06 × 0.06 × 0.06 m 的实心缎面铝立方体，边和角的圆角半径为
0.002 m。质量约为 0.58153 kg，根据圆角网格体积及 2700 kg/m³ 的铝密度
计算。资产原点位于底面中心，质心位于原点上方 0.03 m。独立的凸碰撞网格
近似圆角视觉网格。两个引擎模型描述相同的自由刚体 `base` 链接、质量、
惯量和尺寸。MuJoCo 对 OBJ 视觉网格使用金属材质；SAPIEN 使用等价的
内嵌 glTF 金属材质，金属度为 1，粗糙度为 0.28。

重置姿态固定为单位四元数 `quaternion_wxyz: [1, 0, 0, 0]`，立方体各面
与工作空间坐标轴平行。位置和朝向均固定，不进行随机采样。标准场景贴面
逻辑让立方体底部初始位于支撑面上方 0.001 m，随后由物理引擎落稳。

| 起始位置 | 重置时资产原点，世界坐标，米 | 重置时立方体中心，世界坐标，米 |
| --- | --- | --- |
| 左侧传送带 | `[-0.75, -0.70, 0.851]` | `[-0.75, -0.70, 0.881]` |
| 右侧传送带 | `[0.75, -0.70, 0.851]` | `[0.75, -0.70, 0.881]` |
| 机器工作台 | `[0.00, 0.75, 0.851]` | `[0.00, 0.75, 0.881]` |

传送带起始位置在皮带宽度方向居中。靠近机器的皮带端部位于世界坐标
Y = −0.57 m；立方体最近的面位于 Y = −0.67 m，准确向内间隔 0.10 m。
按已确认的选择，该距离从皮带端部测量，而不是从更长的端部护罩测量。
机器起始位置位于现有 1.12 × 0.48 m 工作台的中心。现有主轴和工作空间
几何保持原始位姿，工作台中心位于主轴轴线前方。

## 成功评估

评估器将完整圆角视觉网格变换到实时目标表面坐标系。成功要求整个 XY
投影轮廓位于目标区域内，且最低顶点到支撑平面的距离不超过 0.005 m。
轮廓边界允许 0.000001 m 数值误差，以保持两个引擎结果一致。伸出目标
区域、悬在目标上方或落在支撑面下方的方块不会成功。

目标由 YAML 的 `region_bindings` 指定，可为 `machine_platform`、
`left_conveyor_work` 或 `right_conveyor_work`。最终朝向、速度、停留时间、
夹爪释放和运动轨迹均无额外要求。合格的最终摆放给予一次稀疏奖励 1，
并结束回合。重置会恢复精确初始位姿并清除奖励记录。非有限位姿判为失败。
可选特权观测包含 `box_frame` 和 `target_surface_frame`，均为形状 `(7,)`、
按 `[x, y, z, qw, qx, qy, qz]` 排列的 float32 世界位姿；info 包含轮廓边界余量
和支撑面高度误差。

## 使用与预览

使用不带数字前缀的导入路径。各类名与下方示例遵循相同规则，例如
`MoveBoxMachineToRightTask`。

```python
from byorobotsim.envs.task.assembly_line import MoveBoxLeftToMachineTask

env = MoveBoxLeftToMachineTask(
    robot_path="byorobotsim/envs/robot/door_robot.yaml",
    mount_path="examples/task/assembly_line.mount.yaml",
    engine="mujoco",  # 也可使用 "sapien"。
)
observation, info = env.reset(seed=0)
env.close()
```

上方现有机械臂仅用于演示环境构建。实际搬运应提供自己的机器人和匹配的
安装描述；任务集不包含搬运控制器。示例安装文件将 `base_yaw_joint:-z`
绑定至工作空间安装点 `m1`。

在仓库根目录执行：

```bash
uv run python examples/task/build_02_assembly_line.py
uv run python examples/task/render_02_assembly_line.py
uv run python examples/viewer/view_scene.py --suite suite02-easy-1 --task move_box_left_to_machine
```

渲染程序校验并组合五个任务描述，在 `runs/render/tasks/02_assembly_line/`
中保存各任务总览、方块特写、拼图和精确场景位姿。绿色覆盖层标记目标表面，
RGB 箭头标记机器人安装坐标系。`--task` 可选择单个任务，`--output` 可修改
输出目录。这些覆盖层仅用于预览。
