# 门操作任务

本任务套件使用工作空间 `01_door`（`workspace_type: door`）。每个 Python
任务均有同名 YAML 文件，定义标准任务指令和重置姿态。

| 任务 | 重置时的铰链姿态 | 成功时的最终姿态 |
| --- | --- | --- |
| `open_door` / `OpenDoorTask` | 完全关闭，0 弧度 | 距完全打开位置不超过行程的 2%（物理限位内至少打开 88.2°） |
| `close_door` / `CloseDoorTask` | 完全打开，铰链上限（90°） | 距关闭位置不超过行程的 2%（物理限位内打开角度至多 1.8°） |

评估器读取所有门铰链：所有布局中的 `door/door_hinge`，以及 `layout02` 中的
`door/door_hinge_right`。`layout02` 的两扇门均从任务规定的重置端点开始，
必须同时到达各自目标的 2% 容差内；仅完成任意一扇门不会成功。
评估器根据每个铰链各自的资产限位计算开门百分比，
不截断数值；中间姿态和大幅超出限位的姿态不满足成功条件。非有限位置使任务
失败。成功仅依据当前最终姿态，不要求速度或停留时间。阈值比较允许 float32
舍入误差，以保证两个引擎的结果一致。每轮首次成功奖励为 1，
并结束任务；重置时恢复 YAML 中的姿态并清除奖励记录。特权观测仅包含
`door_joint_state` 和 `door_joint_target`，均为单位弧度的 float32 数组；
`layout02` 中形状为 `(2,)`，其他布局中为 `(1,)`。元素顺序与
`info["door_joint_ids"]` 一致，`door_hinge` 排在首位。目标值为各铰链完全打开或关闭的端点。
Info 和评估指标为每个铰链提供 `<joint_id>_position_rad`、
`<joint_id>_open_percent` 和 `<joint_id>_error_percent`。
`door_open_percent` 及单数位置、限位字段仍表示主铰链；
`door_error_percent` 表示所有门扇中的最大目标误差。

使用稳定的不含编号的 Python 导入路径：

```python
from byorobotsim.envs.task.door import OpenDoorTask, CloseDoorTask

env = OpenDoorTask(
    robot_path="byorobotsim/envs/robot/door_robot.yaml",
    mount_path="examples/workspace/door.mount.yaml",
)
observation, info = env.reset(seed=0)
env.close()
```

在仓库根目录执行以下命令，无窗口验证两个任务：

```bash
uv run python examples/task/validate_01_door.py
uv run python examples/task/validate_01_door.py --engine sapien
```

验证程序覆盖全部三个布局，直接将原生铰链设置到已知姿态，检查初始状态、端点容差、中间姿态、
超出限位的姿态、Gymnasium 终止信号、单次成功奖励、重复重置，以及 `layout02` 中仅完成任意一扇门的情况。
该程序验证评估逻辑，不演示机器人控制策略。

在场景浏览器中预览任务初始场景：

```bash
uv run python examples/viewer/view_scene.py --suite suite01-easy-1 --task open_door
uv run python examples/viewer/view_scene.py --suite suite01-easy-1 --task close_door
```
