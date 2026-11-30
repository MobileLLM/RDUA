# 墙面钻孔任务

六个任务在 `04_wall_drilling` 工作空间中使用内置的被动 `driller` 工具。
每个任务都有独立的 Python 类和 YAML 标准描述。通过
`byorobotsim.envs.task.wall_drilling` 导入；`TASK_TYPES` 列出六个当前任务类。
这些任务替代原有的 `drill_hole_1` 至 `drill_hole_9`。

## 指令与完成条件

| 任务 ID | 标准指令 | 必须完成的行为 |
| --- | --- | --- |
| `drill_hole_5_and_withdraw` | Drill hole 5 and withdraw. | 对孔 5 完成有效的全深度插入，随后将整根钻杆退出至面板前方至少 5 mm |
| `drill_top_row` | Drill holes on the top row. | 以任意顺序完成孔 1、2、3 |
| `drill_four_corners` | Drill holes of the four corners. | 以任意顺序完成孔 1、3、7、9 |
| `drill_blue_ring` | Drill the hole with the blue ring. | 完成带可见蓝色圆环的孔，即孔 6 |
| `drill_left_to_right_diagonal` | Drill holes forming the left-to-right diagonal. | 以任意顺序完成左上孔 1、中心孔 5、右下孔 9 |
| `drill_center_and_below` | Drill the center hole and the hole directly below it. | 以任意顺序完成孔 5 和孔 8；两孔均须全深度插入并有钻杆与背板的接触 |

永久孔号按从左到右、从上到下排列：

```text
1  2  3
4  5  6
7  8  9
```

工作空间区域的行编号仍从下到上。`layout01` 的列坐标为
X = -0.300、0.000、+0.300 m，行高为 Z = 1.600、1.300、1.000 m。
`layout02` 由原 layout04 重命名，将孔 1、4、7 折到左侧垂直面板。
`layout03` 由原不规则 layout02 改成，保留固定的 ±0.050 m 孔位噪声，
并在两列之间增加直径 100 mm 的管道、两排之间增加向外伸出 200 mm 的搁板。
搁板上直径 116 mm 的开孔为管道留出间隙。这些构件具有实际碰撞几何，目标身份
仍由编号决定。原降低面板底边的 layout03 已移除。所有布局中的行、四角和对角线
都按展开后的编号面板定义。每个目标独立解析其面板和背板，因此多孔任务
可跨越互相垂直的钻入方向。三种布局均使用 `style01`。

蓝环任务只在孔 6 周围添加一个蓝色圆环，内半径为 12.5 mm，外半径约为
30 mm。圆环由 64 个重叠的条状视觉几何组成，不参与碰撞，也不遮盖 22 mm 孔口。
运行场景、场景查看器与目录预览使用同一个 `preview_workspace` 钩子。
其他任务以及纯工作空间视图没有蓝环。

## 物理评估与进度

一次有效插入必须在同一物理采样时刻满足全部条件：

- 场景中恰好安装一个内置钻头，并保留其 20 mm 圆柱钻杆碰撞几何。
- 钻杆前向轴指向目标孔内，从孔口至孔底的完整截面均能容纳于孔内，
  包括倾斜圆柱的椭圆截面。
- 达到 50 mm 孔底，接触容差为 0.05 mm，最大穿透量为 0.5 mm；较大的夹头保持在孔口外。
- 原生物理引擎报告该钻杆与目标面板背板之间的接触：后侧为
  `drill_backstop`，左侧为 `drill_backstop_left`。

每个目标孔只计数一次。完成的插入在不同控制周期之间持续记录，重复访问
同一个孔不会推进其他目标。只完成目标集合的真子集不能成功。
非目标孔不会推进进度，也不额外判定失败。多孔任务接受任意顺序，
最后一个孔插入完成后不要求退出。

对 `drill_hole_5_and_withdraw`，触底只记录插入完成，不终止回合。
随后必须在另一个采样时刻确认整根钻杆位于孔 5 所在面板平面前方至少 5 mm。
检查包含圆柱两端以及倾斜时的半径投影；仅将尖端移出面板不够。
初始就在面板外侧，或只进行浅插入后退出，均不能成功。

错误孔位、浅插入、面板正面或夹头接触、过度倾斜、侧向进入和过深穿透均不能
完成插入。每个物理时间步均采样，因此两次观测之间的短暂触底、插入和退出
事件也能保留。工具或面板位姿非有限或无效时，回合失败状态保持至重置。
成功时只发放一次稀疏奖励 1 并终止回合；重置清除全部插入、退出、失败和奖励记录。
不设速度、力度或停留时长要求，不模拟材料切削或电动主轴旋转。

## 观测与诊断

启用 `allow_privileged_obs=True` 后，`hole_frame` 为形状 `(N, 7)` 的 float32
数组，包含剩余目标孔口的世界位姿，顺序为 `[x, y, z, qw, qx, qy, qz]`。
坐标系 +Z 指向孔内，+X 对应面板 +X，+Y 对应面板 -Z。
剩余行保持任务目标的原始顺序，完成的目标会移除，成功后返回 `(0, 7)`。
退出任务在退出完成前始终保留孔 5 的一行。Gymnasium 使用堆叠的
`spaces.Sequence`，调用方必须处理变化的 N 及零行情况。
此接口替代原来的单个 `(7,)` 孔位姿。

`info` 报告目标、已完成、剩余、已退出、待退出的孔号及计数，并提供每个孔的
深度、孔内与夹头间隙、轴向对齐、原生接触和完全退出诊断。
在退出任务中，插入进度与任务成功是不同的状态。

## 使用、验证与预览

```python
from byorobotsim.envs.task.wall_drilling import DrillTopRowTask
from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig

env = DrillTopRowTask(
    robot_path="byorobotsim/envs/robot/wall_drilling_robot.yaml",
    mount_path="examples/task/wall_drilling.mount.yaml",
    workspace_layout="layout01",
    sim_config=SimulationConfig(headless=True, graphics=False),
    gym_config=RobotGymnasiumConfig(allow_privileged_obs=True),
)
observation, info = env.reset(seed=0)
# 使用标准位置控制动作字典，机器人键名为 drilling_robot。
env.close()
```

```bash
uv run python examples/task/build_04_wall_drilling.py
uv run python examples/task/validate_04_wall_drilling.py --engine both
uv run python examples/task/render_04_wall_drilling.py
uv run python examples/task/inspect_observations.py --suite wall_drilling
uv run python -m tools.catalogue.render_previews --workspace 04_wall_drilling --force
uv run python examples/viewer/view_scene.py --suite suite04-easy-1 --task drill_blue_ring
```

验证程序为九个孔求解真实安装机械臂的逆运动学，检查每孔 42 个无碰撞插入位姿
和重力力矩限制，并导出尖端位于孔口前方 30 mm 的各孔初始安装配置。
程序在 MuJoCo 和 SAPIEN 中检查六个任务、全部完成顺序的排列、重复和缺失目标、
错误孔位、接触身份、几何边界、退出历史与间隙、无效状态、短暂事件、观测、奖励和重置。
切换布局时使用 `--layout layout02` 或 `--layout layout03`，并指定独立的
`--output` 目录；加载保存的安装配置时也需选择对应布局。
报告与可重放的关节位姿默认位于 `runs/validation/04_wall_drilling/`。

这些验证检查评估器和运动学，不是自主多孔控制演示。渲染程序重放已验证的关节状态。
`robots/L01S01/001/` 中原有的编号孔视频是旧任务的历史产物，
不能作为修订任务完成的演示。目录渲染刷新三个工作空间场景和全部 18 个任务场景，
每个场景包含两张相机图像。
