# 台面擦拭任务

六个 MuJoCo 任务使用 `03_counter_wiping` 倾斜或垂直板面的擦拭面：
`wipe_whole_surface`、`wipe_red_spot`、`wipe_upper_half`、`wipe_in_order`、
`wipe_all_red` 和 `wipe_around`。从 `byorobotsim.envs.task.counter_wiping`
导入 `TASK_TYPES` 或相应任务类。原来的单蓝点和单黑点任务已移除。

所有任务使用现有的直径 10 cm 刚性 `polish_pad` 工具和位置控制。
不要求特定力、速度、停留时间或重复次数。只有擦拭垫的碰撞几何体真正接触
斜板上表面才能清除污渍；悬停、机械臂或外壳接触、侧面及底面接触都不能清除。
每个物理步都会采样接触。方格的四个角全部位于接触中的圆柱擦拭垫内才会消失，
轴向允许 1 mm 的接触顺应误差。圆点必须连同边缘一起完全包含在一个接触垫内。
这是几何接触近似，并非材料去除模型。

## 任务

- **整面擦拭：** 清除居中的黑色正方形，其边缘距离斜板边界至少 5 cm。
  layouts01-03 的正方形为 52 x 52 cm、100 格。必须清除全部格子。
- **红点擦拭：** 清除一个由种子决定的红点，直径均匀分布在 2-3 cm。
  保持原来单红点任务的行为。
- **上半面擦拭：** 整个矩形表面初始为黑色。清除上坡半面，即表面局部坐标
  X > 0 的全部格子。细黄色线标出中线。任何机器人接触或接触中的擦拭垫轮廓
  进入 X < -0.01 m 区域会立即失败，允许中线下方 1 cm 的越界容差。
  下半面保持黑色，不计入成功条件。目标不留外边缘空白，必须清除完整上半面。
  每格边长不超过 5 cm，并且中线恰好是格子边界。
- **顺序擦拭：** 三个随机圆点必须按**红、蓝、黑**顺序完全清除。
  提前碰到后续圆点的任何部分都会立即失败。允许再次接触已清除的位置。
  同一物理步内同时碰到当前圆点和后续圆点，优先判为失败。
- **擦除全部红点：** 任意顺序清除三个随机红点。两个蓝点必须保持未触碰。
  任何部分碰到蓝点都会失败，即使同一物理步恰好清除了最后一个红点。
- **绕障擦拭：** 清除围绕中央固定方块的黑色方环污渍。方块尺寸为
  12 x 12 x 8 cm，与斜板对齐，在各坡度下均固定不动，并具有真实箱体碰撞。
  通过排除完整格子，在方块周围保留至少 6 cm 的干净间隙；方环外缘距离
  斜板边界至少 5 cm。方块及干净间隙不属于清除目标。

顺序和全部红点任务中的圆点半径均匀分布在 1.5-2.5 cm，且与颜色无关。
圆心间距至少 14 cm，距离斜板边缘至少 6 cm，使半径 5 cm 的擦拭垫可以
安全接近目标。`reset(seed=...)` 控制位置和半径；相同种子可复现。

禁触区域检查包括实际机器人接触点，以及接触中擦拭垫的完整轮廓，能检测垫边缘
的局部重叠。轮廓由有限圆柱与表面的交集构成，并裁剪到斜板边界；采用 1 mm
轴向顺应误差和保守的 128 边圆柱近似，径向额外误差小于 0.02 mm。
悬停在禁区上方不会失败。失败状态保持到重置，结束回合且奖励为 0。
合法成功结束回合，奖励 1，仅发放一次。评估提供 `failure_reason` 以及
覆盖率或已清除圆点数量等进度信息。

## 观测与预览

启用 `allow_privileged_obs=True` 时，`spot_frame` 返回剩余合法目标的世界位姿，
格式为 float32 `(N, 7)` 数组，列顺序为 `[x, y, z, qw, qx, qy, qz]`。
局部 +Z 沿表面外法线。方格任务返回未清除目标格；全部红点任务返回剩余红点；
顺序任务只返回当前允许擦除的一个圆点。完成后形状为 `(0, 7)`。
顺序与全部红点任务还提供 `forbidden_frame`，分别表示按要求顺序排列的后续
圆点，或两个受保护的蓝点。字段采用堆叠的 Gymnasium `spaces.Sequence`。

清除后对应格子或圆点消失。重置恢复全部初始标记，并清除进度和失败历史。
下半面标记及蓝色干扰点保持可见。目录及场景浏览器使用与运行时相同的程序化
标记和固定障碍物；相同预览种子对应 `reset(seed=...)`。
目录预览使用种子 0。仅工作空间的预览不包含污渍或方块。

六个任务均支持 layouts01-03 和 `style01`，目标几何跟随所选板面的尺寸和方向，
包括 layout03 位于 X = 0.60 m 的垂直擦拭面。

```bash
uv run python examples/task/run_03_counter_wiping.py --task wipe_in_order --seed 42 --steps 1
MUJOCO_GL=egl uv run python examples/task/run_03_counter_wiping.py --task wipe_around --layout layout03 --output runs/render/03_counter_wiping/around.png
uv run python examples/task/render_03_counter_wiping.py
uv run python examples/task/render_03_counter_wiping_variants.py --layout layout01 layout02 layout03
uv run python -m tools.catalogue.render_previews --workspace 03_counter_wiping --force
```

运行示例默认使用 `tool_polish_pad.yaml` 和天花板安装点 `m1`；可通过
`--robot`、`--mount`、`--layout`、`--style` 选择其他配置。
它只保持初始关节位置。现有渲染示例使用自由接触探针演示完整正方形擦除。
变体渲染程序将初始、完成和禁触接触图像以及 `report.json` 保存到
`runs/render/03_counter_wiping/variants/`。它用受控探针验证原生接触清除、
方块的物理阻挡、失败终止、重置、观测空间及单次成功奖励；该演示禁用机械臂碰撞。
这些示例不包含机械臂策略，也不代表已验证新任务的机械臂可达性。
已有机器人演示日志作为原始任务的历史记录保留。
