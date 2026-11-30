# 吧台椅子任务

中等难度套件 `suite05-medium-1` 包含七个与机器人设计无关的任务，均支持 `05_bar_counter` 的三个布局，使用 `style01`。
每个任务都有独立的 Python 实现和规范 YAML 场景。套件通过
`byorobotsim.envs.task.bar_counter` 导入，`TASK_TYPES` 按用户要求的任务顺序排列。
单独加载工作空间时，吧台仍为空。

`references/stool.png` 仅用于椅子外观参考：圆形软包座面、外露金色座圈、四根细长
外撇金色椅腿、圆形脚踏环及小型深色护地脚垫。图中的文字不属于任务指令。
三个任务本地标准化资产具有一致的 MJCF/URDF 几何、4.5 kg 正质量和有效惯量，
视觉网格不参与碰撞，独立圆柱碰撞体保留椅架及脚踏环的开放空间。

| 座面颜色 | 高度 | 距 0.80 m 开口顶部的余量 | 资产 |
| --- | --- | --- | --- |
| 黑色 | 0.74 m | 0.06 m | `assets/001` |
| 藏青色 | 0.62 m | 0.18 m | `assets/002` |
| 栗红色 | 0.68 m | 0.12 m | `assets/003` |

所有椅架共用有光泽的金色材质。高度按安装横带下方的最小净空选择，椅子进入
吧台下方时同样可以通过。椅子为刚体，不含升降关节。原创程序化网格近似参考图；
软包使用平滑哑光材质，未模拟织物微纹理。脚踏环碰撞由 32 段短圆柱构成。

任务通过 `preview_workspace` 添加三个无碰撞的地面彩色圆盘，半径均为 0.32 m。
直吧台布局中，圆心由命名目标区域确定：黑色 `[-0.86, -0.10, 0]`、
藏青色 `[0, -0.10, 0]`、栗红色 `[0.86, -0.10, 0]`。`layout02` 的栗红圆
移至右侧延伸段下方的 `[0.49, -1.10, 0]`；`layout03` 的藏青圆移至 T 形中段
下方的 `[0, -1.10, 0]`。左、中、右按世界 X 轴从小到大定义。
所有任务均保留三个圆，包括仅生成一把椅子的任务。

| 序号 | 任务 ID | 初始椅子 | 目标状态 |
| --- | --- | --- | --- |
| 1 | `pull_chairs_to_matching_circles` | 三把椅子在圆外附近按种子随机生成，距同色圆心约 0.60–0.88 m | 三把椅子同时进入各自同色圆 |
| 2 | `pull_black_chair_to_black_circle` | 仅黑椅，位于栗红圆 | 黑椅进入黑圆 |
| 3 | `swap_maroon_and_navy_chairs` | 栗红椅在黑圆，藏青椅在藏青圆 | 栗红椅进入藏青圆，藏青椅进入黑圆 |
| 4 | `pull_chair_to_rightmost_circle` | 仅一把黑椅，在前方地面按种子随机放置 | 黑椅进入最右侧栗红圆 |
| 5 | `swap_left_and_right_chairs` | 三把椅子位于各自同色圆 | 黑椅与栗红椅交换，藏青椅留在中间 |
| 6 | `move_chairs_outside_circles` | 三把椅子位于各自同色圆 | 每把椅子完全离开所有圆，至少留出 20 mm 间距 |
| 7 | `sort_chairs_by_height` | 三把椅子随机排列在圆上，排除已经正确排序的情况 | 从左到右：藏青椅（最低）、栗红椅、黑椅（最高） |

任务 3 按已确认的要求交换栗红椅和藏青椅。任务 6 将“移到圆外”解释为三把椅子
均完全离开所有圆。任务 7 按高度排序，不按圆的颜色匹配；五种初始排列均需要移动。
任务 4 随机化一把黑椅的位置；任务 1 在各自同色圆前方的独立通道内随机生成椅子。
`layout02` 的藏青椅起始通道向左移动以避开栗红圆。两个修订布局的单椅起始区均向前移动，
以避开延伸台面。`reset(seed=...)` 与场景浏览器及目录预览
采用相同采样；规范 YAML 保存种子 0 相对于命名区域的偏移量，起始位置随布局变化。

成功要求全部目标同时满足。圆内目标要求完整视觉投影轮廓位于圆盘内，且椅子根节点
中心与圆心的距离不超过 60 mm。每把椅子必须在竖直方向 5 度以内，距地面不超过
4 mm，与地面存在物理接触，线速度不超过 0.025 m/s、角速度不超过 0.15 rad/s，
机器人已释放，并且不接触其他椅子或固定物。完整轮廓还必须保持在房间地面范围内。
任务 5 还检查中间藏青椅。任务 6 计算每个圆到每把椅子完整投影凸轮廓的距离，
因此即使椅子中心已在圆外，只要椅腿仍与圆重叠就不能成功。进入另一个圆、悬空、
倾倒、抓持、仅完成部分交换、颜色错误，以及仅让椅子中心越界，均不能完成任务。

这些任务评估最终放置状态，不限制具体拉动轨迹。数值无效的位姿会使回合失败。
成功时每回合仅奖励一次 1 分并终止，重置会清除奖励记录。

特权观测按 YAML 场景顺序提供 `chair_frames` 和 `chair_heights`，按从左到右顺序
提供 `circle_frames`，并提供每把椅子的 `goal_circle_indices`（0/1/2，-1 表示
离开所有圆）。任务信息还报告椅子 ID、目标映射和随机初始位置。详细评估指标包括
支撑、释放、速度、竖直度以及几何余量。

```bash
uv run python examples/task/build_05_bar_counter.py
uv run python examples/task/validate_05_bar_counter.py --graphics
uv run python -m tools.catalogue.render_previews --workspace 05_bar_counter --force
uv run python examples/task/render_05_bar_counter.py
uv run python examples/viewer/view_scene.py --suite bar_counter --task sort_chairs_by_height --layout layout03 --style style01
```

在 MuJoCo 和 SAPIEN 中对三个布局的全部七个任务进行验证。检查包括资产可移植性、
几何和惯量一致性、落稳、种子重置与预览一致性、正向目标、部分完成、错误圆、轮廓重叠、悬空、倾斜、
运动、缺少支撑、机器人接触，以及奖励和重置行为。运动及接触反例通过注入引擎
无关的状态记录验证；受控原生位姿用于验证评估器，不代表机器人控制器完成演示。
`examples/task/bar_counter.mount.yaml` 将现有 `door_robot.yaml` 安装在台面底部的 `m1`。
`layout02` 验证使用 `examples/task/bar_counter_layout02.mount.yaml`，使同一台机器人
停放时背向右侧延伸段。

跟踪保存的相机图像位于 `preview/L<layout_number>_S01_<task_id>_main.png`。多角度资产检查图
和各布局任务拼图位于 `runs/render/tasks/05_bar_counter/`；验证报告保存为
`runs/validation/05_bar_counter.json`。
