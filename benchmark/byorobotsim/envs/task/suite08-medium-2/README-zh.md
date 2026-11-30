# Open drawer battery handling

任务套件 `suite08-medium-2` 仅使用工作空间 `08_machine_tending`。难度：**medium**。任务数量：**5**。

- `move_blue_battery_to_middle_rack`
- `move_green_battery_to_bottom_drawer`
- `move_red_battery_to_bottom_rack`
- `push_red_battery`
- `switch_red_green_battery`

任务 YAML 声明初始关节状态和场景物体。顺序任务在每个物理步采样，要求出现中间状态，拒绝在获得操作通道前执行搬运，并在重置时清空历史。每个成功回合只奖励一次。

共享资源和私有评估器保存在该工作空间的第一个套件中，其他套件通过显式路径引用。

使用以下命令刷新所有兼容布局和相机预览：

```sh
uv run python -m tools.catalogue.render_previews --workspace 08_machine_tending
```
