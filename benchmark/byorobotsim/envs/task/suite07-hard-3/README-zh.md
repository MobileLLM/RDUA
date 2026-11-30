# Ordered laboratory workflows

任务套件 `suite07-hard-3` 仅使用工作空间 `07_laboratory`。难度：**hard**。任务数量：**5**。

- `move_tube_r1_via_r5_to_r6`
- `open_incubator_move_glass_to_tray`
- `open_load_glass_close_incubator`
- `open_unload_tube_r4_close_incubator`
- `put_tube_r4_in_incubator_close`

任务 YAML 声明初始关节状态和场景物体。顺序任务在每个物理步采样，要求出现中间状态，拒绝在获得操作通道前执行搬运，并在重置时清空历史。每个成功回合只奖励一次。

共享资源和私有评估器保存在该工作空间的第一个套件中，其他套件通过显式路径引用。

使用以下命令刷新所有兼容布局和相机预览：

```sh
uv run python -m tools.catalogue.render_previews --workspace 07_laboratory
```
