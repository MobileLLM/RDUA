# Open incubator labware transfers

任务套件 `suite07-medium-2` 仅使用工作空间 `07_laboratory`。难度：**medium**。任务数量：**6**。

- `move_glass_s2_to_tray`
- `move_glass_tray_to_s1`
- `move_tube_r2_to_s1`
- `move_tube_r2_to_r6`
- `move_tube_s1_to_r1`
- `move_tube_s2_to_r3`

任务 YAML 声明初始关节状态和场景物体。顺序任务在每个物理步采样，要求出现中间状态，拒绝在获得操作通道前执行搬运，并在重置时清空历史。每个成功回合只奖励一次。

共享资源和私有评估器保存在该工作空间的第一个套件中，其他套件通过显式路径引用。

使用以下命令刷新所有兼容布局和相机预览：

```sh
uv run python -m tools.catalogue.render_previews --workspace 07_laboratory
```

`move_tube_r2_to_r6` 初始位于架孔 02，要求试管直立插入架孔 06，由试管架承托、静止且已释放。放入其他孔或悬空均不能成功。
