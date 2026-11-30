# 左侧货架操作

工作空间：`06_parallel_shelves`。难度：**medium**。任务套件编号：**1**。

所有罐子的起点和目标均位于左侧货架。

每项任务检查完整罐体轮廓、直立姿态、支撑接触、机器人释放状态以及稳定速度。每次重置最多发放一次成功奖励。共享资产和物理评估器位于 `suite06-medium-1`。

- `move_red_can_to_left_level_1_shelf`：将红色罐子从左侧货架第 3 层移到左侧第 1 层。
- `move_green_can_to_left_level_2_shelf`：将绿色罐子从左侧货架第 3 层移到左侧第 2 层。
- `move_blue_can_to_left_level_3_shelf`：将蓝色罐子从左侧货架第 1 层移到左侧第 3 层。
- `gather_cans_on_left_level_2_shelf`：在左侧货架第 2 层从前到后依次摆放红、蓝、绿三个罐子。
- `sort_cans_across_left_shelf_levels`：将红色罐子放在左侧第 1 层、绿色放在第 2 层、蓝色放在第 3 层。

验证命令：`uv run python examples/task/validate_06_parallel_shelves.py --engine mujoco`。
