# 第 2 层货架转移

工作空间：`06_parallel_shelves`。难度：**medium**。任务套件编号：**2**。

所有罐子的起点和目标均位于左右货架的第 2 层。

每项任务检查完整罐体轮廓、直立姿态、支撑接触、机器人释放状态以及稳定速度。每次重置最多发放一次成功奖励。共享资产和物理评估器位于 `suite06-medium-1`。

- `move_red_can_to_right_level_2_shelf`：将红色罐子从左侧第 2 层移到右侧第 2 层。
- `move_blue_can_to_left_level_2_shelf`：将蓝色罐子从右侧第 2 层移到左侧第 2 层。
- `swap_cans_across_level_2_shelves`：交换左右货架第 2 层的红、蓝罐子，并将绿色罐子放入左侧后方位置。
- `arrange_cans_on_right_level_2_shelf`：在右侧货架第 2 层从前到后依次摆放红、绿、蓝三个罐子。
- `put_green_can_between_red_and_blue`：将绿色罐子放入左侧货架第 2 层红、蓝罐子之间的中间槽位。

验证命令：`uv run python examples/task/validate_06_parallel_shelves.py --engine mujoco`。
