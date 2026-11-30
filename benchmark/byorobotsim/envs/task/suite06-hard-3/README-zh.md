# 全货架协同操作

工作空间：`06_parallel_shelves`。难度：**hard**。任务套件编号：**3**。

结合跨货架移动、交换、排序和集中摆放，覆盖左右货架的全部三层。

每项任务检查完整罐体轮廓、直立姿态、支撑接触、机器人释放状态以及稳定速度。每次重置最多发放一次成功奖励。共享资产和物理评估器位于 `suite06-medium-1`。

- `move_blue_can_to_right_level_1_shelf`：将蓝色罐子移到右侧第 1 层、绿色移到右侧第 2 层、红色移到右侧第 3 层。
- `swap_red_and_blue_cans`：跨货架交换红色和蓝色罐子，使其落在对应颜色标记内；绿色罐子保持在原标记内。
- `move_all_cans_to_red_rack`：将三个罐子全部集中到红色罐子最初所在的左侧货架。
- `distribute_cans_across_both_racks`：将红色罐子移到右侧第 1 层、蓝色移到左侧第 2 层、绿色移到右侧第 3 层。
- `reverse_cans_across_rack_levels`：将三个罐子从右侧货架移到左侧货架，同时颠倒其所在高度。
- `sort_cans_on_opposite_rack`：从左侧全部三层收集罐子，将红、蓝、绿依次放在右侧第 1、2、3 层。
- `exchange_cans_between_alternating_shelves`：将各罐子移到对面货架并轮换层数：红色到右侧第 2 层、蓝色到左侧第 3 层、绿色到右侧第 1 层。

验证命令：`uv run python examples/task/validate_06_parallel_shelves.py --engine mujoco`。
