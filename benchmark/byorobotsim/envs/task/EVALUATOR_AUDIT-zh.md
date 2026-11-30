# 任务评估器审计 — 2026-11-08

[English report](EVALUATOR_AUDIT.md)

## 结果与范围

审计了 **20 个任务套件中的全部 100 个注册任务**，覆盖所有已编写的
`layout01`–`layout03` / `style01` 组合。修复后，**300 个 MuJoCo 任务/布局/风格
案例全部通过**。所有受支持工作空间额外通过 **282 个 SAPIEN 案例**，合计
**582 个任务/引擎/布局案例**。目录发现过程没有错误，确认共有 100 个任务、
300 个兼容任务场景。

三个子代理分别独立复查了工作空间 01–04、05–07、08–10。第 1–5 节的五项修复
在本轮复查开始前已存在，本轮保留并验证了这些修改。本轮另外发现并修复了
倾斜擦拭垫导致的错误拒绝和回合时长统计错误，详见第 6–7 节。已有门任务修改和
椅子套件更名为 `suite05-medium-1` 的变更均保留。

| 工作空间 | 套件数 | 任务数 | MuJoCo 案例 | 额外 SAPIEN 案例 |
| --- | ---: | ---: | ---: | ---: |
| 01 门 | 1 | 2 | 6 | 6 |
| 02 装配线 | 1 | 5 | 15 | 15 |
| 03 台面擦拭 | 1 | 6 | 18 | 当前任务不支持 |
| 04 墙面钻孔 | 1 | 6 | 18 | 18 |
| 05 吧台 | 1 | 7 | 21 | 21 |
| 06 平行货架 | 3 | 17 | 51 | 51 |
| 07 实验室 | 3 | 13 | 39 | 39 |
| 08 机床上下料 | 3 | 15 | 45 | 45 |
| 09 服务器机柜 | 3 | 14 | 42 | 42 |
| 10 双腔室 | 3 | 15 | 45 | 45 |
| **合计** | **20** | **100** | **300** | **282** |

## 已确认的错误与修复

### 1. 可能漏检对受保护擦拭区域的接触

**错误接受：** 在 `wipe_all_red` 和 `wipe_in_order` 中，较宽的机器人平面可能
覆盖受保护的蓝色污点或尚未轮到的目标，但 MuJoCo 报告的所有接触顶点都位于
该圆盘之外。原评估器只检查这些顶点，因此漏掉顶点之间的接触。

修改了 `suite03-easy-1` 中的 `_multi_spot_task.py`，逐个检查受支持的机器人
碰撞几何体的凸接触流形是否与受保护圆盘相交。不同几何体的接触不合并；网格
碰撞遵循 MuJoCo 的凸包规则。三个布局中的原生接触复现均能正确判为失败。
有效擦拭、悬空拒绝、顺序、重置和奖励检查也全部通过。

### 2. 货架目标错误地要求未指定的精确位置

**错误拒绝：** 九个货架任务继承了半径 45 mm 的目标圆约束。罐子在正确货架上
直立、被支撑且已释放，仅沿货架偏移 100 mm，仍会被拒绝，尽管指令只指定目标
货架或相对顺序。交换任务也错误地限制了红罐和蓝罐的位置，而其指令只明确要求
绿罐进入后方槽位。

受影响任务：

- `gather_cans_on_left_level_2_shelf`
- `sort_cans_across_left_shelf_levels`
- `swap_cans_across_level_2_shelves`
- `arrange_cans_on_right_level_2_shelf`
- `move_blue_can_to_right_level_1_shelf`
- `distribute_cans_across_both_racks`
- `reverse_cans_across_rack_levels`
- `sort_cans_on_opposite_rack`
- `exchange_cans_between_alternating_shelves`

修改了共享货架目标评估器，允许罐子安全放置在指定货架内的任意位置。两个要求
从前到后排列的任务明确使用实时货架坐标检查相对顺序。交换任务仅保留绿罐的
后方槽位约束。显式匹配标记和实体中间槽的约束仍然保留。所有布局、两个引擎
均检查了偏离锚点但有效的放置，以及错误货架/顺序、越界、缺少支撑、机器人仍
握持物体、绿罐槽位错误等反例。

### 3. 抽屉打开前可以提前完成一半交换

**错误接受：** `open_second_drawer_swap_close` 原先允许先把红色物体移到架子，
再打开抽屉、移动绿色物体并关闭抽屉。该非法顺序仍可获得奖励 1，因为打开阶段
只拒绝两个物体都已交换完毕的情况。

修改了 `suite08-easy-1/_sequence_task.py`：在获得抽屉访问条件前，完成任意一个
必需转移都会失败，包括交换的一半。此共享检查用于五个困难抽屉工作流。部分
提前交换的复现和有效工作流在所有布局、MuJoCo 与 SAPIEN 上均通过。

### 4. 采样盒就位计时器错误地跨越中断

**错误接受：** 五个困难双腔室装载任务中，采样盒的 120 ms 就位计时器在所选门
移动期间没有清除。门再次静止后，评估器可能立即使用旧计时推进就位阶段。

修改了 `suite10-easy-1/_sequence_task.py`：只要门不满足打开且静止的条件，就
清除该计时器。在保持就位判定有效、让门移动 150 ms 的隔离检查中，现在必须
重新累计连续时间。所有布局、两个引擎中的原生支撑装载成功案例仍全部通过。

### 5. 组合腔室任务在按钮前置步骤结束后停止验证按钮行程

**错误接受非法状态：** 十个中等/困难双腔室任务原先仅在按钮前置步骤完成前检查
行程是否有限且符合物理范围。进入门/装载阶段后，NaN 或超范围负行程可能绕过
额外按压检查而不触发失败。

修改了共享顺序评估器，使按钮前置步骤完成后继续使用完整按钮验证逻辑。NaN、
无穷值、超范围负行程及过大正行程现在都会失败；额外按压仍会被拒绝。所有受
影响布局、两个引擎均验证了这些检查。

### 6. 倾斜擦拭垫完全覆盖污点时仍可能被拒绝

**错误拒绝：** `wipe_red_spot`、`wipe_all_red` 和 `wipe_in_order` 原先使用
“污点中心到垫轴距离 + 污点半径”判断圆盘是否位于擦拭垫内。擦拭垫倾斜后，
圆盘投影为椭圆，原有圆形上界可能拒绝有效接触。在 0.04 rad 倾斜的原生接触
复现中，污点的最大径向距离为 49.9945 mm，小于擦拭垫的 50 mm 半径；最大轴向
距离为 8.8948 mm，小于允许的 9 mm，但评估器仍不清除污点。

共享擦拭评估器现在计算实际投影椭圆的径向范围，同时检查整个圆盘的轴向范围。
单污点和多污点任务使用相同判定。三个布局中的 54 个原生倾斜接触/边界检查和
额外 2,000 次独立数值边界比较均通过。

### 7. 回合时长把部分物理步区间算成完整控制动作

**统计错误：** 擦拭失败可能在控制动作尚未完成时终止物理推进。
`evaluation/runner.py` 原先用 `steps * control_timestep` 统计时长，因此
`wipe_upper_half` 在 layout02 中实际只模拟 26 ms，却报告 50 ms。

运行器现在使用最终模拟时间减去重置时间。没有时间字段的环境保留原有回退方式。
原生复现也确认该任务失败判定正确：示例机器人在表面局部 X = −55 mm 处触碰
受保护的下半区，超过 −10 mm 容差。此次修改修正时长报告，失败分类仍然正确。

## 复现与验证

最新复查证据保存在以下被 Git 忽略的本地产物中：

- `runs/validation/evaluator_audit_recheck.json`：汇总结果，精确比对确认 582 个
  不重复的验证案例与注册表完全一致。
- `runs/validation/recheck_registry_composition.json`：全部 300 个兼容场景的
  注册表/YAML 一致性、模式验证和场景组合检查。
- `runs/validation/recheck_01_04_summary.json`：96 个案例，包括此前未覆盖的
  39 个 SAPIEN 门、箱体转移和钻孔案例。
- `runs/validation/recheck_05_07_summary.json`：222 个案例；另有 66 个实验室
  放置案例通过了 528 个独立反例检查。
- `runs/validation/recheck_08_both.json`、`recheck_09_both.json` 和
  `recheck_10_both.json`：264 个案例。`recheck_08_10_adversarial.json` 另记录
  30 个案例中的 270 项采样盒检查。
- `runs/validation/recheck_runner_smoke.py`：在全部 300 个 MuJoCo 场景中检查
  公开控制器及回合运行路径，所有运行器检查通过。上述擦拭上半区案例正确终止
  并报告失败；其他场景
  执行两个保持动作后仍未完成任务，奖励为零。

从仓库根目录运行：

```sh
uv run python examples/task/validate_01_door.py --engine mujoco --layout all
uv run python examples/task/validate_01_door.py --engine sapien --layout all
uv run python examples/task/audit_02_03_evaluators.py
uv run python examples/task/validate_04_wall_drilling.py --engine mujoco --layout layout01 --output runs/validation/04_wall_drilling/layout01 --reuse-poses
uv run python examples/task/validate_04_wall_drilling.py --engine mujoco --layout layout02 --output runs/validation/04_wall_drilling/layout02 --reuse-poses
uv run python examples/task/validate_04_wall_drilling.py --engine mujoco --layout layout03 --output runs/validation/04_wall_drilling/layout03 --reuse-poses
uv run python examples/task/validate_05_bar_counter.py --engine both --output runs/validation/05_bar_counter_audit.json
uv run python examples/task/validate_06_parallel_shelves.py --engine both --output runs/validation/06_parallel_shelves_audit.json
uv run python examples/task/validate_07_laboratory.py --engine both --skip-assets --output runs/validation/07_laboratory_audit.json
uv run python examples/task/validate_08_machine_tending.py --engine mujoco --skip-assets --output runs/validation/audit_08_mujoco.json
uv run python examples/task/validate_08_machine_tending.py --engine sapien --skip-assets --output runs/validation/audit_08_sapien.json
uv run python examples/task/validate_09_server_rack.py --engine both --output runs/validation/audit_09_both.json
uv run python examples/task/validate_10_two_chambers.py --engine both --output runs/validation/audit_10_final.json
uv run python runs/validation/recheck_runner_smoke.py
```

钻孔验证复用了对应布局输出目录中的可达性见证姿态。若这些被 Git 忽略的本地
文件不存在，去掉 `--reuse-poses` 即可重新生成。`runs/validation/` 中的报告也是
被忽略的本地产物。上列命令均成功完成。SAPIEN 输出了 Vulkan ICD 警告，但无
界面物理检查全部通过。修改过的 Python 文件通过编译和空白字符检查。

按要求刷新了 MuJoCo 预览，渲染错误为零：

| 范围 | 场景数 | 相机 PNG 数 |
| --- | ---: | ---: |
| 台面擦拭工作空间及全部六个任务，所有布局 | 21 | 42 |
| 完整平行货架工作空间及其任务，所有布局 | 54 | 162 |
| 五个困难抽屉工作流，所有布局 | 15 | 45 |
| 十个中等/困难腔室工作流，所有布局 | 30 | 90 |
| **合计** | **120** | **339** |

本轮使用 `--force` 刷新了整个擦拭工作空间：21 个场景、42 张相机 PNG，错误为零
（`runs/validation/recheck_03_previews.log`）。其他行沿用之前的刷新证据，这些环境
在本轮复查中未修改。

## 结论的适用范围

本次检查结合了规范 YAML 审查、原生场景构建和物理、受控放置/关节事件、边界
检查及针对性的状态/接触注入。擦拭检查通过移动碰撞几何体产生原生接触，不证明
机器人可达性。腔室计时器和非法状态检查通过模拟判定条件或状态来隔离验证相关
逻辑。这些是评估器检查，并非自主控制器演示。有限检查无法证明绝无任何可能的
误报或漏报。已覆盖所有现有布局/风格组合，尚未提供的未来布局不在本次审计范围内。
六个擦拭任务当前仅支持 MuJoCo，因此不包含其 18 个 SAPIEN 组合。
