# Coding 隔离环境与仿真 API

[English 与可直接运行的完整检查命令](simulator.md)

共享的 `codesign.coding.sandbox.Sandbox` 类提供 Linux Bubblewrap 隔离，支持模块化机器人
和 Franka。单个宿主 `SimulationService` 按宿主选择的硬件策略验证整个运行。公开 SDK 包含
控制器、规划器、文档验证器、schema、选定输入和 socket 客户端。任务实现、
仿真引擎和评估器保留在宿主；本地 MuJoCo 规划器只使用 reset 返回的几何
数据构建独立模型。

## 手动检查

在主仓库根目录运行，省略 `--output` 自动选择全新的时间戳输出路径。需要 Linux、Bubblewrap、可用的
用户命名空间和已安装的项目依赖；隔离不可用时直接报错。

```bash
uv run python -m codesign.coding --help
uv run python -m codesign.coding \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model YOUR_MODEL_ID
```

默认路径为仓库根目录下的 `.log/codesign/coding/{suite}/{LxxSxx}/{timestamp}`；
`layout01`、`style01` 对应 `L01S01`。时间戳使用 Asia/Shanghai 时区，
包含微秒和 `+0800` 偏移。可用 `--output runs/coding/manual-step45-cli`
覆盖默认值，但必须指定全新路径。参数解析不创建目录。

每次运行的输出根目录包含 `sandbox/`、`result/` 和 `config.json`。
`config.json` 保存全部运行参数，包括解析后的默认值和路径，不保存凭据内容或环境变量值。
公开输入、工作文件、
私有日志、凭据和 socket 均位于 `sandbox/`；`result/` 用于保存冻结的
硬件与控制器、最终视频、`results.log` 和 `report.json`。详见[完整流程](README.md)。

帮助命令退出码为 0。执行命令创建导出文件系统并打印
`Sandbox isolation verified`，随后继承宿主认证并实际运行一个受监督的 Codex 会话。
会话和服务停止后自动冻结提交并执行最终评分和录像；全部完成返回 0，无效提交或执行错误返回 1。退出后 socket 删除。
认证和会话检查见[会话指南](session-zh.md)。添加 `--robot-kind franka` 可选择固定
Panda；使用 `--robot-kind adaptive-franka` 可选择[自适应 Franka 基座布局](adaptive_franka-zh.md)。
省略则使用 `modular`；策略由宿主在接收候选前确定。

按照[英文说明中的完整 Python 命令](simulator.md#run-a-real-isolated-trial-without-a-model)
可通过 `uv run python -` 启动宿主服务，在 Bubblewrap 内连接公开客户端，
使用[模块化示例硬件](examples/robot_1.yaml)和[安装配置](examples/mount.yaml)，
以及 [Franka 硬件](examples/franka_robot.yaml)和[安装配置](examples/franka_mount.yaml)
分别运行真实回合。这些示例用于检查服务，不解决开门任务。

预期两种硬件均通过 SDK 隔离，整个命令退出码为 0。模块化规划器包含 18 个
body，Franka 规划器包含 24 个；RGB 均为 `(512, 512, 3) uint8`。三个动作
分别推进至 0.02、0.04、0.06 秒，前两个回复不含评估结果，第三个返回终态
奖励、成功/失败、指标及 `stop_reason: truncated`。模块化示例奖励为 0、
成功/失败均为 false，`door_error_percent: 100.0`。第二次尝试使用种子 11
并提前关闭，第三次 reset 因共享预算耗尽而拒绝。退出后 socket 删除。

每次执行打印新的时间戳输出路径；图像为该路径下的
`sandbox/work/frame.png`，终态结果为 `sandbox/work/result.json`，私有尝试记录
位于 `sandbox/private/trials/`。`result/` 保持为空。无需模型或认证。

## 客户端接口

| 接口 | 行为 |
| --- | --- |
| `Simulator()` | 在隔离环境内连接 `/run/codesign/simulator.sock`；宿主侧可显式指定 socket 路径。 |
| `reset(task, design="/work/design")` | 发送模块化 `robot_*.yaml` 或 Franka `robot.yaml`，以及安装 YAML，返回初始观测，并设置 `context`、`done`、`last_result`；不发送或导入控制器 Python。 |
| `context` | 包含任务 ID、控制时间步、关节和动作规格、回合种子、布局相机及规划几何。 |
| `step(action)` | 推进 0.02 秒，返回 `observation`、`diagnostics`、`done`、`horizon_reached`；仅终态额外包含 `result`。 |
| `render(camera=None)` | 返回主相机或指定布局相机的 RGB numpy 数组，不推进仿真。 |
| `close()` | 结束未完成回合或返回缓存终态结果，释放连接和临时规划资产；重复调用返回同一结果。 |
| `previous_result` | 同一连接再次 reset 时，保存前一回合的结果，包括提前 reset 的部分结果。 |

使用 `sim.context` 构造本地任务控制器，循环调用
`sim.step(controller.control(obs))`，直到 `sim.done` 为真。控制器循环示例
见[模块化机器人部署技能](../../codesign/coding/.skills/deploy-modular/SKILL.md)。reset 也可能因初始状态已成功或失败
而立即结束回合。

终态 `result` 包含任务、尝试序号、种子、累计 `reward`、`success`、
`failure`、评估器 `metrics`、步数、仿真时间、峰值关节力矩、
`terminated`、`truncated`、`stop_reason` 和 `completed`。
`metrics` 保留基准最终 info 中超出普通物理元数据的指标。

正常结束原因为 `success`、`reset_success`、`failure`、`terminated`、
`truncated`；提前 reset、提前 close、断连、服务关闭和错误均有明确原因，
且 `completed: false`。无法测量的值为 null。

每个接受的 reset 消耗一次整个运行共享的预算，包括无效候选和任务选择；
格式错误的请求在预算计算前拒绝。预算耗尽不会结束已有回合。种子跨任务、
连接按配置列表循环。宿主选择的策略要求：

- `modular`：schema 6.0、1–8 个连续编号的 `robot_*.yaml`、最多八个安装实例，
  以及套件指定工具。安装方向由工作空间坐标系决定；不允许 `mount_yaw`，即使值为零。
- `franka`：一份 schema 7.0 `robot.yaml`，其来源必须恰为
  `source: {embodiment: franka-panda}`；仅在 `panda_hand_joint` 替换一个指定工具；
  允许一至八个实例共享硬件 key `robot`，每个实例恰有一个 `robot_frame: base`
  主安装点，并可分别设置 `initial_pose_rad` 和 `mount_yaw`。不接受任意 URDF、其他 embodiment、
  修改机械臂硬件或混用文件格式。安装/复位选择及有效工具连接仍可配置；公开包
  仅包含选定的 Franka 参考资产。
  禁止出现 `base_structure` 字段，包括空值。
- `adaptive-franka`：同样使用已安装 Franka 和指定工具，可选择添加纯 arm 模块
  `base_structure`，通过调整基座位置改善可达性。无支架时通过 `robot_frame: base` 直接安装；
  有支架时通过 `base_structure/<root_module>:<face>` 根模块未占用面安装。
  支架最多 256 个模块、每轴最多 100 个尺寸单位。尝试 reset 和最终冻结均执行
  相同约束。参见[格式与示例](adaptive_franka-zh.md)。

`mount_yaw` 是导入机器人的安装绑定中的可选角度，单位为弧度，默认为零。
它绕选定安装坐标系的局部 +Z（表面外法线）旋转基座，保持接触位置和法线不变，
同样适用于墙面、天花板和倾斜支撑面。byorobotsim 中非模块化的导入机器人可使用此字段；
coding 服务仅选择 Franka。参见 [two_frankas_mount.yaml](examples/two_frankas_mount.yaml)：
两个 Franka 共享 `robot.yaml`，各自具有独立的基座旋转。动作必须包含 `robots` 中的
每个实例 ID；通过返回的 context 查询带实例命名空间的关节和 body ID。

每份 YAML 最多 256000 字节。客户端发送发现的全部候选机器人文件，所以混用
格式会被宿主拒绝；不能通过请求更改策略。固定机械臂控制器流程见
[Franka 隔离环境技能](../../codesign/coding/.skills/deploy-franka/SKILL.md)。固定 Franka 结果指标不包含模块成本，
mobile-Franka 只计算支架模块成本。

动作必须匹配所有机器人 key、数组形状和有限的动作范围；未知任务、相机、
操作及多余字段均拒绝。有限 JSON 消息最多 64 MiB，numpy 值使用数值封装。
错误只公开简短代码，宿主 traceback 仅写入 `sandbox/private/`。

## 隔离和资源管理

公开文件只读挂载到 `/opt/codesign`，Python 运行环境只读挂载到
`/opt/venv`；其余可见资源为 `/work`、必要系统路径、全新临时目录和显式
挂载的单个仿真 socket。宿主仓库、主目录、凭据和代理环境变量不可见，
直接网络访问被禁用。`Sandbox(root, writable_work=False)` 使用只读工作目录；
通过 `sandbox.expose_socket(service.path)` 暴露仿真 socket，不调用则没有端点。
`mount(source, target, writable=False)` 添加显式文件/目录挂载，不能覆盖标准
挂载点，也不能在自有进程运行时修改挂载。Sandbox 不依赖机器人 schema 或
基准配置；`TaskSuite(config, sandbox)` 负责套件选择、SDK/资产导出及
对应硬件的指令。

使用 `sandbox.run(command, timeout=...)` 执行有时限的命令，或通过
`sandbox.popen(command, ...)` 启动受管理的后台进程。上下文退出会停止剩余
自有进程；`run()` 在正常结束、超时或中断时也会清理进程。工作文件和日志
保留。Codex 会话启动器使用该进程管理执行监督。

宿主在 `sandbox/private/trials/<序号>/` 记录请求、通过验证的候选 YAML、
`actions.jsonl` 和实测 `result.json`。详细错误写入
`sandbox/private/trial-service-errors.log`。`SimulationService` 上下文退出时关闭连接，
在创建原生环境的线程内释放资源，等待线程结束并删除 socket；Python
异常或中断也会执行清理。步骤 7 已实现完整智能体进程管理。
宿主 socket 路径为 `sandbox/sockets/simulator.sock`；隔离环境内的路径仍为
`/run/codesign/simulator.sock`，公开输入与工作目录仍为 `/opt/codesign` 和 `/work`。

认证与推理网关（步骤 6）、智能体会话（步骤 7）已实现。
普通 CLI 在服务停止后自动冻结提交、执行最终评分并写入视频和报告，详见[最终评分指南](final-scoring.md)。
