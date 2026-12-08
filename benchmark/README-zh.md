# RDUA-Bench 的 BYORobotSim

[English](README.md)

BYORobotSim（Build Your Own Robot）是 RDUA-Bench 使用的仿真工具包。它将机器人设计和安装配置与工作空间布局、视觉风格以及操作任务组合起来。默认物理后端为 MuJoCo，仿真器也通过统一的 Gymnasium 接口支持 SAPIEN。

基准包含 10 个工作空间、20 个任务套件和 100 个任务。每个套件对应一个工作空间，并指定所需的末端执行器工具。工作空间、套件 ID 和任务指令见[任务目录](docs/task_catalogue.md)。

## 环境配置

在 RDUA 仓库根目录使用 Python 3.13 和 `uv` 运行示例。

```sh
uv sync --locked
```

任务定义和工作空间资源随基准提供。将配套的机器人资源包解压到 `benchmark/byorobotsim/embodiments/`，或将 `BYOROBOTSIM_EMBODIMENTS_DIR` 指向资源包根目录。资源包包含 `arms/franka-panda/`、`arms/armbot/` 和 `grippers/piper_hand/`。UR5 实验需要单独的 `arms/ur5-wsg/` 资源。

## 运行开门示例

示例使用随附的模块化机器人、安装配置和控制器，在 `layout01` 和 `style01` 下运行 `suite01-easy-1` 中的 `open_door` 任务。

```sh
uv run --locked python benchmark/examples/demo/open_door_example.py --headless
```

省略 `--headless` 即可打开 MuJoCo 查看器。回放已保存的实验或运行协同设计实验，请参阅 [RDUA 快速上手](../README.md#quick-setup)。

## 浏览任务和机器人

```sh
uv sync --locked --extra visualization
PYTHONPATH=benchmark uv run --locked --extra visualization \
  python -m tools.catalogue --port 8080
```

打开 [http://127.0.0.1:8080](http://127.0.0.1:8080)，选择工作空间即可浏览布局、风格、相机预览和任务套件。点击 **Show Robots** 可查看仓库 `.log/` 目录中保存的实验结果。更多说明见[目录使用指南](tools/catalogue/README.md)。

## 目录结构

| 路径 | 内容 |
| --- | --- |
| `byorobotsim/envs/workspace/` | 工作空间布局、风格、本地资源和预览图 |
| `byorobotsim/envs/task/` | 任务套件元数据、任务场景和 Python 任务实现 |
| `byorobotsim/envs/robot/` | 机器人规格 |
| `byorobotsim/schemas/` | 机器人、安装配置、工作空间、任务和套件的文档模式 |
| `byorobotsim/sim/` | 仿真核心、物理引擎和 Gymnasium 环境 |
| `evaluation/` | 已保存设计的评估工具 |
| `examples/` | 任务示例和仿真工具 |
| `tools/` | 目录、机器人编辑器和 URDF 导出工具 |

## 使用 BYORobotSim 开发

RDUA 环境已从 `benchmark/` 安装 BYORobotSim。若要在其他项目中使用，可在该项目中安装本地软件包。

```sh
uv add --editable /path/to/RDUA/benchmark
```

- 工作空间和任务套件的编写说明见[机器人任务环境](docs/robot_task_environments.md)。
- 仿真数据模型、物理引擎和运行时 API 见[仿真器参考](byorobotsim/sim/README-zh.md)。
- 模块化机器人的组装方法见[机器人编辑器](tools/robot_editor/README-zh.md)。
- 已保存设计的评分方法见[评估工具](evaluation/README.md)。
