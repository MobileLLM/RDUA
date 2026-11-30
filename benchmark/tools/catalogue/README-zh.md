# 工作空间与任务目录

目录同时显示任务套件数量与单独任务数量。首页在套件总数旁按难度显示套件数量，
使用与任务列表一致的绿色（简单）、琥珀色（中等）和红色（困难）徽标。
任务按套件分组，显示套件名称、
ID、难度和任务数。搜索支持套件名称、难度及任务说明。每个套件在 `suite.json`
中声明唯一工作空间，同一工作空间可以拥有多个套件。


这是一个本地运行的浅色模式目录，提供可折叠的工作空间侧栏、可搜索的首页卡片、
兼容的布局与风格选择器、交互式 Viser 场景、区域与 RGB XYZ 安装坐标系标注、所有
已声明相机的 MuJoCo 预览，以及可搜索的任务折叠面板。展开任务时，3D 视图和相机
预览会同时加载该任务的场景物体与关节初始状态。收起任务或选择 **Workspace only**
即可恢复工作空间视图。
工作空间与任务名称采用 PascalCase 等宽字体标题，例如 `ServerRack` 和 `OpenDoor`；
源文件中的标识符与文件名保持不变。
展开任务卡片后，还会显示该任务 YAML 中 `extended_observations` 映射声明的扩展观测
键名、维度和说明。形状采用 NumPy 表示法，包括擦拭目标的变长 `(N, 7)`。
设置 `allow_privileged_obs=True` 后，这些可选的 float32 字段出现在
`obs["privileged_obs"]` 中。Python 负责计算实时值；目录直接读取 YAML 中的说明，
无需导入任务实现。声明格式和实时检查命令见
[任务观测约定](../../byorobotsim/envs/task/README-zh.md)。

在工作空间页面选择 **Show Robots**，可按布局、风格、任务套件和样本编号浏览已保存的设计。样本选项限定在所选套件内，
并区分 Modular 与 Franka 类型；导航链接保留套件选择。
Viser 场景会按声明的安装位和初始姿态显示机器人。页面列出任务演示视频（包括失败
的回合），并显示设计详情，以及包含任务奖励、关节用力、模块成本和成功状态的表格。
缺失值显示为 `N/A`。

**Design trials**（Franka 显示 **Deployment trials**）读取 `report.json` 中的
`trial_count`：设计期间已接受的仿真重置请求数，包括初始化失败和未完成的试验，
不包含最终评分回合。未记录计数的旧样本显示 `N/A`。

**Session token usage** 卡片显示 `report.json`（旧样本使用 `results.log`）中整个设计/部署会话的总 token 数、
输入、输出、缓存输入和推理输出用量。总 token 数旁的 **Cost (USD)** 显示报告记录的
token 总费用。这是 token 费用估算，与机器人模块成本分开；缺失费用显示 `N/A`。
总量为输入加输出；缓存输入和推理输出已包含
在对应计数中。卡片仅显示 token 计数与美元费用。`robot_design` 和
`deploy-franka` 流程通过累计用量差值统计所有任务与修订，截止于写日志前的最终快照。
旧日志没有 token 计数时显示 `N/A`，不会估算用量。

机器人设计从 `--robot-dir` 指定的目录读取，默认路径为
补充材料根目录中的 `.log`。递归扫描所有嵌套分组，包括
`.log/franka`、`.log/modular`、`.log/modular_base` 和 `.log/modular_rgbd`。
运行结果位于 `[<group>/...]<suite>/L01S01/<timestamp>/result/`，时间戳作为样本 ID。
样本链接、视频 URL 和场景选择会保留来源目录，因此不同分组中的相同运行 ID 仍可分别访问。
目录读取 `results.log` 旁的 `report.json`，并提供结果目录中 `demo/` 下的 MP4 视频。
仅扫描已发布的结果，不读取 sandbox 和试验产物。场景使用 `mount.yaml` 和带编号的
机器人 YAML 文件；安装配置中的硬件键 `robot` 对应 `robot_1.yaml`，`robot_2`
等键对应同名编号文件。机器人场景与工作空间和任务预览分别缓存。
设计详情中的 **Input type** 来自 `result/report.json` 的 `input_type`；如果报告没有该字段，
目录会回退到运行根目录的 `config.json`（`<timestamp>/config.json`）。两个文件都没有该字段的
现有 coding 运行已补充 `input_type: ground_truth`；仍缺少两个字段的旧样本按
`ground_truth` 处理。
对于旧样本，设置 `--robot-dir byorobotsim/envs/task`，即可读取
`<suite>/robots/L01S01/001/` 和 `<suite>/franka/L01S01/001/`。
Franka 部署使用 `robot.yaml` 和 `mount.yaml`。即使套件、布局/风格及数字 ID 相同，样本选择器
也会区分 **Modular** 与 **Franka**。Franka 页面显示部署耗时和试验次数，省略模块成本。
其场景和视频与模块化设计分别存储和缓存。

`robot_kind: adaptive-franka` 的 coding 运行会作为独立的 **Adaptive Franka** 样本显示。
其 `robot.yaml` 可省略 `base_structure` 直接安装，也可包含刚性 arm 模块支架；场景查看器
均可加载。Adaptive Franka 的任务结果显示模块成本：直接安装时为零，使用支架时按支架模块计价。

`robot_kind: ur5` 的 coding 运行显示为 **UR5** 样本，包含部署详情、任务结果和已录制的演示视频。
场景从 `robot.yaml` 加载导入的机械臂，并从 `mount.yaml` 加载各实例。UR5 任务表格省略模块成本。
未保存硬件的运行仍显示报告中的任务结果；机器人数量显示为 `N/A`，且没有可用的机器人场景。

Franka 的 `robot_frame` 绑定支持在 `mount.yaml` 中设置可选的 `mount_yaw`
（单位为弧度，默认为 `0`）。它使机器人绕工作空间安装位的局部 +Z 法向旋转，
同时保持接触点和法向不变，墙面和倾斜支撑面也适用。Viser 使用共享安装加载器放置
机器人。在机器人视图中，已占用安装位的坐标轴显示各绑定应用偏航后的支撑坐标系，
标签显示机器人实例、绑定 ID 和角度制偏航；未占用安装位仍显示原始工作空间坐标轴。
**Scene annotations** 同时列出原始工作空间坐标系和机器人绑定，显示弧度制偏航，
悬停可查看世界坐标系下的 WXYZ 四元数。编辑 `mount.yaml` 会使该样本的场景缓存失效。
模块化机器人的 `robot_face` 绑定不接受 `mount_yaw`。

## 运行

在仓库根目录运行，使用项目已有依赖：

```sh
uv run python -m tools.catalogue --port 8080
```

打开[本地目录](http://127.0.0.1:8080)。端口被占用时，使用 `--port 8090`。
可选参数：`--host`（默认 `127.0.0.1`）、`--preview-width`（默认 `960`），
以及用于选择其他机器人结果根目录的 `--robot-dir /path/to/coding`。
在远程机器上运行时，通过 SSH 转发所选 HTTP 端口，然后访问本地转发地址。
浏览器资源、场景嵌入和图片均使用同一个 HTTP 来源；不需要前端构建、CDN，或额外
向浏览器开放 WebSocket 端口。

首次访问场景时，后台队列会编译场景并渲染相机。后续访问会立即返回能够感知源文件
变更的缓存结果，即使其他场景仍在渲染也无需等待。准备缺失的 3D 嵌入时，会先显示
现有相机预览，并直接复用这些预览而不重新渲染。首页缺失的卡片预览按需生成，且只
生成 PNG。新增包后刷新网页即可发现。
任务预览在套件的 Python 源文件变化时重新加载其任务注册表和辅助模块，因此运行中
的目录也能显示新添加的程序化污渍和障碍物。如果任务未包含在套件显式声明的
`TASK_TYPES` 注册表中，会报告渲染错误，而不会缓存缺少任务可视内容的场景。

## 环境变更后刷新预览

```sh
# 所有工作空间组合及关联任务组合。
uv run python -m tools.catalogue.render_previews --workspace 01_door

# 仅一个任务的全部兼容组合。
uv run python -m tools.catalogue.render_previews --workspace 01_door --task close_door

# 整个库；必要时强制重新生成。
uv run python -m tools.catalogue.render_previews --force
```

其他筛选参数：`--layout layout01`、`--style style01` 和
`--task <suite_id>/<task_id>`。`--width` 控制 PNG 宽度，同时保持各相机声明的
宽高比。相机卡片显示声明分辨率；打开大图时还显示 PNG 分辨率。所有已声明相机均
会渲染，包括附着于关节实体的相机。

工作空间 PNG：
`byorobotsim/envs/workspace/<workspace_id>/preview/L01_S01_<camera_id>.png`。
任务 PNG：
`byorobotsim/envs/task/<suite_id>/preview/L01_S01_<task_id>_<camera_id>.png`。
按照根目录 `AGENTS.md` 的要求，将这些 PNG 与环境变更一起保留。任务套件按照
声明的 `workspace_type` 关联，因此支持套件与工作空间文件夹名称不同的情况。

## 实现

前端使用无需构建的 HTML、CSS 和 JavaScript。Python 标准库 HTTP 服务发现 YAML，
并根据发现结果验证场景选择。场景组合使用已有的验证工作空间与任务加载器，以及
`examples/viewer/view_scene.py` 中的 MuJoCo 编译器。EGL 渲染需要可用的无界面
OpenGL 支持；如使用已正确配置的 OSMesa 安装，可在启动前设置 `MUJOCO_GL=osmesa`。

Viser 和 mjviser 将编译后的模型转换为原生交互式 Viser HTML 嵌入，各浏览器标签页
拥有独立的旋转、平移与缩放控制。场景展示声明的初始状态；目录不会推进物理仿真或
运行控制器。区域使用半透明绿色体积框或表面薄片；安装位姿使用带标签的红 X、绿 Y、
蓝 Z 坐标轴。Viser 原生控制可用于查看场景层级。相机 PNG 展示不带标注覆盖的干净
场景。点击相机卡片可放大预览；3D 面板支持重置视角及浏览器允许时的全屏模式。

临时 HTML 和清单保存于已忽略的 `runs/catalogue/`。缓存记录资源与源文件的修改
时间、大小以及渲染尺寸。发现过程在源文件变化前复用已解析的 YAML；缓存场景跳过
原生模块导入和渲染队列轮询。HTTP 响应压缩文本，并通过 ETag 验证资源缓存。
预览尺寸相同的相机共享渲染上下文。单个工作线程持有原生渲染资源和一个仅监听环回地址的临时
Viser 序列化服务；浏览器无需访问该端口。失败会显示在页面中，并使预览命令以非零
状态退出。
