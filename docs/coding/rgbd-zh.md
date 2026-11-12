# RGB-D 编码实验

使用 `--input-type rgbd` 可以把智能体看到的环境信息限制为带标定的 RGB-D
图像和机器人本体状态。默认的 `ground_truth` 模式保留现有 DSL、特权观测和
MuJoCo 规划上下文。

RGB-D 模式的公开 `inputs/manifest.json` 只包含任务 ID、自然语言目标、允许的
安装点、相机 ID 和传感器约定。每个场景相机目录包含 RGB PNG、米制 float32
深度、标定 JSON 和深度预览图。不会复制任务/工作空间 YAML、模型网格、场景
MJCF、目标位姿或特权任务状态。安装点 ID 只是现有安装接口所需的选择器。

RGB-D 控制器必须直接继承 `byorobotsim.controller.BaseController`，并从
`obs['rgbd']` 和机器人关节状态完成感知与控制。`Simulator.observe()` 读取当前
传感器而不推进仿真，`Simulator.render_rgbd(camera)` 返回带标定的图像。运行时和
最终评分使用同一观测白名单；详细评估指标、接触身份、DSL 和 MJCF 只保留在宿主机。

深度是光学坐标 +Z 方向的米制轴向距离，零值无效；+X 向右、+Y 向下。
`camera_to_world` 把光学坐标转换为世界坐标。`rgbd` 模块提供 `load_capture()`
和 `point_cloud()`。
