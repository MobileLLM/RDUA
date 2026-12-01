# SwarmAgent 机器人编辑器

[English](README.md)

机器人编辑器用于打开和创建 `byorobotsim/envs/robot/` 中的模块化机器人 YAML 文件。
可以从模块面板添加机械臂、旋转关节和工具，通过装配树与三维预览检查连接并调整默认关节姿态。
编辑器显示生成的 YAML，并在保存前通过仿真器验证草稿。导入式机器人定义可查看其只读 YAML。

## 运行

使用 Node.js 24 和 npm。先在 RDUA 补充材料的 `code/` 目录中运行
`uv sync --locked` 安装 Python 依赖，然后在 `code/benchmark/` 中运行启动脚本。

```sh
./scripts/run_robot_editor.sh --hostname 127.0.0.1
```

打开[编辑器](http://localhost:3000)。启动脚本会在首次使用时安装锁定版本的 npm 依赖。
启动脚本优先使用补充材料的 Python 环境，未找到该环境时使用
`benchmark/.venv/bin/python`。可通过 `SWARMAGENT_PYTHON` 指定其他 Python
解释器，或通过 `SWARMAGENT_ROOT` 指定其他 benchmark 工作副本。

## 验证

在 `tools/robot_editor/` 中运行以下命令。

```sh
npm test
npm run typecheck
npm run build
```

保存时会检查加载时记录的 SHA-256 修订值，然后替换现有的 YAML 文件。
