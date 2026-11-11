# 编程智能体认证与会话

[English](session.md) · [模拟器 API](simulator-zh.md)

在主仓库根目录运行一个设计会话，无需指定 `--auth-file`：

```bash
uv run python -m codesign.coding --help
uv run python -m codesign.coding \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model gpt-6.1-sol --robot-kind franka \
  --episode-seconds 0.06 --max-trials 2 --wall-seconds 180
```

模型需在宿主所选提供方可用。上述三步物理时间仅检查集成，不足以完成开门任务。
正常设计可省略预算覆盖；省略 `--robot-kind` 使用模块化硬件。省略 `--output`
自动创建新时间戳目录，显式路径也必须不存在。

启动器导出输入、检查 Bubblewrap 隔离、继承认证、启动模拟器及推理服务，
然后在 `/work` 启动一个 Codex 会话。智能体读取选定技能及 `AGENTS.md`，
通过 socket 进行物理试验并获取终局评估反馈。模型和推理强度由本次参数指定。
宿主 MCP、应用、hooks、会话、历史和无关配置均不继承。

普通命令会实际调用模型。会话和服务停止后自动验证、冻结提交并运行最终评分、
录像和报告。全部最终回合与视频完成返回 0；无效提交或执行错误返回 1；中断返回 130。
任务是否成功由实测指标单独表示。详见[完整流程](README.md)与[最终评分检查](final-scoring.md)。

认证目录优先取 `$CODEX_HOME`，默认 `~/.codex`。从 `config.toml` 读取选定提供方，
将 `auth.json` 复制到本次可写状态，以便刷新且不修改宿主。`--auth-file` 仅覆盖
认证文件，不改变提供方。自定义 HTTPS Responses 提供方支持 `env_key`、
`http_headers`、`env_http_headers` 和 `experimental_bearer_token`，只传递显式引用的
凭据环境变量；OpenAI 认证还支持 `CODEX_API_KEY`。命令型凭据、无法导出的 keyring/
ephemeral 登录、本地提供方和非 HTTPS/443 地址会明确报错。

配置和凭据仅存于 `sandbox/agent-state/`，目录权限为 `0700`，文件为 `0600`。
隔离执行结束后、最终评分开始前，删除整个 `agent-state/` 目录，包括复制或刷新的凭据及配置。
引用的环境凭据通过私有 `credential-env.json` 在隔离内读取，不出现在 Bubblewrap
命令行。生成的 `config.toml` 正常加载，不使用 `--ignore-user-config`。

隔离内禁止直接联网。本地 CONNECT 代理通过 Unix socket 连接宿主网关。
自定义提供方仅允许配置的 HTTPS 主机及 443 端口；内置提供方仅允许
`api.openai.com`、`chatgpt.com`、`auth.openai.com` 的 443 端口。
宿主 `HTTPS_PROXY`/`https_proxy` 支持 HTTP CONNECT 及 Basic 认证，上游代理凭据
不进入隔离。完整无模型检查命令见 [英文指南](session.md#check-setup-without-launching-a-model)，
预期验证隔离、状态权限、允许的 TLS 握手、拒绝非法主机/端口及 socket 清理，且不发送模型请求。

`sandbox/private/invocation.json` 保存提示词、模型、输入选择和脱敏元信息。
`codex.jsonl`/`codex.stderr` 在写盘前过滤已知凭据、敏感字段、Bearer 和 JWT。
大于 1 MiB 的行丢弃，每个流最多保留 64 MiB，之后继续排空。
`session.json` 记录退出码、耗时、停止原因及日志失败标记。
运行期间的私有状态含凭据，不应作为最终交付共享。

启动器显式挂载 Linux Codex 二进制及已安装的 `codex-code-mode-host`、
`codex-exec-server` 配套程序，不支持包装脚本安装。用 `--wall-seconds 1`
和新输出检查 `wall_timeout`；在运行时按 Ctrl-C 或发送 SIGTERM 检查 `interrupted`
及退出 130。正常结束、超时、中断、部分启动失败都会停止隔离内进程及服务端点。
工作文件和私有诊断保留，`agent-state/` 目录和 socket 删除。最终评分使用无凭据、无服务端点且只读提交文件的独立 worker。详见[完整流程](README.md)和[最终评分检查](final-scoring.md)。
