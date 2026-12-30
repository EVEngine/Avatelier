# Agent 接入 · MCP {#mcp_guide}

## 连接与发现

在仓库根运行 `avatelier mcp`。客户端负责启动进程，stdin 和 stdout 每行一个 JSON-RPC 消息。下面是支持 mcpServers 的客户端配置示例。将路径替换为绝对路径，Windows 多配置构建使用 Release/avatelier.exe。

~~~json
{
  "mcpServers": {
    "avatelier": {
      "command": "/absolute/path/Avatelier/build/core/avatelier",
      "args": ["mcp"]
    }
  }
}
~~~

仓库的 Codex 和 Cursor 配置使用 `python tools/avatelier_mcp.py`，可用 `AVATELIER_EXE` 指定程序。直接使用二进制无需 Python。工作目录设为仓库根，更换程序或环境变量后重连。

客户端依次发送 `initialize`（协议 2025-06-18）、`notifications/initialized`、`tools/list`。可用下面的命令完成离线握手和错误分支测试。无需启动 Studio 或加载权重。

~~~sh
python3 tests/scripts/mcp_stdio.py build/core/avatelier
~~~

## 调用工具

完成握手后，以下消息按需分别发送。先检查响应中的 error 或 result.isError，成功时读取 result.structuredContent。人体和版型检查是只读的。写入配方请用 [`avatelier recipe`](cli.md)。

~~~json
{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"avatelier_inspect","arguments":{"waist":800}}}
~~~

`avatelier_inspect` 返回修订号、五项尺寸和命名测量。每项含 `target`、`value`、`residual`、`unit`、`space` 和 `definition`。可附加 `pattern` 路径，得到同一修订号上的版型报告。`avatelier_measurements` 只返回测量数组。`avatelier_check_garment` 需要 `pattern`，按给定尺寸编译版型。这三项都不改配方，也不需要 Studio。

~~~json
{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"avatelier_simulate_gravity","arguments":{"action":"status"}}}
~~~

先打开 [Studio](studio.md)，进入女性角色皮肤视图。`AVATELIER_STUDIO` 指向工作台目录，默认 build/studio。status 查询状态，enable 开启，reset 清空历史，disable 关闭。enabled 是开关，active 表示当前显示生效。见[重力参数与统计](../design/gravity-tissue.md)。

~~~json
{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"avatelier_kimodo_generate","arguments":{"prompt":"A person walks forward.","frames":30,"steps":4,"seed":42}}}
~~~

该请求会启动原生推理并写入本地文件。先配置[模型和程序](../design/kimodo-mcp.md)。prompt 必填，frames 为 2–4948（默认 90），steps 为 2–1000（默认 20），seed 为 0–4294967295（默认 42）。结果为 30 Hz 动作的 NPZ 和 CSV 路径，首次请求需加载权重。

重力与动作工具的参数见上文。遇到超时先看[排错指南](troubleshooting.md)。
