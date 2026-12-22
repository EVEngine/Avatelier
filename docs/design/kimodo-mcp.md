# Kimodo MCP

原生工具 `avatelier_kimodo_generate` 使用 EVEngine Vulkan 生成 30 Hz 动作，返回本机 NPZ 和 CSV 的绝对路径。先按[动作说明中的 Kimodo 原生 C++ 推理](motion.md)准备权重并构建 Release 程序。Codex 读 `.codex/config.toml`，Cursor 读 `.cursor/mcp.json`。两份配置都从仓库根目录运行 `python tools/avatelier_mcp.py`，由脚本启动 `build/core` 里的 `avatelier mcp`。可用 `AVATELIER_EXE` 指定其他构建产物。以下入口任选其一，每个进程首次生成都会占用独立的模型显存。

## Avatelier 项目服务

`avatelier mcp` 提供 Studio 控制、Kimodo 生成和本地动作管理。这是本进程里的 stdio JSON-RPC，不依赖 Python 的 MCP 库。已运行的客户端需重新连接以刷新工具列表。Kimodo 推理由独立常驻的原生程序完成，初次有效调用时才启动进程。输出位于 `build/mcp-results/kimodo-N/` 下。默认使用 `build/km-engine/Release/avatelier_kimodo.exe`、`data/kimodo` 权重和 R9700，可用 AVATELIER_KIMODO_EXE、AVATELIER_KIMODO_MODEL 和 AVATELIER_KIMODO_DEVICE 覆盖。协议检查：

~~~powershell
python tests/scripts/mcp_stdio.py build/core/Release/avatelier.exe
python tests/scripts/mcp_stdio.py build/core/Release/avatelier.exe --kimodo
~~~

### 服务状态与任务

- `avatelier_status` 返回本进程的排队及运行任务总数、最近一次模型加载状态、GPU 名称、设备筛选条件、模型目录和 Studio 安装状态。安装状态仅检查文件。要确认 Studio 正在响应，可调用 `avatelier_get_character`。
- `avatelier_kimodo_warmup` 预加载权重并返回 GPU 和常驻字节数。将 `AVATELIER_KIMODO_DEVICE` 设为 `auto` 可使用 EVEngine 选择的设备。默认仍校验 R9700。
- GPU、Studio、文件操作各有一个串行队列，各最多接受 32 个未完成任务。不同队列的响应可乱序，客户端按 JSON-RPC ID 匹配。任务等待期间可以发送 `ping`。
- 每次 Kimodo 子进程 RPC 默认最多等待 120 秒，空闲 600 秒后释放进程。用 `AVATELIER_KIMODO_TIMEOUT`、`AVATELIER_KIMODO_IDLE` 设置秒数，范围 1–86400。客户端超时还需覆盖排队和模型初始化。子进程异常退出后，下次调用重新启动，失败任务不会自动重放。
- 在 `tools/call` 的 `params._meta.progressToken` 提供字符串或整数，可接收阶段进度。用 `notifications/cancelled` 和 `params.requestId` 取消任务。正在执行的推理会终止子进程。已由 Studio 接收的操作及已写出的文件无法撤销。工具失败时读取 `result.isError` 和 `result._meta` 中的 `code`、`retryable`、`message`。

### 在 Studio 中检查动作

重新构建主程序、Kimodo 和 Studio 并刷新客户端工具列表。打开 Studio，退出绘制或手部编辑模式。Studio 与主服务需共享支持硬链接的本地文件系统，工作台目录和 `mcp-results` 位于同一父目录。Studio 等待上限为 10 秒，多客户端同时提交时忙碌的一方会收到可重试错误。

| 顺序 | 工具 | 参数与结果 |
|---|---|---|
| 1 | `avatelier_get_character` | 返回角色模板、身高及 47 个列主序蒙皮矩阵 |
| 2 | `avatelier_kimodo_generate` | 例如 `{"prompt":"A person walks forward.","frames":90}` |
| 3 | `avatelier_list_motions` | 列出已有 CSV 和 NPZ 的动作及数字 ID |
| 4 | `avatelier_load_motion` | 例如 `{"id":0}`。有未导出的编辑、正在拖动或生成时拒绝替换 |
| 5 | `avatelier_control_playback` | 例如 `{"action":"seek","frame":10}`，从第 0 帧起算。也可用 play、pause、loop_on、loop_off |
| 6 | `avatelier_capture_viewport` | 默认只返回本机 PNG 路径。传入 `{"inline_image":true}` 可在 MCP 响应中附带图片。超过 4 MiB 时只返回路径和省略原因，可检查 `imageIncluded` |
| 7 | `avatelier_export_motion` | 导出带编辑的 CSV 到 Studio 的 motions 目录，返回新路径 |

`avatelier_archive_motion` 接收数字 `id`，将整个动作目录移到 `build/mcp-archive`，返回归档路径。原路径随之失效，旧 ID 可能被后续生成复用。归档不会释放磁盘空间。服务不会自动删除用户文件。

Linux 可运行 `python3 tests/scripts/mcp_concurrency.py build/core/avatelier` 检查模拟超时、取消、恢复、Studio 命令和归档。在实际 Windows 工作台运行 `python tests/scripts/mcp_stdio.py build/core/Release/avatelier.exe --kimodo --studio` 会改变当前角色与重力设置、生成并加载动作、跳帧、导出和截图。先保存编辑。

## 原生 stdio

从 Avatelier 根目录运行以下命令。客户端通过标准输入输出交换逐行 JSON-RPC，日志走 stderr。仅在收到有效生成请求时初始化 GPU，列出工具无需加载模型。原生模式不依赖 Python 或 Node.js。

~~~powershell
./build/km-engine/Release/avatelier_kimodo.exe --mcp --eve data/kimodo --out build/kimodo/mcp
~~~

支持 mcpServers 配置的客户端可使用下面的示例。将 C:/Avatelier 替换为仓库绝对路径，启动目录无需指向项目。建议将工具超时设为 120 秒以上，给首次加载预留时间。

~~~json
{
  "mcpServers": {
    "avatelier": {
      "command": "C:/Avatelier/build/km-engine/Release/avatelier_kimodo.exe",
      "args": ["--mcp", "--eve", "C:/Avatelier/data/kimodo", "--out", "C:/Avatelier/build/kimodo/mcp"]
    }
  }
}
~~~

## 调用

~~~json
{
  "jsonrpc": "2.0",
  "id": 1,
  "method": "tools/call",
  "params": {
    "name": "avatelier_kimodo_generate",
    "arguments": {"prompt": "A person walks forward.", "frames": 30, "steps": 4, "seed": 42}
  }
}
~~~

握手完成后调用。仅 prompt 必填。frames 为 2 到 4948，steps 为 2 到 1000，seed 为无符号 32 位整数。默认 90 帧、20 步、种子 42，启动选项 --duration、--steps、--seed 可覆盖默认值。每次省略种子都使用同一个默认值。长片段和高步数将增加显存占用和等待时间。客户端不能通过工具参数指定文件路径。

结果的 structuredContent 和文本 JSON 都包含 npz、csv、frames、fps、steps、seed、gpu、backend、projection、residentBytes、sessionReused、inferenceMs 和 totalMs。每次输出位于独立的 kimodo-N 目录。totalMs 包括首次模型加载与保存。sessionReused 表示模型会话复用，不能据此判断提示词是否命中缓存。每个进程串行生成，关闭标准输入释放模型。默认设备名检查 R9700，--device 指定名称子串，--fp32 可用于动作投影回退。

## 本地验证

~~~powershell
node tests/check_kimodo_mcp.cjs
~~~

该项使用真实原生推理，检查非法参数、日志隔离、会话复用、CSV 行数和 NPZ 一致性。
