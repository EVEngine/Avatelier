# Kimodo MCP

原生工具 `avatelier_kimodo_generate` 使用 EVEngine Vulkan 生成 30 Hz 动作，返回本机 NPZ 和 CSV 的绝对路径。先按[动作说明中的 Kimodo 原生 C++ 推理](motion.md)准备权重并构建 Release 程序。Codex 读 `.codex/config.toml`，Cursor 读 `.cursor/mcp.json`。两份配置都从仓库根目录运行 `python tools/avatelier_mcp.py`，由脚本启动 `build/core` 里的 `avatelier mcp`。可用 `AVATELIER_EXE` 指定其他构建产物。以下入口任选其一，每个进程首次生成都会占用独立的模型显存。

## Avatelier 项目服务

`avatelier mcp` 同时提供 `avatelier_simulate_gravity` 和 `avatelier_kimodo_generate`。这是本进程里的 stdio JSON-RPC，不依赖 Python 的 MCP 库。已运行的客户端需重新连接以刷新工具列表。Kimodo 推理由独立常驻的原生程序完成，初次有效调用时才启动进程。输出位于 `build/mcp-results/kimodo-N/` 下。默认使用 `build/km-engine/Release/avatelier_kimodo.exe`、`data/kimodo` 权重和 R9700，可用 AVATELIER_KIMODO_EXE、AVATELIER_KIMODO_MODEL 和 AVATELIER_KIMODO_DEVICE 覆盖。协议检查：

~~~powershell
python tests/scripts/mcp_stdio.py build/core/Release/avatelier.exe
python tests/scripts/mcp_stdio.py build/core/Release/avatelier.exe --kimodo
~~~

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
