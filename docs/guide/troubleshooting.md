# 常见问题 {#troubleshooting}

| 现象 | 先检查 | 处理与复验 |
| --- | --- | --- |
| 配置时找不到 EVEngine 或 Vulkan | 是否只需 CPU 命令 | 使用独立 build/core 目录并关闭 AVATELIER_WITH_EVENGINE。引擎构建先递归初始化子模块，安装 SDK 后重新配置 |
| 找不到程序 | 检查生成器与构建配置 | Visual Studio 使用 build/core/Release，单配置通常是 build/core。运行 body --skeleton 验证 |
| OBJ 为空或乱码 | 查看退出码与 stderr | 检查互斥选项及尺寸，使用 PowerShell 7.4+ 或 cmd。重新导出后确认有 v、f 行 |
| 版型拒绝输入 | 查看 line 和 error | 用仓库 vest.ava --check 建立对照，检查 BOM、单位、边名和缝合点数 |
| 试穿有穿插 | 核对两次调用的尺寸、原点和单位 | 先用默认姿态和 adaptive.ava，检查松量，再逐步加入动作 |
| Studio 打包失败 | 核对四份输入拓扑、NumPy 和 nedo.bin | 按[资源清单](assets.md)准备，重新运行 studio 目标 |
| MCP 返回 −32002 或无工具 | 核对可执行程序和握手顺序 | 重启客户端，执行[协议测试](mcp.md)。原生 Kimodo 独立服务只有动作工具 |
| 已启动 Studio 仍提示 Build and open Avatelier Studio first | 核对 AVATELIER_STUDIO 指向的目录 | 确认该目录下有 studio.exe（旧版 eve.exe 也可），重启 MCP 服务后查询 status |
| 重力超时或 active 为 false | 核对 AVATELIER_STUDIO、窗口和当前层 | 每目录只开一个实例，返回女性皮肤视图，恢复刷新后查询 status |
| Kimodo 首次推理失败 | 确认 Vulkan 设备、权重、统计量和文本编码器齐全 | 设置 AVATELIER_KIMODO_EXE、AVATELIER_KIMODO_MODEL、AVATELIER_KIMODO_DEVICE，先按[原生说明](../design/motion.md)独立验证 |

提交问题时附平台、生成器、提交版本、最小命令、退出码和去除个人路径的日志。不要上传受限模型或私人角色。
