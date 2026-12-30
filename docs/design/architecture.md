# 系统架构 · Architecture {#architecture}

## 输入和进程边界

`apps/avatelier/main.cpp` 分派 `body`、`garment`、`inspect`、`recipe`、`engine` 和 `mcp`。`body` 和 `garment` 每次调用独立解析输入。`inspect` 回读命名测量和可选版型报告。`recipe` 用修订号提交钉住和拟合。`engine` 读取自建人体或用户本机的可选人体包。Studio 持有窗口内的编辑状态。`mcp` 是常驻的逐行 JSON-RPC 服务。调用者需要自行保留参数、版型和输出文件。[统一配方与修订号](recipe-proposal.md)仍是设计提案。

| 模块 | 输入与职责 | 输出和消费者 |
| --- | --- | --- |
| `src/body` | 从尺寸和 BodyRecipe 生成量体代理或连续角色；可选引擎加载本地包并发布绑定快照 | 测量环、骨架、解剖几何、蒙皮表面 |
| `src/pose` | 用 MotionRig 处理姿态请求、关节和接触约束 | 姿势及动作通道，见[动作](motion.md) |
| `src/garment` | 解析 .ava，按尺寸求值、离散裁片、建立缝合约束 | 诊断、网格、缝制图和模拟帧 |
| `apps/studio` | 加载打包模型、编辑角色与服装、驱动实时求解 | 显示网格、本地配置与贴图 |
| `src/engine`、`src/hair` | 引擎数据适配与可选发片推理 | 引擎网格、发片 GLB |
| `apps/avatelier/mcp.cpp` | 验证请求，回读测量与版型，或向 Studio 传送重力命令、启动 Kimodo 子进程 | 测量 JSON、版型报告、实时统计或动作文件路径 |

## 数据流和限制

1. 量体路径从中性几何重新求值，测量用毫米。连续角色路径另做表面拟合和蒙皮。默认 OBJ 的顶点索引不能用于连续 GLB。
2. 服装 CLI 读取版型和五项尺寸。通过 `--body` 显式传值。固定版型不会自动改成量身裁剪。详见[流程](../guide/workflow.md)。
3. 工作台每帧通过 `BodyPhysics::step` 推进组织、处理 IK 与接触并发布表面。服装和肩部实验消费该表面。[逐帧顺序](body.md)说明历史状态与约束边界。
4. MCP 提供只读的人体检查、测量目录和版型检查，以及重力与 Kimodo 工具。列出工具不会加载模型。重力依赖运行中的工作台，Kimodo 依赖独立 Vulkan 程序和权重。配方写入仍走 `avatelier recipe`。

## 构建边界

CPU 目标包含 `avatelier_body`、`avatelier_pattern` 和命令行程序。EVEngine 以独立 CMake 工程配置，`check_modules` 校验模块。Studio 使用独立宿主和资源打包步骤。参见[构建矩阵](dev/build.md)和[资源清单](../guide/assets.md)。
