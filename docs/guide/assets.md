# 资源准备 · Assets {#assets}

先确定需要运行的目标。Git 仅跟踪部分 data 文件，初始化引擎子模块不会下载模型包。

| 用途 | 输入与获取方式 | 检查方法 |
| --- | --- | --- |
| CPU 人体和服装 | 仓库内 `data/body/*.bin`、`data/patterns/*.ava` 和 `data/pose/autopose.bin` | 在仓库根运行[示例](workflow.md)，保留[骨骼来源及许可](../design/studies/display-bones.md) |
| Studio 人体 | 向资源提供者取得同版的 `male-layers.glb`、`male-neutral.glb`、`female-layers.glb`、`female-neutral.glb`。仓库未提供这四份输入或固定下载地址 | 放入 `data/body` 或指定 `AVATELIER_STUDIO_INPUT`。打包脚本核对骨骼名、关节索引和拓扑。普通单角色 GLB 无法替代 |
| 可选 Momentum / MetaHuman | 用户自行取得授权副本，整理为本地包：`manifest.json` 与绑定蒙皮 GLB。仓库不提供网格或下载地址 | `avatelier engine inspect --engine momentum --package 目录`。核对关节、摘要和测量带。见[可选人体引擎](../design/body-engines.md) |
| Studio 服装 | 按 [NeDO](../design/nedo.md) 获取固定版本检查点并转换，Apache-2.0 | `data/garment/nedo.bin` 存在时跳过转换，否则构建需要 `nedo.pt`。检查 `build/studio/patterns/nedo.bin` |
| 可选发型 | 外部 GLB 放在 `data/hair`，重新配置 CMake 后构建 studio。生成模型按 [HairDeck](../../src/hair/README.md) 的固定提交准备 | 检查 `build/studio/hair` 及 `data/hair/hairdeck`。预设与生成权重分开准备 |
| Kimodo | 按[动作说明](../design/motion.md)准备 `data/kimodo` 及原生程序 | 用 [MCP 测试](mcp.md)区分协议和真实推理 |

保留资源上游版本、校验值和许可。分发前分别确认权重、生成模型、字体和骨骼素材的授权。不要将外部模型、个人角色或生成目录提交到 Git。
