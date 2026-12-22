# Avatelier

给 AI agent 和人一起用的开源角色与服装工具。一份带修订号的角色配方生成可测量的人体、合身的服装和一份校验报告。数值结果不依赖渲染器，也不依赖大模型。

人和 agent 改的是同一份配方。人打开 Studio 看和改。agent 用同一条 `avatelier` 命令：直接运行是命令行，`avatelier mcp` 则用 MCP 提供同一套操作。

| 入口 | 作用 |
| --- | --- |
| `avatelier body` | 按配方生成人台，导出 OBJ、GLB、骨骼或解剖层 |
| `avatelier garment` | 编译版型，检查缝合、合身和布料 |
| `avatelier mcp` | 本进程的 stdio MCP：Studio 重力和 Kimodo 动作。不依赖 Python 的 MCP 库 |
| Studio | 体型、脸、头发、服装和姿势的视窗。人先打开它，agent 再连到这个窗口 |

`avatelier_fit_example` 只留在测试里，核对一条 600–1000 mm 的合成截面。

## 文档

| | 中文 | English |
| --- | --- | --- |
| 使用 | [生成人台](docs/guide/zh/start.md) | [Generate a mannequin](docs/guide/en/start.md) |
| 命令细节 | [现有命令](docs/guide/cli.md) | [Current commands](docs/guide/cli.md) |
| 人体求解 | [一帧怎么算](docs/design/body.md) | [Frame order](docs/design/body.md) |
| 皮肤与肌肉 | [皮肤、筋膜与肌肉骨骼](docs/design/skin-tissue.md) | [Skin, fascia and muscles](docs/design/skin-tissue.md) |
| 构建 | [引擎与 CI](docs/design/dev/build.md) | [Engine and CI](docs/design/en/build.md) |

## 构建

需要 Git、CMake 3.24+、Python 3、C++20 编译器和 Vulkan SDK。Windows 上先安装 Visual Studio 的 C++ 工具。第一次配置 EVEngine 需要网络。

只编译人体、服装和测试，不构建引擎：

```powershell
cmake -S . -B build/core -DAVATELIER_WITH_EVENGINE=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --config Release
ctest --test-dir build/core -C Release --output-on-failure
```

包含 EVEngine 时：

```powershell
git submodule update --init --recursive
cmake -S . -B build
cmake --build build --config Release --target check_modules
cmake --build build --config Release --target avatelier_engine
```

### Studio 桌面工作台

Windows、Linux 和 macOS 使用同一套构建命令。先初始化子模块并安装 Vulkan SDK，macOS 还需要 MoltenVK。Linux 的窗口和音频开发包见 [CI 配置](.github/workflows/ci.yml)。

```sh
cmake -S . -B build -DAVATELIER_STUDIO=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --target avatelier_studio_host
```

上述目标只编译宿主。按 [工作台说明](apps/studio/README.md#开发) 准备人体模型和服装权重后，构建 `studio` 目标，启动 `build/studio/studio`（Windows 使用 `studio.exe`）。

## 目录

```text
apps/avatelier     命令行与 MCP
apps/studio        人物工作台
src/body           人台、骨骼、脸、解剖和软组织
src/pose           摆姿与动作
src/garment        版型、缝合和布料
src/hair           发片生成
src/engine         EVEngine 网格适配
data/patterns      示例版型
data/hair          四款发型
data/studio        Studio 笔尖
data/reference     测量表和骨骼常量
docs/guide         使用说明
docs/design        设计和求解约定
```

求解器保持现在的一帧结构：`BodyPhysics::step` 先推进组织，再做 IK 和接触，最后发布一个表面。衣服和肩部研究读这个表面。
