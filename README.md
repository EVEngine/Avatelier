# Avatelier

Avatelier 是面向角色和服装设计的 C++20 工具集。你可以从五项尺寸生成量体网格，导出带蒙皮的角色，或者用同一组尺寸检查裁片与接缝。Windows 工作台提供交互编辑和试穿。

[中文入门](docs/guide/zh/start.md) · [English quick start](docs/guide/en/start.md) · [CLI](docs/guide/cli.md) · [架构](docs/design/architecture.md)

## 选择入口

| 任务 | CLI | Studio | MCP |
| --- | --- | --- | --- |
| 人体与解剖层 | `avatelier body` 导出 OBJ、GLB、骨架 JSON；`engine` 检查可选本地人体包 | 调整体型、五官、姿势，查看分层 | 未开放 |
| 服装 | `avatelier garment` 编译、检查、模拟 | 试穿、绘制贴图 | 未开放 |
| 实时重力 | 通过 `avatelier mcp` 连接 | 当前窗口的皮肤视图 | `avatelier_simulate_gravity` |
| 文本生成动作 | 独立程序 `avatelier_kimodo` | 生成、导入、编辑与导出动作 CSV | `avatelier_kimodo_generate` |
| 动作管理与预览 | 通过 `avatelier mcp` 连接 | 在动作编辑器中预览和调整 | [加载、播放、截图、导出与归档](docs/design/kimodo-mcp.md) |

## 先运行 CPU 示例

从仓库根目录使用 CMake 3.24+ 和支持 C++20 的 C/C++ 工具链。此路径无需 Vulkan、模型权重或 EVEngine。以下使用单配置生成器。

~~~sh
cmake -S . -B build/core -DAVATELIER_WITH_EVENGINE=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --config Release --parallel 3
ctest --test-dir build/core -C Release --output-on-failure
./build/core/avatelier body 1750 420 960 800 980 > build/body.obj
./build/core/avatelier garment data/patterns/vest.ava --check
~~~

Visual Studio 生成器使用 `build/core/Release/avatelier.exe`。OBJ 重定向请用 PowerShell 7.4+ 或 cmd。最后一条命令返回 JSON，检查 `ok`、`particles` 和 `seams`。编译成功仍需检查尺码和动态穿插。

## 继续使用

- [完整流程](docs/guide/workflow.md) · [版型语言](docs/design/garments.md) · [文件格式](docs/reference/formats.md)
- [Studio 操作](docs/guide/studio.md) · [资源准备](docs/guide/assets.md) · [HairDeck](src/hair/README.md)
- [MCP 接入](docs/guide/mcp.md) · [故障排查](docs/guide/troubleshooting.md)
- [构建与 CI](docs/design/dev/build.md) · [Build and CI](docs/design/en/build.md) · [测试](docs/dev/testing.md) · [发布](docs/design/dev/release.md)
- [人体运行时](docs/design/body.md) · [可选人体引擎](docs/design/body-engines.md) · [皮肤、筋膜与肌肉骨骼](docs/design/skin-tissue.md) · [研究索引](docs/design/studies/index.md) · [路线图](docs/roadmap.md) · [贡献指南](CONTRIBUTING.md) · [变更记录](CHANGELOG.md)

## C++ API 参考

安装 Doxygen 后，从公开头文件生成按模块组织的 API 文档、源码浏览页和 XML 索引。无需初始化引擎子模块。

~~~sh
cmake -S docs -B build/docs
cmake --build build/docs --target docs
python3 tools/check_docs.py --site build/docs/html
~~~

打开 `build/docs/html/cpp_api.html`，从量体与角色、组织与接触、姿势与动作、服装与布料、引擎适配五个模块进入。页面直接展示[可运行的 C++ 示例](examples/authoring.cpp)。[测试说明](docs/dev/testing.md)列出了编译和验证命令。
