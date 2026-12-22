# 贡献指南

从 [CPU 构建](README.md)开始，按[架构边界](docs/design/architecture.md)选择模块。保持数值核心可独立验证。新增引擎依赖放入相应可选目标，更新子模块指针前先确认上游提交可访问。

1. 修复缺陷先保留最小复现。新增算法记录坐标系、单位、输入范围、误差容限和失败行为，并补对应测试。
2. CLI 变更同时更新 [命令表](docs/guide/cli.md) 和可执行示例。MCP 变更同步工具 schema、协议测试和接入文档。公开 C++ API 补头文件注释。
3. 成对维护 zh/en 下的入门、解剖指南和设计、构建页。专题可用单一语言，导航中标明语言。移动页面保留 Doxygen ID，使用相对于文件的链接。
4. 新研究加入[索引](docs/design/studies/index.md)，说明是否已进入运行时。提交资产前确认许可并记录来源。
5. 按[测试说明](docs/dev/testing.md)运行相关检查。在变更说明中列出行为变化、验证平台、未验证项和兼容性影响。发布操作见[发布流程](docs/design/dev/release.md)。

## C++ API 文档

新增 include/avatelier 下的头文件时，在文件顶部写 Doxygen 的 `@file`、`@brief` 和 `@ingroup`。模块名见 docs/api.dox。用 `@param` 记录单位和有效范围，用 `@return`、`@throws` 说明结果与失败条件，并注明引用生命周期及原地修改。所有公开类、结构体和函数都需要一句用途摘要。每个形参必须命名并提供 `@param`，每个非 void 函数需提供 `@return`。检查脚本会自动遍历重载。新增核心用法时请同步更新[示例](examples/authoring.cpp)。按[测试说明](docs/dev/testing.md)验证生成站点与示例。
