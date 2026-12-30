# 测试与文档验证 {#testing}

从仓库根目录运行。需要 CMake 3.24+、C++20、Python 3.9+ 和 Doxygen。以下使用单配置构建。Visual Studio 下将脚本参数中的程序路径改为 build/core/Release/avatelier.exe。

~~~sh
cmake -S . -B build/core -DAVATELIER_WITH_EVENGINE=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --config Release --parallel 3
ctest --test-dir build/core -C Release --output-on-failure --no-tests=error
python3 tools/check_docs.py
python3 tools/check_docs.py --exe build/core/avatelier
python3 tests/scripts/mcp_stdio.py build/core/avatelier
python3 tests/scripts/cli_regression.py build/core/avatelier
cmake -S docs -B build/docs
cmake --build build/docs --target docs
python3 tools/check_docs.py --site build/docs/html
~~~

## 如何判断结果

若配置时找到 GLM 头文件，还会注册 body_physics 测试。可在配置时追加 `-DAVATELIER_GLM_INCLUDE=/path/to/include`（该目录下应存在 glm/glm.hpp），用 `ctest --test-dir build/core -N` 核对实际测试集合。

- CTest 按目标检查人体、解剖几何、姿势和版型。`measure` 覆盖命名目录、钉住、过期修订和版型重检。`engine` 用合成包检查缺包、摘要和拓扑，不下载第三方网格。用 `ctest --test-dir build/core -C Release -R 'mannequin|skeleton|garment|measure|engine' --output-on-failure` 缩小范围。提交前运行完整套件。
- 静态脚本核对 Markdown 本地链接、双语页面、CLI 选项和研究索引。传入 --exe 后，从[流程页](../guide/workflow.md)和[进阶导出](../reference/character.md)提取命令，在临时目录确认 OBJ、GLB、骨架、版型和模拟记录。脚本不执行 shell 代码。
- cli_regression.py 对比省略参数和显式默认值的导出结果，并用临时目录模拟新版和旧版 Studio 的重力请求与回复。
- MCP 默认测试覆盖握手、工具列表与无效参数。附加 --studio 会更改运行中的工作台状态，--kimodo 会实际推理并写文件。仅在具备相应资源的测试环境执行。
- Doxygen 独立构建无需子模块。verify.cmake 核对生成页和公开符号。输出入口为 build/docs/html/index.html。

## 手工验收

使用独立的 Windows 测试目录并备份 character.txt。按[随包说明](../../apps/studio/README.md)选择 IK、手部或发型截图测试。记录显卡、资源版本、窗口大小和姿态。对比正侧背视图，检查错层、明显穿插和配置回读。退出后清除测试环境变量。CPU 测试不覆盖 GPU 渲染、实时重力或模型生成。

## C++ API 文档回归

在启用 BUILD_TESTING 的 CPU 构建中执行以下命令。示例读取 data/patterns/adaptive.ava，检查腰围误差、姿势求解后的顶点数和布料回调帧数。

~~~sh
cmake --build build/core --config Release --target avatelier_api_example
ctest --test-dir build/core -C Release -R "^api_example$" -V
~~~

生成文档后打开 build/docs/html/cpp_api.html。站点检查会读取同级的 xml 目录，核对每个公开头文件的模块归属、所有公开类、结构体和函数的用途说明、各形参的 @param 及非 void 函数的 @return，以及页面是否包含上述示例。只需修改 examples/authoring.cpp 即可同步更新网页代码。
