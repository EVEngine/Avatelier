# 生成第一个人台 {#user_zh}

需要 CMake 3.24+ 和支持 C++20 的编译器。以下命令从仓库根目录运行，适用于 Windows Visual Studio 和 PowerShell 7.4+。

```powershell
cmake -S . -B build/core -DAVATELIER_WITH_EVENGINE=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --config Release
ctest --test-dir build/core -C Release --output-on-failure
./build/core/Release/avatelier body 1750 420 960 800 980 > body.obj
./build/core/Release/avatelier_fit_example 800
```

使用 Ninja 或 Unix Makefiles 时，程序位于 build/core 下，路径中去掉 Release。
旧版 Windows PowerShell 请用 cmd 执行重定向，避免把 OBJ 写成 UTF-16。

五个参数顺序固定，单位均为毫米。全部省略时使用默认值。

| 参数 | 默认值 | 接受范围 |
| --- | ---: | ---: |
| 身高 | 1750 | 1400–2100 |
| 肩宽（不含上臂） | 420 | 320–540 |
| 胸围 | 960 | 700–1300 |
| 腰围 | 800 | 550–1250 |
| 臀围 | 980 | 750–1350 |

OBJ 以米为单位，Y 轴朝上，正 Z 朝前。导入后默认身高应为 1.75 米。
人台包含六个在关节处搭接的封闭网格，没有骨骼、UV 或手指。参数范围只约束输入，不保证任意组合都符合人体比例。

围度样例使用独立的方形测试环，范围为 600–1000 毫米，不读取 body.obj。
返回码 0 表示达到目标，1 表示未达到，2 表示参数错误。请求 1100 时最接近的值为 1000，残差为 −100 毫米。

## 下一步

检查 OBJ 中的 v 和 f 行，按米导入。继续[角色与服装流程](../workflow.md)、[肢段与解剖层](anatomy.md)或[命令参考](../cli.md)。
