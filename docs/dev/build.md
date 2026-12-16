# 引擎开发与持续集成 {#dev_zh}

仅运行人体算法时使用快速入门中的独立构建。集成构建需要 Git、Python 3、Vulkan SDK、C++20 和 CMake 3.24+。首次运行会联网获取引擎依赖。

```sh
git submodule update --init --recursive
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --target check_modules
cmake --build build --config Release --target avatelier_engine avatelier_evmesh
```

在 cmake/EVEngine.cmake 内调整入口模块。父工程追踪必需依赖，check_modules 对比引擎缓存中的真实模块清单，并检查宿主、Demo 和引擎测试已关闭。
引擎独立构建在 build/engine，适配器目前只验证编译，尚未链接到独立宿主。
升级引擎时先确保子模块提交已在上游可访问，避免其他人无法检出。

CI 在 Windows、Linux、macOS 测试人体核心。Windows 另行编译引擎。文档工作流验证中英文页面与公开 API。仓库管理员需在 Pages 设置中选择 GitHub Actions，只有 main 推送或在 main 手动触发才会部署。

安装 Doxygen 后可独立构建文档，无需初始化子模块。

```sh
cmake -S docs -B build/docs
cmake --build build/docs --target docs
```

打开 build/docs/html/index.html。新增公开接口时更新头文件注释、双语指南和对应测试。
