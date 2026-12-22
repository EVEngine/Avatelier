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

## 合并与发布检查

开发分支通过 PR 合入 dev，稳定版本从 dev 提交 PR 到 main。管理员使用具有仓库
Administration 写权限的 GitHub CLI 身份，在仓库根目录执行
`python3 .github/scripts/gates.py --protect`，创建或更新 Avatelier required CI
规则集并检查两个分支的生效规则。规则要求通过 PR、同步目标分支并通过三平台核心、
Windows 引擎、Linux 消毒器及文档构建检查。管理员也受规则约束。

CI 使用 GLM 1.0.1。独立构建时设置 `-DAVATELIER_WITH_EVENGINE=OFF -DAVATELIER_CI=ON`
和 `-DAVATELIER_GLM_INCLUDE=/path/to/glm-root`（该目录下有 glm/glm.hpp）。
Linux 的 `AVATELIER_ENGINE_TEST=ON` 还需要检出 EVEngine 子模块。
Debug 消毒器任务覆盖六项测试，发布构建对 Debug 和 Release 分别执行完整独立测试集。
发布演练的 Debug 启用优化并保留符号和断言，Windows 关闭标准库迭代器调试，
避免长时间仿真超时。单项测试限时 3600 秒。

发布前等待 main 的 push 检查完成，用 `python3 .github/scripts/gates.py <完整提交SHA>`
检查候选提交。对该提交创建 v主版本.次版本.补丁号 标签并发布为预发布。
工作流核对三个压缩包和 SHA256SUMS.txt，上传后回读，复查提交和 CI，再转为正式版。
不要手工直接发布正式版，发布事件发生在 GitHub 公开版本之后，工作流无法拦截手工操作。
同名附件内容不同或存在额外附件时停止，需维护者检查预发布中的冲突文件。
重试时优先重新运行失败的 finish 作业，复用同批构建产物。

修改发布脚本的 PR 会触发只读三平台演练，也可手动运行 Release 并保持 publish 关闭。
空标签使用 0.0.0。旧提交若缺少版本接口或必测项目，不能通过当前发布验证。

## 选择构建目标

每组配置使用独立构建目录。下表列出开启选项后的目标，除引擎集成外均默认关闭。附加模块的输入见[资源清单](../../guide/assets.md)。

| CMake 选项 | 目标 | 额外依赖与限制 |
| --- | --- | --- |
| AVATELIER_WITH_EVENGINE=OFF | avatelier | Windows、Linux、macOS，核心构建无需引擎或 Vulkan |
| AVATELIER_WITH_EVENGINE=ON | check_modules、avatelier_engine、avatelier_evmesh | 默认开启，依赖递归子模块和 Vulkan SDK |
| AVATELIER_STUDIO=ON | studio | Windows、引擎、NumPy、配套 GLB 和 NeDO。强制开启 AVATELIER_PROTORES 和 AVATELIER_SMPL_VULKAN，见[工作台](../../guide/studio.md) |
| AVATELIER_PROTORES=ON | avatelier_autopose | 引擎张量源码与 zeroerr，见[自动摆姿](../autopose.md) |
| AVATELIER_HAIRDECK=ON | avatelier_hairdeck | 需要引擎源码。AVATELIER_HAIRDECK_VULKAN 开启 GPU，见[发片](../../../src/hair/README.md) |
| AVATELIER_NEDO=ON | avatelier_nedo | 引擎张量源码和[权重](../nedo.md)。AVATELIER_NEDO_VULKAN 依赖 shaderc_combined |
| AVATELIER_LIVE=ON | avatelier_live | 强制开启 NeDO 和 Vulkan 后端 |

Kimodo 由[单独配置的引擎工程](../motion.md)编译。首次修改选项后重新运行配置并检查缓存。文档源码验证与可执行示例见[测试说明](../../dev/testing.md)。
