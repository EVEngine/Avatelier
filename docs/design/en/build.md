# Engine integration and continuous integration {#dev_en}

For the default build install Git, Python 3, Vulkan SDK, a C++20 toolchain and CMake 3.24+. The first engine configure downloads dependencies.

```sh
git submodule update --init --recursive
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --target check_modules
cmake --build build --config Release --target avatelier_engine avatelier_evmesh
```

Change the roots in cmake/EVEngine.cmake. The parent follows required dependencies. The check_modules target compares the actual engine cache and checks that the host, demo and engine tests remain off.
EVEngine builds in build/engine. The adapter is compile checked only. Publish upstream engine commits before updating the submodule pointer.

CI tests the CPU core on Windows, Linux and macOS and compiles the engine separately on Windows. The documentation workflow checks both languages and public API entries. Set the repository Pages source to GitHub Actions. Only pushes to main and manual runs on main deploy.

Install Doxygen and run the following without submodules to open build/docs/html/index.html locally.

```sh
cmake -S docs -B build/docs
cmake --build build/docs --target docs
```

Keep header documentation, bilingual guides and tests in sync with new public APIs.

## Build targets

Use separate build trees for different configurations. Engine integration defaults to ON. The other features below are opt-in. Check the [asset list](../../guide/assets.md) before building optional targets.

| CMake option | Target | Extra requirements |
| --- | --- | --- |
| AVATELIER_WITH_EVENGINE=OFF | avatelier | Windows, Linux or macOS. No engine or Vulkan required |
| AVATELIER_WITH_EVENGINE=ON | check_modules, avatelier_engine, avatelier_evmesh | Recursive submodules and Vulkan SDK |
| AVATELIER_STUDIO=ON | studio | Windows, engine, NumPy, matching GLBs and NeDO. Forces AVATELIER_PROTORES and AVATELIER_SMPL_VULKAN. See [Studio](../../guide/studio.md) |
| AVATELIER_PROTORES=ON | avatelier_autopose | Engine tensor sources and zeroerr. See [AutoPose](../autopose.md) |
| AVATELIER_HAIRDECK=ON | avatelier_hairdeck | Engine sources. AVATELIER_HAIRDECK_VULKAN enables GPU support. See [HairDeck](../../../src/hair/README.md) |
| AVATELIER_NEDO=ON | avatelier_nedo | Engine tensor sources and [weights](../nedo.md). AVATELIER_NEDO_VULKAN requires shaderc_combined |
| AVATELIER_LIVE=ON | avatelier_live | Forces NeDO and Vulkan support |

Build Kimodo in a [separate engine tree](../motion.md). Reconfigure after changing options and inspect the cache. See [testing](../../dev/testing.md) for documentation checks.

## Merge and release checks

Open feature PRs against dev and promote stable changes from dev to main. Keep the branch current and pass the three core builds, Windows engine, Linux sanitizer and documentation checks. For the CI configuration set `AVATELIER_CI=ON`, `AVATELIER_WITH_EVENGINE=OFF` and `AVATELIER_GLM_INCLUDE` to the GLM 1.0.1 include root. Linux `AVATELIER_ENGINE_TEST=ON` also requires the EVEngine submodule.

Wait for main push checks before tagging. Follow the [release procedure](../dev/release.md) to verify and promote the candidate.
