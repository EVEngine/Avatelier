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
