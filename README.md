# Avatelier

An open-source toolkit for AI agents to create game characters and design clothes.
This repository currently contains the EVEngine source build integration.
There is no character generator or CLI yet.

## Build

Use Git, CMake 3.24 or newer, Python 3, a C++20 toolchain and the Vulkan SDK.
On Windows run the following from the repository root with Visual Studio C++
tools installed. The first configuration needs network access to bootstrap
EVEngine dependencies. Keep the checkout path short on Windows.

```powershell
git submodule update --init --recursive
cmake -S . -B build
cmake --build build --config Release --target check_modules
$env:CMAKE_BUILD_PARALLEL_LEVEL = "4"
cmake --build build --config Release --target avatelier_engine
```

For single-configuration generators pass `-DCMAKE_BUILD_TYPE=Release` at configure time.
The parent uses ExternalProject because EVEngine expects its own CMake source root.
The engine build tree is in `build/engine`. Its object libraries are built there.
The parent does not yet link an application.

## Module selection

Edit the root `modules` list in CMakeLists.txt and rerun the commands above.
The parent reads EVEngine's manifest, follows mandatory dependencies and
switches off other modules, including gameplay features in the minimal preset.
For example, avatar requires inventory and scene, and animation requires action.
The check_modules target compares the actual engine cache with the selected
set and checks that the host, demo and engine tests stay disabled.

## Engine development

The Git submodule records the exact EVEngine commit. No EVEngine SDK is needed.
For engine work create a branch inside third_party/EVEngine before committing.
Publish engine changes upstream before recording a new Git pointer in Avatelier.
After pulling changes run `git submodule update --init --recursive` again.
