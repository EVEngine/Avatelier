# Avatelier

An open-source toolkit for AI agents to create game characters and design clothes.
See [architecture](docs/architecture.md) for the design and prototype scope.

## Documentation · 文档

| | 中文 | English |
| --- | --- | --- |
| User guide | [生成人台](docs/usr/start.md) | [Generate a mannequin](docs/en/usr/start.md) |
| Development | [引擎与 CI](docs/dev/build.md) | [Engine and CI](docs/en/dev/build.md) |
| Design | [人体与服装路线](docs/dev/anatomy.md) | [Anatomy and garment roadmap](docs/en/dev/anatomy.md) |

Build the bilingual site and C++ API reference with Doxygen, without submodules.

```sh
cmake -S docs -B build/docs
cmake --build build/docs --target docs
```

Open `build/docs/html/index.html`. For a CPU-only build without EVEngine use
`cmake -S . -B build/core -DAVATELIER_WITH_EVENGINE=OFF -DCMAKE_BUILD_TYPE=Release`.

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

Edit the `modules` list in cmake/EVEngine.cmake and rerun the commands above.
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

## Body fitting prototype

After configuring the parent, run the CPU example and tests on Windows.

```powershell
cmake --build build --config Release --target avatelier_fit_example body_tests mannequin_tests anatomy_tests skeleton_tests geometry_tests avatelier_evmesh
ctest --test-dir build -C Release --output-on-failure
.\build\Release\avatelier_fit_example.exe 800
```

The argument is the target circumference in millimetres. A synthetic square
ring spans 600–1000 mm. Exit codes are 0 for a match, 1 for an unmet target
and 2 for invalid input. The EVEngine mesh adapter is compiled separately.

## Original parametric mannequin

Avatelier authors its own geometry. No external human mesh or morph data is
required. Build and export a fitting proxy with PowerShell 7.4+ or a POSIX shell.

```powershell
cmake --build build --config Release --target avatelier_mannequin mannequin_tests
./build/Release/avatelier_mannequin 1750 420 960 800 980 > body.obj
```

Arguments in mm are height (1400–2100), torso shoulder span (320–540),
chest (700–1300), waist (550–1250) and hips (750–1350). Omit all arguments
for the example defaults. These are independent software bounds, not
anthropometric validity guarantees. OBJ uses metres, Y up, +Z forward.
The 32-point loops use fixed indices. Shoulder span excludes the arm shells.
Six closed shells overlap at joints. This is a measuring proxy without skin weights,
UVs or continuous joint surfaces. Do not use it as a finished animation mesh.

## Bind skeleton

Add `--legs 1.10 1.05` for symmetric thigh and shin height ratios.
Append `--skeleton` to emit a 25-joint JSON hierarchy in mm using the same
recipe. OBJ remains in metres. See the user guide for parent indices and units.
Use `--layer anatomy` for closed internal geometry proxies, or select `bones`, `muscles` or `tendons` separately.

### Skinned character preview

Use the continuous surface for mesh export. The original fitting mannequin remains the default. Chest, waist and hip targets constrain the final skin even when regional controls change.

```sh
avatelier_mannequin --surface > skin.obj
avatelier_mannequin --muscle vastus_lateralis.L 1.2 --fat abdomen 8 --glb character.glb
```
