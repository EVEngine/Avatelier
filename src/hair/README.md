# HairDeck · 本地生成发片

## 默认发型 · Ready-to-use GLBs

[圆弧短发](../../data/hair/round-bob.glb) · [外翘碎发](../../data/hair/feather-cut.glb) · [长直发](../../data/hair/long-straight.glb) · [层次波浪卷](../../data/hair/soft-waves.glb)

![四款发型的正面和侧面预览](../../data/hair/preview.jpg)

这些独立发片模型可直接导入，无需下载推理权重。位置和尺寸需按角色头型调整。
[预设清单](../../data/hair/presets.json)记录了文件名、采样种子和网格规模。
The preview shows the actual meshes with illustrative lighting. No head mesh or rig is included.

## 本地推理 · Local inference

在 Avatelier 根目录按下面的 PowerShell 命令准备权重、编译并运行。Python 只用于一次性模型转换和可选的网格检查。
默认使用模型学习到的空条件生成发型，建议采样 50 步。只采样 1 步时可能没有有效发片。
旧模型仍可运行。要启用前馈网络的矩阵乘法和偏置融合，请重新运行 prepare.py 并选择新导出的 data/hair/hairdeck 目录。
生成的 GLB 仅含棕色发片和 UV，需要按目标角色的头部位置和大小调整。暂未接入参考图、自动配色或弹簧骨骼。

Avatelier's optional C++ sampler uses EVEngine's native ONNX loader, Euler sampling,
the HairDeck point-count head and card VAE. It writes a hair-only GLB with per-card UVs
and a brown double-sided material. Coordinates are metres in HairDeck's canonical head
frame, Y up, facing +Z. Position and scale the mesh to fit the target head.
The sampler uses the learned null condition. Image conditioning, predicted colours,
spring bones, collision handling and automatic avatar fitting are outside this target.

## Prepare the models once

Run these PowerShell commands from the Avatelier root. Use Python 3.12 with PyTorch
2.9.1, NumPy, safetensors, ONNX and the Hugging Face CLI. The exporter runs on CPU.
Keep the exported directory together. The executable needs neither Python nor
ONNX Runtime. Only use trusted source and model files.

~~~powershell
git submodule update --init third_party/EVEngine
git -C third_party/EVEngine submodule update --init external/zeroerr
git clone https://github.com/hyz317/HairDeck.git build/hairdeck-trial
git -C build/hairdeck-trial checkout 2f954d5cc13185709af45dfa0940d4b9310b838c
hf download hyz317/HairDeck --revision 7d2e07c5b4b22fbffa2df58d20b242db035ed69c --local-dir build/hairdeck-trial --include "ckpt/card_vae/*" "ckpt/image_model/model.safetensors" "data/token_stats_head.json"
python tools/hair/prepare.py build/hairdeck-trial data/hair/hairdeck
~~~

See the [HairDeck source](https://github.com/hyz317/HairDeck) and
[model repository](https://huggingface.co/hyz317/HairDeck) for attribution and licensing.
The converted graph stays in data/hair/hairdeck and is excluded from Git. The HairDeck checkout can stay under build/.

## Build, test and generate

The headless GPU target needs the Vulkan SDK with shaderc_combined. The example
uses EVEngine's tensor sources directly, so the full game runtime can stay off.
The paths below assume a Visual Studio multi-config build.

~~~powershell
cmake -S . -B build/hairdeck -DAVATELIER_WITH_EVENGINE=OFF -DAVATELIER_HAIRDECK=ON -DAVATELIER_HAIRDECK_VULKAN=ON "-DAVATELIER_HAIRDECK_MODEL=$PWD/data/hair/hairdeck"
cmake --build build/hairdeck --config Release --target avatelier_hairdeck
ctest --test-dir build/hairdeck -C Release -R hairdeck --output-on-failure
$exe = "build/hairdeck/src/hair/Release/avatelier_hairdeck.exe"
& $exe data/hair/hairdeck generate build/hair.glb 50
~~~

Append an unsigned seed after the step count to vary the style. Omitting the seed
reuses the exported FP32 initial noise. Explicit seeds use the C++ standard library's
normal distribution and can differ between platforms. Very low step counts can
yield no cards. Use 50 for normal generation. Save the intermediate 192 × 40 FP32
tokens to re-mesh without repeating diffusion.

~~~powershell
& $exe data/hair/hairdeck sample build/hair.bin 50 7
& $exe data/hair/hairdeck decode build/hair.bin build/hair.glb
~~~

## Batch generation · 批量生成

多个种子可共用一次模型加载和预热。以下命令生成 hair-7.glb 和 hair-71.glb。
权重缓存只在当前进程内有效。多个种子先完成采样，再释放主模型并共享解码器。

~~~powershell
& $exe data/hair/hairdeck generate build/hair.glb 50 7 71
~~~

With multiple distinct seeds, generate appends each seed to the file stem.
Each style retains 30 KiB of tokens until decoding. A single seed uses the
filename as supplied. Run the CLI once per batch to keep weights, pipelines,
descriptor sets and recorded commands warm.

## Execution and checks

EVEngine PR #863 provides native Gemm and a per-import byte limit. The DiT import
allows up to 768 MiB. The exporter retains Gemm, replaces unit Split outputs with
Gather, and uses multiplication for squares. The VAE substitutes an approximation
of erf for GELU and a finite additive attention mask. CTest checks FP32 relative
L2 error below 1e-4 against the original PyTorch count head, decoder and a complete
DiT velocity evaluation. The count-head test runs on CPU. The other two tests
use the selected backend.

With Vulkan enabled, CTest also runs a four-step generation smoke test. When
Python is available it checks the resulting GLB header, accessors, UVs and indices.
Run the same check on a full sample with
`python tools/hair/check_glb.py build/hair.glb`.

The Vulkan adapter batches up to 128 dispatches, retains immutable model weights
across Euler steps and keeps intermediate tensors on the device until a CPU
consumer needs them. Set $env:AVATELIER_HAIRDECK_PROFILE = "1" in PowerShell to
print per-run dispatches, submissions, bytes transferred and allocation counts.

Re-export older graphs to enable head-major projections and precomputed cross-attention
keys and values. These graphs bind the learned null context at export time. They
are specific to unconditional generation. The CLI also accepts the earlier three-input
graph with a separate dit.ctx.bin.

The exporter replaces proven FP32-to-FP32 casts with Identity. For the fixed
192-token DiT, Gemm with transA and a 192 × 192 identity matrix produces the
transposed input on the device. The key projection and normalization then operate
in that layout. This trades extra arithmetic for fewer host transfers on Vulkan.
On a Radeon AI PRO R9700, warm submissions dropped from 102 to 16 per Euler step.
The v4 export fuses the two feed-forward projections and biases in each of
12 blocks into Gemm. The Vulkan adapter matches complete EVEngine FP32 kernel
signatures for selected shapes. A 16 × 16 workgroup accumulates a 64 × 64 tile
with shared memory and vector loads. Unrecognized kernels use the engine GLSL.
Set AVATELIER_HAIRDECK_NO_TILES or AVATELIER_HAIRDECK_NO_REPLAY to disable
the corresponding optimization for comparisons. Unset the variable to restore it.

The descriptor cache validates buffer handles and ranges. Command reuse requires
matching pipelines, binding revisions, dispatch sizes and readback destinations.
The scratch pool reuses dead GPU values after compute barriers. CPU uploads wait
for the previous submission to finish before overwriting a buffer. The profile
reports pool capacity in bytes, excluding staging, driver overhead and pipelines.
The cache test compares a batched seed with an independent generation and checks
that replay occurred.

On the tested R9700, three interleaved Release runs per version with default
noise and 50 steps gave median launch-to-GLB times of 6.49 s (v3) and 5.52 s
(v4). The GLBs matched byte for byte. Timings vary with device and load.

There is no automatic CPU fallback. Configure AVATELIER_HAIRDECK_VULKAN=OFF for
the much slower CPU path. To build only this example, use -S src/hair
in a separate build directory and adjust the executable path accordingly.

## Persistent GPU cache · 跨进程缓存

默认把 Vulkan 管线缓存和编译后的 SPIR-V 写到当前用户的缓存目录。首次生成会建立缓存，
后续进程自动读取，无需重新导出模型。缓存不包含模型权重、文件名、随机种子或生成的发型。
缓存损坏时会重新编译，无法写入时仍能生成。只使用当前用户信任的缓存目录。

On Windows the default is `%LOCALAPPDATA%\Avatelier\HairDeck`. Other platforms
use `$XDG_CACHE_HOME/avatelier/hairdeck` or `~/.cache/avatelier/hairdeck`.
Override with `AVATELIER_HAIRDECK_CACHE_DIR`. The file key includes a format
version, GPU and driver identifiers, pointer size, Vulkan pipeline cache UUID
and a fingerprint of the shaderc library. SPIR-V lookup also requires the exact
specialized shader source. Files are bounded to 32 MiB and 512 shaders each.
The checksum detects accidental damage. It does not authenticate untrusted data.
Writes use a temporary sibling and rename. Concurrent writers can discard each
other's new entries, which will be compiled again on demand.

Set `AVATELIER_HAIRDECK_PROFILE=1` to see shader compile and pipeline creation
times and disk hits. The counters vk_loaded and vk_saved report driver blob
bytes. The driver does not report how many internal lookups succeeded.
Set `AVATELIER_HAIRDECK_NO_DISK_CACHE=1` to bypass both application caches or
`AVATELIER_HAIRDECK_DRIVER_ONLY=1` to bypass SPIR-V reuse. Unset these variables
to restore normal behavior.

## Weight loading and upload · 权重加载与显存上传

Windows 使用只读文件映射。普通加载在解析完成后释放映射，原生索引命中时由权重共享映射。
映射失败或其他平台使用普通文件读取。DiT 加载与 Vulkan 初始化并行。
权重按设备要求对齐，放入至少 16 MiB 的显存块。首次使用时，通过映射的暂存块
分批上传，队列完成后复用暂存空间。后续采样步和种子共享已上传的权重。

With profiling enabled, `model_ms` includes releasing the input view on the default path. For mapped
files, `read_ms` measures mapping setup and page faults may occur during parsing.
`alloc_ms` and `copy_ms` measure host work for persistent weights. GPU transfer
time is included in the first step. Model load and device startup overlap.

To compare two Release builds, keep the same executable name in separate
directories to reduce driver cache differences. Both builds must support the
pipeline cache and profiling. Check `pipeline_ms` for unexpected recompilation.

### Native DiT weight index · 原生权重索引

该优化默认关闭。Windows Vulkan 版设置 `$env:AVATELIER_HAIRDECK_NATIVE_WEIGHTS="1"` 后，
首次成功加载 `dit.onnx` 时在用户缓存目录生成
`dit-fp32-v1.weights`。索引保存大块 FP32 初始化器的名称、维度、数据位置和元数据校验值。
每次启动仍需原始 ONNX 文件。命中时直接从原文件映射复制到 GPU 暂存块，省去每个权重的
独立 CPU 副本。加载线程在 Vulkan 初始化期间预读映射。图结构仍由 EVEngine 解析和校验。
取消设置该变量可恢复普通加载，`AVATELIER_HAIRDECK_NO_DISK_CACHE=1`
会同时禁用索引和管线缓存。

On the tested R9700, indexed loading reduced CPU model load time but did not reliably
reduce time to the first step or full generation. Benchmark before enabling it.
The index is local to a trusted user cache directory. Its checksum detects accidental
damage. On a miss, EVEngine parses the initializer normally. Each hit checks the
source metadata around the raw field and always reads the current payload.
The pinned importer has no initializer callback, so CMake adapts its graph initializer
call in a generated translation unit. Review the hook and bump the index version
when changing importer semantics. CPU and non-Windows builds use the stock importer.

Use the same executable with the index disabled and enabled. The fill run creates
the index. Compare `first_ms` and `total_ms` as well as `parse_ms` since page faults,
upload and eventual unmapping can happen outside the parser.

### Windows R9700 startup · 混合驱动工作站

在同时安装 NVIDIA 和 AMD 驱动、使用 R9700 推理的 Windows 工作站上，可用以下命令生成一款发型。先确认打印出的设备是 R9700。

~~~powershell
$env:AVATELIER_HAIRDECK_R9700="1"
& $exe data/hair/hairdeck generate build/hairdeck-r9700.glb 50 7
Remove-Item Env:AVATELIER_HAIRDECK_R9700
~~~

This opt-in profile skips `VK_LAYER_NV_optimus` in the CLI process when
`VK_LOADER_LAYERS_DISABLE` is unset. It can change GPU selection. Check the
printed device before using it on hybrid systems. It does not force an adapter
or change system settings. With AMD hardware it uses 64 MiB pages for DiT
weights and staging, reverting to 16 MiB for decoding. The ordinary importer
releases its mapping on a worker while the first upload starts, so `model_ms`
excludes that cleanup. The native weight index stays independent and off by default.

Profile fields `instance_ms`, `select_ms` and `device_ms` time instance creation,
adapter selection and logical device creation. `init_ms` includes those phases,
pipeline cache loading and Vulkan setup. Compare launch to first step directly
because Vulkan setup and model import overlap.
