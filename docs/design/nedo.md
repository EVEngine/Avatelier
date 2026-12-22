# NeDO garment experiment

The optional C++ executable uses the EVEngine submodule's eager CPU Tensor, layer normalization and SiLU kernels. It builds those sources directly even when the full engine build is disabled. Graph aggregation, exact GELU and the static stretch objective run in the example. No Python runtime or GPU is required for inference.

The [NeDO network](https://github.com/zhojyu/nedo/blob/7fdfb8c074c44d8257089f992e37cb431ed58933/nedo/nn/network.py) and checkpoint are from zhojyu/nedo (Apache-2.0). The converter accepts only the SHA-256 pinned release and extracts its 24 little-endian FP32 buffers without executing pickle. Weights are local build inputs.

From the repository root in PowerShell with the EVEngine submodule present:

~~~powershell
New-Item -ItemType Directory -Force build, data/garment
Invoke-WebRequest https://raw.githubusercontent.com/zhojyu/nedo/7fdfb8c074c44d8257089f992e37cb431ed58933/checkpoints/2026-12-05.pt -OutFile data/garment/nedo.pt
python tools/garment/nedo_weights.py data/garment/nedo.pt data/garment/nedo.bin
cmake -S . -B build/neural -DAVATELIER_WITH_EVENGINE=OFF -DAVATELIER_NEDO=ON "-DAVATELIER_NEDO_WEIGHTS=$PWD/data/garment/nedo.bin"
cmake --build build/neural --config Release --target avatelier_nedo
ctest --test-dir build/neural -C Release -R nedo --output-on-failure
build/neural/Release/avatelier_nedo.exe data/garment/nedo.bin data/patterns/graded.ava build/neural/skirt.obj
~~~

The four-node test checks direction times scale and three log scales against PyTorch FP32. The garment test requires a decreasing step. Each iteration uses the masked stretch gradient, previous gradient and accepted displacement. A backtracking search rejects increases in half the sum of squared stretch length errors (mm²). Pins remain fixed. Five iterations are attempted.

This reduced static objective omits inertia, gravity, bending, contact and fabric stiffness. It cannot measure collision quality or replace the default XPBD animation path.

## Vulkan dynamics

Enable the optional headless path with a Vulkan SDK including shaderc_combined and the recursive EVEngine submodules. It uses EVEngine tensor generateMatMulVariant for seven tiled FP32 matrix products. Avatelier records the generated shaders and custom graph, activation, normalization and pooling passes into a reusable Vulkan command buffer. The tiny pooled scale head runs on the CPU. This adapter owns its device and queue independently of the windowed engine GpuProgram. It requires host-visible coherent device memory. The default device substring is R9700. Set AVATELIER_VK_DEVICE to select another Vulkan device. Failure to find the device or compile shaders stops the run.

~~~powershell
cmake -S . -B build/neural -DAVATELIER_WITH_EVENGINE=OFF -DAVATELIER_NEDO=ON -DAVATELIER_NEDO_VULKAN=ON "-DAVATELIER_NEDO_WEIGHTS=$PWD/data/garment/nedo.bin"
cmake --build build/neural --config Release --target avatelier_nedo garment_tests avatelier
ctest --test-dir build/neural -C Release -R "nedo|garment" --output-on-failure
build/neural/Release/avatelier_nedo.exe data/garment/nedo.bin data/patterns/graded.ava build/neural/walk --simulate 24 walk
build/neural/Release/avatelier_nedo.exe data/garment/nedo.bin data/patterns/graded.ava build/neural/squat --benchmark 96 squat
python tests/scripts/nedo_replay.py build/neural/squat
~~~

Use walk, squat, spin or fast-spin with a fitted pleated skirt. The simulation command runs the hybrid at 18 sweeps. Benchmark mode runs both solvers at 18 and 9 sweeps. Each writes a final OBJ in meters and a headerless little-endian float32 XYZ stream in millimeters ordered by frame then vertex, starting at frame 1. The optional Windows replay script uses NumPy, Pillow and Segoe UI. Playback at 24 Hz shows simulated time.

SimulationOptions::neural_step receives the masked normalized gradient and six zero history channels once per nonstationary substep. Each prediction starts with fresh scale and history. The predictor considers spring compliance, local body planes, self-contact and inertia. Corrections are limited to 0.25 mm per axis and backtracked until this reduced objective decreases. They change the predicted positions before XPBD resets multipliers. This may change the dynamics even at equal sweep counts. Existing CPU sweeps handle crease bending, anchors, friction, self-contact and final body projection. The default library path keeps 18 sweeps and no predictor.

### Local measurement

Windows Release, Radeon AI PRO R9700, AMD driver 25.20.42.14, graded.ava, 1,488 vertices, 96 squat frames at 20 substeps per frame. One sequential run per configuration. Wall times include simulation initialization, frame capture and signed distance diagnostics. They exclude neural pipeline setup (625 ms), file output and rendering.

| Solver | ms/frame | Frames/s | Peak absolute strain | RMS vs 18 sweeps (mm) | Min signed body distance (mm) |
|---|---:|---:|---:|---:|---:|
| XPBD 18 | 219.49 | 4.56 | 12.59% | 0 | 5.58 |
| Hybrid 18 | 246.02 | 4.06 | 11.88% | 2.12 | 5.60 |
| XPBD 9 | 175.48 | 5.70 | 13.62% | 5.02 | 5.60 |
| Hybrid 9 | 198.81 | 5.03 | 13.20% | 2.99 | 5.61 |

On a deterministic synthetic feature vector the eager CPU mean (5 calls) was 64.79 ms and Vulkan mean (30 warm calls including transfer and wait) was 0.759 ms. Maximum absolute difference was 7.57e-10 m. During hybrid 9, the 1,920 predictions took 22.30 ms per frame and all passed the descent check.

The reference trajectory measures agreement with the original solver. Physical accuracy needs independent validation. No sampled vertex had a negative local signed distance. This check can miss triangle crossings and transient penetration. The skirt generated zero self-contact projections. A separate pair of panels starting 1 mm apart triggered 478 projections for hybrid 9 and 472 for XPBD 9. Their center gaps after one frame were 30.88 and 30.81 mm respectively. Both overshoot the 3.5 mm shell, so separation alone does not establish realistic contact response.

## GPU-resident cloth

Use the Vulkan build above. The optional --resident entry point accepts an output stem, frame count, action, substeps per 24 Hz frame, XPBD sweeps per substep and neural stride. Stride 1 runs NeDO every substep, 2 runs it every other substep and 0 skips neural updates. The stride resets on frame boundaries. The diagnostic layer fixture expects exactly one frame. Use graded.ava for walk, squat, spin and fast-spin. There is no wind or seat collider in this path.

~~~powershell
$exe = "build/neural/Release/avatelier_nedo.exe"
$weights = "data/garment/nedo.bin"
python tools/garment/nedo_weights.py data/garment/nedo.pt $weights
& $exe $weights data/patterns/graded.ava build/neural/quality --resident 96 squat 20 9 1
foreach ($run in 1..3) {
    & $exe $weights data/patterns/graded.ava "build/neural/replay$run" --resident 96 squat 14 7 2
}
& $exe $weights data/patterns/graded.ava build/neural/walking --resident 96 walk 14 7 2
& $exe $weights data/patterns/graded.ava build/neural/sprint --resident 96 fast-spin 14 7 2
& $exe $weights data/patterns/nedo_layers.ava build/neural/layers-gpu --resident 1 layers 10 9 1
# Requires the squat-xpbd18 files from --benchmark above.
python tests/scripts/nedo_replay.py build/neural/squat build/neural/quality.f32 build/neural/replay1.f32
~~~

Each run writes frame times (.csv), a packed trajectory (.f32), and a final mesh (.obj). The optional replay command assumes the two GPU configurations shown above. Orange indicates distance from the CPU reference, not penetration.

### Execution and numerical differences

The headless adapter reuses EVEngine tensor-generated Vulkan kernels for the graph network, including the scale head. Avatelier supplies custom GLSL physics kernels on the same queue. CPU code prepares masses, compliance and hinges through the shared cloth system, colors disjoint constraints, and animates the body once per frame. Body positions, normals and rim targets interpolate between frame endpoints. A pre-recorded command buffer and reusable fence give one queue submission and one CPU wait per frame. Particle state, XPBD multipliers, spatial grids, network activations and contact lists stay on the device across substeps. Only XYZ and three status values come back (17,868 bytes at 1,488 vertices).

The GPU indexes swept body triangle bounds in a 40 mm hashed grid. Nearest-triangle tests cover a 20 mm band. The cloth grid rebuilds each substep for vertex-face and edge-edge tests. Contact corrections accumulate in fixed point before averaging, with an outward velocity clamp to avoid launching initially overlapping panels. Flags 1, 2, 4, 8 and 16 indicate excessive grid span, node overflow, pair overflow, unstable motion and excessive per-vertex corrections respectively. A flagged run aborts.

The GPU uses FP32, graph-colored over-relaxed spring sweeps, signed hinge constraints, waist anchors, air drag, friction and midpoint checks. Woven edges get a symmetric compression and stretch guard every third sweep and on the last sweep. A per-vertex descent test limits neural proposals. The CPU path uses sequential sweeps, a one-sided extension limit and global backtracking. The measured speed change includes these algorithmic differences and the scheduling changes.

### R9700 replay results

Windows Release, 1,488 garment vertices, 2,880 cloth triangles and 17,408 body triangles. The following 96-frame runs include pose update, upload, submission, fence wait and packed readback. Initialization (about 1.2 s), independent CPU distance validation, rendering and file output are excluded. The 14 × 7 squat row pools three runs. Timing varies with GPU load and clock state.

| Action | Steps × sweeps | Neural stride | Mean ms | P95 ms | Max ms | Frames over 41.67 ms | Peak strain |
|---|---:|---:|---:|---:|---:|---:|---:|
| Squat | 20 × 9 | 1 | 28.20 | 42.34 | 45.25 | 6/96 | 14.97% |
| Squat | 14 × 7 | 2 | 18.89 | 33.71 | 39.82 | 0/288 | 15.85% |
| Walk | 14 × 7 | 2 | 15.38 | 21.15 | 28.78 | 0/96 | 10.00% |
| Fast spin | 14 × 7 | 2 | 18.42 | 27.78 | 33.53 | 0/96 | 10.00% |

16 of 288 squat frames exceeded 33.33 ms. RMS and maximum vertex differences from the 20 × 18 CPU squat were 10.28 and 38.17 mm at 20 × 9, and 15.19 and 62.58 mm at 14 × 7. These differences measure trajectory agreement only. Independent CPU surface queries at frame boundaries found no negative vertex distances, with minimum 5.985 mm for the 14 × 7 squat. Vertex checks cannot rule out edge crossings, tunneling or between-frame penetration. The skirt runs did not activate self-contact. The two-panel smoke test started 1 mm apart and finished one frame at a 3.76 mm center separation with the 3.5 mm shell. Dense multilayer clothing needs separate benchmarking.
