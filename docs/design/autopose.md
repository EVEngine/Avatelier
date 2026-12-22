# AutoPose

Build the solver and run its numeric check:

    cmake -S . -B build/core
    cmake --build build/core --config Release --target avatelier_autopose
    build/core/Release/avatelier_autopose --test

Studio exposes the same solver in its pose view. C++ callers can construct avatelier::AutoPose with a BodyRecipe, copy desired
markers from controls() into a sparse PosePins map and call solve(). Use the
result with MotionRig of the same recipe. The IK baseline starts from neutral with
a bend prior and penalizes channel deviation. Preview uses eight iterations,
release uses eighteen. Constraints are soft. Balance measures the distance of
the approximate projected mass center outside the support box. Ankle pins
release floor support, including when both ankles are pinned. Collision
resolution is disabled. This is a static humanoid IK tool without time interpolation or mesh editing.


## Neural prediction

AutoPose::predict maps 15 sorted controls (three bind-relative coordinates
normalized by pelvis height and a presence bit each) through two 64-unit
ReLU layers to 18 pose channels. Weights are read from data/pose/autopose.bin
(little-endian magic `AVAPO01`, then four uint32 counts 60, 64, 64, 18, then
the six float tables). Replacing that file does not require a rebuild.
AutoPose::solve uses the learned seed and stiffness reference by default.
It blends only active channels, retaining the stance prior for planted legs.
Near neutral the network fades out. Use solve(pins, 18, false) or run the
line protocol with --ik to compare the original solver.

The embedded weights come from seed 2718: 9000 training and 1000 held-out synthetic
FK poses on the default body. The benchmark takes the first 48 qualifying
wrist cases with at least 150 mm displacement, sometimes adding the opposite
wrist and pelvis, at 12 iterations. Mean hidden joint error was 134.94 mm
for IK and 97.35 mm with prediction. Hidden elbow error on the controlled
side was 96.54 and 75.12 mm respectively. These tests measure reconstruction
on the synthetic distribution only. No motion capture, external checkpoints,
perceptual evaluation or temporal training was used.

## ProtoRes on EVEngine

Enable the optional adapter to use EVEngine eve::tensor::OnnxModel CPU inference
as the editor default. A normal build without this flag keeps the original MLP.
Build from a checkout with third_party/EVEngine and its external/zeroerr present.

    cmake -S . -B build/core -DAVATELIER_PROTORES=ON -DAVATELIER_WITH_EVENGINE=OFF
    cmake --build build/core --config Release --target avatelier_autopose
    ctest --test-dir build/core -C Release -R "^(autopose|protores_parity)$"

The mesh adapter option is independent. The model is copied next to the executable.
The line protocol still accepts --mlp and --ik to bypass the ONNX model.
Missing or incompatible models fail explicitly. For a native host link
avatelier_protores and use the following before the first solve.

    #include "avatelier/protores.hpp"
    avatelier::AutoPose solver;
    solver.setPredictor(avatelier::loadProtoRes("protores.onnx"));

This is an independent position-only variant of the architecture in
[Oreshkin et al., ICLR 2022](https://arxiv.org/abs/2106.01981).
It uses two prototype subtraction/accumulation blocks, a 45-coordinate
position decoder and an 18-channel IK decoder for Avatelier. The training
set is synthetic. No Unity code or pretrained checkpoint is included.
Rotation and look-at inputs and official checkpoints are unsupported.

The static opset 15 graph uses FP32 pins[15,18] in sorted control order.
Each active row holds 3 times the bind displacement divided by pelvis
height, followed by a 15-way joint ID. weights[1,15] averages active rows.
The pose[1,18] output follows the embedded training channel order.
Zero active pins bypass the model. Keep the graph and channel order paired.

In the 48-case wrist benchmark ProtoRes averaged 0.65 mm target error,
0.42 mm support error, 75.60 mm hidden active elbow error and 98.24 mm
hidden joint error. The original MLP was slightly better on hidden joints.

## Neural-IK-SMPL Vulkan trial

This optional local experiment requires the externally licensed
[Tevior epoch 13 checkpoint](https://huggingface.co/Tevior/neural-ik-smpl).
Observe its non-commercial research restrictions. The default predictor stays
in use unless this build is selected. No checkpoint or converted graph is bundled.
Place an ONNX at a path you choose, then build and run:

    cmake -S . -B build/core -DAVATELIER_WITH_EVENGINE=OFF -DAVATELIER_PROTORES=ON -DAVATELIER_SMPL_VULKAN=ON
    cmake --build build/core --config Release --target avatelier_autopose
    build/core/Release/avatelier_autopose --smplik path/to/trial.onnx

The fixed FP32 graph receives six positions (pelvis, head, left/right foot,
left/right wrist), Z-up metres, neutral shape. Missing controls use bind
positions. Native ankles approximate SMPL foot positions with scaled offsets.
The adapter decodes 24 local 6D rotations and projects spine, shoulder,
elbow, hip, knee and ankle rotations into AutoPose channel priors. Root
placement comes from the pelvis target and support solve. Controls outside
the six-point set are handled by native IK. The native body retains its own
bone lengths and joint limits. There is no SMPL mesh dependency.

The Vulkan graph is warmed at startup and must stay on its creating thread.
During a drag it uses six IK iterations without the fine scapula contact search.
Releasing reproduces the preview and refines from it with full shoulder fitting
for three steps. Single-foot support transitions gradually over the first 7.5%
of pelvis height in ankle travel.
