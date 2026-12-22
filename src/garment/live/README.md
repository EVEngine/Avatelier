# Avatelier live cloth

### Measuring the neural predictor

Use the same executable and garment in both runs. Set
`AVATELIER_AB_NO_PREDICT=1` to skip the neural prediction stage, or
`AVATELIER_AB_NO_PREDICT=0` to restore the default. Check the log for
`neural_stride 0` or `neural_stride 2`. This diagnostic switch keeps the
same weights loaded and the same XPBD budget, collision passes and rendering.
It measures the incremental frame cost of gradient preparation, inference and
proposal application. It does not measure model loading or memory savings.

Run `live outfit bench` and save build/neural/render.csv
before the next run. Repeat in reverse order to check timing variation.
Use `paced` for deadline misses. Run `capture` separately with stdout
redirected to a fresh log.
Compare multiple captures because the parallel contact solver can vary between
runs. Avoid using the capture HUD as a performance measurement.

Use the checkpoint in docs/design/nedo.md. From the repository root:

~~~
cmake -S . -B build -DAVATELIER_WITH_EVENGINE=ON -DAVATELIER_LIVE=ON
cmake --build build --config Release --target live
~~~

The native module selects the R9700. The host builds in `build/live-engine` and is staged at `build/live/live` (`live.exe` on Windows), so a Studio rebuild cannot replace it. Run it from the repository root, for example `build/live/live oxford bench`.

Run `build/live/live` for 30 Hz skirt playback. Keys 1, 2 and 3 select walk, squat and fast spin. A cycles motions, F switches the garment preset, S switches elastic or rigid skin and restarts the motion, Space pauses and Esc exits.

## Five fitting samples

Pass a garment name to `live`: `oxford`, `hoodie`, `dress`, `blazer` or `outfit`. Add `bench`, `paced`, `capture` or `movie` after it. Press R to replay, Space to pause, S to switch skin response or Esc to quit. The five samples loop every 480 frames (16 seconds at 30 Hz). During frames 1–240 the panels assemble around a standing figure. The last temporary supports release by frame 267. During frames 271–360 both arms descend by 1.30 radians about the shoulders, using cached skin weights. Frames 361–480 use six alternating steps over 2.5 m. Gait::walk computes the planted ankle targets, foot swing, two-link knee solve, pelvis shift and counter-rotation of the chest. The humerus rotates about the moving shoulder and the forearm bends around the lowered elbow. The walking model enables scapula skin weights. The shoulder pose supplies clavicle and blade rotation, with additional reach coupled to arm swing. The solver keeps its particle positions and velocities across these transitions. Both renderables share forward travel in the scene. The simulation runs in character space and does not apply world acceleration or headwind from that travel.

| Command | Independent cloth panels | Details |
| --- | --- | --- |
| live oxford | 7 | Two front halves close at five short button seams. The overlapping placket, collar tips and buttons follow the cloth surface. |
| live hoodie | 8 | The hood joins the back neck and closes at its crown. The patch pocket attaches at the top, bottom and lower corners, leaving side openings. |
| live dress | 8 | Four bodice darts shape the flat pattern. Two flared skirt panels join the waist and close at the sides. |
| live blazer | 8 | A single closure joins the curved front edges. A separate back lining attaches along its top and sides with a free lower edge. |
| live outfit | 15 | Oxford shirt inside a lined blazer. Two independent sets of seams share a GPU collision grid. |

The outfit uses 5 substeps and 5 sweeps per substep by default. The shirt releases its shoulder guides 16 frames before the jacket. Frames 268–318 reduce the body clearance from 10 to 7.5 mm for the shirt and from 19 to 16 mm for unlined jacket regions. The lining has 16 mm clearance with an extra shell thickness on the covering panel. The arms lower by 1.16 radians for sleeve clearance. The jacket has 4.5% extra horizontal and 2.5% extra vertical ease on the body. Each sleeve panel has 10% extra depth, giving 44 mm of circumference ease. Both garments share the same woven density, in-plane coefficients, drag, damping and friction. Bending stiffness is separate. The solver combines sliding unilateral contact at matched pattern points with oriented vertex-face contacts. The lining retains its own ordering constraints.

The inter-garment broad phase indexes the union of old and predicted triangle bounds. Shared vertices and edges each have one owner face per garment. For transverse crossings the GPU bisects the signed volume of a moving vertex and face or two edges eight times. A sign change brackets one root. Grazing, coplanar or multiple crossings within a substep can escape this test, as can corrections after prediction. Existing discrete contacts remain active. The contact cache retains one shirt triangle and barycentric anchor per jacket vertex across frames, resets on replay and refreshes after 9 mm of relative displacement or a new crossing. Edge contacts are regenerated each substep. At the end of the frame three bounded passes rebuild the cloth grid, test both directions of edge-triangle intersection and separate the outer panel along the shirt normal before rejoining seams. Before finishing each substep the GPU checks the oriented vertex-face contacts again at the sewn positions, corrects the outer garment and re-applies the seams. The capture log records `ccd frame vertex_face_hits retained_anchors edge_edge_hits`. Hits are summed over substeps, and retained anchors are counted at the start of each frame.

Run `live outfit capture > outfit.log`. The outfit log measures signed distances at registered points. Tangential sliding and local folds can make those negative even without a crossing. Every frame the capture also checks strict triangle crossings between garments on the unsmoothed simulation mesh. It excludes trim, coplanar overlap and between-frame events. The crossing counts are diagnostic and passing the seam checks alone does not guarantee collision-free cloth.

These demos use the corresponding .ava files in examples. The pocket and lining attach to interior grid points in shirt.hpp. Their placements are specific to these patterns and do not appear as seam lines on the flat SVG. Collars, lapels, placket trim and button disks use GPU surface geometry. Cuffs and waist trim use color bands. The buttons stay fastened after assembly. The hood hangs behind the neck. This version has no permanent skirt pleat constraints.

Append bench for uncapped timings or paced for 30 Hz deadlines. Both write build/neural/render.csv. Run capture separately for contact diagnostics. For example, in cmd.exe from the project root run

```bat
live hoodie capture > hoodie.log
```

Each cap and armhole pair uses matching cubic offsets with different front and rear control points. The waist dress keeps the first 20 mm above the underarm straight to clear the dart tips. On the hoodie the back curve ends 20 mm below the shoulder to preserve the neckline.

The pocket and lining use ordered normal separation at free vertices in addition to the ordinary vertex/face and edge/edge self contacts. Each sample follows a corresponding base vertex and two local tangent neighbours. The lining reserves 3.5 mm of additional clearance on the back shell. A final projection of the free layer protects the gap after seam take-up. This assumes registered panels with limited tangential slip. Hood folds use ordinary self contacts only. Diagnostic lines beginning with layers report frame, sample count, inversion count and minimum signed separation in millimetres.

The five samples use the original 165 g/m² cotton mass and in-plane response. At 20 mm resolution the bend settings are 14 for the shirt, 21 for the hoodie, 6 for the dress and 31 for the blazer. These are illustrative solver parameters. Set AVATELIER_REFERENCE_BEND=1 before capture to use the original cotton bend setting of 38 with identical motion and lighting. Clear the variable after comparison. Capture logs a bend row for each walking frame with frame number, mean absolute hinge deviation in degrees, count above 20 degrees and total hinge count. This measures curvature, including large-scale draping around the body. It does not count distinct wrinkles. The shader estimates ambient occlusion from the actual concavity of the cloth mesh.

Movie mode saves a PNG sequence under build/sewing/<style>-gait-frames. Capture mode saves stills under build/sewing with the style prefix. The frame counter in capture mode includes diagnostic overhead. Use bench to compare rendering costs. Contact diagnostics sample the cloth vertices and triangle centers against the body. They cannot certify separation between garment layers.

## Six-panel drop shoulder top

Run `live six` for the contrasting sleeve version. It uses the same controls as `live shirt`. The six_panel.ava pattern has two body panels and four half sleeves. Each sleeve starts 80 mm away from the body panel. The four armhole seams close over 68 frames while the shoulders and sleeve tops close. Side and underarm seams follow. The 80 mm side vents remain open.

The solver dispatches two independent groups of distance constraints. A particle may be used once per group. At a shoulder or underarm junction the two groups connect four corners into a loop. The first group uses the first eight seam declarations, with the four upper seams pinned temporarily. The second uses the last four arm/cap pairs. Layout, guides and sleeve colors use this example's panel names and dimensions. Changing the cut may require editing shirt.hpp.

Use `live six capture > six.log`. The audit includes both groups. The movie output directory is build/sewing/six-frames. The bench and paced modes use build/neural/render.csv as below.

## Short sleeve assembly

Launch `live shirt`. R restarts assembly, S toggles elastic skin and restarts, Space pauses and Esc exits. The 12 second loop uses a stationary fitting pose and an orbiting camera. The shirt replaces the skirt.

The side_slit.ava example uses Sewing::Deferred to keep front and back independent. Its four seams have 80 particle pairs. Temporary guides hold the shoulders and steer the sides below the arms. GPU distance limits shorten progressively along the shoulders, then along the sides and sleeve bottoms. The guides release completely by frame 267. The paired edges stay constrained while the hem slits, cuffs and neckline remain open. Guide coordinates and seam order are specific to this pattern and body.

Append `bench` or `paced` to `live shirt` to measure throughput or 30 Hz deadlines. Use capture separately for stills and GPU diagnostics. Each audit row gives frame, mean and maximum pair distance in mm, negative sample count, minimum signed contact distance in mm and highest cloth vertex in mm. Use the final 360 rows after warmup. Vertex and triangle centroid samples can miss edge crossings. Movie mode writes numbered PNGs to build/neural/frames, replacing previous recordings there.

Run `live bench` for 12 warmup frames and 360 uncapped frames. build/neural/render.csv records update-to-update times including the CPU pose, GPU solve, body pose upload, rendering and present. The solver borrows the EVEngine Vulkan device and graphics queue. Presentation timing does not measure monitor scanout.

Run `live paced` to verify 30 Hz deadlines. This diagnostic waits for the graphics queue after present before recording work_ms. A negative slack_ms means that completion missed its scheduled deadline. Frame intervals include the pacing sleep and can vary with Windows scheduling. The normal viewer omits this queue drain. Both benchmark modes write build/neural/render.csv. Preserve each run under a separate name.

Except for the outfit, the viewer advances 120 frames per action with 10 substeps per frame and six XPBD sweeps per substep. Set AVATELIER_QUALITY=high for 12 substeps and seven sweeps. Both configurations use neural stride two and the same render resolution. The standalone validation path keeps 96 frames at 24 Hz with 14 substeps. The body broad phase groups eight adjacent triangle indices, compacts the cell lists and interpolates conservative endpoint bounds before exact distance queries.

Run `live capture` for stills or `live movie` for 360 numbered PNGs in build/neural/frames. Encode them at 30 fps. Both modes enable screen readback and are excluded from benchmarks.

For background recording, run `build/live/live movie` from the repository root. On Windows the program is `build\live\live.exe`. Then encode the frames:

~~~
ffmpeg -framerate 30 -start_number 1 -i build/neural/frames/%d.png -frames:v 360 -c:v libx264 -pix_fmt yuv420p build/neural/movie.mp4
~~~

## Quad surface

The live skirt uses a periodic 48 by 30 quad grid, including the waistband. The physical particle and collision meshes remain unchanged. After the last substep, one compute dispatch evaluates the regular Catmull-Clark limit surface at four intervals per axis per patch. Cubic B-spline derivatives give normals independent of the render diagonal. The two open ends use linear extension. This evaluator requires a regular cylinder without holes or extraordinary vertices.

Marked vertical pleats use a visual sharpness ramp from 15 to 60 degrees and full crease weight at 8 N mm/rad. Zero crease weight keeps the normal continuous. These thresholds are shading and shape choices. No changes feed back into XPBD. The shader writes the interleaved EVEngine MeshVertex stream directly to a storage and vertex buffer. Vertex-input and compute barriers protect reuse across submissions on the same queue. The renderer binds the resident override for the skirt. The host provides the skeletal pose, waits before recycling solver inputs and reads eight bytes of diagnostics per frame (error flags and peak surface displacement). The standalone check uses a separate device with readable output.

To check both presets on the R9700 with BUILD_TESTING enabled, run from the repository root.

~~~powershell
cmake --build build/neural --config Release --target avatelier_live_check
build/neural/Release/avatelier_live_check.exe data/garment/nedo.bin data/patterns/drape.ava data/patterns/graded.ava
~~~


## Elastic body surface

The interactive Vulkan path uses three compute passes before the body broad phase. The first integrates damped secondary motion relative to the posed body using four implicit steps at 120 Hz. The second filters displacement over neighbouring vertices and restores the prior deformed frame. The third reconstructs area-weighted normals and writes EVEngine MeshVertex data directly into a GPU vertex buffer. Fabric collision uses those same deformed positions and normals. The CPU mesh is used to establish topology once.

The response uses bind-space fat thickness and regional support masks. Cloth proximity within one millimetre of the clearance threshold contributes a bounded, barycentrically distributed compression estimate on the following frame. This is a visual approximation. It does not solve volumetric tissue or measure physical contact pressure. Peak displacement is reported from the preceding frame when the solver fence is recycled. Set AVATELIER_RIGID=1 before launching for a zero-displacement control.

The skin uses nonmetallic shading, roughness 0.53, bind-space pigmentation, texture grain and a warm shadow tint tied to the scene sun. In skirt mode the fitted jersey is painted on the same surface, with per-pixel trim from a signed-distance coordinate. In shirt mode the turquoise fabric has independent cloth dynamics over a dark base layer. Full subsurface transport is outside this material.

## Experimental iterative NeDO in Live

Build the `live` target and export the official 2026-12-05 checkpoint to data/garment/nedo.bin.
Compare XPBD 9x5, NeDO 3x1, NeDO 4x1 and NeDO 3x2 by launching the outfit
once per setting. The runs share the Live output files. Run one at a time.
Each uses the same 480-frame outfit sequence. Bench excludes image
readback, paced targets 30 Hz and capture records diagnostics.

`--solver nedo` selects the iterative experiment. `--solver xpbd`
removes neural prediction. Leaving the flag off preserves the original
predictor and XPBD path. `--steps` selects substeps and `--sweeps`
sets iterations per substep. `--yarn` controls extra woven strain
projections after each neural proposal. Count these in performance comparisons.

The released network uses one previous gradient and one accepted displacement
per vertex. Its weights cannot consume a three-step history. Potential gradients
use SI units with mm geometry, fixed-point accumulation, authored rest shapes,
and the Live seam schedule. The GPU uses swept boxes and conservative separating planes for vertex/face and
edge/edge proposals. This does not repair pre-existing intersections. Moving
body contacts use a local tangent approximation. Seam, yarn and contact repairs
after truncation can still cause crossings. This experiment is unsuitable for
production multilayer garments. Reference https://github.com/zhojyu/nedo/tree/7fdfb8c074c44d8257089f992e37cb431ed58933

### Swept correction experiment

The iterative path now runs another swept check between accepted neural proposals.
It combines the yarn, attachment and layer corrections with a skin projection,
then truncates the resulting motion from the saved iterate. The next feature
vector includes the accepted correction. The terminal body push in finishVertex
can still change the position outside this sweep. Near-degenerate contacts try
additional axes and certify the interval against all endpoints in both
orientations. Existing intersections may have no valid separator.

To reproduce the 3-by-2 trial, run `live outfit --solver nedo --steps 3 --sweeps 2 --yarn 6`. Counts from diagnostic
runs with startup errors do not qualify for acceptance. The shader changes
do not require engine source edits. Build host.cpp with the exact Vulkan
Graphics.h used to compile EVGraphics.lib. Rebuild the dependent engine objects
when the graphics class layout changes.

### Post-contact thread projection and short timing probe

After the last correction of each learned substep, threadProposal evaluates
the remaining extension of each unilateral thread with frozen endpoints.
The inverse-mass split is exact for one isolated pair before clipping.
A vertex on two seams averages their corrections. Overlay correction uses
the registered base triangle. All faces enter the swept index. Only moving
faces launch thread queries, with moving/moving pairs owned by the lower
face index. applyThread accumulates the accepted displacement into history.
This extra step is specific to the Live sewing scene.

Use `live probe` to time four opening frames after two warmup frames
and a reset. The output is build/neural/probe.csv. It is deliberately separate
from the full 480-frame benchmark. `live probe --steps 10 --sweeps 30`
at 30 Hz exercises the upstream timestep and iteration count. With
`--yarn 1` this still includes Live-specific safety projections.
It does not reproduce the upstream dataset, weights training or material setup.

### Joint seam and contact experiment

Run `live outfit --solver nedo --steps 3 --sweeps 1 --yarn 8` for the welded outfit
without changing the default solver. It runs three substeps, one neural update each
and eight yarn guard passes. Add `bench`, `paced` or `capture` before the flags.

For the iterative solver, each active pair uses a common ordering and four
local iterations over the thread length, two skin planes and two registered
layer planes. Closed threads are condensed into one translational
degree of freedom per connected component. The CPU sorts closure events once
and builds member lists with half-open lifetimes. A corner joining two existing
groups replaces both with their union. The GPU selects groups by assembly time,
so restart and the transition from assembly to walking require no readback.

The expanded particles keep panel-local masses, material stencils, network
features, render indices and UVs. The physical state and displacement use
mass-weighted restriction and broadcast. Gradients are summed and divided by
the number of copies for the checkpoint's per-vertex input convention.
All copies use the most restrictive swept fraction. Final contact and velocity
updates are restricted again before rendering. This preserves the existing
network layout and does not reduce the number of neural vertex evaluations.
After the last link of a corner closes, its shared representative also
excludes indirectly connected faces from self-contact. After frame 270
the solver caps velocity carried into the next substep at 8.5 mm per
substep, matching the displacement guard used for neural updates. This
numerical limiter can damp rapid motion. The instantaneous merge and
final contact projections are discrete and can
still introduce intersections. Layer sample order does not prove triangle
separation. This mode assumes dynamic, unpinned seam endpoints.

The outfit fixture has 6078 copies, 463 seam links, and 5623 independent
physical nodes after closure. The eight redundant links close cycles.
The last side thread closes at frame 234. The capture audit measures every
seam including sleeve attachments and requires zero endpoint distance from
that frame onward.

A capture, bench and paced study of the same tag flags
any inter-garment triangle intersection, layer reversal, negative body sample,
post-assembly gap over 1 mm, or missed presentation deadline. The gap uses
the existing sewing tolerance. Negative slack is relative to the cumulative
30 Hz presentation schedule, so one stall can affect multiple deadlines.
The capture, queue-drained timing and paced playback use separate executions.
Differences in contact order can change their trajectories.
