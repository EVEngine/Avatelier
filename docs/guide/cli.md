# Avatelier

An open-source toolkit for AI agents to create game characters and design clothes.
See [architecture](docs/design/architecture.md) for the design and prototype scope.

## Documentation · 文档

| | 中文 | English |
| --- | --- | --- |
| User guide | [生成人台](docs/guide/zh/start.md) | [Generate a mannequin](docs/guide/en/start.md) |
| HairDeck | [本地生成发片](src/hair/README.md) | [EVEngine ONNX hair generator](src/hair/README.md) |
| Patterns | [服装设计语言](docs/design/garments.md) | [CLI and constraints](docs/design/garments.md) · [Adaptive vest](data/patterns/adaptive.ava) |
| Development | [引擎与 CI](docs/design/dev/build.md) | [Engine and CI](docs/design/en/build.md) |
| Design | [人体与服装路线](docs/design/dev/anatomy.md) | [Anatomy and garment roadmap](docs/design/en/anatomy.md) |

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
cmake --build build --config Release --target avatelier mannequin_tests
./build/Release/avatelier body 1750 420 960 800 980 > body.obj
```

Arguments in mm are height (1400–2100), torso shoulder span (320–540),
chest (700–1300), waist (550–1250) and hips (750–1350). Omit all arguments
for the example defaults. These are independent software bounds, not
anthropometric validity guarantees. OBJ uses metres, Y up, +Z forward.
The 32-point loops use fixed indices. Shoulder span excludes the arm shells.
Six closed shells overlap at joints. This is a measuring proxy without skin weights,
UVs or continuous joint surfaces. Do not use it as a finished animation mesh.

## Bind skeleton

Start with `--preset male` or `--preset female` as the first option.
These are editable artistic examples with the same 25 joints. Omitting the
preset keeps the neutral template. Optional dimensions and limb flags follow
the preset and override its values.

```sh
avatelier body --preset male --skeleton > male.json
avatelier body --preset female --glb female.glb
```

| C++ recipe | Height / shoulder / chest / waist / hips (mm) | Upper arm / forearm | Thigh / shin | Hip joint spacing scale |
| --- | --- | --- | --- | --- |
| `avatelier::male_recipe()` | 1780 / 450 / 1000 / 830 / 970 | 1.02 / 1.03 | 1.01 / 1.02 | 0.98 |
| `avatelier::female_recipe()` | 1650 / 380 / 900 / 710 / 990 | 0.98 / 0.97 | 1.02 / 0.99 | 1.10 |

In C++, `recipe.legs.hip_span_scale` adjusts the distance between hip
joints independently of hip circumference. At 1750 mm height, 1.0 gives 180 mm.

Add `--legs 1.10 1.05` for symmetric thigh and shin height ratios.
Append `--skeleton` to emit a 25-joint JSON hierarchy in mm using the same
recipe. OBJ remains in metres. See the user guide for parent indices and units.
Use `--layer anatomy` for closed internal geometry proxies, or select `bones`, `muscles` or `tendons` separately.
The bone layer includes a [BodyParts3D skull](docs/design/studies/skull.md), [parametric femurs](docs/design/studies/femur.md) and [pelvis and shin bones](docs/design/studies/leg-bones.md) adapted from The Database Center for Life Science
under [CC BY-SA 2.1 Japan](https://creativecommons.org/licenses/by-sa/2.1/jp/).
Use `--layer bones --jaw 1` to inspect the open jaw. Keep the model attributions in shared exports.

### Native character studio

The [Windows EVEngine studio](apps/studio/README.md) uses one shared
recipe across body proportions, facial features, procedural hair and
fitted clothing. Configure with `-DAVATELIER_STUDIO=ON` and build the
`studio` target. Place both layered GLBs in `data/body`, or pass
`-DAVATELIER_STUDIO_INPUT`. The custom host builds in `build/studio-engine/`,
independently of the live cloth host. Launch `build/studio/studio.exe`. The studio
stores parameters in `character.txt`. The head tab edits facial features
and exports the GLB. The structure view composites bone, muscle and skin.

The same workspace includes pose editing, garment painting, four ready-to-wear
hair presets and optional local HairDeck generation.

### Layer inspection

Studio reads prepared `male-layers.glb` and `female-layers.glb` files.
The structure view composites the nearest
surface of each enabled layer in bone, muscle, skin order. Visibility
and opacity persist in mesh extras. Other GLB viewers may show only
the default skin scene. The two additional scenes contain static
meshes fitted using local affine maps from template to edited skin.
They do not follow subsequent morphs or animation. Muscles are partial,
especially in the face, hands and feet. Local intersections are possible.
Keep bone mesh credits with redistributed models.

### Comparing body shapes

For a matched adult comparison, use the same final stature and head count.

```sh
avatelier body --preset male --height 1750 --heads 7.5 --glb male-175.glb
avatelier body --preset female --height 1750 --heads 7.5 --glb female-175.glb
```

For a detailed matched pair with finger, toe and eye joints, install NumPy
and Pillow 10.1+ and run the following from the repository root. Use a
dedicated output directory as the script overwrites its named outputs.

```powershell
python tests/scripts/matched_pair.py build/core/Release/avatelier.exe build/matched --font C:/Windows/Fonts/msyh.ttc
```

Omit `--font` for English labels. Each OBJ contains editable bind-pose
quads in metres. Each GLB contains the triangulated skin, six expression
targets and eyes focused 1050 mm ahead. The script compares bind vertices,
checks edge pairing and renders front, side and rear views under common
lighting. See `comparison.png` for clay shading and `silhouettes.png` for
outlines. In `measurements.json`, ear projection is the lateral difference
between the outer ear and temple in a band 110–140 mm below the crown.
Joint spans measure joint centres rather than external surface widths.

Each recipe has editable `shape` controls in [-1, 1]. Positive
`pelvic_flare` spreads and lowers the iliac crest, `rib_size` enlarges the
rib cage, `shoulder_slope` lowers the outer shoulder and `waist_curve`
narrows the waist laterally. The surface fits the template girths before
the final height transform. Regional defaults in mm cover chest, back,
hips, glutes and outer thighs. Override individual regions with e.g.
`--fat glute.L 8 --fat glute.R 8` when exporting a skinned character.

### Reference reconstruction

After exporting the matched pair, install SciPy alongside NumPy and Pillow
and run `python tests/scripts/reconstruct.py build/matched build/mh`. The first
run downloads the CC0 [MakeHuman hm08 mesh](https://github.com/makehumancommunity/makehuman/blob/a8bc2d54ff0ac92e78ff71431b1023eda42bf482/makehuman/data/3dobjs/base.obj)
and six [adult targets](https://github.com/makehumancommunity/makehuman/tree/a8bc2d54ff0ac92e78ff71431b1023eda42bf482/makehuman/data/targets/macrodetails).
For each sex the example averages the three young adult target offsets,
excludes helper geometry and normalizes height to 1.75 m. These synthetic
references are examples, not population measurements.

The starting positions and skin weights come from the matched GLBs. The
script aligns the limbs, estimates a smooth displacement field from
bidirectional nearest neighbours at progressively smaller scales and
retains the Avatelier OBJ face indices. The two reconstructed OBJ files
are static meshes in metres. The matched GLBs remain in their original
poses and their rig and expressions are not refitted by this example.

`errors.json` compares independent area-weighted samples (160,000 per
surface) in mm and binary mask intersection over union at 0.195 pixels/mm.
These distances include sampling noise and do not measure correspondence
of facial landmarks or fingers. Local fold relaxation does not guarantee
that distant patches never intersect.

### Face editor

In 细节, skin swatches set the body's linear glTF base color. Iris
fibers, pupil color and radii modify only the rigid globe vertices.
Both eyes share one preset. Skin and cornea each have independent
roughness and KHR_materials_specular strength. The preview uses studio
lighting, so highlights depend on lighting in the target renderer.

The same tab controls eyebrow pigment, facial hair,
one adjustable scar and freckles. These are vertex colors on the rest
mesh, so they follow morphs and skinning. Fine lines are limited by
vertex spacing. Brow presets also carry their pigment settings.
Edited GLBs store the visible result in `COLOR_0` and preserve original
colors in a buffer view referenced by `mesh.extras.detailSource`.
Reopen the exported GLB directly to keep editing. Third-party optimizers
may discard this backup and the settings in `mesh.extras.detailSettings`.

The head tab loads either `*-sculpt.glb`. Eight bilateral pairs and five midline handles use compact
ellipsoidal falloff in the matched bind mesh. They add 21 signed sparse
morphs after the six expression targets. Each handle has one anatomical
axis. The editor writes default morph weights, not baked positions.
Use a viewer supporting negative morph weights and sparse glTF accessors.
The normal deltas use a central difference. The feature library appends
15 more channels for eyes, brows, nose, mouth and ears. Each family has
three alternatives plus the original and a 0–100% strength control.
Saving a part writes a portable JSON preset including related local
controls. Loading a preset into another compatible model changes only
that family. The library uses continuous deformations on the shared
topology and cannot import unrelated OBJ meshes.

Use the blink preview to check eyelid closure. On GLB export the editor
updates both blink deltas from their original endpoints and the selected
eye style. Changing eye style directly in another viewer bypasses this
correction. Keep mesh extras and sparse accessor indices intact for
round trips. Tests cover individual endpoints, two simultaneous sculpt
extremes, eye clearance at closure and mouth motion for each mouth style.
Arbitrary mixtures can still produce intersections.

### Age and style proportions

Combine either base recipe with an age and a silhouette style. The default
adult natural combination preserves the original geometry.

```sh
avatelier body --preset female --age teen --style anime --heads 6.5 --height 1580 --glb teen.glb
avatelier body --age child --style chibi --heads 3 --leg-fraction 0.32 --glb chibi.glb
avatelier body --preset male --style heroic --heads 9 --skeleton > hero.json
```

| Age | Height multiplier | Natural head count |
| --- | ---: | ---: |
| toddler | 0.54 | 4.5 |
| child | 0.73 | 5.75 |
| teen | 0.93 | 6.9 |
| adult | 1 | 7.46 |
| senior | 0.97 | 7.1 |

The torso uses the lumbar and pelvic joint heights to place the age
adjustments. The toddler preset targets waist and hip circumferences
near 94% and 99% of the chest circumference respectively. Child and
teen presets interpolate toward the authored adult shape. Senior adds
more abdominal depth than width. These are adjustable artistic starting
points. Custom girths can fall outside these ratios because the deformation
is bounded. Regional chest, hip, glute and outer thigh defaults fade
with youth. Explicit regional fat overrides retain their input values.
Use `measure_girths` on the finished character for final measurements.

`--style natural|anime|heroic|chibi` adjusts head count, leg share and
breadth. Anime and chibi also broaden the forehead and cheeks, soften
lip projection and enlarge the iris. With `--eye-rig` the open eyelids
follow the larger eye shape while retaining the blink seam. Use
`--heads 7.5 --height 1750 --eye-rig --face-colors` to compare adult
presets at equal scale. These are artistic controls. They do not simulate biological aging.
Explicit overrides take precedence regardless of flag order.

Chibi heads are 18% wider at the same head height and have rounder lower
cheeks. To compare all 40 age, style and sex combinations at a common
scale, install NumPy and Pillow 10.1+ and run

```powershell
python tests/scripts/proportion_sheet.py build/core/Release/avatelier.exe build/proportions.png --font C:/Windows/Fonts/msyh.ttc --jobs 4
```

Omit `--font` for English labels. The companion CSV records height in mm,
target and measured head counts, and hip height, arm length, posed width
and foot depth as fractions of height. Measured head count and head
width-to-height ratio use a chin estimate from a narrow strip near the
front midline of the mesh.

* `--height` sets final height in mm (600–2500).
* `--heads` sets stature divided by crown-to-chin height (2.5–10).
  The chin reference plane sits at 86.6% of source height before scaling.
  The projecting chin follows the enlarged head while the throat blends
  into the neck. The closed-mouth rest-pose check samples the lowest
  central surface point forward of the throat, within 4% of head length
  from the midline and at least 30% of head length forward of the root.
  Fitted meshes align this point before jaw rotation, blending the
  correction into the jaw and throat. The adjustment is capped at 3 mm
  per 1750 mm of source height, so extreme custom shapes may differ.
  Opening the jaw can move the chin below the reference plane.
* `--leg-fraction` sets hip joint height divided by stature, at least 0.20,
  leaving at least 0.15 of stature between hip and chin. This overrides total
  leg height while retaining the knee split from `--legs`.
  The arm uses a separate vertical scale anchored at the shoulder, so
  changing the hip split preserves the relative vertical spans of the
  upper arm, forearm and hand in the standard presets.
* `--head-width` scales head width and `--body-width` scales body width
  and depth, including arm spread (0.6–1.5 each).

```cpp
auto recipe = avatelier::female_recipe();
auto &p = recipe.proportions;
p.age = avatelier::Age::teen;
p.style = avatelier::Style::anime;
p.heads = 6.5;
p.height_mm = 1580;
p.leg_fraction = 0.51;
auto character = avatelier::build_character(recipe);
```

The transform runs after fitting. Input circumferences apply to the base
body and can change in the styled output. Use the recipe-based APIs for
the styled rig, proxy, anatomy and skinned character.

### Skinned character preview

The procedural character uses a closed quad cage. Export the control
mesh before tissue fitting, the fitted surface or the detailed surface
with three Catmull–Clark levels. OBJ output uses metres.

```sh
avatelier body --preset male --cage > cage.obj
avatelier body --preset male --quads > fitted.obj
avatelier body --preset male --detailed --quads > detailed.obj
avatelier body --preset male --detailed --glb preview.glb
```

`control_cage(recipe)` exposes the initial loops. `Character::quads` retains
the fitted topology. The triangular view supports the existing `--surface`
output, GLB and triangle-based consumers. Detailed mode adds procedural
facial and torso relief. Each eye and the mouth has four concentric quad
loops with a closed centre strip. The nose has two inset alar patches.
Each ear has six loops from the temporal opening into the concha.
Additional quad rings turn the lips inward into a sealed oral cavity.
The gingiva, anterior crowns and tongue are sculpted on that continuous
surface. The lower arch follows the mandible. Individual teeth are not
separate objects. Use `--tongue 0.8` or `recipe.face.tongue_lift` for
tongue elevation (0–1, default 0.5). Use `--jaw 0.5` to open the
mouth halfway. The range is 0 to 1, with up to 14 degrees of jaw rotation.
In C++, set `recipe.face.jaw_open` before building the detailed mesh.

```sh
avatelier body --preset male --jaw 0.5 --quads > half-open.obj
avatelier body --preset male --fingers --face-colors --jaw-target --jaw 0.5 --glb expressive.glb
```

`--jaw-target` or `write_jaw_glb(recipe, output)` generates a GLB
with a `jawOpen` morph target from the closed and open procedural poses.
The initial weight is the requested jaw opening. Intermediate morph
weights interpolate linearly, while a static pose uses the rotation arc.
The crown and toe tips use square grid caps. Each palm has four finger
openings with shared webbing and a separate lateral thumb opening.
Each fingertip has two inset quad loops around the nail plate, continuous
with the skin. The four long fingers have support rings on either side
of each interphalangeal joint. In detailed mode, the wrist and hand
landmarks position the dorsal tendons, knuckles and palm pads.
Use `--hand 0.93 0.97 0.95` to set palm width, finger length and
finger thickness, respectively. These are the female preset's artistic
defaults. The male preset uses unit gains. Both presets allow overrides
through `BodyRecipe::hand`. Gains range from 0.9 to 1.1 and thickness
must not exceed 1.05 times width to preserve web spacing.
Use `--fingers` for the corresponding articulated skeleton.
The extra loops change vertex indices relative to older exports.
Regenerate matching morph targets and any per-vertex data together.

The foot continues the ankle loops around the heel and arch into five
toe openings. Two inset quad loops form each nail fold and plate, sharing
the surrounding toe's skin weights. Rebuild indexed morphs and vertex
data exported before the nail loops were added.
Use `--foot 1.05 1.1 0.8` to set relative forefoot length,
width (both 0.85–1.15) and arch gain (0–1.5). The corresponding C++
controls are `recipe.foot.length`, `width` and `arch`. The female preset
uses 0.94, 0.93 and 1.05 respectively. The male preset uses unit gains.
By default all five
toes share one toe joint per foot. Detailed mode adds ankle and tendon relief.
Forefoot length scales the toe pivot, skin weights and dorsal tendon
positions together. At 1750 mm stature the length adjustment begins
40 mm ahead of the ankle and the neutral toe pivot is 145 mm ahead.
The heel stays fixed. Changing body breadth changes stance and foot
width while heel-to-tip length follows stature and the foot control.

Use `--toes` or `recipe.toe_joints = true` for independent toe articulation.
Each existing toe joint remains the common parent. The left big toe has
`toe1_1.L` and `toe1_2.L`. Digits 2 through 5 each have three segments
numbered from the foot outwards. Right joints use `.R`. Rotate a proximal
joint around local negative X to lift that toe. The option adds 28 joints
after any finger joints and before the optional eyes, preserving the
rest mesh and the original 25 joint indices.

```sh
avatelier body --preset male --fingers --toes --eye-rig --glb articulated.glb
```

Use `--fingers` or `BodyRecipe::finger_joints = true` to append 30
finger joints after the original 25. The bind geometry is the same in
both modes. Each digit has three segments numbered from the palm
outwards, e.g. `index1.L`, `index2.L`, `index3.L`. The other prefixes
are `thumb`, `middle`, `ring` and `little`. The GLB contains skin
weights and inverse bind matrices. OBJ retains geometry only.

```sh
avatelier body --preset male --detailed --fingers --glb hands.glb
avatelier body --preset male --fingers --skeleton > hands.json
avatelier body --preset female --detailed --grip 1 0.5 --glb grip.glb
avatelier body --preset male --detailed --arm-raise 90 40 --grip 0.5 0 --glb raised.glb
```

`--arm-raise left right` sets the initial GLB arm elevation in degrees
from bind, independently from 0 to 150. In C++, pass `ArmRaise{90, 40}`
after the grip in `write_glb` or `write_jaw_glb`, or as the last argument
to `write_blink_glb`. The exporter uses `shoulder_pose` to rotate the
clavicle, move the shoulder socket with the scapula and twist the upper
arm. The bind mesh and joint indices stay unchanged. Reset both the
shoulder translation and the two rotations when returning to bind.
The exported pose uses the default shoulder solver without optional
rib contact fitting.

Use `--scapulae` or `BodyRecipe::scapula_joints` with `build_character`
to append `scapula.L` and `scapula.R` after the other joints. Each is
parented to `upper_chest` and pivots at the acromion. The bind mesh stays
unchanged. The posterior skin follows blade translation, rotation and tilt
in `pose_shoulders` and raised GLBs. When animating externally, drive the
blade nodes as well as the collar and arm. The optional joints appear in
`--skeleton` and the character rig, leaving the basic anatomy rig unchanged.

```sh
avatelier body --preset female --detailed --scapulae --arm-raise 90 40 --glb shoulder.glb
```

Add `--shoulder-slide` with a nonzero arm raise to export a
`shoulderSlide` morph at weight 1. It corrects posterior skin motion for
the selected pair of angles. Set its weight to 0 to compare pure skinning.
Regenerate the target when changing the arm angles. The exporter converts
the solver's posed offsets to bind space so skinning applies them once.
In C++, pass `ArmRaise{90, 40, true}` or use `shoulder_slide_target` from
`avatelier/slide.hpp` to generate the corrective independently.

For a reusable rig, choose `--slide-targets` instead of `--shoulder-slide`.
This adds 20 sparse morphs after any facial targets, alternating left and
right at 15, 20, 25, 30, 40, 50, 60, 90, 120 and 150 degrees. Each name
ends in its sample angle, for example `shoulderSlideLeft30`. At zero all
weights on that side are zero. Between samples blend the two nearest
weights linearly, treating the bind shape as the zero-degree sample.
At 35 degrees set the 30 and 40 degree targets to 0.5 each.

The initial weights follow `--arm-raise`. During animation update these
weights together with the shoulder joints. GLB stores no automatic driver.
In C++, export with `ArmRaise{90, 40, false, true}` and call
`ArmRaise{left, right}.slide_weights()` for the 20 weights in export order.
The importer must support sparse glTF accessors.

```sh
avatelier body --preset male --detailed --scapulae --slide-targets --arm-raise 90 40 --glb rig.glb
```

`--grip left right` enables finger joints and sets the initial GLB pose.
Each value ranges from 0 (bind pose) to 1 (curled fingers with thumb
opposition). In C++, pass `Grip{1., .5}` to `write_glb` or `write_jaw_glb`
as the third argument. The pose uses joint rotations and leaves the mesh
and inverse bind matrices unchanged. It does not solve contact with props.

The male and female recipes include editable facial shapes. Use
`--face-shape 0.5 -0.2 0.6 0.3` to set brow projection, cheek fullness,
jaw breadth and chin prominence. Each value ranges from -1 to 1.
Use `--nose-width 0.35 -0.2` to widen the bridge and narrow the alae
independently of forward projection. Both `bridge_width` and `alar_width`
range from -1 to 1, with zero selecting the shared template.
These fields live in `recipe.face.shape` and affect both the control
cage and the fitted character. Age and style also adjust the eye line,
midface and jaw even when the head count and height are fixed.

For detailed output, `--face 1.08 1.10 0.70 0.85` sets eye spacing
(0.90–1.10), eye width (0.85–1.15), nose projection (0.50–1.50) and
mouth width (0.80–1.20). Each neutral value is 1. This flag enables detailed mode.

`--eyelids 0 1` closes the character's left eye while keeping the right
eye open. Both openings range from 0 to 1. The generator shapes the lid
margins over a convex eye surface in the skin mesh. These are static
poses with shared topology. By default the eyes are part of the skin.
`--face-colors` (also `--eye-colors`) adds procedural brow, iris, pupil,
lash, nostril, lip and oral surface colors to the GLB
using the optional linear RGB `COLOR_0` attribute. Both flags enable
detailed mode. Their C++ equivalents are `recipe.face.left_open`,
`recipe.face.right_open` and `recipe.face.eye_colors`.

`--buzz-cut` or `recipe.face.buzz_cut = true` enables a close-cropped
hairline with tapered sideburns and a nape fade. This enables detailed
face colors and uses GLB vertex colors on the existing scalp. It adds
no strands, extra geometry or height. Leave it off to inspect the skull.

`--gaze yaw pitch` sets a shared direction in degrees. Positive yaw turns
toward the character's left (+X), and positive pitch looks up (+Y).
Use `recipe.face.gaze_yaw` in [-30, 30] and `recipe.face.gaze_pitch` in
[-18, 18]. Both default to zero. The detailed surface follows the corneal
bulge and lid motion. Add `--face-colors` to see the rotated iris and pupil
in GLB. Closing a lid completely hides the iris and stops gaze deformation
on that side.

For independent eyeballs, add `--eye-rig` or set
`recipe.face.eye_joints = true`. This switches to a different detailed
topology with three closed quad surfaces. The skin continues around the
lid edges into the sockets. Each spherical eye is rigidly weighted to
`eye.L` or `eye.R` under the head. These follow the limb joints and precede
optional scapulae. GLB stores gaze as initial local rotations. Rotate
these nodes separately in a viewer or engine to redirect the eyes.

For binocular fixation, use `--focus 1050 --gaze 0 0 --face-colors` to
look at a point 1.05 m ahead of the midpoint between the eyes. The CLI
enables the eye rig automatically. In C++ set `face.eye_joints = true`
and `face.focus_mm` to the distance along the shared gaze direction.
Finite distances start at 150 mm. Zero preserves parallel gaze.
The GLB stores each eye's initial rotation independently. Moving the
character does not track a world-space target automatically.
Lid positions are generated at export time and do not follow later node
edits automatically. Use `--face-colors` to include iris and pupil colors.
Rigged GLBs use separate Skin and Cornea primitives sharing the same vertex
attributes and morph targets. Read both index accessors when importing.
The glossy eyeballs need scene lighting or an environment for reflections.
Quad OBJ contains only the unposed geometry. Regenerate morphs when changing
between the integrated and independent eye topologies.

Use `--blink-targets` to enable the eye rig and export two independent
GLB morphs, `eyeBlinkLeft` and `eyeBlinkRight`. Each runs from 0 (open)
to 1 (closed). Initial weights are one minus the effective opening of each
lid. Add `--jaw-target` to put `jawOpen` before the two blink targets.
The C++ equivalent is `write_blink_glb(recipe, stream, includeJaw, grip)`.
These sliders are independent of the eye bones and contain no animation
tracks. The application controls blink timing.

`--smile 0.6` sets the bilateral smile strength from 0 to 1 for a static
surface. The C++ parameter is `recipe.face.smile`. For a runtime slider,
`--smile-target` enables the blink targets and appends `mouthSmile`.
Its initial weight comes from the same smile parameter. Use
`write_blink_glb(recipe, stream, true, grip, true)` to export jaw, blink
and smile controls together. The smile raises and widens the corners of
the mouth, lifts the cheeks and raises the outer eye corners. The jaw
weight controls opening separately.

`--smile-squint 0.2` closes 20% of the remaining eye opening at full
smile. Set it to 0 to keep the original aperture or 1 for a closed-eye
smile. The C++ control is `recipe.face.smile_squint` in [0,1].
Static meshes and initial GLB weights use the same rule. When animating
the independent sliders, drive each blink weight with
`1 - lidOpening * (1 - smile_squint * smile)`, or use
`1 - recipe.face.lid_open(left)` with the current controls. The GLB
does not run this formula automatically when a slider changes.

`--brows left right` sets independent eyebrow lifts from 0 to 1. The C++
controls are `recipe.face.left_brow` and `recipe.face.right_brow`.
`--brow-targets` enables blink targets and adds `browUpLeft` and
`browUpRight` after any smile target. For all six sliders use
`write_blink_glb(recipe, stream, true, grip, true, true)`.

```sh
avatelier body --preset female --eyelids 0 1 --eye-colors --fingers --glb wink.glb
avatelier body --preset male --gaze 26 8 --face-colors --glb glance.glb
avatelier body --preset female --eye-rig --face-colors --fingers --gaze 15 5 --glb eyes.glb
avatelier body --preset female --blink-targets --jaw-target --face-colors --gaze 12 7 --glb expressions.glb
avatelier body --preset male --smile-target --jaw-target --face-colors --smile 0.6 --jaw 0.12 --glb smile.glb
avatelier body --preset female --brow-targets --smile-target --jaw-target --face-colors --brows 0.1 0.6 --glb brows.glb
```

Topology references include Blender Studio's
[realistic base mesh guidance](https://studio.blender.org/training/realistic-human-research/use-of-base-meshes/)
and [Rain retopology](https://studio.blender.org/training/stylized-character-workflow/5d52987f1afa2dafe69820c9/).
The generator constructs all vertices and faces procedurally.

For a front-view shoulder wireframe, see
[Surface Flow / Modeling for Animation, page 4](https://cgmascot.com/assets/doc/ModelingForAnimation.pdf#page=4).
Compare the cage around the neck, clavicle and deltoid before subdivision.
Trace where the chest loops turn into the upper arm, then inspect the armpit
with the arm lowered and raised. Check for pinching and loss of volume in
both presets at the same height and head count. A smooth rest pose alone
does not establish that these loops deform well.

Use the continuous surface for mesh export. The original fitting mannequin remains the default. Chest, waist and hip targets constrain the final skin even when regional controls change.

```sh
avatelier body --surface > skin.obj
avatelier body --muscle vastus_lateralis.L 1.2 --fat abdomen 8 --glb character.glb
```

See [display skeleton sources and licensing](docs/design/studies/display-bones.md) for BodyParts3D 4.0, OpenEar and Mint. Use `--layer bones` for detailed meshes and `--layer collision` for the original contact geometry.
See [whole-body motion](docs/design/motion.md) for the avatelier_motion pose exporter, contact pairs, IK targets and muscle motors.
For [native Kimodo inference](docs/design/motion.md#kimodo-原生-c-推理), configure the EVEngine tree described there and build the `avatelier_kimodo` target. Launch `build/km-engine/Release/avatelier_kimodo.exe`. The C++ session shares EVEngine's Vulkan queue, keeps both models in device memory and exports 30 Hz SOMA motion and MotionRig channels.

### Gravity tissue MCP

Use [avatelier_simulate_gravity](docs/design/gravity-tissue.md) to control the live chest and glute tetrahedral simulation in the running Studio viewport. The local stdio tool reads back the displayed mesh displacement and block statistics.

### Kimodo motion MCP

Use [avatelier_kimodo_generate](docs/design/kimodo-mcp.md) in the Avatelier MCP server to generate SOMA NPZ and MotionRig CSV files. The native Vulkan worker keeps weights resident across calls. Standalone clients can also launch `avatelier_kimodo --mcp`.
