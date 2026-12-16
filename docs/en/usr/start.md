# Generate a fitting mannequin {#user_en}

Use CMake 3.24+ and a C++20 compiler. From the repository root with Ninja and a POSIX shell run

```sh
cmake -S . -B build/core -G Ninja -DAVATELIER_WITH_EVENGINE=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/core
ctest --test-dir build/core --output-on-failure
./build/core/avatelier_mannequin 1750 420 960 800 980 > body.obj
./build/core/avatelier_fit_example 800
```

For Visual Studio omit -G Ninja, build with --config Release, run CTest with -C Release and look in build/core/Release. Use PowerShell 7.4+ or cmd for OBJ redirection.

| Argument in mm | Default | Range |
| --- | ---: | ---: |
| Height | 1750 | 1400–2100 |
| Shoulder span excluding arms | 420 | 320–540 |
| Chest | 960 | 700–1300 |
| Waist | 800 | 550–1250 |
| Hip | 980 | 750–1350 |

Supply all five arguments in order or omit all five. The default OBJ is 1.75 metres tall, Y up, +Z forward. Six closed shells overlap at the joints. There is no rig, UV layout or finger geometry. Independent input bounds do not guarantee plausible proportions.

The fit example measures a separate 600–1000 mm square ring. It does not read the OBJ.
Exit codes are 0 for a match, 1 for a missed target and 2 for invalid input.
For 1100 mm expect a measured 1000 mm and a residual of −100 mm.

## Arm controls

```sh
./build/core/avatelier_mannequin --left-arm 1.15 1.05 16 4 6 > left.obj
```

Place optional dimensions before --left-arm and --right-arm. Each takes upper and forearm scales (0.75–1.25), then muscle (0–20), elbow tendon (0–6) and fat (0–15) shape offsets in mm. Neutral scales are 1 and offsets are 0.

## Full body bind pose

```sh
./build/core/avatelier_mannequin --legs 1.10 1.05 > long-legs.obj
./build/core/avatelier_mannequin --legs 1.10 1.05 --skeleton > skeleton.json
```

The two leg ratios scale vertical thigh and shin spans on both sides (0.85–1.15). Torso length compensates to preserve ankle height, shoulder height and stature.
The skeleton option emits JSON for 25 joints instead of OBJ. Parent indices are zero based. The pelvis root has parent −1. Local translations and model-space world positions are in millimetres. Divide by 1000 to align with OBJ. Suffixes .L and .R denote character sides. Skin weights are not included.

## Internal geometry preview

```sh
./build/core/avatelier_mannequin --left-arm 1.15 1.05 16 4 6 --layer anatomy > anatomy.obj
```

Select bones (129 bone and cartilage proxies), muscles (76 proxies), tendons (8 tendon or ligament proxies) or anatomy (all three). Omit --layer for the fitting surface. Do not combine it with --skeleton. OBJ objects identify individual parts and groups identify tissue layers. Use identical parameters to overlay the separate metre-scale exports.

Each proxy is independently closed. Components may overlap. The detailed thorax, pelvic ring and shoulder girdle are independent of smooth torso envelopes used by the skin. Forearms and shins have paired bones. Ribs use variable cross sections and twist. The curved iliac wings have separate crests. Blade fitting uses posterior rib samples at rest only. For close-ups replace bones with thorax, pelvis or scapula (left shoulder) in the atlas command and omit the optional JSON argument. There is no tissue containment guarantee or medical validation.

## Continuous skinned character

Use --surface for a unified OBJ or --glb for a 25-joint skin with inverse bind matrices. Muscle multipliers (0.5–1.6) use the anatomy object names. Fat offsets (0–25 mm) redistribute volume while retaining target trunk girths.

```sh
avatelier_mannequin --surface > skin.obj
avatelier_mannequin --muscle vastus_lateralis.L 1.2 --fat abdomen 8 --glb character.glb
```

### Shoulder and chest bundles

Use pectoralis (clavicular, sternal, costal), trapezius (upper, middle, lower), latissimus (thoracic, iliac, costal), and deltoid (anterior, lateral, posterior). Legacy group keys set defaults. Individual bundle keys override them, e.g. `--muscle deltoid.L 1.3 --muscle deltoid_posterior.L 0.9`. OBJ uses bundle names. Endpoints are sampled on the bind skeleton. Posterior rib routing covers latissimus and lower trapezius only. Other overlaps remain possible.

Each side has one teres major and eight serratus anterior slips on ribs 1–8. For example, use `--muscle teres_major.L 1.2 --muscle serratus_anterior.L 1.1 --muscle serratus_anterior_rib6.L 0.9`. The rib-specific value overrides the group. The latissimus also follows posterior samples from both muscles in bind pose.

Pectoralis, latissimus and trapezius use closed sheets with matching boundary positions and independent thickness controls. The origin and insertion lines interpolate bone anchors. The posterior sheets route over sampled ribs and scapulae in bind pose. Skin sampling uses sheet area and thickness. Deltoid retains separate lofts. Dynamic tissue contact is not simulated.

### Surface definition

Use `avatelier_mannequin --definition 1 --glb character.glb` with --surface or --glb. The range is 0 to 1.5 with a default of 1. Zero disables extra relief while keeping the underlying tissue fields. Scapular, patellar and other landmarks guide local offsets. Fat attenuates these offsets before the final girth fit. This runs in bind pose only.

### Regional fat and anatomy inspection

Fat controls are artistic gains in mm (0–25). The default base is 5 at 1750 mm and scales with height. Set base to zero to disable it. Use abdomen, upper_abdomen, lower_abdomen, flanks, hips, back or chest. Add .L or .R to arm, thigh, calf, glute, inner_thigh and outer_thigh. The --fat-map OBJ comments store per-vertex offsets before clearance and girth fitting. The optional Node.js renderer examples/atlas.cjs uses `@napi-rs/canvas` and accepts an OBJ, muscles/bones/fat, an output prefix and a scale. Pass the generated muscle JSON as the last argument in bones mode to create an offline HTML inspector.
