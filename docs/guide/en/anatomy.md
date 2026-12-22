# Limb controls and anatomy {#layers_en}

## Arm controls

```sh
./build/core/avatelier body --left-arm 1.15 1.05 16 4 6 > left.obj
```

Place optional dimensions before --left-arm and --right-arm. Each takes upper and forearm scales (0.75–1.25), then muscle (0–20), elbow tendon (0–6) and fat (0–15) shape offsets in mm. Neutral scales are 1 and offsets are 0.

## Full body bind pose

```sh
./build/core/avatelier body --legs 1.10 1.05 > long-legs.obj
./build/core/avatelier body --legs 1.10 1.05 --skeleton > skeleton.json
```

The two leg ratios scale vertical thigh and shin spans on both sides (0.85–1.15). Torso length compensates to preserve ankle height, shoulder height and stature.
The skeleton option emits JSON for 25 joints instead of OBJ. Parent indices are zero based. The pelvis root has parent −1. Local translations and model-space world positions are in millimetres. Divide by 1000 to align with OBJ. Suffixes .L and .R denote character sides. Skin weights are not included.

## Internal geometry preview

```sh
./build/core/avatelier body --left-arm 1.15 1.05 16 4 6 --layer anatomy > anatomy.obj
```

Select bones (228 display parts), collision (260 contact parts), muscles (244 proxies), tendons (80 tendon or ligament proxies) or anatomy (all three). Omit --layer for the fitting surface. Do not combine it with --skeleton. OBJ objects identify individual parts and groups identify tissue layers. Use identical parameters to overlay the separate metre-scale exports.

Each proxy is independently closed. Components may overlap. The detailed thorax, pelvic ring and shoulder girdle are independent of smooth torso envelopes used by the skin. Forearms and shins have paired bones. Ribs use variable cross sections and twist. The curved iliac wings have separate crests. Blade fitting uses posterior rib samples at rest only. For close-ups replace bones with thorax, pelvis or scapula (left shoulder) in the atlas command and omit the optional JSON argument. There is no tissue containment guarantee or medical validation.

## Continuous skinned character

Use --surface for a unified OBJ or --glb for a 25-joint skin with inverse bind matrices. Muscle multipliers (0.5–1.6) use the anatomy object names. Fat offsets (0–25 mm) redistribute volume while retaining target trunk girths.

```sh
avatelier body --surface > skin.obj
avatelier body --muscle vastus_lateralis.L 1.2 --fat abdomen 8 --glb character.glb
```

### Shoulder and chest bundles

Use pectoralis (clavicular, sternal, costal), trapezius (upper, middle, lower), latissimus (thoracic, iliac, costal), and deltoid (anterior, lateral, posterior). Legacy group keys set defaults. Individual bundle keys override them, e.g. `--muscle deltoid.L 1.3 --muscle deltoid_posterior.L 0.9`. OBJ uses bundle names. Endpoints are sampled on the bind skeleton. Posterior rib routing covers latissimus and lower trapezius only. Other overlaps remain possible.

Each side has one teres major and eight serratus anterior slips on ribs 1–8. For example, use `--muscle teres_major.L 1.2 --muscle serratus_anterior.L 1.1 --muscle serratus_anterior_rib6.L 0.9`. The rib-specific value overrides the group. The latissimus also follows posterior samples from both muscles in bind pose.

Pectoralis, latissimus and trapezius use closed sheets with matching boundary positions and independent thickness controls. The origin and insertion lines interpolate bone anchors. The posterior sheets route over sampled ribs and scapulae in bind pose. Skin sampling uses sheet area and thickness. Deltoid retains separate lofts. Dynamic tissue contact is not simulated.

### Surface definition

Use `avatelier body --definition 1 --glb character.glb` with --surface or --glb. The range is 0 to 1.5 with a default of 1. Zero disables extra relief while keeping the underlying tissue fields. Scapular, patellar and other landmarks guide local offsets. Fat attenuates these offsets before the final girth fit. This runs in bind pose only.

### Regional fat and anatomy inspection

Fat controls are artistic gains in mm (0–25). The default base is 5 at 1750 mm and scales with height. Set base to zero to disable it. Use abdomen, upper_abdomen, lower_abdomen, flanks, hips, back or chest. Add .L or .R to arm, thigh, calf, glute, inner_thigh and outer_thigh. The --fat-map OBJ comments store per-vertex offsets before clearance and girth fitting. The optional Node.js renderer tests/scripts/atlas.cjs uses `\@napi-rs/canvas` and accepts an OBJ, muscles/bones/fat, an output prefix and a scale. Pass the generated muscle JSON as the last argument in bones mode to create an offline HTML inspector.

## Attribution and inspection

Review the [display skeleton](../../design/studies/display-bones.md), [femur](../../design/studies/femur.md), [lower limb](../../design/studies/leg-bones.md) and [skull](../../design/studies/skull.md) records before redistributing geometry. Preserve the BodyParts3D credits and the applicable CC BY-SA 2.1 Japan notice. Display geometry and collision proxies group parts differently. Neither count is an anatomical bone count.

With Node.js installed and avatelier on PATH, run these commands from the repository root. The atlas uses the character’s own left and right. The offline viewer can show separate parts. The fat map represents artistic displacement before clearance and girth fitting.

~~~sh
npm install --prefix build/atlas @napi-rs/canvas@1.2.1
export NODE_PATH="$PWD/build/atlas/node_modules"
avatelier body --layer anatomy > build/internal.obj
avatelier body --fat lower_abdomen 18 --fat-map > build/map.obj
node tests/scripts/atlas.cjs build/internal.obj muscles build/muscles 2
node tests/scripts/atlas.cjs build/internal.obj bones build/bones 2 build/muscles.json
node tests/scripts/atlas.cjs build/map.obj fat build/fat 2
node tests/scripts/atlas.cjs build/internal.obj thorax build/thorax 2
node tests/scripts/atlas.cjs build/internal.obj pelvis build/pelvis 2
node tests/scripts/atlas.cjs build/internal.obj scapula build/scapula 2
~~~
