# Pelvis, tibia and fibula

BodyParts3D, © The Database Center for Life Science (DBCLS).
The mesh data in `data/body/leg_bones.bin` and adapted exported geometry retain
[Creative Commons Attribution-ShareAlike 2.1 Japan](https://creativecommons.org/licenses/by-sa/2.1/jp/).
Keep the attribution, changes and license links with shared assets.
The adaptations are independent of DBCLS.

| Source | Input name |
| --- | --- |
| [Pelvis](https://commons.wikimedia.org/wiki/File:BodyParts3D_Pelvis.stl) | [Pelvis.stl](https://upload.wikimedia.org/wikipedia/commons/4/42/BodyParts3D_Pelvis.stl) |
| [Tibia](https://commons.wikimedia.org/wiki/File:BodyParts3D_Tibia.stl) | [Tibia.stl](https://upload.wikimedia.org/wikipedia/commons/8/88/BodyParts3D_Tibia.stl) |
| [Fibula](https://commons.wikimedia.org/wiki/File:BodyParts3D_Fibula.stl) | [Fibula.stl](https://upload.wikimedia.org/wikipedia/commons/0/05/BodyParts3D_Fibula.stl) |

To regenerate, place the three files under the input names above in a single
directory. Run `python tools/body/leg_bones.py DIRECTORY` with NumPy. The script
checks their hashes, welds coincident vertices, separates shells and converts
them to the [femur](femur.md) frame at 0.01 mm resolution. The program reads
`data/body/leg_bones.bin` at runtime.

## Mesh fitting

The paired bone templates use the positive-X side and reverse winding for
the mirror. Each hip bone is one closed object, `hip_bone.L` or `hip_bone.R`.
It replaces the separate ilium, iliac crest, ischium, pubis, inferior ramus
and acetabulum proxy objects. The sacrum is a separate imported shell.
The coccyx and patella remain procedural.

The innominates follow the hip centres with a continuous midline warp and
a separate superior wing displacement for pelvic flare. The sacrum is
narrowed laterally. The fitted socket has a radial clearance adjustment
and a local relief on its anterosuperior rim. The shoulder study retains
a separate coarse fascial support along the crest, excluded from OBJ.
The shin pair shares a length warp between 64 and 274 template mm below
the knee. The fibula also has a fixed lateral and posterior offset.
The articular ends do not stretch when only the length controls change.

## Checking a pose

```cpp
avatelier::BodyRecipe r;
r.legs.thigh_scale = 1.15;
r.legs.shin_scale = 0.85;
auto leg = avatelier::leg_joint_geometry(r, avatelier::Side::left, 90., 110.);
```

Angles are sagittal hip and knee flexion in degrees, each from 0 to 120.
The five meshes are in metres. The tibia and fibula rotate about a shared
condylar axis with a small flexion-dependent translation. Patellar travel
uses half the knee angle with an adjusted radius. This isolated bone study
does not drive the full skinned character or simulate cartilage and ligaments.

Build `leg_fit_tests` and run `leg_fit_tests --csv` for a reproducible
triangle-surface report. The test crosses 0.85, 1 and 1.15 thigh and shin
scales on a default body. Both sides are sampled at equal hip and knee
angles from 0 through 120 in 5 degree steps. Use `leg_fit_tests --fine --csv`
for one-degree steps (13,239 surface comparisons including the bind checks). The hip pair depends on hip
angle alone. Common hip rotation is rigid for the knee pairs.
A bounding volume hierarchy prunes triangle pairs. The narrow phase checks
segment piercing, vertex to face and edge to edge distances in millimetres.
The gap is unsigned. Limits in the test guard against intersections and
gross separation in this template. They are not clinical measurements.
Skin comparisons cover the standing bind only. Neither the continuous sweep
between samples nor arbitrary rotations or muscle collisions are certified.
