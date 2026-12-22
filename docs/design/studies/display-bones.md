# Display skeleton and contact geometry

Use `avatelier body --layer bones` for the 228 display objects, or
`--layer anatomy` to include the same muscles and tendons. Use `--layer collision`
for the 260 original bone and cartilage objects. All exports are Y-up in metres.
Counts include cartilage and tooth groups. The scapular processes, humeral ends
and vertebral processes are part of their parent display meshes.

In C++, use `display_anatomy_geometry(recipe)` for neutral display only.
Solvers and attachments still use `anatomy_geometry(recipe)`. The skull,
pelvis and long leg bones retain their previous meshes in both layers.
The knee flexion study uses the contact patella. Match parts by name, never by
array index. The display layer has no separate collision response.

The generator welds and reorients source triangles, stores 16-bit coordinates
and fits long bones along their axes. Runtime fitting mirrors paired bones,
fits proxy landmarks and bounds, maps spinal regions and applies body proportions.
Middle-ear placement and the hindfoot fit are approximate. A closed component
can still overlap another bone. This is an illustration model.

## Sources and redistribution

* [BodyParts3D 4.0](https://dbarchive.biosciencedbc.jp/data/bodyparts3d/LATEST/README_e.html)
  supplies 99 templates. BodyParts3D, © The Database Center for Life Science
  licensed under [CC Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/).
* [OpenEar ZETA v2](https://doi.org/10.5281/zenodo.1473724), 2019,
  Daniel Manuel Sieber, Peter Erfurt, Samuel John, Gabriel Ribeiro dos Santos,
  Daniel Schurzig, Mads Sølvsten Sørensen and Thomas Lenarz,
  [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
  The malleus, incus and stapes are translated as one group and mirrored.
* [Mint coccyx](https://mint.gg/free-3d-models/human-coccyx-tailbone),
  [CC0](https://creativecommons.org/publicdomain/zero/1.0/), generated model
  fitted to the tailbone proxy. It is not a scan.
* Preserve the separate CC BY-SA 2.1 Japan notices for the [skull](skull.md),
  [femur](femur.md) and [pelvis and shin](leg-bones.md) in both exports.

## Regeneration

The program reads `data/body/display_bones.bin` at runtime, so replacing that
file does not require a rebuild. To regenerate it from the repository root
with Python and NumPy, place these files in data/body/sources/:

~~~powershell
$base = "https://dbarchive.biosciencedbc.jp/data/bodyparts3d/LATEST"
curl.exe -fSL "$base/partof_BP3D_4.0_obj_99.zip" -o data/body/sources/bp.zip
curl.exe -fSL "$base/partof_element_parts.txt" -o data/body/sources/bp-elements.txt
curl.exe -fSL "https://mint.gg/free-3d-models/download/human-coccyx-tailbone.glb" -o data/body/sources/coccyx.glb
curl.exe -fSL --max-filesize 150000 -r 3798261396-3798355043 "https://zenodo.org/records/1473724/files/ZETA.zip?download=1" -o data/body/sources/ear-bones.bin
python tools/body/display_bones.py data/body/sources
~~~

The byte range contains three local ZIP entries from the pinned ZETA archive.
Check the input hashes in the generator before using a different archive.
