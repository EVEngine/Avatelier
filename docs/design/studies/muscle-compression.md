# Shoulder muscle compression

The shoulder study has an opt-in solid mode. In C++, pass true for both
local and solid to solve_shoulder. The default stays on the existing
surface model. This experiment does not animate the exported skin.

## Reproduce the checks

From a configured Windows Release build, run

```powershell
cmake --build build/core --config Release --target avatelier_compression avatelier_shoulder_field
build/core/Release/avatelier_compression.exe
python tests/scripts/compression_preview.py build/core/Release/avatelier_compression.exe build/muscle-bulge.gif
build/core/Release/avatelier_shoulder_field.exe build/shoulder-comparison all compare
```

The preview needs NumPy and Pillow. The two C++ programs have no Python
dependency. Use Standard solid-peak in place of all compare for a quick
check of the three endpoint poses.

## What the preview measures

The isolated experiment takes the lateral deltoid from anatomy_geometry.
It moves the centers of consecutive sections toward one another along
the original curved centerline, with the strongest shortening near the
middle. Both meshes use exactly the same attachment positions. The control
retains the original section sizes. The second mesh iterates the transverse
area constraint alone. Volume comes from the signed volume of the closed
mesh. Mid-section is the area of the central polygon relative to rest.

The shoulder run uses a weaker version of the same constraint alongside
contact, attachment, edge and volume constraints. The isolated preview
shows the effect of that individual term. It cannot predict the exact
thickness under a specific shoulder pose.

## Interpretation

For each material section the target area scales inversely with the average
length stretch of the two neighboring intervals. Limit that scale to
0.75 through 1.55 and reduce the update near the ends. The correction
moves vertices in their local section plane and leaves pinned points fixed.

The final L-BFGS pass fits a positive signed-volume margin and limits
edge collapse, tendon stretch and bone penetration. Contact planes are
refreshed between batches. A final signed-distance check catches changes
of closest bone. These are soft penalties with a finite iteration budget.
Always check residuals.

In compare mode each baseline row evaluates a surface solve with interior
nodes reconstructed from its sections. The solved row evaluates the solid
model at the same pose. Each motion includes its own zero pose. Compare
tet_flips and tet_mae_pct on the same tetrahedral connectivity. The
inversions and local_mae_pct columns instead use overlapping surface probes.
Both can expose folds. They measure different sets of cells and can disagree.
The input mesh can already have folded elements at rest. The benchmark
reports model consistency, not validation against measured human tissue.
