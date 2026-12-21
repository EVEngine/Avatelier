# Rebuilt shoulder study

Run `avatelier_shoulder_field output all rebuild` in the Release binary directory. The baseline uses the current solid solver with original templates. The solved rows enable the last argument of `solve_shoulder(rig, parts, side, motion, degrees, true, true, true)`. This experimental path leaves ordinary calls unchanged.

The unloaded bind positions are evaluated before anchor seating, bone contacts or motion. They differ from the zero degree solution. Read the twist0 *.bind.vtk files for the former and twist0 *.vtk for the latter. Positions in VTK use mm. Surface OBJ positions use metres.

Signed determinant divided by cubed RMS edge length defines bind quality. The repair passes move free vertices, preserve attachment pins, then replace pairs of tetrahedra with three around a new diagonal when quality improves. Counts vary by body. Compare rates as well as counts. Edge shortening and local errors use each solver's own bind lengths and targets.

The separate transfer OBJ contains two indexed surface groups. They share their junction row and couple to host material samples through springs. Tendon spans the first two intervals from each end, aponeurosis spans the next two. Both are simplified membranes without independent collision thickness. The tendon_peak_pct column continues to measure attachment edges on the muscle mesh. It does not measure membrane strain.

The poses are independent static solves on one side. Red markers in the comparison images indicate inverted solid elements projected through the model. Positive element volumes do not exclude intersections between separate muscles.


## Mesh quality and skin transfer

After the connectivity pass, a limited-memory quasi-Newton step penalizes signed quality below 0.047. The gradient includes changes in edge scale, and the updated mesh is accepted only when its minimum quality improves. Pins stay fixed. During motion the solver alternates signed volume corrections with bone contact checks. The target margin decreases near convergence. Inspect both tet_flips for the actual mesh and inversions for overlapping surface probes.

Build the avatelier_shoulder_skin target and run the following from the source root with NumPy and Pillow installed.

```
python tests/scripts/shoulder_skin_preview.py build/core/Release/avatelier_shoulder_skin.exe build/skin.gif
```

Call transfer_shoulder from avatelier/slide.hpp once per side after pose_shoulders and before optional scapular_slide. Supply the same body, side and solver options at zero degrees and at the desired angle. Use the returned skin directly in place of the older shoulder_support output. The example isolates normal support without tangential sliding.

The inner surface follows changes in signed distance to the driven and solved muscle unions, with the neutral correction subtracted at corresponding bind vertices. A short spatial filter smooths the contact footprint. Fat thickness controls attenuation and diffusion across neighboring vertices. The outer surface follows the inner one exactly where fat thickness is zero. Thickness changes are bounded to 40 percent in either direction. Both displacement fields backtrack together if an outer triangle would reverse. The model approximates local tissue response without solving a volumetric fat mesh or enforcing global self-contact.

fat_inner uses metres. inner_mm and outer_mm are signed displacements along the input posed normals. The returned skin.fat_mm stores the updated separation. Always start a frame from the posed bind mesh to avoid accumulating corrections.

If a group still contains reversed elements, the rebuilt path retries from the same driven nodes with a different number of shape relaxation passes. It keeps the candidate with the fewest inverted solid cells, breaking ties by the number of reversed auxiliary probes. This adds work in difficult poses and does not guarantee continuity across frames. No connectivity changes occur during these retries.

The preview reports peaks over samples with at least 1 mm of initial fat. Its blue and orange colors saturate at 5 mm in either direction. The colored panel shows signed displacement along the posed normal before tangential sliding.
