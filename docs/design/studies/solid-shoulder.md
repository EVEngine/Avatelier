# Shoulder solids

Build the avatelier_shoulder_field target. Run the following from the executable directory.

```
avatelier_shoulder_field output all compare
```

The comparison solves the same left-shoulder poses with local constraints (baseline) and the experimental solid solver (solved). The C++ entry point is `solve_shoulder(rig, parts, side, motion, angle, true, true)`. The default remains the surface solver. Angles are independent static loads. Zero degrees is repeated for each motion.

Each pair of sheet triangles on opposite surfaces defines a prism. Lofted muscles have one movable internal node per ring, with triangular sectors swept between rings and tetrahedral end caps. The baseline places internal nodes at deformed ring means. VTK files use millimetres and cell type 10. OBJ files use metres. The comparison exporter marks inverted element centres in millimetres.

The axial direction follows matching material columns or ring samples. A smooth stiffness gradient over the three terminal intervals transfers axial load from the belly to locked attachment particles. This is an effective tendon region within the mesh. Material constants are numerical tuning values.

## Interpreting results

- tet_flips counts nonpositive signed volumes in consistently oriented connectivity. Independently evaluate det(B-A,C-A,D-A) on VTK points.
- tet_mae_pct averages absolute relative deviations from positive volume targets with a sliver floor of 3.5% of the band mean. Some template cells start folded.
- inversions and local_mae_pct retain the older overlapping opposite-vertex probes. These can disagree with the solid tests.
- tendon_peak_pct measures maximum positive extension of an edge incident to exactly one locked particle. It is sensitive to short edges and is not a calibrated biological strain.
- Inspect peak_edge_compression_pct and bone contacts alongside inversion counts. A small positive determinant alone does not guarantee usable shape or absence of self-intersections.

