# P10.19 · Axillary cavity, fold attachments and tissue feedback

## Data attribution

BodyParts3D, © The Database Center for Life Science licensed under CC Attribution 4.0 International. [Source and terms](https://dbarchive.biosciencedbc.jp/data/bodyparts3d/LATEST/README_e.html) · [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The 11 normalized profiles in data/body/arm_atlas.bin are derived sections of the atlas. The biceps and triceps priors are adapted from [Yamauchi et al. (2015), Fig. 1a](https://pmc.ncbi.nlm.nih.gov/articles/PMC4529424/#Fig1), CC BY 4.0. See shoulder-template.md for identifier order, geometry processing and the limitations of the source data. The comparison images use the earlier synthetic MakeHuman targets.

## Implementation

The front lip follows the costal pectoral edge. The back lip blends thoracic latissimus with teres major. Both lips share a recessed compliant roof, with separate material thickness and curvature along the rim. An inferior exclusion volume in the humeral frame preserves an open cavity during elevation before exterior flood filling. A smooth, lift-dependent adjustment of the overlying skin and fat contributes to the silhouette. An additional 21 by 7 sheet joins the clavicular pectoral margin to the deltoid. Surface-net vertices near this junction are relaxed on their common mesh.

Sparse normal springs connect exposed arm muscle vertices, sliding fascia, the adipose surface and skin. Six bidirectional iterations use the regional fat columns to set the target spacing. The fold and bridge also exchange impulses with the outer two layers. Local volume checks restrict the reverse displacement of individual muscle nodes. Fat mass transport remains a separate conservative step. The chest attachment anchors remain driven. No calibrated pressure or fully implicit whole-torso material solve is claimed.

The skin is a connected surface extracted independently per pose. If the connected triangulated exterior does not satisfy 2V = F + 4, resample at nearby grid spacings. This count is only a necessary test for a closed genus-zero manifold. A change of lattice can alter vertex correspondence, so use the underlying muscles for return displacement. The 32 saved comparison meshes are checked for undirected edge incidence at rest and the three motion peaks. This does not guarantee constant vertex indices through the motion, or exclude self-intersections. The junction metric averages the per-pose 95th percentile of normal change across edges in a fixed window relative to the humeral origin. It measures local mesh roughness. The axillary metric is a vertical silhouette discrepancy including registration error.

## Comparisons

The 372 frames per version share the P10.18 independent pose seeds. A freshly generated Standard lift 90 degree binary was byte-identical to the cached seed. The comparative views use identical camera transforms. Each five-column stack shows synthetic target, muscles, fascia, fat and skin. The lip colors are yellow and violet, the roof is blue-green, and the new bridge is coral. Primary and return frame vertices are paired only for the material muscle lattice.

The spacing table uses minimum unsigned sampled distance at matching nominal shaft stations. Head IDs 5 and 0 are lateral triceps and long biceps. Directed contact counts above 0.1 mm are independent of this metric. Neither one estimates contact volume.
