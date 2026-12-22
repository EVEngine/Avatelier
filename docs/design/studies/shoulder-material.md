# P10.20 · Material skin and thoracic registration

Use scan20 from zero degrees. The first connected surface net supplies indices and rest positions. Humeral rotation and translation use diffused material weights. A pose-dependent guide supplies bounded normal projection with quadratic B-spline displacement smoothing and four passes of weight-dependent surface tension per projection. The transport and correction lattice pitches are 17 and 16 scaled mm. The 19 mm scaled search radius deliberately avoids distant correspondences. Material connectivity alone cannot exclude folds, skin self-contact or large stretches.

The earlier MakeHuman default skeleton and four morphs supply a medial clavicle offset of (-165.57,30.48,4.57) mm relative to the left upperarm01 at 1750 mm. Preserve breadth and fit 32% of vertical and 4% of depth residuals with caps of 14 and 3 mm respectively. The two proxies have different anatomical definitions. The export warp decays from the medial clavicle with vertical and depth scales of 90 and 82 mm. It leaves skeletal kinematics unchanged. Reference cameras already align the shoulder. Registration residuals are fit diagnostics, not independent validation.

Each of nine staggered sweeps couples muscle, sliding sheet, fat and skin. Interface displacements diffuse between sweeps. Three contact sweeps cover short biceps against coracobrachialis, both biceps heads against brachialis, and medial against lateral triceps before the arm volume guard. Skin projection limits triangle collapse with eight local correction passes. This is a soft safeguard. Contact and volume constraints use material coordinates. The image panels use registered geometry. The reference is synthetic. Tissue layers have no matching internal ground truth.

P10.19 and P10.20 use identical independent solid seeds. A newly computed Standard lift 90 seed matched byte for byte. The material table pairs 180 outbound and return frames, excluding the single turnaround per sequence.
## Data attribution

BodyParts3D, © The Database Center for Life Science licensed under CC Attribution 4.0 International. [Source and terms](https://dbarchive.biosciencedbc.jp/data/bodyparts3d/LATEST/README_e.html) · [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The 11 normalized profiles in data/body/arm_atlas.bin are derived sections of the atlas. The biceps and triceps priors are adapted from [Yamauchi et al. (2015), Fig. 1a](https://pmc.ncbi.nlm.nih.gov/articles/PMC4529424/#Fig1), CC BY 4.0. See shoulder-template.md for identifier order, geometry processing and the limitations of the source data. The comparison images use the earlier synthetic MakeHuman targets.

## P10.20 validation snapshot

The scan uses 5 degree steps. Lift and reach cover 0 to 90 and back. Rotation covers 0 to 45 and back. This gives 372 frames, 180 matched pairs and 64 endpoint camera comparisons. For each build, all three motions share the same neutral connectivity. The scan checks the actual index array against the bind pose on each frame. The export also records a cross-sequence fingerprint and all skin coordinates.

The Athletic front elevation underarm error over 93 mutually visible columns fell from 56.94 to 13.27 mm. The contour fit is independent of the medial clavicle objective. The outer skin can still diverge from fat where no coupling column is present. Do not treat a silhouette improvement as proof of layer containment. The 64-view mean fell from 11.19 to 10.72 mm.

The peak external rotation vertex intrusion fell from 0.709 to 0.211 mm. Its location moved to Athletic return at 15 degrees. There are 228 directed samples above 0.1 mm during rotation, down from 593. Counts are not volumes.

The remaining high-risk motion is forward reach. Across all 16 skin samples the mean of the 95th percentile adjacent-face bend increased from 7.93 to 12.08 degrees. Athletic reach at 90 degrees reaches 31.82 degrees. Skin return RMS averages 2.44 mm but one Athletic reach vertex separates by 40.21 mm at 50 degrees. The skin-quality table flags 14 face-normal changes above 90 degrees between steps. This is an experimental opt-in solve. Prioritize tangential strain, reversible material transport and skin-fat containment before promotion.
