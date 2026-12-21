# P10.23 Dynamic shoulder skin

Use scan23 with scan22 as control. Both use the last accepted state without displacement replay. Each 5 degree step is 1/30 s. Predicted tangential velocity retains 31 percent of the previous relative slip velocity in the local carrier frame. A two-threshold stick/slip impulse follows local fat motion. Yielding connective restraints migrate through updates to their tangent rest offset. Twenty projected area sweeps distribute stress to the triangle corners after span relaxation. Contact correction may violate area targets. These parameters are tuned for this fixed step only.

The moving regional adipose columns provide a locally averaged carrier displacement. The triangle distance field of the fat surface supplies normal contact with a 1.2 scaled mm clearance target. Relative tangential motion encounters pressure-dependent regional drag and a compliant connective restraint with bounded shear memory. Friction and restraint are artistic parameters. The Wolf Rig character and shoulder paths share diffuse_interface for redistribution and tangential diffusion and spread_support for pressure propagation. The shoulder retains its own surface solver.

## Diagnostics

Four builds of the body, lift and reach through 90 degrees, rotation through 45 degrees, five degree spacing in both directions. Count the turn once. Compare 180 matching pose pairs and 64 MakeHuman silhouette samples. Render the solved geometry offline with Canvas. The checker uses neutral material xyz at 16 mm spacing. Slip integrates tangential travel relative to the local carrier, including the return. Tensile strain is the largest principal stretch minus one relative to neutral. The two color scales saturate at 60 mm and 60 percent. Return error is a separate Euclidean measurement at matching angles. Sharp dihedrals can persist without normal reversals. A sampled clearance test cannot certify absence of all penetrations.
## Local stretch

Each triangle constrains three vertex-to-opposite-segment spans in the current tangent plane using rest barycentric coordinates. The 1.14 ratio is a soft onset. Normal contact and contact guards can still increase final stretch. In chest-strain.csv the P10.22 neutral triangle centroids within [-83,10] x [-110,18] x [22,122] mm relative to the shoulder origin select a common material region. Check connectivity and hold triangle indices fixed through both scans. Weight by each version's own neutral area. The junction table instead selects edges by posed position and measures dihedral angles. The two populations differ.

## Data attribution

BodyParts3D, © The Database Center for Life Science licensed under CC Attribution 4.0 International. [Source and terms](https://dbarchive.biosciencedbc.jp/data/bodyparts3d/LATEST/README_e.html) · [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The 11 normalized profiles in data/body/arm_atlas.bin are derived sections of the atlas. The biceps and triceps priors are adapted from [Yamauchi et al. (2015), Fig. 1a](https://pmc.ncbi.nlm.nih.gov/articles/PMC4529424/#Fig1), CC BY 4.0. See shoulder-template.md for identifier order, geometry processing and the limitations of the source data. The comparison images use the earlier synthetic MakeHuman targets.


## Regression status

Experimental scan mode. Retain scan22 for the baseline. Over 372 frames the 180 matching-pose mean skin RMS increased from 3.114 to 4.405 mm. The 64-view silhouette mean increased from 10.180 to 10.208 mm. The per-view mean gate failed on front, oblique and rear views. This is a failed visual regression even when native tests pass. The report intentionally writes its archive before enforcing the gate.

At 90 degrees of reach, local P95 tensile strain dropped in all four bodies. The Athletic patch dropped from 150.58 to 135.14 percent and its area-weighted absolute area error dropped from 23.56 to 21.51 percent. The comparison uses the scan22 neutral selection for both runs. The previous scan21 selection differs slightly. Absolute area error averages abs(current area / neutral area - 1) with neutral area weights. See chest-strain.csv and paired-skin.csv for per-step results. The views are diagnostic Canvas rasterizations of actual solver meshes against synthetic MakeHuman references.
