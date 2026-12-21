# P10.22 Sliding shoulder membrane

Run scan22 with the paired procedure in shoulder-layers.md. scan21 retains reversible displacement replay as a control. scan22 fits the neutral shell once and advances from the last solved shell and shear state. Each pose supplies new tissue geometry. Return frames never retrieve earlier outbound corrections.

The moving regional adipose columns provide a locally averaged carrier displacement. The triangle distance field of the fat surface supplies normal contact with a 1.2 scaled mm clearance target. Relative tangential motion encounters pressure-dependent regional drag and a compliant connective restraint with bounded shear memory. Friction and restraint are artistic parameters. The Wolf Rig character and shoulder paths share diffuse_interface for redistribution and tangential diffusion and spread_support for pressure propagation. The shoulder retains its own surface solver.

## Diagnostics

Four builds of the body, lift and reach through 90 degrees, rotation through 45 degrees, five degree spacing in both directions. Count the turn once. Compare 180 matching pose pairs and 64 MakeHuman silhouette samples. Render the solved geometry offline with Canvas. The checker uses neutral material xyz at 16 mm spacing. Slip integrates tangential travel relative to the local carrier, including the return. Tensile strain is the largest principal stretch minus one relative to neutral. The two color scales saturate at 60 mm and 60 percent. Return error is a separate Euclidean measurement at matching angles. Sharp dihedrals can persist without normal reversals. A sampled clearance test cannot certify absence of all penetrations.
## Local stretch

Each triangle constrains three vertex-to-opposite-segment spans in the current tangent plane using rest barycentric coordinates. The 1.14 ratio is a soft onset. Normal contact and contact guards can still increase final stretch. In chest-strain.csv the P10.21 neutral triangle centroids within [-83,10] x [-110,18] x [22,122] mm relative to the shoulder origin select a common material region. Check connectivity and hold triangle indices fixed through both scans. Weight by each version's own neutral area. The junction table instead selects edges by posed position and measures dihedral angles. The two populations differ.

## Data attribution

BodyParts3D, © The Database Center for Life Science licensed under CC Attribution 4.0 International. [Source and terms](https://dbarchive.biosciencedbc.jp/data/bodyparts3d/LATEST/README_e.html) · [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The 11 normalized profiles in data/body/arm_atlas.bin are derived sections of the atlas. The biceps and triceps priors are adapted from [Yamauchi et al. (2015), Fig. 1a](https://pmc.ncbi.nlm.nih.gov/articles/PMC4529424/#Fig1), CC BY 4.0. See shoulder-template.md for identifier order, geometry processing and the limitations of the source data. The comparison images use the earlier synthetic MakeHuman targets.

