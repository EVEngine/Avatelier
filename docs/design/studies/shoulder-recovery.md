# P10.24 Dynamic shoulder skin

Use scan24 with scan23 as control. Both use the last accepted state without displacement replay. Each 5 degree step is 1/30 s. Predicted tangential velocity retains 8 percent of the previous relative slip velocity in the local carrier frame. A two-threshold stick/slip impulse follows local fat motion. Yielding connective restraints migrate through updates to their tangent rest offset. Twenty projected area sweeps distribute stress to the triangle corners after span relaxation. Contact correction may violate area targets. These parameters are tuned for this fixed step only.

The moving regional adipose columns provide a locally averaged carrier displacement. The triangle distance field of the fat surface supplies normal contact with a 1.2 scaled mm clearance target. Relative tangential motion encounters pressure-dependent regional drag and a compliant connective restraint with bounded shear memory. Friction and restraint are artistic parameters. The Wolf Rig character and shoulder paths share diffuse_interface for redistribution and tangential diffusion and spread_support for pressure propagation. The shoulder retains its own surface solver.

## Diagnostics

Four builds of the body, lift and reach through 90 degrees, rotation through 45 degrees, five degree spacing in both directions. Count the turn once. Compare 180 matching pose pairs and 64 MakeHuman silhouette samples. Render the solved geometry offline with Canvas. The checker uses neutral material xyz at 16 mm spacing. Slip integrates tangential travel relative to the local carrier, including the return. Tensile strain is the largest principal stretch minus one relative to neutral. The two color scales saturate at 60 mm and 60 percent. Return error is a separate Euclidean measurement at matching angles. Sharp dihedrals can persist without normal reversals. A sampled clearance test cannot certify absence of all penetrations.
## Local stretch

Each triangle constrains three vertex-to-opposite-segment spans in the current tangent plane using rest barycentric coordinates. The 1.14 ratio is a soft onset. Normal contact and contact guards can still increase final stretch. In chest-strain.csv the P10.23 neutral triangle centroids within [-83,10] x [-110,18] x [22,122] mm relative to the shoulder origin select a common material region. Check connectivity and hold triangle indices fixed through both scans. Weight by each version's own neutral area. The junction table instead selects edges by posed position and measures dihedral angles. The two populations differ.

## Data attribution

BodyParts3D, © The Database Center for Life Science licensed under CC Attribution 4.0 International. [Source and terms](https://dbarchive.biosciencedbc.jp/data/bodyparts3d/LATEST/README_e.html) · [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The 11 normalized profiles in data/body/arm_atlas.bin are derived sections of the atlas. The biceps and triceps priors are adapted from [Yamauchi et al. (2015), Fig. 1a](https://pmc.ncbi.nlm.nih.gov/articles/PMC4529424/#Fig1), CC BY 4.0. See shoulder-template.md for identifier order, geometry processing and the limitations of the source data. The comparison images use the earlier synthetic MakeHuman targets.



## Experimental recovery modes

All three stages continue the sliding skin state at 30 steps per second with no stored displacement playback. Run scan24a for a strain-stiffening membrane. The quadratic and quartic tension and area terms use bounded projected stiffness, with no claim of a calibrated continuum material. Run scan24b to add a delayed shear branch with a 0.22 s relaxation constant. The carrier-relative velocity retention drops from 31 to 8 percent. Run scan24 to also vary span onset from 1.06 across the fibres to 0.985 along them. This introduces up to 1.5 percent directional prestretch. The transverse chest and oblique sleeve axes are artist-defined in the neutral shell.

For scan23 and scan24, append repeat after reach for two uninterrupted cycles followed by 30 stationary steps. The optional recovery log records all 103 frames. Mesh outputs cover the first cycle only. Position RMS and peak use the first neutral skin as a measurement reference only. Mean speed uses actual completed world-space vertex increments. A small speed with a large residual indicates settling away from the starting shape. Hold time is simulated time.

Use the commands in shoulder-layers.md. The first two stages run four 37-frame reach sweeps and render the turnaround. The last stage renders all 372 frames. The reference comparison uses the same synthetic MakeHuman views and fixed tolerance as the control. All diagnostic images are offline mesh renders. The comparison tables use the same P10.23 neutral material selection across stages.

## Validation status

Experimental. The four-body mean chest extension P95 at 90 degrees of reach changed from 120.98 percent to 109.54, 112.93 and 110.83 percent in A, B and C. The mean absolute area errors were 23.13, 21.52, 22.05 and 20.73 percent respectively. The corresponding mean reach return distances were 5.28, 5.80, 5.55 and 5.77 mm. The whole-scan 180-pair mean increased from 4.41 to 4.72 mm. External rotation improved.

The original multi-view regression gate fails. The 64-view average changed from 10.208 to 10.235 mm. The oblique and rear lift views account for most of the increase. Do not replace scan23 by default. The report writes its diagnostic archive before checking the gate.
