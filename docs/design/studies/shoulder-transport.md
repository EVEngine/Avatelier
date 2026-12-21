# P10.25 Symmetric material transport

The moving regional adipose columns provide a locally averaged carrier displacement. The triangle distance field of the fat surface supplies normal contact with a 1.2 scaled mm clearance target. Relative tangential motion encounters pressure-dependent regional drag and a compliant connective restraint with bounded shear memory. Friction and restraint are artistic parameters. The Wolf Rig character and shoulder paths share diffuse_interface for redistribution and tangential diffusion and spread_support for pressure propagation. The shoulder retains its own surface solver.

## Diagnostics

Four builds of the body, lift and reach through 90 degrees, rotation through 45 degrees, five degree spacing in both directions. Count the turn once. Compare 180 matching pose pairs and 64 MakeHuman silhouette samples. Render the solved geometry offline with Canvas. The checker uses neutral material xyz at 16 mm spacing. Slip integrates tangential travel relative to the local carrier, including the return. Tensile strain is the largest principal stretch minus one relative to neutral. The two color scales saturate at 60 mm and 60 percent. Return error is a separate Euclidean measurement at matching angles. Sharp dihedrals can persist without normal reversals. A sampled clearance test cannot certify absence of all penetrations.
## Local stretch

Each triangle constrains three vertex-to-opposite-segment spans in the current tangent plane using rest barycentric coordinates. The 1.14 ratio is a soft onset. Normal contact and contact guards can still increase final stretch. In chest-strain.csv the P10.24 neutral triangle centroids within [-83,10] x [-110,18] x [22,122] mm relative to the shoulder origin select a common material region. Check connectivity and hold triangle indices fixed through both scans. Weight by each version's own neutral area. The junction table instead selects edges by posed position and measures dihedral angles. The two populations differ.

## Data attribution

BodyParts3D, © The Database Center for Life Science licensed under CC Attribution 4.0 International. [Source and terms](https://dbarchive.biosciencedbc.jp/data/bodyparts3d/LATEST/README_e.html) · [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The 11 normalized profiles in data/body/arm_atlas.bin are derived sections of the atlas. The biceps and triceps priors are adapted from [Yamauchi et al. (2015), Fig. 1a](https://pmc.ncbi.nlm.nih.gov/articles/PMC4529424/#Fig1), CC BY 4.0. See shoulder-template.md for identifier order, geometry processing and the limitations of the source data. The comparison images use the earlier synthetic MakeHuman targets.




## P10.25 solver

Use scan25. The flow kernel is centred at the midpoint of each pair of adipose columns. Each vertex solves q = p + v((p+q)/2) for the raw material displacement. Negating the increment gives the inverse. The step subdivides up to 32 times if the numerical round trip misses 0.0001 mm. The inverse column logs the maximum round-trip error of this transport stage. It does not cover diffusion, hysteresis, collisions, area projection or relaxation. Those operations are dissipative.

At rest, the 25 by 17 fascial sheet supplies a continuous regional compliance map. Its central roof is more mobile than its lips. A bounded tangential restoring impulse works in neutral material space. A single envelope based on the largest displacement of the fat columns weakens this term as the bed moves away from neutral. Local motion can thus suppress recovery elsewhere. No skin-to-bone weights, phase-dependent offsets or pose history are used. The neutral rest shape is captured after initial contact.

The area update alternates a shell-wide area multiplier with strain-stiffening local projections. Both use projected gradients in tangent planes. This is a soft objective. Contact may change the final area. checkpoints.csv reports signed total area change and a separate absolute area error over the fixed chest patch.

## Endurance

Append endurance to the scan command. At 30 steps/s each trajectory traverses 10 uninterrupted cycles at 5 degrees per step and holds at zero for 150 further increments. Each reach and lift stream has 511 samples, including the initial state. External rotation has 331. All runs carry solver state through turns. Later cycles reuse only independent input solid nodes at each angle. Each body runs all three motions in scan25. The long scan24 control covers reach. Old and new comparison renders for the first cycle use the same reference cameras.

The full mesh exports in frames and weave are the first cycle. Later binary samples record every maximum angle, return to zero and end of the hold. Each recovery log contains full step-by-step distances to the first neutral pose and mean vertex speed. The archived hold images compare Euclidean distance to the initial skin at selected checkpoints. A low inverse error does not imply that the full skin converges to its original shape.
