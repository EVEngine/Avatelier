# Original anatomy and garment roadmap {#anatomy_en}

## Implemented

The original mannequin scales 32-point sections using their measured polygon perimeter. Body variants share vertex order and landmark loops within the same topology version. Measure a closed path. The one-channel fitter assumes monotonic response and reports measured minus requested length.

## Planned

1. Drive local frames and anatomical landmarks from a proportional skeleton.
2. Sweep muscle and tendon profiles along attachment paths and blend regional fat thickness.
3. Fit continuous topology, check joint deformation, flipped faces and self-intersections, and migrate landmarks explicitly across topology versions.
4. Ship optional reproductive anatomy in the same repository. Default to hidden with a smooth replacement surface. Exclude detailed geometry from exports when disabled and keep garment collision simplified. This switch is not implemented yet.
5. Draft a waistband from actual measurements. An 800 mm waist plus 20 mm ease yields an 820 mm finished band. Add seam allowances separately.

The prototype is for game authoring and measurement tests. It has no medical validation.

## Arm prototype

BodyRecipe stores independent ArmControls per side. evaluate_body rebuilds from neutral and returns an owned BodySnapshot containing mesh positions in metres, landmarks and circumferences in mm. Left is local +X. The shoulder stays fixed, the elbow moves with the upper arm, and the wrist inherits that motion before forearm scaling. Attachment points follow the segments. Radial offsets approximate muscle belly, elbow tendon and fat. There is no animation skeleton or separate tissue mesh.

fit_upper_arm locks all other inputs. On a match multiply the returned weight by 20 to set muscle_mm, then evaluate again before drafting sleeves.

## Full body bind skeleton v1

A 25-node rest hierarchy now spans the entire proxy. Piecewise vertical remapping at ankle, knee, hip and shoulder precedes landmark extraction from the leg and torso loops. Arm chains drive their own sections. Skeleton::attachment supports segment fractions with transverse and depth offsets. Bind rotations are identity. The compile-checked EVEngine adapter populates AnimSkeleton in parent-first order and converts mm to metres. Continuous joints, inverse binds, weights and motion tests remain future work.
