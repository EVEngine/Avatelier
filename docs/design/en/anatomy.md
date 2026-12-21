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

## Continuous character and bind skeleton

The rig and fitting mesh share vertical mapping. Girth inputs cannot move joints. shoulder_frame preserves clavicle length and scapular shape. knee_path approximates extensor routing around a cylinder. The 150 and 120 degree limits are prototype domains. These dynamic landmarks do not animate the GLB.

build_character joins and subdivides a cage, applies tissue fields and fat pads, then fits trunk girths. measure_girths slices 0.01 mm above chest, lumbar and pelvis anchors and excludes arm segments by trunk weight. The bind-only solver targets errors below 0.1 mm or throws on nonconvergence. The 25-joint GLB uses identity rest rotations and up to four weights per vertex. Proxy overlap is allowed. Tissue contact and volume conservation are unsolved.
