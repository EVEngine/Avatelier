# Regional shoulder layers

Run `avatelier_shoulder_field out all layers` in the Release binary directory. Each row pair compares a fresh P9 predictor and the P10 result on the same pose. `solve_layers` accepts the same dimensions used to construct the skeleton. This opt-in upper-body study leaves full-character generation unchanged.

The second contact solve adds normal separation and tangential drag limited by normal pressure. It is accepted only if the sum of directed intergroup penetration depths decreases, tetrahedron inversions do not increase and the compression and attachment limits pass. Other poses retain the predictor's muscle solution.

The 25 by 17 membrane grid uses fixed long margins, rest-length springs in four directions, bending relaxation and thickness-dependent muscle contact. Thickness varies across the folds and along the arm. The thickness CSV is in mm, indexed from zero. The membrane is a midsurface with effective thickness, not a volumetric continuum.

The fat outer surface and outer skin are two levels of a filtered 4 mm occupancy field. Muscle-specific padding varies by waist-to-height ratio, chest location and fascial thickness. Additional support volumes continue the truncated torso, neck, clavicular bed and upper arm. They are geometric approximations. The layer surfaces are in metres. They are separately remeshed for each static pose and do not provide stable animation vertex IDs. Enclosed volumes include the underlying structures and are not adipose volume measurements.

The package includes surface exports for neutral, 90 degree lift, 45 and 90 degree reach, and 15, 30 and 45 degree rotation. The CSV includes intermediate poses. Independent edge and connectivity checks cover the exported surfaces only. They do not certify continuous collision freedom or rule out self-intersection.


## P10.6 shoulder calibration studies

Run the Release avatelier_shoulder_field executable with a separate output directory per body and stage, for example:

```
avatelier_shoulder_field.exe r3b/Standard Standard study3
```

Body names are Petite, Standard, Athletic and Full. study1 changes shoulder slope and thoracic depth before binding. study2 reshapes the pectoral and latissimus sheets and deltoid loft. study3 relaxes medial displacement of the latissimus, adds an elevation-dependent clavicular bed and varies padding at the axillary margin. Each study exports neutral twist, 90-degree lift and reach and 45-degree external rotation. The layers mode retains its default behavior.

The P10.6 matched MakeHuman benchmark uses four orthographic views per pose, center registration, stature matching, approximate chest perimeter and glenoid span matching. Across 64 views the symmetric silhouette distance fell from 16.22 to 12.35 mm. The frontal lift axillary margin still differs by 44.71 mm on average. The 16 solved cases showed zero inverted tetrahedra, but peak tendon proxy strain rose from 41.50% in study1 to 47.00% in study3 and summed sampled muscle penetration increased from 18120 to 20119 mm. Keep this experimental until internal contact quality improves. These are proxy silhouettes, not clinical measurements.

## P10.7 posterior fold and intermuscular contact

Use avatelier_shoulder_field.exe r4b/Standard Standard study4 for the opt-in coupled study. The four bodies and four poses match study3. Each study4 solve starts with the original wrap solution. Two cumulative corrections re-evaluate relative sliding and normal pressure with a bounded target displacement. During lift the latissimus belly rotates later than the humerus, with unchanged endpoint weights. The energy penalizes fixed-to-free edge extension above 28%. This is a soft target. Candidates must improve sampled overlap without worsening peak tendon stretch, inversion counts or the compression guard.

In frontal lift views the costal latissimus set the outer muscle silhouette at every sampled row (235 through 305, four bodies, 480 x 422 projection). Omitting latissimus from the study3 projection retracted the outer edge by 36.24 mm on average. This excludes tissue re-equilibration. The study4 mean skin offset fell from 44.71 to 26.98 mm against registered MakeHuman references.

For 16 solved cases the directed overlap sum fell from 20118.74 to 16425.19 mm, with 6198 to 5662 samples deeper than 0.1 mm. Peak attachment-edge strain fell from 47.00% to 34.69%. No solid inversions were detected. Trapezius compression increased from 27.18% to 28.11% and mean tetrahedral error from 8.80% to 8.95%. Residual overlap and posterior fullness remain. These end poses are not a motion sweep.

## P10.8 directed contact scans

Run the following from a writable analysis directory. Use separate folders per motion. The executable accepts optional integer angles after the motion to filter the five-degree grid. study5 exports the full layers at the study4 endpoints. scan7 is the study4 baseline, scan8 the complete layered solver and contact the muscle-only alternative. Leave the default pipeline unchanged.

```powershell
foreach ($body in "Petite","Standard","Athletic","Full") {
    foreach ($motion in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan108/scan7/$body-$motion" $body scan7 $motion
        avatelier_shoulder_field.exe "scan108/final/$body-$motion" $body scan8 $motion
    }
}
```

The archived intermediate scan8 folder is distinct from the native scan8 command. Diagnostic OBJ coordinates are in mm. Contact indices are zero-based within the source part. The raw scan columns are degrees, directed sample count, sum of depths in mm, peak attachment-edge strain, peak compression, peak trapezius compression, probe inversions, tet flips and mean tet error.

The matrix counts directed samples deeper than 0.1 mm. The material key is source part, local vertex and target part. For each pose distinguish persistent keys, neutral-only origins, returning bind contacts and keys unseen in both bind and neutral. The latter are called motion-only. The two horizontal cuts use y = 1290.3 and 1245.3 mm at 1750 mm stature. Thermal markers near each plane include +/- 6 mm at that scale. No time integration or contact volume is inferred.

The calibrated latissimus bed preserves fan endpoints and separates the posterior sheet from rib slips. A posterior bias shares opposite impulses. The solver grades tensile limits over three attachment intervals, retries high strain with a more compliant solve, and tests a bidirectional alternative maintaining deep contact longer. Candidate selection checks overlap, attachment strain, compression, inversion counts and tet error. This is an experimental endpoint study. For the P10.8 sweep the average nonzero-angle sum changed from 894.43 to 757.68 mm. The maximum single-pose sum and mean tet error increased. Check the pectoral-deltoid interface at high lift and latissimus-serratus at forward reach before making this the default.

## P10.9 deltopectoral study

Use scan9 for five-degree samples and study6 for the four full-layer exports. The corresponding baseline modes are scan8 and study5. Use separate directories per motion and body. Native diagnostic OBJ files and .axis endpoints are in millimetres. The experimental shoulder rail connects the outer clavicular rows to successive anterior deltoid rings without welding them. It limits cross-groove separation while permitting tangential motion. Deltoid elevation and the deep tendon footprint are adjusted in the humeral frame. Neither default whole-character topology nor the EVEngine dependency changes.

For example, run these commands from a new analysis directory with the executable on PATH.

```powershell
foreach ($b in "Petite","Standard","Athletic","Full") {
    foreach ($m in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan108/final/$b-$m" $b scan8 $m
        avatelier_shoulder_field.exe "scan109/merged/$b-$m" $b scan9 $m
    }
}
```

The optional baseline also runs scan8 and scan9 with arguments lift 90 for each body in scan109/probe/MODE/BODY-lift. The analysis output is outputs/P109Final.

The local frame starts at the proximal humerus and follows the actual shaft. Three cuts lie at 7.5%, 14% and 21.5% of its length. Projected lines locate the sections; the fill is computed from transverse mesh intersections. Signed-free ray parity pairs crossings per closed muscle component. A sorted endpoint sweep measures intersection of the two group unions, avoiding duplicate volume where heads overlap. Sample pitch is 1.5 mm and 0.75 mm for the high-lift cross-check. The result is an estimate, not an exact Boolean solid. Thin interpenetration can have small volume but large maximum depth. Angle samples are independent, with zero repeated for the three motion families.

### P10.10 · Elastic shoulder attachments

Use `study10` for endpoints or `scan10` for the 5 degree sweep. The example sets `elasticInsertion` across the anatomy parts and uses the layered, coupled solve. The ordinary character generator and study6/scan9 keep their existing behaviour.

The solver first selects the P10.9 contact state. It replays that state's solid nodes with the same bind topology, then rebuilds the transfer, fascia and surface layers. Each attachment edge uses three sliding guides projected against the posed humeral field on humeral muscle groups. This is a local polyline approximation, not a whole tendon geodesic. Fibre shortening preloads the spring and neighbouring free vertices share the reaction. Above 36% initial peak strain the solver also allows limited footprint motion (1.45 mm scaled by stature), checks tangential directions, and distributes load at the trapezius without routing it over the humerus. Driven positions remain the seated reference. Strain is always measured on the original anchor/free edge set, using straight lengths. These constants are engineering parameters for the study.

The envelope adjusts local padding for the anterior groove and varies cap padding with the forward component of the humerus. Both use the posed head as origin. A silhouette is insufficient to validate an internal groove depth. Keep the volume and local compression columns alongside strain when comparing outputs.

Each solve gets its own directory. For the optional comparison gallery, supply the earlier registered camera list `cases.json` (key, ignored source path, height in metres, shoulder centre in metres), registered MakeHuman PNGs under `outputs/P106/3b`, and the matching study6 endpoint OBJs under `scan109/surface/study6/BODY`. Compare the rendered masks in the same 480 by 422 crop using the mean of the two directed contour distances. Cut boundaries, the truncated upper arm and the synthetic target affect the absolute errors.



### P10.11 · Ordered shoulder sequences

Run `avatelier_shoulder_field scan111/faces/Petite-lift Petite scan11 lift`.
The command consumes one complete ordered sequence. Repeat with Petite, Standard, Athletic and Full for lift, reach and twist. Each starts from zero with no history. The 5 degree step is fixed for these diagnostics. Partial angle filtering applies to older scans only.

For embedding, make a layered P10.10 seed with elastic insertion enabled. Call `advance_shoulder` with that pose's seed and a pointer to the last accepted result. Reset history to null on a change of motion, side, topology or body. The predictor adds the change in driven position to the previous solved node. The pressure projection and local edge constraints then share load between the attachment ring and the tetrahedral belly. Incident-cell barriers reject steps that would reverse orientation. A larger target displacement increases the deltoid iteration budget. The transported deltoid target is clipped on approach to the pectoral sheet. Centroid contact impulses supplement vertex contacts. The solver is incremental and quasistatic. It has no physical time integrator.

The study reshapes the existing acromial blade and varies the crests and transverse widths of three existing deltoid heads. Surface extraction blends a flatter shoulder support into the clavicular slope. These are geometric models. The target silhouettes cannot establish internal anatomical accuracy.

Use the P10.10 output folder layout. Angles.csv compares the two sets at the same poses. Motion.csv contains the RMS and maximum norm of second differences of corresponding deltoid mesh vertices, in mm per sampled step squared. A rotating rigid limb also produces nonzero second differences. The report and archive go under outputs. The analysis assumes the baseline scan110/final directory contains the metrics, axis, skin and audit meshes.

### P10.12 · Shared deltoid surface and forward/return comparison

The opt-in `scan12` mode advances the P10.11 tetrahedral drivers, then fits a shared double-sided 21 by 25 lattice in the humeral frame. The first and last two deep rows form the two attachment patches. The shoulder anchors determine the axial and radial extent. The distal band follows the tuberosity. These are driven finite areas, not individually measured anatomical footprints. The angular widths and crest profiles are procedural. Curvature is constrained by bounded second differences across and along the material grid. Projection redistributes thickness to match approximately 95% of summed bind volume, calibrated against the neutral union of the four earlier study bodies.

`ShoulderStudy::deltoid_surface` is the connected external mesh. `cap_attachment` indexes its deep rows. Three closed partitions in `solved` share exactly coincident boundaries and opposite internal wall triangles for the per-head contact audit. Do not render the internal walls. The surface drives the drape and layer extraction. The underlying `rest`, `driven`, solid nodes and strain metrics retain the original driver topology. Do not pair their vertices by index with the three new output partitions. Pass true for the final argument of `advance_shoulder` throughout an ordered trajectory. Reset history before changing mode, anatomy, side or motion.

The baseline `scan11both` and `scan12` advance all samples, with one turnaround and no history reset. Each mode produces 372 poses. The endpoint is stored once. Each of 180 angle pairs excludes the turnaround. Example:

```powershell
foreach ($b in "Petite","Standard","Athletic","Full") {
    foreach ($m in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan112/old112/$b-$m" $b scan11both $m
        avatelier_shoulder_field.exe "scan112/final112/$b-$m" $b scan12 $m
    }
}
```

Audit angles are between neighbouring panel normals, excluding caps. Different sampling and material layouts limit direct comparison. Return distance is evaluated within each version using corresponding surface vertices. Corner Jacobian signs flag local reversal of the new shell but do not certify global non-intersection. Skin reference comparisons cover neutral and three outbound endpoints. No reference trajectory was assumed for intermediate or return frames.


## P10.13 路 Shared solid and soft tissue study

See the [illustrations and in vivo movement references](shoulder-references.md). Use scan13 or pass true for both shared_cap and unified throughout a trajectory. The original drive is retained as predictor_nodes for history. Strain and compression from the predictor do not measure strain in the new tetrahedra. The final deltoid occupies the tail from cap_node_start and cap_tet_start. It contains 1050 shell vertices in surface order, 480 cell centres and 5760 tetrahedra. Check positive signed volumes and boundary incidence with tissue_field_tests.

The 25 proximal samples follow the clavicle, acromion and scapular spine with bounded tangential history. The soft attachment decays over five rows. Fat exchange balances area times thickness before rasterization. The skin pass regularizes the envelope with directional tension and a flexion-dependent superior slope. Neither the voxel envelope nor the skin correction guarantees a fixed layer volume or clearance.

Each .gap row has minimum signed cell volume (mm鲁), maximum fascia slip (mm), redistributed material (mm鲁), signed balance (mm鲁), cap tetrahedron count and 21 sampled signed separations (mm). Each station takes the minimum chest field distance across the first five columns of both sheets. Positive values include normal separation near the attachments. Use the independent ray-based intersection audit too.

Reuse the P10.12 working directory, baseline scan112/final112 with audit and motion CSVs, cases.json and registered outputs/P106/3b renders.

```powershell
foreach ($b in "Petite","Standard","Athletic","Full") {
    foreach ($m in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan113/arc113/$b-$m" $b scan13 $m
    }
}
```

## P10.14 · Shoulder rhythm and the upper arm

Use scan14 or pass true for the unified and rhythm arguments of advance_shoulder. Keep the same mode for the whole path. The study CLI runs the independent contact solver on the outbound sequence and keeps its node positions only for the matching return angles within the same scan. Never reuse an external seed across changes of the bind anatomy. Topology counts alone cannot detect a changed bind fit.

The previous frame solver supplies gross arm movement. A smooth phase based on the requested arm angle rolls the support frame about the sternoclavicular to glenohumeral line and rotates the blade about the acromioclavicular to glenohumeral line. This preserves the shoulder centre and moves the fascia supports before cap assembly. The coefficients are procedural. The legacy predictor and its scapular clearance measurement precede this secondary rotation. They do not validate final scapula to rib contact.

ShoulderStudy::arm_heads holds seven closed 25 by 16 lofts. The two biceps heads, coracobrachialis, brachialis and three triceps heads use humeral coordinates, with scapular attachment transport for the long triceps and short biceps heads and coracobrachialis. Distal attachments approximate an elbow cut. These are surface muscles with a four-pass contact correction, without forearm tendon routing or independent finite elements. The axillary fascia interpolates between the two lips and the medial arm sling. The anterior deltoid uses a reduced wrap toward the pectoral tendon and a two-sheet signed-distance projection before tetrahedralization.

The multi-view experiment evaluates six pairs of near and far radial corrections on all 64 registered silhouettes. Average the four view means and add 0.6 times the mean positive regression against the corresponding P10.13 views. The study uses a shared pair in normalized mm. The calibration report fit.csv predates the final contact pass. To refit from the shipped envelopes, numerically invert the shipped radial map and write separate trial projections to outputs/P114-fit. A fitted parameter pair is not applied automatically. Review the results before changing the coefficients in shoulder_envelope.hpp. Synthetic reference silhouettes used in fitting are not held-out validation.

Reuse cases.json, the P10.13 scan113/arc113 directory with audit and motion CSVs, and the registered outputs/P106/3b references.

```powershell
foreach ($b in "Petite","Standard","Athletic","Full") {
    foreach ($m in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan114/final114/$b-$m" $b scan14 $m
    }
}
```

The endpoint arm CSVs count vertices deeper than 0.1 mm in another arm head. They do not assess bone penetration or deltoid contact. The 21 gap stations test the anterior margin only. Compare those with the independent P1014-audit.csv intersection volume and depth across the full pectoral and deltoid partitions. Taper measures maximum perpendicular radius per row of the outer deltoid from origin to insertion.

## P10.15 · Arm volumes, fat transport and view constraints

Use scan15 or enable unified, rhythm and volumetric in advance_shoulder. The seven arm lattices use 16 perimeter samples plus one centre for each of 25 rows. A consistent oriented prism split creates 1152 tetrahedra per muscle. Boundary caps are triangulated about a centre, while the visual loft uses a boundary fan. The separate arm_nodes_mm and arm_cells arrays do not change the existing deltoid indices. The first pose supplies reference volumes. Pressure projections alternate with contact and 224 elastic footprint links. The links do not resolve the forearm tendon paths. Minimum signed volume and inversion count are checked independently of the deltoid and legacy driver.

The fat solver transports conserved mass between two depth compartments per fan vertex. It uses lumped surface areas, positive flux limits and a persistent 21 by 25 by 3 grid with 960 hexahedra. Conservation refers to the material columns, not the rendered voxel volume. This is a shoulder patch, not a full-body adipose model.

The .solid rows store arm tet count, inverted count, minimum signed volume in cubic mm, current and reference total volume, peak tensile strain, fat cell count, total material, signed transport residual and tendon link count. At motion endpoints .volume.txt contains 2975 node coordinates in mm, 8064 zero-based four-index cells and 1575 fat points. A transverse cut uses perpendicular distance along the humeral shaft. The upper arm contact CSV counts sampled vertices inside another muscle by more than 0.1 mm.

The final radial and tangential corrections in arm_fit.hpp apply only to the fat and skin surfaces after extraction. Neutral to endpoint interpolation is smooth. The guard compares each motion/view mean across four bodies with the archived P10.14 result. Each single mean may regress by at most 1 mm and each view averaged over motions must not regress. These tolerances are engineering choices. Endpoint registration uses the same synthetic references in calibration and validation. The report retains the initial scan and the fitted metrics. The radial fit is a calibration of pre-fit skin exports only. Do not apply the fit twice. Four base profiles are selected, and the last superior correction is evaluated separately.

Use the previous workspace with cases.json, outputs/P106/3b and scan114/final114.

```powershell
foreach ($b in "Petite","Standard","Athletic","Full") {
    foreach ($m in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan115/final115/$b-$m" $b scan15 $m
    }
}
```

## P10.16 shoulder and upper arm

See [MRI register](shoulder-mri.md) and [industry comparison](shoulder-industry.md). scan16 adds four moving cuff solids, 11 irregular material profiles, paired penalty projections and intermuscular strips. The arm audit includes cuff versus arm and cuff versus cuff. The older thorax audit remains separate. Section harmonics are procedural. Each fat patch uses conserved columns. The cap remains separate from the coupled arm and chest patches. No physical pressure units or watertight union are implied.

Reuse the preceding workspace with scan115/final115, its audit and motion tables and reference cameras. A fresh scan15 already exports fitted skin. Archived baseline files with .fit.obj take priority.

```powershell
foreach ($b in "Petite","Standard","Athletic","Full") {
    foreach ($m in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan116/tuned116/$b-$m" $b scan16 $m
    }
}
```

The report archives diagnostics before checking the original per-view regression limits. This experiment fails the mean front and rear limits. Keep scan15 available. Compare penetration counts for the original seven heads separately from the added cuff pairs.

## P10.17 paired scans

See [active fibers, swept contact, source code and data attribution](shoulder-active.md).
Use one build for both runs. Do not reuse binary seeds after changes to anatomy or the solver. The only input to the motion continuation from each independent solve is its array of solid nodes. For parallel production those arrays may be computed per angle before replaying each complete sequence in order.

Reuse the P10.16 workspace cameras and reference panels.

```powershell
foreach ($b in "Petite","Standard","Athletic","Full") {
    foreach ($m in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan116/pair116/$b-$m" $b scan16 $m
        avatelier_shoulder_field.exe "scan117/pair117/$b-$m" $b scan17 $m
    }
}
```

The report writes a diagnostic archive before testing the per-view regression gate. Check the exit status separately. The contact CSV counts directed samples deeper than 0.1 mm, with no inference about overlap volume. A separate arm-return table compares all 4400 surface vertices per frame.

## P10.18 paired scans

See [atlas templates, swept contact, source code and data attribution](shoulder-template.md).
Use one build for both runs. Do not reuse binary seeds after changes to anatomy or the solver. The only input to the motion continuation from each independent solve is its array of solid nodes. For parallel production those arrays may be computed per angle before replaying each complete sequence in order.

Reuse the P10.16 workspace cameras and reference panels.

```powershell
foreach ($b in "Petite","Standard","Athletic","Full") {
    foreach ($m in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan117/matched117/$b-$m" $b scan17 $m
        avatelier_shoulder_field.exe "scan118/matched118/$b-$m" $b scan18 $m
    }
}
```

The report writes a diagnostic archive before testing the per-view regression gate. Check the exit status separately. The contact CSV counts directed samples deeper than 0.1 mm, with no inference about overlap volume. A separate arm-return table compares all 4400 surface vertices per frame.

## P10.19 paired scans

See [folds, tissue coupling, source code and data attribution](shoulder-link.md).
Use one build for both runs. Do not reuse binary seeds after changes to anatomy or the solver. The only input to the motion continuation from each independent solve is its array of solid nodes. For parallel production those arrays may be computed per angle before replaying each complete sequence in order.

Reuse the P10.16 workspace cameras and reference panels.

```powershell
foreach ($b in "Petite","Standard","Athletic","Full") {
    foreach ($m in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan118/linked118/$b-$m" $b scan18 $m
        avatelier_shoulder_field.exe "scan119/local119/$b-$m" $b scan19 $m
    }
}
```

The report writes a diagnostic archive before testing the per-view regression gate. Check the exit status separately. The contact CSV counts directed samples deeper than 0.1 mm, with no inference about overlap volume. A separate arm-return table compares all 4400 surface vertices per frame.

## P10.20 paired scans

See [folds, tissue coupling, source code and data attribution](shoulder-material.md).
Use one build for both runs. Do not reuse binary seeds after changes to anatomy or the solver. The only input to the motion continuation from each independent solve is its array of solid nodes. For parallel production those arrays may be computed per angle before replaying each complete sequence in order.

Reuse the P10.16 workspace cameras and reference panels.

```powershell
foreach ($b in "Petite","Standard","Athletic","Full") {
    foreach ($m in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan119/local119/$b-$m" $b scan19 $m
        avatelier_shoulder_field.exe "scan120/bend120/$b-$m" $b scan20 $m
    }
}
```

The report writes a diagnostic archive before testing the per-view regression gate. Check the exit status separately. The contact CSV counts directed samples deeper than 0.1 mm, with no inference about overlap volume. A separate arm-return table compares all 4400 surface vertices per frame.

## P10.21 paired scans

See [membrane transport, contact and attribution](shoulder-membrane.md).
Use one build for both runs. Do not reuse binary seeds after changes to anatomy or the solver. The only input to the motion continuation from each independent solve is its array of solid nodes. For parallel production those arrays may be computed per angle before replaying each complete sequence in order.

Reuse the P10.16 workspace cameras and reference panels.

```powershell
foreach ($b in "Petite","Standard","Athletic","Full") {
    foreach ($m in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan120/bend120/$b-$m" $b scan20 $m
        avatelier_shoulder_field.exe "scan121/turn121/$b-$m" $b scan21 $m
    }
}
```

The report writes a diagnostic archive before testing the per-view regression gate. Check the exit status separately. The contact CSV counts directed samples deeper than 0.1 mm, with no inference about overlap volume. A separate arm-return table compares all 4400 surface vertices per frame.

## P10.22 paired scans

See [membrane transport, contact and attribution](shoulder-sliding.md).
Use one build for both runs. Do not reuse binary seeds after changes to anatomy or the solver. The only input to the motion continuation from each independent solve is its array of solid nodes. For parallel production those arrays may be computed per angle before replaying each complete sequence in order.

Reuse the P10.16 workspace cameras and reference panels.

```powershell
foreach ($b in "Petite","Standard","Athletic","Full") {
    foreach ($m in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan121/turn121/$b-$m" $b scan21 $m
        avatelier_shoulder_field.exe "scan122/cap122/$b-$m" $b scan22 $m
    }
}
```

The report writes a diagnostic archive before testing the per-view regression gate. Check the exit status separately. The contact CSV counts directed samples deeper than 0.1 mm, with no inference about overlap volume. A separate arm-return table compares all 4400 surface vertices per frame.

## P10.23 paired scans

See [membrane transport, contact and attribution](shoulder-dynamics.md).
Use one build for both runs. Do not reuse binary seeds after changes to anatomy or the solver. The only input to the motion continuation from each independent solve is its array of solid nodes. For parallel production those arrays may be computed per angle before replaying each complete sequence in order.

Reuse the P10.16 workspace cameras and reference panels.

```powershell
foreach ($b in "Petite","Standard","Athletic","Full") {
    foreach ($m in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan122/cap122/$b-$m" $b scan22 $m
        avatelier_shoulder_field.exe "scan123/rel123/$b-$m" $b scan23 $m
    }
}
```

The report writes a diagnostic archive before testing the per-view regression gate. Check the exit status separately. The contact CSV counts directed samples deeper than 0.1 mm, with no inference about overlap volume. A separate arm-return table compares all 4400 surface vertices per frame.

## P10.24 paired scans

See [membrane transport, contact and attribution](shoulder-recovery.md).
Use one build for both runs. Do not reuse binary seeds after changes to anatomy or the solver. The only input to the motion continuation from each independent solve is its array of solid nodes. For parallel production those arrays may be computed per angle before replaying each complete sequence in order.

Reuse the P10.16 workspace cameras and reference panels.

```powershell
foreach ($b in "Petite","Standard","Athletic","Full") {
    avatelier_shoulder_field.exe "scan124/a124/$b-reach" $b scan24a reach
    avatelier_shoulder_field.exe "scan124/b124/$b-reach" $b scan24b reach
    avatelier_shoulder_field.exe "scan124/base124/$b-reach" $b scan23 reach repeat
    foreach ($m in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan123/rel123/$b-$m" $b scan23 $m
        if ($m -eq "reach") { avatelier_shoulder_field.exe "scan124/c124/$b-$m" $b scan24 $m repeat }
        else { avatelier_shoulder_field.exe "scan124/c124/$b-$m" $b scan24 $m }
    }
}
```

The report writes a diagnostic archive before testing the per-view regression gate. Check the exit status separately. The contact CSV counts directed samples deeper than 0.1 mm, with no inference about overlap volume. A separate arm-return table compares all 4400 surface vertices per frame.

## P10.25 paired scans

See [membrane transport, contact and attribution](shoulder-transport.md).
Use one build for both runs. Do not reuse binary seeds after changes to anatomy or the solver. The only input to the motion continuation from each independent solve is its array of solid nodes. For parallel production those arrays may be computed per angle before replaying each complete sequence in order.

Reuse the P10.16 workspace cameras and reference panels.

```powershell
foreach ($b in "Petite","Standard","Athletic","Full") {
    avatelier_shoulder_field.exe "scan125/control24/$b-reach" $b scan24 reach endurance
    foreach ($m in "lift","reach","twist") {
        avatelier_shoulder_field.exe "scan124/c124/$b-$m" $b scan24 $m
        avatelier_shoulder_field.exe "scan125/flow25/$b-$m" $b scan25 $m endurance
    }
}
```

The report writes a diagnostic archive before testing the per-view regression gate. Check the exit status separately. The contact CSV counts directed samples deeper than 0.1 mm, with no inference about overlap volume. A separate arm-return table compares all 4400 surface vertices per frame.
