# Shoulder contact study

Build the avatelier_shoulder_field target with C++20. Run the following from a
Windows checkout with the optional renderer dependency \@napi-rs/canvas available.

```powershell
cmake -S . -B build/field -DAVATELIER_WITH_EVENGINE=OFF
cmake --build build/field --config Release --target avatelier_shoulder_field
build/field/Release/avatelier_shoulder_field.exe build/field/review
node tests/scripts/field_render.cjs build/field/review
```

The study uses the left arm of Petite, Standard, Athletic and Full. Angles are
relative to bind pose. Lift follows shoulder_pose with coupled scapular motion.
Forward reach rotates about X and uses a design gain of 0.18 for protraction.
Twist rotates about the shoulder-to-elbow axis. Evaluate every 15 degrees to
90, 90 and 45 degrees respectively. Each sequence includes its own zero.
Pass a profile name after the output directory to restrict the batch, then
optionally add peak to evaluate endpoints only. Use a fresh output directory.

## Solver

The shared TissueField queries closed triangular meshes. A per-component BVH
accelerates closest-point and parity tests. Positions in AnatomyPart are metres.
Distances, query points and correction vectors are millimetres. The minimum of
the signed component distances models the union. Inside overlapping components
its magnitude need not equal the shortest escape from the union. A positive
band limits exterior queries. Rebuild the field when the colliders move.

solve_shoulder is an opt-in quasistatic diagnostic path. It takes the existing
anatomy_geometry output including bind-pose corrections. Driven is that mesh
deformed by joint transforms before pose-specific contact. Solved projects
against bones and already solved deeper muscle groups. Shared fan seams are
welded, deep corners and loft caps remain fixed. Edge strain relaxes tangentially
against the contact normal. A closed-surface volume gradient redistributes
compression per component. The contact pass resolves the deep corners and loft caps against the union of
bones before locking them. The API preserves uncorrected targets in raw and
stores the seated targets in driven. The normal CSV driven row uses raw.
The final iterations use free vertices for volume correction and test
vertices, edge midpoints and face centers against the bones.

With anatomy meshes supplied, fit_scapula rotates the rigid blade about the
acromioclavicular joint within a 12 degree range. Its target is the resting
minimum depth gap to a rounded envelope of posterior rib samples, with a
small minimum clearance. rib_rest_mm, rib_before_mm and rib_after_mm record
these model-space gaps. They are not exact closest triangle distances.
anchor_shift_mm reports the largest displacement used to seat a fixed point.
There is no time integration or continuous collision detection.

## Reading the results

results.csv counts points deeper than 0.1 mm, including anchors in vertices.
Centroids and edge midpoints are measured separately. Contacts are attributed to the deepest bone
at a sample in contacts.csv. The peak uses all three sample types. Volume error is
the worst relative signed-volume error across 21 closed parts. Local folding,
inversions and tissue intersections may persist. The tangent metric measures
correction from the driven position projected onto the local bone tangent for
free samples within a 5 mm scaled band. It is not frame-to-frame velocity.
Peak compression is the largest contraction of a single mesh edge relative to
bind length. Only solved rows report compression and tangent metrics.
Endpoint OBJ files carry depth comments. Bone dots project through the mesh,
including obscured points. Do not infer full triangle separation from these
samples. The study does not modify the skin, dress simulation or GLB poses.
