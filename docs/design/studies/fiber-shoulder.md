# Shoulder fascicles

Run `avatelier_shoulder_field out all fibers` from the Release binary directory. This compares the rebuilt solver with the same solver plus the fibre model. The native entry point is `solve_shoulder(rig, parts, side, motion, degrees, true, true, true, true)`. Existing default calls remain unchanged.

Sheet columns follow the superficial fan from origin to insertion. Ring samples follow the length of the curved heads. These discrete material paths generate axial forces. Their current and pose-driven shortening sets the transverse diameter target through an inverse square root, tapered at both ends. The heuristic is quasistatic and length-driven. It has no muscle activation signal. Separate anterior, lateral and posterior deltoid profiles and rolled pectoral and latissimus margins are shaped before bind repair.

Footprints use the cap fans or first and last strips on the deep sheet. Triangle area supplies the nodal shares for compliant target constraints. Original hard pins still locate the corners or caps. The footprints are generated from mesh samples and have not been registered to measured bone attachment maps.

The *.fibers.obj files contain line elements and triangular footprints in metres. The strain comment precedes each line and gives its relative arc length change from the rebuilt template. The diagnostic overlay projects all paths through the shoulder. A positive value means lengthening.

For the shape study, sample the distance between matching deep and superficial pectoral vertices across rows 5 through 11 and columns 2 through 6 on all three bands. The deltoid spacing diagnostic averages nearest vertex distances between anterior and lateral rings 2 through 6. Both use zero-based indices. Neither is a clinical measurement or a continuous surface clearance test.

