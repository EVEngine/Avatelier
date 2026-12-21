# Shoulder fascia study

Run `avatelier_shoulder_field out all fascia` with the Release example. Call `solve_fascia(rig, parts, side, motion, degrees, &predictor)` for the corrected study and its optional predictor. Existing shoulder calls remain unchanged.

The predictor is the current fibre solve. A signed distance query on other muscle groups finds each near contact. Opposite corrections are accumulated on the query vertex and the closest sampled vertex to the projected surface point. Tension links between selected interfaces allow sliding until their slack is consumed. Both sides then undergo a second constrained pose solve with bounded target offsets. A line search reduces the load if volume signs or peak strains deteriorate. This is a lagged correction with fixed bone attachments, not an exact complementarity solver. The trapezius receives a stronger edge floor in the final signed-volume passes.

The anterior lip starts on the lower pectoral edge. The posterior lip follows latissimus and bends toward teres major. A shared strip recessed toward serratus connects both margins. Its surface follows the solved landmarks and does not have independent dynamics. Use `shoulder_envelope(study, 5.)` to generate a visual shoulder shell in metres from a 5 mm grid. Thickening, cavity filling, filtering and dual mesh extraction can bridge narrow gaps. The shell is derived geometry and is excluded from contact statistics.

The CSV trap_pct measures maximum trapezius edge shortening from the rebuilt bind mesh. interface_hits counts directed vertex to other muscle part samples deeper than 0.1 mm, excluding same-group pairs. overlap_mm sums those depths and is sensitive to sampling density. Neither measures intersection volume. Envelope and fascia meshes use separate OBJ files. The comparison includes the same neutral load once per motion.

