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
