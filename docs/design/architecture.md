# Avatelier architecture · draft 1

Avatelier turns an editable character recipe into measured body geometry,
fitted garment parts and a validation report. The first deliverable is a
single reproducible fit. Neither a renderer nor an LLM should be required
to test the numerical core.

## Ownership and dependency direction

| Layer | Owns | Inputs → outputs |
| --- | --- | --- |
| Agent frontend (planned) | CLI, MCP, JSON diagnostics, revision checks | request → shared application command |
| Character service (planned) | recipe validation, build order, cached results | recipe + pinned assets → revision |
| Body (prototype) | semantic landmarks, measurements, fit constraints | rest-shape positions → measured millimetres and residuals |
| Pattern (prototype) | gridded panels, cutouts, seam pairs, pins and anchors | .ava → assembled OBJ, cloth model and strain report |
| Fit and validation (planned) | initial placement, layer order, pose suite, acceptance criteria | panels + body → garment mesh and diagnostics |
| EVEngine adapter (compile checked) | mesh access, later skeleton, cloth, rendering, export | engine objects ↔ owned snapshots |

The core never retains engine pointers. Use one isolated working mesh per fit.
Keep garment terminology outside EVEngine. Add reusable constraints to the
engine only when the existing solver cannot express them.

## Proposed recipe, not yet a parser

```json
{
  "schema": 1,
  "template": "demo-body@1",
  "pose": "bind",
  "targets_mm": {"waist": 800},
  "locked_weights": {},
  "outfit": [{"pattern": "waistband@1", "ease_mm": 20}]
}
```

A template must bind its mesh digest, vertex ordering, units, bind pose,
skeleton identity, ordered rings, morph names, valid ranges and response
directions together. Reject a topology mismatch before indexing. Import
positions in metres, Y up. Fit on the unposed body without clothes or hair.
A ring follows the authored vertex path including the closing edge. It is
not a horizontal plane cut. Never infer a waist from a bounding box.

Store author intent separately from resolved weights. Reject a locked driver
that also has a target. Validate monotonicity when authoring templates.
The current bisection solver supports a single monotone driver in [0, 1],
with 0.1 mm default tolerance and up to 32 midpoint evaluations. Residual
is measured minus requested. An unreachable target returns an endpoint
with non-success status. A precision limit is distinct from an impossible
range. Never silently commit either result. Coupled measurements need a
bounded multi-variable solve with residuals for every target.

## First end-to-end acceptance case

1. Import a licensed body with a named waist morph, known vertex loop and
   documented scale. Verify neutral and endpoint measurements independently.
2. On an exclusive mesh call fit_mesh_ring. The adapter reads CPU positions
   with Mesh::computeMorphedPositions and restores the input weight on exit.
   GPU dirty state may change. Commit a successful weight separately, then
   measure the committed state again before any downstream job.
3. A measured 800 mm waist plus 20 mm ease gives an 820 mm finished band.
   Seam allowance extends the cut outline only. Preserve panel coordinates
   for UVs. Reject mismatched seam directions or lengths before simulation.
4. Place the band around the waist, triangulate, then use ClothModel and
   Cloth3D. Verify rest lengths survive placement before testing contact.
   Report strain, penetration depth and failed pose by part. Add layered
   garments only after a single band passes.
5. Changing body weights invalidates measurements, skeleton fit, panels,
   drape and pose reports. A material colour edit invalidates preview only.
   For skeleton changes clone AnimSkeleton, update bind-local transforms,
   rebuild inverse binds and verify neutral skinning before animation tests.

## Agent contract (planned)

Expose inspect, fit, validate and export through one versioned service.
Each mutation requires the input revision. Return measured values, units,
residuals, part identifiers and a new revision on success. Reject stale
requests. The same recipe and asset revisions must reproduce measurements
within tolerance. Do not promise bitwise GPU determinism.

## Current boundary

The executable uses a synthetic square ring. The EVEngine adapter compiles
against real headers, but is not linked into that example. The next milestone
is a native integration test with a real mesh and both success and rollback
cases. The engine superbuild currently produces object targets in a separate
CMake graph. Integrate a native host in that graph or expose an explicit
linkable engine target before shipping a CLI. Do not glob object files.

## Original mannequin v1

The source of body geometry is Avatelier's procedural section model. The
import scenario above is an interoperability test, not a dependency on a
third-party human template. Direct dimensions drive the authored section
loops. The inverse solver remains useful for indirect and correlated controls.
Preserve the loop IDs within this version. A future continuous mesh needs a
new topology version and explicit landmark migration. Test shoulder and hip
deformation before committing to a production rig.

## Anatomy core · first implementation

The public entry point is `include/avatelier/body/anatomy.hpp`. Version 1 covers the
two arms of the original fitting proxy. Keep four responsibilities distinct.

| Stage | Input | Output and invariant |
| --- | --- | --- |
| Author | BodyRecipe | Body dimensions in mm, independent side controls, no engine pointers |
| Resolve | Neutral template and ArmRegion | Shoulder, elbow, wrist and two attachment landmarks in mm |
| Shape | Chain and regional controls | Displaced vertices in metres with unchanged indices |
| Measure | Final geometry and named rings | Circumferences in mm for fitting and future pattern drafting |

```cpp
avatelier::BodyRecipe recipe;
recipe.left = {1.15, 1.05, 16, 4, 6};
auto before = avatelier::evaluate_body(recipe);
auto fit = avatelier::fit_upper_arm(recipe, avatelier::Side::left, 390);
if (fit.status == avatelier::FitStatus::matched) {
    recipe.left.muscle_mm = 20 * fit.weight;
    auto after = avatelier::evaluate_body(recipe);
    // Check after.left.upper_mm against the target before drafting a sleeve.
}
```

Each evaluation starts at neutral. The elbow inherits upper arm scale. The
wrist inherits elbow translation and forearm scale. Fingers are represented by
a rigid hand end. Origin and insertion are authored fractions of the two
segments, not clinical attachment coordinates. The current template is in
the XY plane with +Z forward. The belly, elbow ridge and fat profiles add
radial displacements to horizontal rings. The resulting shoulder-to-wrist
landmarks are independent of the shape offsets.

The solver samples a disposable recipe, holding every other channel fixed.
For a missed target report the residual and leave the original recipe intact.
The implementation rebuilds the full proxy for each sample. Optimize by
caching neutral rows only after profiling. Never reuse prior deformed positions
as a base. Future regional solvers must test neutral identity, side isolation,
locked measurements, connectivity and round-trip fit. Do not serialize vertex
offsets as semantic names. Changing ring layouts requires a new template ID.

### Next integration boundaries

- Replace fixed XY section directions with bone-local frames for posing.
- The 25-joint bind hierarchy keeps the soles grounded. For asymmetrical legs decide
  whether height or leg length is locked before solving for trunk length.
- Export named landmarks and measured loops to patterns. A sleeve must use
  the measured arm surface plus ease rather than inferred muscle values.
- Keep EVEngine animation bind transforms and render handles in the adapter.
  No skinning, tissue simulation or continuous joint topology is produced yet.

## Internal geometry v1

The optional anatomy_geometry pass resolves the same BodyRecipe as the surface.
Each loft uses a segment-local orthonormal frame, 24 samples per elliptical ring,
an axial fraction, two radius multipliers and a depth displacement. The first and
last vertices are attachment endpoints. The arm belly terminates at 86 percent
of the upper segment with a forward offset. The tendon begins at that point
and ends at the forearm insertion. Thickness parameters change the corresponding
part only. The fitted surface still uses its existing displacement model.
Part-local faces are zero based. The OBJ writer rebases only emitted parts.
Validate edge pairing, signed volume and nondegenerate faces per part. These
checks do not establish freedom from intersections between different tissues.
