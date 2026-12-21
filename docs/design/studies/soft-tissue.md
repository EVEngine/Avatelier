# Two-layer contact demo

Build from the repository root with CMake 3.24+ and a C++20 compiler.

~~~powershell
cmake -S . -B build/skin -DAVATELIER_WITH_EVENGINE=OFF
cmake --build build/skin --config Release --target avatelier_tissue tissue_tests
ctest --test-dir build/skin -C Release -R "^tissue$"
build/skin/Release/avatelier_tissue.exe build/tissue.bin
python -m pip install numpy moderngl opencv-python imageio-ffmpeg
python tests/scripts/render_tissue.py build/tissue.bin build/tissue
~~~

The last step needs a standalone OpenGL 3.3 context. It writes tissue.mp4 and a
still at 1.8 s. The simulation runs on the CPU without Python or OpenGL.
Single-configuration generators put the executables directly under build/skin.

Each patch has 49 x 49 particles, a fixed inner layer 3 cm below the surface
in local Y and ten iterations per 1/120 s substep. XPBD constraints tether
the skin to its rest position, resist edge extension and local bending, and
approximately preserve each triangular prism's signed volume. The bending
term compares changes in edge and opposite-vertex midpoints in patch space.
These parameters are illustrative and depend on mesh resolution.

The three clips use a sphere, a sliding capsule over a convex patch, and
mirrored patches rotating about a hinge. The hinge uses predefined vertex
pairs and a separating plane in the joint frame. Collision projections
only constrain sampled vertices. There is no friction, continuous collision
detection, automatic self-contact search or full character binding yet.
The plots show the middle row's local Y displacement. Labels report extrema
over the entire lower patch. Distances on screen are millimeters.

The intermediate file contains three consecutive 120-frame clips of native
float32 values. Each frame stores capsule endpoints (ax, ay, bx, by), radius,
hinge half-angle in radians, then local xyz triples in row-major order for
one patch (two for the hinge). Positions and radii use centimeters.

## Character contact comparison

After configuring the build above, run

~~~powershell
cmake --build build/skin --config Release --target avatelier_contact character_tissue_tests
ctest --test-dir build/skin -C Release -R character_tissue
build/skin/Release/avatelier_contact.exe build/contact.bin
python tests/scripts/render_contact.py build/contact.bin build/contact
~~~

The demo uses the default Character in bind pose. Each four-second segment
presses, translates and releases a sphere at a skeleton landmark. The left
locator is static. The two closeups use identical refined character triangles,
probe paths and time steps. Both simulations use the same lift and friction.
The left closeup uses the legacy bilateral stretch constraint. The right
uses the balanced membrane with 8% prestrain. At frame 63 each segment also
writes a full skinned snapshot (contact.0.glb through contact.2.glb).
These contain the original topology, so fine detail in the video may be lost.
Dots are sampled in rest coordinates. Reported peaks are independent spatial
maxima relative to rest, not trajectories of a single dot.

contact_patch selects front-facing triangles in a sphere (cm), subdivides
both layers and pins boundary vertices. Supply a radius large enough to keep
the contact band away from the boundary and other body parts. For detailed
rendering replace sourceFaces with the simulated faces. CharacterPatch::apply
writes the coarse positions and updates their normals on the original topology.

The compliant normal target distributes estimated lost volume over a broad
band using rest area and distance to the capsule. It is an artistic control,
not exact conservation. The friction correction bounds relative tangential
motion by the normal correction times friction. Set motion to the capsule
translation per substep. Rotating probes and posed skeleton updates are not
handled here. The renderer checks triangle orientations against rest at each
output frame. This check cannot rule out arbitrary self-intersection.

## Updating a Character

~~~cpp
#include "avatelier/character_tissue.hpp"
using namespace avatelier;
auto body = build_character({});
double y = body.skeleton.at("lumbar").world_mm.y / 10.;
CharacterContact abdomen(contact_patch(body, {0, y, 12}, 11, 3));
TissuePoint end{0, y, 13.2};
TissueCapsule sphere{end, end, 1.95, {0, 0, -1}, .21, 1.15};
abdomen.step(body, 1./30, {&sphere, 1}, 3);
abdomen.step(body, 1./30, {}, 3); // first frame of recovery
~~~

Keep the contact object alive across frames. Its step takes the final
capsule and total frame translation in cm, interpolates the substeps and
writes back positions in metres and updated normals. Use detail() for the
fine surface. Build a fresh patch if the underlying pose or topology changes.

The default 0.08 means natural edge length is 92% of the bind length.
Balancing the initial tension against bind traction preserves the unloaded
shape. A compressed fiber below its natural length stops carrying tension.
This permits buckling but does not prescribe wrinkle shapes. Zero selects
the legacy bilateral solver. The default is a visual tuning choice.
