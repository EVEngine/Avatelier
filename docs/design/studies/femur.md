# Parametric femur

BodyParts3D, © The Database Center for Life Science (DBCLS).
[Source and attribution](https://commons.wikimedia.org/wiki/File:BodyParts3D_Femur.stl)
· [CC BY-SA 2.1 Japan](https://creativecommons.org/licenses/by-sa/2.1/jp/).

The adapted femur data in `data/body/femur.bin` and exported femoral geometry
use the same license. Retain the attribution, change notice and license link.
DBCLS does not endorse this adaptation.

To regenerate, download [BodyParts3D_Femur.stl](https://upload.wikimedia.org/wikipedia/commons/d/df/BodyParts3D_Femur.stl)
and run `python tools/body/femur.py BodyParts3D_Femur.stl` with NumPy installed.
The converter checks the input digest, selects the positive-X shell, rotates,
rescales and quantizes it, and projects approximate muscle landmarks onto
triangles. The runtime mirrors the template and reverses triangle winding
on the right. Each side has 1,560 vertices and 3,116 triangles.

## Fitting

Run `avatelier body --layer anatomy --legs 1.15 1` to increase the
vertical hip-to-knee span by 15% at fixed shin scale. Try 0.85 and 1 for
comparison. This control sets joint spacing, not the full mesh bounding box.
The hip centre is a sphere fit to the head. The distal reference sits about
1 mm below the low point of the condyles at 1750 mm stature. Between template
depths 92 and 327 mm below the hip, smoothstep blends the translations of
the two ends. A change to thigh scale alone preserves both ends and radial
dimensions. Global stature and the subsequent body proportion map can still
change shape. No runtime mesh downloads are required.

The head, neck, greater trochanter and both condyles are now part of
`femur.L` and `femur.R`. Their old separate OBJ proxies are removed.
Seventeen muscle endpoints per side use fixed triangle indices and
barycentric weights. These are artist estimates, not measured insertion
areas. Refit before changing template topology. This does not replace
the patellar path or implement knee contact, gait or muscle wrapping.
