# BodyParts3D skull

BodyParts3D, © The Database Center for Life Science (DBCLS).
[Source STL on Wikimedia Commons](https://commons.wikimedia.org/wiki/File:BodyParts3D_Skull.stl)
· [CC Attribution-ShareAlike 2.1 Japan](https://creativecommons.org/licenses/by-sa/2.1/jp/).

The adapted skull mesh in `data/body/skull.bin` and its exported geometry are
distributed under the same CC BY-SA 2.1 Japan license. Retain this attribution,
license link and change notice when sharing the model. DBCLS does not endorse
this adaptation.

The conversion separates connected shells, selects the main bones and teeth,
omits small internal fragments, reduces triangles, changes axes, resizes the
model to the character template and quantizes coordinates to 0.01 mm.
The 22 OBJ groups contain 48,780 triangles. The `skull` group combines the
occipital and temporal shells for existing neck attachments. Upper and lower
dentition are separate groups. The identification of components is approximate.
The jaw and lower teeth rotate together by up to 14 degrees. Neither contact
between teeth nor a clinical jaw joint is modeled.

## Rebuild the data

Download [the original STL](https://upload.wikimedia.org/wikipedia/commons/7/7b/BodyParts3D_Skull.stl).
Run `python tools/body/skull.py BodyParts3D_Skull.stl` from the checkout using
NumPy 2.5.5, trimesh 5.2.5, fast-simplification 0.2.0, SciPy 1.18.1 and NetworkX 3.7.
The script checks the input SHA-256 and writes `data/body/skull.bin`. The
program reads that file without downloading any assets or importing Python packages.

Export the full skeleton with `avatelier body --layer bones` or add
`--jaw 1` for an open mouth. The control rig and the smooth skin support
envelope are independent of the high-resolution bone layer.
