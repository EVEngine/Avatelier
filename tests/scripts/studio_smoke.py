"""Load the real Studio script and native bindings without a window or model weights."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

source = Path(__file__).resolve().parents[2] / "apps" / "studio"
binary = Path(sys.argv[1]).resolve() / ("studio.exe" if os.name == "nt" else "studio")
with tempfile.TemporaryDirectory(prefix="studio smoke ") as directory:
    stage = Path(directory)
    shutil.copy2(binary, stage)
    for name in ("main.nut", "config.nut"):
        shutil.copy2(source / name, stage)
    # Supply the callbacks normally created by EVEngine before loading main.nut.
    # Leave eve_init uncalled because it opens the external body data.
    (stage / "load.nut").write_text(r"""
eve_init <- function() {};
eve_update <- function(dt) {};
eve_render <- function() {};
eve_quit <- function() {};
dofile("main.nut");
local studio=eve.AtelierStudio();
if (studio.fiberVisible()) throw "Unexpected initial visibility";
print("STUDIO_NATIVE_OK\n");
""", encoding="utf-8")
    env = dict(os.environ, SDL_VIDEODRIVER="dummy")
    if os.name == "nt":
        # Server images may lack the Chinese language pack. No text is drawn.
        env["AVATELIER_STUDIO_FONT"] = str(Path(env["WINDIR"]) / "Fonts" / "arial.ttf")
    result = subprocess.run([str(stage / binary.name)], cwd=stage.parent, env=env,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60)
    print(result.stdout.decode("utf-8", errors="replace"))
    if result.returncode or b"STUDIO_NATIVE_OK" not in result.stdout:
        sys.exit("Studio script or native module failed to load")
