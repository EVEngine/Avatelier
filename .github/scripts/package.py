"""Build one standalone archive and run the extracted CLIs before upload."""
import json
import platform
import re
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path


def smoke(root, suffix, tag):
    def run(*args):
        return subprocess.check_output([root / ("avatelier" + suffix), *args],
                                       cwd=root, timeout=60)

    if run("--version").decode().strip() != tag[1:]:
        raise ValueError("Archive and executable versions differ")
    if (root / "examples" / "vest.ava").is_file():
        report = json.loads(run("garment", "examples/vest.ava"))
        cloth = json.loads(run("garment", "examples/vest.ava", "--cloth"))
        if (len(report["seams"]) != 4 or len(report["pins"]) != 10 or
                report["max_abs_strain"] > .05 or cloth["inverseMasses"].count(0) != 10 or
                len(cloth["triangles"]) != 3 * report["triangles"]):
            raise ValueError("Incorrect garment constraints")
        if (root / "examples/adaptive.ava").exists():
            fit = json.loads(run("garment", "examples/adaptive.ava", "--body", "1550", "360", "810", "635", "855"))
            if Path("source/src/garment/dynamics.cpp").exists():
                motion = json.loads(run("garment", "examples/adaptive.ava", "--fabric", "silk", "--simulate", "2"))
                if motion["frame"] != 2 or motion["fabric"] != "silk" or motion["mass_g"] <= 0:
                    raise ValueError("Fabric simulation failed")
            if fit["inside_samples"] or fit["max_abs_strain"] > .12:
                raise ValueError("Adaptive vest fit failed")
    run("body", "--glb", "character.glb")
    data = (root / "character.glb").read_bytes()
    magic, version, size, length, kind = struct.unpack_from("<4sIII4s", data)
    if (magic, version, size, kind) != (b"glTF", 2, len(data), b"JSON"):
        raise ValueError("Invalid GLB header")
    model = json.loads(data[20:20 + length])
    if not model["skins"][0]["joints"] or not model["meshes"]:
        raise ValueError("Missing skeleton or mesh")
    obj = run("body", "--layer", "muscles")
    if b"o pectoralis_sternal.L" not in obj or b"\nf " not in obj:
        raise ValueError("Missing muscle geometry")
    result = json.loads(subprocess.check_output(
        [root / ("avatelier_fit_example" + suffix), "800"], cwd=root, timeout=60))
    if result["status"] != "matched" or abs(result["measured_mm"] - 800) > .1:
        raise ValueError("Incorrect fit")


def package(tag, target):
    if not re.fullmatch(r"v[0-9]+\.[0-9]+\.[0-9]+", tag):
        raise ValueError("Expected vMAJOR.MINOR.PATCH")
    os_name = {"win32": "windows", "linux": "linux", "darwin": "macos"}[sys.platform]
    arch = {"amd64": "x64", "x86_64": "x64", "arm64": "arm64"}[platform.machine().lower()]
    if target != f"{os_name}-{arch}":
        raise ValueError("Runner architecture does not match archive target")
    windows = os_name == "windows"
    suffix = ".exe" if windows else ""
    binary = Path("build/Release")
    if windows:
        binary /= "Release"
    name = f"Avatelier-{tag[1:]}-{target}"
    Path("dist").mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp) / name
        root.mkdir()
        for program in ("avatelier", "avatelier_fit_example"):
            shutil.copy2(binary / (program + suffix), root)
        # Previews of older tags can predate the garment command.
        if Path("source/apps/avatelier/garment.cpp").exists():
            (root / "examples").mkdir()
            bundled = {
                "vest.ava": "data/patterns", "band.ava": "data/patterns",
                "adaptive.ava": "data/patterns", "pleated.ava": "data/patterns",
                "belted.ava": "data/patterns", "flex.ava": "data/patterns",
                "optimized.ava": "data/patterns", "graded.ava": "data/patterns",
            }
            for example, folder in bundled.items():
                source_file = Path("source") / folder / example
                shutil.copy2(source_file, root / "examples")
        shutil.copy2("source/README.md", root)
        shutil.copytree("source/docs", root / "docs")
        archive = shutil.make_archive(str(Path("dist").resolve() / name),
                                      "zip" if windows else "gztar", tmp, name)
        extracted = Path(tmp) / "check"
        shutil.unpack_archive(archive, extracted)
        smoke(extracted / name, suffix, tag)
        print("Verified", archive)


if __name__ == "__main__":
    package(*sys.argv[1:])
