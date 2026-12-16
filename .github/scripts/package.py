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


def smoke(root, suffix):
    def run(tool, *args):
        return subprocess.check_output([root / ("avatelier_" + tool + suffix), *args],
                                       cwd=root, timeout=60)

    run("mannequin", "--glb", "character.glb")
    data = (root / "character.glb").read_bytes()
    magic, version, size, length, kind = struct.unpack_from("<4sIII4s", data)
    if (magic, version, size, kind) != (b"glTF", 2, len(data), b"JSON"):
        raise ValueError("Invalid GLB header")
    model = json.loads(data[20:20 + length])
    if not model["skins"][0]["joints"] or not model["meshes"]:
        raise ValueError("Missing skeleton or mesh")
    obj = run("mannequin", "--layer", "muscles")
    if b"o pectoralis_sternal.L" not in obj or b"\nf " not in obj:
        raise ValueError("Missing muscle geometry")
    result = json.loads(run("fit_example", "800"))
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
        for program in ("avatelier_mannequin", "avatelier_fit_example"):
            shutil.copy2(binary / (program + suffix), root)
        shutil.copy2("source/README.md", root)
        shutil.copytree("source/docs", root / "docs")
        archive = shutil.make_archive(str(Path("dist").resolve() / name),
                                      "zip" if windows else "gztar", tmp, name)
        extracted = Path(tmp) / "check"
        shutil.unpack_archive(archive, extracted)
        smoke(extracted / name, suffix)
        print("Verified", archive)


if __name__ == "__main__":
    package(*sys.argv[1:])
