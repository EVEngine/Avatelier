"""Check repository documentation and optionally run the documented CPU workflow."""
import argparse
from html.parser import HTMLParser
import json
from pathlib import Path
import re
import shlex
import struct
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"
REPO = "https://github.com/EVEngine/Avatelier/blob/main/"


def read(path):
    return path.read_text(encoding="utf-8")


def check_sources():
    errors = []
    sources = list(ROOT.glob("*.md"))
    for folder in ("docs", "apps", "src"):
        sources.extend((ROOT / folder).rglob("*.md"))
    links = 0
    for path in sources:
        fence = None
        for number, line in enumerate(read(path).splitlines(), 1):
            marker = re.match(r"^\s*(```|~~~)", line)
            if marker:
                if fence is None:
                    fence = marker[1]
                elif fence == marker[1]:
                    fence = None
                continue
            if fence:
                continue
            for href in re.findall(r"\]\(([^)\s]+)", line):
                url = urlsplit(href)
                if href.startswith(REPO):
                    target = ROOT / unquote(url.path.split("/blob/main/", 1)[1])
                elif url.scheme or url.netloc or not url.path:
                    continue
                else:
                    target = path.parent / unquote(url.path)
                links += 1
                if not target.exists():
                    errors.append(f"{path.relative_to(ROOT)}:{number} missing {href}")

    for zh, en, pages in [("guide/zh", "guide/en", ["start", "anatomy"]),
                          ("design/dev", "design/en", ["build", "anatomy"])]:
        for name in pages:
            a, b = [read(DOCS / directory / (name + ".md")) for directory in (zh, en)]
            for pattern in (r"\{#(\w+)_(?:zh|en)\}", r"AVATELIER_[A-Z_]+", r"(?m)^\|[^|]+\| *(\d+) *\| *(\d+–\d+)"):
                if set(re.findall(pattern, a)) != set(re.findall(pattern, b)):
                    errors.append(f"{zh}/{name} and {en}/{name} differ on {pattern}")

    studies = DOCS / "design/studies"
    index = read(studies / "index.md")
    for path in studies.glob("*.md"):
        if path.name != "index.md" and f"({path.name})" not in index:
            errors.append(f"Unlisted study: {path.name}")

    cli = read(DOCS / "guide/cli.md")
    for command in ("body", "garment"):
        source = read(ROOT / "apps/avatelier" / (command + ".cpp"))
        flags = re.findall(r'app\.add_(?:option|flag)\("([^"]+)"', source)
        section = cli.split("## avatelier " + command + "\n", 1)[1].split("\n## ", 1)[0]
        documented = set(re.findall(r"--[a-z][a-z-]*", section))
        expected = {flag for group in flags for flag in group.split(",") if flag.startswith("--")}
        if expected != documented:
            errors.append(f"{command} CLI option mismatch: {sorted(expected ^ documented)}")
    if errors:
        raise SystemExit("\n".join(errors))
    print(f"Checked {len(sources)} Markdown files and {links} local links")


class SiteLinks(HTMLParser):
    def __init__(self):
        super().__init__()
        self.urls = set()

    def handle_starttag(self, tag, attrs):
        for key, value in attrs:
            if key in ("href", "src") and value:
                self.urls.add(value)


def xml_text(element):
    return "" if element is None else "".join(element.itertext()).strip()


def check_public_api(xml, index):
    """Check each declaration, including overloads, instead of matching names in HTML."""
    counts = dict.fromkeys(("class", "struct", "function", "param", "return"), 0)
    required = {"circumference_mm", "fit_channel", "evaluate_body", "fit_upper_arm",
                "build_character", "write_glb", "compile_pattern", "simulate"}
    errors = []
    for item in index.findall("compound"):
        kind = item.get("kind")
        if kind not in ("namespace", "class", "struct"):
            continue
        if item.findtext("name").split("::")[0] != "avatelier":
            continue
        compound = ET.parse(xml / (item.attrib["refid"] + ".xml")).find("compounddef")
        if compound.get("prot", "public") != "public":
            continue
        if kind != "namespace":
            counts[kind] += 1
            if not xml_text(compound.find("briefdescription")):
                errors.append(f"{item.findtext('name')}: missing type summary")

        for fn in compound.findall("./sectiondef/memberdef[@kind='function'][@prot='public']"):
            counts["function"] += 1
            name = fn.findtext("qualifiedname") or fn.findtext("name")
            if item.findtext("name") == "avatelier":
                required.discard(fn.findtext("name"))
            if not xml_text(fn.find("briefdescription")):
                errors.append(f"{name}: missing function summary")
            params = [arg.findtext("declname") for arg in fn.findall("param")]
            counts["param"] += len(params)
            documented = set()
            for entry in fn.findall(".//parameterlist[@kind='param']/parameteritem"):
                if xml_text(entry.find("parameterdescription")):
                    documented.update(xml_text(p) for p in entry.findall(".//parametername"))
            if set(params) != documented:
                errors.append(f"{name}: check @param for {set(params) ^ documented}")
            # Constructors and destructors have an empty return type in Doxygen XML.
            if xml_text(fn.find("type")) not in ("", "void"):
                counts["return"] += 1
                if not xml_text(fn.find(".//simplesect[@kind='return']")):
                    errors.append(f"{name}: missing @return")
    if required:
        errors.append(f"Missing API documentation for {sorted(required)}")
    if errors:
        raise SystemExit("\n".join(errors))
    print("Verified public API: " + ", ".join(f"{k}={v}" for k, v in counts.items()))


def check_api(xml):
    """Verify module coverage and contracts using Doxygen's current symbol index."""
    index = ET.parse(xml / "index.xml")
    headers = {p.relative_to(ROOT).as_posix() for p in (ROOT / "include/avatelier").rglob("*.hpp")}
    grouped = set()
    for group in index.findall("./compound[@kind='group']"):
        module = ET.parse(xml / (group.attrib["refid"] + ".xml"))
        for item in module.findall("./compounddef/innerfile"):
            header = ET.parse(xml / (item.attrib["refid"] + ".xml"))
            grouped.add(header.find("./compounddef/location").attrib["file"])
    missing = headers - grouped
    if missing:
        raise SystemExit(f"Missing @file or @ingroup in {sorted(missing)}")

    check_public_api(xml, index)
    guide = ET.parse(xml / "cpp_api.xml")
    if guide.find(".//programlisting[@filename='authoring.cpp']/codeline") is None:
        raise SystemExit("API guide must include examples/authoring.cpp")
    print(f"Verified {len(headers)} public headers, API contracts and compiled example listing")


def check_site(site):
    if not (site / "index.html").is_file():
        raise SystemExit(f"Missing site index in {site}")
    missing = []
    pages = list(site.rglob("*.html"))
    for page in pages:
        links = SiteLinks()
        links.feed(read(page))
        for href in links.urls:
            url = urlsplit(href)
            if url.scheme or url.netloc or not url.path:
                continue
            target = (page.parent / unquote(url.path)).resolve()
            if not target.is_relative_to(site) or not target.exists():
                missing.append(f"{page.name} missing {href}")
    if missing:
        raise SystemExit("\n".join(missing))
    print(f"Checked local targets in {len(pages)} HTML pages")


def run_examples(exe, page, work):
    """Run literal CLI lines only. Keep outputs in an isolated directory."""
    count = 0
    for line in read(DOCS / page).splitlines():
        if not line.startswith("avatelier "):
            continue
        args = shlex.split(line)[1:]
        if args[0] == "garment":
            args[1] = str(ROOT / args[1])
        elif args[0] != "body":
            raise ValueError(line)
        if args[-2] == ">":
            output = work / Path(args[-1]).name
            args = args[:-2]
            with output.open("wb") as stream:
                subprocess.run([exe, *args], cwd=work, check=True, timeout=180, stdout=stream)
        elif args[-2] == "--glb":
            output = work / Path(args[-1]).name
            args[-1] = str(output)
            subprocess.run([exe, *args], cwd=work, check=True, timeout=180)
        else:
            raise ValueError(f"Expected output filename in {line}")
        if not output.stat().st_size:
            raise ValueError(f"No output from {line}")
        if output.suffix == ".glb":
            with output.open("rb") as stream:
                header = struct.unpack("<4sII", stream.read(12))
            if header != (b"glTF", 2, output.stat().st_size):
                raise ValueError(f"Invalid GLB header in {line}")
        count += 1
    if not count:
        raise ValueError(f"No examples found in {page}")
    print(f"{page}: {count} examples passed", flush=True)


def check_workflow(exe):
    with tempfile.TemporaryDirectory() as directory:
        work = Path(directory)
        run_examples(exe, "guide/workflow.md", work)
        for name in ("skin.obj", "vest.obj"):
            mesh = read(work / name).splitlines()
            if not all(any(line.startswith(prefix) for line in mesh) for prefix in ("v ", "f ")):
                raise ValueError(f"Empty mesh: {name}")
        skeleton = json.loads(read(work / "skeleton.json"))
        root = skeleton["joints"][0]
        if skeleton["unit"] != "mm" or root["name"] != "pelvis" or root["parent"] != -1:
            raise ValueError("Unexpected skeleton")
        fit = json.loads(read(work / "fit.json"))
        if not (fit["ok"] and fit["particles"] > 0 and fit["seams"]
                and abs(fit["values"]["body.chest"] - 960) < 0.1):
            raise ValueError("Unexpected vest report")
        frames = [json.loads(line)["frame"] for line in read(work / "frames.jsonl").splitlines()]
        if frames != [0, 1, 2]:
            raise ValueError(f"Unexpected frames: {frames}")
    with tempfile.TemporaryDirectory() as directory:
        run_examples(exe, "reference/character.md", Path(directory))
    print("CPU workflow passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=Path, help="Run CPU examples with this avatelier binary")
    parser.add_argument("--site", type=Path, help="Check generated Doxygen HTML links")
    options = parser.parse_args()
    check_sources()
    if options.site:
        check_site(options.site.resolve())
        check_api(options.site.resolve().parent / "xml")
    if options.exe:
        check_workflow(options.exe.resolve())
