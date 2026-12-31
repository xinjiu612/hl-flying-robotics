"""Check the bundled sources offline or fetch optional assets at pinned revisions."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import re
import shutil
import tempfile
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1]
SOURCES = ROOT / "third_party"
PINS = json.loads((SOURCES / "sources.json").read_text())
FILES = json.loads((ROOT / "scripts/models.json").read_text())
for name, digest in json.loads((ROOT / "baselines/home_turf/maps.json").read_text()).items():
    group = "epic" if name in ("garage", "factory", "cave") else "fuel"
    FILES.setdefault(group, {})[name + ".pcd"] = digest
PREFIX = {"monorace": "best_models/", "yopo": "YOPO/saved/YOPO_1/",
          "fuel": "uav_simulator/map_generator/resource/"}
DRIVE = "https://drive.google.com/drive/folders/1tuoVo8PL1m2cmmufkHpu4e7hK36WhJs3"


def tree_hash(root):
    digest = sha256()
    for p in sorted(root.rglob("*")):
        if p.is_file() and "__pycache__" not in p.parts:
            digest.update(p.relative_to(root).as_posix().encode() + b"\0")
            digest.update(sha256(p.read_bytes()).digest())
    return digest.hexdigest()


def verify(path, expected):
    digest = sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            digest.update(chunk)
    if digest.hexdigest() != expected:
        raise SystemExit("SHA-256 mismatch: " + str(path))


def check(name, download):
    pin = PINS[name]
    directory = SOURCES / pin["directory"]
    if (not re.fullmatch(r"[a-f0-9]{40}", pin["revision"])
            or not pin["url"].startswith("https://github.com/")
            or not (directory / "LICENSE").is_file()
            or tree_hash(directory) != pin["source_sha256"]):
        raise SystemExit("Unexpected source tree or pin: " + name)
    print(name, pin["revision"], "source OK")
    for path, digest in FILES.get(name, {}).items():
        dest = ROOT / "assets" / name / path
        if dest.exists():
            verify(dest, digest)
            print(path, "OK")
        elif not download or name == "epic":
            print("Optional asset absent:", dest.relative_to(ROOT))
            if download:
                print("Download manually from", DRIVE)
        else:
            slug = pin["url"].split("github.com/")[1]
            url = f"https://raw.githubusercontent.com/{slug}/{pin['revision']}/{PREFIX[name]}{path}"
            dest.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
                part = Path(tmp) / "download"
                print("Fetching", url, flush=True)
                with urlopen(url, timeout=120) as response, part.open("wb") as out:
                    shutil.copyfileobj(response, out)
                verify(part, digest)
                part.replace(dest)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--all", action="store_true", help="download available assets")
    group.add_argument("--check", action="store_true", help="verify sources and installed files offline")
    group.add_argument("name", nargs="?", choices=sorted(PINS))
    args = parser.parse_args()
    for key in [args.name] if args.name else PINS:
        check(key, not args.check)
