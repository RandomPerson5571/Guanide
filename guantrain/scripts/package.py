"""Build or verify the versioned GuanTrain PROS template and stable index."""

import argparse
from io import BytesIO
import json
from pathlib import Path
import re
from urllib.parse import quote
import zipfile

ROOT = Path(__file__).resolve().parents[1]
NAME = "GuanTrain"
KERNELS = "^4.2.1"
DEPOT_URL = "https://raw.githubusercontent.com/RandomPerson5571/guantrain/depot"


def version():
    value = (ROOT / "VERSION").read_text().strip()
    if not re.fullmatch(r"(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)", value):
        raise ValueError("VERSION must be a stable semantic version")
    return value


def template():
    files = {
        path.relative_to(ROOT).as_posix(): path.read_bytes()
        for folder in ("include/guantrain", "src/guantrain")
        for path in (ROOT / folder).rglob("*")
        if path.is_file() and path.suffix in (".hpp", ".cpp")
    }
    files["share/guantrain/README.md"] = (ROOT / "README.md").read_bytes()
    keys = {"name": NAME, "version": version(), "target": "v5", "supported_kernels": KERNELS}
    manifest = {
        **keys,
        "system_files": sorted(files),
        "user_files": [],
        "metadata": {"description": "PROS V5 differential drive and LTV-LQR control for LemLib 0.5.6"},
    }
    files["template.pros"] = (json.dumps(manifest, indent=2) + "\n").encode()
    output = BytesIO()
    # Use fixed timestamps, ordering and permissions for reproducible archives.
    with zipfile.ZipFile(output, "w") as archive:
        for name, data in sorted(files.items()):
            entry = zipfile.ZipInfo(name)
            entry.create_system = 3
            entry.external_attr = 0o100644 << 16
            archive.writestr(entry, data, compress_type=zipfile.ZIP_DEFLATED, compresslevel=9)
    return manifest, output.getvalue()


def artifacts():
    manifest, data = template()
    filename = f'{NAME}@{manifest["version"]}.zip'
    index = ROOT / "depot/stable.json"
    entries = json.loads(index.read_text()) if index.exists() else []
    current = {key: manifest[key] for key in ("name", "version", "target", "supported_kernels")}
    current["py/object"] = "pros.conductor.templates.base_template.BaseTemplate"
    current["metadata"] = {"location": f"{DEPOT_URL}/{quote(filename)}"}
    entries = [entry for entry in entries if entry["version"] != current["version"]]
    entries.append(current)
    entries.sort(key=lambda entry: tuple(map(int, entry["version"].split("."))), reverse=True)
    return {ROOT / "depot" / filename: data, index: (json.dumps(entries, indent=2) + "\n").encode()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Verify the checked-in files match current sources")
    args = parser.parse_args()
    for path, data in artifacts().items():
        if args.check:
            if not path.is_file() or path.read_bytes() != data:
                raise SystemExit(f"{path.name} is out of date. Run make template.")
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
        print(f"{'Verified' if args.check else 'Wrote'} {path.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
