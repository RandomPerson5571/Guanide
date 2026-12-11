"""Install the stable template by HTTP into a fresh LemLib project and build it."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import shutil
import subprocess
from tempfile import TemporaryDirectory
from threading import Thread
from urllib.parse import quote, unquote
from uuid import uuid4
from zipfile import ZipFile

from package import NAME, ROOT, version


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kernel-version", default="4.2.2")
    args = parser.parse_args()
    nm = shutil.which("arm-none-eabi-nm")
    if not shutil.which("pros") or not shutil.which("arm-none-eabi-g++") or not nm:
        parser.error("Put the PROS CLI and V5 ARM toolchain on PATH")

    current = version()
    filename = f"{NAME}@{current}.zip"
    archive = ROOT / "depot" / filename
    depot = json.loads((ROOT / "depot/stable.json").read_text())
    entry, = (record for record in depot if record["version"] == current)
    with ZipFile(archive) as bundle:
        manifest = json.loads(bundle.read("template.pros"))
        assert bundle.testzip() is None
        assert set(bundle.namelist()) == {"template.pros", *manifest["system_files"]}
        assert manifest["user_files"] == []
        assert all(manifest[key] == entry[key] for key in ("name", "version", "target", "supported_kernels"))
        assert unquote(entry["metadata"]["location"].rsplit("/", 1)[1]) == filename
        assert all(name.startswith(("include/guantrain/", "src/guantrain/", "share/guantrain/"))
                   for name in manifest["system_files"])

    requested = set()

    class DepotHandler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = unquote(self.path)
            if path == "/stable.json":
                local = dict(entry, metadata={"location": f"{url}/{quote(filename)}"})
                data = json.dumps([local]).encode()
                mime = "application/json"
            elif path == f"/{filename}":
                data = archive.read_bytes()
                mime = "application/zip"
            else:
                self.send_error(404)
                return
            requested.add(path)
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

    with TemporaryDirectory(prefix="guantrain-pros-") as directory, ThreadingHTTPServer(("127.0.0.1", 0), DepotHandler) as server:
        scratch = Path(directory)
        project = scratch / "consumer"
        url = f"http://127.0.0.1:{server.server_port}"
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        depot_name = f"guantrain-test-{uuid4().hex[:8]}"

        def run(*command, cwd=scratch):
            subprocess.run(["pros", "--no-analytics", *command], cwd=cwd, check=True, timeout=180)

        registered = False
        try:
            run("c", "new-project", str(project), "v5", args.kernel_version, "--no-default-libs")
            run("c", "apply", "LemLib@0.5.6", cwd=project)
            run("c", "add-depot", depot_name, f"{url}/stable.json")
            registered = True
            # A unique origin ensures a cached copy from a prior run can't
            # satisfy the query and hide a bad depot or download.
            run("c", "apply", f"{NAME}@{current}", "--origin", depot_name, cwd=project)
            assert requested == {"/stable.json", f"/{filename}"}
            installed = json.loads((project / "project.pros").read_text())["py/state"]["templates"]
            assert set(installed) == {"kernel", "LemLib", NAME}, installed.keys()
            assert installed["LemLib"]["version"] == "0.5.6"
            with ZipFile(archive) as bundle:
                for name in manifest["system_files"]:
                    assert (project / name).read_bytes() == bundle.read(name), name
            shutil.copy2(ROOT / "tests/consumer.cpp", project / "src/main.cpp")
            # PROS's all target includes clean as a parallel prerequisite.
            # Use its regular incremental build target in this fresh project.
            run("make", "--", "-j4", "quick", "CXX_STANDARD=gnu++20", "USE_PACKAGE=0", cwd=project)
            assert (project / "bin/monolith.bin").stat().st_size > 0
            run("make", "--", "-j4", "quick", "CXX_STANDARD=gnu++20", "USE_PACKAGE=1", cwd=project)
            for filename in ("hot.package.bin", "cold.package.bin"):
                assert (project / "bin" / filename).stat().st_size > 0
            # Verify that the competition hooks and their GuanTrain code
            # survived linker garbage collection in both firmware layouts.
            for filename in ("monolith.elf", "hot.package.elf"):
                symbols = subprocess.check_output(
                    [nm, "--defined-only", "--demangle", project / "bin" / filename],
                    text=True, timeout=15,
                )
                for hook in ("initialize", "autonomous", "opcontrol"):
                    assert re.search(rf"(?m)^[0-9a-f]+ T {hook}$", symbols), (filename, hook)
                for method in ("arcade", "moveToPoint", "turnToHeading", "followBezier", "followLtvLqr"):
                    assert f" T guantrain::GuanTrain::{method}(" in symbols, (filename, method)
        finally:
            try:
                if registered:
                    run("c", "remove-depot", depot_name)
            finally:
                server.shutdown()
                thread.join()
    print(f"Installed {NAME}@{current} from the depot and linked both PROS firmware formats")


if __name__ == "__main__":
    main()
