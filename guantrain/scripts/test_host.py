"""Run the DriveLab chassis, Bézier timing, and motor-output regressions."""

import os
from pathlib import Path
import shlex
import subprocess
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]


def main():
    compiler = shlex.split(os.environ.get("CXX", "c++"))
    flags = ["-std=c++20", "-O2", "-Wall", "-Wextra", "-Werror", "-Iinclude", "-Itests/stubs"]
    sources = Path("src/guantrain")
    trajectory_sources = [
        sources / "trajectory/bezierTrajectory.cpp",
        sources / "trajectory/trajectory.cpp",
        sources / "controllers/ltvLqr.cpp",
        sources / "motion/motion.cpp",
    ]
    cases = {
        "bezier_trajectory": trajectory_sources,
        "feedforward": [sources / "drivetrain/motorDrive.cpp", sources / "motion/motion.cpp"],
        "integration": sorted(path.relative_to(ROOT) for path in (ROOT / sources).rglob("*.cpp")),
    }
    with TemporaryDirectory(prefix="guantrain-host-") as directory:
        for name, case_sources in cases.items():
            binary = Path(directory) / name
            subprocess.run([
                *compiler, *flags, f"tests/{name}.cpp", *case_sources, "-o", str(binary),
            ], cwd=ROOT, check=True)
            subprocess.run([binary], check=True, timeout=10)
            print(f"GuanTrain {name} passed", flush=True)


if __name__ == "__main__":
    main()
