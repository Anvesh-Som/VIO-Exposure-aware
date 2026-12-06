#!/usr/bin/env python3
"""Apply the bundled OpenVINS patches after a successful git apply --check."""
import argparse
from pathlib import Path
import subprocess
import sys


def check(repo, patch, reverse=False):
    cmd = ["git", "-C", str(repo), "apply", "--check"]
    if reverse:
        cmd += ["--reverse"]
    return subprocess.run(cmd + [str(patch)], stdout=subprocess.PIPE, stderr=subprocess.PIPE).returncode == 0


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--repo", required=True, type=Path)
    args = p.parse_args()
    repo = args.repo.resolve()
    root = Path(__file__).resolve().parent
    incremental = root / "patches" / "tumvie_input_update.patch"
    complete = root / "patches" / "exposure_tumvie_complete.patch"
    if not (repo / "ov_msckf/src/ros/ROS2Visualizer.cpp").exists():
        p.error("--repo must be the OpenVINS source checkout, not the ROS workspace")
    if check(repo, incremental, reverse=True):
        print("TUM-VIE input update is already applied.")
        return 0
    patch = incremental if (repo / "ov_core/src/track/ExposurePatch.cpp").exists() else complete
    if not check(repo, patch):
        print("Patch does not apply cleanly. No files changed.\n"
              "This bundle targets upstream revision 69488123ed9362dd44b6f28e7f4680abbff1442b "
              "or that revision plus our earlier exposure MVP patch.\n"
              "Use the fresh-checkout steps in README.md or send the git revision and error.", file=sys.stderr)
        return 1
    subprocess.run(["git", "-C", str(repo), "apply", str(patch)], check=True)
    print("Applied " + patch.name + ". Rebuild OpenVINS with colcon before running.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
