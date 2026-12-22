#!/usr/bin/env python3
# Copyright 2026 The RPent Authors. SPDX-License-Identifier: Apache-2.0
"""Export standalone source, calibration and vendored dependencies, without host binaries."""

import argparse
import hashlib
import json
import shutil
import subprocess
import tarfile
import tempfile
from datetime import datetime, timezone
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
PACKAGE = REPO / "standalone/dual_franka_gello"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--libfranka-source", required=True, type=Path)
    parser.add_argument("--panda-model", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--dynamixel-source", required=True, type=Path)
    args = parser.parse_args()
    tag = subprocess.check_output(
        ["git", "-C", str(args.libfranka_source), "describe", "--tags", "--always"],
        text=True,
    ).strip()
    if tag != "0.9.1":
        parser.error(f"Expected verified libfranka tag 0.9.1, found {tag}")
    if subprocess.check_output(
        [
            "git",
            "-C",
            str(args.libfranka_source),
            "status",
            "--porcelain",
            "--untracked-files=no",
        ],
        text=True,
    ).strip():
        parser.error("libfranka tracked source has local modifications")
    for path in [
        args.libfranka_source / "common/include/research_interface/gripper/types.h",
        args.panda_model / "panda.xml",
        args.panda_model / "LICENSE",
    ]:
        if not path.is_file():
            parser.error(f"Missing dependency: {path}")
    sdk_setup = (args.dynamixel_source / "python/setup.py").read_text()
    if "version='3.7.51'" not in sdk_setup:
        parser.error("Expected the workstation Dynamixel SDK 3.7.51 source")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.output.exists():
        parser.error("Output exists; use a new filename")
    with tempfile.TemporaryDirectory(prefix="dfg-bundle-") as temp:
        root = Path(temp) / "dual-franka-gello"
        ignored = shutil.ignore_patterns(
            ".git",
            "__pycache__",
            "*.pyc",
            "*.egg-info",
            ".pytest_cache",
            "build",
            "diagnostics",
            ".venv",
            ".ruff_cache",
        )
        shutil.copytree(PACKAGE, root / "standalone/dual_franka_gello", ignore=ignored)
        (root / "robots/franka").mkdir(parents=True)
        shutil.copy2(
            REPO / "robots/franka/fix_fci_network_priority.py",
            root / "robots/franka/fix_fci_network_priority.py",
        )
        shutil.copy2(REPO / "LICENSE", root / "LICENSE")
        vendor = root / "vendor/libfranka-0.9.1"
        shutil.copytree(args.libfranka_source, vendor, ignore=ignored)
        shutil.copytree(
            args.dynamixel_source / "python",
            root / "vendor/DynamixelSDK/python",
            ignore=ignored,
        )
        shutil.copy2(
            args.dynamixel_source / "LICENSE", root / "vendor/DynamixelSDK/LICENSE"
        )
        shutil.copy2(
            args.dynamixel_source / "README.md", root / "vendor/DynamixelSDK/README.md"
        )
        cmake = vendor / "CMakeLists.txt"
        source = cmake.read_text()
        needle = "include(SetVersionFromGit)\nset_version_from_git(libfranka_VERSION libfranka_TAG)"
        if needle not in source:
            raise RuntimeError("Unexpected libfranka version declaration")
        cmake.write_text(
            source.replace(
                needle,
                "# Source release: version pinned without a .git directory.\nset(libfranka_VERSION 0.9.1)\nset(libfranka_TAG 0.9.1)",
            )
        )
        (vendor / "cmake/SetVersionFromGit.cmake").write_text(
            "# Source release: no Git metadata required for library or CPack.\n"
            "function(set_version_from_git VERSION TAG)\n"
            "  set(${VERSION} 0.9.1 PARENT_SCOPE)\n"
            "  set(${TAG} 0.9.1 PARENT_SCOPE)\n"
            "endfunction()\n"
        )
        shutil.copytree(
            args.panda_model,
            root
            / "third_party/gello_software/third_party/mujoco_menagerie/franka_emika_panda",
            ignore=ignored,
        )
        for name in [
            "install.sh",
            "setup_permissions.sh",
            "check_host.py",
            "configure_cpus.py",
            "requirements.txt",
            "requirements-simulation.txt",
            "DEPLOY_ZH.md",
            "VALIDATION.md",
        ]:
            shutil.copy2(PACKAGE / "packaging" / name, root / name)
        for name in ["start.sh", "start_mujoco.sh"]:
            (root / name).write_text(
                '#!/usr/bin/env bash\nset -euo pipefail\nROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"\nexec "$ROOT/standalone/dual_franka_gello/'
                + name
                + '" "$@"\n'
            )
        for name in [
            "install.sh",
            "setup_permissions.sh",
            "check_host.py",
            "configure_cpus.py",
            "start.sh",
            "start_mujoco.sh",
        ]:
            (root / name).chmod(0o755)
        commit = subprocess.check_output(
            ["git", "-C", str(args.libfranka_source), "rev-parse", "HEAD"], text=True
        ).strip()
        metadata = {
            "created_utc": datetime.now(timezone.utc).isoformat(),
            "source_repository_head": subprocess.check_output(
                ["git", "-C", str(REPO), "rev-parse", "HEAD"], text=True
            ).strip(),
            "snapshot": "working tree (includes uncommitted standalone code)",
            "dynamixel_commit": subprocess.check_output(
                ["git", "-C", str(args.dynamixel_source), "rev-parse", "HEAD"],
                text=True,
            ).strip(),
            "dynamixel_version": "3.7.51 (vendored Python source)",
            "libfranka_commit": commit,
            "libfranka_version": tag,
            "libfranka_packaging_patch": "Only CMake version discovery replaced by explicit 0.9.1; common submodule included.",
            "target": "Ubuntu 24.04 PREEMPT_RT; build with system Python 3.12 and native compiler",
            "dependencies": "apt/pip require network; no venv or compiled binaries included",
        }
        (root / "MANIFEST.json").write_text(json.dumps(metadata, indent=2) + "\n")
        files = sorted(p for p in root.rglob("*") if p.is_file())
        (root / "SHA256SUMS").write_text(
            "".join(f"{digest(p)}  {p.relative_to(root)}\n" for p in files)
        )
        with tarfile.open(args.output, "w:gz") as archive:
            archive.add(root, arcname=root.name)
    checksum = args.output.with_name(args.output.name + ".sha256")
    checksum.write_text(f"{digest(args.output)}  {args.output.name}\n")
    print(args.output.resolve())
    print(checksum.resolve())


if __name__ == "__main__":
    main()
