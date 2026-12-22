#!/usr/bin/env python3
# Copyright 2026 The RPent Authors. SPDX-License-Identifier: Apache-2.0
"""Assemble an offline, relocatable Ubuntu 24.04 x86_64 runtime from validated files."""

import argparse
import hashlib
import json
import os
import platform
import re
import shutil
import subprocess
import tarfile
from pathlib import Path

# Keep the target's loader/glibc together. All other discovered runtime dependencies
# are copied. Ubuntu 24.04 x86_64 is the supported target, not arbitrary Linux.
HOST_LIBS = re.compile(
    r"^(ld-linux|lib(c|m|mvec|pthread|dl|rt|util|resolv|anl|thread_db|BrokenLocale)\.so|libnss_)"
)
IGNORE = shutil.ignore_patterns("__pycache__", "*.pyc", "*.pyo")


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source-archive", type=Path, required=True)
    p.add_argument("--prepared", type=Path, required=True)
    p.add_argument("--binaries", type=Path, required=True)
    p.add_argument("--stage", type=Path, required=True)
    args = p.parse_args()
    if platform.machine() != "x86_64":
        p.error("Builder expects validated Ubuntu x86_64 binaries")
    if args.stage.exists():
        p.error("Stage directory already exists; use a fresh directory")
    args.stage.mkdir(parents=True)
    with tarfile.open(args.source_archive) as archive:
        archive.extractall(args.stage, filter="data")
    root = args.stage / "dual-franka-gello"
    runtime = root / "runtime"
    libdir = runtime / "lib"
    libdir.mkdir(parents=True)
    py = runtime / "python"
    (py / "bin").mkdir(parents=True)
    shutil.copy2("/usr/bin/python3.12", py / "bin/python3.12")
    shutil.copytree("/usr/lib/python3.12", py / "lib/python3.12", ignore=IGNORE)
    site = py / "lib/python3.12/site-packages"
    shutil.copytree(
        args.prepared / ".venv/lib/python3.12/site-packages", site, ignore=IGNORE
    )
    # Ubuntu's Python uses dist-packages by default; load the copied venv's
    # site-packages explicitly, also when helpers run with Python -I.
    (py / "lib/python3.12/sitecustomize.py").write_text(
        "import os, site, sys\n"
        "site.addsitedir(os.path.join(sys.prefix, 'lib', 'python3.12', 'site-packages'))\n"
    )
    for path in site.glob("__editable__*"):
        if path.is_dir():
            shutil.rmtree(path)
        else:
            path.unlink()
    # Remove the old editable install's path-bearing metadata, keep its license.
    for path in site.glob("dual_franka_gello-*.dist-info/direct_url.json"):
        path.unlink()
    binpath = root / "build/dual_franka_gello"
    binpath.mkdir(parents=True)
    for binary in sorted(args.binaries.glob("dual_franka_*")):
        if binary.is_file():
            shutil.copy2(binary, binpath / binary.name)
    shutil.copy2(
        args.prepared / ".local/lib/libfranka.so.0.9.1", libdir / "libfranka.so.0.9"
    )
    # GL dispatch/client libraries may be loaded using ctypes rather than DT_NEEDED.
    cache = subprocess.check_output(["/sbin/ldconfig", "-p"], text=True)
    graphics = [
        "libGL.so.1",
        "libGLX.so.0",
        "libEGL.so.1",
        "libOpenGL.so.0",
        "libglfw.so.3",
    ]
    origins = {"libfranka.so.0.9": str(args.prepared / ".local/lib/libfranka.so.0.9.1")}
    # Plugins resolve MuJoCo by SONAME; Python normally loads it first. Make that
    # dependency explicit so both ldd and independent plugin loading can resolve it.
    for engine in (site / "mujoco").glob("libmujoco.so*"):
        shutil.copy2(engine, libdir / engine.name)
        origins[engine.name] = str(
            args.prepared / ".venv/lib/python3.12/site-packages/mujoco" / engine.name
        )
    for name in graphics:
        match = re.search(
            r"^\s*" + re.escape(name) + r" \(libc6,x86-64[^)]*\) => (\S+)", cache, re.M
        )
        if match:
            shutil.copy2(match[1], libdir / name)
            origins[name] = match[1]
        else:
            raise RuntimeError(f"Missing graphical runtime library: {name}")
    # Inspect actual ELF files, including extension modules and their dependencies.
    queue = []
    for path in root.rglob("*"):
        if path.is_file():
            with path.open("rb") as stream:
                if stream.read(4) == b"\x7fELF":
                    queue.append(path)
    visited = set()
    excluded = set()
    search_dirs = [libdir, *sorted(site.glob("*.libs"))]
    env = dict(os.environ, LD_LIBRARY_PATH=":".join(map(str, search_dirs)))
    while queue:
        path = queue.pop()
        if path in visited:
            continue
        visited.add(path)
        result = subprocess.run(
            ["ldd", str(path)], capture_output=True, text=True, env=env
        )
        if "not found" in result.stdout:
            raise RuntimeError(f"Unresolved library for {path}: {result.stdout}")
        for name, resolved in re.findall(r"^\s*(\S+) => (/\S+)", result.stdout, re.M):
            if HOST_LIBS.match(name):
                excluded.add(name)
                continue
            source = Path(resolved)
            if source.is_relative_to(root):
                continue
            destination = libdir / name
            if destination.exists():
                if sha(destination) != sha(source):
                    raise RuntimeError(
                        f"Conflicting libraries with same SONAME: {name}"
                    )
                continue
            shutil.copy2(source, destination)
            origins[name] = str(source)
            queue.append(destination)
    notices = runtime / "licenses"
    notices.mkdir()
    package_names = {"python3.12", "libpython3.12-stdlib", "libpython3.12-minimal"}
    for origin in origins.values():
        # dpkg may register the pre-usrmerge path or its /usr alias.
        candidates = [origin, str(Path(origin).resolve())]
        if origin.startswith("/lib/"):
            candidates.append("/usr" + origin)
        for candidate in candidates:
            result = subprocess.run(
                ["dpkg-query", "-S", candidate], capture_output=True, text=True
            )
            if result.returncode == 0:
                package_names.update(
                    line.split(": ")[0].split(":")[0]
                    for line in result.stdout.splitlines()
                )
                break
    for package in package_names:
        copyright_file = Path("/usr/share/doc") / package / "copyright"
        if copyright_file.exists():
            shutil.copy2(copyright_file, notices / (package + ".copyright"))
    (runtime / "native-libraries.json").write_text(
        json.dumps({"bundled": origins, "provided_by_host": sorted(excluded)}, indent=2)
        + "\n"
    )
    env_script = """#!/usr/bin/env bash
# Resolve every path from this extracted bundle, not from the build machine.
DFG_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export DFG_ROOT
export PYTHONHOME="$DFG_ROOT/runtime/python"
export PYTHONPATH="$DFG_ROOT/standalone/dual_franka_gello/python"
export PYTHONNOUSERSITE=1
export LD_LIBRARY_PATH="$DFG_ROOT/runtime/lib"
for DFG_LIB_DIR in "$DFG_ROOT/runtime/python/lib/python3.12/site-packages/"*.libs; do
  if [[ -d "$DFG_LIB_DIR" ]]; then
    export LD_LIBRARY_PATH="$LD_LIBRARY_PATH:$DFG_LIB_DIR"
  fi
 done
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
"""
    (runtime / "env.sh").write_text(env_script)
    (root / ".venv/bin").mkdir(parents=True)
    (root / ".venv/bin/python").write_text("""#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$ROOT/runtime/env.sh"
exec "$ROOT/runtime/python/bin/python3.12" "$@"
""")
    (root / ".venv/bin/python").chmod(0o755)
    (root / "self_test.sh").write_text("""#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$ROOT/runtime/env.sh"
"$ROOT/build/dual_franka_gello/dual_franka_control_core_test"
"$ROOT/build/dual_franka_gello/dual_franka_hand_command_test"
"$ROOT/build/dual_franka_gello/dual_franka_callback_trace_test"
"$ROOT/build/dual_franka_gello/dual_franka_boundary_control_test" "$ROOT/standalone/dual_franka_gello/config/arm.left.json"
"$ROOT/.venv/bin/python" -m pytest -q "$ROOT/standalone/dual_franka_gello/tests"
"$ROOT/start.sh" --dry-run --stop-after-s 60
""")
    (root / "self_test.sh").chmod(0o755)
    for name in ("SHA256SUMS", "install.sh", "DEPLOY_ZH.md", "VALIDATION.md"):
        (root / name).unlink()
    guide = Path(__file__).with_name("RUNTIME_ZH.md")
    shutil.copy2(guide, root / "README_ZH.md")
    metadata = json.loads((root / "MANIFEST.json").read_text())
    metadata.update(
        bundle_type="offline relocatable runtime",
        target="Ubuntu 24.04 x86_64 PREEMPT_RT; no target-side installation or compilation",
        python="CPython 3.12.3 Ubuntu x86_64",
        dependencies="Python packages and native runtime bundled; Ubuntu 24.04 glibc and GPU drivers supplied by target OS",
        runtime_origin="Independently validated Python 3.12 teleoperation environment; no unrelated RPent/ML packages",
        binary_rpath="$ORIGIN/../../runtime/lib",
    )
    (root / "MANIFEST.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(root)
    print(
        f"{len(origins)} native libraries bundled; {len(visited)} ELF files inspected"
    )


if __name__ == "__main__":
    main()
