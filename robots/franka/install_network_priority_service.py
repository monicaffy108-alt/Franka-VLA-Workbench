# Copyright 2026 The RPent Authors. Apache-2.0.
"""Install root-owned boot preparation; do not change live thread priorities."""

from __future__ import annotations

import argparse
import ipaddress
import json
import os
import stat
import subprocess
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
SERVICE = "rpent-fci-network.service"
HELPER = Path("/usr/local/libexec/rpent-fci-network.py")
CONFIG = Path("/etc/rpent/fci-network.json")
UNIT = Path("/etc/systemd/system") / SERVICE


def install_file(path: Path, data: bytes) -> None:
    """Atomically install into a trusted directory, refusing unsafe ancestors."""
    for parent in reversed(path.parent.parents):
        info = parent.lstat()
        if not stat.S_ISDIR(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022:
            raise RuntimeError(f"Unsafe system directory: {parent}")
    path.parent.mkdir(mode=0o755, exist_ok=True)
    info = path.parent.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022:
        raise RuntimeError(f"Unsafe installation directory: {path.parent}")
    if path.is_symlink():
        raise RuntimeError(f"Refusing symlink: {path}")
    fd, temporary = tempfile.mkstemp(dir=path.parent, prefix=".rpent-")
    try:
        with os.fdopen(fd, "wb") as file:
            file.write(data)
            file.flush()
            os.fsync(file.fileno())
            os.fchmod(file.fileno(), 0o644)
        os.replace(temporary, path)
    finally:
        Path(temporary).unlink(missing_ok=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-ip", required=True)
    args = parser.parse_args()
    robot_ip = str(ipaddress.IPv4Address(args.robot_ip))
    if os.geteuid() != 0:
        parser.error("Run installer with sudo")
    helper = (HERE / "fix_fci_network_priority.py").read_bytes()
    unit = (HERE / "systemd" / SERVICE).read_bytes()
    compile(helper, str(HELPER), "exec")
    install_file(HELPER, helper)
    install_file(CONFIG, (json.dumps({"robot_ip": robot_ip}) + "\n").encode())
    install_file(UNIT, unit)
    subprocess.run(["systemctl", "daemon-reload"], check=True)
    # No --now: preserve live scheduling and never restart an active bridge.
    subprocess.run(["systemctl", "enable", SERVICE], check=True)
    print(
        f"Enabled {SERVICE} for next boot, robot {robot_ip}. Live scheduling unchanged."
    )


if __name__ == "__main__":
    main()
