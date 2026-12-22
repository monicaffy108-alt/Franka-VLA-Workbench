# Copyright 2026 The RPent Authors. Apache-2.0.
"""Prepare FCI scheduling with sudo; never start a bridge or connect to hardware."""

from __future__ import annotations

import argparse
import fcntl
import ipaddress
import json
import os
import pwd
import stat
import subprocess
import tempfile
import time
from contextlib import contextmanager
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
LOCK = Path("/run/lock/rpent-fci-network.lock")
BACKUPS = Path("/var/backups")


@contextmanager
def setup_lock():
    """Share a root-owned, read-only-to-users inode with the C++ runtime."""
    try:
        fd = os.open(
            LOCK,
            os.O_RDONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW | os.O_CLOEXEC,
            0o644,
        )
    except FileExistsError:
        fd = os.open(LOCK, os.O_RDONLY | os.O_NOFOLLOW | os.O_CLOEXEC | os.O_NONBLOCK)
    else:
        # Root's restrictive umask must not prevent an ordinary Bridge from
        # acquiring the same read-only lock inode after preparation.
        try:
            os.fchmod(fd, 0o644)
        except BaseException:
            os.close(fd)
            raise
    try:
        info = os.fstat(fd)
        if (
            not stat.S_ISREG(info.st_mode)
            or info.st_uid != 0
            or info.st_nlink != 1
            or info.st_mode & 0o022
        ):
            raise RuntimeError("Unsafe FCI setup lock")
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield
    finally:
        os.close(fd)


def discover(binary: Path, robot_ip: str) -> dict:
    """Reuse C++ discovery without executing a user-owned binary as root."""
    kwargs = {}
    environment = os.environ.copy()
    if os.geteuid() == 0:
        uid = int(os.environ.get("SUDO_UID", "0"))
        if uid <= 0:
            raise RuntimeError("Run sudo from the operator account, not a root login")
        user = pwd.getpwuid(uid)
        kwargs = {"user": uid, "group": user.pw_gid, "extra_groups": []}
        environment = {"PATH": "/usr/bin:/bin", "HOME": user.pw_dir, "LANG": "C"}
    result = subprocess.run(
        [str(binary), "--network-status", robot_ip],
        capture_output=True,
        text=True,
        timeout=5,
        check=True,
        env=environment,
        **kwargs,
    )
    state = json.loads(result.stdout)
    validate_discovery(state, robot_ip)
    return state


def discover_local(robot_ip: str) -> dict:
    """Discover current kernel threads at boot without a workspace executable."""
    address = int.from_bytes(ipaddress.IPv4Address(robot_ip).packed, "little")
    matches = []
    for line in Path("/proc/net/route").read_text().splitlines()[1:]:
        row = line.split()
        mask = int(row[7], 16)
        if int(row[3], 16) & 1 and address & mask == int(row[1], 16):
            matches.append((mask.bit_count(), row[0]))
    if not matches:
        raise RuntimeError("FCI route is not ready")
    best = max(bits for bits, _ in matches)
    names = {name for bits, name in matches if bits == best}
    if best == 0 or len(names) != 1 or "lo" in names:
        raise RuntimeError("Dedicated FCI route is not ready")
    nic = names.pop()
    irqs = []
    for entry in (Path("/sys/class/net") / nic / "device/msi_irqs").iterdir():
        cpu = (
            Path(f"/proc/irq/{int(entry.name)}/effective_affinity_list")
            .read_text()
            .strip()
        )
        if not cpu.isdecimal():
            raise RuntimeError("FCI IRQ must have one effective CPU")
        irqs.append({"irq": int(entry.name), "cpu": int(cpu)})
    softirq = {f"ksoftirqd/{item['cpu']}" for item in irqs}
    threads = []
    for proc in Path("/proc").iterdir():
        if not proc.name.isdecimal():
            continue
        try:
            name = (proc / "comm").read_text().strip()
            if name not in softirq and not any(
                name.startswith(f"irq/{item['irq']}-") for item in irqs
            ):
                continue
            start = (proc / "stat").read_text().rsplit(")", 1)[1].split()[19]
            policy, priority = scheduling(int(proc.name))
            threads.append(
                {
                    "tid": int(proc.name),
                    "name": name,
                    "start": start,
                    "policy": policy,
                    "priority": priority,
                }
            )
        except (FileNotFoundError, ProcessLookupError):
            continue
    state = {
        "interface": nic,
        "irqs": irqs,
        "threads": threads,
        "boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
    }
    validate_discovery(state, robot_ip)
    return state


def boot_prepare(config: Path) -> None:
    """Reapply after reboot; never reuse saved PIDs or start robot control."""
    fd = os.open(config, os.O_RDONLY | os.O_NOFOLLOW)
    with os.fdopen(fd) as file:
        info = os.fstat(file.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022:
            raise RuntimeError("Boot config must be root-owned and not user-writable")
        settings = json.load(file)
    robot_ip = str(ipaddress.IPv4Address(settings["robot_ip"]))
    deadline = time.monotonic() + 60
    while True:
        try:
            state = discover_local(robot_ip)
            break
        except (OSError, RuntimeError):
            if time.monotonic() >= deadline:
                raise
            time.sleep(1)
    # Retry readiness only, not mutations or conflicts with active control.
    with setup_lock():
        require_no_bridge()
        state = discover_local(robot_ip)
        folder = apply(state)
    print(
        f"Boot FCI priority prepared for {robot_ip}; backup: {folder or 'already configured'}",
        flush=True,
    )


def validate_discovery(state: dict, robot_ip: str) -> None:
    """Independently bound root mutations to this route's IRQ/softirq threads."""
    address = int.from_bytes(ipaddress.IPv4Address(robot_ip).packed, "little")
    routes = []
    for line in Path("/proc/net/route").read_text().splitlines()[1:]:
        row = line.split()
        mask = int(row[7], 16)
        if int(row[3], 16) & 1 and address & mask == int(row[1], 16):
            routes.append((mask.bit_count(), row[0]))
    if not routes:
        raise RuntimeError("No FCI route")
    best = max(bits for bits, _ in routes)
    interfaces = {nic for bits, nic in routes if bits == best}
    if best == 0 or interfaces != {state["interface"]} or state["interface"] == "lo":
        raise RuntimeError("FCI route changed or is not dedicated")
    nic = Path("/sys/class/net") / state["interface"]
    irq_cpus = {}
    for irq in (nic / "device/msi_irqs").iterdir():
        cpu = (
            Path(f"/proc/irq/{int(irq.name)}/effective_affinity_list")
            .read_text()
            .strip()
        )
        if not cpu.isdecimal():
            raise RuntimeError("FCI IRQ must have one effective CPU")
        irq_cpus[int(irq.name)] = int(cpu)
    if not irq_cpus or irq_cpus != {x["irq"]: x["cpu"] for x in state["irqs"]}:
        raise RuntimeError("FCI IRQ placement changed")
    for queue in (nic / "queues").glob("rx-*"):
        if int((queue / "rps_cpus").read_text().strip().replace(",", ""), 16):
            raise RuntimeError("FCI RPS must be disabled")
    expected_softirq = {f"ksoftirqd/{cpu}" for cpu in irq_cpus.values()}
    found = set()
    tids = set()
    for thread in state["threads"]:
        name = thread["name"]
        if name not in expected_softirq and not any(
            name.startswith(f"irq/{irq}-") for irq in irq_cpus
        ):
            raise RuntimeError("Unrelated kernel thread in discovery")
        if thread["tid"] in tids:
            raise RuntimeError("Duplicate kernel thread in discovery")
        tids.add(thread["tid"])
        if name in expected_softirq:
            found.add(name)
        identity(thread)
    if found != expected_softirq:
        raise RuntimeError("Missing FCI softirq threads")
    if state["boot_id"] != Path("/proc/sys/kernel/random/boot_id").read_text().strip():
        raise RuntimeError("Boot identity changed")


def identity(thread: dict) -> None:
    """Reject PID reuse and userspace processes before scheduler operations."""
    proc = Path("/proc") / str(int(thread["tid"]))
    fields = (proc / "stat").read_text().rsplit(")", 1)[1].split()
    if (
        fields[19] != thread["start"]
        or not int(fields[6]) & 0x00200000
        or (proc / "comm").read_text().strip() != thread["name"]
    ):
        raise RuntimeError("FCI kernel thread identity changed")


def require_no_bridge(proc_root: Path = Path("/proc")) -> None:
    """Reject real bridges and standalone daemons, including older unlocked ones."""
    for proc in proc_root.iterdir():
        if not proc.name.isdecimal():
            continue
        try:
            args = (proc / "cmdline").read_bytes().split(b"\0")
        except FileNotFoundError:
            continue
        if (
            args
            and Path(os.fsdecode(args[0])).name
            in {
                "robolab_pi05_franka_bridge",
                "pi05_franka_bridge",
                "dual_franka_arm_daemon",
            }
            and b"--mock" not in args
        ):
            raise RuntimeError(
                f"Stop the existing robot control PID {proc.name} before preparation/rollback"
            )


def scheduling(tid: int) -> tuple[int, int]:
    return os.sched_getscheduler(tid), os.sched_getparam(tid).sched_priority


def restore_changes(changed: list[dict], priority: int) -> None:
    """Restore only this preparation's unchanged thread identities and settings."""
    errors = []
    for thread in reversed(changed):
        try:
            identity(thread)
            if scheduling(thread["tid"]) != (os.SCHED_FIFO, priority):
                raise RuntimeError("Scheduler changed externally; refusing overwrite")
            os.sched_setscheduler(
                thread["tid"], thread["policy"], os.sched_param(thread["priority"])
            )
        except (OSError, RuntimeError) as exc:
            errors.append(str(exc))
    if errors:
        raise RuntimeError("Incomplete rollback: " + "; ".join(errors))


def apply(state: dict, backup_root: Path = BACKUPS) -> Path | None:
    """Back up prior scheduling before changes; unwind partial failures."""
    priority = os.sched_get_priority_max(os.SCHED_FIFO)
    changes = []
    for thread in state["threads"]:
        identity(thread)
        current = scheduling(thread["tid"])
        if current != (thread["policy"], thread["priority"]):
            raise RuntimeError("Scheduler changed after discovery")
        if current == (os.SCHED_FIFO, priority):
            continue
        if current not in {(os.SCHED_OTHER, 0), (os.SCHED_FIFO, 50)}:
            raise RuntimeError("Unexpected scheduler; inspect instead of overwriting")
        changes.append(thread)
    if not changes:
        return None
    folder = Path(tempfile.mkdtemp(prefix="rpent-fci-priority-", dir=backup_root))
    record = {**state, "target_priority": priority, "changes": changes}
    with (folder / "network_priority.json").open("x") as file:
        json.dump(record, file, indent=2)
        file.flush()
        os.fsync(file.fileno())
    changed = []
    try:
        for thread in changes:
            identity(thread)
            if scheduling(thread["tid"]) != (thread["policy"], thread["priority"]):
                raise RuntimeError("Scheduler changed before apply")
            os.sched_setscheduler(
                thread["tid"], os.SCHED_FIFO, os.sched_param(priority)
            )
            changed.append(thread)
            if scheduling(thread["tid"]) != (os.SCHED_FIFO, priority):
                raise RuntimeError("Priority verification failed")
        for item in state["irqs"]:
            actual = (
                Path(f"/proc/irq/{int(item['irq'])}/effective_affinity_list")
                .read_text()
                .strip()
            )
            if actual != str(item["cpu"]):
                raise RuntimeError("IRQ CPU changed during setup")
    except BaseException as exc:
        try:
            restore_changes(changed, priority)
        except (OSError, RuntimeError) as rollback_error:
            raise RuntimeError(
                f"Setup failed; backup: {folder}; {rollback_error}"
            ) from exc
        raise
    return folder


def rollback(folder: Path) -> None:
    """Accept only root-owned backups from this host's current boot."""
    folder = folder.resolve()
    info = folder.stat()
    if folder.parent != BACKUPS or info.st_uid != 0 or info.st_mode & 0o022:
        raise RuntimeError("Expected root-owned backup under /var/backups")
    fd = os.open(folder / "network_priority.json", os.O_RDONLY | os.O_NOFOLLOW)
    with os.fdopen(fd) as file:
        info = os.fstat(file.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022:
            raise RuntimeError("Unsafe backup file")
        state = json.load(file)
    if state["boot_id"] != Path("/proc/sys/kernel/random/boot_id").read_text().strip():
        raise RuntimeError(
            "Host rebooted; temporary scheduler settings already expired"
        )
    # Validate every entry before changing any of them.
    for thread in state["changes"]:
        identity(thread)
        if scheduling(thread["tid"]) != (os.SCHED_FIFO, state["target_priority"]):
            raise RuntimeError("Scheduler changed since setup; inspect before rollback")
    restore_changes(state["changes"], state["target_priority"])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-ip")
    parser.add_argument(
        "--bridge",
        type=Path,
        default=ROOT / "build/pi05_control/robolab_pi05_franka_bridge",
    )
    parser.add_argument(
        "--local-discovery",
        action="store_true",
        help="discover via /proc and /sys only; do not execute a bridge binary",
    )
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--boot-config", type=Path)
    modes.add_argument("--apply", action="store_true")
    modes.add_argument("--check", action="store_true")
    modes.add_argument("--rollback", type=Path)
    args = parser.parse_args()
    if args.apply or args.rollback or args.boot_config:
        if os.geteuid() != 0:
            parser.error("Run with sudo; no passwords are read or stored")
    if args.boot_config:
        boot_prepare(args.boot_config)
        return
    if not args.rollback:
        if not args.robot_ip:
            parser.error("--robot-ip is required")
        ipaddress.IPv4Address(args.robot_ip)
    if args.rollback:
        with setup_lock():
            require_no_bridge()
            rollback(args.rollback)
        print("Restored prior FCI network scheduling")
    elif args.apply:
        with setup_lock():
            require_no_bridge()
            state = (
                discover_local(args.robot_ip)
                if args.local_discovery
                else discover(args.bridge.resolve(), args.robot_ip)
            )
            folder = apply(state)
        print(
            f"Prepared FIFO {os.sched_get_priority_max(os.SCHED_FIFO)}; backup: {folder or 'already configured'}"
        )
    else:
        state = (
            discover_local(args.robot_ip)
            if args.local_discovery
            else discover(args.bridge.resolve(), args.robot_ip)
        )
        print(json.dumps(state, indent=2))
        if args.check:
            priority = os.sched_get_priority_max(os.SCHED_FIFO)
            if any(
                (t["policy"], t["priority"]) != (os.SCHED_FIFO, priority)
                for t in state["threads"]
            ):
                raise RuntimeError("Run sudo preparation before enabling motion")
        else:
            print("Read-only inspection; use --apply with sudo to prepare")


if __name__ == "__main__":
    main()
