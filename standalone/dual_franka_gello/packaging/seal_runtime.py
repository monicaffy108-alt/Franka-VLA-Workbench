#!/usr/bin/env python3
# Copyright 2026 The RPent Authors. SPDX-License-Identifier: Apache-2.0
"""Seal a validated runtime tree with per-file checksums and a gzip archive."""

import argparse
import hashlib
import tarfile
from pathlib import Path

EXCLUDED = {"__pycache__", ".pytest_cache", ".ruff_cache"}


def keep(path):
    return not EXCLUDED.intersection(path.parts) and path.suffix not in {".pyc", ".pyo"}


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output exists; choose a fresh filename")
    files = sorted(
        p
        for p in args.root.rglob("*")
        if p.is_file() and keep(p.relative_to(args.root)) and p.name != "SHA256SUMS"
    )
    (args.root / "SHA256SUMS").write_text(
        "".join(f"{digest(p)}  {p.relative_to(args.root)}\n" for p in files)
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)

    def member_filter(member):
        return member if keep(Path(member.name)) else None

    with tarfile.open(args.output, "w:gz", compresslevel=6) as archive:
        archive.add(args.root, arcname="dual-franka-gello", filter=member_filter)
    args.output.with_name(args.output.name + ".sha256").write_text(
        f"{digest(args.output)}  {args.output.name}\n"
    )
    print(
        f"{len(files)} checksummed files; {args.output.stat().st_size / 1024**2:.1f} MiB: {args.output}"
    )


if __name__ == "__main__":
    main()
