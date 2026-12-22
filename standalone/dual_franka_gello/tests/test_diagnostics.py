# Copyright 2026 The RPent Authors.
# SPDX-License-Identifier: Apache-2.0
"""Offline probe ownership, bounded history and real mock-daemon trace export."""

import io
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import pytest
from dual_franka_gello.diagnostics import HostRecorder, KernelRecorder, thread_sample

from standalone.dual_franka_gello.tests.test_daemon_socket import (
    BINARY,
    command,
    state,
    stop,
)

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from record_fci_kernel import TraceInstance  # noqa: E402


def test_thread_identity_and_schedstat_missing_are_not_zero(tmp_path):
    task = tmp_path / "123"
    task.mkdir()
    fields = ["S"] + ["0"] * 49
    fields[19], fields[36], fields[37], fields[38] = "500", "4", "99", "1"
    (task / "stat").write_text("123 (name with ) spaces) " + " ".join(fields))
    record = thread_sample(task)
    assert record["comm"] == "name with ) spaces"
    assert (
        record["start_ticks"],
        record["cpu"],
        record["rt_priority"],
        record["policy"],
    ) == (500, 4, 99, 1)
    assert record["schedstat"] is None
    (task / "schedstat").write_text("100000 4000000 10")
    assert thread_sample(task)["schedstat"] == [100000, 4000000, 10]


def test_host_recorder_lifecycle_and_disappearing_process(tmp_path):
    recorder = HostRecorder(tmp_path / "host.jsonl", [], [])
    recorder.add_process("test", os.getpid())
    recorder.add_process("gone", 999999999)
    recorder.start()
    time.sleep(0.3)
    recorder.close()
    records = [json.loads(line) for line in recorder.output.read_text().splitlines()]
    assert records[0]["clock"] == "CLOCK_MONOTONIC"
    samples = [r for r in records if r["type"] == "host"]
    assert samples and samples[-1]["processes"]["gone"]["threads"] == []
    assert any(
        t["tid"] == os.getpid() for t in samples[-1]["processes"]["test"]["threads"]
    )
    assert all(r["end_mono_s"] >= r["begin_mono_s"] for r in samples)
    assert not recorder.thread.is_alive()


@pytest.mark.skipif(not BINARY.exists(), reason="build daemon first")
def test_mock_callback_trace_export_and_clock_pairing(tmp_path):
    endpoint = tmp_path / "arm.sock"
    trace = tmp_path / "timing.jsonl"
    with (tmp_path / "daemon.log").open("w") as log:
        process = subprocess.Popen(
            command(endpoint) + ["--timing-log", str(trace)], stdout=log, stderr=log
        )
        try:
            deadline = time.monotonic() + 3
            while not endpoint.exists():
                assert process.poll() is None
                assert time.monotonic() < deadline
                time.sleep(0.01)
            state(endpoint)
            time.sleep(0.05)
        finally:
            stop(process)
    records = [json.loads(line) for line in trace.read_text().splitlines()]
    assert records[0]["mock"] is True
    assert records[0]["schema"] == 2
    assert records[0]["boundary_margin_rad"] == 0.05
    assert records[0]["control_tid"] > 0
    assert records[0]["retained_samples"] == len(records) - 1
    samples = records[1:]
    assert len(samples) > 5
    for sample in samples:
        for key in (
            "q",
            "dq",
            "q_target",
            "q_reference",
            "dq_reference",
            "dq_feedforward",
            "tau_command",
        ):
            assert len(sample[key]) == 7
    assert all(s["exit_mono_s"] >= s["enter_mono_s"] > 0 for s in samples)
    assert all(
        s["robot_time_ms"] == 0 for s in samples
    )  # Never fabricate robot time in mock.
    assert all(a["sequence"] < b["sequence"] for a, b in zip(samples, samples[1:]))


@pytest.fixture
def fake_tracefs(tmp_path, monkeypatch):
    root = tmp_path / "tracing"
    (root / "instances").mkdir(parents=True)
    (root / "tracing_on").write_text("global-untouched")
    real_mkdir, real_rmdir = Path.mkdir, Path.rmdir

    def mkdir(path, *args, **kwargs):
        real_mkdir(path, *args, **kwargs)
        if path.parent == root / "instances":
            (path / "options").mkdir()
            for event in (
                "sched/sched_switch",
                "sched/sched_wakeup",
                "irq/softirq_raise",
                "irq/softirq_entry",
                "irq/softirq_exit",
                "net/net_dev_queue",
            ):
                directory = path / "events" / event
                directory.mkdir(parents=True)
                (directory / "enable").write_text("0")
            (path / "per_cpu/cpu0").mkdir(parents=True)
            (path / "per_cpu/cpu0/stats").write_text("overrun: 7\n")
            (path / "trace").write_text("fake sched_switch entry\n")

    def rmdir(path):
        if path.parent == root / "instances":
            shutil.rmtree(path)
        else:
            real_rmdir(path)

    monkeypatch.setattr(Path, "mkdir", mkdir)
    monkeypatch.setattr(Path, "rmdir", rmdir)
    return root


def test_kernel_instance_filters_freeze_and_ownership(fake_tracefs):
    trace = TraceInstance(fake_tracefs, ["test0"])
    metadata = trace.start()
    assert "sched/sched_switch" in metadata["events"]
    assert "net/net_dev_xmit" in metadata["unavailable"]
    assert (
        trace.path / "events/net/net_dev_queue/filter"
    ).read_text() == 'name == "test0"'
    assert (trace.path / "trace_clock").read_text() == "mono"
    trace.freeze()
    assert (trace.path / "tracing_on").read_text() == "0"
    output = io.StringIO()
    trace.dump(output)
    assert "overrun: 7" in output.getvalue() and "sched_switch" in output.getvalue()
    trace.close()
    assert not trace.path.exists()
    assert (fake_tracefs / "tracing_on").read_text() == "global-untouched"


def test_kernel_helper_freezes_on_eof_and_reaps(tmp_path, monkeypatch):
    real_popen = subprocess.Popen
    script = (
        'import sys; print(\'READY {"clock":"mono"}\', file=sys.stderr, flush=True); '
        'sys.stdin.read(); print("captured sched_switch")'
    )
    monkeypatch.setattr(
        subprocess,
        "Popen",
        lambda command, **kw: real_popen([sys.executable, "-c", script], **kw),
    )
    recorder = KernelRecorder(tmp_path, ["test0"])
    recorder.start()
    process = recorder.process
    recorder.freeze()
    recorder.close()
    assert process.returncode == 0
    assert "captured sched_switch" in (tmp_path / "kernel.trace").read_text()
    assert json.loads((tmp_path / "kernel.metadata.json").read_text())["exit_code"] == 0


def test_kernel_setup_failure_cleans_partial_instance(fake_tracefs, monkeypatch):
    trace = TraceInstance(fake_tracefs, ["test0"])
    original = trace.event

    def missing_scheduler(name, *args, **kwargs):
        if name == "sched/sched_wakeup":
            (trace.path / "events/sched/sched_wakeup/enable").unlink()
        return original(name, *args, **kwargs)

    monkeypatch.setattr(trace, "event", missing_scheduler)
    with pytest.raises(RuntimeError, match="required tracepoint"):
        try:
            trace.start()
        finally:
            trace.close()
    assert not trace.path.exists()
    assert (fake_tracefs / "tracing_on").read_text() == "global-untouched"
