# Copyright 2026 The RPent Authors.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Subprocess tests for closure ownership, heartbeat, failure and cleanup."""

import importlib
import json
import sys
import time
from pathlib import Path

import pytest


@pytest.fixture
def module(monkeypatch):
    monkeypatch.syspath_prepend(
        str(Path(__file__).resolve().parents[3] / "calibration_tools")
    )
    return importlib.import_module("gripper_hold")


@pytest.fixture
def fake_tool(tmp_path):
    events = tmp_path / "events.jsonl"
    tool = tmp_path / "fake_tool"
    tool.write_text(
        f"#!{sys.executable}\n"
        + """
import sys,json,time
from pathlib import Path
scenario=sys.argv[-1]
events=Path(EVENTS)
status=dict(activated=True,goto_requested=False,status=3,object_detection=3,
            fault=0,requested_position=0,position=0)
count=0
startup_reads=0
for line in sys.stdin:
    req=json.loads(line)
    with events.open('a') as f:f.write(json.dumps(req)+'\\n')
    op=req['op']
    if scenario=='reconnect' and op=='status' and not status['goto_requested']:
        startup_reads+=1
        status['fault']=9 if startup_reads<3 else 0
    if op=='move':
        status.update(goto_requested=True,requested_position=req['position'],position=req['position'])
        if scenario=='object':status['object_detection']=2
    elif op=='stop':status['goto_requested']=False
    elif op=='status' and status['goto_requested']:
        count+=1
        if count>=5:
            if scenario=='drift':status['position']-=10
            if scenario=='fault':status['fault']=9
            if scenario=='stale':time.sleep(.7)
    if scenario=='inactive':status.update(activated=False,status=0)
    print(json.dumps(status),flush=True)
""".replace("EVENTS", repr(str(events)))
    )
    tool.chmod(0o755)
    return tool, events


def settings(scenario):
    return {"device": scenario, "position": 227, "speed": 64, "force": 64}


def test_hold_sends_one_close_and_monitors_while_waiting(module, fake_tool, tmp_path):
    tool, events = fake_tool
    with module.GripperHold(tool, settings("normal"), tmp_path) as hold:
        feedback = hold.check()
        assert feedback["position"] == 227
        time.sleep(0.22)
        assert hold.check()["host_monotonic_s"] > feedback["host_monotonic_s"]
        assert not hold._stop.is_set()
    requests = [json.loads(line) for line in events.read_text().splitlines()]
    assert len([r for r in requests if r["op"] == "move"]) == 1
    assert requests[-1]["op"] == "stop"
    assert sum(r["op"] == "status" for r in requests) >= 5
    assert not hold._thread.is_alive()


@pytest.mark.parametrize("scenario", ["drift", "fault", "stale"])
def test_failure_latches_and_does_not_reclose(module, fake_tool, tmp_path, scenario):
    tool, events = fake_tool
    with pytest.raises(ValueError, match="Gripper hold failed"):
        with module.GripperHold(tool, settings(scenario), tmp_path) as hold:
            deadline = time.monotonic() + 2
            while hold._error is None and time.monotonic() < deadline:
                time.sleep(0.02)
            assert hold._error is not None
            hold.check()
    requests = [json.loads(line) for line in events.read_text().splitlines()]
    assert len([r for r in requests if r["op"] == "move"]) == 1
    assert any(r["op"] == "stop" for r in requests)
    assert not hold._thread.is_alive()


@pytest.mark.parametrize("scenario", ["object", "inactive"])
def test_startup_rejects_obstruction_or_inactive_device(
    module, fake_tool, tmp_path, scenario
):
    tool, events = fake_tool
    with pytest.raises(ValueError, match="Gripper hold failed"):
        with module.GripperHold(tool, settings(scenario), tmp_path):
            pytest.fail("Capture must not start without verified closure")
    requests = [json.loads(line) for line in events.read_text().splitlines()]
    assert not any(r["op"] in ("activate", "reset", "open") for r in requests)
    if scenario == "inactive":
        assert not any(r["op"] == "move" for r in requests)
    else:
        assert requests[-1]["op"] == "stop"


def test_interrupt_stops_without_opening(module, fake_tool, tmp_path):
    tool, events = fake_tool
    with pytest.raises(KeyboardInterrupt):
        with module.GripperHold(tool, settings("normal"), tmp_path) as hold:
            raise KeyboardInterrupt
    requests = [json.loads(line) for line in events.read_text().splitlines()]
    assert requests[-1]["op"] == "stop"
    assert not any(r.get("position") == 0 for r in requests)
    assert not hold._thread.is_alive()


def test_invalid_profile_fails_before_process_start(module, tmp_path):
    p = tmp_path / "profile.json"
    p.write_text(
        json.dumps(
            {
                "gripper_type": "robotiq_2f85",
                "gripper_device": "test",
                "robotiq_closed_position": None,
                "gripper_speed": 64,
                "gripper_force": 64,
            }
        )
    )
    with pytest.raises(ValueError, match="register position"):
        module.load_settings(p)


def test_idle_prompt_aborts_on_lost_closure(module, fake_tool, tmp_path, monkeypatch):
    """An operator need not press Enter to discover that holding has failed."""
    import os

    tool, _ = fake_tool
    read_fd, write_fd = os.pipe()
    try:
        with os.fdopen(read_fd) as stdin:
            monkeypatch.setattr(module.sys, "stdin", stdin)
            with pytest.raises(ValueError, match="Gripper hold failed"):
                with module.GripperHold(tool, settings("drift"), tmp_path) as hold:
                    hold.prompt("Waiting for contact: ")
    finally:
        os.close(write_fd)


def test_transient_communication_fault_clears_by_status_only(
    module, fake_tool, tmp_path
):
    tool, events = fake_tool
    with module.GripperHold(tool, settings("reconnect"), tmp_path) as hold:
        assert hold.check()["fault"] == 0
    requests = [json.loads(line) for line in events.read_text().splitlines()]
    assert [r["op"] for r in requests[:4]] == ["status", "status", "status", "move"]
    assert not any(r["op"] in ("activate", "reset") for r in requests)


def test_not_ready_error_contains_actual_registers(module):
    with pytest.raises(ValueError, match=r"gSTA=0, gFLT=0, gPO=3"):
        module.ready({"activated": True, "status": 0, "fault": 0, "position": 3})


@pytest.mark.parametrize(
    "scenario,outcome", [("inactive", "not_commanded"), ("object", "confirmed")]
)
def test_failure_stop_outcome_uses_command_and_cleanup_evidence(
    module, fake_tool, tmp_path, scenario, outcome
):
    tool, _ = fake_tool
    guard = module.GripperHold(tool, settings(scenario), tmp_path)
    with pytest.raises(ValueError):
        with guard:
            pytest.fail("Must fail startup")
    assert guard.stop_outcome() == outcome


def test_stop_outcome_never_masks_cleanup_errors(module, tmp_path):
    guard = module.GripperHold(tmp_path / "unused", settings("unused"), tmp_path)
    guard.motion_command_attempted = True
    assert guard.stop_outcome() == "unconfirmed"
    guard.stop_confirmed = True
    assert guard.stop_outcome() == "confirmed"
    guard.cleanup_error = "helper did not exit"
    assert guard.stop_outcome() == "unconfirmed"
