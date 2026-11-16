# Copyright 2026 The RPent Authors. Apache-2.0.
"""Offline Unix-socket protocol tests for the pi0.5 bridge client."""

import json

import pytest

from pi05_control.python.bridge_client import BridgeClient, BridgeError


class _FakeSocket:
    def __init__(self, reply, requests):
        self.reply = json.dumps(reply).encode() + b"\n"
        self.requests = requests

    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False

    def settimeout(self, timeout):
        self.timeout = timeout

    def connect(self, path):
        self.path = path

    def sendall(self, wire):
        self.requests.append(json.loads(wire.rstrip(b"\n")))

    def recv(self, size):
        reply, self.reply = self.reply, b""
        return reply


def _socket_factory(monkeypatch, replies, requests):
    reply_iter = iter(replies)
    monkeypatch.setattr(
        "pi05_control.python.bridge_client.socket.socket",
        lambda *args, **kwargs: _FakeSocket(next(reply_iter), requests),
    )


def test_claim_command_and_stop_preserve_session_and_sequence(monkeypatch):
    state = {
        "ok": True,
        "session": "test-session",
        "last_sequence": 4,
        "q": [0.0] * 7,
        "dq": [0.0] * 7,
        "O_T_EE": [1, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 1],
        "state_sequence": 7,
        "gripper_width": 0.085,
    }
    requests = []
    _socket_factory(
        monkeypatch,
        [state, {"ok": True}, {"ok": True, "sequence": 5}, {"ok": True}],
        requests,
    )
    client = BridgeClient("/tmp/bridge.sock")

    client.claim()
    client.command(q_target=[0.1] * 7, gripper_width=0.02, state_sequence=7)
    client.stop()

    assert [request["op"] for request in requests] == [
        "state",
        "claim",
        "command",
        "stop",
    ]
    assert requests[1]["session"] == "test-session"
    assert requests[2]["sequence"] == 5
    assert requests[2]["q_target"] == [0.1] * 7
    assert requests[3]["controller_id"] == client.controller_id


def test_rejected_command_does_not_consume_sequence(monkeypatch):
    requests = []
    _socket_factory(
        monkeypatch, [{"ok": False, "error": "stale robot state"}], requests
    )
    client = BridgeClient("/tmp/bridge.sock")
    client.session = "test-session"
    client.sequence = 8

    with pytest.raises(BridgeError, match="stale robot state"):
        client.command(q_target=[0.0] * 7, gripper_width=0.01, state_sequence=2)

    assert client.sequence == 8
    assert requests[0]["sequence"] == 9


def test_hold_shares_sequence_with_commands(monkeypatch):
    requests = []
    _socket_factory(
        monkeypatch,
        [{"ok": True, "sequence": 5}, {"ok": True, "sequence": 6}],
        requests,
    )
    client = BridgeClient("/tmp/bridge.sock")
    client.session = "test-session"
    client.sequence = 4

    client.hold(state_sequence=10)
    client.command(q_target=[0.1] * 7, gripper_width=0.02, state_sequence=11)

    assert [request["op"] for request in requests] == ["hold", "command"]
    assert [request["sequence"] for request in requests] == [5, 6]
    assert requests[0]["session"] == "test-session"
    assert requests[0]["state_sequence"] == 10
    assert "q_target" not in requests[0]


def test_rejected_hold_does_not_consume_sequence(monkeypatch):
    requests = []
    _socket_factory(
        monkeypatch, [{"ok": False, "error": "stale robot state"}], requests
    )
    client = BridgeClient("/tmp/bridge.sock")
    client.session = "test-session"
    client.sequence = 8

    with pytest.raises(BridgeError, match="stale robot state"):
        client.hold(state_sequence=2)

    assert client.sequence == 8


def test_unclaimed_hold_does_not_send_a_request(monkeypatch):
    requests = []
    _socket_factory(monkeypatch, [], requests)
    client = BridgeClient("/tmp/bridge.sock")

    with pytest.raises(BridgeError, match="claimed"):
        client.hold(state_sequence=1)

    assert requests == []


@pytest.mark.parametrize("operation", ["command", "hold"])
@pytest.mark.parametrize(
    "reply", [{"ok": True}, {"ok": True, "sequence": 9}, {"ok": True, "sequence": True}]
)
def test_wrong_ack_stops_further_control_requests(monkeypatch, operation, reply):
    requests = []
    _socket_factory(monkeypatch, [reply, {"ok": True}], requests)
    client = BridgeClient("/tmp/bridge.sock")
    client.session = "test-session"
    kwargs = {"state_sequence": 11}
    if operation == "command":
        kwargs.update(q_target=[0.0] * 7, gripper_width=0.085)
    with pytest.raises(BridgeError, match="ACK sequence mismatch"):
        getattr(client, operation)(**kwargs)
    with pytest.raises(BridgeError, match="sequence is uncertain"):
        client.hold(state_sequence=12)
    assert len(requests) == 1
    client.stop()
    assert requests[-1]["op"] == "stop"


def test_nonfinite_control_is_not_serialized(monkeypatch):
    requests = []
    _socket_factory(monkeypatch, [{"ok": True}], requests)
    client = BridgeClient("/tmp/bridge.sock")
    client.session = "test-session"
    with pytest.raises(ValueError):
        client.command(
            q_target=[float("nan")] * 7, gripper_width=0.085, state_sequence=11
        )
    assert requests == []
