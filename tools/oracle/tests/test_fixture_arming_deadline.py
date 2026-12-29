# SPDX-License-Identifier: Apache-2.0
"""A controller that goes silent after the Arm fails the fixture's arming at hold_until (#51).

The test is the controller: it listens on a SEQPACKET socket in a temporary directory, sends one
idle Status after the Hello, receives the Arm, and then stays connected without another Status.
The fixture must end with scenario_failed reason arming_timeout:not_confirmed once the Arm's
hold_until (1 s after it) has passed, not with the generic timeout of the scenario.
A missing binary fails the test: a skip is never a pass.
"""
import json
import os
import socket
import struct
import subprocess
import time

import pytest

HEADER = struct.Struct("<IHHQQQIIQ")
MAGIC = 0x50494D52
VERSION = 2
HELLO, ARM, STATUS = 1, 2, 6
ARM_PAYLOAD = struct.Struct("<QQQqQ")
STATUS_PAYLOAD = struct.Struct("<q3Q4Q6d6dQQq11QIIHHBBBB6BBB")
EXIT_FAILED = 1


def _binary() -> str:
    path = os.environ.get("MANAGER_FIXTURE_BIN")
    if not path:
        pytest.fail("MANAGER_FIXTURE_BIN is not set; this test must run, not skip")
    return path


def _idle_status(hello, seq):
    """An idle controller with fresh HAL feedback (sampled 1 ms ago)."""
    now = time.monotonic_ns()
    zeros = [0.0] * 6
    payload = STATUS_PAYLOAD.pack(
        now, 0, 0, 0, 0, 0, 0, 0, *zeros, *zeros, 0, 0, now - 1_000_000,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    header = HEADER.pack(MAGIC, VERSION, STATUS, hello[0], hello[1], seq, len(payload), 0, now)
    return header + payload


def _receive(conn, until):
    """Every datagram until `until` (monotonic seconds) or until the peer closes."""
    out, closed = [], False
    while time.monotonic() < until:
        try:
            data = conn.recv(65536)
        except BlockingIOError:
            time.sleep(0.001)
            continue
        if not data:
            closed = True
            break
        out.append(data)
    return out, closed


def test_silent_controller_fails_arming_at_hold_until(tmp_path):
    path = tmp_path / "s"
    trace = tmp_path / "m.jsonl"
    server = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    server.bind(str(path))
    server.listen(1)
    server.settimeout(5)
    proc = subprocess.Popen(
        [_binary(), "--ipc", str(path), "--scenario", "normal", "--trace", str(trace),
         "--target", "0.3,0,0,0,0,0", "--duration-ms", "5000"])
    conn = None
    try:
        conn, _ = server.accept()
        conn.setblocking(False)
        hello = arm = None
        start = time.monotonic()
        while (hello is None or arm is None) and time.monotonic() < start + 3:
            got, closed = _receive(conn, time.monotonic() + 0.01)
            assert not closed, "the fixture closed the link before arming"
            for data in got:
                _, _, kind, manager, link_session, _, _, _, _ = HEADER.unpack_from(data)
                if kind == HELLO:
                    hello = (manager, link_session)
                    conn.send(_idle_status(hello, 1))
                elif kind == ARM:
                    arm = ARM_PAYLOAD.unpack_from(data[HEADER.size:])
                    armed_at = time.monotonic()
        assert arm is not None, "INCONCLUSIVE: the fixture never sent an Arm"
        # Silent from here on, the link kept open.
        code = proc.wait(timeout=8)
        ended = time.monotonic()
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
        if conn is not None:
            conn.close()
        server.close()
    records = [json.loads(line) for line in trace.read_text(encoding="utf-8").splitlines()]
    failed = [r for r in records if r["kind"] == "scenario_failed"]
    assert [r["reason"] for r in failed] == ["arming_timeout:not_confirmed"], failed
    assert code == EXIT_FAILED
    # hold_until is 1 s after the Arm; the fixture steps every 5 ms or so.
    hold_until_ns = arm[3]
    assert failed[0]["t_ns"] >= hold_until_ns
    assert failed[0]["t_ns"] - hold_until_ns < 200_000_000, failed[0]
    assert ended - armed_at < 3, f"ended {ended - armed_at:.2f}s after the Arm"
