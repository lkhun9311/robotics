# SPDX-License-Identifier: Apache-2.0
"""A manager_fixture killed with SIGKILL loses no record of a message it sent (v5 D17, R2-11).

The test is the controller: it listens on a SEQPACKET socket in a temporary directory, answers the
fixture's Arm with a confirming Status and keeps progressing, so the fixture issues a permit and
renews it once per Status.
The fixture's hidden kill hook (environment MANAGER_FIXTURE_KILL_AT=<point>:<n>) sends it SIGKILL
at the n-th permit: before its permit_issued record is written, between the write and the send,
or after the send.
For n = 1..20 at each point: every Permit the peer received has its permit_issued record, the
records show exactly where the kill hit, and the trace has at most one partial line (the last).
Every child is reaped inside its run.
A missing binary fails the test: a skip is never a pass.
"""
import json
import os
import signal
import socket
import struct
import subprocess
import time

import pytest

from oracle.bpath_schema import load_stream

HEADER = struct.Struct("<IHHQQQIIQ")
MAGIC = 0x50494D52
HELLO, ARM, PERMIT, REVOKE, TRAJECTORY, STATUS = range(1, 7)
ARM_PAYLOAD = struct.Struct("<QQQqQ")
PERMIT_PAYLOAD = struct.Struct("<QQQq")
STATUS_PAYLOAD = struct.Struct("<q3Q4Q6d6dQQq7QIIHHBBBB6BH")
HOLDING = 2
ARMED = 2
FORWARDED = 1000
RUNS = 20


def _binary() -> str:
    path = os.environ.get("MANAGER_FIXTURE_BIN")
    if not path:
        pytest.fail("MANAGER_FIXTURE_BIN is not set; this test must run, not skip")
    return path


def _status(hello, seq, arm, progress):
    now = time.monotonic_ns()
    adopted = (arm[0], arm[1], arm[2]) if arm else (0, 0, 0)
    request = arm[4] if arm else 0
    zeros = [0.0] * 6
    payload = STATUS_PAYLOAD.pack(
        now, *adopted, FORWARDED if arm else 0, request, progress, 0, *zeros, *zeros,
        FORWARDED if arm else 0, 0, now - 1_000_000, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        HOLDING if arm else 0, 0, ARMED if arm else 0, 0, 0, 0, 0, 0, 0, 0, 0)
    header = HEADER.pack(MAGIC, 1, STATUS, hello[0], hello[1], seq, len(payload), 0, now)
    return header + payload


def _run(tmp_path, point, n):
    """One fixture run killed at `point` for the n-th permit; returns (permits, trace path)."""
    work = tmp_path / f"{point}-{n}"
    work.mkdir()
    path = work / "s"
    trace = work / "m.jsonl"
    server = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    server.bind(str(path))
    server.listen(1)
    server.settimeout(5)
    env = dict(os.environ, MANAGER_FIXTURE_KILL_AT=f"{point}:{n}")
    proc = subprocess.Popen(
        [_binary(), "--ipc", str(path), "--scenario", "normal", "--trace", str(trace),
         "--target", "0.3,0,0,0,0,0", "--duration-ms", "20000"], env=env)
    conn = None
    permits = []
    try:
        conn, _ = server.accept()
        conn.setblocking(False)
        hello = None
        arm = None
        seq = 0
        progress = 1
        deadline = time.monotonic() + 15
        last_status = 0.0
        closed = False
        while not closed and time.monotonic() < deadline:
            while True:
                try:
                    data = conn.recv(65536)
                except BlockingIOError:
                    break
                if not data:
                    closed = True
                    break
                magic, _, kind, manager, link_session, msg_seq, _, _, _ = HEADER.unpack_from(data)
                assert magic == MAGIC
                body = data[HEADER.size:]
                if kind == HELLO:
                    hello = (manager, link_session)
                elif kind == ARM:
                    arm = ARM_PAYLOAD.unpack_from(body)
                elif kind == PERMIT:
                    permits.append((link_session, msg_seq, *PERMIT_PAYLOAD.unpack_from(body)))
            if closed:
                break
            if hello and time.monotonic() - last_status >= 0.005:
                seq += 1
                progress += 1
                try:
                    conn.send(_status(hello, seq, arm, progress))
                except (BrokenPipeError, ConnectionResetError):
                    closed = True
                last_status = time.monotonic()
            time.sleep(0.001)
        code = proc.wait(timeout=5)
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
        if conn is not None:
            conn.close()
        server.close()
    assert closed, f"{point}:{n}: the fixture never closed the link"
    assert code == -signal.SIGKILL, f"{point}:{n}: exit {code}"
    return permits, trace


def _check(point, n, permits, trace):
    text = trace.read_text(encoding="utf-8")
    lines = text.split("\n")
    # Only the last line may be partial: every line before it parses.
    for number, line in enumerate(lines[:-1], start=1):
        json.loads(line)
    partial = 0 if lines[-1] == "" else 1
    assert partial <= 1
    result = load_stream(trace, "manager")
    assert result.status == "incomplete", (point, n, result.error)
    issued = [r for r in result.records if r["kind"] == "permit_issued"]
    by_attempt = {(r["link_session"], r["msg_seq"]): r for r in issued}
    for link_session, msg_seq, manager, session, generation, expires in permits:
        record = by_attempt.get((link_session, msg_seq))
        assert record is not None, f"{point}:{n}: permit msg_seq {msg_seq} has no record"
        assert (record["manager"], record["session"], record["generation"],
                record["expires_ns"]) == (manager, session, generation, expires)
    # Where the kill hit: the n-th permit was not yet recorded, recorded and not sent, or sent.
    want_records, want_sent = {"before_write": (n - 1, n - 1), "after_write": (n, n - 1),
                               "after_send": (n, n)}[point]
    assert (len(issued), len(permits)) == (want_records, want_sent), (point, n)


@pytest.mark.parametrize("point", ["before_write", "after_write", "after_send"])
def test_sigkill_loses_no_sent_permit_record(tmp_path, point):
    for n in range(1, RUNS + 1):
        permits, trace = _run(tmp_path, point, n)
        _check(point, n, permits, trace)
