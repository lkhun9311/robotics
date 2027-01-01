# SPDX-License-Identifier: Apache-2.0
"""A manager_fixture killed with SIGKILL loses no record of a message it sent (v5 D17, R2-11).

The test is the controller: it listens on a SEQPACKET socket in a temporary directory, answers the
fixture's Arm with a confirming Status and keeps progressing, so the fixture issues a permit and
renews it once per Status.
The fixture's hidden kill hook (environment MANAGER_FIXTURE_KILL_AT=<point>:<n>) sends it SIGKILL
at the n-th permit: before its permit_issued record is written, between the write and the send,
or after the send.
A third field, <point>:<n>:<lease_ms>, sets the lease: renewals must not stop because a loaded
host stalled one side past the contract's 48 ms lease, since that is not what is tested here.
For n = 1..20 at each point: every Permit the peer received has its permit_issued record, the
records show exactly where the kill hit, and the trace has at most one partial line (the last).
Every child is reaped inside its run.
A missing binary fails the test: a skip is never a pass.
"""
import array
import fcntl
import json
import os
import signal
import socket
import struct
import subprocess
import sys
import termios
import time

import pytest

from oracle.bpath_schema import load_stream

HEADER = struct.Struct("<IHHQQQIIQ")
MAGIC = 0x50494D52
HELLO, ARM, PERMIT, REVOKE, TRAJECTORY, STATUS = range(1, 7)
ARM_PAYLOAD = struct.Struct("<QQQqQ")
PERMIT_PAYLOAD = struct.Struct("<QQQq")
STATUS_PAYLOAD = struct.Struct("<q3Q4Q6d6dQQq8QIIHHBBBB6BBB")
HOLDING = 2
ARMED = 2
FORWARDED = 1000
RUNS = 20
# Longer than the contract's 48 ms lease: a stall a loaded host can give either process.
PAUSE = 0.2
# How long the fixture goes on renewing here, longer than a whole run, so no stall ends the renewals.
LEASE_MS = 60_000
# What every permit it sends still lasts: the contract's lease.
CONTRACT_LEASE_NS = 48_000_000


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
        FORWARDED if arm else 0, 0, now - 1_000_000, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        HOLDING if arm else 0, 0, ARMED if arm else 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    header = HEADER.pack(MAGIC, 1, STATUS, hello[0], hello[1], seq, len(payload), 0, now)
    return header + payload


def _receive(conn):
    """Every datagram waiting on the non-blocking `conn`, and whether the peer has closed.

    A peer that dies with our statuses still unread resets our end, and recv reports the reset
    once, ahead of the datagrams the peer sent before it died.
    Reading on past it collects those datagrams and then the end of the link.
    """
    datagrams = []
    while True:
        try:
            data = conn.recv(65536)
        except BlockingIOError:
            return datagrams, False
        except ConnectionResetError:
            continue
        if not data:
            return datagrams, True
        datagrams.append(data)


def test_receive_keeps_reading_past_a_reset_to_the_end():
    ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    try:
        ours.setblocking(False)
        theirs.send(b"permit")
        # A status the peer never read makes its close reset our end.
        ours.send(b"status")
        theirs.close()
        assert _receive(ours) == ([b"permit"], True)
    finally:
        ours.close()
        theirs.close()


def _sleeps(pid):
    """How many times process `pid` has gone to sleep by itself."""
    with open(f"/proc/{pid}/status", encoding="ascii") as f:
        return next(int(line.split()[1]) for line in f if line.startswith("voluntary_ctxt_switches"))


def _unread(conn):
    """True while the fixture has not read everything sent on `conn`."""
    left = array.array("i", [0])
    fcntl.ioctl(conn, termios.TIOCOUTQ, left)
    return left[0] != 0


def _wait_until_acted(conn, pid):
    """Return once the fixture has read every status sent on `conn` and then run a whole step.

    The fixture sleeps only in its receive, so its second sleep after the queue is empty comes
    after a step on what it read, however long the host holds it back.
    """
    deadline = time.monotonic() + 5
    while _unread(conn):
        assert time.monotonic() < deadline, "the fixture never read the status"
        time.sleep(0.001)
    base = _sleeps(pid)
    while _sleeps(pid) < base + 2:
        assert time.monotonic() < deadline, "the fixture never stepped on the status"
        time.sleep(0.001)


def _run(tmp_path, point, n, pause_after=None, stop_first=False, fill_after=None):
    """One fixture run killed at `point` for the n-th permit; returns (permits, trace path).

    With `pause_after`, the test sends no status for PAUSE seconds once that many permits came.
    With `stop_first`, the fixture is stopped for PAUSE seconds with only the first status queued.
    With `fill_after`, it is stopped once that many permits came, until its status queue is full.
    """
    work = tmp_path / f"{point}-{n}"
    work.mkdir()
    path = work / "s"
    trace = work / "m.jsonl"
    server = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    server.bind(str(path))
    server.listen(1)
    server.settimeout(5)
    env = dict(os.environ, MANAGER_FIXTURE_KILL_AT=f"{point}:{n}:{LEASE_MS}")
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
        sending = True
        paused = False
        quiet_until = 0.0
        stopped = filled = False
        while not closed and time.monotonic() < deadline:
            datagrams, closed = _receive(conn)
            for data in datagrams:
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
            if not paused and pause_after is not None and len(permits) >= pause_after:
                paused = True
                quiet_until = time.monotonic() + PAUSE
            if time.monotonic() < quiet_until:
                time.sleep(0.001)
                continue
            if fill_after is not None and not stopped:
                if len(permits) >= fill_after:
                    os.kill(proc.pid, signal.SIGSTOP)
                    stopped = True
                elif hello and _unread(conn):
                    time.sleep(0.001)
                    continue
            if stop_first and hello and seq == 0:
                # The fixture wakes to one status, PAUSE old, as after a host stall between
                # its reading that status and acting on it.
                os.kill(proc.pid, signal.SIGSTOP)
                seq += 1
                progress += 1
                conn.send(_status(hello, seq, arm, progress))
                time.sleep(PAUSE)
                os.kill(proc.pid, signal.SIGCONT)
                # No newer status until the fixture has provably acted on that one.
                _wait_until_acted(conn, proc.pid)
                continue
            if sending and hello and time.monotonic() - last_status >= 0.005:
                seq += 1
                progress += 1
                try:
                    conn.send(_status(hello, seq, arm, progress))
                except BlockingIOError:
                    # The fixture is behind and its queue is full, so this status is dropped.
                    filled = filled or stopped
                    os.kill(proc.pid, signal.SIGCONT)
                except (BrokenPipeError, ConnectionResetError):
                    # The peer is gone, but what it sent before is still queued here.
                    sending = False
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
    assert fill_after is None or filled, f"{point}:{n}: the status queue never filled"
    return permits, trace


def _completion(text):
    """`text` with every open string, literal, number, member and container closed, or None.

    Each completion only finishes what `text` opened, so the result parses only if `text` is a
    prefix of a JSON object.
    """
    stack, in_string, escape, hex_left, last, key = [], False, False, 0, "", False
    for ch in text:
        if in_string:
            if hex_left:
                hex_left -= 1
            elif escape:
                escape = False
                hex_left = 4 if ch == "u" else 0
            elif ch == "\\":
                escape = True
            elif ch == '"':
                in_string, last = False, '"'
            continue
        if ch.isspace():
            continue
        if ch == '"':
            in_string = True
            key = bool(stack) and stack[-1] == "{" and last in "{,"
            continue
        if ch in "{[":
            stack.append(ch)
        elif ch in "}]":
            if not stack:
                return None
            stack.pop()
        last = ch
    tail = ""
    if in_string:
        tail = "0" * hex_left if hex_left else ("n" if escape else "")
        tail += '"'
        last = '"'
    word = text[len(text.rstrip("abcdefghijklmnopqrstuvwxyz")):] if not in_string else ""
    literal = next((w for w in ("true", "false", "null") if word and w.startswith(word)), None)
    if literal is not None:
        tail += literal[len(word):]
    elif last == '"' and key:
        tail += ":null"
    elif last == ":" or (last == "," and stack and stack[-1] == "["):
        tail += "null"
    elif last == "," and stack:
        tail += '"":null'
    elif last in "-+.eE":
        tail += "0"
    return text + tail + "".join("}" if c == "{" else "]" for c in reversed(stack))


def _is_cut_record(line):
    """True if `line` is a strict prefix of one JSON object: what a kill mid-write leaves."""
    if not line.startswith("{") or "\n" in line:
        return False
    completed = _completion(line)
    if completed is None or completed == line:
        return False
    try:
        return isinstance(json.loads(completed), dict)
    except ValueError:
        return False


def _check_lines(text):
    """Every line but the last is a whole record; the last is empty, whole, or a cut record."""
    lines = text.split("\n")
    for number, line in enumerate(lines[:-1], start=1):
        try:
            json.loads(line)
        except ValueError as e:
            raise AssertionError(f"line {number} is not a record: {line!r}") from e
    last = lines[-1]
    if last == "":
        return
    try:
        json.loads(last)
    except ValueError:
        assert _is_cut_record(last), f"the last line is neither a record nor a cut one: {last!r}"


def test_line_check_takes_every_cut_and_refuses_a_broken_trace():
    record = '{"kind":"permit_issued","manager":1,"expires_ns":-12.5e3,"ok":true,"x":null,' \
             '"s":"a\\"b\\u00e9","l":[1,{"k":false}]}'
    whole = '{"kind":"scenario_begin"}\n' + record + "\n"
    _check_lines(whole)
    for cut in range(1, len(record) + 1):
        _check_lines(whole + record[:cut])
    for broken in ('{"kind":"scenario_begin"}\n{"kind":\n' + record + "\n",  # a cut middle line
                   whole + '{"kind":"x"}}',  # a closed record with trailing text
                   whole + "garbage",  # not a record at all
                   whole + '{"kind":tru"'):  # no record starts this way
        with pytest.raises(AssertionError):
            _check_lines(broken)


def _check(point, n, permits, trace):
    _check_lines(trace.read_text(encoding="utf-8"))
    result = load_stream(trace, "manager")
    assert result.status == "incomplete", (point, n, result.error)
    # The requested lease is declared, so the oracle refuses the trace, and no permit lasts that long.
    begin = next(r for r in result.records if r["kind"] == "scenario_begin")
    assert begin["lease_ns"] == LEASE_MS * 1_000_000, (point, n, begin["lease_ns"])
    issued = [r for r in result.records if r["kind"] == "permit_issued"]
    for r in issued:
        assert r["expires_ns"] - r["t_ns"] == CONTRACT_LEASE_NS, (point, n, r)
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


def test_a_stall_longer_than_the_contract_lease_still_reaches_the_kill(tmp_path):
    permits, trace = _run(tmp_path, "before_write", 3, pause_after=1)
    _check("before_write", 3, permits, trace)


def test_a_full_status_queue_does_not_end_the_run(tmp_path):
    # Until the stop one status is out at a time, so at most one permit can follow the first.
    permits, trace = _run(tmp_path, "before_write", 3, fill_after=1)
    _check("before_write", 3, permits, trace)


@pytest.mark.parametrize("kill_at", ["before_write:1:0", "before_write:1:", "before_write:1:x",
                                     "before_write:1:3600001", "before_write:1:100:1",
                                     "before_write:0:100", "before_write:+1:100",
                                     "before_write:1: -18446744073709551615"])
def test_a_bad_kill_point_lease_exits_2(tmp_path, kill_at):
    run = subprocess.run(
        [_binary(), "--ipc", "s", "--scenario", "normal", "--trace", "t", "--target",
         "0,0,0,0,0,0"], cwd=tmp_path, capture_output=True, timeout=30,
        env=dict(os.environ, MANAGER_FIXTURE_KILL_AT=kill_at))
    assert run.returncode == 2
    assert not (tmp_path / "t").exists()


def test_a_stall_before_the_first_status_is_acted_on_still_reaches_the_kill(tmp_path):
    permits, trace = _run(tmp_path, "before_write", 2, stop_first=True)
    _check("before_write", 2, permits, trace)


# A server in a process of its own, as a controller is: it takes one link and counts its datagrams.
OTHER_SERVER = """
import socket, sys
s = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
s.bind(sys.argv[1])
s.listen(1)
s.settimeout(10)
print("ready", flush=True)
c, _ = s.accept()
c.settimeout(10)
n = 0
while c.recv(65536):
    n += 1
print(n, flush=True)
"""


@pytest.mark.parametrize("kill_at, refused", [("after_send:20:60000", True), ("after_send:20", False)])
def test_the_long_lease_is_refused_on_a_link_to_another_process(tmp_path, kill_at, refused):
    path, trace = tmp_path / "s", tmp_path / "m.jsonl"
    with subprocess.Popen([sys.executable, "-c", OTHER_SERVER, str(path)], stdout=subprocess.PIPE,
                          text=True) as server:
        try:
            assert server.stdout.readline() == "ready\n"
            fixture = subprocess.Popen(
                [_binary(), "--ipc", str(path), "--scenario", "normal", "--trace", str(trace),
                 "--target", "0,0,0,0,0,0", "--duration-ms", "500"],
                env=dict(os.environ, MANAGER_FIXTURE_KILL_AT=kill_at))
            code = fixture.wait(timeout=20)
            sent = int(server.stdout.readline())
        finally:
            server.kill()
    # Nothing at all goes to the other process with the long lease; the contract lease still talks.
    assert code not in (0, -signal.SIGKILL)
    assert (sent == 0) is refused, sent
    assert ("lease_peer_not_parent" in trace.read_text(encoding="utf-8")) is refused
