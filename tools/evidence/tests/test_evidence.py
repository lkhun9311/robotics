# SPDX-License-Identifier: Apache-2.0
"""The committed E3b evidence is what the committed scripts make from the committed inputs."""
import json
import os
import pathlib
import subprocess
import sys

import pytest

import common
import fault_timeline
import frame_trace
import backend_table
import bandwidth_table
import master_frame_trace
import matrix_table
import pick_place_replay
import proxy_cost_histogram
import rejudge
import travel_phases

MEDIA = common.MEDIA


def test_frame_trace_is_regenerated_from_the_m5_recording():
    text = frame_trace.build(common.load_recording("m5"), 21, "m5")
    assert text == (MEDIA / "e3b-frame-trace.txt").read_text(encoding="utf-8")


def test_frame_trace_refuses_a_seq_without_one_actuation():
    obs = common.load_recording("m5")
    obs["bank"] = [r for r in obs["bank"] if not (r.get("kind") == "actuated" and r["seq"] == 21)]
    with pytest.raises(SystemExit, match="0 actuation records"):
        frame_trace.build(obs, 21, "m5")


def test_master_frame_trace_is_regenerated_from_the_x1_recording():
    text = master_frame_trace.build(common.load_recording("x1"), 10, "x1")
    assert text == (MEDIA / "e3c-master-frame-trace.txt").read_text(encoding="utf-8")


def test_master_frame_trace_refuses_an_arm_hold_or_a_seq_not_actuated_on_six_nodes():
    obs = common.load_recording("x1")
    with pytest.raises(SystemExit, match="arm hold"):
        master_frame_trace.build(obs, 1, "x1")
    obs["bank"] = [r for r in obs["bank"]
                   if not (r.get("kind") == "actuated" and r["seq"] == 10 and r["node"] == 4)]
    with pytest.raises(SystemExit, match=r"actuation records of nodes \[1, 2, 3, 5, 6\]"):
        master_frame_trace.build(obs, 10, "x1")


def stream_t0(obs):
    """The first stream RPDO1 on vcan_device, found here without the script's helpers."""
    tag = [e for e in obs["peer"] if e.get("event") == "scenario_done"][0]["tag"]
    rpdo1 = common.cob("RPDO1")
    return min(t for t, c, h in obs["device"]
               if c == rpdo1 and len(h) == 16 and
               int.from_bytes(bytes.fromhex(h)[6:8], "little") == tag)


def drive_marks_expected(obs):
    """The bank's node-3 drive records inside the plotted window, as (kind, x ms, label)."""
    t0 = stream_t0(obs)
    names = {0: "other_tag", 2: "not_valid", 3: "missing_half"}
    out = []
    for r in obs["bank"]:
        if r.get("event") != "drive" or r.get("node") != common.NODE:
            continue
        x = (r["t_ns"] / 1e9 - t0) * 1e3
        if not fault_timeline.T0 <= x <= fault_timeline.T1:
            continue
        if r["kind"] == "actuated":
            out.append(("actuated", round(x, 6), r["seq"]))
        elif r["kind"] == "dropped" and r["drop"] in names:
            out.append((names[r["drop"]], round(x, 6), r["count"]))
        elif r["kind"] == "quick_stop":
            out.append(("quick_stop", round(x, 6), fault_timeline.QS_NAMES[r["reason"]]))
    return sorted(out, key=str)


@pytest.mark.parametrize("row", ["f1", "f7"])
def test_timeline_plots_every_drive_record_of_the_window(row):
    data = fault_timeline.panel_data(row)
    plotted = sorted(((m["kind"], round(m["x"], 6), m["label"]) for m in data["marks"]
                      if m["lane"] == "drive"), key=str)
    assert plotted == drive_marks_expected(common.load_recording(row))


def test_timeline_f1_shows_the_timeout_stop_and_no_actuation():
    kinds = [m for m in fault_timeline.panel_data("f1")["marks"] if m["lane"] == "drive"]
    assert [m["label"] for m in kinds if m["kind"] == "quick_stop"] == ["timeout"]
    assert not [m for m in kinds if m["kind"] == "actuated"]
    stop = next(m["x"] for m in kinds if m["kind"] == "quick_stop")
    assert any(state == 0x07 and a >= stop for a, _, state in fault_timeline.panel_data("f1")
               ["states"])


def test_timeline_f7_late_rpdo2_are_the_held_ones_and_never_actuated():
    obs = common.load_recording("f7")
    t0 = stream_t0(obs)
    tag = common.stream_tag(obs)
    host = {}
    for t, s, _ in common.rpdo_of_tag(obs, "host", "RPDO2", tag):
        host.setdefault(s, t)
    held = set()
    for t, s, _ in common.rpdo_of_tag(obs, "device", "RPDO2", tag):
        if (t - host[s]) * 1e3 > 30 and fault_timeline.T0 <= (t - t0) * 1e3 <= fault_timeline.T1:
            held.add(s)
    data = fault_timeline.panel_data("f7")
    late = {m["label"] for m in data["marks"] if m["kind"] == "late"}
    actuated = {m["label"] for m in data["marks"] if m["kind"] == "actuated"}
    assert late == held and late
    assert not late & actuated
    assert len([m for m in data["marks"] if m["kind"] == "not_valid"]) == len(late)


def test_histogram_plots_the_measured_distribution():
    cost = json.loads((MEDIA / "e3b-proxy-cost.json").read_text())
    data = proxy_cost_histogram.plot_data(cost, 200)
    for start_us, n in data["bars"]:
        lo = round(start_us * 1000)
        assert n == sum(c for v, c in cost["dist"] if lo <= v < lo + 200)
    assert sum(n for _, n in data["bars"]) == cost["samples"] == cost["count"]
    assert data["markers"] == {"p50": cost["p50"] / 1000, "p99": cost["p99"] / 1000,
                               "max": cost["max"] / 1000}


@pytest.fixture(scope="module")
def kin():
    return pick_place_replay.Kinematics()


@pytest.fixture(scope="module")
def pick_place_rec():
    return pick_place_replay.load()


def test_pick_place_recording_is_the_current_demo_and_passes_the_sim_check_conditions(pick_place_rec, kin):
    """The committed recording is of today's waypoints and schedule, covers the goal at 100 Hz,
    and passes the same conditions as the simulation check."""
    from pick_place import DEMO_SCHEDULE, WAYPOINTS, failures

    from expected import JOINTS

    rec = pick_place_rec
    assert rec["joints"] == list(JOINTS)
    assert [tuple(x) for x in rec["schedule"]] == list(DEMO_SCHEDULE)
    assert {k: tuple(v) for k, v in rec["waypoints"].items()} == WAYPOINTS
    stamps = [row[0] for row in rec["samples"]]
    assert stamps[0] <= 0.01 and stamps[-1] >= rec["result_s"] + 1.0 >= DEMO_SCHEDULE[-1][2]
    # Every fifth 500 Hz message is kept, so one missing message stretches a step to 12 ms (the
    # committed recording has one); 20 ms bounds the hole a missing message can leave.
    assert all(0 < b - a <= 0.02 for a, b in zip(stamps, stamps[1:])), "gap or disorder in the 100 Hz samples"
    assert failures(*pick_place_replay.judged(rec, kin)) == []


def test_pick_place_height_plot_draws_mujocos_site_height_per_sample(pick_place_rec, kin):
    data = pick_place_replay.plot_data(pick_place_rec, kin)
    rows = pick_place_rec["samples"]
    assert data["t"] == [row[0] for row in rows]
    assert data["site_z"] == [kin.site(dict(zip(pick_place_rec["joints"], row[1:])))[0][2] for row in rows]
    # The carried interval: the lowest site sample of the first PICK and PLACE dwells, found here
    # from the plotted heights and the schedule.
    def lowest(name):
        _, arrive, leave = next(x for x in pick_place_rec["schedule"] if x[0] == name)
        return min((z, t) for t, z in zip(data["t"], data["site_z"]) if arrive <= t <= leave + 0.2)[1]
    assert data["carried"] == (lowest("PICK"), lowest("PLACE"))
    assert data["lowest_lift_to_place_approach"] >= data["carry_min_z"]


def test_judged_pick_to_place_window_covers_the_whole_carried_interval(pick_place_rec, kin):
    """The window the check judges for table penetration (and the README and the plot report)
    must include every sample at which the ball is drawn carried, up to its release."""
    attach, release = pick_place_replay.carried_interval(pick_place_rec, kin)
    carried = [kin.site(dict(zip(pick_place_rec["joints"], row[1:])))[0][2]
               for row in pick_place_rec["samples"] if attach <= row[0] <= release]
    _, heights = pick_place_replay.judged(pick_place_rec, kin)
    assert carried and heights["pick_to_place"] <= min(carried), (heights["pick_to_place"], min(carried))


def test_drawn_object_rests_rides_with_the_tool_only_while_carried_then_rests(pick_place_rec, kin):
    from expected import OBJECT_BELOW_SITE, OBJECT_RADIUS, TABLE_Z
    from pick_place import CONTACT_ALLOWANCE

    track = pick_place_replay.object_track(pick_place_rec, kin)
    attach, release = pick_place_replay.carried_interval(pick_place_rec, kin)
    before = {c for t, c, carried in track if t < attach}
    after = {c for t, c, carried in track if t > release}
    assert len(before) == 1 and len(after) == 1, "the resting object moved"
    assert next(iter(before))[2] == next(iter(after))[2] == TABLE_Z + OBJECT_RADIUS
    jumps = []
    for (t, centre, carried), row in zip(track, pick_place_rec["samples"]):
        assert carried == (attach <= t <= release)
        if carried:
            pos, axis = kin.site(dict(zip(pick_place_rec["joints"], row[1:])))
            assert centre == tuple(p + OBJECT_BELOW_SITE * a for p, a in zip(pos, axis))
        assert centre[2] - OBJECT_RADIUS >= TABLE_Z - CONTACT_ALLOWANCE, f"object into the table at {t} s"
        if t in (attach, release):
            rest = next(iter(before if t == attach else after))
            jumps.append(max(abs(a - b) for a, b in zip(centre, rest)))
    # Attach and release move the drawn object by at most this much (it sits on the table, the
    # tool stops a few millimetres above or below).
    assert len(jumps) == 2 and max(jumps) <= 0.015, jumps


def test_pick_place_videos_are_committed_and_the_gif_fits_the_readme():
    assert pick_place_replay.MP4.stat().st_size > 0
    assert 0 < pick_place_replay.GIF.stat().st_size <= 3 * 1024 * 1024
    assert (MEDIA / "e2-baseline.mp4").stat().st_size > 0


def test_block_task_videos_decode_at_their_size_and_the_gif_fits_the_readme():
    import block_task_video
    from PIL import Image

    probe = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-count_frames", "-show_entries",
                            "stream=width,height,nb_read_frames", "-of", "csv=p=0", str(block_task_video.MP4)],
                           capture_output=True, text=True, check=True)
    width, height, frames = map(int, probe.stdout.strip().split(","))
    assert (width, height) == (block_task_video.WIDTH, block_task_video.HEIGHT)
    assert frames >= 13 * block_task_video.FPS, frames
    assert 0 < block_task_video.GIF.stat().st_size <= 3 * 1024 * 1024
    with Image.open(block_task_video.GIF) as gif:
        assert gif.size[0] == block_task_video.GIF_WIDTH
        assert gif.n_frames >= 13 * block_task_video.GIF_FPS, gif.n_frames


def _banner_is_green(rgb, scale):
    """Samples the top strip of the verdict banner, above its text."""
    import numpy as np
    import block_task_video

    x0, y0, x1, _ = block_task_video.BANNER
    strip = np.asarray(rgb, dtype=float)[int((y0 + 3) * scale):int((y0 + 13) * scale),
                                         int((x0 + 10) * scale):int((x1 - 10) * scale)]
    r, g, b = strip.reshape(-1, 3).mean(axis=0)
    return g > r + 40 and g > b + 20


def _banner_reads(rgb, scale=1.0):
    """Names the verdict whose drawn word, scaled like the frame, best overlaps the white text in the frame's banner.

    Only the word after "judge: " is compared, and only as a mask of near-white pixels, so the fill colour plays no
    part.
    """
    import numpy as np
    import block_task_video
    from PIL import Image, ImageDraw

    title = block_task_video.font("DejaVuSans-Bold.ttf", 26)
    x0, y0, x1, y1 = block_task_video.BANNER
    word_x = x0 + 25 + ImageDraw.Draw(Image.new("RGB", (1, 1))).textlength("judge: ", font=title)
    box = [int(round(v * scale)) for v in (word_x, y0, x1, y1)]
    size = (int(round(block_task_video.WIDTH * scale)), int(round(block_task_video.HEIGHT * scale)))

    def mask(img):
        region = np.asarray(img, dtype=float)[box[1]:box[3], box[0]:box[2]]
        return region.min(axis=2) > 170

    seen = mask(rgb)
    overlap = {}
    for verdict in ("PASS", "FAIL", "INCONCLUSIVE"):
        img = Image.new("RGB", (block_task_video.WIDTH, block_task_video.HEIGHT))
        block_task_video.draw_banner(ImageDraw.Draw(img, "RGBA"), verdict, title)
        drawn = mask(img.resize(size, Image.LANCZOS))
        overlap[verdict] = (seen & drawn).sum() / max((seen | drawn).sum(), 1)
    best = max(overlap, key=overlap.get)
    # A banner with no word, or a word unlike every verdict, reads as nothing.
    return best if overlap[best] > 0.5 else None


def test_both_block_task_videos_end_on_the_judges_verdict_and_open_without_it():
    import block_task_video
    from PIL import Image

    def mp4_frame(where):
        raw = subprocess.run(["ffmpeg", "-v", "error", *where, "-i", str(block_task_video.MP4), "-frames:v", "1",
                              "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], capture_output=True, check=True).stdout
        w, h = block_task_video.WIDTH, block_task_video.HEIGHT
        return Image.frombytes("RGB", (w, h), raw[:w * h * 3])

    last = mp4_frame(["-sseof", "-0.2"])
    assert _banner_is_green(last, 1.0)
    assert _banner_reads(last) == "PASS"
    assert not _banner_is_green(mp4_frame(["-ss", "12.0"]), 1.0)
    scale = block_task_video.GIF_WIDTH / block_task_video.WIDTH
    with Image.open(block_task_video.GIF) as gif:
        gif.seek(gif.n_frames - 1)
        assert _banner_is_green(gif.convert("RGB"), scale)
        assert _banner_reads(gif.convert("RGB"), scale) == "PASS"
        gif.seek(int(12.0 * block_task_video.GIF_FPS))
        assert not _banner_is_green(gif.convert("RGB"), scale)


def _tiny_frames(n=3):
    import numpy as np
    import block_task_video

    return (np.zeros((block_task_video.HEIGHT, block_task_video.WIDTH, 3), np.uint8) for _ in range(n))


def test_the_video_tool_never_writes_through_a_link_at_a_partial_name(tmp_path):
    import block_task_video

    notes = tmp_path / "notes.txt"
    notes.write_text("keep")
    for name in (".demo.mp4.partial.mp4", ".demo.gif.partial.gif", "out.mp4", "out.gif"):
        (tmp_path / name).symlink_to(notes)
    block_task_video.encode(_tiny_frames(), tmp_path / "demo.mp4", tmp_path / "demo.gif")
    assert notes.read_text() == "keep"
    assert (tmp_path / "demo.mp4").stat().st_size > 0 and (tmp_path / "demo.gif").stat().st_size > 0
    assert not list(tmp_path.glob(".partial-*"))


def test_the_video_tool_refuses_one_path_for_both_files(tmp_path):
    import block_task_video

    with pytest.raises(SystemExit, match="both be"):
        block_task_video.encode(_tiny_frames(), tmp_path / "demo", tmp_path / "demo")
    assert not list(tmp_path.iterdir())


def test_a_failed_gif_move_puts_the_old_mp4_back(tmp_path, monkeypatch):
    import block_task_video

    mp4, gif = tmp_path / "demo.mp4", tmp_path / "demo.gif"
    mp4.write_bytes(b"old mp4")
    gif.write_bytes(b"old gif")
    real = block_task_video.os.replace

    def replace(src, dst):
        if pathlib.Path(src).name == "out.gif":
            raise PermissionError("gif")
        real(src, dst)

    monkeypatch.setattr(block_task_video.os, "replace", replace)
    with pytest.raises(PermissionError):
        block_task_video.encode(_tiny_frames(), mp4, gif)
    assert mp4.read_bytes() == b"old mp4" and gif.read_bytes() == b"old gif"
    assert not list(tmp_path.glob(".partial-*"))


def test_a_failed_gif_move_keeps_an_mp4_symlink_a_symlink(tmp_path, monkeypatch):
    import block_task_video

    archive, mp4, gif = tmp_path / "archive.mp4", tmp_path / "demo.mp4", tmp_path / "demo.gif"
    archive.write_bytes(b"archived")
    mp4.symlink_to(archive)
    real = block_task_video.os.replace

    def replace(src, dst):
        if pathlib.Path(src).name == "out.gif":
            raise PermissionError("gif")
        real(src, dst)

    monkeypatch.setattr(block_task_video.os, "replace", replace)
    with pytest.raises(PermissionError):
        block_task_video.encode(_tiny_frames(), mp4, gif)
    assert mp4.is_symlink() and mp4.resolve() == archive and archive.read_bytes() == b"archived"


def test_a_failed_second_partial_directory_leaves_no_first_one(tmp_path, monkeypatch):
    import block_task_video

    real = block_task_video.tempfile.mkdtemp
    calls = []

    def mkdtemp(**kw):
        calls.append(kw)
        if len(calls) == 2:
            raise PermissionError("gif parent")
        return real(**kw)

    monkeypatch.setattr(block_task_video.tempfile, "mkdtemp", mkdtemp)
    with pytest.raises(PermissionError):
        block_task_video.encode(_tiny_frames(), tmp_path / "demo.mp4", tmp_path / "demo.gif")
    assert not list(tmp_path.iterdir())


def test_the_banner_reader_reads_the_text_not_the_colour():
    import block_task_video
    from PIL import Image, ImageDraw

    title = block_task_video.font("DejaVuSans-Bold.ttf", 26)
    img = Image.new("RGB", (block_task_video.WIDTH, block_task_video.HEIGHT))
    draw = ImageDraw.Draw(img, "RGBA")
    draw.rectangle(block_task_video.BANNER, fill=(30, 160, 75, 255))
    x0, y0 = block_task_video.BANNER[:2]
    draw.text((x0 + 25, y0 + 16), "judge: FAIL", font=title, fill=(255, 255, 255))
    assert _banner_is_green(img, 1.0) and _banner_reads(img) == "FAIL"
    scale = block_task_video.GIF_WIDTH / block_task_video.WIDTH
    small = img.resize((block_task_video.GIF_WIDTH, round(block_task_video.HEIGHT * scale)), Image.LANCZOS)
    assert _banner_is_green(small, scale) and _banner_reads(small, scale) == "FAIL"


def test_an_interrupt_during_the_gif_move_puts_the_old_mp4_back(tmp_path, monkeypatch):
    import block_task_video

    mp4, gif = tmp_path / "demo.mp4", tmp_path / "demo.gif"
    mp4.write_bytes(b"old mp4")
    real = block_task_video.os.replace

    def replace(src, dst):
        if str(dst) == str(gif):
            raise KeyboardInterrupt
        real(src, dst)

    monkeypatch.setattr(block_task_video.os, "replace", replace)
    with pytest.raises(KeyboardInterrupt):
        block_task_video.encode(_tiny_frames(), mp4, gif)
    assert mp4.read_bytes() == b"old mp4"


def test_every_verdict_fits_inside_the_banner_and_the_frame():
    import block_task_video
    from PIL import Image, ImageDraw

    title = block_task_video.font("DejaVuSans-Bold.ttf", 26)
    draw = ImageDraw.Draw(Image.new("RGB", (block_task_video.WIDTH, block_task_video.HEIGHT)))
    x0, y0, x1, y1 = block_task_video.BANNER
    for verdict in ("PASS", "FAIL", "INCONCLUSIVE"):
        left, top, right, bottom = draw.textbbox((x0 + 25, y0 + 16), f"judge: {verdict}", font=title)
        assert x0 < left and right < x1 <= block_task_video.WIDTH and y0 < top and bottom < y1, verdict


@pytest.mark.parametrize("stop_after", ["old.mp4", "old.gif", "demo.mp4", "demo.gif"])
def test_an_interrupt_after_any_move_puts_both_old_files_back(tmp_path, monkeypatch, stop_after):
    import block_task_video

    mp4, gif = tmp_path / "demo.mp4", tmp_path / "demo.gif"
    mp4.write_bytes(b"old mp4")
    gif.write_bytes(b"old gif")
    real = block_task_video.os.replace
    armed = [True]

    def replace(src, dst):
        real(src, dst)
        if armed[0] and pathlib.Path(dst).name == stop_after:
            armed[0] = False
            raise KeyboardInterrupt

    monkeypatch.setattr(block_task_video.os, "replace", replace)
    with pytest.raises(KeyboardInterrupt):
        block_task_video.encode(_tiny_frames(), mp4, gif)
    assert mp4.read_bytes() == b"old mp4" and gif.read_bytes() == b"old gif"
    assert sorted(p.name for p in tmp_path.iterdir()) == ["demo.gif", "demo.mp4"]


def test_a_blank_green_banner_reads_as_no_verdict():
    import block_task_video
    from PIL import Image, ImageDraw

    img = Image.new("RGB", (block_task_video.WIDTH, block_task_video.HEIGHT))
    ImageDraw.Draw(img).rectangle(block_task_video.BANNER, fill=(30, 160, 75))
    assert _banner_is_green(img, 1.0) and _banner_reads(img) is None


def test_a_failed_rollback_keeps_the_old_videos(tmp_path, monkeypatch):
    import block_task_video

    mp4, gif = tmp_path / "demo.mp4", tmp_path / "demo.gif"
    mp4.write_bytes(b"old mp4")
    gif.write_bytes(b"old gif")
    real = block_task_video.os.replace

    def replace(src, dst):
        if pathlib.Path(src).name in ("out.gif", "old.mp4") and pathlib.Path(dst).name.startswith("demo"):
            raise PermissionError(src)
        real(src, dst)

    monkeypatch.setattr(block_task_video.os, "replace", replace)
    with pytest.raises(PermissionError):
        block_task_video.encode(_tiny_frames(), mp4, gif)
    assert gif.read_bytes() == b"old gif"
    kept = list(tmp_path.glob(".partial-*/old.mp4"))
    assert len(kept) == 1 and kept[0].read_bytes() == b"old mp4"


def test_each_old_video_is_backed_up_beside_itself(tmp_path, monkeypatch):
    import block_task_video

    (tmp_path / "a").mkdir()
    (tmp_path / "b").mkdir()
    mp4, gif = tmp_path / "a" / "demo.mp4", tmp_path / "b" / "demo.gif"
    mp4.write_bytes(b"old mp4")
    gif.write_bytes(b"old gif")
    real = block_task_video.os.replace
    moves = []

    def replace(src, dst):
        src, dst = pathlib.Path(src), pathlib.Path(dst)
        if dst.name.startswith("old."):
            moves.append((src.parent, dst.parent.parent))
        real(src, dst)

    monkeypatch.setattr(block_task_video.os, "replace", replace)
    block_task_video.encode(_tiny_frames(), mp4, gif)
    # a and b stand in for two filesystems: each old file must be moved aside within its own directory.
    assert (tmp_path / "a", tmp_path / "a") in moves and (tmp_path / "b", tmp_path / "b") in moves
    assert mp4.read_bytes() != b"old mp4" and gif.read_bytes() != b"old gif"


def test_the_video_overlay_names_the_phase_the_jaw_command_belongs_to():
    import block_task_video

    _, frames, verdict = block_task_video.record()
    assert verdict.verdict == "PASS"
    closed = {"close the jaw", "lift", "carry", "lower"}
    for t, phase, _, jaw in frames:
        assert (phase in closed) == (jaw < block_task_video.block_task.OPEN / 2), (t, phase, jaw)


def test_travel_dump_is_what_the_drive_core_test_writes_now(tmp_path):
    """The committed dump is regenerated from the release build of the gtest that pins the
    maximum; the test must pass while writing it."""
    assert travel_phases.TEST_BINARY.is_file(), f"{travel_phases.TEST_BINARY} missing: build the workspace first"
    out = tmp_path / "travel.json"
    run = subprocess.run([str(travel_phases.TEST_BINARY), f"--gtest_filter={travel_phases.TEST}"],
                         env=os.environ | {"DRIVE_CORE_TRAVEL_DUMP": str(out)}, capture_output=True, text=True)
    assert run.returncode == 0 and "[  PASSED  ] 1 test." in run.stdout, run.stdout[-2000:]
    assert out.read_bytes() == travel_phases.DUMP.read_bytes(), (
        "the committed dump differs from what the gtest writes now: regenerate it with " + travel_phases.DUMP_COMMAND)


def test_travel_plot_draws_every_phase_of_the_dump():
    dump = json.loads(travel_phases.DUMP.read_text())
    data = travel_phases.plot_data(dump)
    assert sorted(p for _, _, p in data["bars"]) == list(range(20))
    for x_us, y_rad, phase in data["bars"]:
        entry = dump["phases"][phase]
        assert (x_us, y_rad) == (entry["deadline_phase_in_w_ns"] / 1000, entry["travel_nrad"] * 1e-9)
        assert 0 <= entry["deadline_phase_in_w_ns"] < dump["w_ns"]
    assert data["max"] == max(y for _, y, _ in data["bars"]) <= data["allowance"] == 0.1


def test_readme_bandwidth_table_is_what_bandwidth_py_computes():
    text = bandwidth_table.README.read_text(encoding="utf-8")
    assert bandwidth_table.readme_block(text) == bandwidth_table.table(), (
        "README.md's bandwidth table is stale: run python3 tools/evidence/bandwidth_table.py --write-readme")


FRESH = [("e3b-fault-timeline.svg", "fault_timeline.py",
          lambda out: fault_timeline.draw(out)),
         ("e2-pick-place-height.svg", "pick_place_replay.py",
          lambda out: pick_place_replay.draw_svg(pick_place_replay.load(), out, pick_place_replay.Kinematics())),
         ("e3a-total-travel.svg", "travel_phases.py",
          lambda out: travel_phases.draw(json.loads(travel_phases.DUMP.read_text()), out)),
         ("e3b-proxy-cost.svg", "proxy_cost_histogram.py",
          lambda out: proxy_cost_histogram.draw(
              json.loads((MEDIA / "e3b-proxy-cost.json").read_text()), out, 200))]


@pytest.mark.parametrize("name,script,draw", FRESH, ids=[f[0] for f in FRESH])
def test_committed_svg_is_fresh(tmp_path, name, script, draw):
    """Freshness, not data: the data are checked above. The bytes depend on matplotlib and the
    font file, which the Ubuntu archive may update; then the image is regenerated, not fixed."""
    regenerate = f"regenerate with python3 tools/evidence/{script} in the dev image and commit"
    recorded = common.recorded_toolchain(MEDIA / name)
    assert recorded == common.toolchain(), (
        f"toolchain changed ({recorded!r} in {name}, {common.toolchain()!r} here): {regenerate}")
    out = tmp_path / name
    draw(out)
    assert out.read_bytes() == (MEDIA / name).read_bytes(), (
        f"{name} differs from what its script draws from the committed input: {regenerate}")


def test_matrix_table_never_reports_a_missing_or_failed_row_as_pass(tmp_path):
    junit = tmp_path / "junit.xml"
    junit.write_text(
        '<testsuites><testsuite name="pytest" tests="2">'
        '<testcase classname="tools.interop.test_matrix" name="test_nmt_states_and_service_gating"/>'
        '<testcase classname="tools.interop.test_matrix" name="test_sdo_expedited_and_aborts">'
        '<failure message="M3 FAIL"/></testcase></testsuite></testsuites>')
    rows = {line.split("|")[1].strip(): line.split("|")[4].strip()
            for line in matrix_table.table(junit).splitlines()[2:]}
    assert rows["M1"] == "PASS"
    assert rows["M3"] == "FAIL"
    assert rows["M2"] == "MISSING" and rows["R1"] == "MISSING"


def test_matrix_table_e3c_lists_x1_to_x7_and_n1_to_n7_from_their_tests(tmp_path):
    junit = tmp_path / "junit.xml"
    junit.write_text(
        '<testsuites><testsuite name="pytest" tests="3">'
        '<testcase classname="tools.interop.test_master_faults" '
        'name="test_short_feedback_outage_latches_inhibit"/>'
        '<testcase classname="tools.interop.test_master_matrix" '
        'name="test_master_refuses_activation_on_canopennode"><failure message="N7"/></testcase>'
        '<testcase classname="tools.interop.test_matrix" '
        'name="test_nmt_states_and_service_gating"/></testsuite></testsuites>')
    rows = {line.split("|")[1].strip(): line.split("|")[4].strip()
            for line in matrix_table.table(junit, "e3c").splitlines()[2:]}
    assert list(rows) == [f"X{i}" for i in range(1, 8)] + [f"N{i}" for i in range(1, 8)]
    assert rows["X1"] == "PASS" and rows["N7"] == "FAIL"
    assert all(v == "MISSING" for k, v in rows.items() if k not in ("X1", "N7"))
    # Every E3c row names a test that records a row of the same name.
    for row, _, module, test in matrix_table.E3C_ROWS:
        assert common.RECORDING_TESTS[row.lower()] == f"tools/interop/{module}.py::{test}"


def test_rejudge_of_a_partial_directory_names_the_missing_rows(tmp_path, capsys):
    """A CI directory holds only the rows that reached judge(); the others are named, not a
    traceback, and the reproduce line is the vcan stage's, not the re-recording command."""
    (tmp_path / "f2.json.gz").write_bytes((common.RECORDED / "f2.json.gz").read_bytes())
    rc = rejudge.main(["--dir", str(tmp_path)])
    out = capsys.readouterr().out
    assert rc == 1
    assert "F2 PASS:" in out
    assert "M1 NOT RECORDED:" in out and "R1 NOT RECORDED:" in out
    assert "INTEROP_RECORD_DIR=tools/interop/recorded" not in out
    # The kept regression recordings are committed only, so a CI directory is not asked for them.
    assert "X7_EDGE" not in out


def test_rejudge_judges_the_kept_regression_recordings(capsys):
    """The committed set includes the kept recordings: x7_edge (#38) passes X7's judge with all 18
    delayed frames counted, and its reproduce line says it is kept, not a command that records it
    again."""
    rc = rejudge.main([])
    out = capsys.readouterr().out
    assert rc == 0, out
    assert "X7_EDGE PASS:" in out
    assert "18 reached the drive with the tag current = 18 not-valid drops" in out.split(
        "X7_EDGE PASS:")[1].splitlines()[0]
    assert "input: tools/interop/recorded/x7_edge.json.gz" in out
    assert "reproduce the input: kept, not re-recordable" in out


def test_rejudge_finds_the_master_rows_in_their_own_directory(capsys):
    """n1..n7 (our master against CANopenNode) are committed under recorded/master; rejudge reads
    them there, each passes, and the reproduce line records into that directory."""
    rows = [f"n{i}" for i in range(1, 8)]
    rc = rejudge.main(rows)
    out = capsys.readouterr().out
    assert rc == 0, out
    for row in rows:
        assert f"{row.upper()} PASS:" in out
    assert "INTEROP_RECORD_DIR=tools/interop/recorded/master " in out
    assert "tools/interop/recorded/master/n5.json.gz" in out



def test_capture_parsing_is_shared_between_judges_and_evidence():
    """The judges and the evidence scripts read frames and PDO fields through one module
    (tools/interop/observation.py): neither keeps a parser of its own, and both see the same
    frames and fields of a recording."""
    import inspect

    import judges
    import observation

    for module in (judges, common):
        source = inspect.getsource(module)
        assert "bytes.fromhex(h)" not in source, f"{module.__name__} parses captured frames itself"
        assert 'int.from_bytes(raw, "little"' not in source, \
            f"{module.__name__} decodes PDO fields itself"
    obs = common.load_recording("m5")
    rpdo1 = common.cob("RPDO1")
    t0, t1 = obs["device"][10][0], obs["device"][-10][0]
    assert common.frames(obs, "device", {rpdo1}, t0, t1) == \
        observation.frames(obs, "device", rpdo1, t0, t1, inclusive=True)
    assert judges.frames(obs, "device", rpdo1, t0, t1) == \
        observation.frames(obs, "device", rpdo1, t0, t1)
    data = next(d for _, _, d in judges.frames(obs, "device", rpdo1) if len(d) == 8)
    assert common.decode("RPDO1", data) == judges.decode("RPDO1", data)
    assert common.drive_records(obs) == judges.drive_records(obs)


def test_readme_backend_table_is_what_the_contract_suite_records():
    """The E3c backend table in README.md is what both backends' contract cases record now
    (logic time: the same values on every run)."""
    build = common.ROOT / "build" / "release"
    text = backend_table.README.read_text(encoding="utf-8")
    assert backend_table.readme_block(text) == backend_table.table(build), (
        "README.md's backend table differs: python3 tools/evidence/backend_table.py --write-readme")


def test_backend_table_never_reports_a_missing_or_failed_case_as_pass():
    assert backend_table.cell(None) == "MISSING"
    assert backend_table.cell(("FAIL", {"motion_end_ms": "200.000"})) == \
        "FAIL: motion ended 200.000 ms after the reference"
    assert backend_table.cell(("PASS", {})) == "PASS"


REPLAY_CAMERA = """
import sys
sys.path.insert(0, sys.argv[1])
import numpy as np
import pick_place_replay as r
import mujoco
rec, kin = r.load(), r.Kinematics()
# The free view the replay used before #60; hero was written to match it.
free = mujoco.MjvCamera()
free.type = mujoco.mjtCamera.mjCAMERA_FREE
free.lookat[:] = (-0.05, 0.22, 0.2)
free.distance, free.azimuth, free.elevation = 1.75, -70.0, -24.0
first = {name: next(r.frames(rec, kin, cam))[2].astype(float) for name, cam in
         (("hero", "hero"), ("top", "top"), ("free", free))}
hero, top = (float(np.abs(first[n] - first["free"]).mean()) for n in ("hero", "top"))
print("against the former free view, mean abs diff: hero", round(hero, 3), "top", round(top, 2))
assert hero < 1.0 and top > 5.0, (hero, top)
"""


def test_the_replay_renders_from_the_camera_it_is_given():
    # MUJOCO_GL is read when mujoco is imported, so the render runs in its own process.
    env = dict(os.environ, MUJOCO_GL="egl", PYOPENGL_PLATFORM="egl")
    here = str(common.ROOT / "tools" / "evidence")
    r = subprocess.run([sys.executable, "-c", REPLAY_CAMERA, here], env=env, capture_output=True, text=True,
                       timeout=120)
    print(r.stdout)
    assert r.returncode == 0, r.stderr[-2000:]


def test_only_the_hero_view_writes_the_committed_replay_files():
    assert pick_place_replay.video_paths("hero") == (pick_place_replay.MP4, pick_place_replay.GIF)
    for name in ("overview", "side", "top", "wrist", "closeup"):
        mp4, gif = pick_place_replay.video_paths(name)
        assert mp4 != pick_place_replay.MP4 and gif != pick_place_replay.GIF
        assert name in mp4.name and name in gif.name
