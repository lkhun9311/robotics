#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Video of the block task (#71) in the studio work cell: one physics run, the judge's verdict on that run.

The nominal start of tools/sim_checks/block_task.py is simulated once.
Every frame is the MjData of that run at the frame's time, taken by the run's observer, so nothing is replayed or posed.
The verdict drawn at the end is block_judge.judge on the same run's block pose stream.
The overlay shows the script phase, the block's height above its rest height and the jaw command.
The main view orbits the cell slowly, and the wrist camera is inset.

Outputs: an H.264 MP4 and a smaller palette GIF from it (encoder output, not byte-checked).

  python3 tools/evidence/block_task_video.py [--mp4 PATH] [--gif PATH]
"""
import argparse
import os
import pathlib
import subprocess
import sys

# The render needs an offscreen GL context; the bindings read these when they are first imported.
os.environ.setdefault("MUJOCO_GL", "egl")
os.environ.setdefault("PYOPENGL_PLATFORM", "egl")

ROOT = pathlib.Path(__file__).resolve().parents[2]
MEDIA = ROOT / "docs" / "media"
sys.path.insert(0, str(ROOT / "tools" / "sim_checks"))

import block_task  # noqa: E402

STEM = "block-task-in-the-work-cell"
MP4, GIF = MEDIA / f"{STEM}.mp4", MEDIA / f"{STEM}.gif"
FPS, WIDTH, HEIGHT = 30, 1280, 720
# The GIF is the README teaser and is held under 3 MB, like the E2 replay's; the MP4 carries the full frame.
GIF_FPS, GIF_WIDTH, GIF_COLORS = 8, 480, 48
INSET = (360, 270)
# The orbit: the free view the hero camera was made from, swept 40 degrees in azimuth over the run.
LOOKAT, DISTANCE, ELEVATION = (-0.05, 0.22, 0.18), 1.65, -22.0
AZIMUTH = (-95.0, -55.0)
VERDICT_S = 1.5  # The verdict is drawn over the last this many seconds.
FONT_DIR = pathlib.Path("/usr/share/fonts/truetype/dejavu")


def record():
    """Simulates the nominal start and returns (model, frames, verdict).

    A frame is (t, phase, qpos, jaw command): the state after the step that ends at t, and the phase and jaw command
    that step ran under.
    """
    model = block_task.build()
    jaw = model.actuator("finger_left").id
    dt = model.opt.timestep
    frames = []

    def observe(data):
        if data.time >= len(frames) / FPS - 1e-9:
            # The step ending at t ran under the SCRIPT row in force at its middle, not the row that starts at t.
            phase = block_task.phase_at(data.time - dt / 2)
            frames.append((data.time, phase, data.qpos.copy(), float(data.ctrl[jaw])))

    run = block_task.run(model, observe=observe)
    verdict = block_task.judge(run.stream, block_task.ZONE, run.pose_writes, run.dt)
    return model, frames, verdict


def font(name, size):
    from PIL import ImageFont

    path = FONT_DIR / name
    return ImageFont.truetype(str(path), size) if path.exists() else ImageFont.load_default()


def frames_rgb(model, frames, verdict):
    """Yields each frame as an RGB image of WIDTH x HEIGHT with the inset and the overlay drawn."""
    import mujoco
    import numpy as np
    from PIL import Image, ImageDraw

    title, body, small = font("DejaVuSans-Bold.ttf", 26), font("DejaVuSans.ttf", 22), font("DejaVuSans.ttf", 17)
    data = mujoco.MjData(model)
    adr = model.joint("block").qposadr[0]
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:], cam.distance, cam.elevation = LOOKAT, DISTANCE, ELEVATION
    end = frames[-1][0]
    with mujoco.Renderer(model, HEIGHT, WIDTH) as main, mujoco.Renderer(model, INSET[1], INSET[0]) as wrist:
        for t, phase, qpos, jaw in frames:
            data.qpos[:] = qpos
            mujoco.mj_forward(model, data)
            u = t / end
            cam.azimuth = AZIMUTH[0] + (AZIMUTH[1] - AZIMUTH[0]) * u * u * (3 - 2 * u)
            main.update_scene(data, camera=cam)
            img = Image.fromarray(main.render())
            wrist.update_scene(data, camera="wrist")
            x0, y0 = WIDTH - INSET[0] - 20, HEIGHT - INSET[1] - 20
            draw = ImageDraw.Draw(img, "RGBA")
            draw.rectangle((x0 - 5, y0 - 5, x0 + INSET[0] + 5, y0 + INSET[1] + 5), fill=(0, 0, 0, 170))
            img.paste(Image.fromarray(wrist.render()), (x0, y0))
            draw = ImageDraw.Draw(img, "RGBA")
            draw.text((x0 + 6, y0 + 4), "wrist camera", font=small, fill=(255, 255, 255))
            lift = qpos[adr + 2] - block_task.BLOCK_HALF
            draw.rectangle((14, 14, 500, 150), fill=(0, 0, 0, 160))
            draw.text((28, 22), "UR5e block task, MuJoCo physics", font=title, fill=(255, 255, 255))
            draw.text((28, 62), f"t {t:5.2f} s   {phase}", font=body, fill=(230, 230, 230))
            state = "closed" if jaw < block_task.OPEN / 2 else "open"
            draw.text((28, 92), f"block lift {1000 * lift:6.1f} mm   jaw {state}", font=body, fill=(230, 230, 230))
            draw.text((28, 122), "judged from the block's pose alone", font=small, fill=(170, 200, 255))
            if t > end - VERDICT_S:
                green = verdict.verdict == "PASS"
                draw.rectangle((WIDTH // 2 - 170, 30, WIDTH // 2 + 170, 92),
                               fill=(20, 120, 60, 220) if green else (150, 30, 30, 220))
                draw.text((WIDTH // 2 - 145, 46), f"judge: {verdict.verdict}", font=title, fill=(255, 255, 255))
            yield np.asarray(img)


def check_destinations(*paths):
    """Refuses a destination that is a directory or whose directory is missing, before anything is written.

    Both files are replaced only after both encodes succeed, so a refused destination leaves the old pair as it was.
    """
    for path in paths:
        if path.is_dir() or not path.parent.is_dir():
            raise SystemExit(f"cannot write {path}: it is a directory or its directory is missing")


def encode(frames, mp4, gif):
    """Writes the frames to an H.264 MP4, then a palette GIF from the MP4, each through a partial file."""
    check_destinations(mp4, gif)
    part_mp4 = mp4.with_name(f".{mp4.name}.partial.mp4")
    part_gif = gif.with_name(f".{gif.name}.partial.gif")
    ffmpeg = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{WIDTH}x{HEIGHT}",
         "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "22", "-movflags", "+faststart",
         "-map_metadata", "-1", str(part_mp4)], stdin=subprocess.PIPE)
    count = 0
    try:
        for frame in frames:
            ffmpeg.stdin.write(frame.tobytes())
            count += 1
    finally:
        ffmpeg.stdin.close()
        code = ffmpeg.wait()
    if code != 0:
        part_mp4.unlink(missing_ok=True)
        raise SystemExit(f"ffmpeg (mp4) exited {code}")
    vf = (f"fps={GIF_FPS},scale={GIF_WIDTH}:-1:flags=lanczos,split[a][b];"
          f"[a]palettegen=max_colors={GIF_COLORS}:stats_mode=diff[p];"
          "[b][p]paletteuse=dither=bayer:bayer_scale=5:diff_mode=rectangle")
    gif_run = subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(part_mp4), "-vf", vf,
                              "-map_metadata", "-1", "-f", "gif", str(part_gif)])
    if gif_run.returncode != 0:
        part_mp4.unlink(missing_ok=True)
        part_gif.unlink(missing_ok=True)
        raise SystemExit(f"ffmpeg (gif) exited {gif_run.returncode}")
    os.replace(part_mp4, mp4)
    os.replace(part_gif, gif)
    return count


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--mp4", type=pathlib.Path, default=MP4)
    ap.add_argument("--gif", type=pathlib.Path, default=GIF)
    args = ap.parse_args(argv)
    import mujoco

    model, frames, verdict = record()
    count = encode(frames_rgb(model, frames, verdict), args.mp4, args.gif)
    lift = verdict.metrics["max_lift_m"]
    print(f"{count} frames at {FPS} fps, judge {verdict.verdict}, max lift {lift:.3f} m, "
          f"final distance {verdict.metrics['final_dist_m']:.4f} m (MuJoCo {mujoco.mj_versionString()})")
    print(f"wrote {args.mp4} ({args.mp4.stat().st_size} bytes) and {args.gif} ({args.gif.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
