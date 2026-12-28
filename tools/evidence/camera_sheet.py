#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Contact sheet of the studio scene's named cameras (#60): one labelled still per camera.

The arm holds the PICK pose of the E2 pick_place demo (tools/sim_checks/expected.py), set kinematically.
The PNG is encoder output and is not byte-checked; tools/sim_checks/test_studio_cameras.py checks the cameras.

  python3 tools/evidence/camera_sheet.py [--out PATH]
"""
import argparse
import os
import pathlib
import sys
import tempfile

# The render needs an offscreen GL context; the bindings read these when they are first imported.
os.environ.setdefault("MUJOCO_GL", "egl")
os.environ.setdefault("PYOPENGL_PLATFORM", "egl")

from common import MEDIA, ROOT  # noqa: E402

sys.path.insert(0, str(ROOT / "tools" / "sim_checks"))
from cameras import CAMERAS, studio_spec  # noqa: E402
from expected import JOINTS, PICK  # noqa: E402

SHEET = MEDIA / "studio-named-cameras.png"
TILE_W, TILE_H, COLUMNS, LABEL_H = 640, 360, 3, 24


def stills():
    """Yields (camera name, RGB uint8 TILE_H x TILE_W x 3) for each named camera."""
    import mujoco
    import numpy as np

    model = studio_spec().compile()
    data = mujoco.MjData(model)
    for joint, value in zip(JOINTS, PICK):
        data.qpos[model.joint(joint).qposadr[0]] = value
    mujoco.mj_kinematics(model, data)
    mujoco.mj_camlight(model, data)  # camera and light poses; mj_kinematics leaves them unset
    renderer = mujoco.Renderer(model, TILE_H, TILE_W)
    try:
        for name in CAMERAS:
            renderer.update_scene(data, camera=name)
            yield name, np.ascontiguousarray(renderer.render())
    finally:
        renderer.close()


def sheet(out):
    import mujoco
    from matplotlib import font_manager
    from PIL import Image, ImageDraw, ImageFont

    version = mujoco.mj_versionString()
    font = ImageFont.truetype(font_manager.findfont("DejaVu Sans"), 15)
    rows = -(-len(CAMERAS) // COLUMNS)
    img = Image.new("RGB", (COLUMNS * TILE_W, rows * (TILE_H + LABEL_H)), (0, 0, 0))
    draw = ImageDraw.Draw(img)
    for k, (name, frame) in enumerate(stills()):
        x, y = (k % COLUMNS) * TILE_W, (k // COLUMNS) * (TILE_H + LABEL_H)
        draw.text((x + 8, y + 3), f"{name}   (PICK pose, MuJoCo {version})", fill=(255, 255, 255), font=font)
        img.paste(Image.fromarray(frame), (x, y + LABEL_H))
    # A partial file of its own per run, so two runs to the same output never share one.
    fd, name = tempfile.mkstemp(prefix=f".{out.name}.", suffix=".partial.png", dir=out.parent)
    os.close(fd)
    part = pathlib.Path(name)
    # mkstemp makes the file owner-only; the sheet is a published image.
    part.chmod(0o644)
    try:
        img.save(part, format="PNG", optimize=True)
        os.replace(part, out)
    finally:
        part.unlink(missing_ok=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", default=str(SHEET))
    args = parser.parse_args(argv)
    out = pathlib.Path(args.out)
    sheet(out)
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
