# SPDX-License-Identifier: Apache-2.0
"""Sort a pile of six coloured blocks into three bins by colour.

The pile is dropped from seeded random poses and settled, so blocks rest on one another.
The bins sit on the drawn table, whose top ends at y = 0.5.
"""
import copy
import functools
import json
import pathlib

import numpy as np

from expected import HOME

from . import gripper, ik, motion

BLOCK_HALF = 0.02
COLOURS = ("red", "green", "blue")
RGBA = {"red": (0.86, 0.22, 0.2, 1.0), "green": (0.2, 0.68, 0.32, 1.0), "blue": (0.2, 0.42, 0.86, 1.0)}
BLOCKS = tuple(f"block_{c}_{i}" for c in COLOURS for i in range(2))
BIN_Y = 0.40
BIN_X = (0.0, 0.17, 0.34)
BIN_INNER = 0.12  # m, inner side
BIN_WALL = (0.006, 0.05)  # m, half thickness and height
BIN_FLOOR = 0.004  # m, floor thickness
BINS = {c: (x, BIN_Y) for c, x in zip(COLOURS, BIN_X)}
PILE = ((-0.45, -0.25), (0.20, 0.40))  # x and y ranges of the pile centre area
SETTLE = 2.0  # s
SEEDS = pathlib.Path(__file__).with_name("seeds") / "sort.json"
RULE = ("valid when at least two blocks rest on another block (centre higher than two half-sizes and in contact with a "
        "lower block) and no block touches a bin")
# test_retired was the test split until the expert was tuned after reading three of its failures; test was drawn
# after the expert was frozen.
SIZES = {"train": 300, "val": 50, "test_retired": 120, "test": 120}
NOTE = ("test_retired held the test seeds until 2026-12-28, when the expert was tuned after reading three of its "
        "failures; test was drawn from the next candidates after the expert was frozen")


def colour_of(block):
    return block.split("_")[1]


def _spec():
    import mujoco

    spec = gripper.task_spec()
    world = spec.worldbody
    inner, (t, h) = BIN_INNER / 2, BIN_WALL
    for colour, (x, y) in BINS.items():
        rgba = [0.55 * v for v in RGBA[colour][:3]] + [1.0]
        body = world.add_body(name=f"bin_{colour}", pos=[x, y, 0.0])
        body.add_geom(name=f"bin_{colour}_floor", type=mujoco.mjtGeom.mjGEOM_BOX,
                      size=[inner + 2 * t, inner + 2 * t, BIN_FLOOR / 2], pos=[0, 0, BIN_FLOOR / 2], rgba=rgba)
        for name, pos, size in (("n", [0, inner + t, h / 2], [inner + 2 * t, t, h / 2]),
                                ("s", [0, -inner - t, h / 2], [inner + 2 * t, t, h / 2]),
                                ("e", [inner + t, 0, h / 2], [t, inner, h / 2]),
                                ("w", [-inner - t, 0, h / 2], [t, inner, h / 2])):
            body.add_geom(name=f"bin_{colour}_wall_{name}", type=mujoco.mjtGeom.mjGEOM_BOX, size=size, pos=pos,
                          rgba=rgba)
    for k, name in enumerate(BLOCKS):
        body = world.add_body(name=name, pos=[-0.35, 0.3, 0.3 + 0.05 * k])
        body.add_freejoint(name=name)
        body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=[BLOCK_HALF] * 3, mass=0.05,
                      rgba=list(RGBA[colour_of(name)]))
    return spec


@functools.lru_cache(maxsize=1)
def _base_model():
    return _spec().compile()


@functools.lru_cache(maxsize=1)
def kinematics():
    """The arm and gripper alone, for a controller's IK: no block, no bin, nothing a seed sets."""
    return gripper.task_spec().compile()


def _drop_poses(rng):
    """Six poses clustered round a random centre, stacked in height where they overlap."""
    cx, cy = rng.uniform(*PILE[0]), rng.uniform(*PILE[1])
    placed = []
    for _ in BLOCKS:
        x, y = cx + rng.uniform(-0.04, 0.04), cy + rng.uniform(-0.04, 0.04)
        below = sum(1 for px, py, _ in placed if abs(px - x) < 0.04 and abs(py - y) < 0.04)
        z = BLOCK_HALF + 0.002 + below * (2 * BLOCK_HALF + 0.004)
        placed.append((x, y, z))
    poses = []
    for x, y, z in placed:
        yaw = rng.uniform(-np.pi, np.pi)
        poses.append((x, y, z, np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)))
    return poses


def build(seed):
    """The settled scene for seed: a model whose qpos0 holds the settled pile, and the block names."""
    import mujoco

    model = copy.deepcopy(_base_model())
    data = mujoco.MjData(model)
    rng = np.random.default_rng(seed)
    adr = {b: model.jnt_qposadr[model.body(b).jntadr[0]] for b in BLOCKS}
    for block, pose in zip(BLOCKS, _drop_poses(rng)):
        data.qpos[adr[block]:adr[block] + 7] = pose
    arm = [model.jnt_qposadr[model.joint(j).id] for j in ik.JOINTS]
    data.qpos[arm] = HOME
    data.ctrl[:6] = HOME
    for _ in range(int(round(SETTLE / model.opt.timestep))):
        mujoco.mj_step(model, data)
    for block in BLOCKS:
        a = adr[block]
        model.qpos0[a:a + 7] = data.qpos[a:a + 7]
    return model, list(BLOCKS)


def valid_start(model, data):
    """RULE, on a settled state."""
    import mujoco

    mujoco.mj_forward(model, data)
    bins = {model.geom(f"bin_{c}_{p}").id for c in COLOURS for p in ("floor", "wall_n", "wall_s", "wall_e", "wall_w")}
    blocks = {model.geom(b).id: b for b in BLOCKS}
    pairs = [(c.geom1, c.geom2) for c in data.contact[:data.ncon]]
    touching = any((a in bins and b in blocks) or (b in bins and a in blocks) for a, b in pairs)
    # A block rests on another when it is raised and touches a block whose centre is lower.
    resting = set()
    for a, b in pairs:
        if a in blocks and b in blocks:
            low, high = sorted((blocks[a], blocks[b]), key=lambda n: data.body(n).xpos[2])
            if data.body(high).xpos[2] > 2 * BLOCK_HALF and data.body(high).xpos[2] > data.body(low).xpos[2]:
                resting.add(high)
    return len(resting) >= 2 and not touching


def _valid_seed(seed):
    import mujoco

    model, _ = build(seed)
    data = mujoco.MjData(model)
    return valid_start(model, data)


def generate_seeds(sizes=SIZES):
    """Candidate ints in order, kept while valid, until the train, val and test sets are full."""
    kept, rejected, candidate = [], [], 0
    total = sum(sizes.values())
    while len(kept) < total:
        (kept if _valid_seed(candidate) else rejected).append(candidate)
        candidate += 1
    out, i = {"rule": RULE, "note": NOTE}, 0
    for split, n in sizes.items():
        out[split] = kept[i:i + n]
        i += n
    out["rejected"] = rejected
    return out


def seeds():
    return json.loads(SEEDS.read_text())


def _yaw(quat):
    """The block's yaw, folded into [-pi/4, pi/4): a face normal for the jaw to close along."""
    w, x, y, z = quat
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return (yaw + np.pi / 4) % (np.pi / 2) - np.pi / 4


class Expert:
    """Privileged-state scripted sorter: topmost block first, top-down grasp, into its colour's bin."""

    # m, pinch below the block centre: the pads reach 4 mm past the pinch site and 33 mm behind it,
    # so this centres them on the block and keeps the tips 4 mm above whatever the block rests on.
    GRASP_DZ = -0.012
    JAW_REACH = 0.047  # m, open pad centre from the pinch axis
    CLOSE_S, OPEN_S = 0.8, 0.5
    RETRIES = 2
    END_HOLD_S = 1.0
    RELEASE_DZ = 0.012  # m, block bottom above the bin floor when the jaw opens

    def __init__(self):
        # Built from nothing of the scene, so the expert knows the blocks only through its snapshots.
        self.model = kinematics()
        self.dt = self.model.opt.timestep

    def reset(self, snapshot):
        self.plan = []
        self.placed = {c: 0 for c in COLOURS}
        self.done = set()
        self.q = np.array(snapshot.q)
        self.failed = None
        self.tries = {}
        self.current = None
        self.finished = False

    def act(self, snapshot):
        if not self.plan:
            if len(self.done) == len(BLOCKS):
                if self.finished:
                    return None
                # Lift clear and hold, so the last block settles and is judged untouched.
                self.finished = True
                self.q = np.array(snapshot.q)
                here = self._pinch(self.q)
                self._move([here[0], here[1], max(here[2], 0.18)], ik.top_down(0.0), 0.8, gripper.OPEN)
                self._hold(self.END_HOLD_S, gripper.OPEN)
            else:
                try:
                    self._plan_next(snapshot)
                except ik.Unreachable as exc:
                    # Raised on to the harness, which records it as the episode's error.
                    self.failed = str(exc)
                    raise
        step = self.plan.pop(0)
        if step == "check":
            self._check(snapshot)
            return self.act(snapshot)
        arm, grip = step
        self.q = arm
        return arm, grip

    def _check(self, snapshot):
        """After the lift: if the block stayed behind, drop the rest of this pick and try it again later."""
        if snapshot.objects[self.current][2] > self.lifted_z - 0.05:
            return
        self.tries[self.current] = self.tries.get(self.current, 0) + 1
        if self.tries[self.current] <= self.RETRIES:
            self.done.discard(self.current)
            self.placed[colour_of(self.current)] -= 1
        # Open where it stands and lift clear before the next pick.
        self.plan = []
        self._hold(self.OPEN_S, gripper.OPEN)

    @staticmethod
    def _ready(pos):
        """An elbow-up posture with the shoulder turned toward pos, where joint-space moves start their IK."""
        q = np.array(HOME)
        q[0] = np.arctan2(pos[1], pos[0]) - np.pi
        return q

    def _pinch(self, q):
        import mujoco

        data = mujoco.MjData(self.model)
        data.qpos[[self.model.jnt_qposadr[self.model.joint(j).id] for j in ik.JOINTS]] = q
        mujoco.mj_kinematics(self.model, data)
        return data.site_xpos[self.model.site(gripper.PINCH_SITE).id].copy()

    def _hold(self, seconds, grip):
        self.plan += [(self.q, grip)] * int(round(seconds / self.dt))

    def _move(self, pos, mat, seconds, grip, straight=False):
        start = None if straight else self._ready(pos)
        path = motion.segment(self.model, self.q, (np.asarray(pos), mat), seconds, straight=straight, start=start)
        self.plan += [(q, grip) for q in path]
        self.q = path[-1]

    def _clear_yaw(self, block, objects, left):
        """Of the two face normals, the jaw axis whose open pads stay furthest from the other blocks."""
        centre, yaw0 = np.asarray(objects[block][:2]), _yaw(objects[block][3:])
        best, best_yaw = -np.inf, yaw0
        for yaw in (yaw0, yaw0 + np.pi / 2):
            axis = np.array([np.cos(yaw), np.sin(yaw)])
            pads = (centre + self.JAW_REACH * axis, centre - self.JAW_REACH * axis)
            clear = min((np.linalg.norm(np.asarray(objects[b][:2]) - p) for b in left if b != block for p in pads),
                        default=np.inf)
            if clear > best:
                best, best_yaw = clear, yaw
        # The jaw is symmetric, so a half turn changes nothing; keep the wrist within a quarter turn either way.
        return (best_yaw + np.pi / 2) % np.pi - np.pi / 2

    def _plan_next(self, snapshot):
        objects = snapshot.objects
        left = [b for b in BLOCKS if b not in self.done]
        block = max(left, key=lambda b: objects[b][2])
        self.done.add(block)
        self.current = block
        pose = objects[block]
        top = max(objects[b][2] for b in left) + BLOCK_HALF
        transit = max(0.18, top + 0.10)
        mat = ik.top_down(self._clear_yaw(block, objects, left))
        grasp = np.array([pose[0], pose[1], pose[2] + self.GRASP_DZ])
        colour = colour_of(block)
        bx, by = BINS[colour]
        slot = self.placed[colour]
        self.placed[colour] += 1
        drop = np.array([bx + (-0.03 if slot == 0 else 0.03), by, BIN_FLOOR + BLOCK_HALF + self.RELEASE_DZ])
        # Slots lie along x, so the jaw opens along y, toward the bin walls and away from the other block.
        place_mat = ik.top_down(np.pi / 2)
        self.q = np.array(snapshot.q)
        here = self._pinch(self.q)
        if here[2] < transit - 0.01:
            # Up first: HOME holds the pinch near the table, and a joint-space move from there can sweep the pile.
            self._move([here[0], here[1], transit], ik.top_down(0.0), 1.0, gripper.OPEN, straight=False)
        self._move([grasp[0], grasp[1], transit], mat, 1.6, gripper.OPEN)
        self._move(grasp, mat, 1.0, gripper.OPEN, straight=True)
        self._hold(self.CLOSE_S, gripper.CLOSED)
        self._move([grasp[0], grasp[1], transit], mat, 1.0, gripper.CLOSED, straight=True)
        self.lifted_z = transit + pose[2] - grasp[2]
        self.plan.append("check")
        self._move([drop[0], drop[1], transit], place_mat, 1.8, gripper.CLOSED)
        self._move(drop, place_mat, 1.0, gripper.CLOSED, straight=True)
        self._hold(self.OPEN_S, gripper.OPEN)
        self._move([drop[0], drop[1], transit], place_mat, 0.8, gripper.OPEN, straight=True)
