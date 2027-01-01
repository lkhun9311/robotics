# SPDX-License-Identifier: Apache-2.0
"""The portafilter lock (#124): the scene, the side-grasp expert on its seeds and the negative controls."""
import numpy as np
import pytest

from tasks import espresso_lock as el
from tasks import lock_judge


def test_the_seeds_lie_in_the_reachable_window():
    # The feasibility sweep reached the head at 0.40 to 0.63 m from the base axis and 0.25 to 0.35 m high.
    assert el.WINDOW_R == (0.40, 0.63) and el.WINDOW_Z == (0.25, 0.35)
    for seed in el.SEEDS:
        x, y, z = seed.head
        assert el.WINDOW_R[0] <= np.hypot(x, y) <= el.WINDOW_R[1]
        assert el.WINDOW_Z[0] <= z <= el.WINDOW_Z[1]
        assert abs(seed.yaw_off_deg) == el.YAW_OFF_DEG and np.sign(seed.rot) == np.sign(seed.yaw_off_deg)
    # Both turn directions, more than one height and a start pose that is neither centred nor square.
    assert {np.sign(s.rot) for s in el.SEEDS} == {-1.0, 1.0}
    assert len({s.head[2] for s in el.SEEDS}) > 1
    assert any(s.holder_side_m or s.holder_back_m for s in el.SEEDS)
    assert any(s.holder_yaw_deg for s in el.SEEDS)


def test_only_contact_can_hold_the_portafilter():
    model = el.build()
    pf = model.body(el.PF).id
    assert model.body_jntnum[pf] == 1 and model.jnt_type[model.body_jntadr[pf]] == 0  # One free joint.
    assert all(pf not in (model.eq_obj1id[i], model.eq_obj2id[i]) for i in range(model.neq))
    assert model.body_weldid[pf] == pf  # Welded to nothing: it is its own root.
    head = [model.geom(g).name for g in range(model.ngeom) if model.geom(g).name.startswith(el.HEAD_PREFIX)]
    for part in ("gasket", "ledge", "chamfer", "stop", "wall"):
        assert any(n.startswith(el.HEAD_PREFIX + part) for n in head), part
    bodies = {n: model.body(model.geom_bodyid[model.geom(n).id]).name for n in head}
    assert bodies.pop(el.HEAD_PREFIX + "gasket") == "gasket"
    # Everything else of the head is fixed to the world, so nothing but the gasket inside it can move.
    assert set(bodies.values()) == {"grouphead"} and model.body_weldid[model.body("grouphead").id] == 0
    # The gasket gives on its spring alone, and the one actuator beyond the robot's lowers the gasket's carrier.
    gasket, carrier = model.joint(el.GASKET_JOINT).id, model.joint(el.CLAMP_JOINT).id
    assert model.jnt_stiffness[gasket] == el.GASKET_K
    driven = {model.actuator(a).name: model.actuator_trnid[a][0] for a in range(model.nu)}
    assert gasket not in driven.values() and [n for n, j in driven.items() if j == carrier] == [el.CLAMP_ACTUATOR]


def test_the_lock_tolerance_keeps_the_lugs_over_the_ledges():
    half, notch, turn = el.LUG_ANGLE, el.NOTCH_HALF, np.radians(el.ROT_DEG)
    # At the lock angle at most a twentieth of each lug is still over the notch.
    assert notch - (turn - half) <= 2 * half / 20
    # Inside the insert tolerance the lugs clear the notch.
    assert half + lock_judge.INSERT_ANGLE <= notch
    # The body fits the bore with less room than the judge's lateral tolerance.
    assert 0 < el.RING_BORE - (el.RIM_R + el.RIM_HALF[0]) < lock_judge.LOCK_LATERAL


def test_the_turn_slides_the_lugs_up_a_helix():
    assert el.helix(0.0) == -el.RISE and el.helix(np.radians(el.ROT_DEG)) == 0.0
    for seed in (el.SEEDS[0], el.SEEDS[2]):
        model, lay, sign = el.build(seed), el.layout(seed), np.sign(seed.rot)
        top = {}
        for g in range(model.ngeom):
            name = model.geom(g).name
            if name.startswith(el.HEAD_PREFIX + "ledge0"):
                x, y, z = model.geom_pos[g]
                turned = np.degrees(sign * (np.arctan2(y, x) - lay.insert - np.pi / 2) % np.pi)
                top[float(turned)] = z + model.geom_size[g][2]
        on = {a: z for a, z in top.items() if a < el.ROT_DEG + np.degrees(el.LUG_ANGLE)}
        slope = np.polyfit(list(on), list(on.values()), 1)[0]
        assert slope * el.ROT_DEG == pytest.approx(el.RISE, rel=0.01)
        # The lugs' faces have the same slope, so they meet the ledges over their length.
        lug = [model.geom(f"{el.PF_PREFIX}lug0_{j}").pos[2] for j in (0, el.LUG_SEGMENTS - 1)]
        span = (el.LUG_SEGMENTS - 1) * np.degrees(el.LUG_STEP)
        assert sign * (lug[1] - lug[0]) / span * el.ROT_DEG == pytest.approx(el.RISE, rel=0.01)


def test_the_sizes_are_those_measured_on_e61_parts():
    assert 2 * (el.RIM_R + el.RIM_HALF[0]) == pytest.approx(0.073, abs=1e-4)
    assert 2 * el.LUG_OUT == pytest.approx(0.0825, abs=1e-4)
    assert 2 * el.LUG_OUT * np.sin(el.LUG_ANGLE) == pytest.approx(0.027, abs=1e-3)
    assert 2 * el.LUG_HALF[2] == pytest.approx(0.0065) and -(el.LUG_Z + el.LUG_HALF[2]) == pytest.approx(0.0034)
    assert el.ROT_DEG == 40.0


def test_the_machine_clamps_only_what_has_stayed_in_place():
    seed = el.SEEDS[0]
    lay = el.layout(seed)

    def pose(yaw, shift=(0.0, 0.0, 0.0), tip=0.0):
        return {el.PF: np.array([*(lay.centre + shift), *el.quat_of(el.rot_z(yaw) @ el._rot_y(tip))])}

    machine = el.Machine(seed)
    assert all(machine.act(t, pose(lay.insert))[el.CLAMP_ACTUATOR] == 0.0 for t in np.arange(0.0, 3.0, 0.01))
    # Beside the head, under it or tipped, the portafilter is not in place even at the lock angle.
    for off in (dict(shift=(0.1, 0.0, 0.0)), dict(shift=(0.0, 0.0, -0.01)), dict(tip=np.radians(3.0))):
        idle = el.Machine(seed)
        assert all(idle.act(t, pose(lay.lock, **off))[el.CLAMP_ACTUATOR] == 0.0 for t in np.arange(0.0, 3.0, 0.01)), off
    # Passing through the lock angle for less than SENSE_S does not start the motor.
    assert machine.act(3.0, pose(lay.lock))[el.CLAMP_ACTUATOR] == 0.0
    assert machine.act(3.1, pose(lay.insert))[el.CLAMP_ACTUATOR] == 0.0
    force = [machine.act(t, pose(lay.lock))[el.CLAMP_ACTUATOR] for t in np.arange(4.0, 7.0, 0.01)]
    assert force[10] == 0.0 and force[-1] == el.CLAMP_FORCE and np.all(np.diff(force) >= 0)
    # A second episode starts with the motor off, however late the first one clamped.
    machine.reset()
    assert machine.act(0.0, pose(lay.insert))[el.CLAMP_ACTUATOR] == 0.0


@pytest.mark.parametrize("seed", el.SEEDS, ids=[f"seed{i}" for i in range(len(el.SEEDS))])
def test_the_expert_locks_the_portafilter(seed):
    model, episode = el.run(seed)
    assert episode.error is None
    assert episode.audit.clean(), episode.audit
    assert episode.pinch[-1, 0] < el.SECONDS - 0.1  # The plan ended by itself and was not cut short.
    v = el.verdict(seed, episode)
    assert v.verdict == "PASS", v
    # While the arm holds the portafilter still in the air, the recorded load is its weight, upwards in the world.
    still = (episode.load[:, 0] > 8.9) & (episode.load[:, 0] < 9.1)
    weight = model.body_mass[model.body(el.PF).id] * 9.81
    upward = el.mat_of(episode.pinch[still][0, 4:8]) @ episode.load[still, 1:4].mean(axis=0)
    assert upward == pytest.approx([0.0, 0.0, weight], abs=0.3)
    # Nothing touches the portafilter but the gripper on the way round, so the turn is a turn and nothing else.
    yaw, tilt = lock_judge._frames(episode.stream[el.PF][:, 4:8])
    lay = el.layout(seed)
    turned = np.abs(lock_judge._wrap(yaw - lay.insert))
    at_head = episode.stream[el.PF][:, 3] > lay.centre[2] - 0.002
    turning = at_head & (turned > np.radians(1)) & (turned < np.radians(39))
    assert turning.any() and np.degrees(tilt[turning].max()) < 0.1
    # The turn lifts it along the helix, and from the end of the turn nothing outside the head moves any more.
    depth = episode.stream[el.PF][:, 3] - lay.centre[2]
    first = int(np.argmax(turned > np.radians(1)))
    at = [depth[first + int(np.argmax(turned[first:] > np.radians(a)))] for a in (20, 30, 39)]
    assert np.all(np.diff(at) > 0.0003), at
    done = first + int(np.argmax(turned[first:] > np.radians(39))) + int(round(0.3 / episode.dt))
    assert np.ptp(depth[done:]) < 0.0001


@pytest.mark.parametrize("name", el.CONTROLS)
def test_the_judge_rejects_each_negative_control(name):
    episode, v = el.control(name)
    assert episode.error is None and episode.audit.clean(), episode.audit
    assert v.verdict == "FAIL" and el.CONTROLS[name][1] <= set(v.failed), v
