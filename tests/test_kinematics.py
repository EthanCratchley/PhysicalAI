"""Tests for the three grasp-quality fixes: jaw yaw, IK restarts,
and collision-aware feasibility."""

import mujoco
import numpy as np

import checks
import config as cfg
import ik
import pick_place as pp

MODEL = mujoco.MjModel.from_xml_path("menagerie/robotstudio_so101/pick_scene.xml")


class S:
    pass


SIM = S()
SIM.model = MODEL


def polar(r, deg):
    a = np.radians(deg)
    return np.array([r * np.cos(a), r * np.sin(a), 0.031])


def jaw_face_offset(qpos, face_yaw=0.0):
    _, R = ik.site_frame(MODEL, qpos)
    yaw = np.arctan2(R[1, 2], R[0, 2]) - face_yaw
    return abs((yaw + np.pi / 4) % (np.pi / 2) - np.pi / 4)


def test_close_range_ik_converges():
    """Regression: the HOME-seeded solve chain hit local minima straight ahead
    at close range, declining easily reachable blocks."""
    for a in (-15, 0, 15):
        p = polar(0.13, a)
        nominal = ik.solve(MODEL, pp.HOME, p)
        hover = ik.solve(MODEL, nominal.qpos, [p[0], p[1], cfg.HOVER_Z])
        assert hover.converged, f"hover fails at angle {a}"


def test_solve_squares_jaws_and_still_hits_position():
    p = polar(0.2, -60)
    g = ik.solve(MODEL, pp.HOME, p, face_yaw=0.0)
    assert g.converged
    assert jaw_face_offset(g.qpos) < 0.06
    pos, R = ik.site_frame(MODEL, g.qpos)
    assert np.linalg.norm(pos - p) <= cfg.IK_POS_TOL
    assert np.linalg.norm(np.cross(R[:, 0], ik.DOWN)) <= cfg.IK_ORI_TOL


def test_solve_follows_block_yaw():
    g = ik.solve(MODEL, pp.HOME, polar(0.2, 30), face_yaw=np.radians(30))
    assert g.converged
    assert jaw_face_offset(g.qpos, face_yaw=np.radians(30)) < 0.05


def test_plan_pick_grasps_are_face_aligned():
    """Regression: jaws approached the cube up to ~20 deg corner-on at wide
    angles, causing whiffs and weak pinch grasps."""
    # -60 deg at this radius is inside the bin, so test alignment with the bin moved away
    sim = S()
    sim.model = mujoco.MjModel.from_xml_path("menagerie/robotstudio_so101/pick_scene.xml")
    sim.model.body("bin").pos[:] = [-1, -1, 0]
    for a in (-60, -30, 30, 60):
        hover, grasp, carry, drop, ok, why = pp.plan_pick(sim, polar(0.23, a))
        assert ok, f"declined at angle {a}: {why}"
        assert jaw_face_offset(grasp.qpos) < 0.06, f"misaligned at angle {a}"


def test_grasp_yaw_upright_block_uses_footprint_axis():
    # upright block rotated 30 deg about z; square 4x4cm footprint, either
    # horizontal axis is fine but it must be one of them (30 or 120 deg)
    a = np.radians(15)  # half-angle: quat for 30 deg about z
    q = pp.grasp_yaw([np.cos(a), 0, 0, np.sin(a)], [0.02, 0.02, 0.03])
    assert min(abs((np.degrees(q) - d + 45) % 90 - 45) for d in (30, 120)) < 1


def test_grasp_yaw_tipped_block_targets_narrow_dimension():
    """Regression: tipped blocks (6cm length horizontal) were grabbed
    lengthwise half the time — 23% success vs 81% upright. The jaws must
    close across a 4cm axis, never the 6cm one."""
    a = np.radians(45)  # quat for 90 deg about x: block lies on its side
    yaw = pp.grasp_yaw([np.cos(a), np.sin(a), 0, 0], [0.02, 0.02, 0.03])
    # body x (half 0.02) stays along world x; body z (half 0.03) is horizontal
    # along world y — the jaw axis must align with x (yaw ~ 0 mod 180)
    assert abs((np.degrees(yaw) + 90) % 180 - 90) < 1


def test_solve_yaw_distinguishes_perpendicular_axes():
    """The solver must hit the requested axis (mod 180), not any face (mod 90)."""
    p = polar(0.2, 20)
    for want in (0.0, np.pi / 2):
        g = ik.solve(MODEL, pp.HOME, p, face_yaw=want)
        _, R = ik.site_frame(MODEL, g.qpos)
        assert g.converged
        assert abs(ik.yaw_error(R, want)) < 0.06


def test_yaw_error_is_signed_and_wraps_at_180():
    def frame(yaw):
        R = np.zeros((3, 3))
        R[:2, 2] = [np.cos(yaw), np.sin(yaw)]
        return R
    assert np.isclose(ik.yaw_error(frame(0.3), 0.1), 0.2)
    assert np.isclose(ik.yaw_error(frame(0.1), 0.3), -0.2)
    assert np.isclose(ik.yaw_error(frame(0.3 + np.pi), 0.1), 0.2)


def test_home_pose_is_collision_free():
    assert not checks.pose_collides(MODEL, pp.HOME)


def test_plan_touch_climbs_when_low_pose_is_blocked():
    """Regression: a fixed touch height (NUDGE_Z) declared blocks untouchable
    when a slightly higher touch point was reachable and collision-free.
    Positions taken from real declines in a 1000-episode run."""
    for xy in [(0.024, 0.1207), (-0.0733, -0.2953), (0.2031, -0.2617)]:
        plan = pp.plan_touch(MODEL, np.array([xy[0], xy[1], 0.031]))
        assert plan is not None, f"no touch plan at {xy}"
        touch, z = plan
        assert touch.pos_err <= cfg.TOUCH_TOL
        assert not checks.pose_collides(MODEL, touch.qpos)


def test_plan_touch_returns_none_when_all_heights_blocked():
    """These positions collide at every candidate height (gripper folds into
    the shoulder); the honest answer is None."""
    for xy in [(0.0767, -0.0967), (0.1206, -0.0281)]:
        assert pp.plan_touch(MODEL, np.array([xy[0], xy[1], 0.031])) is None, f"{xy}"


def test_inner_touch_poses_collide():
    """Regression: IK returned touch poses overlapping the robot's own base;
    executing them jammed the gripper against the arm."""
    hits = 0
    for xy in [(0.05, -0.05), (0.03, 0.06), (0.06, 0.02)]:
        above = ik.solve(MODEL, pp.HOME, [xy[0], xy[1], cfg.HOVER_Z], point_down=False)
        touch = ik.solve(MODEL, above.qpos, [xy[0], xy[1], cfg.NUDGE_Z], point_down=False)
        hits += checks.pose_collides(MODEL, touch.qpos)
    assert hits >= 1, "no inner touch pose flagged, but the sim probe showed jamming"


def test_plan_pick_centers_block_between_jaws():
    """The jaws are asymmetric: aiming the gripperframe site at the block leaves
    it under the fixed jaw, GRASP_SIDE_OFFSET off center, for any block yaw."""
    for a, yaw in [(-25, 0.0), (0, 0.6), (30, np.pi / 2)]:
        p = polar(0.2, a)
        _, grasp, _, _, ok, why = pp.plan_pick(SIM, p, yaw)
        assert ok, why
        center, _ = ik.site_frame(MODEL, grasp.qpos, grasp_center=True)
        assert np.linalg.norm(center - (p + [0, 0, cfg.GRASP_Z_OFFSET])) <= cfg.IK_POS_TOL


def test_grasp_center_is_offset_along_jaw_axis_in_gripper_frame():
    q = np.array([0.4, -0.3, 0.5, 0.6, 1.1])
    site, R = ik.site_frame(MODEL, q)
    center, _ = ik.site_frame(MODEL, q, grasp_center=True)
    assert np.allclose(R.T @ (center - site), [0, 0, cfg.GRASP_SIDE_OFFSET])


def test_converged_solves_are_polished_when_the_target_is_reachable():
    """Regression: solve returned the first iterate under IK_POS_TOL, so
    "converged" routinely meant ~1cm off target."""
    for a, yaw in [(-30, 0.0), (0, 0.6), (45, 1.2), (60, 0.0)]:
        g = ik.solve(MODEL, pp.HOME, polar(0.2, a), face_yaw=yaw, grasp_center=True)
        assert g.converged
        assert g.pos_err < 0.001, f"{g.pos_err * 1000:.1f}mm off at angle {a}"


def test_polishing_keeps_loose_acceptance_at_the_edge_of_reach():
    """Polishing must not tighten feasibility: a target the arm can only get
    close to is still accepted when it lands within IK_POS_TOL."""
    edge = [ik.solve(MODEL, pp.HOME, [r, 0.0, cfg.HOVER_Z]) for r in np.arange(0.28, 0.36, 0.005)]
    near = [g for g in edge if g.converged and g.pos_err > 0.001]
    assert near and all(g.pos_err < cfg.IK_POS_TOL for g in near)
