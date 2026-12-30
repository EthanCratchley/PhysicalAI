"""Inverse kinematics: find arm joint angles that put the gripper at a target.

Damped least squares (DLS): repeatedly compute the error between where the
gripper is and where we want it, use the jacobian (how each joint affects the
gripper) to find a small joint change that shrinks the error, apply it, repeat.
The damping keeps the step sane near singularities, where the plain
least-squares solution blows up.

For a top-down grasp we solve for 3D position of the grasp center, the
site's x-axis (the direction the gripper points) straight down, and optionally
the yaw of the jaw axis (site z) so the jaws close square on a block face. The
arm bends in one vertical plane, so pointing down costs a single degree of
freedom and position + down + yaw is exactly determined by the 5 joints.
"""

from dataclasses import dataclass

import mujoco
import numpy as np

import config as cfg

ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
DOWN = np.array([0.0, 0.0, -1.0])


@dataclass
class IKResult:
    qpos: np.ndarray      # the 5 arm joint angles found
    pos_err: float        # final distance from target (m)
    ori_err: float        # final orientation error: pointing, plus yaw if requested (rad)
    converged: bool


def tool_point(pos, R, grasp_center):
    """The point IK aims: the gripperframe site itself, or the grasp center
    between the asymmetric jaws, a fixed offset along the jaw axis (site z)."""
    return pos + cfg.GRASP_SIDE_OFFSET * R[:, 2] if grasp_center else pos.copy()


def site_frame(model, arm_qpos, grasp_center=False):
    """Forward kinematics: where is the tool point (pos, rotation) for
    these arm angles? Purely kinematic, on a scratch MjData."""
    d = mujoco.MjData(model)
    d.qpos[[model.joint(n).qposadr[0] for n in ARM_JOINTS]] = arm_qpos
    mujoco.mj_forward(model, d)
    site = model.site("gripperframe").id
    R = d.site_xmat[site].reshape(3, 3).copy()
    return tool_point(d.site_xpos[site], R, grasp_center), R


def yaw_error(R, face_yaw):
    """Signed angle from face_yaw to the jaw axis (site z), wrapped to +-90 deg:
    a jaw axis has no sign, so pointing either way along the face is square."""
    return (np.arctan2(R[1, 2], R[0, 2]) - face_yaw + np.pi / 2) % np.pi - np.pi / 2


def solve(model, start_qpos, target_pos, point_down=True, face_yaw=None, grasp_center=False):
    """Solve for the arm pose putting the tool point at target_pos: gripperframe,
    or with grasp_center=True the point midway between the jaws.

    DLS is a local method and a single seed can get stuck in a local minimum
    at a perfectly reachable target, so a failed solve is retried from a few
    deterministic random seeds before giving up; the best attempt is returned.

    point_down=True also requires the gripper to point straight down (for
    grasping). point_down=False solves position only, letting the gripper
    tilt — the arm is too short to hold a vertical gripper high up, so
    transport/drop waypoints use this mode.

    face_yaw (only with point_down) also squares the jaw axis to that yaw,
    mod 180 deg. None leaves the roll wherever the descent puts it.
    """
    best = _solve_once(model, start_qpos, target_pos, point_down, face_yaw, grasp_center)
    if best.converged:
        return best
    lo, hi = model.jnt_range[[model.joint(n).id for n in ARM_JOINTS]].T
    rng = np.random.default_rng(0)  # fixed seeds: same target, same answer
    for _ in range(cfg.IK_RESTARTS):
        res = _solve_once(model, rng.uniform(lo, hi), target_pos, point_down, face_yaw, grasp_center)
        if res.converged:
            return res
        if res.pos_err < best.pos_err:
            best = res
    return best


def _solve_once(model, start_qpos, target_pos, point_down, face_yaw, grasp_center):
    """One DLS descent from a single seed. Runs on a scratch MjData,
    never touches the live sim."""
    site = model.site("gripperframe").id
    adr = [model.joint(n).qposadr[0] for n in ARM_JOINTS]
    dof = [model.joint(n).dofadr[0] for n in ARM_JOINTS]
    lo, hi = model.jnt_range[[model.joint(n).id for n in ARM_JOINTS]].T

    d = mujoco.MjData(model)
    d.qpos[adr] = start_qpos

    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))

    best, best_err = None, np.inf
    for _ in range(cfg.IK_MAX_ITERS):
        mujoco.mj_forward(model, d)
        R = d.site_xmat[site].reshape(3, 3)
        tool = tool_point(d.site_xpos[site], R, grasp_center)
        e_pos = target_pos - tool
        xaxis = R[:, 0]
        # rotation that would swing xaxis toward DOWN: axis = xaxis x DOWN, magnitude = sin(angle)
        e_ori = np.cross(xaxis, DOWN) if point_down else np.zeros(3)
        # that cross product never has a vertical component, so the z row is
        # free to carry the yaw error (rotation about the vertical)
        yaw_ok = True
        if point_down and face_yaw is not None:
            e_ori[2] = -yaw_error(R, face_yaw)
            yaw_ok = abs(e_ori[2]) < cfg.IK_YAW_TOL

        if np.linalg.norm(e_pos) < cfg.IK_POS_TOL and np.linalg.norm(e_ori[:2]) < cfg.IK_ORI_TOL and yaw_ok:
            # good enough to accept, but keep descending while it still pays:
            # stopping here would leave the gripper up to IK_POS_TOL off target
            total = np.linalg.norm(e_pos) + cfg.IK_ORI_WEIGHT * np.linalg.norm(e_ori)
            if total > best_err * (1 - cfg.IK_POLISH_MIN_GAIN):
                return best
            best_err = total
            best = IKResult(d.qpos[adr].copy(), np.linalg.norm(e_pos), np.linalg.norm(e_ori), True)
            if total < cfg.IK_POLISH_STOP:
                return best

        mujoco.mj_jac(model, d, jacp, jacr, tool, model.site_bodyid[site])
        if point_down:
            J = np.vstack([jacp[:, dof], cfg.IK_ORI_WEIGHT * jacr[:, dof]])
            err = np.concatenate([e_pos, cfg.IK_ORI_WEIGHT * e_ori])
        else:
            J = jacp[:, dof]
            err = e_pos
        # DLS step: like least squares, but the damping term caps how big dq can get
        dq = J.T @ np.linalg.solve(J @ J.T + cfg.IK_DAMPING**2 * np.eye(len(err)), err)
        d.qpos[adr] = np.clip(d.qpos[adr] + dq, lo, hi)

    if best:
        return best
    return IKResult(d.qpos[adr].copy(), np.linalg.norm(e_pos), np.linalg.norm(e_ori), False)
