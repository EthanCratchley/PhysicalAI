"""Where can the arm actually pick? Derives the reach numbers in config.py.

Plans a pick (IK + collision + joint limits, the same checks a real pick must
pass) at every spot on a polar grid for several block yaws. Two regions fall out:

- reachable: some pick works. Outside it the pre-check can decline instantly.
- comfortable: every block yaw works. Nudges drag blocks here.

Run after changing the robot model, scene, or grasp geometry, then copy the
printed values into config.py:   .venv/bin/python reach.py
"""

from multiprocessing import Pool

import mujoco
import numpy as np

import config as cfg
import pick_place as pp

RADII = np.round(np.arange(0.05, 0.401, 0.01), 2)
ANGLES = np.arange(-110, 111, 10)
YAWS = np.radians([0, 45, 90, 135])  # a jaw axis repeats every 180 deg
BLOCK_Z = 0.031                      # upright block's center height (m)


def approved(sim, r, deg):
    """For how many of YAWS does the pre-check approve a pick here, with its
    radius shortcut switched off?"""
    a = np.radians(deg)
    p = np.array([r * np.cos(a), r * np.sin(a), BLOCK_Z])
    return sum(pp.plan_pick(sim, p, yaw, reach=(0, np.inf))[4] for yaw in YAWS)


def _row(deg, radii):
    sim = type("Kinematics", (), {})()
    sim.model = mujoco.MjModel.from_xml_path("menagerie/robotstudio_so101/pick_scene.xml")
    return [approved(sim, r, deg) for r in radii]


def sweep(radii=RADII):
    """Approved-yaw counts, one row per angle and one column per radius."""
    with Pool() as pool:
        return np.array(pool.starmap(_row, [(deg, radii) for deg in ANGLES], chunksize=1))


def reachable(grid):
    """Smallest and largest radius where any pick is approved."""
    hits = RADII[(grid > 0).any(axis=0)]
    return float(hits[0]), float(hits[-1])


def comfortable(grid):
    """The largest (by floor area) radius/angle sector where every yaw is
    approved. Returns ((r_lo, r_hi), (deg_lo, deg_hi))."""
    full = grid == len(YAWS)
    best, area = None, 0.0
    for i in range(len(ANGLES)):
        for j in range(i + 1, len(ANGLES)):
            cols = full[i:j + 1].all(axis=0)
            for k in range(len(RADII)):
                for m in range(k + 1, len(RADII)):
                    if not cols[m] or not cols[k]:
                        break
                    size = (ANGLES[j] - ANGLES[i]) * (RADII[m]**2 - RADII[k]**2)
                    if size > area:
                        best, area = (k, m, i, j), size
    k, m, i, j = best
    return (float(RADII[k]), float(RADII[m])), (float(ANGLES[i]), float(ANGLES[j]))


if __name__ == "__main__":
    grid = sweep()
    print(f"approved yaws out of {len(YAWS)}; radius {RADII[0]}m to {RADII[-1]}m, 1cm per column")
    for deg, row in zip(ANGLES, grid):
        print(f"{deg:+5d}  " + "".join(str(n) if n else "." for n in row))
    lo, hi = reachable(grid)
    (r_lo, r_hi), angles = comfortable(grid)
    print(f"\nREACH_MIN = {lo}\nREACH_MAX = {hi}\nCOMFORT_R = ({r_lo}, {r_hi})\nCOMFORT_ANGLE = {angles}")
