"""Tests that the reach numbers in config.py still describe the robot model.
If one fails after a model or grasp-geometry change, re-run reach.py."""

import mujoco
import numpy as np

import config as cfg
import reach

SIM = type("Kinematics", (), {})()
SIM.model = mujoco.MjModel.from_xml_path("menagerie/robotstudio_so101/pick_scene.xml")


def test_every_yaw_is_pickable_across_the_comfort_region():
    for r in (cfg.COMFORT_R[0], np.mean(cfg.COMFORT_R), cfg.COMFORT_R[1]):
        for deg in (cfg.COMFORT_ANGLE[0], 0, 30, cfg.COMFORT_ANGLE[1]):
            assert reach.approved(SIM, r, deg) == len(reach.YAWS), f"r={r} angle={deg}"


def test_reach_limits_are_where_picks_stop_working():
    grid = reach.sweep([cfg.REACH_MIN - 0.01, cfg.REACH_MIN, cfg.REACH_MAX, cfg.REACH_MAX + 0.01])
    assert (grid > 0).any(axis=0).tolist() == [False, True, True, False]


def test_regions_are_read_off_the_grid():
    grid = np.zeros((len(reach.ANGLES), len(reach.RADII)), dtype=int)
    grid[3:8, 10:20] = len(reach.YAWS)
    grid[5, 6] = 1           # reachable for one yaw only: extends reach, not comfort
    grid[15, 5:30] = len(reach.YAWS)  # a single angle is no sector
    assert reach.reachable(grid) == (reach.RADII[5], reach.RADII[29])
    assert reach.comfortable(grid) == ((reach.RADII[10], reach.RADII[19]),
                                       (reach.ANGLES[3], reach.ANGLES[7]))


def test_comfortable_sector_excludes_holes():
    grid = np.full((len(reach.ANGLES), len(reach.RADII)), len(reach.YAWS))
    grid[:, 20] = 0
    (lo, hi), _ = reach.comfortable(grid)
    assert not lo <= reach.RADII[20] <= hi
