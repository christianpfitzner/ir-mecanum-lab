"""`wifi.propagation = "rich"`: diffraction, reflection, shadowing and fading on top of the straight-line budget."""
import math

import numpy as np
import pytest

from mecanum_lab import wifi
from mecanum_lab.radio_rich import Walls, knife_edge_db
from mecanum_lab.sensors import Noise
from mecanum_lab.worlds import parse_grid

# a metal wall (opaque) with a free end: behind it only what bends around the end arrives
GRID = """\
################
#..............#
#......m.......#
#......m.......#
#......m.......#
#......m.......#
################"""
AP = (1.25, 1.75)
QUIET = {"cache": False, "shadow_sigma_db": 0.0, "fading_k_db": 1000.0}


def radio(world, propagation="straight", **rich):
    cfg = {"wall_model": "material", "shadow_db": 0.0, "propagation": propagation, "rich": dict(QUIET, **rich)}
    return wifi.Wifi(world, AP, Noise(1), cfg)


def test_knife_edge_textbook_values():
    assert knife_edge_db(-1.0) == 0.0
    assert knife_edge_db(0.0) == pytest.approx(6.0, abs=0.1)          # grazing: 6 dB
    assert knife_edge_db(2.4) == pytest.approx(20.6, abs=0.5)


def test_slab_loss_matches_wifi_chord():
    world = parse_grid(GRID, 0.5, "rich")
    straight = radio(world)
    walls = Walls(world.walls, straight.db_per_m)
    for x, y in ((6.0, 1.25), (6.0, 2.25), (7.25, 0.75)):
        assert float(walls.loss(*AP, x, y)) == pytest.approx(straight.wall_loss(x, y), abs=1e-6)


def test_default_is_the_straight_model():
    world = parse_grid(GRID, 0.5, "rich")
    assert radio(world).rich is None


def test_line_of_sight_close_to_straight():
    world = parse_grid(GRID, 0.5, "rich")
    a, b = radio(world), radio(world, "rich", reflection=False)
    assert b.levels([(3.0, 1.75)])[0] == pytest.approx(a.budget(3.0, 1.75)[0], abs=1.5)


def test_diffraction_fills_the_shadow_behind_the_wall_end():
    world = parse_grid(GRID, 0.5, "rich")
    behind = (6.0, 2.25)
    straight = radio(world).budget(*behind)[0]
    diffracted = radio(world, "rich", reflection=False).levels([behind])[0]
    assert diffracted > straight + 20.0


def test_reflections_only_add_power():
    world = parse_grid(GRID, 0.5, "rich")
    pts = [(3.0, 2.25), (6.0, 2.75), (4.5, 1.25)]
    without = radio(world, "rich", reflection=False).levels(pts)
    with_ = radio(world, "rich").levels(pts)
    assert all(b >= a - 1e-9 for a, b in zip(without, with_)) and max(np.subtract(with_, without)) > 0.1


def test_grid_and_direct_agree():
    world = parse_grid(GRID, 0.5, "rich")
    r = radio(world, "rich", grid=0.1)
    x, y = 3.05, 2.05                                                       # a grid centre
    assert r.budget(x, y)[0] == pytest.approx(r.levels([(x, y)])[0], abs=0.5)


def test_shadowing_is_seeded_and_has_its_sigma():
    world = parse_grid(GRID, 0.5, "rich")
    pts = [(x, y) for x in np.arange(0.6, 7.5, 0.3) for y in np.arange(0.6, 3.0, 0.3)]
    base = np.array(radio(world, "rich").levels(pts))
    one = np.array(radio(world, "rich", shadow_sigma_db=4.0, shadow_corr_m=0.5, seed=3).levels(pts)) - base
    two = np.array(radio(world, "rich", shadow_sigma_db=4.0, shadow_corr_m=0.5, seed=3).levels(pts)) - base
    other = np.array(radio(world, "rich", shadow_sigma_db=4.0, shadow_corr_m=0.5, seed=4).levels(pts)) - base
    assert np.allclose(one, two) and not np.allclose(one, other)
    assert 2.0 < one.std() < 6.0


def test_fast_fading_spreads_the_readings():
    world = parse_grid(GRID, 0.5, "rich")
    r = radio(world, "rich", fading_k_db=6.0)

    class Pose:
        x, y = 3.0, 1.75
    levels = [r.step("muster", Pose, 0.01).rssi_dbm for _ in range(400)]
    mean_power_db = 10 * math.log10(np.mean(10 ** (np.array(levels) / 10)))
    assert 1.5 < np.std(levels) < 6.0
    assert mean_power_db == pytest.approx(r.budget(3.0, 1.75)[0], abs=1.0)  # fading keeps the mean power
