"""Walls of a material: lower-case letters in the grid, and the radio's `wall_model = "material"`."""
import math

import pytest

from mecanum_lab import wifi
from mecanum_lab.sensors import Noise
from mecanum_lab.worlds import MATERIALS, parse_grid

GRID = """\
############
#....c.d...#
#S...c.d...#
#....c.d...#
############"""


def radio(world, **cfg):
    return wifi.Wifi(world, (0.75, 1.25), Noise(1), dict(cfg, shadow_db=0.0))


def test_letters_are_walls_with_their_material():
    world = parse_grid(GRID, 0.5, "mat")
    by = {w.material for w in world.walls}
    assert by == {"", "concrete", "drywall"}
    concrete = [w for w in world.walls if w.material == "concrete"]
    assert len(concrete) == 1 and (concrete[0].x0, concrete[0].x1) == (2.5, 3.0)
    assert set(MATERIALS.values()) >= by - {""}


def test_unknown_letter_still_refused():
    with pytest.raises(ValueError, match="materials"):
        parse_grid("#x#\n#S#", 0.5, "bad")


def test_count_model_is_unchanged():
    world = parse_grid(GRID, 0.5, "mat")
    r = radio(world)
    assert r.wall_loss(5.25, 1.25) == 2 * r.wall_db           # two crossings, as before


def test_material_model_is_length_times_db_per_m():
    world = parse_grid(GRID, 0.5, "mat")
    r = radio(world, wall_model="material")
    straight = 0.5 * wifi.MATERIAL_DB_PER_M["concrete"] + 0.5 * wifi.MATERIAL_DB_PER_M["drywall"]
    assert math.isclose(r.wall_loss(5.25, 1.25), straight)
    r = radio(world, wall_model="material", materials={"drywall": 0.0})
    assert math.isclose(r.wall_loss(5.25, 1.25), 0.5 * wifi.MATERIAL_DB_PER_M["concrete"])
    # a slanted line runs longer inside the same wall
    assert r.wall_loss(5.25, 2.25) > r.wall_loss(5.25, 1.25)
    rssi, _q, d, walls = r.budget(5.25, 1.25)
    assert walls == 2 and math.isclose(rssi, r.tx_dbm - 10 * r.n * math.log10(d) - r.wall_loss(5.25, 1.25))


def test_wall_model_is_checked():
    with pytest.raises(ValueError):
        radio(parse_grid(GRID, 0.5, "mat"), wall_model="walls")
