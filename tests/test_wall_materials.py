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


def test_rack_is_a_material():
    world = parse_grid("#####\n#.r.#\n#S..#\n#####", 0.5, "rack")
    assert {w.material for w in world.walls} == {"", "rack"}
    assert wifi.MATERIAL_DB_PER_M["rack"] < wifi.MATERIAL_DB_PER_M["concrete"]


def test_scan_reports_every_listed_access_point():
    from mecanum_lab.types import Pose
    world = parse_grid(GRID, 0.5, "mat")
    scan = wifi.Scan(world, Noise(1), {"aps": [[0.75, 1.25], {"name": "east", "x": 5.25, "y": 1.25, "tx_dbm": -30.0}],
                                       "shadow_db": 0.0, "wall_model": "material"})
    scan.step("r", Pose(4.25, 1.25, 0.0), 0.1)
    msg = scan.message("r", 1.0)
    names = [a["name"] for a in msg["aps"]]
    assert names == ["ap1", "east"]
    near, far = msg["aps"][1]["rssi_dbm"], msg["aps"][0]["rssi_dbm"]
    assert near > far                                     # east is 1 m away, ap1 3.5 m behind two walls
    assert msg["aps"][0]["walls"] == 2 and msg["aps"][1]["walls"] == 0


def test_scan_position_is_checked():
    with pytest.raises(ValueError):
        wifi.Scan(parse_grid(GRID, 0.5, "mat"), Noise(1), {"aps": [[2.75, 1.25]]})   # inside the concrete wall


def test_engine_publishes_wifi_scan_only_with_aps():
    from mecanum_lab.engine import SimEngine
    from mecanum_lab.ros_bridge import from_ros, load_msgs, to_ros
    from mecanum_lab.types import DEFAULT_CONFIG, Twist, merge
    from mecanum_lab.worlds import load_world
    import copy

    def kinds(extra):
        cfg = copy.deepcopy(DEFAULT_CONFIG)
        merge(cfg, {"wifi": dict({"enabled": True}, **extra)})
        eng = SimEngine(load_world("production", cfg=cfg), cfg, seed=3)
        eng.spawn("muster")
        got = []
        for _ in range(100):
            eng.set_cmd_vel("muster", Twist(vx=0.3))
            eng.step(eng.sub_step)
            got += [(k, p) for k, _r, p in eng.drain()]
        return got

    assert not [p for k, p in kinds({}) if k == "wifiscan"]
    scans = [p for k, p in kinds({"aps": [[5.0, 2.0], [18.75, 1.25]]}) if k == "wifiscan"]
    assert scans and len(scans[-1]["aps"]) == 2
    if load_msgs() is not None:                                  # the ROS form round-trips
        assert from_ros("wifiscan", to_ros(load_msgs(), "wifiscan", scans[-1])) == scans[-1]


def test_scan_does_not_hear_below_its_floor():
    from mecanum_lab.types import Pose
    world = parse_grid(GRID, 0.5, "mat")
    scan = wifi.Scan(world, Noise(1), {"aps": [[0.75, 1.25], [5.25, 1.25]], "shadow_db": 0.0,
                                       "wall_model": "material", "scan_floor_dbm": -40.0})
    scan.step("r", Pose(5.0, 1.25, 0.0), 0.1)
    far, near = scan.message("r", 0.0)["aps"]
    assert far["rssi_dbm"] is None and near["rssi_dbm"] is not None
