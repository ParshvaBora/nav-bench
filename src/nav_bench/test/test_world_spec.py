import math

from nav_bench import world_spec as ws


def test_scenarios_are_deterministic_and_valid():
    a = ws.make_scenarios(20, seed=7)
    b = ws.make_scenarios(20, seed=7)
    assert a == b
    assert ws.make_scenarios(20, seed=8) != a
    for sc in a:
        assert sc.distance >= 6.0
        assert ws.is_free(sc.sx, sc.sy, 0.6)
        assert ws.is_free(sc.gx, sc.gy, 0.6)


def test_walker_paths_never_touch_static_obstacles():
    for w in ws.WALKERS:
        period = 2 * w.length / w.v
        for i in range(400):
            x, y = w.position(period * i / 400)
            assert ws.clearance(x, y) > w.radius + 0.2, (w.name, x, y)


def test_walker_triangle_wave():
    w = ws.Walker("t", 0, 0, 4, 0, 1.0)
    assert w.position(0) == (0, 0)
    assert math.isclose(w.position(2)[0], 2)
    assert math.isclose(w.position(4)[0], 4)
    assert math.isclose(w.position(6)[0], 2)
    assert math.isclose(w.position(8)[0], 0, abs_tol=1e-9)


def test_map_matches_geometry():
    ox, oy, w, h = ws.map_geometry()
    rows = ws.occupancy_rows()
    assert len(rows) == h and all(len(r) == w for r in rows)

    def cell(x, y):
        c = int((x - ox) / ws.MAP_RES)
        r = h - 1 - int((y - oy) / ws.MAP_RES)
        return rows[r][c]

    for b in ws.SHELVES:
        assert cell(b.cx, b.cy) == 0          # shelf centre is occupied
    assert cell(0.0, 0.0) == 254              # main aisle is free
    assert cell(ws.X_HALF + 0.1, 0.0) == 0    # east wall


def test_world_sdf_contains_everything():
    dyn = ws.world_sdf(True)
    sta = ws.world_sdf(False)
    for b in ws.SHELVES:
        assert b.name in dyn and b.name in sta
    for w in ws.WALKERS:
        assert w.name in dyn and w.name not in sta


def test_walker_yields_only_when_robot_close_and_ahead():
    # walker at origin heading +x
    assert ws.walker_should_yield(0, 0, 1, 0, 0.5, 0.1)          # close, ahead
    assert not ws.walker_should_yield(0, 0, 1, 0, -0.5, 0.0)     # close, behind
    assert not ws.walker_should_yield(0, 0, 1, 0, 2.0, 0.0)      # ahead, far
