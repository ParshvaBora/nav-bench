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


def test_benchmark_scenarios_keep_off_walker_paths():
    # no scenario may start or end where a person walks (it would start in contact or
    # end with a person parked on the goal)
    for sc in ws.make_scenarios(60, seed=42):
        for w in ws.WALKERS:
            assert w.path_distance(sc.sx, sc.sy) >= ws.WALKER_PATH_CLEAR, (sc.idx, w.name, "start")
            assert w.path_distance(sc.gx, sc.gy) >= ws.WALKER_PATH_CLEAR, (sc.idx, w.name, "goal")


def test_walker_path_distance():
    w = ws.Walker("t", 0, 0, 4, 0, 1.0)
    assert math.isclose(w.path_distance(2, 1), 1)
    assert math.isclose(w.path_distance(-3, 4), 5)    # beyond the end point a
    assert math.isclose(w.path_distance(7, 4), 5)     # beyond the end point b


def test_turning_back_keeps_position_and_reverses_direction():
    w = ws.Walker("t", 0, 0, 4, 0, 1.0)              # period 8 s
    for t in (1.0, 3.0, 5.5, 7.0, 9.0):
        tb = w.turned_back(t)
        assert all(math.isclose(a, b, abs_tol=1e-9) for a, b in zip(w.position(t), w.position(tb)))
        ahead = w.position(t + 0.1)[0] - w.position(t)[0]
        back = w.position(tb + 0.1)[0] - w.position(tb)[0]
        assert ahead * back < 0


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
