"""The showcase look must not change what the robot senses or bumps into."""
import re
import xml.etree.ElementTree as ET

from nav_bench import showcase as sc
from nav_bench import world_spec as ws

LIDAR_Z_ABOVE_FLOOR = sc.LIDAR_PLANE_Z + 0.010   # base_link sits 1 cm above the floor


def collisions(sdf: str):
    """{model name: [(pose, geometry xml)]} for every collision in a world."""
    root = ET.fromstring(sdf)
    out = {}
    for m in root.iter("model"):
        cols = []
        for c in m.iter("collision"):
            pose = (c.findtext("pose") or "0 0 0 0 0 0").split()
            g = c.find("geometry")[0]
            nums = tuple(round(float(v), 4) for v in re.findall(r"-?\d+\.?\d*", ET.tostring(g, encoding="unicode")))
            cols.append(([float(v) for v in pose], (g.tag, nums)))
        model_pose = [float(v) for v in (m.findtext("pose") or "0 0 0 0 0 0").split()]
        out[m.get("name")] = (cols, model_pose)
    return out


def world_collision_boxes(sdf: str):
    """World-frame (cx, cy, cz, geometry) of every collision, for comparing worlds."""
    out = set()
    for name, (cols, mp) in collisions(sdf).items():
        for pose, geom in cols:
            out.add((name, round(mp[0] + pose[0], 4), round(mp[1] + pose[1], 4),
                     round(mp[2] + pose[2], 4), geom))
    return out


def test_showcase_world_has_the_benchmark_collisions():
    for walkers in (False, True):
        plain = world_collision_boxes(ws.world_sdf(walkers))
        styled = world_collision_boxes(sc.world_sdf(walkers))
        assert plain == styled


def _z_extent(v):
    pose = [float(x) for x in v.findtext("pose").split()]
    g = v.find("geometry")[0]
    if g.tag == "box":
        half = float(g.findtext("size").split()[2]) / 2
    elif g.tag == "cylinder":
        length, r = float(g.findtext("length")), float(g.findtext("radius"))
        # rotated cylinders (wheels caps, headlights) lie on their side
        half = r if abs(pose[3]) > 1 or abs(pose[4]) > 1 else length / 2
    else:
        raise AssertionError(f"unexpected geometry {g.tag}")
    return pose[2] - half, pose[2] + half


def test_robot_shell_stays_below_the_lidar_plane():
    root = ET.fromstring("<link>" + sc.robot_shell() + "</link>")
    tops = [_z_extent(v)[1] for v in root.iter("visual")]
    assert tops and max(tops) < sc.LIDAR_PLANE_Z - 0.02


def test_robot_shell_fits_the_collision_footprint():
    # TB3 Waffle collision box: 0.265 x 0.265 centred at x = -0.064 (plus the exposed wheels)
    root = ET.fromstring("<link>" + sc.robot_shell() + "</link>")
    for v in root.iter("visual"):
        x, y = (float(c) for c in v.findtext("pose").split()[:2])
        assert -0.064 - 0.15 < x < -0.064 + 0.15, v.get("name")
        assert abs(y) < 0.16, v.get("name")


def test_people_show_the_lidar_the_benchmark_cylinder():
    w = ws.WALKERS[0]
    root = ET.fromstring("<link>" + sc.person_visuals(w, 0) + "</link>")
    z_scan = LIDAR_Z_ABOVE_FLOOR - sc.WALKER_Z
    hit = []
    for v in root.iter("visual"):
        g = v.find("geometry")[0]
        lo, hi = _z_extent(v) if g.tag in ("box", "cylinder") else (None, None)
        if lo is not None and lo <= z_scan <= hi:
            hit.append((v.get("name"), g.tag, float(g.findtext("radius") or 0)))
    assert hit == [("coat", "cylinder", w.radius)]


def test_cameras_are_only_added_on_request():
    world = sc.world_sdf(True)
    assert sc.CHASE_CAM not in world
    rec = sc.inject_cameras(world)
    ET.fromstring(rec)
    assert sc.CHASE_CAM in rec and "showcase/overview/image" in rec
