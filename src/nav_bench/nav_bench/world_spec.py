"""Single source of truth for the benchmark warehouse.

The Gazebo world (SDF), the occupancy map Nav2 localises against (PGM+YAML)
and the scenario sampler are all generated from the geometry below, so the
three can never drift apart.  Pure Python: no ROS imports, unit-testable.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass

# Warehouse floor: x in [-X_HALF, X_HALF], y in [-Y_HALF, Y_HALF] (metres).
X_HALF = 8.0
Y_HALF = 5.0
WALL_T = 0.2  # wall thickness


@dataclass(frozen=True)
class Box:
    """Axis-aligned static obstacle: centre (cx, cy), size (sx, sy), height h."""
    name: str
    cx: float
    cy: float
    sx: float
    sy: float
    h: float = 1.5

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        return (abs(x - self.cx) <= self.sx / 2 + margin and
                abs(y - self.cy) <= self.sy / 2 + margin)

    def distance(self, x: float, y: float) -> float:
        dx = max(abs(x - self.cx) - self.sx / 2, 0.0)
        dy = max(abs(y - self.cy) - self.sy / 2, 0.0)
        return math.hypot(dx, dy)


@dataclass(frozen=True)
class Walker:
    """A 'person' that walks back and forth between a and b at speed v (m/s)."""
    name: str
    ax: float
    ay: float
    bx: float
    by: float
    v: float
    radius: float = 0.25

    @property
    def length(self) -> float:
        return math.hypot(self.bx - self.ax, self.by - self.ay)

    def position(self, t: float) -> tuple[float, float]:
        """Reference position at time t (triangle wave a->b->a)."""
        period = 2 * self.length / self.v
        s = (t % period) * self.v
        if s > self.length:
            s = 2 * self.length - s
        f = s / self.length
        return (self.ax + f * (self.bx - self.ax), self.ay + f * (self.by - self.ay))

    @property
    def period(self) -> float:
        return 2 * self.length / self.v

    def turned_back(self, t: float) -> float:
        """Progress time at the same spot but walking the other way (triangle-wave mirror)."""
        return (self.period - t % self.period) % self.period

    def path_distance(self, x: float, y: float) -> float:
        """Distance from (x, y) to the segment this walker walks along."""
        dx, dy = self.bx - self.ax, self.by - self.ay
        f = max(0.0, min(1.0, ((x - self.ax) * dx + (y - self.ay) * dy) / (dx * dx + dy * dy)))
        return math.hypot(x - (self.ax + f * dx), y - (self.ay + f * dy))


YIELD_DIST = 0.8   # a walker pauses if the robot centre is this close ...
YIELD_COS = 0.0    # ... and in front of it (angle to robot < 90 deg from its heading)
PATIENCE_S = 6.0   # ... and turns back after waiting this long (no permanent standoffs)

# Starts and goals keep this far (centre to walker path centre-line) from every walker path:
# walker radius 0.25 + robot radius 0.22 + 0.33 m margin.  Otherwise a scenario can start with
# a person standing on the robot, or a person parked on the goal, which measures the benchmark,
# not the controller.
WALKER_PATH_CLEAR = 0.8


def walker_should_yield(wx: float, wy: float, hx: float, hy: float,
                        rx: float, ry: float) -> bool:
    """Polite pedestrian: stop when the robot is close and ahead.

    (wx, wy) walker position, (hx, hy) its current heading (need not be unit),
    (rx, ry) robot position.  People in the benchmark do not dodge, but they do
    not walk straight through a robot either.
    """
    dx, dy = rx - wx, ry - wy
    d = math.hypot(dx, dy)
    if d > YIELD_DIST:
        return False
    hn = math.hypot(hx, hy)
    if hn < 1e-9 or d < 1e-9:
        return True
    return (dx * hx + dy * hy) / (d * hn) > YIELD_COS


def walls() -> list[Box]:
    t = WALL_T
    return [
        Box("wall_n", 0.0, Y_HALF + t / 2, 2 * X_HALF + 2 * t, t, 2.0),
        Box("wall_s", 0.0, -Y_HALF - t / 2, 2 * X_HALF + 2 * t, t, 2.0),
        Box("wall_e", X_HALF + t / 2, 0.0, t, 2 * Y_HALF, 2.0),
        Box("wall_w", -X_HALF - t / 2, 0.0, t, 2 * Y_HALF, 2.0),
    ]


# Two shelf rows with a cross-aisle gap, plus a few pallets in the main aisle.
SHELVES = [
    Box("shelf_n1", -3.5, 2.5, 5.0, 0.8),
    Box("shelf_n2", 3.5, 2.5, 5.0, 0.8),
    Box("shelf_s1", -4.5, -2.5, 5.0, 0.8),
    Box("shelf_s2", 3.5, -2.5, 5.0, 0.8),
    Box("pallet_1", -6.2, 0.4, 0.9, 0.9, 0.8),
    Box("pallet_2", 5.6, 1.0, 1.0, 1.0, 0.8),
    Box("pallet_3", -2.0, -4.3, 0.8, 0.8, 0.8),
]

WALKERS = [
    Walker("walker_0", -6.0, -0.9, 6.0, -0.9, 0.6),   # along the main aisle
    Walker("walker_1", 0.0, -4.2, 0.0, 4.2, 0.5),     # through both cross-aisle gaps
    Walker("walker_2", -5.5, 3.9, 6.5, 3.9, 0.4),     # north aisle
    Walker("walker_3", -1.5, 1.4, 4.0, -1.3, 0.5),    # diagonal across main aisle
]


def static_obstacles() -> list[Box]:
    return walls() + SHELVES


def clearance(x: float, y: float) -> float:
    """Distance from (x, y) to the nearest static obstacle surface."""
    return min(b.distance(x, y) for b in static_obstacles())


# --------------------------------------------------------------------------
# Occupancy map
# --------------------------------------------------------------------------
MAP_RES = 0.05
MAP_PAD = 0.5  # free border around the walls so the map includes them fully


def map_geometry() -> tuple[float, float, int, int]:
    ox = -X_HALF - WALL_T - MAP_PAD
    oy = -Y_HALF - WALL_T - MAP_PAD
    w = int(round(2 * (X_HALF + WALL_T + MAP_PAD) / MAP_RES))
    h = int(round(2 * (Y_HALF + WALL_T + MAP_PAD) / MAP_RES))
    return ox, oy, w, h


def occupancy_rows() -> list[bytes]:
    """Rows of the PGM, top row first (ROS map convention: y up)."""
    ox, oy, w, h = map_geometry()
    obstacles = static_obstacles()
    rows = []
    for r in range(h):
        y = oy + (h - r - 0.5) * MAP_RES
        row = bytearray(w)
        for c in range(w):
            x = ox + (c + 0.5) * MAP_RES
            occupied = any(b.contains(x, y) for b in obstacles)
            inside = abs(x) <= X_HALF + WALL_T and abs(y) <= Y_HALF + WALL_T
            row[c] = 0 if occupied else (254 if inside else 205)
        rows.append(bytes(row))
    return rows


def write_map(pgm_path: str, yaml_path: str) -> None:
    ox, oy, w, h = map_geometry()
    with open(pgm_path, "wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode())
        for row in occupancy_rows():
            f.write(row)
    import os
    with open(yaml_path, "w") as f:
        f.write(
            f"image: {os.path.basename(pgm_path)}\n"
            f"mode: trinary\nresolution: {MAP_RES}\n"
            f"origin: [{ox:.3f}, {oy:.3f}, 0.0]\n"
            "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")


# --------------------------------------------------------------------------
# Gazebo world
# --------------------------------------------------------------------------
def _box_sdf(b: Box, color: str) -> str:
    return f"""
    <model name="{b.name}"><static>true</static>
      <pose>{b.cx} {b.cy} {b.h / 2} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{b.sx} {b.sy} {b.h}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{b.sx} {b.sy} {b.h}</size></box></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>
      </link>
    </model>"""


# Publishes the model's own world pose (with its name) on /model/<name>/pose.
POSE_PUBLISHER = """      <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
        <publish_model_pose>true</publish_model_pose><publish_link_pose>false</publish_link_pose>
        <publish_collision_pose>false</publish_collision_pose><publish_visual_pose>false</publish_visual_pose>
        <publish_sensor_pose>false</publish_sensor_pose><publish_nested_model_pose>false</publish_nested_model_pose>
        <use_pose_vector_msg>true</use_pose_vector_msg><update_frequency>20</update_frequency>
      </plugin>"""


def _walker_sdf(w: Walker) -> str:
    # Kinematic-ish walker: gravity off, driven by the VelocityControl system,
    # pose reported by the OdometryPublisher system (both bridged to ROS).
    h = 1.7
    return f"""
    <model name="{w.name}">
      <pose>{w.ax} {w.ay} {h / 2 + 0.02} 0 0 0</pose>
      <link name="link">
        <gravity>false</gravity>
        <inertial><mass>60</mass><inertia><ixx>10</ixx><iyy>10</iyy><izz>10</izz></inertia></inertial>
        <collision name="c"><geometry><cylinder><radius>{w.radius}</radius><length>{h}</length></cylinder></geometry>
          <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><cylinder><radius>{w.radius}</radius><length>{h}</length></cylinder></geometry>
          <material><ambient>0.9 0.3 0.1 1</ambient><diffuse>0.9 0.3 0.1 1</diffuse></material></visual>
      </link>
      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"/>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_frame>world</odom_frame><robot_base_frame>{w.name}</robot_base_frame>
        <odom_topic>/model/{w.name}/odometry</odom_topic>
        <odom_publish_frequency>20</odom_publish_frequency><dimensions>2</dimensions>
      </plugin>
    </model>"""


WORLD_NAME = "warehouse"


def world_sdf(with_walkers: bool) -> str:
    models = "".join(_box_sdf(b, "0.5 0.5 0.55 1") for b in walls())
    models += "".join(_box_sdf(b, "0.2 0.4 0.8 1") for b in SHELVES)
    if with_walkers:
        models += "".join(_walker_sdf(w) for w in WALKERS)
    return f"""<?xml version="1.0"?>
<!-- GENERATED by nav_bench/world_spec.py - do not edit by hand -->
<sdf version="1.8">
  <world name="{WORLD_NAME}">
    <physics name="default" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse><direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground_plane"><static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material></visual>
      </link>
    </model>{models}
  </world>
</sdf>
"""


# --------------------------------------------------------------------------
# Scenarios
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class Scenario:
    idx: int
    sx: float
    sy: float
    syaw: float
    gx: float
    gy: float
    gyaw: float

    @property
    def distance(self) -> float:
        return math.hypot(self.gx - self.sx, self.gy - self.sy)


def is_free(x: float, y: float, min_clear: float) -> bool:
    if abs(x) > X_HALF - min_clear or abs(y) > Y_HALF - min_clear:
        return False
    return clearance(x, y) >= min_clear


def clear_of_walkers(x: float, y: float, margin: float = WALKER_PATH_CLEAR) -> bool:
    return all(w.path_distance(x, y) >= margin for w in WALKERS)


def make_scenarios(n: int, seed: int, min_clear: float = 0.6,
                   min_dist: float = 6.0) -> list[Scenario]:
    """Deterministic list of start/goal pairs in free space, far apart, off the walker paths.

    The same list is used for both worlds, so static vs dynamic differ only by the people.
    """
    rng = random.Random(seed)
    out: list[Scenario] = []
    while len(out) < n:
        # round first, then check: the stored (rounded) poses are the ones that must be valid
        sx, sy = round(rng.uniform(-X_HALF, X_HALF), 2), round(rng.uniform(-Y_HALF, Y_HALF), 2)
        gx, gy = round(rng.uniform(-X_HALF, X_HALF), 2), round(rng.uniform(-Y_HALF, Y_HALF), 2)
        if not (is_free(sx, sy, min_clear) and is_free(gx, gy, min_clear)):
            continue
        if not (clear_of_walkers(sx, sy) and clear_of_walkers(gx, gy)):
            continue
        if math.hypot(gx - sx, gy - sy) < min_dist:
            continue
        out.append(Scenario(len(out), sx, sy, round(rng.uniform(-math.pi, math.pi), 2),
                            gx, gy, round(rng.uniform(-math.pi, math.pi), 2)))
    return out


if __name__ == "__main__":  # regenerate assets: python3 -m nav_bench.world_spec <pkg_dir>
    import sys
    pkg = sys.argv[1] if len(sys.argv) > 1 else "."
    write_map(f"{pkg}/maps/warehouse.pgm", f"{pkg}/maps/warehouse.yaml")
    for name, walkers in (("warehouse_static", False), ("warehouse_dynamic", True)):
        with open(f"{pkg}/worlds/{name}.sdf", "w") as f:
            f.write(world_sdf(walkers))
    print("wrote map + worlds to", pkg)
