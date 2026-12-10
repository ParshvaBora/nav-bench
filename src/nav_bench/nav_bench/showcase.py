"""Showcase look for demos and videos: a styled robot shell, warehouse and people.

The benchmark worlds (world_spec.world_sdf) stay plain on purpose. Everything here is a
*visual* layer on the same geometry:

  * every collision shape is identical to the benchmark world, so the occupancy map,
    the physics and the footprints are unchanged;
  * Gazebo's gpu_lidar renders the scene, so it sees visuals too. At the lidar's scan
    height (0.16 m above the floor) every showcase object therefore keeps the benchmark
    outline: the racks stand on a solid base, the pallets are solid, the people wear a
    long coat with the same radius as the benchmark cylinder, and the robot shell stays
    below the scan plane.

Showcase runs are for looking at, not for measuring: the README numbers only ever come
from the plain benchmark worlds.

    python3 -m nav_bench.showcase <pkg_dir>      # writes worlds/warehouse_showcase_*.sdf
"""
import math
import random

from nav_bench.world_spec import (SHELVES, WALKERS, WORLD_NAME, X_HALF, Y_HALF, Box, Walker,
                                  walls)

# --------------------------------------------------------------------------
# materials
# --------------------------------------------------------------------------


def mat(rgb, rough=0.6, metal=0.0, emissive=None, spec=0.2):
    r, g, b = rgb
    e = f"<emissive>{emissive[0]} {emissive[1]} {emissive[2]} 1</emissive>" if emissive else ""
    return (f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"
            f"<specular>{spec} {spec} {spec} 1</specular>{e}"
            f"<pbr><metal><metalness>{metal}</metalness><roughness>{rough}</roughness></metal></pbr>"
            f"</material>")


PEARL = (0.90, 0.91, 0.93)
GRAPHITE = (0.10, 0.11, 0.13)
RUBBER = (0.05, 0.05, 0.06)
CYAN = (0.0, 0.85, 1.0)
ORANGE = (1.0, 0.42, 0.08)
RACK_ORANGE = (0.93, 0.38, 0.05)
RACK_BLUE = (0.07, 0.25, 0.62)
CARDBOARD = (0.72, 0.55, 0.36)
CARDBOARD_DARK = (0.60, 0.44, 0.27)
WOOD = (0.55, 0.40, 0.24)
WRAP = (0.80, 0.82, 0.84)
CONCRETE = (0.58, 0.58, 0.60)
ASPHALT = (0.22, 0.23, 0.25)
LANE_YELLOW = (0.98, 0.78, 0.05)
WALKWAY_GREEN = (0.15, 0.62, 0.32)
WALL_LOW = (0.30, 0.36, 0.44)
WALL_HIGH = (0.86, 0.87, 0.88)
SKIN = [(0.87, 0.68, 0.53), (0.63, 0.45, 0.32), (0.45, 0.31, 0.21), (0.95, 0.80, 0.66)]
HIVIS = [(0.80, 0.95, 0.10), (1.0, 0.50, 0.05), (0.80, 0.95, 0.10), (1.0, 0.50, 0.05)]
HELMET = [(0.97, 0.97, 0.97), (0.98, 0.80, 0.05), (0.15, 0.45, 0.85), (0.97, 0.97, 0.97)]
TROUSERS = (0.12, 0.15, 0.25)
REFLECTIVE = (0.85, 0.87, 0.90)


def vis(name, pose, geom, material, cast_shadows=True):
    shadows = "" if cast_shadows else "<cast_shadows>false</cast_shadows>"
    return (f'<visual name="{name}"><pose>{pose}</pose><geometry>{geom}</geometry>'
            f"{material}{shadows}</visual>\n")


def box(sx, sy, sz):
    return f"<box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box>"


def cyl(r, length):
    return f"<cylinder><radius>{r:.4f}</radius><length>{length:.4f}</length></cylinder>"


def sphere(r):
    return f"<sphere><radius>{r:.4f}</radius></sphere>"


def capsule(r, length):
    return f"<capsule><radius>{r:.4f}</radius><length>{length:.4f}</length></capsule>"


def ellipsoid(a, b, c):
    return f"<ellipsoid><radii>{a:.4f} {b:.4f} {c:.4f}</radii></ellipsoid>"


def rounded_rect(prefix, cx, cy, length, width, z0, z1, r, material):
    """Rounded-corner slab from z0 to z1 (two boxes + four corner cylinders)."""
    h, zc = z1 - z0, (z0 + z1) / 2
    out = vis(f"{prefix}_a", f"{cx:.4f} {cy:.4f} {zc:.4f} 0 0 0", box(length - 2 * r, width, h), material)
    out += vis(f"{prefix}_b", f"{cx:.4f} {cy:.4f} {zc:.4f} 0 0 0", box(length, width - 2 * r, h), material)
    for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        x, y = cx + sx * (length / 2 - r), cy + sy * (width / 2 - r)
        out += vis(f"{prefix}_c{i}", f"{x:.4f} {y:.4f} {zc:.4f} 0 0 0", cyl(r, h), material)
    return out


# --------------------------------------------------------------------------
# robot shell (TurtleBot3 Waffle base_link frame: floor at z = -0.010,
# body centred at x = -0.064, wheels at y = +-0.144, lidar scan plane at z = 0.150)
# --------------------------------------------------------------------------
LIDAR_PLANE_Z = 0.150
SHELL_TOP_Z = 0.118


def robot_shell() -> str:
    cx, length, width = -0.064, 0.272, 0.262
    out = ""
    # graphite chassis skirt, 1 cm ground clearance
    out += rounded_rect("shell_skirt", cx, 0, length, width, 0.000, 0.058, 0.045, mat(GRAPHITE, 0.5))
    # glowing waist band
    out += rounded_rect("shell_band", cx, 0, length + 0.004, width + 0.004, 0.058, 0.064, 0.047,
                        mat(CYAN, 0.3, emissive=CYAN))
    # pearl-white upper shell
    out += rounded_rect("shell_upper", cx, 0, length - 0.010, width - 0.010, 0.064, 0.112, 0.042,
                        mat(PEARL, 0.25, spec=0.6))
    # rubber top deck
    out += rounded_rect("shell_deck", cx, 0, length - 0.070, width - 0.070, 0.112, SHELL_TOP_Z, 0.025,
                        mat(RUBBER, 0.9))
    # status ring around the lidar puck (the stock lidar mesh sits on top of it)
    out += vis("shell_lidar_ring", f"-0.064 0 {SHELL_TOP_Z + 0.002:.4f} 0 0 0", cyl(0.060, 0.004),
               mat(CYAN, 0.3, emissive=CYAN))
    out += vis("shell_lidar_base", f"-0.064 0 {SHELL_TOP_Z + 0.004:.4f} 0 0 0", cyl(0.052, 0.006),
               mat(GRAPHITE, 0.4))
    front, rear = cx + length / 2, cx - length / 2
    # orange front bumper and black rear bumper
    out += vis("shell_bumper", f"{front + 0.004:.4f} 0 0.030 0 0 0", box(0.014, width - 0.090, 0.034),
               mat(ORANGE, 0.5))
    out += vis("shell_rear_bumper", f"{rear - 0.003:.4f} 0 0.030 0 0 0", box(0.010, width - 0.090, 0.030),
               mat(RUBBER, 0.8))
    # headlights and tail lights
    for side, y in (("l", 0.075), ("r", -0.075)):
        out += vis(f"shell_head_{side}", f"{front - 0.001:.4f} {y} 0.088 0 1.5708 0", cyl(0.014, 0.008),
                   mat((1, 1, 1), 0.2, emissive=(1, 1, 0.95)), cast_shadows=False)
        out += vis(f"shell_tail_{side}", f"{rear + 0.001:.4f} {y} 0.088 0 0 0", box(0.006, 0.040, 0.010),
                   mat((1, 0.05, 0.05), 0.3, emissive=(1, 0.05, 0.05)), cast_shadows=False)
    # wheel hub caps so the exposed wheels read as part of the design
    for side, y in (("l", 0.154), ("r", -0.154)):
        out += vis(f"shell_hub_{side}", f"0 {y} 0.023 1.5708 0 0", cyl(0.018, 0.004), mat(ORANGE, 0.4))
    return out


def robot_sdf_with_shell(sdf: str) -> str:
    """Replace the stock Waffle body mesh with the showcase shell (visuals only)."""
    import re
    sdf, n = re.subn(r'<visual name="base_visual">.*?</visual>', robot_shell(), sdf, count=1, flags=re.S)
    if n != 1:
        raise RuntimeError("could not find base_visual in the robot SDF")
    return sdf


# --------------------------------------------------------------------------
# people
# --------------------------------------------------------------------------
WALKER_Z = 0.87   # model origin height used by world_spec / scenario_runner


def person_visuals(w: Walker, i: int) -> str:
    """Stylised warehouse worker in a hi-vis coat; model frame faces +x.

    The coat is a cylinder with the walker's collision radius from 0.10 m up, so the
    lidar sees the same circle as in the benchmark world.
    """
    z = -WALKER_Z   # floor in model frame
    hv, skin, hat = mat(HIVIS[i % 4], 0.55), mat(SKIN[i % 4], 0.7), mat(HELMET[i % 4], 0.3, spec=0.5)
    out = ""
    for side, y in (("l", 0.08), ("r", -0.08)):
        out += vis(f"leg_{side}", f"0 {y} {z + 0.06:.3f} 0 0 0", cyl(0.06, 0.12), mat(TROUSERS, 0.8))
        out += vis(f"shoe_{side}", f"0.04 {y} {z + 0.025:.3f} 0 0 0", box(0.16, 0.09, 0.05), mat(RUBBER, 0.8))
    out += vis("coat", f"0 0 {z + 0.60:.3f} 0 0 0", cyl(w.radius, 1.00), hv)
    for k, h in enumerate((0.40, 0.70)):
        out += vis(f"band_{k}", f"0 0 {z + h:.3f} 0 0 0", cyl(w.radius + 0.003, 0.05),
                   mat(REFLECTIVE, 0.15, metal=0.6, spec=0.9))
    out += vis("shoulders", f"0 0 {z + 1.12:.3f} 0 0 0", ellipsoid(0.19, w.radius + 0.01, 0.13), hv)
    for side, y in (("l", w.radius + 0.03), ("r", -w.radius - 0.03)):
        out += vis(f"arm_{side}", f"0 {y} {z + 0.88:.3f} 0 0 0", capsule(0.055, 0.40), hv)
        out += vis(f"hand_{side}", f"0 {y} {z + 0.60:.3f} 0 0 0", sphere(0.05), skin)
    out += vis("neck", f"0 0 {z + 1.26:.3f} 0 0 0", cyl(0.05, 0.10), skin)
    out += vis("head", f"0 0 {z + 1.42:.3f} 0 0 0", ellipsoid(0.105, 0.095, 0.12), skin)
    for side, y in (("l", 0.035), ("r", -0.035)):
        out += vis(f"eye_{side}", f"0.098 {y} {z + 1.44:.3f} 0 0 0", sphere(0.012), mat(RUBBER, 0.3),
                   cast_shadows=False)
    out += vis("helmet", f"0 0 {z + 1.49:.3f} 0 0 0", ellipsoid(0.12, 0.11, 0.09), hat)
    out += vis("brim", f"0.03 0 {z + 1.47:.3f} 0 0 0", cyl(0.13, 0.012), hat)
    return out


def _walker_sdf(w: Walker, i: int) -> str:
    h = 1.7
    return f"""
    <model name="{w.name}">
      <pose>{w.ax} {w.ay} {WALKER_Z} 0 0 0</pose>
      <link name="link">
        <gravity>false</gravity>
        <inertial><mass>60</mass><inertia><ixx>10</ixx><iyy>10</iyy><izz>10</izz></inertia></inertial>
        <collision name="c"><geometry><cylinder><radius>{w.radius}</radius><length>{h}</length></cylinder></geometry>
          <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>
        {person_visuals(w, i)}
      </link>
      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"/>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_frame>world</odom_frame><robot_base_frame>{w.name}</robot_base_frame>
        <odom_topic>/model/{w.name}/odometry</odom_topic>
        <odom_publish_frequency>20</odom_publish_frequency><dimensions>2</dimensions>
      </plugin>
    </model>"""


# --------------------------------------------------------------------------
# static scenery
# --------------------------------------------------------------------------
def _static_model(name, x, y, collision, visuals):
    return f"""
    <model name="{name}"><static>true</static>
      <pose>{x} {y} 0 0 0 0</pose>
      <link name="link">
        {collision}
        {visuals}
      </link>
    </model>"""


def _collision(b: Box) -> str:
    return (f'<collision name="c"><pose>0 0 {b.h / 2} 0 0 0</pose>'
            f"<geometry>{box(b.sx, b.sy, b.h)}</geometry></collision>")


def wall_model(b: Box) -> str:
    split = 1.0
    v = vis("low", f"0 0 {split / 2} 0 0 0", box(b.sx, b.sy, split), mat(WALL_LOW, 0.8))
    v += vis("stripe", f"0 0 {split + 0.04} 0 0 0", box(b.sx, b.sy, 0.08), mat(LANE_YELLOW, 0.6))
    hi = b.h - split - 0.08
    v += vis("high", f"0 0 {split + 0.08 + hi / 2} 0 0 0", box(b.sx, b.sy, hi), mat(WALL_HIGH, 0.9))
    return _static_model(b.name, b.cx, b.cy, _collision(b), v)


def _cartons(prefix, x0, x1, y0, y1, z0, height, rng, fill=0.85):
    """A row of cardboard cartons resting on a pallet between x0..x1, y0..y1 from z0."""
    out, x, k = "", x0, 0
    while x < x1 - 0.2:
        w = min(rng.choice((0.38, 0.45, 0.55)), x1 - x)
        if rng.random() < fill:
            hh = height * rng.uniform(0.6, 1.0)
            depth = (y1 - y0) * rng.uniform(0.85, 1.0)
            col = CARDBOARD if rng.random() < 0.6 else CARDBOARD_DARK
            out += vis(f"{prefix}_{k}", f"{x + w / 2:.3f} {(y0 + y1) / 2:.3f} {z0 + hh / 2:.3f} 0 0 0",
                       box(w - 0.02, depth, hh), mat(col, 0.85))
        x += w
        k += 1
    return out


def rack_model(b: Box, rng: random.Random) -> str:
    """Pallet racking on a solid safety plinth (the plinth is what the lidar sees)."""
    hx, hy = b.sx / 2, b.sy / 2
    plinth = 0.20
    v = vis("plinth", f"0 0 {plinth / 2} 0 0 0", box(b.sx, b.sy, plinth), mat((0.35, 0.36, 0.38), 0.9))
    for s, y in (("n", hy - 0.02), ("s", -hy + 0.02)):
        v += vis(f"curb_{s}", f"0 {y} {plinth + 0.005} 0 0 0", box(b.sx, 0.04, 0.01), mat(LANE_YELLOW, 0.5))
    bays = max(1, round(b.sx / 1.25))
    bay = b.sx / bays
    top = 2.4
    for k in range(bays + 1):
        x = -hx + k * bay
        for s, y in (("n", hy - 0.04), ("s", -hy + 0.04)):
            v += vis(f"up_{k}{s}", f"{x:.3f} {y:.3f} {plinth + (top - plinth) / 2:.3f} 0 0 0",
                     box(0.08, 0.08, top - plinth), mat(RACK_BLUE, 0.4, metal=0.5))
    levels = (plinth, 0.95, 1.70)
    for j, z in enumerate(levels):
        if j > 0:
            for s, y in (("n", hy - 0.04), ("s", -hy + 0.04)):
                v += vis(f"beam_{j}{s}", f"0 {y:.3f} {z - 0.06:.3f} 0 0 0", box(b.sx, 0.06, 0.12),
                         mat(RACK_ORANGE, 0.4, metal=0.4))
        for k in range(bays):
            x0 = -hx + k * bay + 0.06
            x1 = x0 + bay - 0.12
            if j == 2 and rng.random() < 0.3:
                continue   # some empty top bays
            v += vis(f"pallet_{j}_{k}", f"{(x0 + x1) / 2:.3f} 0 {z + 0.07:.3f} 0 0 0",
                     box(x1 - x0, b.sy - 0.12, 0.14), mat(WOOD, 0.9))
            v += _cartons(f"carton_{j}_{k}", x0, x1, -hy + 0.08, hy - 0.08, z + 0.14,
                          0.55 if j < 2 else 0.5, rng)
    return _static_model(b.name, b.cx, b.cy, _collision(b), v)


def pallet_model(b: Box, rng: random.Random) -> str:
    """Stretch-wrapped pallet load; solid over its whole footprint like the benchmark box."""
    v = vis("pallet", "0 0 0.07 0 0 0", box(b.sx, b.sy, 0.14), mat(WOOD, 0.9))
    v += vis("load", f"0 0 {0.14 + (b.h - 0.14) / 2:.3f} 0 0 0", box(b.sx, b.sy, b.h - 0.14),
             mat(WRAP, 0.25, spec=0.7))
    v += vis("label", f"{b.sx / 2 + 0.001:.3f} 0 {b.h * 0.6:.3f} 0 0 0", box(0.002, 0.25, 0.18),
             mat((0.97, 0.97, 0.97), 0.6), cast_shadows=False)
    return _static_model(b.name, b.cx, b.cy, _collision(b), v)


def floor_model() -> str:
    """Concrete floor, yellow lane lines and green pedestrian walkways (visual only)."""
    z = 0.0005
    v = vis("concrete", f"0 0 {z} 0 0 0", box(2 * X_HALF, 2 * Y_HALF, 0.001), mat(CONCRETE, 0.85),
            cast_shadows=False)
    # yellow lane edges along the main aisle and the two side aisles
    for k, y in enumerate((1.95, -1.95, 3.05, -3.05)):
        v += vis(f"lane_{k}", f"0 {y} {z + 0.001} 0 0 0", box(2 * X_HALF - 0.6, 0.07, 0.001),
                 mat(LANE_YELLOW, 0.6), cast_shadows=False)
    # dashed green walkway along every walker path
    for i, w in enumerate(WALKERS):
        length = w.length
        yaw = math.atan2(w.by - w.ay, w.bx - w.ax)
        n = int(length / 0.6)
        for k in range(n + 1):
            t = k / max(n, 1)
            x, y = w.ax + t * (w.bx - w.ax), w.ay + t * (w.by - w.ay)
            v += vis(f"walk_{i}_{k}", f"{x:.3f} {y:.3f} {z + 0.0015} 0 0 {yaw:.4f}",
                     box(0.35, 0.55, 0.001), mat(WALKWAY_GREEN, 0.7), cast_shadows=False)
    return f"""
    <model name="showcase_floor"><static>true</static>
      <link name="link">
        {v}
      </link>
    </model>"""


# --------------------------------------------------------------------------
# cameras for recording (injected by the launch file only when recording)
# --------------------------------------------------------------------------
CHASE_CAM = "showcase_chase_cam"
CHASE_HEIGHT = 3.5
CHASE_PITCH = 0.95   # rad below horizontal


def _camera(name, topic, w, h, hfov, rate, pitch):
    return f"""
        <sensor name="{name}" type="camera">
          <pose>0 0 0 0 {pitch} 0</pose>
          <always_on>true</always_on><update_rate>{rate}</update_rate><topic>{topic}</topic>
          <camera>
            <horizontal_fov>{hfov}</horizontal_fov>
            <image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>80</far></clip>
            <anti_aliasing>4</anti_aliasing>
          </camera>
        </sensor>"""


def camera_models(width=1280, height=720, fps=30) -> str:
    """A kinematic 'drone' camera that showcase_camera.py flies behind the robot, plus a
    fixed overview camera above one corner of the warehouse."""
    ox, oy, oz = -X_HALF - 1.8, -Y_HALF - 2.0, 9.0
    yaw = math.atan2(-oy, -ox)
    pitch = math.atan2(oz, math.hypot(ox, oy)) - 0.08
    return f"""
    <model name="{CHASE_CAM}">
      <pose>-8 -5 {CHASE_HEIGHT} 0 0 0</pose>
      <link name="link">
        <gravity>false</gravity>
        <inertial><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>
        {_camera("chase", "showcase/chase/image", width, height, 0.95, fps, CHASE_PITCH)}
      </link>
      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"/>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_frame>world</odom_frame><robot_base_frame>{CHASE_CAM}</robot_base_frame>
        <odom_topic>/model/{CHASE_CAM}/odometry</odom_topic>
        <odom_publish_frequency>30</odom_publish_frequency><dimensions>3</dimensions>
      </plugin>
    </model>
    <model name="showcase_overview_cam"><static>true</static>
      <pose>{ox} {oy} {oz} 0 0 {yaw:.4f}</pose>
      <link name="link">
        {_camera("overview", "showcase/overview/image", 640, 360, 1.15, 10, round(pitch, 4))}
      </link>
    </model>"""


# --------------------------------------------------------------------------
# world
# --------------------------------------------------------------------------
def world_sdf(with_walkers: bool, seed: int = 3) -> str:
    rng = random.Random(seed)
    models = floor_model()
    models += "".join(wall_model(b) for b in walls())
    for b in SHELVES:
        models += rack_model(b, rng) if b.name.startswith("shelf") else pallet_model(b, rng)
    if with_walkers:
        models += "".join(_walker_sdf(w, i) for i, w in enumerate(WALKERS))
    lights = "".join(f"""
    <light type="point" name="lamp_{i}">
      <pose>{x} {y} 4.5 0 0 0</pose><cast_shadows>false</cast_shadows>
      <diffuse>0.35 0.34 0.32 1</diffuse><specular>0.1 0.1 0.1 1</specular>
      <attenuation><range>14</range><constant>0.6</constant><linear>0.05</linear><quadratic>0.005</quadratic></attenuation>
    </light>""" for i, (x, y) in enumerate(((-4.5, -2.5), (4.5, -2.5), (-4.5, 2.5), (4.5, 2.5))))
    return f"""<?xml version="1.0"?>
<!-- GENERATED by nav_bench/showcase.py - do not edit by hand. Demo/video only: the
     benchmark itself always uses warehouse_static.sdf / warehouse_dynamic.sdf. -->
<sdf version="1.9">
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
    <scene>
      <ambient>0.55 0.55 0.58 1</ambient>
      <background>0.78 0.82 0.87 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows><pose>0 0 12 0 0 0</pose>
      <diffuse>0.85 0.83 0.78 1</diffuse><specular>0.3 0.3 0.3 1</specular>
      <direction>-0.4 0.25 -0.88</direction>
    </light>{lights}
    <model name="ground_plane"><static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          {mat(ASPHALT, 0.95)}<cast_shadows>false</cast_shadows></visual>
      </link>
    </model>{models}
  </world>
</sdf>
"""


def inject_cameras(world: str, **kw) -> str:
    head, sep, tail = world.rpartition("  </world>")
    return head + camera_models(**kw) + "\n" + sep + tail


if __name__ == "__main__":  # python3 -m nav_bench.showcase <pkg_dir>
    import sys
    pkg = sys.argv[1] if len(sys.argv) > 1 else "."
    for name, walkers in (("warehouse_showcase_static", False), ("warehouse_showcase_dynamic", True)):
        with open(f"{pkg}/worlds/{name}.sdf", "w") as f:
            f.write(world_sdf(walkers))
    print("wrote showcase worlds to", pkg)
