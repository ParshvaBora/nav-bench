"""Runs a seeded list of navigation scenarios and logs one CSV row per run.

For each scenario:
  1. freeze the walkers, teleport the robot (and the walkers) to their start poses,
  2. re-initialise AMCL with the true start pose and clear both costmaps,
  3. release the walkers and send a NavigateToPose goal at the same instant, then watch
     the goal until it finishes or times out,
  4. record ground-truth trajectory, commanded velocities, clearance and CPU.

Everything uses simulation time, and the people only start moving when the goal is
sent, so a scenario looks the same however fast the host runs Gazebo.  Scenarios already
in the output CSV (same controller, world and seed) are skipped, so re-running resumes
instead of duplicating rows.  Optionally a per-run trace (JSON) is written for plotting.
"""
from __future__ import annotations

import csv
import json
import math
import os
import subprocess
import time

import psutil
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from nav_bench import metrics
from nav_bench.world_spec import WALKERS, WORLD_NAME, make_scenarios

CSV_FIELDS = [
    "controller", "world", "scenario", "seed", "start_x", "start_y", "goal_x", "goal_y",
    "straight_dist", "status", "success", "time_s", "path_len", "path_ratio",
    "final_err", "min_clear", "mean_clear", "contacts", "min_walker_dist",
    "rms_lin_acc", "rms_ang_acc", "cpu_pct", "recoveries", "walker_contacts",
]


def logged_scenarios(path: str, controller: str, world: str, seed: int) -> set[int]:
    """Scenario indices already in the CSV for this controller/world/seed."""
    if not os.path.exists(path):
        return set()
    with open(path, newline="") as f:
        return {int(r["scenario"]) for r in csv.DictReader(f)
                if r["controller"] == controller and r["world"] == world and int(r["seed"]) == seed}


def yaw_to_quat(yaw: float):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


READY_TIMEOUT_EXIT = 3


class ReadyTimeout(RuntimeError):
    pass


class ScenarioRunner(Node):
    def __init__(self):
        super().__init__("scenario_runner")
        p = self.declare_parameter
        self.controller = p("controller", "unknown").value
        self.world = p("world", "static").value
        self.n = p("num_scenarios", 10).value
        self.seed = p("seed", 42).value
        self.first = p("first_scenario", 0).value
        self.out_csv = p("output_csv", "/ws/results/raw/results.csv").value
        self.trace_dir = p("trace_dir", "").value
        self.trace_n = p("trace_first_n", 5).value  # traces are big; keep the first few
        self.timeout = p("timeout_s", 150.0).value
        self.robot_name = p("robot_name", "turtlebot3_waffle").value
        # robot body rectangle in base_link: x_min, x_max, y_min, y_max
        self.body = tuple(p("robot_body", list(metrics.TB3_WAFFLE_BODY)).value)
        self.lidar_xy = (p("lidar_x", -0.064).value, p("lidar_y", 0.0).value)
        self.contact_threshold = p("contact_threshold", 0.03).value
        self.walker_contact_threshold = p("walker_contact_threshold", 0.01).value
        self.goal_tolerance = p("goal_tolerance", 0.5).value  # see scripts/analyze.py SUCCESS_RADIUS_M
        self.cpu_proc_name = p("cpu_process", "controller_server").value
        # wall-clock limit for Nav2 bringup; on expiry exit with READY_TIMEOUT_EXIT so the
        # benchmark script can relaunch the simulator (bringup occasionally aborts when the
        # first AMCL pose arrives after the costmap's transform timeout)
        self.ready_timeout = p("ready_timeout_s", 240.0).value

        self.gt = None          # latest ground-truth (x, y, yaw) of the robot
        self.walkers = {}       # name -> (x, y)
        self.rec = None         # per-run recording buffers, None when idle
        self.create_subscription(TFMessage, "/gz_poses", self.on_poses, 10)
        for w in WALKERS:
            self.create_subscription(Odometry, f"/model/{w.name}/odometry",
                                     lambda m, n=w.name: self.on_walker(n, m), 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        # controller output before the velocity smoother, so smoothness reflects the controller
        self.create_subscription(TwistStamped, "/cmd_vel_nav", self.on_cmd_stamped, 10)

        self.create_subscription(Path, "/plan", self.on_plan, 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.clear_g = self.create_client(ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap")
        self.clear_l = self.create_client(ClearEntireCostmap, "/local_costmap/clear_entirely_local_costmap")
        self.walker_reset = self.create_client(Trigger, "/walkers/reset")
        self.walker_start = self.create_client(Trigger, "/walkers/start")
        self.cpu_proc = None

    # ------------------------------------------------------------------ io
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_poses(self, msg: TFMessage):
        for tf in msg.transforms:
            t, q = tf.transform.translation, tf.transform.rotation
            if tf.child_frame_id == self.robot_name:
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                self.gt = (t.x, t.y, yaw)
                if self.rec is not None:
                    self.rec["xs"].append(t.x)
                    self.rec["ys"].append(t.y)
                    self.rec["pt"].append(self.now())
        if self.rec is not None and self.gt is not None and self.walkers:
            rx, ry, ryaw = self.gt
            d = min(metrics.walker_gap(rx, ry, ryaw, x, y, w.radius, self.body)
                    for w in WALKERS if w.name in self.walkers
                    for (x, y) in [self.walkers[w.name]])
            self.rec["walker_d"].append(d)
            if self.rec.get("trace") is not None:
                self.rec["trace"]["walkers"].append(
                    [round(self.now() - self.rec["t0"], 2)] +
                    [list(map(lambda v: round(v, 3), self.walkers.get(w.name, (0, 0)))) for w in WALKERS])

    def on_walker(self, name: str, msg: Odometry):
        p = msg.pose.pose.position
        self.walkers[name] = (p.x, p.y)

    def on_scan(self, msg: LaserScan):
        if self.rec is None:
            return
        c = metrics.body_clearance(msg.ranges, msg.angle_min, msg.angle_increment,
                                   self.lidar_xy[0], self.lidar_xy[1], self.body,
                                   msg.range_min, msg.range_max)
        if math.isfinite(c):
            self.rec["clear"].append(c)
        tr = self.rec.get("trace")
        if tr is not None and self.gt is not None and len(tr["scan"]) < 4000:
            # sub-sampled scan points in the map frame (ground truth pose), for the GIF
            x, y, yaw = self.gt
            pts = []
            for i in range(0, len(msg.ranges), 6):
                r = msg.ranges[i]
                if msg.range_min < r < min(msg.range_max, 6.0):
                    a = yaw + msg.angle_min + i * msg.angle_increment
                    pts.append([round(x + r * math.cos(a), 2), round(y + r * math.sin(a), 2)])
            tr["scan"].append([round(self.now() - self.rec["t0"], 2), pts])

    def on_cmd(self, msg: Twist):
        if self.rec is not None:
            self.rec["ct"].append(self.now())
            self.rec["cv"].append(msg.linear.x)
            self.rec["cw"].append(msg.angular.z)

    def on_cmd_stamped(self, msg: TwistStamped):
        self.on_cmd(msg.twist)

    def on_plan(self, msg: Path):
        tr = self.rec.get("trace") if self.rec is not None else None
        if tr is not None and not tr["plan"]:
            tr["plan"] = [[round(p.pose.position.x, 2), round(p.pose.position.y, 2)]
                          for p in msg.poses[::5]]

    # ------------------------------------------------------------- helpers
    def spin_for(self, seconds: float):
        """Spin for `seconds` of simulation time (falls back to wall time guard)."""
        end = self.now() + seconds
        wall_end = time.monotonic() + seconds * 20 + 5
        while self.now() < end and time.monotonic() < wall_end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_future(self, fut, wall_timeout: float = 30.0):
        end = time.monotonic() + wall_timeout
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result() if fut.done() else None

    def gz_set_pose(self, name: str, x: float, y: float, z: float, yaw: float) -> bool:
        qx, qy, qz, qw = yaw_to_quat(yaw)
        req = (f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
               f'orientation: {{x: {qx}, y: {qy}, z: {qz}, w: {qw}}}')
        # the gz service call occasionally times out under load; retry before giving up
        for attempt in range(3):
            r = subprocess.run(["gz", "service", "-s", f"/world/{WORLD_NAME}/set_pose",
                                "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                                "--timeout", "3000", "--req", req],
                               capture_output=True, text=True)
            if "true" in r.stdout:
                return True
            self.get_logger().warning(
                f"set_pose {name} failed (attempt {attempt + 1}): {r.stdout.strip()} {r.stderr.strip()}")
        return False

    def find_cpu_proc(self):
        for proc in psutil.process_iter(["name", "cmdline"]):
            cmd = " ".join(proc.info.get("cmdline") or [])
            if self.cpu_proc_name in (proc.info.get("name") or "") or \
               f"__node:={self.cpu_proc_name}" in cmd or cmd.endswith(self.cpu_proc_name):
                return proc
        return None

    def publish_initial_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        _, _, qz, qw = yaw_to_quat(yaw)
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = qz, qw
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.01
        cov[35] = 0.005
        msg.pose.covariance = cov
        self.init_pub.publish(msg)

    # ----------------------------------------------------------------- run
    def wait_ready(self):
        self.get_logger().info("waiting for Nav2 and Gazebo ...")
        deadline = time.monotonic() + self.ready_timeout

        def check_deadline():
            if time.monotonic() > deadline:
                raise ReadyTimeout(f"Nav2 not active after {self.ready_timeout:.0f} s")

        while not self.nav.wait_for_server(timeout_sec=1.0):
            check_deadline()
            rclpy.spin_once(self, timeout_sec=0.1)
        while self.gt is None:
            check_deadline()
            rclpy.spin_once(self, timeout_sec=0.1)
        # the action server exists before bt_navigator is active; goals sent before
        # activation are rejected, so wait for the lifecycle manager to report active
        is_active = self.create_client(Trigger, "/lifecycle_manager_nav2/is_active")
        while True:
            if is_active.wait_for_service(timeout_sec=1.0):
                res = self.wait_future(is_active.call_async(Trigger.Request()), 5.0)
                if res is not None and res.success:
                    break
            check_deadline()
            self.spin_for(1.0)
        self.cpu_proc = self.find_cpu_proc()
        if self.cpu_proc is None:
            self.get_logger().warning(f"process '{self.cpu_proc_name}' not found; cpu_pct will be NaN")
        self.get_logger().info("ready")

    def call_trigger(self, client, what: str) -> bool:
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warning(f"{what} service not available")
            return False
        res = self.wait_future(client.call_async(Trigger.Request()))
        return res is not None and res.success

    def reset_to(self, sc):
        # freeze the walkers first so nothing walks around while we rearrange the scene
        if self.world == "dynamic":
            self.call_trigger(self.walker_reset, "/walkers/reset")
        # stop the robot where it is, then move everything to the scenario start
        for _ in range(3):
            self.gz_set_pose(self.robot_name, sc.sx, sc.sy, 0.02, sc.syaw)
            self.spin_for(0.3)
            if self.gt and math.hypot(self.gt[0] - sc.sx, self.gt[1] - sc.sy) < 0.05:
                break
        if self.world == "dynamic":
            for w in WALKERS:
                self.gz_set_pose(w.name, w.ax, w.ay, 0.87, 0.0)
        for _ in range(3):
            self.publish_initial_pose(sc.sx, sc.sy, sc.syaw)
            self.spin_for(0.3)
        for cli in (self.clear_g, self.clear_l):
            if cli.wait_for_service(timeout_sec=2.0):
                self.wait_future(cli.call_async(ClearEntireCostmap.Request()))
        self.spin_for(1.0)

    def run_one(self, sc, writer):
        self.reset_to(sc)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = sc.gx, sc.gy
        _, _, qz, qw = yaw_to_quat(sc.gyaw)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = qz, qw

        want_trace = bool(self.trace_dir) and sc.idx < self.trace_n
        self.rec = {"xs": [], "ys": [], "pt": [], "ct": [], "cv": [], "cw": [],
                    "clear": [], "walker_d": [], "t0": self.now(), "recoveries": 0,
                    "trace": {"plan": [], "walkers": [], "scan": [], "robot": []} if want_trace else None}
        if self.cpu_proc is not None:
            try:
                self.cpu_proc.cpu_percent(None)
                cpu_t0 = sum(self.cpu_proc.cpu_times()[:2])
            except psutil.Error:
                self.cpu_proc = None
        wall0 = time.monotonic()

        def on_feedback(fb):
            self.rec["recoveries"] = fb.feedback.number_of_recoveries

        # people and robot set off together
        if self.world == "dynamic" and not self.call_trigger(self.walker_start, "/walkers/start"):
            self.get_logger().error("could not start the walkers; this run is not comparable")
        handle = None
        for _ in range(3):  # a rejection is an infrastructure hiccup, not a controller failure
            handle = self.wait_future(self.nav.send_goal_async(goal, feedback_callback=on_feedback))
            if handle is not None and handle.accepted:
                break
            self.spin_for(2.0)
        status = "rejected"
        if handle is not None and handle.accepted:
            res_fut = handle.get_result_async()
            t_end = self.rec["t0"] + self.timeout
            while not res_fut.done() and self.now() < t_end:
                rclpy.spin_once(self, timeout_sec=0.05)
            if res_fut.done():
                status = {GoalStatus.STATUS_SUCCEEDED: "succeeded",
                          GoalStatus.STATUS_ABORTED: "aborted",
                          GoalStatus.STATUS_CANCELED: "canceled"}.get(res_fut.result().status, "other")
            else:
                status = "timeout"
                self.wait_future(handle.cancel_goal_async(), 10.0)
        elapsed = self.now() - self.rec["t0"]
        wall = time.monotonic() - wall0
        cpu = float("nan")
        if self.cpu_proc is not None:
            try:
                cpu = 100.0 * (sum(self.cpu_proc.cpu_times()[:2]) - cpu_t0) / max(wall, 1e-3)
            except psutil.Error:
                pass

        r = self.rec
        self.rec = None
        fx, fy = (r["xs"][-1], r["ys"][-1]) if r["xs"] else (sc.sx, sc.sy)
        final_err = math.hypot(fx - sc.gx, fy - sc.gy)
        plen = metrics.path_length(r["xs"], r["ys"])
        success = status == "succeeded" and final_err <= self.goal_tolerance
        row = {
            "controller": self.controller, "world": self.world, "scenario": sc.idx, "seed": self.seed,
            "start_x": sc.sx, "start_y": sc.sy, "goal_x": sc.gx, "goal_y": sc.gy,
            "straight_dist": round(sc.distance, 3), "status": status, "success": int(success),
            "time_s": round(elapsed, 3), "path_len": round(plen, 3),
            "path_ratio": round(plen / sc.distance, 3) if sc.distance else float("nan"),
            "final_err": round(final_err, 3),
            "min_clear": round(min(r["clear"]), 3) if r["clear"] else float("nan"),
            "mean_clear": round(sum(r["clear"]) / len(r["clear"]), 3) if r["clear"] else float("nan"),
            "contacts": metrics.contact_events(r["clear"], self.contact_threshold),
            "min_walker_dist": round(min(r["walker_d"]), 3) if r["walker_d"] else float("nan"),
            "rms_lin_acc": round(metrics.rms_derivative(r["ct"], r["cv"]), 4),
            "rms_ang_acc": round(metrics.rms_derivative(r["ct"], r["cw"]), 4),
            "cpu_pct": round(cpu, 2), "recoveries": r["recoveries"],
            "walker_contacts": metrics.contact_events(r["walker_d"], self.walker_contact_threshold),
        }
        writer.writerow(row)
        self.get_logger().info(
            f"[{self.controller}/{self.world}] scenario {sc.idx}: {status} in {elapsed:.1f}s sim "
            f"({wall:.1f}s wall), err {final_err:.2f} m, min clear {row['min_clear']}")
        if r["trace"] is not None:
            os.makedirs(self.trace_dir, exist_ok=True)
            tr = r["trace"]
            tr["robot"] = [[round(t - r["t0"], 2), round(x, 3), round(y, 3)]
                           for t, x, y in zip(r["pt"], r["xs"], r["ys"])][::4]
            tr.update({"controller": self.controller, "world": self.world, "scenario": sc.idx,
                       "start": [sc.sx, sc.sy], "goal": [sc.gx, sc.gy], "status": status,
                       "time_s": elapsed})
            path = os.path.join(self.trace_dir, f"{self.controller}_{self.world}_{sc.idx:03d}.json")
            with open(path, "w") as f:
                json.dump(tr, f)

    def run(self):
        self.wait_ready()
        scenarios = make_scenarios(self.first + self.n, self.seed)[self.first:]
        done = logged_scenarios(self.out_csv, self.controller, self.world, self.seed)
        if done & {sc.idx for sc in scenarios}:
            self.get_logger().info(
                f"skipping {len(done & {sc.idx for sc in scenarios})} scenario(s) already in "
                f"{self.out_csv}; delete the file (or pick another OUT) to start over")
        scenarios = [sc for sc in scenarios if sc.idx not in done]
        os.makedirs(os.path.dirname(self.out_csv) or ".", exist_ok=True)
        new = not os.path.exists(self.out_csv)
        with open(self.out_csv, "a", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
            if new:
                writer.writeheader()
            for sc in scenarios:
                self.run_one(sc, writer)
                f.flush()


def main():
    rclpy.init()
    node = ScenarioRunner()
    code = 0
    try:
        node.run()
    except ReadyTimeout as e:
        node.get_logger().error(f"bringup failed: {e}")
        code = READY_TIMEOUT_EXIT
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if code:
        raise SystemExit(code)


if __name__ == "__main__":
    main()
