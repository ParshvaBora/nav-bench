"""Drives the simulated 'people' along their back-and-forth paths.

Each walker tracks a time-parameterised reference (world_spec.Walker.position)
using feed-forward velocity plus a proportional correction on its true pose,
which comes from Gazebo's OdometryPublisher (/model/<name>/odometry, world frame).

Behaviour per walker:
  * it pauses while the robot is close and in front of it (world_spec.walker_should_yield):
    people here do not dodge the robot, but they do not walk through it either;
  * after waiting PATIENCE_S it turns back (same spot, opposite direction), so a robot that
    is stuck in front of a person never produces a permanent standoff.

Scenario control (called by scenario_runner):
  * /walkers/reset  -> every walker goes to progress 0 (its start point a) and HOLDS there;
  * /walkers/start  -> all walkers start walking at the same simulation instant.
scenario_runner calls start right before it sends the navigation goal, so in every scenario
the people are in exactly the same place when the robot sets off, whatever the host speed.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from nav_bench.world_spec import PATIENCE_S, WALKERS, walker_should_yield

KP = 1.5
V_MAX = 1.5
DT = 0.05


class WalkerMover(Node):
    def __init__(self):
        super().__init__("walker_mover")
        self.robot_name = self.declare_parameter("robot_name", "turtlebot3_waffle").value
        # showcase only: turn the (round) walkers to face where they walk. Off in the
        # benchmark, where the walkers never rotate.
        self.face_heading = self.declare_parameter("face_heading", False).value
        self.yaw = {w.name: 0.0 for w in WALKERS}
        self.pubs = {w.name: self.create_publisher(Twist, f"/model/{w.name}/cmd_vel", 10)
                     for w in WALKERS}
        self.pose = {}
        self.robot = None
        self.tau = {w.name: 0.0 for w in WALKERS}      # per-walker progress clock
        self.waited = {w.name: 0.0 for w in WALKERS}   # how long each has been yielding
        self.hold = False
        self.last = None
        for w in WALKERS:
            self.create_subscription(Odometry, f"/model/{w.name}/odometry",
                                     lambda m, n=w.name: self.on_odom(n, m), 10)
        self.create_subscription(TFMessage, "/gz_poses", self.on_robot, 10)
        self.create_service(Trigger, "/walkers/reset", self.on_reset)
        self.create_service(Trigger, "/walkers/start", self.on_start)
        self.create_timer(DT, self.tick)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, name: str, msg: Odometry):
        p = msg.pose.pose.position
        self.pose[name] = (p.x, p.y)
        q = msg.pose.pose.orientation
        self.yaw[name] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_robot(self, msg: TFMessage):
        for tf in msg.transforms:
            if tf.child_frame_id == self.robot_name:
                self.robot = (tf.transform.translation.x, tf.transform.translation.y)

    def on_reset(self, _req, resp):
        self.tau = {w.name: 0.0 for w in WALKERS}
        self.waited = {w.name: 0.0 for w in WALKERS}
        self.hold = True
        resp.success = True
        return resp

    def on_start(self, _req, resp):
        self.hold = False
        self.last = self.now()
        resp.success = True
        return resp

    def drive_to(self, w, rx, ry, nx, ny, px, py):
        vx = (nx - rx) / DT + KP * (rx - px)
        vy = (ny - ry) / DT + KP * (ry - py)
        norm = (vx * vx + vy * vy) ** 0.5
        if norm > V_MAX:
            vx, vy = vx * V_MAX / norm, vy * V_MAX / norm
        cmd = Twist()
        # VelocityControl applies linear velocity in the model frame. In the benchmark the
        # walkers never rotate, so model frame == world frame.
        cmd.linear.x, cmd.linear.y = vx, vy
        if self.face_heading:
            yaw = self.yaw[w.name]
            cmd.linear.x = math.cos(yaw) * vx + math.sin(yaw) * vy
            cmd.linear.y = -math.sin(yaw) * vx + math.cos(yaw) * vy
            hx, hy = nx - rx, ny - ry
            if hx * hx + hy * hy < 1e-8:          # holding: face along the path
                hx, hy = w.bx - w.ax, w.by - w.ay
            err = math.atan2(math.sin(math.atan2(hy, hx) - yaw), math.cos(math.atan2(hy, hx) - yaw))
            cmd.angular.z = max(-3.0, min(3.0, 4.0 * err))
        self.pubs[w.name].publish(cmd)

    def tick(self):
        now = self.now()
        step = 0.0 if (self.last is None or self.hold) else max(0.0, min(now - self.last, 0.5))
        self.last = now
        for w in WALKERS:
            if w.name not in self.pose:
                continue
            px, py = self.pose[w.name]
            t = self.tau[w.name]
            if self.hold:   # settle on the start point (pure P control, no feed-forward)
                rx, ry = w.position(0.0)
                self.drive_to(w, rx, ry, rx, ry, px, py)
                continue
            hx, hy = (a - b for a, b in zip(w.position(t + DT), w.position(t)))
            if self.robot is not None and walker_should_yield(px, py, hx, hy, *self.robot):
                self.waited[w.name] += step
                if self.waited[w.name] < PATIENCE_S:
                    self.pubs[w.name].publish(Twist())   # stand still, clock paused
                    continue
                # out of patience: turn round and walk back the way it came
                t = self.tau[w.name] = w.turned_back(t)
            self.waited[w.name] = 0.0
            self.tau[w.name] = t = t + step
            rx, ry = w.position(t)
            nx, ny = w.position(t + DT)
            self.drive_to(w, rx, ry, nx, ny, px, py)


def main():
    rclpy.init()
    node = WalkerMover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
