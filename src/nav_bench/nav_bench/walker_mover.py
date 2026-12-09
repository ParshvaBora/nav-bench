"""Drives the simulated 'people' along their back-and-forth paths.

Each walker tracks a time-parameterised reference (world_spec.Walker.position)
using feed-forward velocity plus a proportional correction on its true pose,
which comes from Gazebo's OdometryPublisher (/model/<name>/odometry, world frame).
Each walker has its own progress clock that pauses while the robot is close and
in front of it (world_spec.walker_should_yield): people here do not dodge the
robot, but they do not walk through it either.  Calling /walkers/reset restarts
every clock so each scenario starts with identical pedestrian positions.
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

from nav_bench.world_spec import WALKERS, walker_should_yield

KP = 1.5
V_MAX = 1.5


class WalkerMover(Node):
    def __init__(self):
        super().__init__("walker_mover")
        self.pubs = {w.name: self.create_publisher(Twist, f"/model/{w.name}/cmd_vel", 10)
                     for w in WALKERS}
        self.pose = {}
        self.robot = None
        self.tau = {w.name: 0.0 for w in WALKERS}   # per-walker progress clock
        self.last = None
        for w in WALKERS:
            self.create_subscription(Odometry, f"/model/{w.name}/odometry",
                                     lambda m, n=w.name: self.on_odom(n, m), 10)
        self.create_subscription(TFMessage, "/gz_poses", self.on_robot, 10)
        self.create_service(Trigger, "/walkers/reset", self.on_reset)
        self.create_timer(0.05, self.tick)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, name: str, msg: Odometry):
        p = msg.pose.pose.position
        self.pose[name] = (p.x, p.y)

    def on_robot(self, msg: TFMessage):
        for tf in msg.transforms:
            if tf.child_frame_id == "turtlebot3_waffle":
                self.robot = (tf.transform.translation.x, tf.transform.translation.y)

    def on_reset(self, _req, resp):
        self.tau = {w.name: 0.0 for w in WALKERS}
        self.last = self.now()
        resp.success = True
        return resp

    def tick(self):
        now = self.now()
        step = 0.0 if self.last is None else max(0.0, min(now - self.last, 0.5))
        self.last = now
        dt = 0.05
        for w in WALKERS:
            if w.name not in self.pose:
                continue
            px, py = self.pose[w.name]
            t = self.tau[w.name]
            hx, hy = (a - b for a, b in zip(w.position(t + dt), w.position(t)))
            if self.robot is not None and walker_should_yield(px, py, hx, hy, *self.robot):
                self.pubs[w.name].publish(Twist())   # stand still, clock paused
                continue
            self.tau[w.name] = t = t + step
            rx, ry = w.position(t)
            nx, ny = w.position(t + dt)
            vx = (nx - rx) / dt + KP * (rx - px)
            vy = (ny - ry) / dt + KP * (ry - py)
            norm = (vx * vx + vy * vy) ** 0.5
            if norm > V_MAX:
                vx, vy = vx * V_MAX / norm, vy * V_MAX / norm
            cmd = Twist()
            # VelocityControl applies linear velocity in the model frame; the
            # walkers never rotate, so model frame == world frame.
            cmd.linear.x, cmd.linear.y = vx, vy
            self.pubs[w.name].publish(cmd)


def main():
    rclpy.init()
    node = WalkerMover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
