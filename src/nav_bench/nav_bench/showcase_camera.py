"""Flies the showcase 'drone' camera smoothly behind the robot (video recording only).

The camera is a kinematic Gazebo model (gravity off, no collision, no visual) driven by the
VelocityControl system, like the walkers. Each tick it aims for a point CHASE_DIST behind
the robot along a low-pass-filtered robot heading, at a fixed height, and yaws to look at
the robot. Far away (after a scenario teleport) it catches up fast.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage

from nav_bench.showcase import CHASE_CAM, CHASE_HEIGHT, CHASE_PITCH
from nav_bench.world_spec import X_HALF, Y_HALF

DT = 1 / 30
CHASE_DIST = CHASE_HEIGHT / math.tan(CHASE_PITCH) + 0.4   # robot a bit below image centre
HEADING_TAU = 1.2      # s, smoothing of the robot heading the camera follows
KP, KYAW = 2.0, 3.0
V_MAX, V_CATCH, W_MAX = 1.5, 20.0, 2.5
MARGIN = 0.5           # keep the camera inside the walls


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class ShowcaseCamera(Node):
    def __init__(self):
        super().__init__("showcase_camera")
        self.robot_name = self.declare_parameter("robot_name", "turtlebot3_waffle").value
        self.pub = self.create_publisher(Twist, f"/model/{CHASE_CAM}/cmd_vel", 10)
        # True once the camera sits behind the robot: the recorder waits for it
        self.locked_pub = self.create_publisher(Bool, "/showcase/chase/locked", 10)
        self.robot = None
        self.cam = None
        self.heading = None
        self.create_subscription(TFMessage, "/gz_poses", self.on_robot, 10)
        self.create_subscription(Odometry, f"/model/{CHASE_CAM}/odometry", self.on_cam, 10)
        self.create_timer(DT, self.tick)

    def on_robot(self, msg):
        for tf in msg.transforms:
            if tf.child_frame_id == self.robot_name:
                t = tf.transform
                self.robot = (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def on_cam(self, msg):
        p = msg.pose.pose
        self.cam = (p.position.x, p.position.y, yaw_of(p.orientation))

    @staticmethod
    def spot(rx, ry, heading):
        best = None
        for k in range(49):          # up to +-pi either side
            d = (k + 1) // 2 * 0.13 * (1 if k % 2 else -1)
            a = heading + d
            tx, ty = rx - CHASE_DIST * math.cos(a), ry - CHASE_DIST * math.sin(a)
            if abs(tx) <= X_HALF - MARGIN and abs(ty) <= Y_HALF - MARGIN:
                return tx, ty
            if best is None:
                best = (tx, ty)
        tx, ty = best
        return (max(-X_HALF + MARGIN, min(X_HALF - MARGIN, tx)),
                max(-Y_HALF + MARGIN, min(Y_HALF - MARGIN, ty)))

    def tick(self):
        if self.robot is None or self.cam is None:
            return
        rx, ry, ryaw = self.robot
        cx, cy, cyaw = self.cam
        far = math.hypot(rx - cx, ry - cy) > 4 * CHASE_DIST
        if self.heading is None or far:
            self.heading = ryaw
        else:
            self.heading = wrap(self.heading + (DT / HEADING_TAU) * wrap(ryaw - self.heading))
        # stand behind the robot; if that spot is outside the walls, swing round to the
        # nearest side that is inside (a camera pinned to a wall would look straight down)
        tx, ty = self.spot(rx, ry, self.heading)
        vx, vy = KP * (tx - cx), KP * (ty - cy)
        vmax = V_CATCH if far else V_MAX
        n = math.hypot(vx, vy)
        if n > vmax:
            vx, vy = vx * vmax / n, vy * vmax / n
        look = math.atan2(ry - cy, rx - cx)
        wz = max(-W_MAX, min(W_MAX, KYAW * wrap(look - cyaw)))
        cmd = Twist()   # VelocityControl takes body-frame velocities
        cmd.linear.x = math.cos(cyaw) * vx + math.sin(cyaw) * vy
        cmd.linear.y = -math.sin(cyaw) * vx + math.cos(cyaw) * vy
        cmd.angular.z = wz
        self.pub.publish(cmd)
        err = math.hypot(tx - cx, ty - cy)
        self.locked_pub.publish(Bool(data=err < 0.4 and abs(wrap(look - cyaw)) < 0.15))


def main():
    rclpy.init()
    node = ShowcaseCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
