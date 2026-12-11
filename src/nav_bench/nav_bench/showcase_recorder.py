"""Records showcase videos: one MP4 per navigation goal (video recording only).

While a NavigateToPose goal is executing (plus a short tail), every frame of the chase
camera is composed with the latest overview frame (inset, top right) and a small caption,
and piped to ffmpeg. Frames are placed by their simulation timestamps, so the video plays at
simulation speed even when the simulator runs slower than real time.

Output: <out_dir>/<controller>_<world>_<scenario:03d>.mp4
"""
import os
import subprocess

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from PIL import Image as PILImage
from PIL import ImageDraw, ImageFont
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool

LABEL = {"dwb": "DWB", "rpp": "Regulated Pure Pursuit", "mppi": "MPPI", "arc": "Arc Pursuit"}
ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
RESULT = {GoalStatus.STATUS_SUCCEEDED: "reached the goal", GoalStatus.STATUS_ABORTED: "gave up",
          GoalStatus.STATUS_CANCELED: "timed out"}


def to_pil(msg: Image) -> PILImage.Image:
    a = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
    return PILImage.fromarray(a.reshape(msg.height, msg.width, 3), "RGB")


def font(size):
    try:
        return ImageFont.load_default(size=size)
    except TypeError:   # Pillow without FreeType support
        return ImageFont.load_default()


class Recorder(Node):
    def __init__(self):
        super().__init__("showcase_recorder")
        p = self.declare_parameter
        self.out_dir = p("out_dir", "/ws/docs/showcase").value
        self.controller = p("controller", "arc").value
        self.world = p("world", "dynamic").value
        self.scenario = p("first_scenario", 0).value
        self.fps = p("fps", 30).value
        self.tail = p("tail_s", 2.0).value
        os.makedirs(self.out_dir, exist_ok=True)
        self.overview = None
        self.locked = False
        self.goal_t0 = None       # sim time of the first frame of the current goal
        self.goal = None          # uuid bytes of the goal being recorded
        self.status = None
        self.ended_at = None      # sim time the goal finished
        self.t0 = None
        self.frames = 0
        self.ff = None
        self.path = None
        self.big, self.small = font(30), font(20)
        sensor = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, "/showcase/chase/image", self.on_chase, sensor)
        self.create_subscription(Image, "/showcase/overview/image", self.on_overview, sensor)
        self.create_subscription(Bool, "/showcase/chase/locked", self.on_locked, 10)
        status_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status",
                                 self.on_status, status_qos)

    # ---- goal tracking -------------------------------------------------------------
    def on_status(self, msg: GoalStatusArray):
        if not msg.status_list:
            return
        latest = msg.status_list[-1]
        uid = bytes(latest.goal_info.goal_id.uuid)
        if latest.status in ACTIVE and uid != self.goal:
            self.finish()
            self.goal, self.status, self.ended_at = uid, latest.status, None
        elif uid == self.goal and latest.status not in ACTIVE and self.status in ACTIVE:
            self.status = latest.status

    # ---- frames --------------------------------------------------------------------
    def on_locked(self, msg):
        self.locked = msg.data

    def on_overview(self, msg):
        self.overview = msg

    def on_chase(self, msg: Image):
        if self.goal is None:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.goal_t0 is None:
            self.goal_t0 = t
        if self.status not in ACTIVE:
            if self.ended_at is None:
                self.ended_at = t
            elif t - self.ended_at > self.tail:
                self.finish()
                return
        if self.ff is None:
            if not self.locked and t - self.goal_t0 < 5.0:
                return    # camera still flying to the robot after the teleport
            self.start(msg, t)
        frame = self.compose(msg, t - self.goal_t0)
        # place frames by sim time: repeat the frame if the camera skipped some
        due = int(round((t - self.t0) * self.fps)) + 1
        data = frame.tobytes()
        while self.frames < due:
            self.ff.stdin.write(data)
            self.frames += 1

    def start(self, msg, t):
        name = f"{self.controller}_{self.world}_{self.scenario:03d}.mp4"
        self.path = os.path.join(self.out_dir, name)
        self.t0, self.frames = t, 0
        self.ff = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{msg.width}x{msg.height}", "-r", str(self.fps), "-i", "-",
             "-c:v", "libx264", "-preset", "medium", "-crf", "20", "-pix_fmt", "yuv420p",
             "-movflags", "+faststart", self.path],
            stdin=subprocess.PIPE)
        self.get_logger().info(f"recording {self.path}")

    def finish(self):
        if self.ff is not None:
            self.ff.stdin.close()
            self.ff.wait()
            self.get_logger().info(f"wrote {self.path} ({self.frames} frames)")
            self.scenario += 1
        self.ff, self.goal, self.status, self.ended_at, self.goal_t0 = None, None, None, None, None

    def compose(self, msg, t) -> PILImage.Image:
        img = to_pil(msg)
        W, H = img.size
        if self.overview is not None:
            ov = to_pil(self.overview)
            w = W // 3
            ov = ov.resize((w, w * ov.size[1] // ov.size[0]))
            x, y = W - w - 24, 24
            frame = PILImage.new("RGB", (ov.size[0] + 6, ov.size[1] + 6), (255, 255, 255))
            img.paste(frame, (x - 3, y - 3))
            img.paste(ov, (x, y))
        d = ImageDraw.Draw(img, "RGBA")
        title = f"{LABEL.get(self.controller, self.controller)}  ·  Nav2 controller"
        sub = f"scenario {self.scenario}  ·  {t:5.1f} s"
        if self.status not in ACTIVE and self.status in RESULT:
            sub += f"  ·  {RESULT[self.status]}"
        width = max(560, 40 + max(d.textlength(title, font=self.big), d.textlength(sub, font=self.small)))
        d.rounded_rectangle((24, H - 112, 24 + width, H - 24), radius=14, fill=(15, 18, 24, 190))
        d.text((44, H - 104), title, font=self.big, fill=(255, 255, 255))
        d.text((44, H - 60), sub, font=self.small, fill=(0, 215, 255))
        return img


def main():
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish()


if __name__ == "__main__":
    main()
