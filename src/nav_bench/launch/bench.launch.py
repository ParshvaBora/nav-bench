"""Brings up the warehouse simulation + Nav2 with a chosen controller.

    ros2 launch nav_bench bench.launch.py controller:=mppi world:=dynamic

Pieces:
  * nav2_bringup/tb3_simulation_launch.py - Gazebo (headless), TurtleBot3
    Waffle, robot_state_publisher, map server, AMCL and the Nav2 stack
  * a params file built at launch time: Nav2's stock nav2_params.yaml with the
    controller_server's FollowPath block replaced by config/controllers/<name>.yaml
  * an extra ros_gz bridge: robot ground truth (PosePublisher -> /gz_poses), walker
    odometry (true world position) and walker cmd_vel
  * walker_mover (dynamic world only) and, optionally, foxglove_bridge
  * showcase:=true (demos/videos only): the styled world and robot shell from showcase.py,
    same collision geometry; record:=true adds the cameras, the camera dolly and the MP4
    recorder. The benchmark never sets these.
"""
import os
import re
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from nav_bench import showcase as sc
from nav_bench.world_spec import POSE_PUBLISHER, WALKERS


def build_params(controller: str, x: float, y: float) -> str:
    bringup = get_package_share_directory("nav2_bringup")
    bench = get_package_share_directory("nav_bench")
    with open(os.path.join(bringup, "params", "nav2_params.yaml")) as f:
        params = yaml.safe_load(f)
    with open(os.path.join(bench, "config", "controllers", f"{controller}.yaml")) as f:
        overlay = yaml.safe_load(f)
    cs = params["controller_server"]["ros__parameters"]
    if overlay.get("plugin") != cs["FollowPath"].get("plugin"):
        cs["FollowPath"] = overlay           # different controller: replace block
    else:
        cs["FollowPath"].update(overlay)     # same plugin: tweak stock values
    # AMCL starts localised at the spawn pose; Nav2's lifecycle bringup waits for map->base_link
    amcl = params["amcl"]["ros__parameters"]
    amcl["set_initial_pose"] = True
    amcl["initial_pose"] = {"x": x, "y": y, "z": 0.0, "yaw": 0.0}
    # a loaded laptop can take >4 s (the default) to answer the first bond heartbeat
    params.setdefault("lifecycle_manager_nav2", {}).setdefault("ros__parameters", {})["bond_timeout"] = 20.0
    # do not let MPPI spend CPU on visualisation markers nobody looks at
    if "visualize" in cs["FollowPath"]:
        cs["FollowPath"]["visualize"] = False
    out = tempfile.NamedTemporaryFile("w", prefix=f"nav2_{controller}_", suffix=".yaml",
                                      delete=False)
    yaml.safe_dump(params, out)
    out.close()
    return out.name


def build_robot_sdf(shell: bool = False) -> str:
    """Stock TurtleBot3 Waffle SDF minus its depth camera.

    Nothing in the benchmark uses the camera, and rendering it in software
    (no GPU inside Docker on a Mac) costs more CPU than the lidar.
    """
    sim = get_package_share_directory("nav2_minimal_tb3_sim")
    with open(os.path.join(sim, "urdf", "gz_waffle.sdf.xacro")) as f:
        sdf = f.read()
    sdf, n = re.subn(r'<sensor name="intel_realsense_r200_depth".*?</sensor>', "", sdf, flags=re.S)
    if n != 1:
        raise RuntimeError("could not strip the depth camera from gz_waffle.sdf.xacro")
    # ground-truth pose of the robot, published by Gazebo with the model name attached
    head, sep, tail = sdf.rpartition("</model>")
    sdf = head + POSE_PUBLISHER + "\n    " + sep + tail
    if shell:
        sdf = sc.robot_sdf_with_shell(sdf)
    out = tempfile.NamedTemporaryFile("w", prefix="gz_waffle_", suffix=".sdf.xacro", delete=False)
    out.write(sdf)
    out.close()
    return out.name


def launch_setup(context):
    controller = LaunchConfiguration("controller").perform(context)
    world = LaunchConfiguration("world").perform(context)
    bench = get_package_share_directory("nav_bench")
    bringup = get_package_share_directory("nav2_bringup")
    x = float(LaunchConfiguration("x").perform(context))
    y = float(LaunchConfiguration("y").perform(context))
    params_file = build_params(controller, x, y)

    def flag(name):
        return LaunchConfiguration(name).perform(context).lower() in ("true", "1", "yes")
    gui, record = flag("gui"), flag("record")
    showcase = flag("showcase") or record
    robot_sdf = build_robot_sdf(shell=showcase)
    world_file = os.path.join(bench, "worlds", f"warehouse_{world}.sdf")
    if showcase:
        world_file = os.path.join(bench, "worlds", f"warehouse_showcase_{world}.sdf")
    if record:
        with open(world_file) as f:
            text = sc.inject_cameras(f.read())
        tmp = tempfile.NamedTemporaryFile("w", prefix="warehouse_rec_", suffix=".sdf", delete=False)
        tmp.write(text)
        tmp.close()
        world_file = tmp.name

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "tb3_simulation_launch.py")),
        launch_arguments={
            "world": world_file,
            "map": os.path.join(bench, "maps", "warehouse.yaml"),
            "params_file": params_file,
            "robot_sdf": robot_sdf,
            # gui:=true opens the Gazebo client and RViz (demo only; the benchmark is headless)
            "headless": "False" if gui else "True",
            "use_rviz": "True" if gui else "False",
            "use_composition": "False",     # separate processes => per-node CPU numbers
            "x_pose": LaunchConfiguration("x"),
            "y_pose": LaunchConfiguration("y"),
            "yaw": "0.0",
        }.items(),
    )

    robot = "turtlebot3_waffle"
    bridge_args = [f"/{robot}/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"]
    if world == "dynamic":
        for w in WALKERS:
            bridge_args += [f"/model/{w.name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                            f"/model/{w.name}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry"]
    if record:
        cam = sc.CHASE_CAM
        bridge_args += [f"/model/{cam}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                        f"/model/{cam}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                        "/showcase/chase/image@sensor_msgs/msg/Image[gz.msgs.Image",
                        "/showcase/overview/image@sensor_msgs/msg/Image[gz.msgs.Image"]
    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", name="bench_bridge",
        arguments=bridge_args,
        remappings=[(f"/{robot}/pose", "/gz_poses")],
        parameters=[{"use_sim_time": True}], output="screen")

    actions = [sim, bridge]
    if world == "dynamic":
        actions.append(Node(package="nav_bench", executable="walker_mover", output="screen",
                            parameters=[{"use_sim_time": True, "face_heading": showcase}]))
    if record:
        actions.append(Node(package="nav_bench", executable="showcase_camera", output="screen",
                            parameters=[{"use_sim_time": True}]))
        actions.append(Node(package="nav_bench", executable="showcase_recorder", output="screen",
                            parameters=[{
                                "use_sim_time": True, "controller": controller, "world": world,
                                "out_dir": LaunchConfiguration("out_dir").perform(context),
                                "first_scenario": int(LaunchConfiguration("first_scenario").perform(context)),
                            }]))
    actions.append(Node(
        package="foxglove_bridge", executable="foxglove_bridge", output="log",
        condition=IfCondition(LaunchConfiguration("foxglove")),
        parameters=[{"use_sim_time": True, "port": 8765}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("controller", default_value="mppi",
                              description="mppi | dwb | rpp | arc | <name of config/controllers/*.yaml>"),
        DeclareLaunchArgument("world", default_value="static", description="static | dynamic"),
        DeclareLaunchArgument("x", default_value="-7.0"),
        DeclareLaunchArgument("y", default_value="-4.0"),
        DeclareLaunchArgument("foxglove", default_value="false"),
        DeclareLaunchArgument("gui", default_value="false",
                              description="open the Gazebo window and RViz (needs a display)"),
        DeclareLaunchArgument("showcase", default_value="false",
                              description="styled world + robot shell for demos (never for benchmark numbers)"),
        DeclareLaunchArgument("record", default_value="false",
                              description="record showcase videos to out_dir (implies showcase)"),
        DeclareLaunchArgument("out_dir", default_value="/ws/docs/showcase"),
        DeclareLaunchArgument("first_scenario", default_value="0"),
        OpaqueFunction(function=launch_setup),
    ])
