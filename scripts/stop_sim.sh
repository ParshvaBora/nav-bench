#!/bin/bash
# Kill every ROS 2 / Gazebo process in the container, matched by executable path
# (never by name fragments, which could match the calling shell's own command line).
pkill -INT -f '^(/usr/bin/python3 )?(/opt/ros/lyrical/|/ws/install/)' 2>/dev/null
pkill -INT -f '^ruby .*gz sim|gz-sim-main' 2>/dev/null
sleep 3
pkill -KILL -f '^(/usr/bin/python3 )?(/opt/ros/lyrical/|/ws/install/)' 2>/dev/null
pkill -KILL -f '^ruby .*gz sim|gz-sim-main' 2>/dev/null
sleep 1
exit 0
