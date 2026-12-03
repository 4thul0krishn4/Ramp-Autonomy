#!/bin/bash
# Sources ROS and the workspace, then runs whatever was asked for.
set -e
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
exec "$@"
