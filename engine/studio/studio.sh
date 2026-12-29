#!/bin/bash
# Starts the engine. The app does this by itself.
cd "$(dirname "$(readlink -f "$0")")"
source /opt/ros/jazzy/setup.bash; source ~/ws_px4/install/local_setup.bash
export PYTHONUNBUFFERED=1
exec python3 server.py
