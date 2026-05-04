#!/usr/bin/env python3
"""
Launch the Unitree MuJoCo simulator with the g1_dev custom scene.

Usage:
    python3 ~/g1_dev/g1_controller/launch/launch_mujoco.py
  or add to ~/.zshrc:
    alias sim='python3 ~/g1_dev/g1_controller/launch/launch_mujoco.py'

The custom scene (config/scene_29dof.xml) includes the robot XML from our local
config_29dof/ copy and adds improved contact properties (friction, condim, solref)
without touching the unitree_mujoco install.

The simulator binary accepts an absolute path via -s, bypassing its default
unitree_robots/<robot>/<scene> path resolution.
"""

import os
import subprocess
import sys

# Paths relative to this file's location: launch/ -> .. -> g1_controller/
_LAUNCH_DIR = os.path.dirname(os.path.abspath(__file__))
_PKG_DIR    = os.path.dirname(_LAUNCH_DIR)  # g1_controller/

MUJOCO_BIN = os.path.expanduser("~/unitree_mujoco/simulate/build/unitree_mujoco")
SCENE_XML  = os.path.join(_PKG_DIR, "config", "scene_29dof.xml")

# Strip ROS2 library paths that conflict with the Unitree CycloneDDS.
# Mirrors the run_mujoco shell function defined in ~/.zshrc.
def clean_env():
    env = os.environ.copy()
    ros_lib = "/opt/ros/humble/lib"
    ld_path = env.get("LD_LIBRARY_PATH", "")
    filtered = ":".join(p for p in ld_path.split(":") if not p.startswith(ros_lib))
    env["LD_LIBRARY_PATH"] = filtered
    return env

if __name__ == "__main__":
    if not os.path.isfile(MUJOCO_BIN):
        print(f"ERROR: simulator binary not found: {MUJOCO_BIN}", file=sys.stderr)
        sys.exit(1)
    if not os.path.isfile(SCENE_XML):
        print(f"ERROR: scene XML not found: {SCENE_XML}", file=sys.stderr)
        sys.exit(1)

    cmd = [MUJOCO_BIN, "-s", SCENE_XML]
    print(f"Launching: {' '.join(cmd)}")
    subprocess.run(cmd, env=clean_env())
