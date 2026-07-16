#!/bin/bash
# ---------------------------------------------------------------------------
# run_fk_check.sh — Launch fk_check_node with correct Python environment.
#
# The node needs:
#   1. Pinocchio 4.x  (installed in conda env lens110_vr, Python 3.10)
#   2. rclpy           (ROS2 Humble system packages, Python 3.10)
#
# Since conda's base env is Python 3.13 (incompatible with ROS2 Humble rclpy),
# this script uses the lens110_vr conda environment (Python 3.10) and adds the
# ROS2 system site-packages to PYTHONPATH.
# ---------------------------------------------------------------------------

set -e

# --- ROS2 environment -------------------------------------------------------
source /opt/ros/humble/setup.bash

# --- Workspace overlays -----------------------------------------------------
source /home/yvjia/humanoid/install/setup.bash

# --- Use conda lens110_vr env (Python 3.10) for Pinocchio ----------------------
# Add ROS2 system Python 3.10 packages so rclpy is importable.
# Also add the source package so Python can find lens110_vr_arm_teleop.
export PYTHONPATH="/opt/ros/humble/local/lib/python3.10/dist-packages:/opt/ros/humble/lib/python3.10/site-packages:/home/yvjia/humanoid/src/lens110_vr_arm_teleop:${PYTHONPATH}"

# --- ROS2 networking --------------------------------------------------------
export ROS_DOMAIN_ID=111
export ROS_LOCALHOST_ONLY=0

# --- Launch -----------------------------------------------------------------
PYTHON=/home/yvjia/miniconda3/envs/lens110_vr/bin/python3
echo "[run_fk_check] Using Python: $(${PYTHON} --version)"
echo "[run_fk_check] ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
echo "[run_fk_check] Starting fk_check_node ..."

exec ${PYTHON} \
  /home/yvjia/humanoid/src/lens110_vr_arm_teleop/lens110_vr_arm_teleop/fk_check_node.py \
  "$@"
