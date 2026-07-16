#!/bin/bash
# ---------------------------------------------------------------------------
# run_ik_check.sh — Launch ik_check_node with correct Python environment.
#
# Uses the lens110_vr conda environment (Python 3.10) which provides
# Pinocchio 4.1, CasADi 3.7, IPOPT, and adds ROS2 Humble system
# site-packages for rclpy.
# ---------------------------------------------------------------------------

set -e

# --- ROS2 environment -------------------------------------------------------
source /opt/ros/humble/setup.bash

# --- Workspace overlays -----------------------------------------------------
source /home/yvjia/humanoid/install/setup.bash

# --- Use conda lens110_vr env (Python 3.10) ---------------------------------
# Add ROS2 system Python 3.10 packages so rclpy is importable.
export PYTHONPATH="/opt/ros/humble/local/lib/python3.10/dist-packages:/opt/ros/humble/lib/python3.10/site-packages:/home/yvjia/humanoid/src/lens110_vr_arm_teleop:${PYTHONPATH}"

# --- ROS2 networking --------------------------------------------------------
export ROS_DOMAIN_ID=111
export ROS_LOCALHOST_ONLY=0

# --- Launch -----------------------------------------------------------------
PYTHON=/home/yvjia/miniconda3/envs/lens110_vr/bin/python3
echo "[run_ik_check] Using Python: $(${PYTHON} --version)"
echo "[run_ik_check] ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
echo "[run_ik_check] Starting ik_check_node ..."

exec ${PYTHON} \
  /home/yvjia/humanoid/src/lens110_vr_arm_teleop/lens110_vr_arm_teleop/ik_check_node.py \
  "$@"
