#!/usr/bin/env python3
"""
ik_check_node.py — Position-only IK smoke test for LZ01 left arm.

1. Subscribes to /joint_states, reads current left-arm angles by name.
2. Computes FK for left_hand_tip relative to torso_yaw_link.
3. Sets target = current XYZ + [0.03, 0.0, 0.0] m.
4. Solves IK (CasADi + IPOPT) for the 4-DOF left arm.
5. Prints FK, target, solved angles, position error, and solver stats.

Output at 2 Hz.  Does NOT publish /arm_cmd or control the robot.
"""

import os
import time
from pathlib import Path
from typing import Dict

import numpy as np
import pinocchio as pin
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

try:
    from .dual_arm_ik import LeftArmPositionIK
except ImportError:
    from dual_arm_ik import LeftArmPositionIK

# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

URDF_PATH = os.path.join(
    os.environ.get("HOME", "/home/yvjia"),
    "humanoid/src/robot_description/models/lz01/LZ01_Lite_V3.urdf",
)

REFERENCE_LINK = "torso_yaw_link"
END_EFFECTOR_LINK = "left_hand_tip"

# Target displacement from current position [m].
TARGET_DISPLACEMENT = np.array([0.03, 0.0, 0.0])

# Output rate (Hz).
PUBLISH_HZ = 2.0

# Regularisation weight λ for ||q - q0||^2.
REG_WEIGHT = 0.01


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------


class IKCheckNode(Node):
    """ROS2 node: read /joint_states, solve position-only IK, print results."""

    def __init__(self):
        super().__init__("ik_check_node")

        # -- Load model -------------------------------------------------------
        urdf_path = Path(URDF_PATH)
        if not urdf_path.is_file():
            raise FileNotFoundError(f"URDF not found: {URDF_PATH}")

        self.model = pin.buildModelFromUrdf(str(urdf_path))
        self.data = self.model.createData()
        self.get_logger().info(
            f"Loaded URDF: njoints={self.model.njoints}, nframes={self.model.nframes}"
        )

        # -- IK solver -------------------------------------------------------
        self.ik_solver = LeftArmPositionIK(
            self.model,
            self.data,
            ref_frame_name=REFERENCE_LINK,
            ee_frame_name=END_EFFECTOR_LINK,
            reg_weight=REG_WEIGHT,
        )
        q_lb, q_ub = self.ik_solver.joint_limits
        for name, lb, ub in zip(
            LeftArmPositionIK.JOINT_NAMES, q_lb, q_ub
        ):
            self.get_logger().info(f"  {name}: [{lb:.3f}, {ub:.3f}] rad")

        # -- Joint name → q-index map (full model) ---------------------------
        self.joint_name_to_idx_q: Dict[str, int] = {}
        for i, name in enumerate(self.model.names):
            nq_i = self.model.nqs[i]
            if nq_i == 0:
                continue
            self.joint_name_to_idx_q[name] = self.model.idx_qs[i]

        # -- Rate limiter ----------------------------------------------------
        self._last_print_time = 0.0

        # -- Subscriber ------------------------------------------------------
        self.sub = self.create_subscription(
            JointState, "/joint_states", self.joint_state_cb, 10
        )
        self.get_logger().info(
            f"Subscribed to /joint_states. Output rate: {PUBLISH_HZ} Hz"
        )

    # -------------------------------------------------------------------
    def joint_state_cb(self, msg: JointState):
        """Callback: compute IK at capped rate."""
        now = time.time()
        if now - self._last_print_time < 1.0 / PUBLISH_HZ:
            return
        self._last_print_time = now

        # -- Extract current left-arm angles by name --------------------------
        try:
            q_curr = self._get_left_arm_q(msg)
        except KeyError as exc:
            self.get_logger().error(
                f"Missing joint in /joint_states: {exc}", throttle_duration_sec=5
            )
            return

        # -- Current FK -------------------------------------------------------
        current_xyz = self._compute_fk(q_curr)

        # -- Target -----------------------------------------------------------
        target_xyz = current_xyz + TARGET_DISPLACEMENT

        # -- Solve IK ---------------------------------------------------------
        result = self.ik_solver.solve(target_xyz, q_curr)

        # -- Print results ----------------------------------------------------
        self._print_results(q_curr, current_xyz, target_xyz, result)

    # -------------------------------------------------------------------
    def _get_left_arm_q(self, msg: JointState) -> np.ndarray:
        """Extract left-arm joint values from JointState by name."""
        name_to_pos = dict(zip(msg.name, msg.position))
        q = np.zeros(len(LeftArmPositionIK.JOINT_NAMES))
        for i, name in enumerate(LeftArmPositionIK.JOINT_NAMES):
            if name not in name_to_pos:
                raise KeyError(name)
            q[i] = name_to_pos[name]
        return q

    # -------------------------------------------------------------------
    def _compute_fk(self, q: np.ndarray) -> np.ndarray:
        """Compute left_hand_tip XYZ relative to torso_yaw_link.

        (Uses the same full-model FK as LeftArmPositionIK for consistency.)
        """
        return self.ik_solver._compute_fk(q)

    # -------------------------------------------------------------------
    def _print_results(
        self,
        q_curr: np.ndarray,
        current_xyz: np.ndarray,
        target_xyz: np.ndarray,
        result: Dict,
    ):
        """Print formatted IK results."""
        q_opt = result["q_opt"]
        fk_opt = result["fk_result"]

        pos_error_xyz = fk_opt - target_xyz
        pos_error_norm = np.linalg.norm(pos_error_xyz)

        self.get_logger().info("─" * 62)
        self.get_logger().info(
            f"  current XYZ :  x={current_xyz[0]:+7.4f}  "
            f"y={current_xyz[1]:+7.4f}  z={current_xyz[2]:+7.4f}"
        )
        self.get_logger().info(
            f"  target  XYZ :  x={target_xyz[0]:+7.4f}  "
            f"y={target_xyz[1]:+7.4f}  z={target_xyz[2]:+7.4f}"
        )
        self.get_logger().info(
            f"  solved  XYZ :  x={fk_opt[0]:+7.4f}  "
            f"y={fk_opt[1]:+7.4f}  z={fk_opt[2]:+7.4f}"
        )
        self.get_logger().info(
            f"  pos error   :  dx={pos_error_xyz[0]:+.4f}  "
            f"dy={pos_error_xyz[1]:+.4f}  dz={pos_error_xyz[2]:+.4f}  "
            f"|err|={pos_error_norm:.4f} m = {pos_error_norm * 1000:.1f} mm"
        )
        self.get_logger().info("  joint angles (rad) :")
        for name, qc, qs in zip(
            LeftArmPositionIK.JOINT_NAMES, q_curr, q_opt
        ):
            self.get_logger().info(
                f"    {name:32s}  cur={qc:+8.4f}  sol={qs:+8.4f}  "
                f"Δ={qs - qc:+8.4f}"
            )
        self.get_logger().info(
            f"  solver        :  {'OK' if result['success'] else 'FAIL'}  "
            f"iters={result['iter_count']}  "
            f"time={result['time_ms']:.1f} ms  "
            f"status={result['return_status']}"
        )
        self.get_logger().info("─" * 62)


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------


def main(args=None):
    rclpy.init(args=args)
    node = IKCheckNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
