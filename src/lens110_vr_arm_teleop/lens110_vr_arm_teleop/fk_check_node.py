#!/usr/bin/env python3
"""
fk_check_node.py - Pinocchio FK smoke test for LZ01 robot.

Subscribes to /joint_states and computes:
  - left_hand_tip  position relative to torso_yaw_link
  - right_hand_tip position relative to torso_yaw_link

Outputs at 2 Hz.  Reads joint positions by name (not array index).
No sign mapping — /joint_states angles are already URDF/RViz-compatible.
"""

import os
import time
from pathlib import Path

import pinocchio as pin
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

# Absolute path to the target URDF (referenced, not copied).
URDF_PATH = os.path.join(
    os.environ.get("HOME", "/home/yvjia"),
    "humanoid/src/robot_description/models/lz01/LZ01_Lite_V3.urdf",
)

# Link / frame names we care about.
REFERENCE_LINK = "torso_yaw_link"
END_EFFECTOR_LINKS = ("left_hand_tip", "right_hand_tip")

# Output rate cap (Hz).
PUBLISH_HZ = 2.0


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------


class FKCheckNode(Node):
    """ROS2 node that computes Pinocchio FK on every /joint_states message."""

    def __init__(self):
        super().__init__("fk_check_node")

        # -- Load URDF model -------------------------------------------------
        urdf_path = Path(URDF_PATH)
        if not urdf_path.is_file():
            self.get_logger().fatal(f"URDF not found: {URDF_PATH}")
            raise FileNotFoundError(f"URDF not found: {URDF_PATH}")

        self.model = pin.buildModelFromUrdf(str(urdf_path))
        self.data = self.model.createData()
        self.get_logger().info(
            f"Loaded URDF: {urdf_path}  (njoints={self.model.njoints}, "
            f"nframes={self.model.nframes})"
        )

        # -- Resolve frame IDs by name ---------------------------------------
        self.ref_frame_id = self.model.getFrameId(REFERENCE_LINK)
        self.ee_frame_ids = {
            name: self.model.getFrameId(name) for name in END_EFFECTOR_LINKS
        }
        self.get_logger().info(
            f"Reference frame '{REFERENCE_LINK}' -> id={self.ref_frame_id}"
        )
        for name, fid in self.ee_frame_ids.items():
            self.get_logger().info(f"EE frame '{name}' -> id={fid}")

        # -- Joint-index map: joint_name -> index in model.q -----------------
        # model.names[joint_id] gives the joint name.
        # model.idx_qs[joint_id] gives the starting index in the q vector.
        # The root "universe" joint has nq=0, so it is naturally excluded.
        self.joint_name_to_idx = {}
        for joint_id, name in enumerate(self.model.names):
            nq_i = self.model.nqs[joint_id]
            if nq_i == 0:
                continue  # skip 0-DoF joints (e.g. "universe" root)
            # For 1-DoF joints nq_i == 1, take the single index.
            self.joint_name_to_idx[name] = self.model.idx_qs[joint_id]
        self.get_logger().info(
            f"Model joint names ({len(self.joint_name_to_idx)} active): "
            f"{sorted(self.joint_name_to_idx.keys())}"
        )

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
        """Callback: compute FK and print results at the capped rate."""
        now = time.time()
        if now - self._last_print_time < 1.0 / PUBLISH_HZ:
            return
        self._last_print_time = now

        try:
            xyz_left, xyz_right = self._compute_fk(msg)
        except Exception as exc:
            self.get_logger().error(f"FK computation failed: {exc}", throttle_duration_sec=5)
            return

        self.get_logger().info(
            f"FK | left_hand_tip  ← torso_yaw_link: "
            f"x={xyz_left[0]:+7.4f}  y={xyz_left[1]:+7.4f}  z={xyz_left[2]:+7.4f}"
        )
        self.get_logger().info(
            f"FK | right_hand_tip ← torso_yaw_link: "
            f"x={xyz_right[0]:+7.4f}  y={xyz_right[1]:+7.4f}  z={xyz_right[2]:+7.4f}"
        )

    # -------------------------------------------------------------------
    def _compute_fk(self, msg: JointState):
        """Run forward kinematics and return (left_xyz, right_xyz)."""
        # Build configuration vector q (zero by default, then fill by name).
        q = pin.neutral(self.model)

        # Fill q by joint NAME — no reliance on array ordering.
        for joint_name, position in zip(msg.name, msg.position):
            idx = self.joint_name_to_idx.get(joint_name)
            if idx is not None:
                q[idx] = position
            # Joints not in the URDF model are silently ignored.

        # Forward kinematics.
        pin.forwardKinematics(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)

        # Get reference frame pose in world.
        ref_pose = self.data.oMf[self.ref_frame_id]  # w_T_ref

        xyz_results = {}
        for name, frame_id in self.ee_frame_ids.items():
            ee_pose_world = self.data.oMf[frame_id]  # w_T_ee

            # ee expressed in ref frame:  ref_T_ee = w_T_ref^{-1} * w_T_ee
            ref_T_ee = ref_pose.actInv(ee_pose_world)
            xyz_results[name] = ref_T_ee.translation.copy()

        return xyz_results["left_hand_tip"], xyz_results["right_hand_tip"]


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------


def main(args=None):
    rclpy.init(args=args)
    node = FKCheckNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
