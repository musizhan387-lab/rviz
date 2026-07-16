#!/usr/bin/env python3
"""
dual_arm_ik.py — Position-only IK for LZ01 robot arms using CasADi + IPOPT.

Target chain (left arm, 4-DOF):
  torso_yaw_link -> left_shoulder_pitch -> left_shoulder_roll
                  -> left_shoulder_yaw -> left_elbow -> left_hand_tip

Formulation:
  min  ||FK(q) - target_xyz||^2  +  λ * ||q - q0||^2
  s.t. q_min <= q <= q_max       (URDF joint limits)

Uses a CasADi Callback (with finite differences) to wrap Pinocchio FK,
solved by IPOPT.
"""

from typing import Dict, List, Tuple

import casadi as ca
import numpy as np
import pinocchio as pin


class LeftArmPositionIK:
    """Position-only IK solver for the LZ01 left arm (4-DOF)."""

    # Joint names in kinematic order (shoulder → elbow).
    JOINT_NAMES = [
        "left_shoulder_pitch_joint",
        "left_shoulder_roll_joint",
        "left_shoulder_yaw_joint",
        "left_elbow_joint",
    ]

    # ------------------------------------------------------------------
    def __init__(
        self,
        model: pin.Model,
        data: pin.Data,
        ref_frame_name: str = "torso_yaw_link",
        ee_frame_name: str = "left_hand_tip",
        reg_weight: float = 0.01,
    ):
        """
        Parameters
        ----------
        model, data : Pinocchio model and data.
        ref_frame_name : Name of the reference (torso) frame.
        ee_frame_name  : Name of the end-effector frame.
        reg_weight     : Regularisation weight λ for ||q - q0||^2.
        """
        self.model = model
        self.data = data
        self.reg_weight = reg_weight

        # --- Resolve joint IDs (index in model.names) and q indices ---------
        self.joint_ids: List[int] = []
        for name in self.JOINT_NAMES:
            try:
                jid = list(model.names).index(name)
            except ValueError:
                raise ValueError(f"Joint '{name}' not found in URDF model.")
            self.joint_ids.append(jid)

        self.n_joints = len(self.joint_ids)

        # Joint limits from URDF
        self.q_lb = np.array(
            [float(model.lowerPositionLimit[jid]) for jid in self.joint_ids]
        )
        self.q_ub = np.array(
            [float(model.upperPositionLimit[jid]) for jid in self.joint_ids]
        )

        # Frame IDs
        self.ref_frame_id = model.getFrameId(ref_frame_name)
        self.ee_frame_id = model.getFrameId(ee_frame_name)

        # Neutral (zero-ish) configuration for the full robot.
        self._q_neutral = pin.neutral(model)

        # --- Build CasADi FK callback + IPOPT solver ------------------------
        self._fk_callback = self._create_fk_callback()
        self._solver = self._build_solver()

    # ------------------------------------------------------------------
    #  Pinocchio FK (numpy)
    # ------------------------------------------------------------------

    def _compute_fk(self, q: np.ndarray) -> np.ndarray:
        """Compute left_hand_tip XYZ relative to torso_yaw_link.

        Parameters
        ----------
        q : np.ndarray, shape (4,)
            Left arm joint angles [rad].

        Returns
        -------
        xyz : np.ndarray, shape (3,)
        """
        q_full = self._q_neutral.copy()
        for i, jid in enumerate(self.joint_ids):
            q_full[self.model.idx_qs[jid]] = float(q[i])

        pin.forwardKinematics(self.model, self.data, q_full)
        pin.updateFramePlacements(self.model, self.data)

        ref_pose = self.data.oMf[self.ref_frame_id]   # w_T_ref
        ee_pose = self.data.oMf[self.ee_frame_id]      # w_T_ee
        rel_pose = ref_pose.actInv(ee_pose)             # ref_T_ee
        return rel_pose.translation.copy()

    # ------------------------------------------------------------------
    #  CasADi FK callback (bridges Pinocchio ↔ CasADi)
    # ------------------------------------------------------------------

    def _create_fk_callback(self) -> ca.Callback:
        """Create a CasADi Callback that evaluates Pinocchio FK.

        The callback uses finite differences for derivatives, since
        Pinocchio is not compiled with CasADi algebra support.
        """

        fk_obj = self  # capture for the inner class

        class _FKCall(ca.Callback):
            def __init__(self, n_joints: int):
                ca.Callback.__init__(self)
                self.n_joints = n_joints
                self.construct("pin_fk", {"enable_fd": True})

            def get_n_in(self) -> int:
                return 1

            def get_n_out(self) -> int:
                return 1

            def get_sparsity_in(self, i: int) -> ca.Sparsity:
                return ca.Sparsity.dense(self.n_joints)

            def get_sparsity_out(self, i: int) -> ca.Sparsity:
                return ca.Sparsity.dense(3)

            def eval(self, q_in):
                """q_in: casadi.DM (n_joints,) → return [casadi.DM (3,)]"""
                q = np.array(q_in).flatten()
                xyz = fk_obj._compute_fk(q)
                return [ca.DM([float(xyz[0]), float(xyz[1]), float(xyz[2])])]

        return _FKCall(self.n_joints)

    # ------------------------------------------------------------------
    #  IPOPT NLP setup
    # ------------------------------------------------------------------

    def _build_solver(self):
        """Build the IPOPT NLP solver via CasADi."""
        q = ca.MX.sym("q", self.n_joints)       # decision variables
        target = ca.MX.sym("target", 3)          # parameter: desired XYZ
        q0 = ca.MX.sym("q0", self.n_joints)      # parameter: initial guess

        # FK evaluation (symbolic call through callback)
        fk_val = self._fk_callback(q)            # shape (3,)

        # Objective
        pos_error = fk_val - target
        obj_pos = ca.dot(pos_error, pos_error)                  # ||FK - target||^2
        obj_reg = self.reg_weight * ca.dot(q - q0, q - q0)     # λ * ||q - q0||^2
        objective = obj_pos + obj_reg

        # Joint limits as constraints g:  q_lb <= q <= q_ub
        nlp = {
            "x": q,
            "f": objective,
            "g": q,
            "p": ca.vertcat(target, q0),
        }

        opts = {
            "ipopt.print_level": 0,
            "ipopt.sb": "yes",
            "print_time": 0,
        }

        return ca.nlpsol("left_arm_ik", "ipopt", nlp, opts)

    # ------------------------------------------------------------------
    #  Public API
    # ------------------------------------------------------------------

    def solve(self, target_xyz: np.ndarray, q0: np.ndarray) -> Dict:
        """Solve position-only IK.

        Parameters
        ----------
        target_xyz : np.ndarray (3,)
            Desired end-effector position (in reference frame).
        q0 : np.ndarray (4,)
            Initial joint angles (current robot state).

        Returns
        -------
        result : dict with keys:
            q_opt       — optimal joint angles (4,)
            fk_result   — FK at q_opt (3,)
            success     — bool
            iter_count  — IPOPT iteration count
            return_status — IPOPT status string
        """
        import time as _time

        target_xyz = np.asarray(target_xyz, dtype=float).flatten()
        q0 = np.asarray(q0, dtype=float).flatten()

        # Clip initial guess to joint limits
        q0 = np.clip(q0, self.q_lb, self.q_ub)

        p = np.concatenate([target_xyz, q0])

        t_start = _time.time()
        sol = self._solver(
            x0=q0,
            lbx=self.q_lb,
            ubx=self.q_ub,
            lbg=self.q_lb,
            ubg=self.q_ub,
            p=p,
        )
        t_elapsed = _time.time() - t_start

        q_opt = np.array(sol["x"]).flatten()
        fk_result = self._compute_fk(q_opt)

        stats = self._solver.stats()
        return {
            "q_opt": q_opt,
            "fk_result": fk_result,
            "success": stats["success"],
            "iter_count": stats["iter_count"],
            "return_status": stats["return_status"],
            "time_ms": t_elapsed * 1000.0,
        }

    @property
    def joint_limits(self) -> Tuple[np.ndarray, np.ndarray]:
        return self.q_lb, self.q_ub
