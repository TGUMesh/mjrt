"""Model-based stance controller for models/quadruped.xml (reference version).

Mirrors controllers/ctl_quadruped.c. Each tick it:
  1. copies the measured state into its own internal MuJoCo model,
  2. computes feedforward torques from that model: gravity/Coriolis
     (qfrc_bias) minus the joint torques produced by the expected ground
     reaction forces at the stance feet (foot Jacobians, J^T f),
  3. adds a PD term towards a posture that is ramped from wherever the robot
     is (e.g. lying after a fault) to the standing pose.
"""
from __future__ import annotations

import numpy as np
import mujoco

STAND = np.array([0.0, 0.8, -1.6] * 4)
FEET = ("FL_foot", "FR_foot", "RL_foot", "RR_foot")
KP = np.array([60.0, 70.0, 80.0] * 4)
KD = np.array([2.0, 2.0, 2.5] * 4)
STANDUP_SECONDS = 1.5
STANCE_HEIGHT = 0.04          # a foot lower than this (m) counts as in contact
DAMPING_KD = 4.0              # safe action used by mjrt: tau = -kd * qdot (1.3 s controlled sink)


def smoothstep(s: float) -> float:
    s = min(max(s, 0.0), 1.0)
    return s * s * (3.0 - 2.0 * s)


class QuadrupedController:
    def __init__(self, model: mujoco.MjModel):
        self.m = model
        self.d = mujoco.MjData(model)
        self.foot_site = [model.site(n).id for n in FEET]
        self.weight = float(np.sum(model.body_mass)) * float(-model.opt.gravity[2])
        self.lo = model.actuator_ctrlrange[:, 0].copy()
        self.hi = model.actuator_ctrlrange[:, 1].copy()
        self.jacp = np.zeros((3, model.nv))
        self.t0: float | None = None
        self.q0: np.ndarray | None = None

    def restart(self) -> None:
        """Forget the ramp start, so the next call stands up from wherever the robot is."""
        self.t0 = None
        self.q0 = None

    def __call__(self, t: float, qpos: np.ndarray, qvel: np.ndarray) -> np.ndarray:
        m, d = self.m, self.d
        q, dq = qpos[7:], qvel[6:]
        if self.t0 is None:
            self.t0, self.q0 = t, q.copy()
        s = smoothstep((t - self.t0) / STANDUP_SECONDS)
        q_des = (1.0 - s) * self.q0 + s * STAND

        # Internal model: same equations the robot obeys, evaluated at the measured state.
        d.qpos[:] = qpos
        d.qvel[:] = qvel
        mujoco.mj_fwdPosition(m, d)
        mujoco.mj_fwdVelocity(m, d)
        tau_ff = d.qfrc_bias[6:].copy()

        stance = [d.site_xpos[i][2] < STANCE_HEIGHT for i in self.foot_site]
        n = sum(stance)
        if n:
            f = np.array([0.0, 0.0, self.weight / n])
            for i, on in zip(self.foot_site, stance):
                if on:
                    mujoco.mj_jacSite(m, d, self.jacp, None, i)
                    tau_ff -= self.jacp[:, 6:].T @ f

        tau = KP * (q_des - q) - KD * dq + s * tau_ff
        return np.clip(tau, self.lo, self.hi)


def damping_action(qvel: np.ndarray, nu: int = 12) -> np.ndarray:
    """mjrt's safe action for this scene: joints become dampers, the robot sinks gently."""
    return -DAMPING_KD * qvel[6:6 + nu]
