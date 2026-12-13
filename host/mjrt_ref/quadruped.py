"""Model-based controller for models/quadruped.xml (reference version).

Mirrors controllers/ctl_quadruped.c. Every tick it copies the measured state into its own
internal MuJoCo model and computes joint torques from that model's dynamics. It has five modes:

  stand  the original stance controller: gravity/Coriolis feedforward (qfrc_bias), minus the joint
         torques of each stance foot's share of the weight (J^T f), plus a PD term towards a
         posture ramped from wherever the robot is to the standing pose. Without drive commands
         the controller never leaves this mode.
  walk   a trot: diagonal leg pairs take turns. The feet on the floor produce the force and the
         moment that keep the body level, at height and at the commanded speed (least squares over
         the feet, then J^T f). The feet in the air swing to where the next step has to land.
  jump   crouch, push off, tuck the legs, stretch them out again, land, and walk on.
  pose   sit, lie, or wave a front paw: PD to a fixed posture plus the stand feedforward.
  blend  a short crossfade from the last step of a walk back to stand.
"""
from __future__ import annotations

import math

import numpy as np
import mujoco

STAND = np.array([0.0, 0.8, -1.6] * 4)
FEET = ("FL_foot", "FR_foot", "RL_foot", "RR_foot")
KP = np.array([60.0, 70.0, 80.0] * 4)
KD = np.array([2.0, 2.0, 2.5] * 4)
STANDUP_SECONDS = 1.5
STANCE_HEIGHT = 0.04          # a foot lower than this (m) counts as in contact,
TOUCH = 5.0                   # and so does one whose contact sensor reads this much (N)
DAMPING_KD = 4.0              # safe action used by mjrt: tau = -kd * qdot (1.3 s controlled sink)

# drive actions (enum mjrt_action in mjrt/mjrt_proto.h)
ACT_NONE, ACT_JUMP, ACT_SIT, ACT_LIE, ACT_STAND, ACT_WAVE = range(6)
ACTIONS = {"jump": ACT_JUMP, "sit": ACT_SIT, "lie": ACT_LIE, "stand": ACT_STAND, "wave": ACT_WAVE}

# postures: front left, front right, rear left, rear right; abduction, hip pitch, knee
SIT = np.array([0.0, 0.45, -1.2, 0.0, 0.45, -1.2, 0.0, 1.75, -2.6, 0.0, 1.75, -2.6])
LIE = np.array([0.0, 1.3, -2.65] * 4)
WAVE = np.array([-0.12, 0.45, -1.2, 0.0, -0.75, -1.3, 0.0, 1.75, -2.6, 0.0, 1.75, -2.6])
POSE_SECONDS, WAVE_SECONDS = 1.2, 4.0
SIT_UP = 0.985                # standing on a slope of more than 10 degrees, it does not sit down

# walking
HIP = np.array([[0.19, 0.135], [0.19, -0.135], [-0.19, 0.135], [-0.19, -0.135]])   # a foot's place under the body
PHASE = (0.0, 0.5, 0.5, 0.0)  # FL+RR, then FR+RL
PERIOD, DUTY = 0.40, 0.55     # one gait cycle (s), share of it a foot is on the floor
HEIGHT, LIFT = 0.30, 0.07     # body height, foot clearance (m)
FOOT_R = 0.022
ACCEL = np.array([1.5, 1.5, 6.0])                # how fast the commanded speed may change,
BRAKE = 2.0                                      # and how much faster it may drop to zero
VMAX = np.array([1.2, 0.4, 1.5])                 # m/s forward, m/s sideways, rad/s
K_V, KI_V = 6.0, 4.0          # speed error -> acceleration, and its integral
K_Z, D_Z, KI_Z = 150.0, 18.0, 200.0
K_TILT, D_TILT, K_YAW, D_YAW = 150.0, 9.0, 60.0, 5.0    # N m per rad, N m s per rad
K_FOOT, D_FOOT = 500.0, 18.0  # a swinging foot: N per m, N s per m
K_STEP = 0.12                 # step further by this much per m/s of speed error (s)
MU, F_MAX = 0.7, 250.0        # friction the feet rely on, most force per foot (N)
REG = np.array([0.02, 0.02, 0.002, 0.0005, 0.0005, 0.0005])   # least squares: force, moment
SLOPE_MAX, K_GROUND = 0.45, 12.0                 # the steepest floor it believes in; how fast it learns it (1/s)
LEVEL = 0.06                  # a floor less steep than this counts as level when it stands
LEAN, K_LEAN, LEAN_SECONDS = 0.025, 5.0, 0.8     # weight this far from the middle of the feet (m): lean first
STOP_CYCLES = 2               # steps in place before standing still
BLEND_SECONDS = 0.3

# jumping
CROUCH_SECONDS, CROUCH_Z, TAKEOFF_Z = 0.30, 0.19, 0.34
JUMP_HEIGHT = 0.25            # how far the body rises after take-off (m)
K_SPIN = 60.0                 # push-off: N m per N m s of the whole robot's angular momentum
TUCK, REACH = 0.17, 0.27      # leg length in the air, and before landing (m)
LAND_SECONDS = 0.16
ACTION_PATIENCE = 2.0         # an action that cannot start within this time is dropped (s)

M_STAND, M_WALK, M_JUMP, M_POSE = range(4)
J_CROUCH, J_PUSH, J_FLY, J_LAND = range(4)


def smoothstep(s: float) -> float:
    s = min(max(s, 0.0), 1.0)
    return s * s * (3.0 - 2.0 * s)


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


class QuadrupedController:
    def __init__(self, model: mujoco.MjModel):
        self.m = model
        self.d = mujoco.MjData(model)
        self.dt = float(model.opt.timestep)
        self.foot_site = [model.site(n).id for n in FEET]
        self.mass = float(np.sum(model.body_mass))
        self.g = float(-model.opt.gravity[2])
        self.weight = self.mass * self.g
        self.lo = model.actuator_ctrlrange[:, 0].copy()
        self.hi = model.actuator_ctrlrange[:, 1].copy()
        self.jacp = np.zeros((3, model.nv))
        self.notes: list[str] = []
        self.restart()

    def restart(self) -> None:
        """Forget everything, so the next call stands up from wherever the robot is."""
        self.mode = M_STAND
        self.gz, self.slope = 0.0, np.zeros(2)
        self.posture, self.leaning = STAND, False
        self.t0: float | None = None
        self.q0: np.ndarray | None = None
        self.blend_t = -1.0
        self.want = ACT_NONE
        self.want_t = 0.0
        self.told_fallen = False

    # ------------------------------------------------------------------ per tick
    def __call__(self, t: float, qpos: np.ndarray, qvel: np.ndarray, drive=(0.0, 0.0, 0.0),
                 action: int = ACT_NONE, touch=(0.0, 0.0, 0.0, 0.0)) -> np.ndarray:
        m, d = self.m, self.d
        if self.t0 is None:
            self.t0, self.q0 = t, qpos[7:].copy()

        # Internal model: same equations the robot obeys, evaluated at the measured state.
        d.qpos[:] = qpos
        d.qvel[:] = qvel
        mujoco.mj_fwdPosition(m, d)
        mujoco.mj_fwdVelocity(m, d)
        self.bias = d.qfrc_bias[6:].copy()
        self.foot = [d.site_xpos[i].copy() for i in self.foot_site]
        self.q, self.dq = qpos[7:], qvel[6:]
        self.p, self.v = qpos[:3], qvel[:3]
        self.R = d.xmat[1].reshape(3, 3)
        self.w = self.R @ qvel[3:6]                       # MuJoCo gives it in the body's frame
        self.yaw = math.atan2(self.R[1, 0], self.R[0, 0])
        self.c, self.s = math.cos(self.yaw), math.sin(self.yaw)
        self.up = self.R[2, 2]
        self.touch = [f > TOUCH for f in touch]
        if all(self.touch) and (t == self.t0 or self.mode == M_STAND and self.leaning):
            # after a restart, and for as long as it stands on a slope: where is the floor?
            self.contact = [f.copy() for f in self.foot]
            self.gz, slope = self._plane()
            self.slope += (1.0 if t == self.t0 else K_GROUND * self.dt) * (slope - self.slope)
            self._set_posture()
        if self.mode == M_STAND or self.mode == M_POSE:
            self._level()

        self._decide(t, drive, action)
        if self.mode == M_WALK:
            tau = self._walk(t)
        elif self.mode == M_JUMP:
            tau = self._jump(t)
        elif self.mode == M_POSE:
            tau = self._pose(t)
        else:
            tau = self._stand(t)
            if self.blend_t >= 0.0:
                k = smoothstep((t - self.blend_t) / BLEND_SECONDS)
                if k >= 1.0:
                    self.blend_t = -1.0
                else:
                    tau = (1.0 - k) * self._hold() + k * tau
        return np.clip(tau, self.lo, self.hi)

    # ------------------------------------------------------------------ what to do
    def _decide(self, t: float, drive, action: int) -> None:
        self.cmd = np.array([clamp(drive[k], -VMAX[k], VMAX[k]) for k in range(3)])
        moving = bool(np.any(self.cmd != 0.0))
        if action != ACT_NONE:
            self.want, self.want_t = action, t
        elif self.want != ACT_NONE and t - self.want_t > ACTION_PATIENCE:
            self.want = ACT_NONE

        if self.mode != M_STAND and (self.up < 0.5 or (self.mode == M_WALK and self.p[2] - self.gz < 0.15)):
            self._to_stand(t)                             # it fell: back to the stand ramp
            self.want = ACT_NONE
        if self.mode == M_STAND:
            fallen = self.up < 0.8
            if fallen and (moving or self.want != ACT_NONE) and not self.told_fallen:
                self.told_fallen = True
                self.notes.append("I have fallen over: reset me first")
            if fallen:
                self.want = ACT_NONE
                return
            self.told_fallen = False
            if t - self.t0 < STANDUP_SECONDS or self.p[2] - self.gz < 0.2:
                return                                    # still getting up
            if self.want == ACT_JUMP:
                self._start_walk()                        # yaw and speed references
                self._start_jump(t)
            elif self.want in (ACT_SIT, ACT_LIE, ACT_WAVE):
                self._start_pose(t)
            elif moving:
                self._start_walk()
                self.notes.append("walking")
            if self.want == ACT_STAND:
                self.want = ACT_NONE
        elif self.mode == M_WALK:
            together = self.phase % 0.5 < DUTY - 0.5      # all four feet are on the floor
            if not together:
                return
            if self.want == ACT_JUMP and self.still >= 1:
                self._start_jump(t)
                return
            stopping = not moving or self.want in (ACT_SIT, ACT_LIE, ACT_STAND, ACT_WAVE)
            if stopping and self.still >= STOP_CYCLES:
                self.mode = M_STAND
                self._set_posture()
                self.t0, self.q0 = t - STANDUP_SECONDS, self.q.copy()
                self.blend_t = t
                self.notes.append("standing")
        elif self.mode == M_POSE:
            if self.want in (ACT_SIT, ACT_LIE, ACT_WAVE):
                self._start_pose(t)
            elif moving or self.want in (ACT_STAND, ACT_JUMP):
                self._to_stand(t)                         # get up first
                self.want_t = t

    def _to_stand(self, t: float) -> None:
        self.mode = M_STAND
        self.t0, self.q0 = t, self.q.copy()
        self.blend_t = -1.0

    def _set_posture(self) -> None:
        """The standing pose. On a slope the legs turn from the hips, so that the feet are still
        under the body's weight and not under its belly."""
        ahead = self.c * self.slope[0] + self.s * self.slope[1]
        left = -self.s * self.slope[0] + self.c * self.slope[1]
        self.posture, self.leaning = STAND, math.hypot(ahead, left) > LEVEL
        if self.leaning:
            self.posture = STAND + np.array([-math.atan(left), math.atan(ahead), 0.0] * 4)

    def _start_walk(self) -> None:
        self.mode = M_WALK
        self.blend_t = -1.0
        self.phase = 0.0
        self.still = 0
        self.v_ref = np.zeros(3)
        self.yaw_ref = self.yaw
        self.iv = np.zeros(2)
        self.iz = 0.0
        self.swing = [False] * 4
        self.lift_at = [f.copy() for f in self.foot]
        self.lean = LEAN_SECONDS
        self.contact = [f.copy() for f in self.foot]
        self.gz, self.slope = self._plane()

    def _start_jump(self, t: float) -> None:
        self.want = ACT_NONE
        self.mode, self.part, self.part_t = M_JUMP, J_CROUCH, t
        self.lean = 0.0
        self.z0 = self.top = self.p[2] - self.gz
        self.v_ref[:] = 0.0
        self.iv[:] = 0.0
        self.iz = 0.0

    def _start_pose(self, t: float) -> None:
        if self.want != ACT_LIE and self.up < SIT_UP:     # sitting puts the weight far back
            self.notes.append("too steep to sit here")
            self.want = ACT_NONE
            return
        self.mode, self.pose = M_POSE, self.want
        self.notes.append({ACT_SIT: "sitting down", ACT_LIE: "lying down", ACT_WAVE: "waving a paw"}[self.pose])
        self.want = ACT_NONE
        self.blend_t = -1.0
        self.t0, self.q0 = t, self.q.copy()

    # ------------------------------------------------------------------ stand and poses
    def _support(self) -> np.ndarray:
        """Feedforward: gravity and Coriolis, with the weight shared by the feet on the floor."""
        ff = self.bias.copy()
        stance = [f[2] < STANCE_HEIGHT or on for f, on in zip(self.foot, self.touch)]
        n = sum(stance)
        if n:
            f = np.array([0.0, 0.0, self.weight / n])
            for i, on in zip(self.foot_site, stance):
                if on:
                    mujoco.mj_jacSite(self.m, self.d, self.jacp, None, i)
                    ff -= self.jacp[:, 6:].T @ f
        return ff

    def _stand(self, t: float) -> np.ndarray:
        s = smoothstep((t - self.t0) / STANDUP_SECONDS)
        q_des = (1.0 - s) * self.q0 + s * self.posture
        return KP * (q_des - self.q) - KD * self.dq + s * self._support()

    def _pose(self, t: float) -> np.ndarray:
        s = smoothstep((t - self.t0) / POSE_SECONDS)
        goal = LIE if self.pose == ACT_LIE else SIT
        if self.pose == ACT_WAVE:                         # sit, then lift the front right paw and wave it
            after = t - self.t0 - POSE_SECONDS
            k = smoothstep(after / 0.6) * smoothstep((WAVE_SECONDS - after) / 0.6)
            goal = SIT + k * (WAVE + np.array([0.0] * 5 + [0.45 * math.sin(2.0 * math.pi * 1.6 * after)] + [0.0] * 6) - SIT)
        ff = (1.0 - s) * self._support()                  # in the pose, the PD term carries what is left
        q_des = (1.0 - s) * self.q0 + s * goal
        return KP * (q_des - self.q) - KD * self.dq + ff

    # ------------------------------------------------------------------ the ground, felt with the feet
    def _level(self) -> None:
        """Standing: the floor is where the feet touch it."""
        z = [f[2] - FOOT_R for f, on in zip(self.foot, self.touch) if on]
        if z:
            self.gz = sum(z) / len(z)

    def _plane(self):
        """The plane through the last contact of each foot: height under the body, slope in x and y."""
        mx, my, mz = (sum(c[i] for c in self.contact) / 4 for i in range(3))
        xx = yy = 0.02                                    # with narrow footing, rather believe in a level floor
        xy = xz = yz = 0.0
        for c in self.contact:
            x, y, z = c[0] - mx, c[1] - my, c[2] - mz
            xx, xy, yy, xz, yz = xx + x * x, xy + x * y, yy + y * y, xz + x * z, yz + y * z
        det = xx * yy - xy * xy
        sx = clamp((yy * xz - xy * yz) / det, -SLOPE_MAX, SLOPE_MAX)
        sy = clamp((xx * yz - xy * xz) / det, -SLOPE_MAX, SLOPE_MAX)
        return mz - FOOT_R + sx * (self.p[0] - mx) + sy * (self.p[1] - my), np.array([sx, sy])

    def _feel(self, stance) -> None:
        for k in range(4):
            if stance[k] and self.touch[k]:
                self.contact[k] = self.foot[k].copy()
        gz, slope = self._plane()
        a = K_GROUND * self.dt
        self.gz += self.slope @ self.v[:2] * self.dt      # it moves over the slope it knows
        self.gz += a * (gz - self.gz)
        self.slope += a * (slope - self.slope)

    def _floor(self, x: float, y: float) -> float:
        return self.gz + self.slope[0] * (x - self.p[0]) + self.slope[1] * (y - self.p[1])

    # ------------------------------------------------------------------ walk
    def _reference(self) -> None:
        """Ease the speed reference towards the command; integrate the heading."""
        dt = self.dt
        for k in range(3):
            most = ACCEL[k] * dt * (BRAKE if self.cmd[k] == 0.0 else 1.0)
            self.v_ref[k] += clamp(self.cmd[k] - self.v_ref[k], -most, most)
        self.yaw_ref += self.v_ref[2] * dt
        e = self.yaw_ref - self.yaw
        e = clamp(e - 2.0 * math.pi * math.floor((e + math.pi) / (2.0 * math.pi)), -0.3, 0.3)
        self.yaw_ref = self.yaw + e
        self.yaw_err = e
        self.vd = (self.c * self.v_ref[0] - self.s * self.v_ref[1],
                   self.s * self.v_ref[0] + self.c * self.v_ref[1])

    def _balance(self, stance, az: float, take_off=None) -> np.ndarray:
        """Torques with which the stance feet hold the body level and at speed; az is the
        vertical acceleration wanted (m/s^2, without gravity), take_off the horizontal one of a jump."""
        dt, c, s = self.dt, self.c, self.s
        ex, ey = self.vd[0] - self.v[0], self.vd[1] - self.v[1]
        self.iv[0] = clamp(self.iv[0] + KI_V * (c * ex + s * ey) * dt, -2.0, 2.0)
        self.iv[1] = clamp(self.iv[1] + KI_V * (-s * ex + c * ey) * dt, -2.0, 2.0)
        R, w = self.R, self.w
        # the body's z axis goes to the normal of the floor n: moment ~ z x n
        n = np.array([-self.slope[0], -self.slope[1], 1.0]) / math.sqrt(1.0 + self.slope @ self.slope)
        tilt = (R[1, 2] * n[2] - R[2, 2] * n[1], R[2, 2] * n[0] - R[0, 2] * n[2])
        b = np.array([
            self.mass * (K_V * ex + c * self.iv[0] - s * self.iv[1]),
            self.mass * (K_V * ey + s * self.iv[0] + c * self.iv[1]),
            self.mass * (self.g + az),
            K_TILT * tilt[0] - D_TILT * w[0],
            K_TILT * tilt[1] - D_TILT * w[1],
            K_YAW * self.yaw_err - D_YAW * (w[2] - self.v_ref[2]),
        ])
        if take_off is not None:
            b[0], b[1] = self.mass * take_off[0], self.mass * take_off[1]
            # what spins at take-off keeps spinning in the air, the legs' share included
            mujoco.mj_subtreeVel(self.m, self.d)
            spin = self.d.subtree_angmom[1]
            b[3] = 0.4 * K_TILT * tilt[0] - K_SPIN * spin[0]
            b[4] = 0.4 * K_TILT * tilt[1] - K_SPIN * spin[1]
        # f = B^T (B B^T + reg)^-1 b, with B the map from the feet's forces to force and moment
        com = self.d.subtree_com[1]
        A = np.diag(REG)
        B = [None] * 4
        for k in range(4):
            if stance[k]:
                x, y, z = self.foot[k] - com
                B[k] = np.array([[1, 0, 0], [0, 1, 0], [0, 0, 1], [0, -z, y], [z, 0, -x], [-y, x, 0]])
                A += B[k] @ B[k].T
        lam = np.linalg.solve(A, b)
        tau = self.bias.copy()
        for k in range(4):
            if stance[k]:
                f = B[k].T @ lam
                f[2] = clamp(f[2], 0.0, F_MAX)
                h, most = math.hypot(f[0], f[1]), MU * f[2]
                if h > most:
                    f[0] *= most / h
                    f[1] *= most / h
                mujoco.mj_jacSite(self.m, self.d, self.jacp, None, self.foot_site[k])
                tau -= self.jacp[:, 6:].T @ f
        return tau

    def _height(self, z: float) -> float:
        e = z + self.gz - self.p[2]
        self.iz = clamp(self.iz + KI_Z * e * self.dt, -3.0, 12.0)     # it learns the load it carries
        return K_Z * e - D_Z * (self.v[2] - self.slope @ self.v[:2]) + self.iz

    def _hold(self) -> np.ndarray:
        """All four feet down, at rest."""
        self._reference()
        self._feel((True,) * 4)
        return self._balance((True,) * 4, self._height(HEIGHT))

    def _lean(self) -> bool:
        """Before the first step: on a slope it stands with its weight behind its feet. Two feet
        cannot carry it there, so move the body over the middle of the four first."""
        ex, ey = (sum(f[i] for f in self.foot) / 4 - self.p[i] for i in range(2))
        self.lean -= self.dt
        if self.lean <= 0.0 or math.hypot(ex, ey) < LEAN:
            self.lean = 0.0
            return False
        cmd, self.cmd = self.cmd, np.zeros(3)
        self._reference()
        self.cmd = cmd
        self.vd = (clamp(K_LEAN * ex, -0.3, 0.3), clamp(K_LEAN * ey, -0.3, 0.3))
        self._feel((True,) * 4)
        return True

    def _walk(self, t: float) -> np.ndarray:
        if self.want != ACT_NONE:
            self.cmd[:] = 0.0                             # stop first
            self.want_t = t
        if self.lean > 0.0 and self._lean():
            return self._balance((True,) * 4, self._height(HEIGHT))
        self._reference()
        before = self.phase
        self.phase = (self.phase + self.dt / PERIOD) % 1.0
        if self.phase < before:
            self.still = self.still + 1 if not np.any(self.v_ref) else 0
        leg = [(self.phase + o) % 1.0 for o in PHASE]
        stance = [p < DUTY for p in leg]
        self._feel(stance)
        tau = self._balance(stance, self._height(HEIGHT))

        t_st, t_sw = PERIOD * DUTY, PERIOD * (1.0 - DUTY)
        for k in range(4):
            if stance[k]:
                self.swing[k] = False
                continue
            if not self.swing[k]:
                self.swing[k] = True
                self.lift_at[k] = self.foot[k].copy()
            u = (leg[k] - DUTY) / (1.0 - DUTY)
            # where to step: under the hip, half a stance ahead, further if it is too fast
            nx = self.c * HIP[k, 0] - self.s * HIP[k, 1]
            ny = self.s * HIP[k, 0] + self.c * HIP[k, 1]
            tx = self.p[0] + nx + 0.5 * t_st * (self.v[0] - self.v_ref[2] * ny) + K_STEP * (self.v[0] - self.vd[0])
            ty = self.p[1] + ny + 0.5 * t_st * (self.v[1] + self.v_ref[2] * nx) + K_STEP * (self.v[1] - self.vd[1])
            g, dg = smoothstep(u), 6.0 * u * (1.0 - u) / t_sw
            x0, y0 = self.lift_at[k][0], self.lift_at[k][1]
            goal = np.array([x0 + g * (tx - x0), y0 + g * (ty - y0),
                             self._floor(x0 + g * (tx - x0), y0 + g * (ty - y0))
                             + FOOT_R + LIFT * math.sin(math.pi * u) - 0.005 * u])
            vx, vy = dg * (tx - x0), dg * (ty - y0)
            speed = np.array([vx, vy, LIFT * math.pi / t_sw * math.cos(math.pi * u)
                              + self.slope[0] * vx + self.slope[1] * vy])
            tau += self._foot_force(k, goal, speed)
        return tau

    def _foot_force(self, k: int, goal: np.ndarray, speed: np.ndarray) -> np.ndarray:
        """Joint torques that pull foot k to a point in the world, moving at a given speed."""
        mujoco.mj_jacSite(self.m, self.d, self.jacp, None, self.foot_site[k])
        v = self.jacp @ self.d.qvel
        return self.jacp[:, 6:].T @ (K_FOOT * (goal - self.foot[k]) + D_FOOT * (speed - v))

    # ------------------------------------------------------------------ jump
    def _jump(self, t: float) -> np.ndarray:
        leap = self.cmd.copy()                            # where to: the speed to take off with
        self.cmd[:] = 0.0
        if self.part == J_LAND:
            self.cmd[:] = leap
        self._reference()
        s = t - self.part_t
        self.gz += self.slope @ self.v[:2] * self.dt      # height is measured from the floor it knows
        z, vz = self.p[2] - self.gz, self.v[2]
        v0 = math.sqrt(2.0 * self.g * JUMP_HEIGHT)
        if self.part == J_CROUCH:
            if s < CROUCH_SECONDS:
                goal = self.z0 + (CROUCH_Z - self.z0) * smoothstep(s / (0.8 * CROUCH_SECONDS))
                return self._balance((True,) * 4, K_Z * (goal - z) - D_Z * vz)
            self.part, self.part_t = J_PUSH, t
            self.z0 = z
        if self.part == J_PUSH:
            if z < TAKEOFF_Z and t - self.part_t < 0.3:
                # constant acceleration to the take-off speed over what is left of the stroke
                az = (v0 * v0 - max(vz, 0.0) ** 2) / (2.0 * max(TAKEOFF_Z - z, 0.02))
                left = max(2.0 * (TAKEOFF_Z - z) / (v0 + max(vz, 0.0)), 0.02)      # time to take-off
                vx = self.c * leap[0] - self.s * leap[1]
                vy = self.s * leap[0] + self.c * leap[1]
                return self._balance((True,) * 4, clamp(az, 0.0, 40.0),
                                     take_off=((vx - self.v[0]) / left, (vy - self.v[1]) / left))
            self.part, self.part_t = J_FLY, t
            self.top = z
        if self.part == J_FLY:
            self.top = max(self.top, z)
            low = min(f[2] - self._floor(f[0], f[1]) for f in self.foot)
            down = vz < 0.0 and (low < FOOT_R + 0.008 or any(self.touch))
            if not down and t - self.part_t < 1.0:
                tau = self.bias.copy()
                length = TUCK if vz > -0.4 * v0 else REACH
                for k in range(4):
                    nx = self.c * HIP[k, 0] - self.s * HIP[k, 1]
                    ny = self.s * HIP[k, 0] + self.c * HIP[k, 1]
                    goal = np.array([self.p[0] + nx + 0.5 * PERIOD * DUTY * self.v[0],
                                     self.p[1] + ny + 0.5 * PERIOD * DUTY * self.v[1], self.p[2] - length])
                    tau += 0.6 * self._foot_force(k, goal, self.v)
                return tau
            if down and low > FOOT_R + 0.008:             # on something higher than where it took off
                self.gz += low - FOOT_R
                z = self.p[2] - self.gz
            self.part, self.part_t = J_LAND, t
            self.iz = 0.0
            self.iv[:] = 0.0
            self.v_ref[0] = clamp(self.c * self.v[0] + self.s * self.v[1], -VMAX[0], VMAX[0])
            self.v_ref[1] = clamp(-self.s * self.v[0] + self.c * self.v[1], -VMAX[1], VMAX[1])
            self._reference()
            self.notes.append(f"jumped: the body rose to {self.top:.2f} m")
        if t - self.part_t < LAND_SECONDS:
            return self._balance((True,) * 4, 60.0 * (HEIGHT - z) - 14.0 * vz)
        self.mode = M_WALK                                # steps settle what is left of the speed
        self.phase = 0.0
        self.still = 0
        self.iz = 0.0
        self.swing = [False] * 4
        self.contact = [np.array([f[0], f[1], self._floor(f[0], f[1]) + FOOT_R]) for f in self.foot]
        return self._walk(t)


def damping_action(qvel: np.ndarray, nu: int = 12) -> np.ndarray:
    """mjrt's safe action for this scene: joints become dampers, the robot sinks gently."""
    return -DAMPING_KD * qvel[6:6 + nu]
