"""Stress test: payload, wind, floor, terrain and motor heat (reference version).

Mirrors mjrt/env.c, which runs the same physics on QNX. Used by host/stress_map.py
(the breaking-point table) and by the mock.

What is modelled, and how far it goes:
  load   steel plates on top of the payload body: real mass and inertia, added to
         that body. The controller is not told, so it sags and at some load gives way.
  wind   aerodynamic drag F = 1/2 rho Cd A v^2 on the payload body and its load, in
         gusts (an Ornstein-Uhlenbeck process with a fixed seed). The legs' drag is left out.
  floor  only the friction coefficient of a wet or icy floor. No water is simulated.
  terrain  a ramp or bumps: geometry in the model, put in front of the robot when wanted.
  heat   a first-order temperature model per motor with a torque limit that falls
         when the motor is hot. The constants are illustrative, not a datasheet's.
Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

LOAD_MAX = 60.0                           # kg
PLATE_HX, PLATE_HY, PLATE_RHO = 0.15, 0.09, 7850.0 * 0.5   # half footprint (m); steel, loosely stacked
RAMP_DT = 0.25                            # s between load steps of a ramp
RAMP_MAX = 5.0                            # kg/s
WIND_MAX = 30.0                           # m/s at WIND_REF height
WIND_REF, WIND_Z0 = 0.32, 0.01            # m: the wind is weaker near the ground (log profile)
RHO_CD = 1.2 * 1.1                        # air density * drag coefficient of a box
GUST_TAU, GUST_SIGMA = 1.0, 0.5           # s, relative speed
FRICTION = {"dry": None, "wet": 0.5, "ice": 0.1}
AMBIENT0, AMBIENT_MIN, AMBIENT_MAX = 25.0, -40.0, 80.0
T_RISE, T_TAU = 585.0, 60.0               # K at full torque for ever (so a third of it: +65 K); s
T_WARN, T_CUT = 90.0, 130.0               # full torque below T_WARN, none above T_CUT
UP_SECONDS = 0.5                          # standing this long counts as "up"
DOWN_SECONDS = 0.3                        # not standing this long counts as "down"
HELD_SECONDS = 1.0                        # "held": the load this long before going down
TERRAIN_AHEAD = 0.6                       # m in front of the robot's middle
STORM = (15.0, 90.0, 0.5)                 # m/s, degrees, gust


class Env:
    """The environment of one scene. `event` is called with each log line."""

    def __init__(self, m: mujoco.MjModel, body: str | None = None, min_height: float = 0.0, event=None):
        self.m, self.event = m, event or (lambda text: None)
        self.scratch = mujoco.MjData(m)
        self.body = m.body(body).id if body else -1
        self.wind_body = self.body if body else min(1, m.nbody - 1)
        self.min_height = min_height
        b = self.body
        self.orig_friction = m.geom_friction[:, 0].copy()
        if b >= 0:
            self.orig = (float(m.body_mass[b]), m.body_ipos[b].copy(), m.body_iquat[b].copy(),
                         m.body_inertia[b].copy(), int(m.body_sameframe[b]))
        # box around the body's first geom with collision or mass, for drag and the load's seat
        g = int(m.body_geomadr[self.wind_body]) if m.body_geomnum[self.wind_body] > 0 else -1
        self.half = m.geom_aabb[g, 3:6].copy() if g >= 0 else np.zeros(3)
        self.seat = float(m.geom_pos[g, 2] + m.geom_aabb[g, 2] + m.geom_aabb[g, 5]) if g >= 0 else 0.0
        self.is_motor = [int(m.actuator_gaintype[i]) == int(mujoco.mjtGain.mjGAIN_FIXED)
                         and int(m.actuator_biastype[i]) == int(mujoco.mjtBias.mjBIAS_NONE)
                         and m.actuator_ctrlrange[i, 0] < m.actuator_ctrlrange[i, 1] for i in range(m.nu)]
        self.terrain = 0                                  # body id of terrain_<name>, 0: flat
        self.load = 0.0
        self.rng = 0x9E3779B9
        self.up, self.down, self.up_for, self.down_for = False, False, 0.0, 0.0
        self._clear_values()

    def _clear_values(self) -> None:
        self.ramp = self.ramp_wait = 0.0
        self.history: list[tuple[float, float]] = []      # (age, load before the change)
        self.wind = self.wind_deg = self.gust = self.gust_x = self.wind_now = 0.0
        self.floor = "dry"
        self.ambient = AMBIENT0
        self.temp = np.full(self.m.nu, AMBIENT0)
        self.scale = np.ones(self.m.nu)
        self.hot = [0] * self.m.nu                        # 0 normal, 1 derating, 2 cut out

    # ---------------------------------------------------------------- model changes
    def load_height(self) -> float:
        return self.load / (PLATE_RHO * 4.0 * PLATE_HX * PLATE_HY)

    def set_load(self, kg: float) -> None:
        m, b = self.m, self.body
        mass, ipos, iquat, inertia, same = self.orig
        self.load = kg
        if kg <= 0.0:
            m.body_mass[b], m.body_sameframe[b] = mass, same
            m.body_ipos[b], m.body_iquat[b], m.body_inertia[b] = ipos, iquat, inertia
        else:
            h = self.load_height()
            p = np.array([0.0, 0.0, self.seat + h / 2])
            total = mass + kg
            com = (mass * ipos + kg * p) / total
            rot = np.zeros(9)
            mujoco.mju_quat2Mat(rot, iquat)
            rot = rot.reshape(3, 3)

            def shift(d, mm):
                return mm * (float(d @ d) * np.eye(3) - np.outer(d, d))
            w, d, hh = 2 * PLATE_HX, 2 * PLATE_HY, h
            plates = kg / 12.0 * np.diag([d * d + hh * hh, w * w + hh * hh, w * w + d * d])
            full = rot @ np.diag(inertia) @ rot.T + shift(ipos - com, mass) + plates + shift(p - com, kg)
            val, vec, quat = np.zeros(3), np.zeros(9), np.zeros(4)
            mujoco.mju_eig3(val, vec, quat, full.flatten())
            m.body_mass[b], m.body_sameframe[b] = total, 0
            m.body_ipos[b], m.body_iquat[b], m.body_inertia[b] = com, quat, val
        mujoco.mj_setConst(m, self.scratch)

    def set_floor(self, name: str) -> None:
        mu = FRICTION[name]
        self.floor = name
        # A contact uses the larger friction of its two geoms, so lower all of them.
        self.m.geom_friction[:, 0] = self.orig_friction if mu is None else np.minimum(self.orig_friction, mu)

    def _move_terrain(self, d: mujoco.MjData, b: int, pos, yaw: float) -> None:
        k = int(self.m.body_mocapid[b])
        d.mocap_pos[k] = d.xpos[b] = pos
        d.mocap_quat[k] = d.xquat[b] = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))

    def set_terrain(self, name: str, d: mujoco.MjData) -> None:
        """The body terrain_<name> comes in front of the robot; the one that was there leaves."""
        b = 0 if name == "flat" else self.m.body("terrain_" + name).id
        if self.terrain:
            self._move_terrain(d, self.terrain, self.m.body_pos[self.terrain], 0.0)
        self.terrain = b
        if b:
            p, r = d.xpos[self.wind_body], d.xmat[self.wind_body].reshape(3, 3)
            yaw = math.atan2(r[1, 0], r[0, 0])
            self._move_terrain(d, b, (p[0] + TERRAIN_AHEAD * math.cos(yaw), p[1] + TERRAIN_AHEAD * math.sin(yaw), 0.0), yaw)

    def terrain_name(self) -> str:
        return self.m.body(self.terrain).name.removeprefix("terrain_") if self.terrain else "flat"

    def ground_under(self, d: mujoco.MjData, b: int) -> float:
        """How high the terrain is under body b: the mean of four points, at its corners."""
        if not self.terrain:
            return 0.0
        m, total = self.m, 0.0
        r, down = d.xmat[b].reshape(3, 3), np.array([0.0, 0.0, -1.0])
        geoms = range(m.body_geomadr[self.terrain], m.body_geomadr[self.terrain] + m.body_geomnum[self.terrain])
        for x, y in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            start = d.xpos[b] + r[:, 0] * x * self.half[0] + r[:, 1] * y * self.half[1]
            start[2], top = 10.0, 0.0
            for i in geoms:
                dist = mujoco.mju_rayGeom(d.geom_xpos[i], d.geom_xmat[i], m.geom_size[i], start, down, int(m.geom_type[i]))
                if dist >= 0.0:
                    top = max(top, 10.0 - dist)
            total += top
        return total / 4.0

    def clear(self, d: mujoco.MjData) -> None:
        self._clear_values()
        self.set_terrain("flat", d)
        if self.body >= 0:
            self.set_load(0.0)
        self.set_floor("dry")

    def on_reset(self, d: mujoco.MjData) -> None:
        """The conditions stay, the robot starts afresh and cool, with the terrain in front of it again."""
        self.set_terrain(self.terrain_name(), d)
        self.up, self.down, self.ramp, self.up_for, self.down_for = False, False, 0.0, 0.0, 0.0
        self.temp[:] = self.ambient
        self.hot = [0] * self.m.nu

    # ---------------------------------------------------------------- for the mock: the cmd verbs and files
    def command(self, verb: str, args: list[str], d: mujoco.MjData) -> int:
        """env_command() in mjrt/env.c; returns the HTTP status mjweb would give."""
        def num(s, lo, hi):
            v = float(s)
            if not lo <= v <= hi:
                raise ValueError(s)
            return v
        try:
            if verb == "load":
                if self.body < 0:
                    return 400
                if len(args) == 2 and args[0].lower() == "ramp":
                    rate = num(args[1], 0.0, RAMP_MAX)
                    if rate > 0.0 and not self.up:
                        return 409
                    self.ramp, self.ramp_wait, self.history = rate, 0.0, []
                    return 204
                (kg,) = args
                kg = num(kg, 0.0, LOAD_MAX)
                self.ramp = 0.0
                self.set_load(kg)
            elif verb == "wind" and 1 <= len(args) <= 3:
                v = num(args[0], 0.0, WIND_MAX)
                deg = num(args[1], -360.0, 360.0) if len(args) > 1 else self.wind_deg
                gust = num(args[2], 0.0, 1.0) if len(args) > 2 else self.gust
                self.wind, self.wind_deg, self.gust = v, deg, gust
            elif verb == "floor":
                (name,) = args
                self.set_floor(name.lower())
            elif verb == "terrain":
                (name,) = args
                self.set_terrain(name.lower(), d)
            elif verb == "heat":
                (t,) = args
                self.ambient = num(t, AMBIENT_MIN, AMBIENT_MAX)
            elif verb == "motor":
                name, share = args
                i = self.m.actuator(name).id
                if not self.is_motor[i]:
                    return 400
                self.scale[i] = num(share, 0.0, 1.0)
            elif verb == "storm" and not args:
                self.wind, self.wind_deg, self.gust = STORM
                self.set_floor("wet")
            elif verb == "env" and [a.lower() for a in args] == ["clear"]:
                self.clear(d)
            else:
                return 400
        except (ValueError, KeyError):
            return 400
        return 204

    def state(self) -> dict:
        """The "env" object of the state file (mjrt/export.c)."""
        return {"payload": self.body, "load": round(self.load, 2), "ramp": self.ramp, "wind": self.wind,
                "wind_deg": self.wind_deg, "gust": self.gust, "wind_now": round(self.wind_now, 1),
                "floor": self.floor, "terrain": self.terrain_name(), "ambient": round(self.ambient), "up": int(self.up), "down": int(self.down),
                "motor_c": [round(float(t)) for t in self.temp],
                "motor_scale": [round(float(s), 2) for s in self.scale]}

    def text(self) -> str:
        lines = []
        if self.body > 0:
            lines += [f"load     {self.load:.2f} kg on {self.m.body(self.body).name}"
                      f"{' (ramp running)' if self.ramp > 0 else ''}",
                      f"robot    {'DOWN' if self.down else 'standing' if self.up else 'not standing yet'}"]
        lines += [f"wind     {self.wind:.1f} m/s towards {self.wind_deg:.0f} deg, gust {self.gust:.2f} "
                  f"(now {self.wind_now:.1f} m/s)", f"floor    {self.floor}", f"terrain  {self.terrain_name()}",
                  f"ambient  {self.ambient:.0f} C"]
        lines += [f"motor    {self.m.actuator(i).name:<16} {self.temp[i]:5.1f} C  {100 * self.scale[i]:3.0f}%"
                  for i in range(self.m.nu)]
        return "\n".join(lines) + "\n"

    # ---------------------------------------------------------------- once per tick
    def limit_motors(self, d: mujoco.MjData, dt: float) -> None:
        """Weak and hot motors: changes d.ctrl. Call after the command is in d.ctrl."""
        m = self.m
        for i in range(m.nu):
            if not self.is_motor[i]:
                continue
            umax = max(abs(m.actuator_ctrlrange[i, 0]), abs(m.actuator_ctrlrange[i, 1]))
            cap = umax * min(max((T_CUT - self.temp[i]) / (T_CUT - T_WARN), 0.0), 1.0)
            u = min(max(float(d.ctrl[i]), -cap), cap) * self.scale[i]
            d.ctrl[i] = u
            r = u / umax
            self.temp[i] += dt / T_TAU * (T_RISE * r * r - (self.temp[i] - self.ambient))
            level = 2 if self.temp[i] >= T_CUT - 5.0 else 1 if self.temp[i] >= T_WARN else 0
            if level > self.hot[i]:
                self.hot[i] = level
                self.event(f"motor {m.actuator(i).name} {'nearly cut out' if level == 2 else 'hot, torque limited'}"
                           f": {self.temp[i]:.0f} C")
            elif self.hot[i] and self.temp[i] < T_WARN - 5.0:
                self.hot[i] = 0

    def _normal(self) -> float:
        """Standard normal from a fixed-seed xorshift: the same gusts everywhere."""
        s = 0.0
        for _ in range(12):
            x = self.rng
            x ^= (x << 13) & 0xFFFFFFFF
            x ^= x >> 17
            x ^= (x << 5) & 0xFFFFFFFF
            self.rng = x
            s += x / 4294967296.0
        return s - 6.0

    def wind_force(self, d: mujoco.MjData, dt: float) -> np.ndarray:
        """World-frame force on self.wind_body for this step."""
        f = np.zeros(3)
        if self.wind <= 0.0:
            self.wind_now = 0.0
            return f
        self.gust_x += -self.gust_x * dt / GUST_TAU + GUST_SIGMA * math.sqrt(2 * dt / GUST_TAU) * self._normal()
        self.wind_now = max(0.0, self.wind * (1.0 + self.gust * self.gust_x))
        a = math.radians(self.wind_deg)
        c, s = math.cos(a), math.sin(a)
        z = max(float(d.xpos[self.wind_body][2]), WIND_Z0)
        profile = min(math.log(z / WIND_Z0) / math.log(WIND_REF / WIND_Z0), 1.0)
        # drag follows the air speed past the body, so a moving body feels less of it
        v = self.wind_now * profile - float(d.cvel[self.wind_body][3] * c + d.cvel[self.wind_body][4] * s)
        r = d.xmat[self.wind_body].reshape(3, 3)
        # area facing the wind: the body's box and the load on it
        hx, hy, hz = self.half
        fx, fy, fz = (abs(r[0, k] * c + r[1, k] * s) for k in range(3))
        area = 4.0 * (fx * hy * hz + fy * hx * hz + fz * hx * hy)
        area += 2.0 * self.load_height() * (fx * PLATE_HY + fy * PLATE_HX)
        mag = 0.5 * RHO_CD * area * v * abs(v)
        f[0], f[1] = mag * c, mag * s
        return f

    def _with_load(self) -> str:
        return f" with {self.load:.1f} kg on top" if self.load > 0 else ""

    def is_standing(self, d: mujoco.MjData) -> bool:
        z = float(d.xpos[self.body][2]) - self.ground_under(d, self.body)
        return bool(d.xmat[self.body].reshape(3, 3)[2, 2] > 0.9 and z > self.min_height)

    def after_step(self, d: mujoco.MjData, dt: float, safe: bool = False) -> None:
        """Down detection and the load ramp. `safe`: the safe action is on."""
        if self.body < 0:
            return
        self.history = [(a + dt, kg) for a, kg in self.history if a + dt < HELD_SECONDS + RAMP_DT]
        if self.is_standing(d):
            self.up_for, self.down_for = self.up_for + dt, 0.0
            if self.up_for >= UP_SECONDS and not self.up:
                self.up = True
                if self.down:
                    self.down = False
                    self.event(f"UP: standing again{self._with_load()}")
        else:
            self.up_for, self.down_for = 0.0, self.down_for + dt
            if safe:                                      # mjrt itself lets it sink: not a collapse
                self.up, self.ramp = False, 0.0
            if self.up and self.down_for >= DOWN_SECONDS:
                self.up, self.down = False, True
                self.event(f"DOWN: the robot went down{self._with_load()}")
                if self.ramp > 0.0:
                    self.ramp = 0.0
                    held = next((kg for a, kg in self.history if a <= HELD_SECONDS), self.load)
                    self.event(f"breaking point: held {held:.1f} kg, down at {self.load:.1f} kg")
        if self.ramp > 0.0 and self.up:
            self.ramp_wait += dt
            if self.ramp_wait >= RAMP_DT - 1e-9:
                self.ramp_wait = 0.0
                self.history.append((0.0, self.load))
                kg = min(self.load + self.ramp * RAMP_DT, LOAD_MAX)
                self.set_load(kg)
                if kg >= LOAD_MAX:
                    self.ramp = 0.0
                    self.event(f"ramp done: still standing with {kg:.1f} kg on top")
