"""Host stand-in for mjrt + mjweb, for building the viewer without QNX.

It runs the same models with MuJoCo's Python bindings and the reference
controllers in host/mjrt_ref, imitates mjrt's tick semantics (safe action,
missed deadlines, watchdog, SLM-style restarts, fault injection) and serves
the same HTTP API as mjweb/mjweb.c.

It is a development tool only. /api/system reports "mock": true and the viewer
shows a MOCK badge; none of its timing numbers say anything about QNX. Its
Playground accepts and checks models like mjrt -R does, but does not run the Lua
code (that happens on QNX, in ctl_lua): the safe action stays on.

    PYTHONPATH=host python host/mock_mjrt.py [--port 8080] [--web web/dist]

Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
"""
from __future__ import annotations

import argparse
import json
import math
import mimetypes
import os
import platform
import re
import shutil
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import mujoco
import numpy as np

from mjrt_ref import cartpole as cp
from mjrt_ref import env as stress
from mjrt_ref import quadruped as quad

ROOT = Path(__file__).resolve().parents[1]
HIST_EDGES = (5, 10, 20, 50, 100, 200, 500, 1000)
HIST_NAMES = ("<5us", "5-10us", "10-20us", "20-50us", "50-100us", "100-200us", "200-500us", "0.5-1ms", ">1ms")
SLM_RESPAWN_S = 0.1          # process restart
SETTLE_S = 1.5               # controllers run with -w 1500
MAX_MISSED = 3
WATCHDOG_MS = 250


def _geom_type_names() -> dict[int, str]:
    t = mujoco.mjtGeom
    return {int(t.mjGEOM_PLANE): "plane", int(t.mjGEOM_SPHERE): "sphere", int(t.mjGEOM_CAPSULE): "capsule",
            int(t.mjGEOM_ELLIPSOID): "ellipsoid", int(t.mjGEOM_CYLINDER): "cylinder",
            int(t.mjGEOM_BOX): "box", int(t.mjGEOM_MESH): "mesh"}


GEOM_TYPES = _geom_type_names()


def r(v, nd):
    return [round(float(x), nd) for x in v]


class Events:
    """mjrt/events.c: a ring of the last 64 events."""

    def __init__(self) -> None:
        self.items: list[tuple[int, float, float, str]] = []
        self.seq = 0
        self.t0 = time.monotonic()
        self.lock = threading.Lock()

    def add(self, sim_t: float, text: str) -> None:
        with self.lock:
            self.seq += 1
            self.items.append((self.seq, sim_t, time.monotonic() - self.t0, text))
            del self.items[:-64]

    def recent(self, n: int) -> list[tuple[int, float, float, str]]:
        with self.lock:
            return list(self.items[-n:])


def model_json(m: mujoco.MjModel) -> bytes:
    """Same structure as export_model_json() in mjrt/export.c."""
    def name(obj, i, fallback):
        n = mujoco.mj_id2name(m, obj, i)
        return n if n else fallback

    O = mujoco.mjtObj
    geoms = []
    for i in range(m.ngeom):
        rgba = m.geom_rgba[i]
        mat = int(m.geom_matid[i])
        if mat >= 0 and tuple(float(x) for x in rgba) == (0.5, 0.5, 0.5, 1.0):
            rgba = m.mat_rgba[mat]
        geoms.append({"id": i, "name": name(O.mjOBJ_GEOM, i, f"geom{i}"), "body": int(m.geom_bodyid[i]),
                      "type": GEOM_TYPES.get(int(m.geom_type[i]), "other"), "group": int(m.geom_group[i]),
                      "size": r(m.geom_size[i], 5), "pos": r(m.geom_pos[i], 5), "quat": r(m.geom_quat[i], 6),
                      "rgba": r(rgba, 3)})
    doc = {
        "name": bytes(m.names).split(b"\0")[0].decode() or "model",
        "mujoco": mujoco.mj_versionString(),
        "timestep": float(m.opt.timestep),
        "nq": int(m.nq), "nv": int(m.nv), "nu": int(m.nu), "nbody": int(m.nbody),
        "bodies": [{"id": b, "name": name(O.mjOBJ_BODY, b, f"body{b}"), "parent": int(m.body_parentid[b]),
                    "mass": round(float(m.body_mass[b]), 4)} for b in range(m.nbody)],
        "geoms": geoms,
        "actuators": [{"name": name(O.mjOBJ_ACTUATOR, i, f"act{i}"), "ctrlrange": r(m.actuator_ctrlrange[i], 6)}
                      for i in range(m.nu)],
        "keyframes": [name(O.mjOBJ_KEY, k, f"key{k}") for k in range(m.nkey)],
    }
    return (json.dumps(doc, separators=(",", ":")) + "\n").encode()


class QuadrupedProc:
    """Stands in for controllers/ctl_quadruped.c."""
    exe = "ctl_quadruped"
    drives = True                         # it follows walk, jump, sit... (MJRT_REQ_DRIVES)

    def __init__(self, m: mujoco.MjModel) -> None:
        self.ctl = quad.QuadrupedController(m)
        self.touch = int(m.sensor("FL_touch").adr[0])      # the four feet, in the model's order
        self.epoch = self.safe_from = None
        self.note = f"ctl_quadruped up: model-based control (MuJoCo {mujoco.mj_versionString()} inside the controller)"

    def command(self, sc: "Scene") -> np.ndarray:
        t = float(sc.d.time)
        self.safe_from = None if not sc.safe_active else t if self.safe_from is None else self.safe_from
        if sc.epoch != self.epoch or (self.safe_from is not None and (
                self.ctl.mode == quad.M_STAND or t - self.safe_from > 0.02)):
            self.epoch = sc.epoch
            self.ctl.restart()
        u = self.ctl(sc.d.time, sc.d.qpos.copy(), sc.d.qvel.copy(), sc.drive.v, sc.drive.take_action(),
                     sc.d.sensordata[self.touch:self.touch + 4].copy())
        if self.ctl.notes:
            self.note = self.ctl.notes[-1]
            self.ctl.notes.clear()
        return u


class PolicyProc:
    """Stands in for controllers/ctl_policy.c."""
    exe = "ctl_policy"

    def __init__(self, params: np.ndarray) -> None:
        self.params = params
        self.since = cp.DECIMATION
        self.u = 0.0
        self.note = f"ctl_policy up: {cp.HIDDEN}-unit neural network, self-test passed (max error 0.0e+00)"

    def command(self, sc: "Scene") -> np.ndarray:
        self.since += 1
        if self.since >= cp.DECIMATION:
            self.since = 0
            self.u = cp.act(self.params, cp.observe(sc.d.qpos, sc.d.qvel))
        return np.array([self.u])


class Drive:
    """mjrt/drive.c: what the operator asks the robot to do."""
    LIMITS = quad.VMAX
    GETTING_UP = 3.0
    UNKNOWN, QUIET = -1, -2

    def __init__(self) -> None:
        self.clear()

    def clear(self) -> None:
        self.v, self.left, self.low, self.action = [0.0, 0.0, 0.0], 0.0, 0.0, 0

    def take_action(self) -> int:
        action, self.action = self.action, 0
        return action

    def command(self, proc, verb: str, args: list[str]) -> int:
        """An HTTP status, or UNKNOWN or QUIET."""
        action = quad.ACTIONS.get(verb, 0)
        if not action and verb not in ("walk", "stop"):
            return self.UNKNOWN
        if proc is None:
            return 409
        if not getattr(proc, "drives", False):
            return 501
        if verb == "walk":
            try:
                x = [float(a) for a in args]
            except ValueError:
                return 400
            v = (x[:3] + [0.0] * 3)[:3]
            if not 1 <= len(x) <= 4 or not all(abs(a) <= lim for a, lim in zip(v, self.LIMITS)):
                return 400
            if len(x) == 4 and not 0.05 <= x[3] <= 3600.0:
                return 400
            same, self.v = v == self.v, v
            self.left = x[3] if len(x) == 4 else math.inf
            if self.low == math.inf:
                self.low = self.GETTING_UP
            return self.QUIET if same else 204
        if args:
            return 400
        if verb != "jump":                        # a jump keeps the speed: it leaps
            self.v, self.left = [0.0, 0.0, 0.0], 0.0
        if action:
            self.action = action
            self.low = math.inf if verb in ("sit", "lie", "wave") else self.GETTING_UP
        return 204

    def tick(self, dt: float) -> None:
        if self.left > 0.0:
            self.left -= dt
            if self.left <= 0.0:
                self.v, self.left = [0.0, 0.0, 0.0], 0.0
        if self.low > 0.0:
            self.low -= dt


class Scene:
    def __init__(self, name: str, xml: Path, key: str, safe_gain: float, make_proc,
                 payload: str | None = None, min_z: float = 0.0) -> None:
        self.name = name
        self.path = xml
        self.m = mujoco.MjModel.from_xml_path(str(xml))
        self.d = mujoco.MjData(self.m)
        self.rate_hz = 1.0 / self.m.opt.timestep
        # a named keyframe; with none, the first keyframe if any (as mjrt -R does), else qpos0
        self.init_key = self.m.key(key).id if key else (0 if self.m.nkey else -1)
        self.stopped = False
        self.safe_gain = safe_gain
        self.make_proc = make_proc
        self.events = Events()
        self.lock = threading.Lock()
        self.model_json = model_json(self.m)
        self.env = stress.Env(self.m, payload, min_z, self.event)

        self.drive = Drive()

        self.tick_n = 0
        self.epoch = 0
        self.paused = False
        self.force_safe = False
        self.safe_active = False
        self.reset_pending = False
        self.reset_key = -1
        self.pushes: list[list] = []          # [body, fx, fy, fz, ticks_left]

        self.proc = None                      # the controller "process"
        self.pid = 0
        self.next_pid = 4100 + 37 * len(name)
        self.connects = 0
        self.restarts = 0
        self.ctl_missed = 0
        self.ctl_silent = 0
        self.ctl_bad = False
        self.hung = False
        self.nan_left = 0
        self.watchdog_fired = False
        self.respawn_at = time.monotonic() + SETTLE_S
        self.fault_note = ""
        self.stats_reset()

        self.reset_to(self.init_key)
        self.publish()
        self.event(f"mjrt started: MuJoCo {mujoco.mj_versionString()}, model {self.model_name()} "
                   f"(nq {self.m.nq}, nv {self.m.nv}, nu {self.m.nu})")
        self.event(f"serving /dev/mujoco/{name}")
        self.event(f"physics running: {self.rate_hz:.1f} Hz (MOCK: a Python thread on the host, not QNX)")

    # -------------------------------------------------------------- helpers
    def reset_to(self, key: int) -> None:
        if key >= 0:
            mujoco.mj_resetDataKeyframe(self.m, self.d, key)
        else:
            mujoco.mj_resetData(self.m, self.d)
        mujoco.mj_forward(self.m, self.d)

    def model_name(self) -> str:
        return bytes(self.m.names).split(b"\0")[0].decode()

    def event(self, text: str) -> None:
        self.events.add(self.d.time, text)

    def stats_reset(self) -> None:
        self.st = {"ticks": 0, "overruns": 0, "missed": 0, "rejected": 0, "safe_engaged": 0,
                   "watchdog_kills": 0, "min": 0.0, "max": 0.0, "sum": 0.0, "jitter_max": 0.0,
                   "hist": [0] * len(HIST_NAMES)}
        self.prev_start = None

    def publish(self) -> None:
        d = self.d
        self.snap = {"tick": self.tick_n, "t": float(d.time), "qpos": d.qpos.copy(), "qvel": d.qvel.copy(),
                     "ctrl": d.ctrl.copy(), "sensor": d.sensordata.copy(), "xpos": d.xpos.copy(),
                     "xquat": d.xquat.copy()}

    # -------------------------------------------------------------- the controller process
    def connect(self) -> None:
        self.proc = self.make_proc()
        self.drive.clear()
        self.pid = self.next_pid
        self.next_pid += 7
        self.connects += 1
        if self.connects > 1:
            self.restarts += 1
        self.ctl_missed = self.ctl_silent = 0
        self.ctl_bad = self.hung = False
        self.nan_left = 0
        self.watchdog_fired = False
        self.event(f"controller connected: pid {self.pid}{' (restarted)' if self.restarts else ''}")

    def disconnect(self) -> None:
        self.event(f"controller disconnected: pid {self.pid}")
        self.proc = None
        self.drive.clear()
        self.pid = 0
        self.respawn_at = time.monotonic() + SLM_RESPAWN_S + SETTLE_S

    def apply_safe(self) -> None:
        m, d = self.m, self.d
        for i in range(m.nu):
            u = 0.0
            if m.actuator_trntype[i] == mujoco.mjtTrn.mjTRN_JOINT:
                gear = m.actuator_gear[i, 0]
                qd = d.qvel[m.jnt_dofadr[m.actuator_trnid[i, 0]]]
                u = -self.safe_gain * qd / gear if gear else 0.0
            lo, hi = m.actuator_ctrlrange[i]
            d.ctrl[i] = min(max(u, lo), hi) if lo < hi else u

    # -------------------------------------------------------------- one physics tick (mjrt/physics.c)
    def tick(self, start: float) -> None:
        m, d = self.m, self.d
        with self.lock:
            if self.reset_pending:
                key = self.reset_key if self.reset_key >= 0 else self.init_key
                self.reset_to(key)
                self.pushes.clear()
                self.env.on_reset(d)
                self.drive.clear()
                self.epoch += 1
                self.reset_pending, self.reset_key = False, -1
                self.event(f"reset (epoch {self.epoch})" + (f" to keyframe {m.key(key).name}" if key >= 0 else ""))

            if self.proc is None and self.make_proc is not None and time.monotonic() >= self.respawn_at:
                self.connect()

            # the controller answers from the state published by the previous tick
            heard, cmd = False, None
            if self.proc is not None and not self.hung:
                heard = True
                if self.fault_note:
                    self.event("controller says: " + self.fault_note)
                    self.fault_note = ""
                if self.proc.note:
                    self.event("controller says: " + self.proc.note)
                    self.proc.note = ""
                cmd = self.proc.command(self)
                if self.nan_left > 0:
                    self.nan_left -= 1
                    cmd = np.full(m.nu, np.nan)
                if np.all(np.isfinite(cmd)):
                    self.ctl_bad = False
                else:
                    self.ctl_bad = True
                    cmd = None
                    self.st["rejected"] += 1
                    if self.st["rejected"] == 1 or self.st["rejected"] % 100 == 0:
                        self.event(f"rejected invalid controller command (NaN/Inf or wrong size), "
                                   f"{self.st['rejected']} so far")

            ctl_open = self.proc is not None
            if heard:
                self.ctl_silent = 0
                self.watchdog_fired = False
            elif ctl_open:
                self.ctl_silent += 1
            if cmd is not None:
                d.ctrl[:] = cmd
                self.ctl_missed = 0
            elif ctl_open and not self.ctl_bad:
                self.ctl_missed += 1
                self.st["missed"] += 1

            want_safe = self.force_safe or not ctl_open or self.ctl_bad or self.ctl_missed > MAX_MISSED
            if want_safe:
                self.apply_safe()
            if want_safe != self.safe_active:
                if want_safe:
                    self.st["safe_engaged"] += 1
                    why = ("forced by operator" if self.force_safe else "no controller connected" if not ctl_open
                           else "controller sent an invalid command (NaN/Inf)" if self.ctl_bad
                           else "controller missed its deadline")
                    self.event(f"SAFE ACTION ENGAGED: {why}")
                else:
                    self.event("safe action released: controller back in control")
                self.safe_active = want_safe

            wd_ticks = int(WATCHDOG_MS * self.rate_hz / 1000 + 0.5)
            if ctl_open and not self.watchdog_fired and self.ctl_silent >= wd_ticks:
                self.watchdog_fired = True
                self.st["watchdog_kills"] += 1
                self.event(f"watchdog: controller pid {self.pid} silent for {WATCHDOG_MS} ms, sending SIGKILL")
                self.disconnect()

            cmd, dt = d.ctrl.copy(), m.opt.timestep
            for p in self.pushes:
                d.xfrc_applied[p[0], :3] += p[1:4]
                p[4] -= 1
            self.pushes = [p for p in self.pushes if p[4] > 0]
            if not self.paused:
                self.env.limit_motors(d, dt)
                d.xfrc_applied[self.env.wind_body, :3] += self.env.wind_force(d, dt)
                mujoco.mj_step(m, d)
                self.drive.tick(dt)
                self.env.after_step(d, dt, self.safe_active or self.drive.low > 0.0)
            d.xfrc_applied[:] = 0
            self.tick_n += 1
            self.publish()
            d.ctrl[:] = cmd

            # timing of this (Python) loop, kept only so the viewer has numbers to draw
            us = (time.perf_counter() - start) * 1e6
            st = self.st
            st["ticks"] += 1
            st["min"] = us if st["ticks"] == 1 else min(st["min"], us)
            st["max"] = max(st["max"], us)
            st["sum"] += us
            if us > 1e6 / self.rate_hz:
                st["overruns"] += 1
            if self.prev_start is not None:
                jitter = abs((start - self.prev_start) * 1e6 - 1e6 / self.rate_hz)
                st["hist"][sum(jitter >= e for e in HIST_EDGES)] += 1
                st["jitter_max"] = max(st["jitter_max"], jitter)
            self.prev_start = start

    def run(self) -> None:
        period = 1.0 / self.rate_hz
        due = time.perf_counter()
        while not self.stopped:
            now = time.perf_counter()
            if now < due:
                time.sleep(min(due - now, 0.002))
                continue
            self.tick(now)
            due += period
            if now - due > 0.25:                  # fell far behind (debugger, sleep): resync
                due = now

    # -------------------------------------------------------------- /dev/mujoco/<scene>/cmd and push/<body>
    def command(self, text: str) -> int:
        words = text.split()
        if not words:
            return 200
        verb, arg = words[0].lower(), (words[1] if len(words) > 1 else None)
        with self.lock:
            if verb == "reset":
                key = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_KEY, arg) if arg else -1
                if arg and key < 0:
                    return 400
                self.reset_key, self.reset_pending = key, True
            elif verb == "pause":
                self.paused = True
            elif verb == "resume":
                self.paused = False
            elif verb == "safe":
                self.force_safe = bool(arg and arg.lower() == "on")
            elif verb == "stats" and arg == "reset":
                self.stats_reset()
            elif verb == "reload":
                return play_reload(self)
            elif verb == "fault" and arg:
                a = arg.lower()
                if a in ("kill", "crash") and self.proc is None:
                    return 409
                if a == "kill":
                    self.event(f"fault injection: SIGKILL to controller pid {self.pid}")
                    self.disconnect()
                    return 204
                if a == "crash":
                    self.disconnect()               # the process dies of SIGSEGV; mjrt just sees the close
                elif a == "hang":
                    self.hung = True
                elif a == "nan":
                    self.nan_left = 250
                elif a == "escape":
                    self.fault_note = ("escape attempt (mock: no security policy on this host): "
                                       "open(secret)=Permission denied open(/etc/passwd)=Permission denied "
                                       "connect(net)=Permission denied")
                elif a != "clear":
                    return 400
            else:
                code = self.drive.command(self.proc, verb, words[1:5])
                if code == Drive.QUIET:
                    return 204
                if code == Drive.UNKNOWN:
                    code = self.env.command(verb, words[1:5], self.d)
                if code != 204:
                    return code
        self.event(" ".join(["command:", verb, *words[1:5]]))
        return 204

    def push(self, body_name: str, text: str) -> int:
        body = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, body_name)
        if body <= 0:
            return 404
        try:
            vals = [float(v) for v in text.split()]
        except ValueError:
            return 400
        if len(vals) < 3 or not all(math.isfinite(v) for v in vals):
            return 400
        f = np.array(vals[:3])
        ms = vals[3] if len(vals) > 3 else 100.0
        mag = float(np.linalg.norm(f))
        if mag > 2000.0:
            f *= 2000.0 / mag
        ms = min(max(ms, 1.0), 2000.0)
        ticks = max(1, int(ms * self.rate_hz / 1000 + 0.5))
        with self.lock:
            self.pushes = [p for p in self.pushes if p[0] != body]
            if len(self.pushes) >= 8:
                return 409
            self.pushes.append([body, *f, ticks])
        self.event(f"push {body_name}: ({f[0]:.0f}, {f[1]:.0f}, {f[2]:.0f}) N for {ms:.0f} ms")
        return 204

    # -------------------------------------------------------------- the files (mjrt/export.c)
    def state_json(self) -> bytes:
        with self.lock:
            s, st = self.snap, dict(self.st)
            hist = list(self.st["hist"])
            ctl = {"connected": int(self.proc is not None), "pid": self.pid, "restarts": self.restarts,
                   "missed": self.ctl_missed, "drives": int(getattr(self.proc, "drives", False))}
            env = self.env.state()
            safe, forced, paused, epoch = int(self.safe_active), int(self.force_safe), int(self.paused), self.epoch
        n = st["ticks"]
        doc = {
            "scene": self.name, "tick": s["tick"], "t": round(s["t"], 4), "epoch": epoch, "safe": safe,
            "forced": forced, "paused": paused, "ctl": ctl,
            "stats": {"rate_hz": round(self.rate_hz, 1), "ticks": n, "overruns": st["overruns"],
                      "missed": st["missed"], "rejected": st["rejected"], "safe_engaged": st["safe_engaged"],
                      "watchdog_kills": st["watchdog_kills"],
                      "step_us": [round(st["min"], 1), round(st["sum"] / n, 1) if n else 0.0, round(st["max"], 1)],
                      "jitter_us_max": round(st["jitter_max"], 1), "hist": hist},
            "xpos": r(s["xpos"].ravel(), 4), "xquat": r(s["xquat"].ravel(), 5), "qpos": r(s["qpos"], 4),
            "ctrl": r(s["ctrl"], 3), "sensor": r(s["sensor"], 3), "env": env,
            "events": [{"seq": q, "t": round(t, 3), "msg": msg} for q, t, _, msg in self.events.recent(8)],
        }
        return (json.dumps(doc, separators=(",", ":")) + "\n").encode()

    def text_file(self, which: str) -> bytes | None:
        with self.lock:
            s, st = self.snap, dict(self.st)
            hist = list(self.st["hist"])
        vec = {"qpos": s["qpos"], "qvel": s["qvel"], "ctrl": s["ctrl"], "sensordata": s["sensor"]}
        if which in vec:
            return (" ".join(f"{v:.6g}" for v in vec[which]) + "\n").encode()
        if which == "info":
            return (f"scene        {self.name}\n"
                    f"model        {self.model_name()} ({self.path.as_posix()})\n"
                    f"mujoco       {mujoco.mj_versionString()}\n"
                    f"dims         nq={self.m.nq} nv={self.m.nv} nu={self.m.nu} nbody={self.m.nbody} "
                    f"nsensordata={self.m.nsensordata}\n"
                    f"timestep     {self.m.opt.timestep:g} s\n"
                    f"rate         {self.rate_hz:.1f} Hz (MOCK: Python thread on the host)\n"
                    f"safe action  damp gain {self.safe_gain:g} after {MAX_MISSED} missed ticks; "
                    f"watchdog {WATCHDOG_MS} ms\n").encode()
        if which == "stats":
            n = st["ticks"]
            lines = [f"ticks            {n}  (sim time {s['t']:.3f} s)",
                     f"step time        min {st['min']:.1f}  avg {st['sum'] / n if n else 0:.1f}  max {st['max']:.1f} us",
                     f"overruns         {st['overruns']}  (tick work longer than the period)",
                     f"missed commands  {st['missed']}",
                     f"rejected (NaN)   {st['rejected']}",
                     f"safe engaged     {st['safe_engaged']} times",
                     f"watchdog kills   {st['watchdog_kills']}",
                     f"controller       {'connected' if self.proc else 'absent'} pid {self.pid}, restarts {self.restarts}",
                     f"tick jitter      |actual period - nominal period|, max {st['jitter_max']:.1f} us"]
            lines += [f"  {name:<10} {count}" for name, count in zip(HIST_NAMES, hist)]
            return ("\n".join(lines) + "\n").encode()
        if which == "events":
            items = self.events.recent(64)
            if not items:
                return b"(no events)\n"
            return "".join(f"#{q:<5} sim {t:8.3f} s  wall {w:8.3f} s  {msg}\n" for q, t, w, msg in items).encode()
        if which == "bodies":
            return "".join(f"{b:2d} {self.m.body(b).name:<14} {s['xpos'][b][0]:8.4f} {s['xpos'][b][1]:8.4f} "
                           f"{s['xpos'][b][2]:8.4f}\n" for b in range(1, self.m.nbody)).encode()
        if which == "env":
            with self.lock:
                return self.env.text().encode()
        if which == "ctl":
            return (f"controller {'connected' if self.proc else 'absent'}, pid {self.pid}, "
                    f"restarts {self.restarts}\n").encode()
        return None


SCENES: dict[str, Scene] = {}
WEB_ROOT: Path | None = None
PLAY_DIR = ROOT / "build" / "mock-play"
PLAY_FILES = {"model.xml", "controller.lua"}


def play_scene() -> Scene:
    sc = Scene("playground", PLAY_DIR / "model.xml", "", 1.0, None)
    sc.event("MOCK: this host does not run the Lua code (on QNX, ctl_lua does); the safe action stays on")
    threading.Thread(target=sc.run, name="physics-playground", daemon=True).start()
    return sc


def play_reload(sc: Scene) -> int:
    """mjrt_reload() in mjrt/main.c: check model.next.xml, make it model.xml, restart."""
    nxt = PLAY_DIR / "model.next.xml"
    if sc.name != "playground" or not nxt.exists():
        sc.event("model error: no new model to load")
        return 400
    text = nxt.read_text(errors="replace")
    if re.search(r"file[a-z]*\s*=", text) or "<include" in text:
        sc.event("model error: playground models must be self-contained (no file= attributes, no <include>)")
        return 400
    try:
        m = mujoco.MjModel.from_xml_path(str(nxt))
    except ValueError as e:
        sc.event("model error: " + " ".join(str(e).split()))
        return 400
    if m.nq > 64 or m.nv > 64 or m.nu > 32 or m.nsensordata > 64:
        sc.event(f"model error: too large for the controller protocol: nq {m.nq} nv {m.nv} nu {m.nu} "
                 f"nsensordata {m.nsensordata} (limits 64 64 32 64)")
        return 400
    if not 0.001 - 1e-12 <= m.opt.timestep <= 0.02 + 1e-12:
        sc.event(f"model error: timestep {m.opt.timestep:g} s is outside the playground's 1 .. 20 ms "
                 f"(1000 .. 50 Hz)")
        return 400
    os.replace(nxt, PLAY_DIR / "model.xml")
    name = bytes(m.names).split(b"\0")[0].decode()
    sc.event(f"model ok: {name} (nq {m.nq}, nv {m.nv}, nu {m.nu}); mjrt restarts to run it")

    def restart():
        time.sleep(0.1)
        sc.event("restarting with the new model")
        sc.stopped = True
        SCENES.pop("playground", None)
        time.sleep(SLM_RESPAWN_S)                 # SLM starts it again
        SCENES["playground"] = play_scene()
    threading.Thread(target=restart, daemon=True).start()
    return 204


class Handler(BaseHTTPRequestHandler):
    server_version = "mjrt-mock/1"
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):            # quiet
        pass

    def reply(self, code: int, body: bytes = b"", ctype: str = "text/plain; charset=utf-8") -> None:
        self.send_response(code)
        if code != 204:
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        if body and code != 204:
            self.wfile.write(body)

    def scene_and_rest(self, path: str):
        parts = path.split("/", 4)                # '', 'api', 's', scene, rest
        if len(parts) < 5 or parts[3] not in SCENES:
            return None, None
        return SCENES[parts[3]], parts[4]

    def do_GET(self) -> None:
        url = urlparse(self.path)
        path = url.path
        if path == "/api/system":
            doc = {"sysname": platform.system(), "release": platform.release(), "version": "",
                   "machine": platform.machine(), "nodename": "host", "mock": True}
            return self.reply(200, json.dumps(doc).encode(), "application/json")
        if path.startswith("/api/play/"):
            return self.play("GET")
        if path == "/api/scenes":
            return self.reply(200, json.dumps(list(SCENES)).encode(), "application/json")
        if path.startswith("/api/s/"):
            sc, rest = self.scene_and_rest(path)
            if sc is None:
                return self.reply(404, b"no such scene\n")
            if rest == "stream":
                hz = int(parse_qs(url.query).get("hz", ["30"])[0])
                return self.stream(sc, min(max(hz, 1), 120))
            if rest == "model.json":
                return self.reply(200, sc.model_json, "application/json")
            if rest == "state":
                return self.reply(200, sc.state_json(), "application/json")
            body = sc.text_file(rest)
            return self.reply(200, body) if body is not None else self.reply(404, b"no such file\n")
        return self.static(path)

    def play(self, method: str) -> None:
        name = urlparse(self.path).path[len("/api/play/"):]
        if name not in PLAY_FILES:
            return self.reply(404, b"the Playground has model.xml and controller.lua\n")
        if method == "GET":
            return self.reply(200, (PLAY_DIR / name).read_bytes())
        if self.client_address[0] != "127.0.0.1":
            return self.reply(403, b"the Playground takes code only from 127.0.0.1\n")
        n = int(self.headers.get("Content-Length") or 0)
        if n > 32 * 1024:
            return self.reply(413, b"a Playground file may be at most 32 KB\n")
        target = PLAY_DIR / ("model.next.xml" if name == "model.xml" else name)
        tmp = PLAY_DIR / f".{name}.tmp"
        tmp.write_bytes(self.rfile.read(n))
        os.replace(tmp, target)
        self.reply(204)

    def do_PUT(self) -> None:
        if urlparse(self.path).path.startswith("/api/play/"):
            return self.play("PUT")
        self.reply(405, b"PUT is for /api/play/ only\n")

    def do_POST(self) -> None:
        n = int(self.headers.get("Content-Length") or 0)
        body = self.rfile.read(n).decode(errors="replace") if n else ""
        sc, rest = self.scene_and_rest(urlparse(self.path).path)
        if sc is None:
            return self.reply(404, b"no such scene\n")
        if rest == "cmd":
            code = sc.command(body)
        elif rest and rest.startswith("push/"):
            code = sc.push(rest[5:], body)
        else:
            code = 404
        self.reply(code, b"" if code == 204 else b"error\n")

    def stream(self, sc: Scene, hz: int) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        period, due = 1.0 / hz, time.perf_counter()
        try:
            self.wfile.write(b"retry: 1000\n\n")
            while True:
                self.wfile.write(b"data: " + sc.state_json().rstrip(b"\n") + b"\n\n")
                self.wfile.flush()
                due += period
                time.sleep(max(0.0, due - time.perf_counter()))
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            return

    def static(self, path: str) -> None:
        if WEB_ROOT is None or ".." in path:
            return self.reply(404, b"not found\n")
        f = WEB_ROOT / ("index.html" if path == "/" else path.lstrip("/"))
        if not f.is_file():
            return self.reply(404, b"not found\n")
        ctype = mimetypes.guess_type(f.name)[0] or "application/octet-stream"
        if ctype.startswith("text/") or ctype.endswith("javascript"):
            ctype += "; charset=utf-8"
        self.reply(200, f.read_bytes(), ctype)


def main() -> None:
    global WEB_ROOT
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--web", type=Path, default=ROOT / "web" / "dist")
    ap.add_argument("--policy", type=Path, default=ROOT / "models" / "cartpole_policy.json")
    args = ap.parse_args()
    WEB_ROOT = args.web if args.web.is_dir() else None

    params = np.array(json.loads(args.policy.read_text())["params"])
    # the controller has its own copy of the model, so it does not know about a load
    quadruped = ROOT / "models" / "quadruped.xml"
    SCENES["quadruped"] = Scene("quadruped", quadruped, "lie", 4.0,
                                lambda: QuadrupedProc(mujoco.MjModel.from_xml_path(str(quadruped))),
                                payload="torso", min_z=0.27)
    SCENES["cartpole"] = Scene("cartpole", ROOT / "models" / "cartpole.xml", "down", 5.0,
                               lambda: PolicyProc(params))
    for sc in SCENES.values():
        threading.Thread(target=sc.run, name=f"physics-{sc.name}", daemon=True).start()
    PLAY_DIR.mkdir(parents=True, exist_ok=True)
    for name, src in (("model.xml", "pendulum.xml"), ("controller.lua", "pendulum.lua")):
        if not (PLAY_DIR / name).exists():
            shutil.copy(ROOT / "models" / "play" / src, PLAY_DIR / name)
    SCENES["playground"] = play_scene()

    srv = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    srv.daemon_threads = True
    print(f"mock mjrt + mjweb on http://127.0.0.1:{args.port}  (MOCK: not QNX; web root {WEB_ROOT})", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
