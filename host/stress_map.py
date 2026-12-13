#!/usr/bin/env python3
"""Where the quadruped gives way: weight, heat, wind and ice (Python reference).

    python host/stress_map.py

Uses the reference stance controller and host/mjrt_ref/env.py, the same physics as
mjrt/env.c. The controller is never told about the load. "Down" means the torso has been
below 0.27 m (it stands at 0.31 m) or tilted more than about 25 degrees for 0.3 s: at
0.27 m the hind legs have given way and the robot sits down.
tests/test_stress.py checks mjrt on QNX against these numbers.
Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
"""
import math
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor

import mujoco

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "host"))
from mjrt_ref.env import STORM, Env  # noqa: E402
from mjrt_ref.quadruped import QuadrupedController  # noqa: E402

XML = str(ROOT / "models" / "quadruped.xml")
MIN_Z, SETTLE = 0.27, 1.0


def run(seconds, load=0.0, ramp=0.0, ambient=25.0, floor="dry", wind=(0.0, 0.0, 0.0), stop=True):
    """Returns (s until down or None, load when down or at the end, hottest motor, metres moved)."""
    m = mujoco.MjModel.from_xml_path(XML)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    mujoco.mj_forward(m, d)
    ctl = QuadrupedController(mujoco.MjModel.from_xml_path(XML))     # its own model: no load
    env = Env(m, "torso", MIN_Z)
    dt, down_at = m.opt.timestep, None
    for i in range(int(round((SETTLE + seconds) / dt))):
        if i == int(round(SETTLE / dt)):
            env.set_load(load)
            env.ramp, env.ambient = ramp, ambient
            env.wind, env.wind_deg, env.gust = wind
            env.set_floor(floor)
        d.ctrl[:] = ctl(d.time, d.qpos, d.qvel)
        env.limit_motors(d, dt)
        d.xfrc_applied[env.wind_body, :3] = env.wind_force(d, dt)
        mujoco.mj_step(m, d)
        env.after_step(d, dt)
        if env.down and down_at is None:
            down_at = d.time - SETTLE
            if stop:
                break
    return down_at, env.load, float(env.temp.max()), math.hypot(d.qpos[0], d.qpos[1])


def call(kw):
    return run(**kw)


def main() -> None:
    ramps = [("dry floor", {}), ("wet floor", {"floor": "wet"}), ("ice", {"floor": "ice"}),
             ("wind 15 m/s from the side, gusts", {"wind": (15.0, 90.0, 0.5)}),
             ("storm (the same wind, wet floor)", {"wind": STORM, "floor": "wet"}),
             ("storm on ice", {"wind": STORM, "floor": "ice"})]
    loads, temps, hold = [10, 12, 14, 15, 16, 17, 18, 20, 25], [25, 45, 60], 180
    speeds, winds = [10, 15, 20, 25, 30], [("from behind", 0.0), ("from the side", 90.0)]
    jobs = [dict(seconds=100, ramp=0.5, **kw) for _, kw in ramps]
    jobs += [dict(seconds=hold, load=kg, ambient=t) for kg in loads for t in temps]
    jobs += [dict(seconds=20, floor=f, wind=(v, a, 0.5)) for f in ("dry", "ice") for _, a in winds for v in speeds]
    with ProcessPoolExecutor() as pool:
        out = iter(list(pool.map(call, jobs)))

    print("Load added at 0.5 kg/s until the robot goes down\n\n| condition | down at |\n|---|---|")
    for name, _ in ramps:
        t, kg, _, _ = next(out)
        print(f"| {name} | {f'{kg:.1f} kg' if t is not None else f'still up with {kg:.1f} kg'} |")
    print(f"\nA fixed load, held for {hold} s: when it goes down (hottest motor at the end)\n")
    print("| load | " + " | ".join(f"{t} °C" for t in temps) + " |\n" + "|---" * (len(temps) + 1) + "|")
    for kg in loads:
        cells = []
        for _ in temps:
            t, _, hot, _ = next(out)
            cells.append(f"holds ({hot:.0f} °C)" if t is None else f"down after {t:.0f} s")
        print(f"| {kg} kg | " + " | ".join(cells) + " |")
    print("\nGusting wind for 20 s, no load: up or down (distance moved)\n")
    print("| floor, wind | " + " | ".join(f"{v} m/s" for v in speeds) + " |\n" + "|---" * (len(speeds) + 1) + "|")
    for f in ("dry", "ice"):
        for name, _ in winds:
            cells = []
            for _ in speeds:
                t, _, _, moved = next(out)
                cells.append(f"up ({moved:.1f} m)" if t is None else f"down after {t:.0f} s")
            print(f"| {f}, {name} | " + " | ".join(cells) + " |")


if __name__ == "__main__":
    main()
