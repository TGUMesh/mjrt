"""Train the cart-pole swing-up policy with the cross-entropy method (CEM).

No GPU and no deep-learning framework: a small tanh network is evolved with
batched MuJoCo rollouts on the CPU. The result is exported twice from the same
numbers:

  controllers/policy_weights.h   compiled into the QNX policy process
  models/cartpole_policy.json    used by host tools (mock server, tests)

Usage:  python host/train_policy.py [--iters 100] [--seed 0]
"""
from __future__ import annotations

import argparse
import json
import pathlib
import time

import mujoco
import numpy as np

import mjrt_ref.cartpole as cp

ROOT = pathlib.Path(__file__).resolve().parents[1]
MODEL = ROOT / "models" / "cartpole.xml"
HEADER = ROOT / "controllers" / "policy_weights.h"
JSON_OUT = ROOT / "models" / "cartpole_policy.json"

EPISODE_SECONDS = 8.0


def initial_states(rng: np.random.Generator, n: int, upright_fraction: float = 0.0,
                   random_fraction: float = 0.0) -> np.ndarray:
    """(x, theta, xdot, thetadot). Hanging-down starts, plus optional shares of
    near-upright starts (so balancing is discovered early, a curriculum) and of
    arbitrary moving states (so the policy can recover from wherever a push leaves it)."""
    s = np.zeros((n, 4))
    s[:, 0] = rng.uniform(-0.5, 0.5, n)
    s[:, 1] = np.pi + rng.uniform(-0.3, 0.3, n)
    s[:, 2] = rng.uniform(-0.2, 0.2, n)
    s[:, 3] = rng.uniform(-0.3, 0.3, n)
    k = int(round(upright_fraction * n))
    if k:
        s[:k, 1] = rng.uniform(-0.4, 0.4, k)
        s[:k, 3] = rng.uniform(-1.0, 1.0, k)
    r = int(round(random_fraction * n))
    if r:
        s[k:k + r, 0] = rng.uniform(-1.2, 1.2, r)
        s[k:k + r, 1] = rng.uniform(-np.pi, np.pi, r)
        s[k:k + r, 2] = rng.uniform(-1.5, 1.5, r)
        s[k:k + r, 3] = rng.uniform(-4.0, 4.0, r)
    return s


def random_pushes(rng: np.random.Generator, episodes: int, steps: int, dt: float,
                  per_episode: int = 2, window: tuple[float, float] = (2.5, 8.0)) -> np.ndarray:
    """Horizontal shoves like the ones a viewer gives from the browser: 0.1 s on
    the pole (0.5-2 N) or on the cart (3-10 N). Returns forces (episodes, steps, 2)
    for (cart, pole), shared by every candidate so they face the same disturbances."""
    f = np.zeros((episodes, steps, 2))
    hold = max(1, int(round(0.1 / dt)))
    for e in range(episodes):
        for _ in range(per_episode):
            s = int(rng.uniform(*window) / dt)
            if s + hold > steps:
                continue
            on_pole = rng.random() < 0.6
            mag = rng.uniform(0.5, 3.0) if on_pole else rng.uniform(3.0, 12.0)
            f[e, s:s + hold, 1 if on_pole else 0] = mag * rng.choice((-1.0, 1.0))
    return f


def rollout(m, params: np.ndarray, starts: np.ndarray, seconds: float, record: bool = False,
            pushes: np.ndarray | None = None):
    """Run every (candidate, start) pair in lock-step. params: (N, P). Returns (N,) mean reward.
    pushes: optional (len(starts), control steps, 2) horizontal forces on (cart, pole)."""
    n, e = len(params), len(starts)
    datas = [mujoco.MjData(m) for _ in range(n * e)]
    cart, pole = m.body("cart").id, m.body("pole").id
    for i, d in enumerate(datas):
        x, th, xd, thd = starts[i % e]
        d.qpos[:] = (x, th)
        d.qvel[:] = (xd, thd)
    w1 = params[:, : cp.HIDDEN * cp.OBS].reshape(n, cp.HIDDEN, cp.OBS)
    o = cp.HIDDEN * cp.OBS
    b1 = params[:, o : o + cp.HIDDEN]; o += cp.HIDDEN
    w2 = params[:, o : o + cp.HIDDEN]; o += cp.HIDDEN
    b2 = params[:, o]
    steps = int(round(seconds / (m.opt.timestep * cp.DECIMATION)))
    total = np.zeros(n * e)
    trace = []
    for k in range(steps):
        qp = np.array([d.qpos for d in datas]); qv = np.array([d.qvel for d in datas])
        obs = np.stack([qp[:, 0], np.cos(qp[:, 1]), np.sin(qp[:, 1]), qv[:, 0], qv[:, 1]], 1) * cp.OBS_SCALE
        obs = obs.reshape(n, e, cp.OBS)
        h = np.tanh(np.einsum("nhk,nek->neh", w1, obs) + b1[:, None, :])
        u = np.tanh(np.einsum("nh,neh->ne", w2, h) + b2[:, None]).reshape(-1)
        for i, (d, a) in enumerate(zip(datas, u)):
            d.ctrl[0] = a
            if pushes is not None:
                d.xfrc_applied[cart, 0], d.xfrc_applied[pole, 0] = pushes[i % e, k]
            mujoco.mj_step(m, d, nstep=cp.DECIMATION)
        qp = np.array([d.qpos for d in datas]); qv = np.array([d.qvel for d in datas])
        total += cp.reward_batch(qp[:, 0], qp[:, 1], qv[:, 1], u)
        if record:
            trace.append(qp.copy())
    score = (total / steps).reshape(n, e).mean(1)
    return (score, np.array(trace)) if record else score


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def evaluate(m, best: np.ndarray, rng: np.random.Generator, n: int = 20, seconds: float = 10.0) -> dict:
    starts = initial_states(rng, n)
    _, trace = rollout(m, best[None, :], starts, seconds, record=True)
    theta = wrap(trace[:, :, 1])                  # (steps, n)
    dt = m.opt.timestep * cp.DECIMATION
    last = int(2.0 / dt)
    held = np.all(np.abs(theta[-last:]) < 0.2, axis=0)
    first_up = [float(np.argmax(np.abs(theta[:, k]) < 0.2) * dt) if np.any(np.abs(theta[:, k]) < 0.2) else None for k in range(n)]
    ups = [t for t in first_up if t is not None]

    # Push recovery: balanced, then one shove at t = 1 s; held again for the last 2 s of 8 s?
    def push_trials(pole_n, cart_n):
        calm = np.zeros((n, 4))
        steps = int(round(8.0 / dt))
        shoves = np.zeros((n, steps, 2))
        hold = int(round(0.1 / dt))
        for k in range(n):
            on_pole = k % 2 == 0
            mag = rng.uniform(*pole_n) if on_pole else rng.uniform(*cart_n)
            shoves[k, int(1.0 / dt):int(1.0 / dt) + hold, 1 if on_pole else 0] = mag * rng.choice((-1.0, 1.0))
        _, ptrace = rollout(m, best[None, :], calm, 8.0, record=True, pushes=shoves)
        return int(np.all(np.abs(wrap(ptrace[-last:, :, 1])) < 0.2, axis=0).sum())

    return {"episodes": n, "upright_and_held": int(held.sum()), "mean_seconds_to_upright": round(float(np.mean(ups)), 2) if ups else None,
            "max_abs_cart_x": round(float(np.abs(trace[:, :, 0]).max()), 2),
            "push_trials": n,
            "push_recovered": push_trials((0.5, 2.0), (3.0, 10.0)),        # pole 0.5-2 N or cart 3-10 N, 0.1 s
            "hard_push_recovered": push_trials((2.0, 3.5), (10.0, 15.0))}  # pole 2-3.5 N or cart 10-15 N


def export(params: np.ndarray, stats: dict, m) -> None:
    w1, b1, w2, b2 = cp.unpack(params)
    rng = np.random.default_rng(123)
    tests = []
    for _ in range(4):
        qpos = np.array([rng.uniform(-1, 1), rng.uniform(-np.pi, np.pi)])
        qvel = np.array([rng.uniform(-2, 2), rng.uniform(-8, 8)])
        obs = cp.observe(qpos, qvel)
        tests.append((obs, cp.act(params, obs)))
    f = lambda v: "%.17g" % v
    rows = lambda a: ",\n".join("    {" + ", ".join(f(v) for v in r) + "}" for r in a)
    lines = [
        "/* Generated by host/train_policy.py -- do not edit by hand.",
        f" * Cart-pole swing-up policy, trained with the cross-entropy method on models/cartpole.xml.",
        f" * Evaluation on {stats['episodes']} random starts: {stats['upright_and_held']} swung up and held;",
        f" * mean time to upright {stats['mean_seconds_to_upright']} s.",
        " * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0. */",
        "#ifndef MJRT_POLICY_WEIGHTS_H",
        "#define MJRT_POLICY_WEIGHTS_H",
        "",
        f"#define POLICY_OBS {cp.OBS}",
        f"#define POLICY_HIDDEN {cp.HIDDEN}",
        f"#define POLICY_DECIMATION {cp.DECIMATION}",
        f"#define POLICY_NTESTS {len(tests)}",
        "",
        "static const double policy_obs_scale[POLICY_OBS] = {" + ", ".join(f(v) for v in cp.OBS_SCALE) + "};",
        "static const double policy_w1[POLICY_HIDDEN][POLICY_OBS] = {\n" + rows(w1) + "\n};",
        "static const double policy_b1[POLICY_HIDDEN] = {" + ", ".join(f(v) for v in b1) + "};",
        "static const double policy_w2[POLICY_HIDDEN] = {" + ", ".join(f(v) for v in w2) + "};",
        f"static const double policy_b2 = {f(b2)};",
        "",
        "/* Self-test vectors: scaled observation -> expected action (checked at start-up). */",
        "static const double policy_test_obs[POLICY_NTESTS][POLICY_OBS] = {\n" + rows([t[0] for t in tests]) + "\n};",
        "static const double policy_test_act[POLICY_NTESTS] = {" + ", ".join(f(t[1]) for t in tests) + "};",
        "",
        "#endif",
        "",
    ]
    HEADER.write_text("\n".join(lines), newline="\n")
    JSON_OUT.write_text(json.dumps({"obs": cp.OBS, "hidden": cp.HIDDEN, "decimation": cp.DECIMATION,
                                    "obs_scale": cp.OBS_SCALE.tolist(), "params": params.tolist(),
                                    "evaluation": stats}, indent=1), newline="\n")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--iters", type=int, default=200)
    ap.add_argument("--pop", type=int, default=128)
    ap.add_argument("--elite", type=int, default=16)
    ap.add_argument("--episodes", type=int, default=4)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--init", type=pathlib.Path, help="warm start from an exported policy JSON")
    ap.add_argument("--sigma0", type=float, default=0.5)
    ap.add_argument("--robust", action="store_true",
                    help="train against random pushes and arbitrary moving start states")
    args = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(str(MODEL))
    rng = np.random.default_rng(args.seed)
    mu = np.array(json.loads(args.init.read_text())["params"]) if args.init else np.zeros(cp.N_PARAMS)
    sigma = np.full(cp.N_PARAMS, args.sigma0)
    best, best_score = mu.copy(), -np.inf
    seconds = 10.0 if args.robust else EPISODE_SECONDS
    dt = m.opt.timestep * cp.DECIMATION
    steps = int(round(seconds / dt))
    t0 = time.time()
    for it in range(args.iters):
        eps = rng.standard_normal((args.pop, cp.N_PARAMS))
        cand = np.vstack([mu[None, :], best[None, :], mu + sigma * eps])
        if args.robust:
            starts = initial_states(rng, args.episodes, 0.25, 0.25)
            pushes = random_pushes(rng, args.episodes, steps, dt)
        else:
            # Curriculum: half the starts near upright early on, fading to a quarter.
            frac = 0.5 - 0.25 * min(1.0, it / (0.6 * args.iters))
            starts, pushes = initial_states(rng, args.episodes, frac), None
        scores = rollout(m, cand, starts, seconds, pushes=pushes)
        order = np.argsort(scores)[::-1]
        elite = cand[order[: args.elite]]
        if scores[order[0]] > best_score:
            best, best_score = cand[order[0]].copy(), float(scores[order[0]])
        extra = (0.03 if args.init else 0.08) * max(0.0, 1.0 - it / (0.8 * args.iters))
        mu = elite.mean(0)
        sigma = np.maximum(elite.std(0) + extra, 0.01)
        if it % 5 == 0 or it == args.iters - 1:
            print(f"iter {it:3d}  best {scores[order[0]]:.3f}  elite-mean {scores[order[: args.elite]].mean():.3f}  "
                  f"sigma {sigma.mean():.3f}  ({time.time() - t0:.0f}s)", flush=True)

    # Pick between the running best and the final mean on the same fresh, pushed starts
    # (a lucky running best should not win on one easy batch).
    fresh = np.random.default_rng(args.seed + 7)
    starts = initial_states(fresh, 12, 0.25, 0.25 if args.robust else 0.0)
    pushes = random_pushes(fresh, 12, steps, dt) if args.robust else None
    final = rollout(m, np.vstack([best, mu]), starts, seconds, pushes=pushes)
    print(f"final pick: running best {final[0]:.3f}, mean {final[1]:.3f}", flush=True)
    chosen = best if final[0] >= final[1] else mu
    stats = evaluate(m, chosen, np.random.default_rng(args.seed + 1000))
    print("evaluation:", stats, flush=True)
    export(chosen, stats, m)
    print(f"wrote {HEADER.relative_to(ROOT)} and {JSON_OUT.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
