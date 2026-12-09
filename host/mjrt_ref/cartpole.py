"""Neural swing-up policy for models/cartpole.xml (reference version).

Mirrors controllers/ctl_policy.c exactly: same observation, same scaling,
same network (obs -> tanh hidden layer -> tanh output), same decimation.
"""
from __future__ import annotations

import numpy as np

OBS = 5
HIDDEN = 24
DECIMATION = 10          # policy runs every 10th physics tick (50 Hz at dt = 2 ms)
OBS_SCALE = np.array([0.5, 1.0, 1.0, 0.25, 0.1])
N_PARAMS = HIDDEN * OBS + HIDDEN + HIDDEN + 1
BRAKE_GAIN = 0.5         # safe action used by mjrt: ctrl = -gain * cart velocity (force = -5 xdot)


def observe(qpos: np.ndarray, qvel: np.ndarray) -> np.ndarray:
    """[cart x, cos(theta), sin(theta), cart xdot, theta dot], scaled. theta = 0 is upright."""
    x, th = qpos[0], qpos[1]
    return np.array([x, np.cos(th), np.sin(th), qvel[0], qvel[1]]) * OBS_SCALE


def unpack(params: np.ndarray):
    i = 0
    w1 = params[i:i + HIDDEN * OBS].reshape(HIDDEN, OBS); i += HIDDEN * OBS
    b1 = params[i:i + HIDDEN]; i += HIDDEN
    w2 = params[i:i + HIDDEN]; i += HIDDEN
    b2 = params[i]
    return w1, b1, w2, b2


def act(params: np.ndarray, obs: np.ndarray) -> float:
    w1, b1, w2, b2 = unpack(params)
    h = np.tanh(w1 @ obs + b1)
    return float(np.tanh(w2 @ h + b2))


def brake_action(qvel: np.ndarray) -> float:
    return float(np.clip(-BRAKE_GAIN * qvel[0], -1.0, 1.0))


def reward_batch(x, theta, theta_dot, u):
    """Per-control-step reward in [0, 1], vectorised over episodes.

    A broad term pulls the pole up from hanging; a sharp term only pays when
    the pole is near vertical AND nearly still, so spinning through the top
    is worth far less than balancing there.
    """
    c = np.cos(theta)
    upright = 0.5 * (c + 1.0)
    balance = np.exp(-(1.0 - c) / 0.03) * (0.5 + 0.5 / (1.0 + 0.1 * theta_dot ** 2))
    centred = 0.6 + 0.4 * np.exp(-x ** 2)
    frugal = 1.0 - 0.1 * u * u
    return centred * frugal * (0.3 * upright + 0.7 * balance)


def reward(qpos: np.ndarray, qvel: np.ndarray, u: float) -> float:
    return float(reward_batch(qpos[0], qpos[1], qvel[1], u))
