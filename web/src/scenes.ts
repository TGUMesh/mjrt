// What the viewer knows about each scene beyond its model.json.
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
import type { Model, State } from './api';

export interface Signal {
  title: string;              // chart title, names the single series
  unit: string;
  min: number;
  max: number;
  ticks: number[];
  wraps?: boolean;            // angle: do not draw a line across the +-180 seam
  value: (s: State, m: Model) => number;
  format: (v: number) => string;
}

export interface SceneMeta {
  title: string;
  controller: string;
  description: string;
  safeAction: string;         // what mjrt does on its own when the controller fails
  safeShort: string;
  safeVerb: string;           // completes "On the next tick mjrt ..."
  signal: Signal;
  /** Push strength in N per kg of the pushed subtree, for 100 ms: a click, and a full drag.
   *  Kept inside what the scene's controller is shown to survive (see docs/TEST_RESULTS.md). */
  push: { nudge: number; max: number };
  camera: { position: [number, number, number]; target: [number, number, number]; follow?: string };
  /** The body that shows motor i's heat in the 3D view (stress test). */
  motorBody?: (i: number) => number;
}

const bodyZ = (name: string) => (s: State, m: Model) => {
  const b = m.bodies.find((x) => x.name === name)?.id ?? 1;
  return s.xpos[3 * b + 2];
};

const wrapDeg = (rad: number) => {
  const d = (rad * 180) / Math.PI;
  return ((((d + 180) % 360) + 360) % 360) - 180;
};

export const SCENES: Record<string, SceneMeta> = {
  quadruped: {
    title: 'Quadruped',
    controller: 'ctl_quadruped',
    description:
      'Stands, walks, turns and jumps on command. The controller links MuJoCo and works out every tick, from the robot’s own dynamics, how hard each foot has to push.',
    safeAction: 'joint damping: the robot sinks down gently',
    safeShort: 'damping',
    safeVerb: 'damps every joint, so the robot sinks down gently',
    push: { nudge: 4, max: 7 },     // standing, it survives 8 N/kg in every direction
    signal: {
      title: 'Torso height',
      unit: 'cm',
      min: 0,
      max: 80,                      // on top of the ramp it stands at 56 cm, and it can jump there
      ticks: [0, 20, 40, 60, 80],
      value: (s, m) => bodyZ('torso')(s, m) * 100,
      format: (v) => `${v.toFixed(1)} cm`,
    },
    camera: { position: [0.86, -1.18, 0.52], target: [0, 0, 0.19], follow: 'torso' },
    motorBody: (i) => i + 2,        // world, torso, then hip, thigh, calf of each leg, as the motors
  },
  cartpole: {
    title: 'Cart-pole',
    controller: 'ctl_policy',
    description:
      'A neural network policy (24 tanh units) trained on a laptop with MuJoCo and compiled into a QNX process. It swings the pole up and balances it, deciding 50 times a second.',
    safeAction: 'cart brake: the pole falls freely',
    safeShort: 'cart brake',
    safeVerb: 'brakes the cart, so the pole falls freely',
    push: { nudge: 7, max: 16 },    // knocking the pole over is fine: the policy swings it back up
    signal: {
      title: 'Pole angle from upright',
      unit: '°',
      min: -180,
      max: 180,
      ticks: [-180, -90, 0, 90, 180],
      wraps: true,
      value: (s) => wrapDeg(s.qpos[1]),
      format: (v) => `${v >= 0 ? '+' : '−'}${Math.abs(v).toFixed(1)}°`,
    },
    camera: { position: [0, -3.8, 0.42], target: [0, 0, 0.02] },
  },
  playground: {
    title: 'Playground',
    controller: 'ctl_lua',
    description:
      'Your model and your Lua code, running on QNX: ctl_lua runs control() every physics tick in a sandbox (no files, no network, capped memory and time). If the code fails, mjrt takes over.',
    safeAction: 'joint damping: the joints slow down and stop',
    safeShort: 'damping',
    safeVerb: 'damps every joint, so the model slows down and stops',
    push: { nudge: 4, max: 10 },
    signal: {
      title: 'First joint, qpos[1]',
      unit: 'rad',
      min: -3.5,
      max: 3.5,
      ticks: [-3, -1.5, 0, 1.5, 3],
      value: (s) => s.qpos[0] ?? 0,
      format: (v) => `${v.toFixed(3)} rad`,
    },
    camera: { position: [0.25, -3.9, 1.0], target: [0.15, 0, 0.4] },
  },
};

/** Bodies that mjrt's "terrain" command puts in front of the robot (mjrt/env.c). */
export const TERRAIN = 'terrain_';

/** The Playground's model can be anything: for a robot that moves freely, the camera goes
 *  along with it, and the chart shows how far it leans. */
export function playMeta(model: Model): SceneMeta {
  const meta = SCENES.playground;
  if (model.nq === model.nv || model.bodies.length < 2) return meta;    // equal: no free or ball joints
  return {
    ...meta,
    signal: {
      title: 'Lean of the body, forward +',
      unit: '°',
      min: -45,
      max: 45,
      ticks: [-45, -30, -15, 0, 15, 30, 45],
      value: (s) => {
        const [w, x, y, z] = s.xquat.slice(4, 8);
        return (Math.atan2(2 * (w * y - z * x), 1 - 2 * (x * x + y * y)) * 180) / Math.PI;
      },
      format: (v) => `${v >= 0 ? '+' : '−'}${Math.abs(v).toFixed(1)}°`,
    },
    camera: { position: [0.75, -1.35, 0.62], target: [0, 0, 0.14], follow: model.bodies[1].name },
  };
}

export function metaFor(name: string): SceneMeta {
  return (
    SCENES[name] ?? {
      title: name,
      controller: 'controller',
      description: 'A controller process connected to /dev/mujoco/' + name + '/ctl.',
      safeAction: 'the scene’s safe action',
      safeShort: 'safe action',
      safeVerb: 'applies the scene’s safe action',
      push: { nudge: 7, max: 16 },
      signal: {
        title: 'qpos[0]',
        unit: '',
        min: -2,
        max: 2,
        ticks: [-2, -1, 0, 1, 2],
        value: (s) => s.qpos[0] ?? 0,
        format: (v) => v.toFixed(3),
      },
      camera: { position: [2, -2.5, 1.2], target: [0, 0, 0.3] },
    }
  );
}
