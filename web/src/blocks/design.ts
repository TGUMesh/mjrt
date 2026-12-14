// Blocks: a robot and an obstacle course as plain data, and how they become files.
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
//
// The canvas (canvas.ts) edits a Design; toXml() and lua.ts turn it into the Playground's two
// files. Everything the robot is made of lives in one frame: the middle of its body, x forward,
// y to the left, z up, in metres. There is no browser code here, so Node can run it too
// (web/tools/blocks.ts makes models/blocks/ with it, and tests/test_blocks.py checks those).

export type V3 = [number, number, number];
export type Quat = [number, number, number, number];         // w x y z, as MuJoCo has it
export type Axis = 'x' | 'y' | 'z';
export type PartKind = 'box' | 'cylinder' | 'ball' | 'wheel' | 'caster' | 'leg' | 'hinge';
export type ItemKind = 'ramp' | 'platform' | 'step' | 'bump' | 'tiles' | 'wall' | 'pole' | 'crate' | 'football' | 'finish';
export type BodySize = 's' | 'm' | 'l';

/** Something on the robot. With mirror, there is a second one on the other side (y -> -y). */
export interface Part {
  id: number;
  kind: PartKind;
  on: number;                  // the part it sits on; 0 is the body
  at: V3;                      // its middle
  mirror: boolean;
  size: number[];              // box: x y z; cylinder: diameter, length; ball: diameter; wheel: radius
  color: string;
  axis: Axis;                  // cylinder: along; hinge: turns about
  face: V3;                    // hinge: the side that moves
  motion: 'hold' | 'swing';    // hinge
  angle: number;               // hinge, degrees: the angle it holds, or how far it swings each way
  period: number;              // hinge, seconds: there and back
}

/** Something on the floor. */
export interface Item {
  id: number;
  kind: ItemKind;
  x: number;
  y: number;
  yaw: number;                 // degrees
  size: number[];              // see ITEMS
}

export interface Design {
  v: 1;
  body: { size: BodySize; color: string };
  parts: Part[];               // what a part sits on comes before it
  course: Item[];
}

/** A shape as MuJoCo and the canvas draw it. size: half extents; radius, half length. */
export interface Shape {
  type: 'box' | 'cylinder' | 'sphere' | 'capsule';
  size: number[];
  pos: V3;
  quat: Quat;
  color: string;
  mass: number;
  look?: boolean;              // only for looks: touches nothing
  extra?: string;              // more MJCF attributes
}

export const COLORS: Record<string, V3> = {
  graphite: [0.18, 0.20, 0.24],
  silver: [0.72, 0.75, 0.80],
  orange: [1.0, 0.42, 0.12],
  blue: [0.22, 0.48, 0.90],
  green: [0.20, 0.62, 0.40],
  yellow: [0.94, 0.72, 0.17],
};
const PAINT: Record<string, V3> = {
  ...COLORS, rubber: [0.07, 0.08, 0.09], ground: [0.19, 0.22, 0.28], wall: [0.34, 0.39, 0.48], crate: [0.62, 0.45, 0.26],
};
export const paint = (name: string): V3 => PAINT[name] ?? PAINT.graphite;

export const BODIES: Record<BodySize, { title: string; half: V3; mass: number }> = {
  s: { title: 'Small', half: [0.12, 0.07, 0.03], mass: 1.2 },
  m: { title: 'Medium', half: [0.17, 0.08, 0.03], mass: 1.8 },
  l: { title: 'Large', half: [0.23, 0.10, 0.035], mass: 2.6 },
};

// ---------------------------------------------------------------- what there is to choose from

/** One setting of a block: its place in size[], and what it can be (metres). */
export interface Knob { name: string; min: number; max: number; step: number }
export interface PartInfo { title: string; hint: string; size: number[]; knobs: Knob[]; color: string }
export interface ItemInfo { title: string; hint: string; size: number[]; knobs: Knob[] }

const knob = (name: string, min: number, max: number, step: number): Knob => ({ name, min, max, step });

export const PARTS: Record<PartKind, PartInfo> = {
  wheel: {
    title: 'Powered wheel', hint: 'A left and right pair. Point at the body to place them.',
    size: [0.06], knobs: [knob('Radius', 0.06, 0.085, 0.025)], color: 'orange',
  },
  caster: { title: 'Caster ball', hint: 'Rolls along freely. Goes under the body.', size: [0.025], knobs: [], color: 'silver' },
  leg: { title: 'Leg', hint: 'A left and right pair with 3 motors each. A walker needs 6 or 8 legs.', size: [], knobs: [], color: 'silver' },
  hinge: {
    title: 'Powered hinge', hint: 'Holds an angle or swings. Put shapes on it to make an arm or a tail.',
    size: [], knobs: [], color: 'orange',
  },
  box: {
    title: 'Box', hint: 'Fixed on, for looks and weight.', size: [0.08, 0.08, 0.05], color: 'silver',
    knobs: [knob('Length', 0.02, 0.4, 0.01), knob('Width', 0.02, 0.4, 0.01), knob('Height', 0.01, 0.3, 0.01)],
  },
  cylinder: {
    title: 'Cylinder', hint: 'Fixed on, for looks and weight.', size: [0.04, 0.10], color: 'silver',
    knobs: [knob('Diameter', 0.02, 0.2, 0.01), knob('Length', 0.01, 0.35, 0.01)],
  },
  ball: { title: 'Ball', hint: 'Fixed on, for looks and weight.', size: [0.06], knobs: [knob('Diameter', 0.02, 0.2, 0.01)], color: 'blue' },
};

export const ITEMS: Record<ItemKind, ItemInfo> = {
  ramp: {
    title: 'Ramp', hint: 'Goes up in the direction of the arrow. Snaps to platforms.', size: [0.8, 0.9, 0.12],
    knobs: [knob('Length', 0.4, 1.6, 0.1), knob('Width', 0.5, 1.5, 0.1), knob('Height', 0.02, 0.3, 0.02)],
  },
  platform: {
    title: 'Platform', hint: 'A flat block. Snaps to the high end of a ramp.', size: [0.8, 0.9, 0.12],
    knobs: [knob('Length', 0.2, 2, 0.1), knob('Width', 0.2, 2, 0.1), knob('Height', 0.02, 0.3, 0.02)],
  },
  step: {
    title: 'Step', hint: 'A low step to climb over.', size: [0.3, 0.9, 0.02],
    knobs: [knob('Length', 0.1, 1, 0.1), knob('Width', 0.3, 1.5, 0.1), knob('Height', 0.01, 0.08, 0.01)],
  },
  bump: {
    title: 'Speed bump', hint: 'A round bump across the way.', size: [0.9, 0.02],
    knobs: [knob('Width', 0.3, 1.5, 0.1), knob('Height', 0.01, 0.05, 0.01)],
  },
  tiles: {
    title: 'Rough tiles', hint: 'A field of tiles of different heights.', size: [0.9, 0.9, 0.02],
    knobs: [knob('Length', 0.6, 1.5, 0.3), knob('Width', 0.6, 1.5, 0.3), knob('Highest', 0.01, 0.05, 0.01)],
  },
  wall: {
    title: 'Wall', hint: 'To drive around. Walls can meet at corners.', size: [0.8, 0.2],
    knobs: [knob('Length', 0.2, 3, 0.1), knob('Height', 0.05, 0.5, 0.05)],
  },
  pole: { title: 'Pole', hint: 'Set up a few for a slalom.', size: [0.4], knobs: [knob('Height', 0.1, 1, 0.1)] },
  crate: { title: 'Loose box', hint: 'Not fixed: the robot can push it.', size: [0.12], knobs: [knob('Size', 0.06, 0.3, 0.02)] },
  football: { title: 'Loose ball', hint: 'Not fixed: it rolls away.', size: [0.16], knobs: [knob('Diameter', 0.06, 0.3, 0.02)] },
  finish: { title: 'Finish gate', hint: 'Drive through it to stop the clock.', size: [0.9], knobs: [knob('Width', 0.6, 1.5, 0.1)] },
};

export const LIMITS = { file: 32 * 1024, q: 64, v: 64, u: 32, items: 40, parts: 40, reach: 8, mass: { wheels: 15, legs: 6 } };

export const SWING = { hold: [-120, 120] as const, swing: [5, 90] as const, period: [1.5, 8] as const };

// ---------------------------------------------------------------- geometry

const NO_TURN: Quat = [1, 0, 0, 0];
const H = Math.SQRT1_2;
const ALONG: Record<Axis, Quat> = { z: NO_TURN, x: [H, 0, H, 0], y: [H, -H, 0, 0] };    // turns z onto the axis
export const AXES: Record<Axis, V3> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
const rad = (deg: number) => (deg * Math.PI) / 180;
const clamp = (v: number, lo: number, hi: number) => Math.max(lo, Math.min(hi, v));
const add = (a: V3, b: V3, k = 1): V3 => [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]];
/** Turned up by pitch about y, then by yaw about z. */
const turned = (yaw: number, pitch = 0): Quat => {
  const [cz, sz, cy, sy] = [Math.cos(yaw / 2), Math.sin(yaw / 2), Math.cos(pitch / 2), Math.sin(pitch / 2)];
  return [cz * cy, -sz * sy, cz * sy, sz * cy];
};

export const WHEEL_W = 0.036;
const GAP = 0.008;                                  // between a wheel and the body's side
const HINGE = 0.025;                                // half a hinge
const CLEARANCE = 0.06;                             // under the body of a robot on wheels
export const LEG = { hip: 0.05, thigh: 0.10, shin: 0.15, foot: 0.014, reach: 0.16, height: 0.115, fold: [0, 0.9, -2.2] };
const FOLD_Z = -(LEG.thigh * Math.sin(LEG.fold[1]) + LEG.shin * Math.sin(LEG.fold[1] + LEG.fold[2]));
const DENSITY = 350;                                // kg/m3 of the shapes: light plastic

export const bodyHalf = (d: Design): V3 => BODIES[d.body.size].half;
export const count = (d: Design, kind: PartKind) => d.parts.filter((p) => p.kind === kind).length;

/** The floor, seen from the middle of the body, for a robot on wheels. */
export const wheelFloor = (d: Design) => -bodyHalf(d)[2] - CLEARANCE;

/** Half the size of the box around a part. */
export function halfOf(p: Part): V3 {
  switch (p.kind) {
    case 'box': return [p.size[0] / 2, p.size[1] / 2, p.size[2] / 2];
    case 'cylinder': {
      const [r, l] = [p.size[0] / 2, p.size[1] / 2];
      return p.axis === 'x' ? [l, r, r] : p.axis === 'y' ? [r, l, r] : [r, r, l];
    }
    case 'ball': return [p.size[0] / 2, p.size[0] / 2, p.size[0] / 2];
    case 'wheel': return [p.size[0], WHEEL_W / 2, p.size[0]];
    case 'caster': return [p.size[0], p.size[0], CLEARANCE / 2];
    case 'leg': return [0.03, 0.03, 0.025];
    case 'hinge': return [HINGE, HINGE, HINGE];
  }
}

/** The sides a part is on: 1 as stored, -1 mirrored. */
export const sides = (p: Part): (1 | -1)[] => (p.mirror ? [1, -1] : [1]);
const flip = (v: V3, side: number): V3 => [v[0], side * v[1] + 0, v[2]];     // + 0: no -0

/**
 * Whether a part comes as a pair: always if what it sits on does. Otherwise if that is wanted and
 * its mirror image has the same thing to sit on (the body, or a part in the middle).
 */
const paired = (host: Part | undefined, y: number, wanted: boolean) =>
  !!host?.mirror || (wanted && y !== 0 && (!host || host.at[1] === 0));

/** The hinge that carries a part, or 0 if it is fixed to the body. */
export function carrier(d: Design, p: Part): number {
  for (let on = p.on, i = 0; on !== 0 && i < 100; i++) {
    const q = d.parts.find((x) => x.id === on);
    if (!q) return 0;
    if (q.kind === 'hinge') return q.id;
    on = q.on;
  }
  return 0;
}

/** The parts that go when this one goes: itself and all that sits on it. */
export function withChildren(d: Design, id: number): Part[] {
  const out = d.parts.filter((p) => p.id === id);
  for (let i = 0; i < out.length; i++) out.push(...d.parts.filter((p) => p.on === out[i].id));
  return out;
}

/** What a part looks like on one side: [fixed to its carrier, moving with it (wheel, hinge)]. */
export function partShapes(p: Part, side: number): { fixed: Shape[]; moving: Shape[] } {
  const at = flip(p.at, side);
  const one = (type: Shape['type'], size: number[], mass: number, color = p.color, pos = at, quat = NO_TURN, look = false): Shape =>
    ({ type, size, pos, quat, color, mass, look });
  switch (p.kind) {
    case 'box': return { fixed: [one('box', halfOf(p), DENSITY * p.size[0] * p.size[1] * p.size[2])], moving: [] };
    case 'cylinder': {
      const [r, l] = [p.size[0] / 2, p.size[1] / 2];
      return { fixed: [one('cylinder', [r, l], DENSITY * Math.PI * r * r * 2 * l, p.color, at, ALONG[p.axis])], moving: [] };
    }
    case 'ball': return { fixed: [one('sphere', [p.size[0] / 2], (DENSITY * Math.PI * p.size[0] ** 3) / 6)], moving: [] };
    case 'caster': {
      const r = p.size[0];
      const ball = one('sphere', [r], 0.05, p.color, add(at, [0, 0, r - CLEARANCE / 2]));
      ball.extra = 'priority="1" friction="0.03 0.005 0.0001"';        // slides: it stands in for a rolling ball
      return { fixed: [ball, one('cylinder', [0.011, CLEARANCE / 2 - r / 2], 0.02, 'graphite', add(at, [0, 0, r / 2]), NO_TURN, true)], moving: [] };
    }
    case 'wheel': {
      const [r, w] = [p.size[0], WHEEL_W / 2];
      const tire = one('cylinder', [r, w], 0.25 * (r / 0.06), 'rubber', at, ALONG.y);
      return {
        fixed: [one('cylinder', [0.01, GAP + 0.01], 0.01, 'silver', [at[0], at[1] - side * (w + GAP), at[2]], ALONG.y, true)],
        moving: [
          tire,
          one('cylinder', [0.55 * r, w + 0.0015], 0, 'silver', at, ALONG.y, true),
          one('box', [0.85 * r, w + 0.0025, 0.007], 0, p.color, at, NO_TURN, true),
        ],
      };
    }
    case 'leg': return { fixed: [], moving: [] };                        // three moving links: legLinks()
    case 'hinge': {
      const n = flip(p.face, side);
      const h = HINGE;
      const slab = (k: number, s: number): number[] => n.map((c) => (c ? k : s));
      return {
        fixed: [one('box', slab(h / 2, h), 0.08, 'graphite', add(at, n, -h / 2))],
        moving: [
          one('cylinder', [0.62 * h, h * 1.06], 0.03, p.color, at, ALONG[p.axis]),
          one('box', slab(h / 2, 0.7 * h), 0.03, 'silver', add(at, n, h / 2)),
        ],
      };
    }
  }
}

/** The legs from front to back, with the way each points (degrees from forward, on the left). */
export function legs(d: Design): { part: Part; angle: number }[] {
  const order = d.parts.filter((p) => p.kind === 'leg').sort((a, b) => b.at[0] - a.at[0]);
  const spread = order.length > 3 ? [35, 72, 108, 145] : [45, 90, 135];
  return order.map((part, i) => ({ part, angle: spread[i] ?? 90 }));
}

/** A leg's links in its own frame: x outwards. Hip, thigh, shin (with the foot). */
export function legLinks(color: string): Shape[][] {
  const link = (length: number, r: number, mass: number, c: string): Shape =>
    ({ type: 'capsule', size: [r, length / 2], pos: [length / 2, 0, 0], quat: ALONG.x, color: c, mass });
  const foot: Shape = { type: 'sphere', size: [LEG.foot], pos: [LEG.shin, 0, 0], quat: NO_TURN, color: 'rubber', mass: 0.01 };
  foot.extra = 'friction="1.2 0.005 0.0001"';
  return [[link(LEG.hip, 0.02, 0.1, 'graphite')], [link(LEG.thigh, 0.016, 0.08, color)], [link(LEG.shin - 0.005, 0.01, 0.05, 'orange'), foot]];
}

/** The lowest point of what is fixed to the body (the body itself, shapes). */
function lowest(d: Design): number {
  return Math.min(-bodyHalf(d)[2], ...d.parts.filter((p) => p.kind !== 'wheel' && p.kind !== 'caster').map((p) => p.at[2] - halfOf(p)[2]));
}

/** How high the middle of the body is at the start. */
export function startHeight(d: Design): number {
  if (count(d, 'leg')) return Math.max(FOLD_Z + LEG.foot, -lowest(d) + 0.003);
  if (count(d, 'wheel') || count(d, 'caster')) return -wheelFloor(d);
  return -lowest(d);
}

const SLICK = 'priority="1" friction="0.15 0.005 0.0001"';      // or wheels would climb up a wall

const TILES = [0.55, 0.9, 0.3, 0.75, 1, 0.4, 0.65, 0.35, 0.8, 0.5, 0.95, 0.25, 0.7, 0.45, 0.85, 0.6];

/** What a block on the floor is made of, in its own frame (before x, y and yaw). */
function itemLocal(it: Item): Shape[] {
  const box = (size: number[], pos: V3, color = 'ground', quat = NO_TURN): Shape => ({ type: 'box', size, pos, quat, color, mass: 0 });
  const s = it.size;
  switch (it.kind) {
    case 'ramp': {
      const [l, w, h] = s;
      const t = 0.03;
      const a = Math.atan2(h, l);
      const slope = box([Math.hypot(l, h) / 2, w / 2, t / 2], [(t / 2) * Math.sin(a), 0, h / 2 - (t / 2) * Math.cos(a)], 'ground', turned(0, -a));
      // the end it stands on, a bit lower than the slope
      const z = (h - t - 0.004) / 2;
      return z > 0.005 ? [slope, box([0.015, w / 2, z], [l / 2 - 0.016, 0, z])] : [slope];
    }
    case 'platform':
    case 'step': return [box([s[0] / 2, s[1] / 2, s[2] / 2], [0, 0, s[2] / 2])];
    case 'bump': {
      const [w, h] = s;
      const r = 1.6 * h + 0.02;                                           // the rest is under the floor
      return [{ type: 'cylinder', size: [r, w / 2], pos: [0, 0, h - r], quat: ALONG.y, color: 'ground', mass: 0 }];
    }
    case 'tiles': {
      const [l, w, h] = s;
      const [nx, ny] = [Math.round(l / 0.3), Math.round(w / 0.3)];
      const out: Shape[] = [];
      for (let i = 0; i < nx; i++) {
        for (let j = 0; j < ny; j++) {
          const z = (h * TILES[(5 * i + 3 * j) % TILES.length]) / 2;
          out.push(box([0.147, 0.147, z], [(i - (nx - 1) / 2) * 0.3, (j - (ny - 1) / 2) * 0.3, z]));
        }
      }
      return out;
    }
    case 'wall': return [{ ...box([s[0] / 2, 0.03, s[1] / 2], [0, 0, s[1] / 2], 'wall'), extra: SLICK }];
    case 'pole': return [
      { type: 'cylinder', size: [0.025, s[0] / 2], pos: [0, 0, s[0] / 2], quat: NO_TURN, color: 'orange', mass: 0, extra: SLICK },
      { type: 'cylinder', size: [0.06, 0.004], pos: [0, 0, 0.004], quat: NO_TURN, color: 'wall', mass: 0, look: true },
    ];
    case 'crate': return [{ ...box([s[0] / 2, s[0] / 2, s[0] / 2], [0, 0, s[0] / 2], 'crate'), mass: 120 * s[0] ** 3 + 0.05 }];
    case 'football': return [{ type: 'sphere', size: [s[0] / 2], pos: [0, 0, s[0] / 2], quat: NO_TURN, color: 'yellow', mass: 60 * s[0] ** 3 + 0.05 }];
    case 'finish': {
      const post = (y: number): Shape => ({ type: 'cylinder', size: [0.02, 0.3], pos: [0, y, 0.3], quat: NO_TURN, color: 'silver', mass: 0 });
      return [
        post(s[0] / 2), post(-s[0] / 2),
        { ...box([0.012, s[0] / 2, 0.05], [0, 0, 0.6], 'green') },
        { ...box([0.04, s[0] / 2 - 0.03, 0.0015], [0, 0, 0.0015], 'green'), look: true },
      ];
    }
  }
}

const times = (a: Quat, b: Quat): Quat => [
  a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
  a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
  a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
  a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
];

export const isLoose = (it: Item) => it.kind === 'crate' || it.kind === 'football';

/** What a block on the floor is made of, where it stands. */
export function itemShapes(it: Item): Shape[] {
  const a = rad(it.yaw);
  const [c, s] = [Math.cos(a), Math.sin(a)];
  return itemLocal(it).map((g) => ({
    ...g,
    pos: [it.x + c * g.pos[0] - s * g.pos[1], it.y + s * g.pos[0] + c * g.pos[1], g.pos[2]],
    quat: times(turned(a), g.quat),
  }));
}

/** Half length and half width of the floor a block covers. */
export function footprint(it: Item): [number, number] {
  const s = it.size;
  switch (it.kind) {
    case 'ramp': case 'platform': case 'step': case 'tiles': return [s[0] / 2, s[1] / 2];
    case 'bump': return [Math.sqrt(Math.max(0, 2 * (1.6 * s[1] + 0.02) * s[1] - s[1] ** 2)), s[0] / 2];
    case 'wall': return [s[0] / 2, 0.03];
    case 'pole': return [0.03, 0.03];
    case 'crate': case 'football': return [s[0] / 2, s[0] / 2];
    case 'finish': return [0.04, s[0] / 2 + 0.02];
  }
}

// ---------------------------------------------------------------- putting things on

export const SNAP = 0.01;
const snap = (v: number, step = SNAP) => Math.round(v / step) * step;
const tidy = (v: number) => Math.round(v * 1e5) / 1e5 + 0;          // and no -0

export function nextId(d: Design): number {
  return Math.max(0, ...d.parts.map((p) => p.id), ...d.course.map((i) => i.id)) + 1;
}

/** A new part where the pointer is: on a face of part `on` (0: the body), seen on its `side`. */
export function placePart(
  d: Design, like: Omit<Part, 'id' | 'on' | 'at'>, on: number, side: 1 | -1, face: V3, point: V3, pair: boolean,
): { part: Part; problem: string } {
  const b = bodyHalf(d);
  const host = d.parts.find((p) => p.id === on);
  const part: Part = { ...like, size: [...like.size], id: nextId(d), on, at: [0, 0, 0], face: [...face], mirror: false };
  let problem = '';
  if (like.kind === 'wheel' || like.kind === 'leg' || like.kind === 'caster') {
    part.on = 0;
    part.face = [0, 0, 1];
    const x = clamp(snap(point[0]), -b[0], b[0]);
    if (like.kind === 'caster') {
      part.at = [clamp(x, 0.02 - b[0], b[0] - 0.02), clamp(snap(point[1]), 0.02 - b[1], b[1] - 0.02), -b[2] - CLEARANCE / 2];
      if (Math.abs(part.at[1]) < 0.015) part.at[1] = 0;
      part.mirror = part.at[1] !== 0 && pair;
    } else if (like.kind === 'wheel') {
      part.at = [x, b[1] + GAP + WHEEL_W / 2, wheelFloor(d) + part.size[0]];
      part.mirror = true;
    } else {
      part.at = [clamp(x, 0.02 - b[0], b[0] - 0.02), b[1] + 0.005, 0];
      part.mirror = true;
    }
  } else {
    if (like.kind === 'hinge' && host?.kind === 'hinge') problem = 'Put a shape between two hinges';
    if (host && (host.kind === 'wheel' || host.kind === 'leg' || host.kind === 'caster')) problem = 'Nothing can go on this part';
    const center = host ? flip(host.at, side) : ([0, 0, 0] as V3);
    const hh = host ? halfOf(host) : b;
    const half = halfOf(part);
    const at = [0, 1, 2].map((k) => {
      if (face[k]) return center[k] + face[k] * (hh[k] + half[k]);
      const off = snap(point[k] - center[k]);
      return center[k] + clamp(Math.abs(off) < 0.015 ? 0 : off, -hh[k], hh[k]);
    }) as V3;
    if (Math.abs(at[1]) < 0.004) at[1] = 0;
    part.at = at;
    // what sits on a mirrored part is mirrored with it; it is stored on the first side
    part.mirror = paired(host, at[1], pair);
    if (host?.mirror ? side < 0 : part.mirror && at[1] < 0) {
      part.at = flip(part.at, -1);
      part.face = flip(part.face, -1);
    }
    if (part.mirror && !host?.mirror && Math.abs(part.at[1]) < half[1]) {
      part.mirror = false;                       // the two would run into each other: keep one, in the middle
      part.at[1] = 0;
    }
  }
  part.at = part.at.map(tidy) as V3;
  return { part, problem: problem || partProblem(d, part) };
}

/** Why a part can't be where it is ('' if it can). The part itself may already be in d. */
export function partProblem(d: Design, part: Part): string {
  const h = halfOf(part);
  const mine = sides(part).map((s) => flip(part.at, s));
  const clash = (at: V3, half: V3) => mine.some((m) => [0, 1, 2].every((k) => Math.abs(m[k] - at[k]) < half[k] + h[k] - 0.0015));
  if (part.kind !== 'leg' && clash([0, 0, 0], bodyHalf(d))) return 'It would be inside the body';
  if (part.mirror && Math.abs(part.at[1]) < h[1] - 0.0005) return 'Its mirror image would run into it';
  for (const p of d.parts) {
    if (p.id === part.id) continue;
    if (sides(p).some((s) => clash(flip(p.at, s), halfOf(p)))) return `It would run into the ${PARTS[p.kind].title.toLowerCase()}`;
  }
  const floor = count(d, 'leg') ? -0.075 : wheelFloor(d) + 0.015;
  if (part.kind !== 'wheel' && part.kind !== 'caster' && part.at[2] - h[2] < floor - 1e-9) return 'It would touch the floor';
  if (Math.max(Math.abs(part.at[0]), Math.abs(part.at[1]), part.at[2]) > 0.8) return 'Too far from the body';
  if (d.parts.length >= LIMITS.parts && !d.parts.some((p) => p.id === part.id)) return `At most ${LIMITS.parts} parts`;
  return '';
}

export const COURSE_SNAP = 0.1;

const corners = (it: Item, grow = 0): [number, number][] => {
  const [a, b] = footprint(it).map((v) => v + grow);
  const [c, s] = [Math.cos(rad(it.yaw)), Math.sin(rad(it.yaw))];
  return [[a, b], [-a, b], [-a, -b], [a, -b]].map(([x, y]) => [it.x + c * x - s * y, it.y + s * x + c * y]);
};

/** Two convex outlines overlap (by more than a hair). */
function overlap(p: [number, number][], q: [number, number][]): boolean {
  for (const poly of [p, q]) {
    for (let i = 0; i < poly.length; i++) {
      const [ax, ay] = poly[i];
      const [bx, by] = poly[(i + 1) % poly.length];
      const l = Math.hypot(bx - ax, by - ay);
      const [nx, ny] = [(by - ay) / l, (ax - bx) / l];
      const along = (r: [number, number][]) => r.map(([x, y]) => x * nx + y * ny);
      const [m, n] = [along(p), along(q)];
      if (Math.min(...m) > Math.max(...n) - 0.004 || Math.min(...n) > Math.max(...m) - 0.004) return false;
    }
  }
  return true;
}

/** How far the robot reaches from its middle, on the floor. */
export function robotRadius(d: Design): number {
  const b = bodyHalf(d);
  const tips = d.parts.map((p) => {
    if (p.kind === 'leg') return Math.hypot(p.at[0], p.at[1]) + LEG.reach + 0.04;
    const h = halfOf(p);
    return Math.hypot(Math.abs(p.at[0]) + h[0], Math.abs(p.at[1]) + h[1]);
  });
  return Math.max(Math.hypot(b[0], b[1]), ...tips);
}

const MAGNET = 0.25;

/**
 * A block for the floor where the pointer is: on the grid or, for ramps and platforms, edge to edge
 * with one close by. A ramp then turns to lead up to its neighbor, and both get the same height;
 * with asIs (the user has turned it, or it was there already) it only moves.
 */
export function placeItem(d: Design, like: Pick<Item, 'kind' | 'yaw' | 'size'>, x: number, y: number, asIs: boolean): { item: Item; problem: string } {
  const item: Item = {
    id: nextId(d), kind: like.kind, x: tidy(snap(x, COURSE_SNAP)), y: tidy(snap(y, COURSE_SNAP)), yaw: like.yaw, size: [...like.size],
  };
  const joins = (k: ItemKind) => k === 'ramp' || k === 'platform';
  let best = MAGNET;
  for (const o of joins(like.kind) ? d.course.filter((i) => joins(i.kind)) : []) {
    for (const side of o.kind === 'ramp' ? [0] : [0, 90, 180, 270]) {      // a ramp joins at its high end
      const out = o.yaw + side;
      const yaw = like.kind === 'ramp' && !asIs ? (out + 180) % 360 : like.yaw;
      const across = Math.abs(yaw - out) % 180;
      if (across % 90) continue;                                           // the edges are not parallel
      const [deep, wide] = side % 180 ? [1, 0] : [0, 1];
      const [mine, theirs] = [footprint(like as Item), footprint(o)];
      const far = theirs[deep] + mine[across ? 1 : 0];
      const [c, s] = [Math.cos(rad(out)), Math.sin(rad(out))];
      const room = Math.abs(theirs[wide] - mine[across ? 0 : 1]);          // along the edge: centered, or on the grid
      const along = snap(c * (y - o.y) - s * (x - o.x), COURSE_SNAP);
      const t = Math.abs(along) < 0.15 ? 0 : clamp(along, -room, room);
      const at = [o.x + c * far - s * t, o.y + s * far + c * t];
      const off = Math.hypot(at[0] - x, at[1] - y);
      if (off >= best) continue;
      best = off;
      Object.assign(item, { x: tidy(at[0]), y: tidy(at[1]), yaw });
      item.size[2] = asIs ? like.size[2] : o.size[2];
    }
  }
  return { item, problem: itemProblem(d, item) };
}

/** Why a block can't be where it is ('' if it can). */
export function itemProblem(d: Design, it: Item): string {
  const r = robotRadius(d) + 0.02;
  const box: [number, number][] = [[r, r], [-r, r], [-r, -r], [r, -r]];
  if (overlap(corners(it), box)) return 'Keep the start free: the robot stands here';
  if (Math.hypot(it.x, it.y) > LIMITS.reach) return `Stay within ${LIMITS.reach} m of the start`;
  const passes = it.kind === 'finish';
  for (const o of d.course) {
    if (o.id === it.id || passes || o.kind === 'finish' || (it.kind === 'wall' && o.kind === 'wall')) continue;
    if (overlap(corners(it), corners(o))) return `It would run into the ${ITEMS[o.kind].title.toLowerCase()}`;
  }
  if (passes && d.course.some((o) => o.id !== it.id && o.kind === 'finish')) return 'One finish gate is enough';
  if (d.course.length >= LIMITS.items && !d.course.some((o) => o.id === it.id)) return `At most ${LIMITS.items} blocks on the floor`;
  return '';
}

// ---------------------------------------------------------------- does it work as a robot?

/** What a hinge turns about. A mirror image turns the other way. */
const hingeAxis = (p: Part, side: number) => AXES[p.axis].map((v, k) => (k === 1 ? v : side * v)) as V3;

/** One hinge of a pair, or a single one. */
interface Joint { hinge: Part; at: V3; axis: V3 }
const joint = (hinge: Part, side: number): Joint => ({ hinge, at: flip(hinge.at, side), axis: hingeAxis(hinge, side) });

/** The hinges that carry one side of a part, the nearest first. */
function carriers(d: Design, p: Part, side: number): Joint[] {
  const out: Joint[] = [];
  for (let q = p; carrier(d, q);) {
    q = d.parts.find((x) => x.id === carrier(d, q))!;
    out.push(joint(q, q.mirror ? side : 1));
  }
  return out;
}

/** The angle the code gives a hinge at time t: it eases in for a second (lua.ts, bend). */
const bent = (h: Part, t: number) => rad(h.angle) * Math.min(t, 1) * (h.motion === 'hold' ? 1 : Math.sin((2 * Math.PI * t) / h.period));

/** Where a point is when the hinges that carry it have turned. */
const carried = (pos: V3, on: Joint[], angle: (hinge: Part) => number): V3 => on.reduce((p, { hinge, at, axis: k }) => {
  const r = add(p, at, -1);
  const [c, s] = [Math.cos(angle(hinge)), Math.sin(angle(hinge))];
  const along = (1 - c) * (k[0] * r[0] + k[1] * r[1] + k[2] * r[2]);
  const cross = [k[1] * r[2] - k[2] * r[1], k[2] * r[0] - k[0] * r[2], k[0] * r[1] - k[1] * r[0]];
  return at.map((v, i) => v + c * r[i] + s * cross[i] + along * k[i]) as V3;
}, pos);

/** The different periods of the hinges that swing, and how many seconds show all they do together. */
const periodsOf = (on: Joint[]) => [...new Set(on.filter((o) => o.hinge.motion === 'swing').map((o) => o.hinge.period))].sort();
const spanOf = (periods: number[]) => (periods.length > 1 ? 40 : periods[0] ?? 0);

/** A weight on the robot, where it is at the start, and the hinges that carry it. */
interface Load { mass: number; pos: V3; on: Joint[] }

function loads(d: Design): Load[] {
  const out: Load[] = [{ mass: BODIES[d.body.size].mass, pos: [0, 0, 0], on: [] }];
  for (const p of d.parts) {
    for (const s of sides(p)) {
      const on = carriers(d, p, s);
      const g = partShapes(p, s);
      if (p.kind === 'leg') out.push({ mass: 0.24, pos: flip(p.at, s), on });
      for (const q of g.fixed) out.push({ mass: q.mass, pos: q.pos, on });
      for (const q of g.moving) out.push({ mass: q.mass, pos: q.pos, on: p.kind === 'hinge' ? [joint(p, s), ...on] : on });
    }
  }
  return out;
}

/** Mass and center of mass of everything, at the start. */
export function weigh(d: Design): { mass: number; com: V3 } {
  const all = loads(d);
  const mass = all.reduce((a, l) => a + l.mass, 0);
  return { mass, com: [0, 1, 2].map((k) => all.reduce((a, l) => a + l.mass * l.pos[k], 0) / mass) as V3 };
}

/** The ways in which a robot could tip over: directions on the floor. */
const WAYS = Array.from({ length: 72 }, (_, k) => [Math.cos((k * Math.PI) / 36), Math.sin((k * Math.PI) / 36)]);

/**
 * How far the weight gets in each of WAYS once the hinges hold their angles and swing, with the push
 * that swinging it takes: when this leaves the feet, the robot tips over. floor: where that is, from
 * the middle of the body. Hinges with different periods are all at their worst at some time.
 */
function sway(d: Design, floor: number): number[] {
  const all = loads(d);
  const mass = all.reduce((a, l) => a + l.mass, 0);
  const groups = new Map<string, Load[]>();
  for (const l of all) {
    const key = periodsOf(l.on).join();
    groups.set(key, [...(groups.get(key) ?? []), l]);
  }
  const out = WAYS.map(() => 0);
  for (const group of groups.values()) {
    const end = 1.05 + spanOf(periodsOf(group[0].on));
    const worst = WAYS.map(() => -Infinity);
    for (let t = 1.05; t <= end; t += 0.05) {
      let [mx, my] = [0, 0];
      for (const l of group) {
        const [a, b, c] = [-0.02, 0, 0.02].map((dt) => carried(l.pos, l.on, (h) => bent(h, t + dt)));
        const push = [0, 1, 2].map((k) => (a[k] - 2 * b[k] + c[k]) / 0.02 ** 2 / 9.81);       // acceleration, in g
        mx += l.mass * ((1 + push[2]) * b[0] - (b[2] - floor) * push[0]);
        my += l.mass * ((1 + push[2]) * b[1] - (b[2] - floor) * push[1]);
      }
      WAYS.forEach(([c, s], k) => (worst[k] = Math.max(worst[k], mx * c + my * s)));
    }
    worst.forEach((v, k) => (out[k] += v / mass));
  }
  return out;
}

/** How far down a part reaches from its middle. up: how steep its own x, y and z axes are, 0 (level) to 1. */
function depth(p: Part, up: number[]): number {
  if (p.kind === 'ball') return p.size[0] / 2;
  if (p.kind !== 'cylinder') return halfOf(p).reduce((a, h, k) => a + h * up[k], 0);
  const steep = up[['x', 'y', 'z'].indexOf(p.axis)];
  return (steep * p.size[1] + Math.sqrt(Math.max(0, 1 - steep ** 2)) * p.size[0]) / 2;
}

/** Does a hinge push something that it carries into the floor? */
function digs(d: Design, floor: number): boolean {
  return d.parts.some((p) => carrier(d, p) !== 0 && sides(p).some((s) => {
    const [at, on] = [flip(p.at, s), carriers(d, p, s)];
    const steps = 20 * (1 + spanOf(periodsOf(on)));
    for (let i = 0; i <= steps; i++) {
      const height = (pos: V3) => carried(pos, on, (h) => bent(h, i / 20))[2];
      const z = height(at);
      const up = [AXES.x, AXES.y, AXES.z].map((axis) => Math.abs(height(add(at, axis)) - z));
      if (z - depth(p, up) < floor - 0.005) return true;
    }
    return false;
  }));
}

/** Do the feet hold a weight that gets this far in each of WAYS, with at least `margin` to spare? */
const supported = (feet: [number, number][], far: number[], margin: number) =>
  WAYS.every(([c, s], k) => Math.max(...feet.map(([x, y]) => x * c + y * s)) >= far[k] + margin);

export interface Finding { level: 'stop' | 'note'; text: string }

/** What keeps this design from running ('stop'), and what is good to know ('note'). */
export function check(d: Design): Finding[] {
  const out: Finding[] = [];
  const stop = (text: string) => out.push({ level: 'stop', text });
  const note = (text: string) => out.push({ level: 'note', text });
  const wheels = d.parts.filter((p) => p.kind === 'wheel');
  const casters = d.parts.filter((p) => p.kind === 'caster');
  const pairs = count(d, 'leg');
  const { mass, com } = weigh(d);
  const still = WAYS.map(([c, s]) => com[0] * c + com[1] * s);
  const feet = d.parts.filter((p) => p.kind === 'wheel' || p.kind === 'caster' || p.kind === 'leg')
    .flatMap((p) => sides(p).map((s): [number, number] => [p.at[0], s * p.at[1]]));
  const swings = 'Its hinges move a lot of weight: it may tip over. Smaller angles, slower swings or lighter parts help.';
  const floor = pairs ? -LEG.height - LEG.foot : wheelFloor(d);

  if (wheels.length && pairs) stop('Use wheels or legs, not both.');
  else if (pairs) {
    const xs = d.parts.filter((p) => p.kind === 'leg').map((p) => p.at[0]);
    if (pairs < 3) stop(`A walker needs 3 or 4 pairs of legs to stay up: this one has ${pairs}.`);
    else if (pairs > 4) stop('At most 4 pairs of legs.');
    else if (Math.max(...xs) - Math.min(...xs) < 0.16) stop('The legs are too close together: spread them along the body.');
    else if (Math.abs(com[0] - (Math.max(...xs) + Math.min(...xs)) / 2) > 0.05 || Math.abs(com[1]) > 0.03) {
      stop('The weight is not over the middle of the legs: it would tip over.');
    } else if (!supported(feet, sway(d, floor), 0)) note(swings);
    if (casters.length) stop('A walker needs no caster ball: remove it.');
    if (mass > LIMITS.mass.legs) stop(`Too heavy for the legs: ${mass.toFixed(1)} kg, they carry ${LIMITS.mass.legs} kg in all.`);
  } else if (wheels.length) {
    const spare = 0.35 * (com[2] - floor);                   // to speed up, brake and turn; measured in simulation
    if (wheels.length === 1 && !casters.length) stop('Two wheels tip over: add a caster ball or another pair of wheels.');
    else if (!supported(feet, still, 0.012)) stop('The weight is not between the wheels: it would tip over. Move a wheel or a caster ball.');
    else if (!supported(feet, still, spare)) note('It is tall for its wheels: it may tip over in curves and on ramps.');
    else if (!supported(feet, sway(d, floor), spare)) note(swings);
    if (mass > LIMITS.mass.wheels) stop(`Too heavy: ${mass.toFixed(1)} kg, the wheels carry ${LIMITS.mass.wheels} kg in all.`);
  } else {
    note('Without wheels or legs, this robot stays where it is.');
  }
  if ((wheels.length || pairs) && digs(d, floor)) note('A hinge pushes something into the floor: that may lift the robot or turn it over. A smaller angle or a shorter part helps.');
  for (const p of d.parts) {
    const why = partProblem(d, p);
    if (why) stop(`${PARTS[p.kind].title}: ${why.charAt(0).toLowerCase()}${why.slice(1)}.`);
  }
  for (const it of d.course) {
    const why = itemProblem(d, it);
    if (why) stop(`${ITEMS[it.kind].title}: ${why.charAt(0).toLowerCase()}${why.slice(1)}.`);
  }
  const n = sizes(d);
  if (n.u > LIMITS.u) stop(`Too many motors: ${n.u}, the limit is ${LIMITS.u}.`);
  if (n.q > LIMITS.q || n.v > LIMITS.v) stop('Too many moving things. Remove a few loose blocks or hinges.');
  if (toXml(d).length > LIMITS.file) stop('The model file is too long. Remove a few blocks.');

  if (wheels.length || pairs) {
    const can = reach(d);
    for (const it of d.course) {
      const t = ITEMS[it.kind].title;
      if (it.kind === 'ramp') {
        if (slope(it) > can.ramp + 0.5) note(`${t}: ${Math.round(slope(it))}° is steep for this robot. It climbs up to ${can.ramp}°.`);
      } else if (it.kind === 'step' || it.kind === 'tiles' || it.kind === 'bump') {
        const h = it.size[it.kind === 'bump' ? 1 : 2];
        if (h > can[it.kind] + 1e-9) note(`${t}: ${cm(h)} is high for this robot. It climbs up to ${cm(can[it.kind])}.`);
      }
    }
  }
  return out.filter((f, i) => out.findIndex((g) => g.text === f.text) === i);
}

const cm = (v: number) => `${Math.round(v * 100)} cm`;

/** How steep a ramp is, in degrees. */
export const slope = (ramp: Item) => (Math.atan2(ramp.size[2], ramp.size[0]) * 180) / Math.PI;

type Climb = Record<'ramp' | 'step' | 'bump' | 'tiles', number>;

/**
 * What the generated controllers get over, driving straight at it at both speeds of the Drive pad:
 * degrees for a ramp, metres for the rest. Measured in simulation for every body size and wheel,
 * with nothing on the robot; tests/test_blocks.py drives over each of these.
 */
export function reach(d: Design): Climb {
  if (count(d, 'leg') > 3) return { ramp: 24, step: 0.04, bump: 0.05, tiles: 0.05 };
  if (count(d, 'leg')) return { ramp: 12, step: 0.04, bump: 0.04, tiles: 0.05 };
  if (count(d, 'wheel') < 2) return { ramp: 16, step: 0.02, bump: 0.05, tiles: 0.03 };
  return { ramp: 24, step: count(d, 'caster') ? 0.03 : 0.06, bump: 0.05, tiles: 0.05 };
}

/** For the hint of a block: what this robot gets over. '' if it can't drive, or it makes no difference. */
export function reachHint(d: Design, kind: ItemKind): string {
  if (!count(d, 'wheel') && !count(d, 'leg')) return '';
  const can = reach(d);
  if (kind === 'ramp') return `Your robot climbs up to ${can.ramp}°.`;
  return kind === 'step' || kind === 'bump' || kind === 'tiles' ? `Your robot climbs up to ${cm(can[kind])}.` : '';
}

/** The numbers mjrt's controller protocol limits (mjrt/mjrt_proto.h). */
export function sizes(d: Design): { q: number; v: number; u: number } {
  const n = d.parts.reduce((a, p) => a + (p.kind === 'leg' ? 6 : p.kind === 'wheel' || p.kind === 'hinge' ? sides(p).length : 0), 0);
  const loose = d.course.filter(isLoose).length;
  return { q: 7 + n + 7 * loose, v: 6 + n + 6 * loose, u: n };
}

// ---------------------------------------------------------------- the model file

const num = (v: number) => String(tidy(v));
const vec = (v: number[]) => v.map(num).join(' ');

export const partName = (p: Part, side: number) =>
  `${p.kind}_${p.id}${p.mirror ? (side > 0 ? '_left' : '_right') : ''}`;

/** What a hinge carries: mass, and inertia and weight torque about the hinge at their worst. */
export function hingeLoad(d: Design, hinge: Part): { mass: number; inertia: number; torque: number } {
  const out = { mass: 0, inertia: 0.0005, torque: 0 };
  const take = (g: Shape) => {
    const r = Math.hypot(...g.pos.map((v, k) => v - hinge.at[k]));
    out.mass += g.mass;
    out.inertia += g.mass * (r * r + Math.max(...g.size) ** 2 / 2);
    out.torque += 9.81 * g.mass * r;
  };
  partShapes(hinge, 1).moving.forEach(take);
  for (const p of withChildren(d, hinge.id).slice(1)) {
    for (const s of hinge.mirror ? [1] : sides(p)) {
      const g = partShapes(p, s);
      [...g.fixed, ...g.moving].forEach(take);
    }
  }
  return out;
}

/** Torque limits of the motors, N m. */
export function motorTorque(d: Design, p: Part): number {
  if (p.kind === 'leg') return 5;
  if (p.kind === 'wheel') return Math.round(100 * clamp(0.4 * weigh(d).mass * 9.81 * p.size[0], 0.4, 6)) / 100;
  const h = hingeLoad(d, p);
  return Math.round(100 * Math.max(0.5, 3 * h.torque + 60 * h.inertia)) / 100;
}

const MARK = 'blocks: ';

/**
 * The design as a MuJoCo model. The first comment holds the design itself, for fromXml(). clean()
 * puts its fields in a fixed order: the same design always gives the same text, character by character.
 */
export function toXml(d: Design): string {
  const out: string[] = [];
  const geom = (g: Shape, at: V3, indent: string, solid = '') => {
    const pos = add(g.pos, at, -1);
    const q = g.quat.every((v, i) => Math.abs(v - NO_TURN[i]) < 1e-9) ? '' : ` quat="${vec(g.quat)}"`;
    const p = pos.every((v) => Math.abs(v) < 1e-6) ? '' : ` pos="${vec(pos)}"`;
    const touch = g.look ? ' contype="0" conaffinity="0"' : solid;
    return `${indent}<geom type="${g.type}" size="${vec(g.size)}"${p}${q} rgba="${vec(paint(g.color))} 1" mass="${num(g.mass)}"${touch}${g.extra ? ` ${g.extra}` : ''}/>`;
  };

  const actuators: string[] = [];
  const pose: number[] = [];
  const motor = (name: string, limit: number) => actuators.push(`    <motor name="${name}" joint="${name}" ctrlrange="${num(-limit)} ${num(limit)}"/>`);

  /** Everything fixed to one carrier (the body: 0, or one side of a hinge), and what moves on it. */
  const fill = (id: number, origin: V3, side: number, indent: string) => {
    const here = d.parts.filter((p) => carrier(d, p) === id);
    const twice = d.parts.find((p) => p.id === id)?.mirror;         // a pair of hinges: one of each pair per hinge
    const put = here.flatMap((p) => (twice ? [side] : sides(p)).map((s) => ({ p, s: s as number })));
    for (const { p, s } of put) for (const g of partShapes(p, s).fixed) out.push(geom(g, origin, indent));
    for (const { p, s } of put) {
      const name = partName(p, s);
      const at = flip(p.at, s);
      if (p.kind === 'wheel') {
        out.push(`${indent}<body name="${name}" pos="${vec(add(at, origin, -1))}">`);
        out.push(`${indent}  <joint name="${name}" axis="0 1 0" damping="0.002" armature="0.004"/>`);
        for (const g of partShapes(p, s).moving) out.push(geom(g, at, `${indent}  `));
        out.push(`${indent}</body>`);
        motor(name, motorTorque(d, p));
        pose.push(0);
      } else if (p.kind === 'hinge') {
        out.push(`${indent}<body name="${name}" pos="${vec(add(at, origin, -1))}">`);
        out.push(`${indent}  <joint name="${name}" axis="${vec(hingeAxis(p, s))}" damping="0.01" armature="0.0005"/>`);
        motor(name, motorTorque(d, p));
        pose.push(0);
        for (const g of partShapes(p, s).moving) out.push(geom(g, at, `${indent}  `));
        fill(p.id, at, s, `${indent}  `);
        out.push(`${indent}</body>`);
      } else if (p.kind === 'leg') {
        const a = s * rad(legs(d).find((l) => l.part.id === p.id)!.angle);
        const links = legLinks(p.color);
        const [hip, lift, knee] = ['hip', 'lift', 'knee'].map((j) => `${name}_${j}`);
        out.push(
          `${indent}<body name="${hip}" pos="${vec(add(at, origin, -1))}" quat="${vec(turned(a))}">`,
          `${indent}  <joint name="${hip}" axis="0 0 1" range="-0.8 0.8" damping="0.05" armature="0.01"/>`,
          ...links[0].map((g) => geom(g, [0, 0, 0], `${indent}  `)),
          `${indent}  <body name="${lift}" pos="${LEG.hip} 0 0">`,
          `${indent}    <joint name="${lift}" axis="0 -1 0" range="-1.2 1.5" damping="0.05" armature="0.01"/>`,
          ...links[1].map((g) => geom(g, [0, 0, 0], `${indent}    `)),
          `${indent}    <body name="${knee}" pos="${LEG.thigh} 0 0">`,
          `${indent}      <joint name="${knee}" axis="0 -1 0" range="-2.6 0" damping="0.05" armature="0.01"/>`,
          ...links[2].map((g) => geom(g, [0, 0, 0], `${indent}      `)),
          `${indent}    </body>`, `${indent}  </body>`, `${indent}</body>`,
        );
        for (const j of [hip, lift, knee]) motor(j, motorTorque(d, p));
        pose.push(...LEG.fold);
      }
    }
  };

  const b = BODIES[d.body.size];
  const z = startHeight(d);
  const walker = count(d, 'leg') > 0;
  out.push(
    `<!-- ${MARK}${JSON.stringify(clean(d))} -->`,
    '<!--',
    '  Made with Blocks, in the mjrt Playground. You can edit this file and press Run on QNX. Blocks',
    '  reads the design back from the first line, so it does not see changes made further down.',
    '-->',
    '<mujoco model="blocks">',
    '  <compiler angle="radian" autolimits="true"/>',
    '  <option timestep="0.002" integrator="implicitfast"/>',
    '  <default>',
    '    <!-- the robot touches the floor and the course, but not itself -->',
    '    <geom contype="0" conaffinity="1" friction="0.8 0.005 0.0001"/>',
    '  </default>',
    '  <worldbody>',
    '    <light pos="0 -1 3" dir="0 0.3 -1" diffuse="0.8 0.8 0.8"/>',
    '    <geom name="floor" type="plane" size="0 0 0.05" rgba="0.12 0.13 0.16 1" contype="1" conaffinity="0"/>',
    '',
    `    <body name="robot" pos="0 0 ${num(z)}">`,
    '      <freejoint name="root"/>',
    geom({ type: 'box', size: b.half, pos: [0, 0, 0], quat: NO_TURN, color: d.body.color, mass: b.mass }, [0, 0, 0], '      '),
    ...bodyTrim(d).map((g) => geom(g, [0, 0, 0], '      ')),
  );
  fill(0, [0, 0, 0], 1, '      ');
  out.push('    </body>');

  const fixed = d.course.filter((it) => !isLoose(it));
  const loose = d.course.filter(isLoose);
  if (fixed.length) {
    out.push('', '    <body name="terrain_course">');
    for (const it of fixed) {
      out.push(`      <!-- ${ITEMS[it.kind].title.toLowerCase()} -->`);
      for (const g of itemShapes(it)) out.push(geom(g, [0, 0, 0], '      ', ' contype="1" conaffinity="0"'));
    }
    out.push('    </body>');
  }
  if (loose.length) out.push('', '    <!-- loose: the robot can push these -->');
  const free: number[] = [];
  for (const it of loose) {
    const g = itemShapes(it)[0];
    const rolls = ` priority="1" friction="0.4 0.005 0.001"${it.kind === 'football' ? ' condim="6"' : ''}`;
    out.push(
      `    <body name="${it.kind}_${it.id}" pos="${vec(g.pos)}" quat="${vec(g.quat)}">`, '      <freejoint/>',
      geom({ ...g, quat: NO_TURN }, g.pos, '      ', ` contype="1" conaffinity="1"${rolls}`), '    </body>',
    );
    free.push(...g.pos, ...g.quat);
  }
  out.push('  </worldbody>');
  if (actuators.length) out.push('', '  <actuator>', ...actuators, '  </actuator>');
  out.push(
    '', '  <keyframe>', ...(walker ? ['    <!-- legs folded: it stands up first -->'] : []),
    `    <key name="start" qpos="0 0 ${num(z)}  1 0 0 0${pose.length ? `  ${vec(pose)}` : ''}${free.length ? `  ${vec(free)}` : ''}"/>`,
    '  </keyframe>', '</mujoco>', '',
  );
  return out.join('\n');
}

/** The body's stripe and its two eyes, which show where the front is. */
export function bodyTrim(d: Design): Shape[] {
  const [x, y, z] = bodyHalf(d);
  const look = (type: Shape['type'], size: number[], pos: V3, color: string): Shape => ({ type, size, pos, quat: NO_TURN, color, mass: 0, look: true });
  return [
    look('box', [x + 0.001, y + 0.001, 0.005], [0, 0, 0], d.body.color === 'orange' ? 'graphite' : 'orange'),
    look('sphere', [0.011], [x, 0.45 * y, 0.4 * z], 'silver'),
    look('sphere', [0.011], [x, -0.45 * y, 0.4 * z], 'silver'),
  ];
}

// ---------------------------------------------------------------- reading a design back

const within = (v: unknown, lo: number, hi: number, otherwise: number) =>
  typeof v === 'number' && Number.isFinite(v) ? clamp(v, lo, hi) : otherwise;

/** A design from outside (a file, the browser's storage): only what fits the types, or null. */
export function clean(raw: unknown): Design | null {
  const r = raw as Partial<Design> | null;
  if (!r || typeof r !== 'object' || r.v !== 1 || !Array.isArray(r.parts) || !Array.isArray(r.course)) return null;
  const size = r.body && Object.hasOwn(BODIES, r.body.size) ? r.body.size : 'm';
  const color = (c: unknown, otherwise: string) => (typeof c === 'string' && Object.hasOwn(COLORS, c) ? c : otherwise);
  const sized = (info: { size: number[]; knobs: Knob[] }, s: unknown) =>
    info.size.map((v, i) => (info.knobs[i] ? within((s as number[] | undefined)?.[i], info.knobs[i].min, info.knobs[i].max, v) : v));
  const d: Design = { v: 1, body: { size, color: color(r.body?.color, 'graphite') }, parts: [], course: [] };
  const seen = new Set<number>([0]);
  const fresh = (id: unknown): id is number => Number.isInteger(id) && (id as number) > 0 && (id as number) < 1e6 && !seen.has(id as number);
  for (const p of r.parts.slice(0, LIMITS.parts) as Part[]) {
    if (!p || !Object.hasOwn(PARTS, p.kind) || !fresh(p.id) || !seen.has(p.on) || !Array.isArray(p.at)) continue;
    seen.add(p.id);
    const motion = p.motion === 'swing' ? 'swing' : 'hold';
    const rolls = p.kind === 'wheel' || p.kind === 'leg';
    const on = rolls || p.kind === 'caster' ? 0 : p.on;
    const at = [0, 1, 2].map((k) => within(p.at[k], -1, 1, 0)) as V3;
    const face = [0, 1, 2].map((k) => Math.sign(within(p.face?.[k], -1, 1, 0)) + 0) as V3;
    d.parts.push({
      id: p.id, kind: p.kind, on, at, mirror: rolls || paired(d.parts.find((q) => q.id === on), at[1], p.mirror === true),
      size: sized(PARTS[p.kind], p.size), color: color(p.color, PARTS[p.kind].color),
      axis: p.axis === 'x' || p.axis === 'y' ? p.axis : 'z', face: Math.abs(face[0]) + Math.abs(face[1]) + Math.abs(face[2]) === 1 ? face : [0, 0, 1],
      motion, angle: within(p.angle, SWING[motion][0], SWING[motion][1], motion === 'swing' ? 40 : 0), period: within(p.period, SWING.period[0], SWING.period[1], 3),
    });
  }
  for (const it of r.course.slice(0, LIMITS.items) as Item[]) {
    if (!it || !Object.hasOwn(ITEMS, it.kind) || !fresh(it.id)) continue;
    seen.add(it.id);
    d.course.push({
      id: it.id, kind: it.kind, x: within(it.x, -LIMITS.reach, LIMITS.reach, 1), y: within(it.y, -LIMITS.reach, LIMITS.reach, 0),
      yaw: within(it.yaw, -360, 360, 0), size: sized(ITEMS[it.kind], it.size),
    });
  }
  return d;
}

/** The design a model.xml was made from, or null if Blocks did not make it. */
export function fromXml(xml: string): Design | null {
  const line = xml.slice(0, xml.indexOf('\n'));
  const m = /^<!-- blocks: (\{.*\}) -->\s*$/.exec(line);
  if (!m) return null;
  try {
    return clean(JSON.parse(m[1]));
  } catch {
    return null;
  }
}

/** A new part of a kind, before it has a place. */
export function newPart(kind: PartKind): Omit<Part, 'id' | 'on' | 'at'> {
  const info = PARTS[kind];
  return {
    kind, mirror: false, size: [...info.size], color: info.color, axis: kind === 'hinge' ? 'y' : 'z', face: [0, 0, 1],
    motion: kind === 'hinge' ? 'swing' : 'hold', angle: kind === 'hinge' ? 40 : 0, period: 3,
  };
}

export const empty = (): Design => ({ v: 1, body: { size: 'm', color: 'graphite' }, parts: [], course: [] });

// ---------------------------------------------------------------- changing a design

/**
 * Move what sits on a part (0: the body) after its box went from `was` to `now` and it moved by
 * `shift`. It stays in touch with the same face, and on that face: not in the air beside it.
 */
function settle(d: Design, id: number, was: V3, now: V3, shift: V3) {
  const middle = add(d.parts.find((p) => p.id === id)?.at ?? [0, 0, 0], shift, -1);     // where it was
  for (const p of d.parts) {
    if (p.on !== id) continue;
    const move = shift.map((s, k) => {
      const off = p.at[k] - middle[k];
      return s + (p.face[k] ? p.face[k] * (now[k] - was[k]) : clamp(off, -now[k], now[k]) - off);
    }) as V3;
    if (id === 0 && (p.kind === 'wheel' || p.kind === 'leg' || p.kind === 'caster')) {
      const b = bodyHalf(d);
      const inside = p.kind === 'wheel' ? 0 : 0.02;
      move[0] = clamp(p.at[0], inside - b[0], b[0] - inside) - p.at[0];
      move[1] = p.kind === 'caster' ? clamp(p.at[1], inside - b[1], b[1] - inside) - p.at[1] : now[1] - was[1];
      move[2] = p.kind === 'leg' ? 0 : -(now[2] - was[2]);
    }
    p.at = add(p.at, move).map(tidy) as V3;
    settle(d, p.id, halfOf(p), halfOf(p), move);
  }
}

/** What changes when a part is turned: a box swaps length and width, a cylinder and a hinge take the next axis. */
export function turnPart(p: Pick<Part, 'kind' | 'size' | 'axis'>, way: 1 | -1): Partial<Part> {
  if (p.kind === 'box') return { size: [p.size[1], p.size[0], p.size[2]] };
  const next: Record<Axis, Axis> = way > 0 ? { x: 'y', y: 'z', z: 'x' } : { x: 'z', z: 'y', y: 'x' };
  return p.kind === 'cylinder' || p.kind === 'hinge' ? { axis: next[p.axis] } : {};
}

/** Change a part; what sits on it, and what it sits on, stay in touch. Changes d. */
export function changePart(d: Design, id: number, change: Partial<Part>) {
  const p = d.parts.find((q) => q.id === id);
  if (!p) return;
  const was = halfOf(p);
  Object.assign(p, change);
  const now = halfOf(p);
  let shift = p.face.map((f, k) => f * (now[k] - was[k])) as V3;
  if (p.kind === 'wheel') shift = [0, 0, now[2] - was[2]];
  p.at = add(p.at, shift).map(tidy) as V3;
  settle(d, id, was, now, shift);
}

/** Change the body's size; everything on it stays in touch. Changes d. */
export function changeBody(d: Design, size: BodySize) {
  const was = bodyHalf(d);
  d.body.size = size;
  settle(d, 0, was, bodyHalf(d), [0, 0, 0]);
}

/** Move a part, with all that sits on it, to where `to` is (from placePart). Changes d. */
export function movePart(d: Design, id: number, to: Part) {
  const p = d.parts.find((q) => q.id === id)!;
  const shift = add(to.at, p.at, -1);
  const pairs = new Set(d.parts.filter((q) => q.mirror).map((q) => q.id));
  Object.assign(p, { at: to.at, on: to.on, mirror: to.mirror, face: to.face });
  settle(d, id, halfOf(p), halfOf(p), shift);
  const moved = withChildren(d, id);                                 // from the bottom up
  for (const q of moved.slice(1)) {
    const host = d.parts.find((h) => h.id === q.on)!;
    q.mirror = paired(host, q.at[1], q.mirror && !pairs.has(host.id));
  }
  d.parts = [...d.parts.filter((q) => !moved.includes(q)), ...moved];    // it may sit on a newer part now
}
