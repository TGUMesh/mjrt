// Random robots, made the way people make them on the canvas: put a part on, move it with what sits
// on it, change its size, turn it, delete it, take another body. blocks.test.ts checks every step;
// blocks.ts prints whole designs for tests/test_blocks.py.
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
import {
  PARTS, bodyHalf, changeBody, changePart, halfOf, movePart, newPart, partProblem, placePart, turnPart, withChildren,
  type Design, type Knob, type Part, type V3,
} from '../src/blocks/design.ts';

export type Random = () => number;

/** mulberry32: the same numbers for the same seed, every time. */
export function numbers(seed: number): Random {
  return () => {
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export const pick = <T>(r: Random, list: readonly T[]): T => list[Math.floor(r() * list.length)];

/** One of the places a slider has. */
export const slide = (r: Random, k: Knob): number =>
  Math.round((k.min + Math.floor(r() * (Math.round((k.max - k.min) / k.step) + 1)) * k.step) * 1e5) / 1e5;

const FACES: V3[] = [[0, 0, 1], [0, 0, 1], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, -1]];

/** Where the pointer is: on a face of one of these parts, or of the body (null), on one of its sides. */
export function aim(r: Random, d: Design, hosts: (Part | null)[]): { on: number; side: 1 | -1; face: V3; point: V3 } {
  const host = pick(r, hosts);
  const half = host ? halfOf(host) : bodyHalf(d);
  const side = host?.mirror && r() < 0.5 ? -1 : 1;
  const at: V3 = host ? [host.at[0], side * host.at[1], host.at[2]] : [0, 0, 0];
  const face = pick(r, FACES);
  return { on: host?.id ?? 0, side, face, point: at.map((v, k) => v + (face[k] || 2 * r() - 1) * half[k]) as V3 };
}

export const EDITS = ['put', 'move', 'size', 'turn', 'body', 'delete'] as const;
export type Edit = (typeof EDITS)[number];

/** Change the robot as the canvas does (panel.ts). False if the canvas would not have done it. */
export function edit(r: Random, d: Design, what: Edit): boolean {
  if (what === 'body') {
    changeBody(d, pick(r, ['s', 'm', 'l'] as const));
    return true;
  }
  if (what === 'put') {
    const to = aim(r, d, [null, null, ...d.parts]);
    const { part, problem } = placePart(d, newPart(pick(r, ['box', 'box', 'cylinder', 'ball', 'hinge', 'wheel', 'caster', 'leg'] as const)),
      to.on, to.side, to.face, to.point, r() < 0.5);
    if (!problem) d.parts.push(part);
    return !problem;
  }
  if (!d.parts.length) return false;
  const p = pick(r, d.parts);
  const moved = withChildren(d, p.id);
  if (what === 'delete') d.parts = d.parts.filter((q) => !moved.includes(q));
  if (what === 'turn') changePart(d, p.id, turnPart(p, pick(r, [1, -1] as const)));
  if (what === 'size') changePart(d, p.id, { size: p.size.map((v, i) => (PARTS[p.kind].knobs[i] && r() < 0.6 ? slide(r, PARTS[p.kind].knobs[i]) : v)) });
  if (what === 'move') {
    const copy = JSON.parse(JSON.stringify(d)) as Design;                // the canvas, too, tries it on a copy
    const rest = copy.parts.filter((q) => !moved.some((m) => m.id === q.id));
    const to = aim(r, copy, [null, null, ...rest]);
    const { part, problem } = placePart({ ...copy, parts: rest }, p, to.on, to.side, to.face, to.point, p.mirror || r() < 0.5);
    movePart(copy, p.id, part);
    if (problem || withChildren(copy, p.id).some((q) => partProblem(copy, q))) return false;
    Object.assign(d, copy);
  }
  return true;
}
