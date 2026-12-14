// Blocks: designs to start from.
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
import {
  changeBody, empty, newPart, nextId, placePart, ITEMS,
  type Design, type ItemKind, type Part, type PartKind, type V3,
} from './design.ts';

const TOP: V3 = [0, 0, 1];
const LEFT: V3 = [0, 1, 0];
const UNDER: V3 = [0, 0, -1];

function put(d: Design, kind: PartKind, on: Part | null, face: V3, point: V3, set: Partial<Part> = {}): Part {
  const { part, problem } = placePart(d, { ...newPart(kind), ...set }, on?.id ?? 0, 1, face, point, true);
  if (problem) throw new Error(`${kind}: ${problem}`);
  d.parts.push(part);
  return part;
}

function lay(d: Design, kind: ItemKind, x: number, y: number, yaw = 0, size: number[] = ITEMS[kind].size) {
  d.course.push({ id: nextId(d), kind, x, y, yaw, size: [...size] });
}

function rover(): Design {
  const d = empty();
  for (const x of [0.12, -0.12]) put(d, 'wheel', null, LEFT, [x, 0.08, 0]);
  const deck = put(d, 'box', null, TOP, [-0.02, 0, 0.03], { size: [0.2, 0.12, 0.02], color: 'silver' });
  const mast = put(d, 'cylinder', deck, TOP, [-0.07, 0, 0.1], { size: [0.03, 0.1], color: 'graphite' });
  const neck = put(d, 'hinge', mast, TOP, [-0.07, 0, 0.2], { axis: 'z', angle: 50, period: 4 });
  const head = put(d, 'box', neck, TOP, [-0.07, 0, 0.25], { size: [0.06, 0.09, 0.05], color: 'blue' });
  put(d, 'ball', head, [1, 0, 0], [-0.04, 0, head.at[2]], { size: [0.03], color: 'silver' });

  lay(d, 'bump', 0.9, 0);
  lay(d, 'ramp', 1.8, 0);
  lay(d, 'platform', 2.5, 0, 0, [0.6, 0.9, 0.12]);
  lay(d, 'ramp', 3.2, 0, 180);
  lay(d, 'tiles', 4.2, 0);
  lay(d, 'crate', 5.1, 0.1);
  lay(d, 'football', 5.2, -0.3);
  lay(d, 'pole', 5.6, 0.5);
  lay(d, 'pole', 5.6, -0.6);
  lay(d, 'finish', 6.2, 0);
  return d;
}

function walker(): Design {
  const d = empty();
  for (const x of [0.14, 0, -0.14]) put(d, 'leg', null, LEFT, [x, 0.08, 0]);
  put(d, 'ball', null, TOP, [0, 0, 0.03], { size: [0.1], color: 'green' });
  const tail = put(d, 'hinge', null, [-1, 0, 0], [-0.17, 0, 0], { axis: 'z', angle: 35, period: 2 });
  put(d, 'cylinder', tail, [-1, 0, 0], [-0.22, 0, 0], { size: [0.02, 0.12], axis: 'x', color: 'orange' });
  lay(d, 'ramp', 1.2, 0, 0, [0.9, 1.0, 0.1]);
  lay(d, 'platform', 1.9, 0, 0, [0.5, 1.0, 0.1]);
  lay(d, 'ramp', 2.6, 0, 180, [0.9, 1.0, 0.1]);
  lay(d, 'pole', 3.4, 0.7);
  lay(d, 'pole', 3.4, -0.7);
  lay(d, 'finish', 3.6, 0);
  return d;
}

function trike(): Design {
  const d = empty();
  changeBody(d, 's');
  put(d, 'wheel', null, LEFT, [0.05, 0.07, 0], { size: [0.085] });
  put(d, 'caster', null, UNDER, [-0.1, 0, -0.03]);
  put(d, 'ball', null, TOP, [0.02, 0, 0.03], { size: [0.1], color: 'yellow' });
  lay(d, 'wall', 1.2, 0.6, 0, [1.6, 0.2]);
  lay(d, 'wall', 1.2, -0.6, 0, [1.6, 0.2]);
  lay(d, 'wall', 2.6, 0, 90, [1.2, 0.2]);
  lay(d, 'crate', 1.6, 0.2, 30);
  lay(d, 'finish', 2.3, 1.2, 90);
  return d;
}

export const STARTERS: Record<string, { title: string; make: () => Design }> = {
  rover: { title: 'Rover and course', make: rover },
  walker: { title: 'Six-legged walker and course', make: walker },
  trike: { title: 'Three-wheeler and maze', make: trike },
  empty: { title: 'Empty', make: empty },
};
