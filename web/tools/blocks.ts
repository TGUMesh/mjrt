// Writes the files that Blocks makes from designs, for models/blocks/ and the tests.
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
//
//   node web/tools/blocks.ts                    write models/blocks/<starter>.xml and .lua
//   node web/tools/blocks.ts --check            fail if they are not what Blocks makes now
//   node web/tools/blocks.ts --random 200 7     200 random designs that pass the checks (seed 7), one JSON
//                                               line each: {design, xml, lua, check, again}
//   node web/tools/blocks.ts --flat 200 7       the same, with nothing on the floor
//   node web/tools/blocks.ts --climb            every kind of robot in front of the highest ramp, step,
//                                               bump and tiles that the canvas says it climbs
//
// Needs Node.js 22.18 or newer (it runs TypeScript as it is).
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import {
  BODIES, COLORS, ITEMS, PARTS, SWING, bodyHalf, changeBody, check, clean, empty, fromXml, itemProblem, newPart,
  nextId, placePart, reach, toXml, type BodySize, type Design, type Item, type ItemKind, type Knob, type PartKind, type V3,
} from '../src/blocks/design.ts';
import { toLua } from '../src/blocks/lua.ts';
import { STARTERS } from '../src/blocks/starters.ts';
import { aim, edit, numbers, pick, slide, type Random } from './random.ts';

const dir = fileURLToPath(new URL('../../models/blocks/', import.meta.url));

const show = (d: Design, more = {}) => console.log(JSON.stringify({
  ...more, design: d, xml: toXml(d), lua: toLua(d), check: check(d), again: JSON.stringify(fromXml(toXml(d))) === JSON.stringify(d),
}));

/** Robots with nothing on them, and what they should get over: goal is how far they then are. */
function climb() {
  for (const [size, { half }] of Object.entries(BODIES)) {
    const robot = (xs: number[], kind: PartKind, radius = 0, caster = false): Design => {
      const d = empty();
      changeBody(d, size as BodySize);
      const put = (k: PartKind, face: V3, x: number, s: number[]) => {
        const { part, problem } = placePart(d, { ...newPart(k), ...(s.length ? { size: s } : {}) }, 0, 1, face, [x * half[0], 0, 0], true);
        if (problem) throw new Error(`${size} ${k}: ${problem}`);
        d.parts.push(part);
      };
      for (const x of xs) put(kind, [0, 1, 0], x, radius ? [radius] : []);
      if (caster) put('caster', [0, 0, -1], -0.85, []);
      return d;
    };
    const robots: Record<string, Design> = { '6 legs': robot([0.85, 0, -0.85], 'leg'), '8 legs': robot([0.85, 0.3, -0.3, -0.85], 'leg') };
    for (const r of [0.06, 0.085]) {
      robots[`4 wheels of ${r} m`] = robot([0.85, -0.85], 'wheel', r);
      robots[`2 wheels of ${r} m and a caster`] = robot([0.4], 'wheel', r, true);
      if (size !== 's') robots[`4 wheels of ${r} m and a caster`] = robot([0.6, -0.4], 'wheel', r, true);
    }
    for (const [name, bare] of Object.entries(robots)) {
      const can = reach(bare);
      const h = Math.tan((can.ramp * Math.PI) / 180);
      const tasks: [string, number, [ItemKind, number, number, number[]][]][] = [
        [`ramp of ${can.ramp} degrees`, 3.5, [['ramp', 1.2, 0, [1, 1.2, h]], ['platform', 2.1, 0, [0.8, 1.2, h]], ['ramp', 3, 180, [1, 1.2, h]]]],
        [`step of ${can.step} m`, 2, [['step', 1.2, 0, [1, 1.2, can.step]]]],
        [`bump of ${can.bump} m`, 2, [['bump', 1.2, 0, [1.2, can.bump]]]],
        [`tiles of ${can.tiles} m`, 2.6, [['tiles', 1.5, 0, [1.5, 1.2, can.tiles]]]],
      ];
      for (const [what, goal, items] of tasks) {
        const d = JSON.parse(JSON.stringify(bare)) as Design;
        for (const [kind, x, yaw, s] of items) d.course.push({ id: nextId(d), kind, x, y: 0, yaw, size: s });
        show(d, { name: `${size} body, ${name}: ${what}`, goal, legs: name.includes('legs') });
      }
    }
  }
}

/** A design made as on the canvas: random parts at random places, some of them then moved or changed. */
function random(r: Random, flat: boolean): Design {
  const sized = (info: { size: number[]; knobs: Knob[] }) => info.size.map((v, i) => (info.knobs[i] ? slide(r, info.knobs[i]) : v));
  const d = empty();
  changeBody(d, pick(r, Object.keys(BODIES) as BodySize[]));
  const b = bodyHalf(d);
  const put = (kind: PartKind, on: number, side: 1 | -1, face: V3, point: V3) => {
    const motion = pick(r, ['hold', 'swing'] as const);
    const [lo, hi] = SWING[motion];
    const { part, problem } = placePart(d, {
      ...newPart(kind), size: sized(PARTS[kind]), color: pick(r, Object.keys(COLORS)), axis: pick(r, ['x', 'y', 'z'] as const),
      motion, angle: Math.round(lo + r() * (hi - lo)), period: pick(r, [1.5, 2, 4]),
    }, on, side, face, point, r() < 0.7);
    if (!problem) d.parts.push(part);
  };
  const legs = r() < 0.35;
  for (const x of legs ? (b[0] > 0.2 && r() < 0.5 ? [1, 0.33, -0.33, -1] : [1, 0, -1]) : pick(r, [[1, -1], [1, 0, -1], [0.6]])) {
    put(legs ? 'leg' : 'wheel', 0, 1, [0, 1, 0], [x * (b[0] - 0.03), b[1], 0]);
  }
  if (!legs && r() < 0.5) put('caster', 0, 1, [0, 0, -1], [0.03 - b[0], 0, -b[2]]);
  for (let i = Math.floor(r() * 10); i > 0; i--) {
    const to = aim(r, d, [null, ...d.parts.filter((p) => !['wheel', 'leg', 'caster'].includes(p.kind))]);
    put(pick(r, ['box', 'cylinder', 'ball', 'hinge'] as const), to.on, to.side, to.face, to.point);
  }
  for (let i = pick(r, [0, 3, 6]); i > 0; i--) edit(r, d, pick(r, ['move', 'move', 'size', 'turn', 'body'] as const));
  for (let i = flat ? 0 : Math.floor(r() * 12); i > 0; i--) {
    const kind = pick(r, Object.keys(ITEMS) as ItemKind[]);
    const it: Item = { id: nextId(d), kind, x: pick(r, [1, 1.5, 2, 3, 4, -2]), y: pick(r, [0, 0, 1, -1.5]), yaw: pick(r, [0, 45, 90, 180]), size: sized(ITEMS[kind]) };
    if (!itemProblem(d, it)) d.course.push(it);
  }
  return d;
}

const flat = process.argv.includes('--flat');
const randomAt = process.argv.indexOf(flat ? '--flat' : '--random');
if (randomAt > 0) {
  const r = numbers(Number(process.argv[randomAt + 2] ?? 1));
  for (let found = 0, i = 0; found < Number(process.argv[randomAt + 1]) && i < 100000; i++) {
    const d = clean(random(r, flat))!;
    if (check(d).some((f) => f.level === 'stop')) continue;
    show(d);
    found++;
  }
} else if (process.argv.includes('--climb')) {
  climb();
} else {
  const same = (a: string, b: string) => a.replaceAll('\r\n', '\n') === b;
  let stale = 0;
  mkdirSync(dir, { recursive: true });
  for (const [id, { make }] of Object.entries(STARTERS)) {
    if (id === 'empty') continue;
    const d = make();
    for (const f of check(d)) console.log(`${id}: ${f.level}: ${f.text}`);
    for (const [ext, text] of [['xml', toXml(d)], ['lua', toLua(d)]] as const) {
      const path = `${dir}${id}.${ext}`;
      if (existsSync(path) && same(readFileSync(path, 'utf8'), text)) continue;
      if (process.argv.includes('--check')) {
        console.error(`models/blocks/${id}.${ext} is not what Blocks makes now: run node web/tools/blocks.ts`);
        stale++;
      } else {
        writeFileSync(path, text);
        console.log(`wrote models/blocks/${id}.${ext} (${text.length} bytes)`);
      }
    }
  }
  process.exit(stale ? 1 : 0);
}
