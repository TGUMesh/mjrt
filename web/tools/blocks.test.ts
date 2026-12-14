// Tests for the rules of the block canvas: where a block goes, what is refused and with which words,
// and that a design survives being changed, saved and read back. They run without a browser:
//
//   node --test web/tools/blocks.test.ts        (Node.js 22.18 or newer)
//
// Whether the robots then drive, walk and climb: tests/test_blocks.py.
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
import assert from 'node:assert/strict';
import { test } from 'node:test';
import {
  ITEMS, LIMITS, bodyHalf, changeBody, changePart, check, clean, empty, fromXml, halfOf, itemProblem, movePart, newPart, nextId,
  partProblem, placeItem, placePart, reachHint, sides, sizes, startHeight, toXml, withChildren,
  type Axis, type BodySize, type Design, type Item, type ItemKind, type Part, type PartKind, type V3,
} from '../src/blocks/design.ts';
import { toLua } from '../src/blocks/lua.ts';
import { STARTERS } from '../src/blocks/starters.ts';
import { EDITS, edit, numbers, pick } from './random.ts';

const TOP: V3 = [0, 0, 1];
const UNDER: V3 = [0, 0, -1];
const FRONT: V3 = [1, 0, 0];
const LEFT: V3 = [0, 1, 0];

type More = Partial<Omit<Part, 'id' | 'on' | 'at'>> & { on?: Part; side?: 1 | -1; pair?: boolean };

/** Point at a face and click: the part and what speaks against it. It is only added if nothing does. */
function aim(d: Design, kind: PartKind, face: V3, point: V3, { on, side = 1, pair = true, ...like }: More = {}) {
  const out = placePart(d, { ...newPart(kind), ...like }, on?.id ?? 0, side, face, point, pair);
  if (!out.problem) d.parts.push(out.part);
  return out;
}

function put(d: Design, kind: PartKind, face: V3, point: V3, more: More = {}): Part {
  const { part, problem } = aim(d, kind, face, point, more);
  assert.equal(problem, '', `${kind} at ${point}`);
  return part;
}

function lay(d: Design, kind: ItemKind, x: number, y: number, yaw = 0, size = ITEMS[kind].size): Item {
  const { item, problem } = placeItem(d, { kind, yaw, size }, x, y, true);
  assert.equal(problem, '', `${kind} at ${x} ${y}`);
  d.course.push(item);
  return item;
}

function onWheels(): Design {
  const d = empty();
  for (const x of [0.13, -0.13]) put(d, 'wheel', LEFT, [x, 0.08, 0]);
  return d;
}

function onLegs(size: BodySize = 'm'): Design {
  const d = empty();
  changeBody(d, size);
  for (const x of [1, 0, -1]) put(d, 'leg', LEFT, [x, 0.08, 0]);
  return d;
}

const says = (d: Design, level?: string) => check(d).filter((f) => !level || f.level === level).map((f) => f.text);

/** A part touches what it sits on: no gap, no overlap, and its middle is on that face, not beside it. */
function touches(d: Design, p: Part) {
  const host = d.parts.find((q) => q.id === p.on);
  const [at, half] = host ? [host.at, halfOf(host)] : [[0, 0, 0], bodyHalf(d)];
  for (const k of [0, 1, 2]) {
    const off = Math.abs(p.at[k] - at[k]);
    const gap = p.face[k] ? Math.abs(off - half[k] - halfOf(p)[k]) : off - half[k];
    assert.ok(gap < 1e-4, `${p.kind} ${p.id} does not touch what it sits on`);
  }
}

// ------------------------------------------------------------------ the robot

test('wheels and legs come in pairs, at the sides of the body, wherever on it one points', () => {
  for (const face of [LEFT, TOP, UNDER]) {
    const d = empty();
    const wheel = put(d, 'wheel', face, [0.1234, -0.03, 0.03], { pair: false });
    assert.deepEqual([wheel.mirror, wheel.on, wheel.at[0]], [true, 0, 0.12]);
    assert.ok(wheel.at[1] > bodyHalf(d)[1]);
    assert.ok(Math.abs(startHeight(d) + wheel.at[2] - wheel.size[0]) < 1e-9, 'it stands on the floor');
    assert.equal(put(empty(), 'leg', face, [0, 0, 0], { pair: false }).mirror, true);
  }
});

test('shapes snap to the middle and to a grid, as one part or as a pair', () => {
  const d = empty();
  const middle = put(d, 'box', TOP, [0.004, 0.009, 0.03]);
  assert.deepEqual([middle.at[0], middle.at[1], middle.mirror], [0, 0, false]);
  touches(d, middle);
  const pair = put(d, 'ball', TOP, [0.118, -0.051, 0.03], { size: [0.04] });
  assert.deepEqual([pair.at[0], pair.at[1], pair.mirror], [0.12, 0.05, true]);     // stored on the left side
  const one = put(d, 'ball', TOP, [-0.118, -0.051, 0.03], { size: [0.04], pair: false });
  assert.deepEqual([one.at[0], one.at[1], one.mirror], [-0.12, -0.05, false]);
});

test('what sits on a pair is a pair; what sits on a single part at the side is not', () => {
  const d = empty();
  const pair = put(d, 'box', TOP, [0.1, 0.06, 0.03], { size: [0.04, 0.04, 0.04] });
  const onRight = put(d, 'ball', TOP, [0.1, -0.06, 0.07], { on: pair, side: -1, pair: false, size: [0.04] });
  assert.deepEqual([onRight.mirror, onRight.at], [true, [0.1, 0.06, 0.09]]);
  const single = put(d, 'hinge', TOP, [-0.1, 0.06, 0.03], { pair: false });
  const onSingle = put(d, 'ball', LEFT, [-0.1, 0.085, 0.055], { on: single, size: [0.04] });
  assert.equal(onSingle.mirror, false);                  // its mirror image would hang in the air
  const middle = put(d, 'hinge', TOP, [0, 0, 0.03], { size: [] });
  const both = put(d, 'ball', LEFT, [0, 0.025, 0.055], { on: middle, size: [0.04] });
  assert.equal(both.mirror, true);                       // one on each side of the hinge
});

test('the model and the code have every part that the canvas shows, under the same names', () => {
  const d = onWheels();
  const arm = put(d, 'hinge', TOP, [0, 0, 0.03]);
  const hands = put(d, 'hinge', LEFT, [0, 0.025, 0.055], { on: put(d, 'box', TOP, [0, 0, 0.08], { on: arm, size: [0.05, 0.05, 0.05] }) });
  assert.equal(hands.mirror, true);
  const [xml, lua] = [toXml(d), toLua(d)];
  const shown = d.parts.filter((p) => p.kind === 'wheel' || p.kind === 'hinge').reduce((n, p) => n + sides(p).length, 0);
  const motors = [...xml.matchAll(/<motor name="(\w+)"/g)].map((m) => m[1]);
  assert.equal(motors.length, shown);
  assert.equal(motors.length, sizes(d).u);
  for (const name of motors) {
    assert.ok(xml.includes(`<joint name="${name}"`), name);
    assert.ok(lua.includes(`name = "${name}"`), name);
  }
});

test('parts that do not fit are refused, with the reason', () => {
  const d = onWheels();
  const hinge = put(d, 'hinge', TOP, [0, 0, 0.03]);
  const refused = (want: RegExp, kind: PartKind, face: V3, point: V3, more: More = {}) => {
    const n = d.parts.length;
    assert.match(aim(d, kind, face, point, more).problem, want);
    assert.equal(d.parts.length, n);
  };
  refused(/^It would run into the powered wheel$/, 'wheel', LEFT, [0.1, 0.08, 0]);
  refused(/^It would run into the powered hinge$/, 'box', TOP, [0.02, 0, 0.03]);
  refused(/^Put a shape between two hinges$/, 'hinge', TOP, [0, 0, 0.08], { on: hinge });
  refused(/^Nothing can go on this part$/, 'box', LEFT, [0.13, 0.124, 0], { on: d.parts[0] });
  refused(/^It would touch the floor$/, 'box', UNDER, [0, 0, -0.03], { size: [0.04, 0.04, 0.08] });
  refused(/^It would be inside the body$/, 'cylinder', [1, 0, 0], [0.025, 0, 0.04], { on: hinge, size: [0.1, 0.3], axis: 'x' });

  const part = put(d, 'ball', TOP, [-0.07, 0, 0.03]);
  assert.match(partProblem(d, { ...part, at: [0, 0, 0.9] }), /^Too far from the body$/);
  assert.match(partProblem(d, { ...part, at: [0.06, 0.01, 0.2], mirror: true }), /^Its mirror image would run into it$/);
  while (d.parts.length < LIMITS.parts) d.parts.push({ ...part, id: nextId(d), at: [-0.07, 0, 0.12 + 0.015 * d.parts.length] });
  assert.match(partProblem(d, { ...part, id: nextId(d), at: [0.5, 0.5, 0.5] }), new RegExp(`^At most ${LIMITS.parts} parts$`));
});

test('a part that changes its size stays in touch with its neighbors', () => {
  const d = onWheels();
  const box = put(d, 'box', TOP, [0, 0, 0.03]);
  const hinge = put(d, 'hinge', TOP, [0, 0, 0.08], { on: box });
  const arm = put(d, 'cylinder', TOP, [0, 0, 0.13], { on: hinge });
  const ears = put(d, 'ball', LEFT, [0, 0.02, 0.2], { on: arm, size: [0.04] });
  const all = () => [box, hinge, arm, ears].forEach((p) => touches(d, p));
  all();
  changePart(d, box.id, { size: [0.1, 0.1, 0.12] });
  all();
  changePart(d, arm.id, { size: [0.06, 0.2] });
  all();
  for (const size of ['l', 's', 'm'] as const) {
    changeBody(d, size);
    all();
    assert.ok(d.parts.filter((p) => p.kind === 'wheel').every((p) => Math.abs(startHeight(d) + p.at[2] - p.size[0]) < 1e-9));
    assert.deepEqual(says(d, 'stop'), []);
  }
});

test('a part moves with all that sits on it, into a pair and back', () => {
  const d = empty();
  const box = put(d, 'box', TOP, [0.1, 0, 0.03], { size: [0.04, 0.04, 0.04] });
  const ball = put(d, 'ball', TOP, [0.1, 0, 0.07], { on: box, size: [0.04] });
  const moveTo = (point: V3, pair: boolean) => {
    const moved = withChildren(d, box.id);
    const to = placePart({ ...d, parts: d.parts.filter((p) => !moved.includes(p)) }, box, 0, 1, TOP, point, pair);
    assert.equal(to.problem, '');
    movePart(d, box.id, to.part);
    touches(d, box);
    touches(d, ball);
    assert.deepEqual(d.parts.map((p) => partProblem(d, p)), ['', '']);
    return [box.mirror, ball.mirror, ball.at];
  };
  assert.deepEqual(moveTo([-0.1, 0.05, 0.03], true), [true, true, [-0.1, 0.05, 0.09]]);
  assert.deepEqual(moveTo([0, 0, 0.03], true), [false, false, [0, 0, 0.09]]);
  assert.deepEqual(moveTo([0, -0.05, 0.03], false), [false, false, [0, -0.05, 0.09]]);
});

test('whatever one does to a robot, its parts stay on it, and the saved design is the one on the canvas', () => {
  const r = numbers(1);
  const done = Object.fromEntries(EDITS.map((what) => [what, 0]));
  for (let robot = 0; robot < 150; robot++) {
    const d = empty();
    for (let i = 0; i < 40; i++) {
      const what = pick(r, ['put', 'move', ...EDITS] as const);
      if (!edit(r, d, what)) continue;
      done[what]++;
      for (const p of d.parts) if (!['wheel', 'leg', 'caster'].includes(p.kind)) touches(d, p);
      assert.deepEqual(clean(JSON.parse(JSON.stringify(d))), d, `robot ${robot}, step ${i}: ${what}`);
    }
    assert.deepEqual(fromXml(toXml(d)), d);
  }
  for (const what of EDITS) assert.ok(done[what] > 100, `${what}: ${done[what]} times`);
});

// ------------------------------------------------------------------ the course

test('ramps and platforms snap together, and a ramp turns to lead up to the platform', () => {
  const d = onWheels();
  const like = (kind: ItemKind, yaw = 0) => ({ kind, yaw, size: [...ITEMS[kind].size] });
  const ramp = placeItem(d, like('ramp'), 1.13, 0.04, false).item;
  assert.deepEqual([ramp.x, ramp.y, ramp.yaw], [1.1, 0, 0]);                        // alone: on the grid
  ramp.size[2] = 0.2;
  d.course.push(ramp);
  const top = placeItem(d, like('platform'), 2.02, 0.12, false);
  assert.deepEqual([top.item.x, top.item.y, top.item.size[2], top.problem], [1.9, 0, 0.2, '']);
  d.course.push(top.item);
  for (const [x, y, at] of [[2.65, 0.1, [2.7, 0, 180]], [1.95, 0.95, [1.9, 0.85, 270]], [1.9, -0.9, [1.9, -0.85, 90]]] as const) {
    const { item, problem } = placeItem(d, like('ramp'), x, y, false);
    assert.deepEqual([item.x, item.y, item.yaw, item.size[2], problem], [...at, 0.2, '']);
  }
  const asIs = placeItem(d, like('ramp'), 2.65, 0.1, true).item;                    // turned by the user: stays so
  assert.deepEqual([asIs.x, asIs.yaw, asIs.size[2]], [2.7, 0, ITEMS.ramp.size[2]]);
  const far = placeItem(d, like('ramp'), 4.02, 1.01, false).item;
  assert.deepEqual([far.x, far.y, far.yaw], [4, 1, 0]);
});

test('course blocks that do not fit are refused, with the reason', () => {
  const d = onWheels();
  lay(d, 'platform', 2, 0);
  lay(d, 'finish', 4, 0);
  const why = (kind: ItemKind, x: number, y: number, yaw = 0) => itemProblem(d, { id: nextId(d), kind, x, y, yaw, size: ITEMS[kind].size });
  assert.equal(why('ramp', 0.3, 0), 'Keep the start free: the robot stands here');
  assert.equal(why('pole', 2, 0.2), 'It would run into the platform');
  assert.equal(why('crate', 7, 5), `Stay within ${LIMITS.reach} m of the start`);
  assert.equal(why('finish', 5, 0), 'One finish gate is enough');
  assert.equal(why('crate', 4, 0), '');                                             // in the gate: fine
  lay(d, 'wall', 1, 1.5);
  assert.equal(why('wall', 1.4, 1.5, 90), '');                                      // walls meet at corners
  for (let i = 0; d.course.length < LIMITS.items; i++) lay(d, 'pole', -1 - 0.2 * (i % 20), 1 + 0.2 * Math.floor(i / 20));
  assert.equal(why('pole', 5, 3), `At most ${LIMITS.items} blocks on the floor`);
});

// ------------------------------------------------------------------ does it work as a robot?

test('designs that cannot work are stopped, in plain words', () => {
  const legs = (xs: number[]) => {
    const d = empty();
    for (const x of xs) put(d, 'leg', LEFT, [x, 0.08, 0]);
    return d;
  };
  const stops = (d: Design, want: RegExp) => assert.ok(says(d, 'stop').some((t) => want.test(t)), `${want} not in: ${says(d)}`);

  const two = empty();
  put(two, 'wheel', LEFT, [0.06, 0.08, 0]);
  stops(two, /^Two wheels tip over: add a caster ball or another pair of wheels\.$/);
  put(two, 'caster', UNDER, [-0.14, 0, -0.03]);
  assert.deepEqual(says(two, 'stop'), []);

  const front = empty();
  for (const x of [0.16, 0.03]) put(front, 'wheel', LEFT, [x, 0.08, 0]);
  put(front, 'box', TOP, [-0.1, 0, 0.03], { size: [0.12, 0.15, 0.2] });
  stops(front, /^The weight is not between the wheels: it would tip over\./);

  const mixed = legs([0.14, 0, -0.14]);
  put(mixed, 'caster', UNDER, [0, 0, -0.03]);
  stops(mixed, /^A walker needs no caster ball: remove it\.$/);
  mixed.parts[3] = { ...onWheels().parts[0], id: 4, at: [0.07, 0.4, 0] };
  stops(mixed, /^Use wheels or legs, not both\.$/);

  stops(legs([0.14, -0.14]), /^A walker needs 3 or 4 pairs of legs to stay up: this one has 2\.$/);
  stops(legs([0.07, 0, -0.07]), /^The legs are too close together: spread them along the body\.$/);
  const five = legs([0.15, 0.07, -0.01, -0.09]);
  five.parts.push({ ...five.parts[0], id: 9, at: [-0.15, 0.085, 0] });
  stops(five, /^At most 4 pairs of legs\.$/);
  const nose = legs([0.14, 0, -0.14]);
  put(nose, 'box', [1, 0, 0], [0.17, 0, 0], { size: [0.2, 0.2, 0.08] });
  stops(nose, /^The weight is not over the middle of the legs: it would tip over\.$/);
  const loaded = legs([0.14, 0, -0.14]);
  put(loaded, 'box', TOP, [0, 0, 0.03], { size: [0.3, 0.2, 0.2] });
  stops(loaded, /^Too heavy for the legs: [\d.]+ kg, they carry 6 kg in all\.$/);

  const truck = onWheels();
  put(truck, 'box', TOP, [0, 0, 0.03], { size: [0.4, 0.3, 0.3] });
  stops(truck, /^Too heavy: [\d.]+ kg, the wheels carry 15 kg in all\.$/);

  const crowded = onWheels();
  crowded.parts.push({ ...crowded.parts[0], id: nextId(crowded) });
  stops(crowded, /^Powered wheel: it would run into the powered wheel\.$/);
  crowded.course.push({ id: 50, kind: 'ramp', x: 0, y: 0, yaw: 0, size: ITEMS.ramp.size });
  stops(crowded, /^Ramp: keep the start free: the robot stands here\.$/);

  const motors = onWheels();
  for (let i = 0; i < 29; i++) motors.parts.push({ ...newPart('hinge'), id: 10 + i, on: 0, at: [0.5, 0, 0.1 + 0.01 * i] });
  stops(motors, /^Too many motors: 33, the limit is 32\.$/);
  const loose = onWheels();
  for (let i = 0; i < 8; i++) lay(loose, 'football', 2, -2 + 0.5 * i);
  stops(loose, /^Too many moving things\. Remove a few loose blocks or hinges\.$/);
  const long = onWheels();
  for (let i = 0; i < 12; i++) lay(long, 'tiles', 1.8 + 1.5 * (i % 3), -3 + 1.5 * Math.floor(i / 3), 0, [1.5, 1.5, 0.02]);
  stops(long, /^The model file is too long\. Remove a few blocks\.$/);
});

test('what may not go well is said, but does not stop', () => {
  const notes = (d: Design, want: RegExp) => {
    assert.ok(says(d, 'note').some((t) => want.test(t)), `${want} not in: ${says(d)}`);
    assert.deepEqual(says(d, 'stop'), []);
  };
  notes(empty(), /^Without wheels or legs, this robot stays where it is\.$/);
  const tall = onWheels();
  const mast = put(tall, 'cylinder', TOP, [0, 0, 0.03], { size: [0.2, 0.35] });
  assert.deepEqual(check(tall), []);
  put(tall, 'cylinder', TOP, [0, 0, 0.38], { on: mast, size: [0.2, 0.35] });
  notes(tall, /^It is tall for its wheels: it may tip over in curves and on ramps\.$/);

  const arm = (d: Design, more: More, size = [0.16, 0.25]) => {       // a heavy cylinder on a hinge, near the front
    put(d, 'cylinder', TOP, [0.08, 0, 0.08], { on: put(d, 'hinge', TOP, [0.08, 0, 0.03], { axis: 'y', ...more }), size });
    return d;
  };
  const swings = /^Its hinges move a lot of weight: it may tip over\. /;
  notes(arm(onWheels(), { motion: 'swing', angle: 56, period: 1.5 }), swings);
  notes(arm(onWheels(), { motion: 'hold', angle: 80 }), swings);
  assert.deepEqual(check(arm(onWheels(), { motion: 'swing', angle: 10, period: 4 })), []);
  assert.deepEqual(check(arm(onWheels(), { motion: 'hold', angle: -20 })), []);
  const onSmall = (angle: number) => arm(onLegs('s'), { motion: 'swing', angle, period: 1.5 }, [0.18, 0.3]);
  notes(onSmall(73), swings);
  assert.deepEqual(check(onSmall(10)), []);

  const rod = (d: Design, face: V3, axis: Axis, motion: Part['motion'], angle: number) => {       // on a hinge, pointing away from the body
    const hinge = put(d, 'hinge', face, [0, 0, 0], { axis, motion, angle });
    put(d, 'cylinder', face, hinge.at, { on: hinge, axis: face[0] ? 'x' : 'y', size: [0.04, 0.2] });
    return d;
  };
  const floor = /^A hinge pushes something into the floor: that may lift the robot or turn it over\. /;
  notes(rod(onWheels(), LEFT, 'x', 'swing', 30), floor);
  notes(rod(onWheels(), LEFT, 'x', 'hold', -20), floor);                  // it only gets there at the very end
  notes(rod(onLegs(), FRONT, 'y', 'hold', 40), floor);
  for (const fine of [
    rod(onWheels(), LEFT, 'x', 'swing', 15), rod(onWheels(), LEFT, 'x', 'hold', -15), rod(onWheels(), LEFT, 'x', 'hold', 90),
    rod(onWheels(), LEFT, 'z', 'swing', 40), rod(onLegs(), FRONT, 'y', 'hold', 25), rod(onLegs(), FRONT, 'y', 'hold', -90),
  ]) assert.deepEqual(check(fine), []);
  assert.equal(says(rod(empty(), LEFT, 'x', 'swing', 90)).length, 1);     // it can't turn over: it lies on the floor

  const d = onWheels();
  assert.deepEqual(check(d), []);
  assert.equal(reachHint(d, 'ramp'), 'Your robot climbs up to 24°.');
  assert.equal(reachHint(d, 'step'), 'Your robot climbs up to 6 cm.');
  assert.equal(reachHint(d, 'wall'), '');
  assert.equal(reachHint(empty(), 'ramp'), '');
  lay(d, 'ramp', 1.2, 0, 0, [0.5, 0.9, 0.3]);
  notes(d, /^Ramp: 31° is steep for this robot\. It climbs up to 24°\.$/);
  lay(d, 'step', 2.4, 0, 0, [0.3, 0.9, 0.08]);
  notes(d, /^Step: 8 cm is high for this robot\. It climbs up to 6 cm\.$/);
});

// ------------------------------------------------------------------ saving and reading back

test('the designs to start from are fine, and read back from their model files', () => {
  for (const [id, { make }] of Object.entries(STARTERS)) {
    const d = make();
    assert.deepEqual(says(d, 'stop'), [], id);
    const back = fromXml(toXml(d))!;
    assert.deepEqual(back, d, id);
    // character by character: that is how the canvas tells its own files from edited ones
    assert.equal(toXml(back), toXml(d), id);
    assert.equal(toLua(back), toLua(d), id);
    assert.equal(/\bdrives = true\b/.test(toLua(d)), id !== 'empty', id);
  }
});

test('a model that Blocks did not make, or a broken first line, is not a design', () => {
  for (const xml of ['', '<mujoco/>', '<!-- a comment -->\n<mujoco/>', '<!-- blocks: {oops} -->\n', '<!-- blocks: {"v":2} -->\n', '<!-- blocks: null -->\n']) {
    assert.equal(fromXml(xml), null, xml);
  }
});

test('a design from outside only brings what fits', () => {
  for (const raw of [null, 3, 'x', [], {}, { v: 1 }, { v: 1, parts: {}, course: [] }]) assert.equal(clean(raw), null);
  for (const size of ['huge', 'toString', 5, null]) {
    assert.equal(clean({ v: 1, body: { size, color: 'blue' }, parts: [], course: [] })!.body.size, 'm');
  }
  const d = clean({
    v: 1, body: { size: 'huge', color: 'url(x)' },
    parts: [
      { id: 1, kind: 'box', on: 0, at: [0, 0, 9], size: [5, 'a', 0.05], color: '"><script>', axis: 'q', face: [1, 1, 0], angle: 1e9 },
      { id: 1, kind: 'ball', on: 0, at: [0, 0, 0] },                                   // the same id
      { id: 2, kind: 'ball', on: 7, at: [0, 0, 0] },                                   // on nothing
      { id: 3, kind: 'rocket', on: 0, at: [0, 0, 0] }, null,
      { id: 4, kind: 'wheel', on: 1, at: [0.1, 0.1, 0], mirror: false },
      { id: 5, kind: 'ball', on: 1, at: [0, 0.02, 0.2], mirror: true },
    ],
    course: [{ id: 5, kind: 'wall', x: 1, y: 1 }, { id: 8, kind: 'wall', x: 99, y: 'b', yaw: 30, size: [0.8] }, { id: 9, kind: 'constructor' }],
  })!;
  assert.deepEqual(d.body, { size: 'm', color: 'graphite' });
  assert.deepEqual(d.parts.map((p) => [p.id, p.on, p.mirror]), [[1, 0, false], [4, 0, true], [5, 1, true]]);
  assert.deepEqual([d.parts[0].at, d.parts[0].size, d.parts[0].color, d.parts[0].axis, d.parts[0].face], [[0, 0, 1], [0.4, 0.08, 0.05], 'silver', 'z', [0, 0, 1]]);
  assert.deepEqual(d.course, [{ id: 8, kind: 'wall', x: LIMITS.reach, y: 0, yaw: 30, size: [0.8, 0.2] }]);
  assert.doesNotMatch(toXml(d) + toLua(d), /script|url|undefined|NaN/);
});
