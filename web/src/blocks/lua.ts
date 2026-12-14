// Blocks: the controller for a design, as Lua code that people can read and change.
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
//
// The code is put together from the parts the robot has: wheels, legs (the tripod gait of
// models/play/hexapod.lua), hinges, and the clock for the finish gate.
import { LEG, count, hingeLoad, legs, motorTorque, partName, sides, weigh, type Design } from './design.ts';

const n = (v: number, digits = 3) => String(Number(v.toFixed(digits)) + 0);

export function toLua(d: Design): string {
  const wheels = d.parts.filter((p) => p.kind === 'wheel');
  const hinges = d.parts.filter((p) => p.kind === 'hinge');
  const walker = count(d, 'leg') > 0;
  const drives = wheels.length > 0 || walker;
  const finish = d.course.find((it) => it.kind === 'finish');
  const { mass } = weigh(d);
  const out: string[] = [];
  const add = (text: string) => out.push(text.replace(/^\n/, '').trimEnd(), '');

  add(`
-- Made with Blocks, in the mjrt Playground. It runs on QNX, inside ctl_lua, 500 times a second.
-- Change the numbers (or anything else) and press Run on QNX: the robot keeps going meanwhile.${drives ? `
-- Drive with W A S D or the arrow keys. s.drive has what is asked for: forward and left (m/s)
-- and turn (rad/s).

drives = true                                 -- tells mjrt that this code follows s.drive` : ''}`);

  if (wheels.length) {
    const rows = wheels.flatMap((p) => sides(p).map((s) =>
      `  { name = "${partName(p, s)}", radius = ${n(p.size[0])}, left = ${n(s * p.at[1])} },`));
    add(`
local WHEELS = {                              -- left: metres from the middle, negative on the right
${rows.join('\n')}
}
local ACCEL = 2.0                             -- how fast the speed may change, m/s per second
local GRIP = ${n(clamp(0.12 * mass, 0.2, 1.6))}                            -- motor torque per rad/s a wheel is too slow, N m
local TORQUE = ${n(motorTorque(d, wheels[0]))}                           -- the most a wheel motor gives, N m`);
  }
  if (walker) {
    const all = legs(d);
    const rows = all.flatMap(({ part, angle }, i) => [1, -1].map((s) =>
      `  { name = "${partName(part, s)}", x = ${n(part.at[0])}, y = ${n(s * part.at[1])}, angle = ${s * angle}, phase = ${(i + (s > 0 ? 0 : 1)) % 2 ? '0.5' : '0'} },`));
    add(`
-- where each leg is mounted, which way it points (degrees), and which of two groups it steps with
local LEGS = {
${rows.join('\n')}
}
local PERIOD, LIFT = 0.6, 0.045               -- seconds per step cycle, how high the feet go
local HEIGHT, REACH = ${n(LEG.height)}, ${n(LEG.reach)}             -- of the hips over the floor, of the feet from the hips
local SPEED, TURN = 0.25, 0.4                 -- how much of the asked speed it walks
local KP, KD = ${n(clamp(16 * mass, 40, 90), 0)}, ${n(clamp(0.32 * mass, 0.8, 1.6), 1)}                        -- joint stiffness and damping
local HIP, THIGH, SHIN = ${n(LEG.hip)}, ${n(LEG.thigh)}, ${n(LEG.shin)}     -- link lengths`);
  }
  if (hinges.length) {
    const rows = hinges.flatMap((p) => {
      const load = hingeLoad(d, p);
      const kp = Math.max(2, 900 * load.inertia);
      const kd = 2 * 0.8 * Math.sqrt(kp * load.inertia);
      return sides(p).map((s) => `  { name = "${partName(p, s)}", ${p.motion === 'swing' ? `swing = ${n(p.angle, 0)}, period = ${n(p.period, 1)}` : `hold = ${n(p.angle, 0)}`}, kp = ${n(kp)}, kd = ${n(kd, 4)} },`);
    });
    add(`
-- hold: an angle in degrees. swing: degrees to each side, period: seconds there and back
local HINGES = {
${rows.join('\n')}
}`);
  }
  if (finish) {
    add(`
local FINISH = { x = ${n(finish.x)}, y = ${n(finish.y)}, yaw = math.rad(${n(finish.yaw, 0)}), width = ${n(finish.size[0])} }`);
  }

  add(`
local function clamp(v, lo, hi) return math.max(lo, math.min(hi, v)) end`);
  if (drives) {
    add(`
-- Where the robot is heading, and the turn that keeps it there while nobody steers.
local goal
local function steer(s, moving)
  local w, x, y, z = s.qpos[4], s.qpos[5], s.qpos[6], s.qpos[7]
  local heading = math.atan(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
  if s.drive[3] ~= 0 or not moving or not goal then
    goal = heading + 0.15 * s.qvel[6]         -- it turns on a little after the key is up
    return s.drive[3]
  end
  local off = (goal - heading + math.pi) % (2 * math.pi) - math.pi
  return clamp(2 * off, -0.6, 0.6)
end`);
  }
  if (wheels.length) {
    add(`
-- Every wheel gets the speed that its place on the robot needs.
local speed, turn = 0, 0
local function roll(s, u)
  local most = ACCEL * s.dt
  local w, x, y, z = s.qpos[4], s.qpos[5], s.qpos[6], s.qpos[7]
  local nose = math.deg(math.asin(clamp(2 * (x * z - w * y), -1, 1)))     -- up: positive
  local ask = s.drive[1]
  if ask * nose > 0 then ask = ask * clamp((40 - math.abs(nose)) / 12, -0.5, 1) end   -- don't flip over
  speed = speed + clamp(ask - speed, -most, most)
  local want = steer(s, math.abs(speed) > 0.05)
  turn = turn + clamp(want - turn, -4 * most, 4 * most)
  -- wheels slip sideways in a turn, so the robot turns less than they roll: ask for more
  local more = clamp(turn + 2.5 * (turn - s.qvel[6]), -6, 6)
  for _, wheel in ipairs(WHEELS) do
    local rate = (speed - more * wheel.left) / wheel.radius
    u[wheel.u] = clamp(GRIP * (rate - s.qvel[wheel.v]), -TORQUE, TORQUE)
  end
end`);
  }
  if (walker) {
    add(`
-- Where a foot is in its cycle: along its step (-0.5 .. 0.5) and up (0 .. 1).
local function gait(p)
  if p < 0.5 then return 0.5 - 2 * p, 0 end   -- on the floor: pushes backwards
  local a = math.pi * (2 * p - 1)             -- in the air: swings forward
  return -0.5 * math.cos(a), math.sin(a)
end

-- Inverse kinematics: the joint angles that put a foot at (x, y, z) from its hip.
local function reach(leg, x, y, z)
  local hip = (math.atan(y, x) - leg.a + math.pi) % (2 * math.pi) - math.pi
  local r = math.sqrt(x * x + y * y) - HIP
  local c = clamp((r * r + z * z - THIGH ^ 2 - SHIN ^ 2) / (2 * THIGH * SHIN), -1, 1)
  local knee = -math.acos(c)
  return hip, math.atan(z, r) - math.atan(SHIN * math.sin(knee), THIGH + SHIN * math.cos(knee)), knee
end

local phase, go, vx, vy, vr = 0, 0, 0, 0, 0
local function walk(s, u, since)
  local up = clamp(since / 1.2, 0, 1)         -- first it stands up
  local moving = up == 1 and (s.drive[1] ~= 0 or s.drive[2] ~= 0 or s.drive[3] ~= 0)
  local ease = 3 * s.dt                       -- then it changes its speed smoothly
  go = clamp(go + (moving and ease or -ease), 0, 1)
  if moving then
    vx = vx + clamp(SPEED * s.drive[1] - vx, -ease, ease)
    vy = vy + clamp(SPEED * s.drive[2] - vy, -ease, ease)
    local want = s.drive[3] ~= 0 and TURN * s.drive[3] or 0.6 * steer(s, true)
    vr = vr + clamp(want - vr, -ease, ease)
  end
  if s.drive[3] ~= 0 or not moving then steer(s, false) end   -- remember where it looks now
  if go == 0 then phase, vx, vy, vr = 0, 0, 0, 0 end
  phase = (phase + s.dt / PERIOD) % 1

  for _, leg in ipairs(LEGS) do
    local fx, fy = REACH * math.cos(leg.a), REACH * math.sin(leg.a)
    local along, lift = gait((phase + leg.phase) % 1)
    -- each foot goes against the way the floor under it should move
    local step = go * along * PERIOD / 2
    local sx = clamp(step * (vx - vr * (leg.y + fy)), -0.05, 0.05)
    local sy = clamp(step * (vy + vr * (leg.x + fx)), -0.05, 0.05)
    local z = -(0.07 + (HEIGHT - 0.07) * up) + LIFT * go * lift
    local q = { reach(leg, fx + sx, fy + sy, z) }
    for j = 1, 3 do
      u[leg.u + j] = clamp(KP * (q[j] - s.qpos[leg.q + j]) - KD * s.qvel[leg.v + j], -5, 5)
    end
  end
end`);
  }
  if (hinges.length) {
    add(`
local function bend(s, u, since)
  local soft = clamp(since, 0, 1)             -- ease in
  for _, h in ipairs(HINGES) do
    local want = math.rad(h.hold or h.swing * math.sin(2 * math.pi * since / h.period))
    u[h.u] = h.kp * (soft * want - s.qpos[h.q]) - h.kd * s.qvel[h.v]
  end
end`);
  }
  if (finish) {
    add(`
-- The clock starts with the first move and stops in the gate.
local began, ended, before
local function clock(s)
  local dx, dy = s.qpos[1] - FINISH.x, s.qpos[2] - FINISH.y
  local c, r = math.cos(FINISH.yaw), math.sin(FINISH.yaw)
  local along, across = c * dx + r * dy, c * dy - r * dx
  if not began and (s.drive[1] ~= 0 or s.drive[2] ~= 0 or s.drive[3] ~= 0) then began = s.t end
  if began and not ended and before and before * along <= 0 and math.abs(across) < FINISH.width / 2 then
    ended = s.t
    print(string.format("Finished in %.1f s", ended - began))
  end
  before = along
end`);
  }

  const setup: string[] = [];
  if (wheels.length) setup.push('  for _, w in ipairs(WHEELS) do w.u, w.v = model.actuator[w.name], model.qvel[w.name] end');
  if (walker) {
    setup.push(
      '  for _, leg in ipairs(LEGS) do             -- three joints each: hip, lift, knee',
      '    leg.a, leg.u = math.rad(leg.angle), model.actuator[leg.name .. "_hip"] - 1',
      '    leg.q, leg.v = model.qpos[leg.name .. "_hip"] - 1, model.qvel[leg.name .. "_hip"] - 1',
      '  end',
    );
  }
  if (hinges.length) setup.push('  for _, h in ipairs(HINGES) do h.u, h.q, h.v = model.actuator[h.name], model.qpos[h.name], model.qvel[h.name] end');
  if (setup.length) add(`\nfunction init(model)\n${setup.join('\n')}\nend`);

  const reset: string[] = [];
  if (drives) reset.push('goal = nil');
  if (wheels.length) reset.push('speed, turn = 0, 0');
  if (walker) reset.push('phase, go, vx, vy, vr = 0, 0, 0, 0, 0');
  if (finish) reset.push('began, ended, before = nil, nil, nil');
  const timed = walker || hinges.length > 0;
  if (timed || reset.length) {
    add(`
local ${timed ? 'start, ' : ''}resets = ${timed ? '0, ' : ''}-1
function control(s)
  if s.resets ~= resets then                  -- a new run
    resets = s.resets${timed ? '\n    start = s.t' : ''}${reset.map((r) => `\n    ${r}`).join('')}
  end
  local u = {}${wheels.length ? '\n  roll(s, u)' : ''}${walker ? '\n  walk(s, u, s.t - start)' : ''}${hinges.length ? '\n  bend(s, u, s.t - start)' : ''}${finish ? '\n  clock(s)' : ''}
  return u
end`);
  } else {
    add('\nfunction control(s)\n  return {}                                   -- no motors: nothing to do\nend');
  }
  return `${out.join('\n').trimEnd()}\n`;
}

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v));
}
