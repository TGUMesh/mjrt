-- mjrt Playground example: a six-legged robot that stands up and walks.
-- Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
--
-- Runs on QNX, inside ctl_lua, 500 times a second. The legs take turns in two groups of
-- three (a tripod gait), so three feet are always on the floor. Each tick, every foot gets
-- a target point, inverse kinematics turns it into three joint angles, and PD control
-- drives the joints there. Change the gait below and press Run while it walks.

local STRIDE, PERIOD = 0.08, 0.8              -- metres per step, seconds per cycle
local HEIGHT, LIFT, REACH = 0.10, 0.035, 0.16 -- body height, foot lift, foot distance from the hip
local KP, KD = 40, 0.8                        -- joint stiffness and damping
local HIP, THIGH, SHIN = 0.05, 0.10, 0.15     -- link lengths (hexapod.xml)

-- mount angle on the body, side (1 = left), and which tripod the leg belongs to
local LEGS = {
  { name = "LF", angle = 45, side = 1, phase = 0 },    { name = "LM", angle = 90, side = 1, phase = 0.5 },
  { name = "LR", angle = 135, side = 1, phase = 0 },   { name = "RF", angle = -45, side = -1, phase = 0.5 },
  { name = "RM", angle = -90, side = -1, phase = 0 },  { name = "RR", angle = -135, side = -1, phase = 0.5 },
}

function init(model)
  for i, leg in ipairs(LEGS) do
    leg.a = math.rad(leg.angle)
    leg.q = model.qpos[leg.name .. "_yaw"]    -- the leg's first joint; lift and knee follow it
    leg.v = model.qvel[leg.name .. "_yaw"]    -- (a free body has 7 positions but 6 speeds)
    leg.u = 3 * (i - 1)
  end
  print(string.format("hexapod: %d legs, %d motors", #LEGS, model.nu))
end

local function clamp(v, lo, hi) return math.max(lo, math.min(hi, v)) end

-- where a foot is in its cycle: forward offset (-0.5 .. 0.5 of a stride) and lift (0 .. 1)
local function gait(p)
  if p < 0.5 then return 0.5 - 2 * p, 0 end   -- on the floor: pushes backwards
  local w = math.pi * (2 * p - 1)             -- in the air: swings forward
  return -0.5 * math.cos(w), math.sin(w)
end

local start, resets = 0, -1                   -- when this run began

function control(s)
  if s.resets ~= resets then start, resets = s.t, s.resets end
  local t = s.t - start
  local up = clamp(t, 0, 1)                   -- first second: stand up
  local go = clamp(t - 1.2, 0, 1)             -- then ease into walking

  -- steer back to heading 0 by stepping further on one side
  local w, x, y, z = s.qpos[4], s.qpos[5], s.qpos[6], s.qpos[7]
  local heading = math.atan(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
  local steer = clamp(1.5 * heading, -0.6, 0.6)

  local u = {}
  for _, leg in ipairs(LEGS) do
    local forward, lift = gait((t / PERIOD + leg.phase) % 1)
    local fx = REACH * math.cos(leg.a) + STRIDE * go * (1 + leg.side * steer) * forward
    local fy = REACH * math.sin(leg.a)
    local fz = -(0.02 + (HEIGHT - 0.02) * up) + LIFT * go * lift

    -- inverse kinematics: turn the hip to the foot, then bend thigh and shin (knee up)
    local yaw = (math.atan(fy, fx) - leg.a + math.pi) % (2 * math.pi) - math.pi
    local r = math.sqrt(fx * fx + fy * fy) - HIP
    local c = clamp((r * r + fz * fz - THIGH ^ 2 - SHIN ^ 2) / (2 * THIGH * SHIN), -1, 1)
    local knee = -math.acos(c)
    local thigh = math.atan(fz, r) - math.atan(SHIN * math.sin(knee), THIGH + SHIN * math.cos(knee))

    for j, goal in ipairs({ yaw, thigh, knee }) do
      local k = leg.q + j - 1
      u[leg.u + j] = clamp(KP * (goal - s.qpos[k]) - KD * s.qvel[leg.v + j - 1], -5, 5)
    end
  end
  return u
end
