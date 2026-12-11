-- mjrt Playground example: a two-link arm drawing a circle.
-- Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
--
-- Runs on QNX, inside ctl_lua, 500 times a second. Each tick it picks the point on
-- the circle for this moment, solves the arm's inverse kinematics for the two joint
-- angles, and drives the joints there: PD feedback plus the torque that holds the
-- arm up against gravity. Change the circle, the speed or the gains and press Run.

local L1, L2, G = 0.4, 0.35, 9.81
local M_ELBOW, M_WRIST = 0.645, 0.32          -- masses carried at the elbow and the wrist
local CX, CZ, R, PERIOD = 0.45, 0.05, 0.18, 4 -- circle centre (from the shoulder), radius, seconds

local SHOULDER, ELBOW                         -- indices, looked up by name in init()

function init(model)
  SHOULDER = model.qpos.shoulder
  ELBOW = model.qpos.elbow
  print(string.format("arm: %d joints, %d motors", model.nq, model.nu))
end

local function wrap(a) return (a + math.pi) % (2 * math.pi) - math.pi end

function control(s)
  local t = s.t
  local r = R * math.min(1, t / 2)            -- grow the circle over the first 2 s
  local x = CX + r * math.cos(2 * math.pi * t / PERIOD)
  local z = CZ + r * math.sin(2 * math.pi * t / PERIOD)

  -- inverse kinematics (elbow down)
  local c2 = (x * x + z * z - L1 * L1 - L2 * L2) / (2 * L1 * L2)
  c2 = math.max(-1, math.min(1, c2))
  local q2d = -math.acos(c2)
  local q1d = math.atan(z, x) - math.atan(L2 * math.sin(q2d), L1 + L2 * math.cos(q2d))

  local q1, q2 = s.qpos[SHOULDER], s.qpos[ELBOW]
  local w1, w2 = s.qvel[SHOULDER], s.qvel[ELBOW]

  -- gravity: torque each joint needs to hold the masses beyond it
  local c1, c12 = math.cos(q1), math.cos(q1 + q2)
  local g2 = M_WRIST * G * L2 * c12
  local g1 = M_ELBOW * G * L1 * c1 + M_WRIST * G * (L1 * c1 + L2 * c12)

  return {
    g1 + 60 * wrap(q1d - q1) - 6 * w1,
    g2 + 40 * wrap(q2d - q2) - 4 * w2,
  }
end
