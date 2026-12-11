-- mjrt Playground example: swing a pendulum up with a motor too weak to lift it.
-- Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
--
-- This code runs on QNX, inside ctl_lua, once per physics tick (500 times a second).
-- control(s) gets the state, s.qpos[1] is the hinge angle (0 = down, pi = up),
-- s.qvel[1] its speed, and returns the motor command (-1 .. 1 N m).
-- Try it: change a gain and press Run, push the pendulum in the 3D view, or break
-- the code on purpose: mjrt keeps the pendulum safe whatever this code does.

local MGL = 9.81 * (0.5 * 0.5 + 0.1 * 0.25)   -- weight x lever: bob 0.5 kg at 0.5 m, rod 0.1 kg
local I = 0.5 * 0.5 ^ 2 + 0.1 * 0.5 ^ 2 / 3     -- moment of inertia about the hinge

local function wrap(a)                         -- angle to -pi .. pi
  return (a + math.pi) % (2 * math.pi) - math.pi
end

local mode = ""

function control(s)
  local q, w = s.qpos[1], s.qvel[1]
  local err = wrap(q - math.pi)                -- distance from upright
  local u, now
  if math.abs(err) < 0.35 then
    now = "balance"                            -- near the top: hold it there (PD)
    u = -8 * err - 1.5 * w
  else
    now = "swing"                              -- elsewhere: pump energy in, in step with the swing
    local energy = 0.5 * I * w * w - MGL * math.cos(q)
    u = 2.0 * (MGL - energy) * (w >= 0 and 1 or -1)
  end
  if now ~= mode then
    mode = now
    print(string.format("t=%.2f s: %s", s.t, mode))
  end
  return { math.max(-1, math.min(1, u)) }
end
