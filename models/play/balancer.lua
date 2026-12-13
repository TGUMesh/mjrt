-- mjrt Playground example: keep a two-wheeled robot upright, rolling gently back and forth.
-- Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
--
-- Runs on QNX, inside ctl_lua, 500 times a second. To go forward, it has to lean forward
-- first, so the wheels start the "wrong" way. The four gains that trade position against
-- balance come from an LQR design on this model, stepped with MuJoCo around upright.
-- Push it in the 3D view, or set DRIVE = 0 and press Run: it holds its place.

local DRIVE, PERIOD = 0.3, 8                  -- metres each way, seconds there and back
local K = { 0.753, 2.739, 0.835, 0.544 }      -- position, lean, speed, lean rate
local K_TURN, D_TURN = 0.3, 0.05              -- keep facing +x

local function clamp(v, limit) return math.max(-limit, math.min(limit, v)) end

local state = ""

function control(s)
  local q, v = s.qpos, s.qvel                 -- 1-3: position, 4-7: orientation (w x y z)
  local w, x, y, z = q[4], q[5], q[6], q[7]
  local lean = math.atan(2 * (w * y - z * x), 1 - 2 * (x * x + y * y))
  local heading = math.atan(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

  local now = math.abs(lean) < 0.7 and "balancing" or "fallen: press Reset"
  if now ~= state then
    state = now
    print(string.format("t=%.2f s: %s", s.t, state))
  end
  if state ~= "balancing" then return { 0, 0 } end

  local target = DRIVE * math.sin(2 * math.pi * s.t / PERIOD)
  local drive = K[1] * clamp(q[1] - target, 0.5) + K[2] * lean + K[3] * v[1] + K[4] * v[5]
  local turn = K_TURN * heading + D_TURN * v[6]
  return { clamp(drive + turn, 2), clamp(drive - turn, 2) }   -- left, right wheel, N m
end
