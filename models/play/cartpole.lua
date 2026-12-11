-- mjrt Playground example: balance the cart-pole with a linear (LQR) controller.
-- Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
--
-- Runs on QNX, inside ctl_lua, 500 times a second. State: cart position and pole
-- angle (0 = upright), and their speeds. The gains come from an LQR design on
-- MuJoCo's own linearization of this model (mjd_transitionFD) around upright.
-- Push the pole in the 3D view: up to a point, it catches it. Too far, and it
-- falls: try adding a swing-up (see pendulum.lua) to bring it back.

local K = { 0.692, 7.004, 1.043, 1.617 }      -- x, angle, x speed, angle speed

function control(s)
  local x, a = s.qpos[1], s.qpos[2]
  local v, w = s.qvel[1], s.qvel[2]
  local u = K[1] * x + K[2] * a + K[3] * v + K[4] * w
  return { math.max(-1, math.min(1, u)) }
end
