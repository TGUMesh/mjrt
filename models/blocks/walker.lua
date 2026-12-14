-- Made with Blocks, in the mjrt Playground. It runs on QNX, inside ctl_lua, 500 times a second.
-- Change the numbers (or anything else) and press Run on QNX: the robot keeps going meanwhile.
-- Drive with W A S D or the arrow keys. s.drive has what is asked for: forward and left (m/s)
-- and turn (rad/s).

drives = true                                 -- tells mjrt that this code follows s.drive

-- where each leg is mounted, which way it points (degrees), and which of two groups it steps with
local LEGS = {
  { name = "leg_1_left", x = 0.14, y = 0.085, angle = 45, phase = 0 },
  { name = "leg_1_right", x = 0.14, y = -0.085, angle = -45, phase = 0.5 },
  { name = "leg_2_left", x = 0, y = 0.085, angle = 90, phase = 0.5 },
  { name = "leg_2_right", x = 0, y = -0.085, angle = -90, phase = 0 },
  { name = "leg_3_left", x = -0.14, y = 0.085, angle = 135, phase = 0 },
  { name = "leg_3_right", x = -0.14, y = -0.085, angle = -135, phase = 0.5 },
}
local PERIOD, LIFT = 0.6, 0.045               -- seconds per step cycle, how high the feet go
local HEIGHT, REACH = 0.115, 0.16             -- of the hips over the floor, of the feet from the hips
local SPEED, TURN = 0.25, 0.4                 -- how much of the asked speed it walks
local KP, KD = 57, 1.1                        -- joint stiffness and damping
local HIP, THIGH, SHIN = 0.05, 0.1, 0.15     -- link lengths

-- hold: an angle in degrees. swing: degrees to each side, period: seconds there and back
local HINGES = {
  { name = "hinge_5", swing = 35, period = 2, kp = 2, kd = 0.0572 },
}

local FINISH = { x = 3.6, y = 0, yaw = math.rad(0), width = 0.9 }

local function clamp(v, lo, hi) return math.max(lo, math.min(hi, v)) end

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
end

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
end

local function bend(s, u, since)
  local soft = clamp(since, 0, 1)             -- ease in
  for _, h in ipairs(HINGES) do
    local want = math.rad(h.hold or h.swing * math.sin(2 * math.pi * since / h.period))
    u[h.u] = h.kp * (soft * want - s.qpos[h.q]) - h.kd * s.qvel[h.v]
  end
end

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
end

function init(model)
  for _, leg in ipairs(LEGS) do             -- three joints each: hip, lift, knee
    leg.a, leg.u = math.rad(leg.angle), model.actuator[leg.name .. "_hip"] - 1
    leg.q, leg.v = model.qpos[leg.name .. "_hip"] - 1, model.qvel[leg.name .. "_hip"] - 1
  end
  for _, h in ipairs(HINGES) do h.u, h.q, h.v = model.actuator[h.name], model.qpos[h.name], model.qvel[h.name] end
end

local start, resets = 0, -1
function control(s)
  if s.resets ~= resets then                  -- a new run
    resets = s.resets
    start = s.t
    goal = nil
    phase, go, vx, vy, vr = 0, 0, 0, 0, 0
    began, ended, before = nil, nil, nil
  end
  local u = {}
  walk(s, u, s.t - start)
  bend(s, u, s.t - start)
  clock(s)
  return u
end
