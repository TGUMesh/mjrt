-- Made with Blocks, in the mjrt Playground. It runs on QNX, inside ctl_lua, 500 times a second.
-- Change the numbers (or anything else) and press Run on QNX: the robot keeps going meanwhile.
-- Drive with W A S D or the arrow keys. s.drive has what is asked for: forward and left (m/s)
-- and turn (rad/s).

drives = true                                 -- tells mjrt that this code follows s.drive

local WHEELS = {                              -- left: metres from the middle, negative on the right
  { name = "wheel_1_left", radius = 0.06, left = 0.106 },
  { name = "wheel_1_right", radius = 0.06, left = -0.106 },
  { name = "wheel_2_left", radius = 0.06, left = 0.106 },
  { name = "wheel_2_right", radius = 0.06, left = -0.106 },
}
local ACCEL = 2.0                             -- how fast the speed may change, m/s per second
local GRIP = 0.393                            -- motor torque per rad/s a wheel is too slow, N m
local TORQUE = 0.77                           -- the most a wheel motor gives, N m

-- hold: an angle in degrees. swing: degrees to each side, period: seconds there and back
local HINGES = {
  { name = "hinge_5", swing = 50, period = 4, kp = 2, kd = 0.0669 },
}

local FINISH = { x = 6.2, y = 0, yaw = math.rad(0), width = 0.9 }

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
  for _, w in ipairs(WHEELS) do w.u, w.v = model.actuator[w.name], model.qvel[w.name] end
  for _, h in ipairs(HINGES) do h.u, h.q, h.v = model.actuator[h.name], model.qpos[h.name], model.qvel[h.name] end
end

local start, resets = 0, -1
function control(s)
  if s.resets ~= resets then                  -- a new run
    resets = s.resets
    start = s.t
    goal = nil
    speed, turn = 0, 0
    began, ended, before = nil, nil, nil
  end
  local u = {}
  roll(s, u)
  bend(s, u, s.t - start)
  clock(s)
  return u
end
