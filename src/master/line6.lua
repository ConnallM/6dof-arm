-- line6.lua : straight-line path generator for the 6DOF arm.
-- Writes paths/<name> with "x y z" or "x y z tilt az roll" lines for ik6's load.

local cfg   = dofile("arm6_config.lua")
local BASE  = cfg.BASE
local MAX_R = cfg.L1 + cfg.L2 + cfg.L3

local TARGET_STEP_DISTANCE = 0.5
local TARGET_INTERVAL      = cfg.STEP_DURATION or 0.25

print("=== 6DOF Line Path Generator ===")
print(string.format("Base: %d %d %d  |  Max reach: %d blocks", BASE.x, BASE.y, BASE.z, MAX_R))
print("")

io.write("Start (x y z): ")
local r1 = read()
local sx, sy, sz = r1:match("(-?[%d%.]+)%s+(-?[%d%.]+)%s+(-?[%d%.]+)")
if not sx then error("Bad input") end
sx, sy, sz = tonumber(sx), tonumber(sy), tonumber(sz)

io.write("End (x y z): ")
local r2 = read()
local ex, ey, ez = r2:match("(-?[%d%.]+)%s+(-?[%d%.]+)%s+(-?[%d%.]+)")
if not ex then error("Bad input") end
ex, ey, ez = tonumber(ex), tonumber(ey), tonumber(ez)

io.write("Orientation 'tilt az roll' (blank = position only): ")
local o = read()
local ftilt, faz, froll = o:match("(-?[%d%.]+)%s+(-?[%d%.]+)%s+(-?[%d%.]+)")
if ftilt then ftilt, faz, froll = tonumber(ftilt), tonumber(faz), tonumber(froll) end

local dx, dy, dz = ex - sx, ey - sy, ez - sz
local length = math.sqrt(dx*dx + dy*dy + dz*dz)
if length <= 0 then error("Start and end are the same") end

local autoSteps = math.max(2, math.floor(length / TARGET_STEP_DISTANCE + 0.5) + 1)
io.write(string.format("Steps [auto=%d]: ", autoSteps))
local stepsInput = read()
local steps = stepsInput == "" and autoSteps or tonumber(stepsInput)
if not steps or steps < 2 then error("Need at least 2 steps") end

io.write("Output filename [line6]: ")
local name = read()
if name == "" then name = "line6" end

local points = {}
local outOfReach = 0
for i = 0, steps - 1 do
    local t = i / (steps - 1)
    local px = sx + (ex - sx) * t
    local py = sy + (ey - sy) * t
    local pz = sz + (ez - sz) * t

    local dxp, dzp = px - BASE.x, pz - BASE.z
    if math.sqrt(dxp*dxp + dzp*dzp) > MAX_R then outOfReach = outOfReach + 1 end

    if ftilt then
        points[#points+1] = string.format("%.2f %.2f %.2f %.1f %.1f %.1f", px, py, pz, ftilt, faz, froll)
    else
        points[#points+1] = string.format("%.2f %.2f %.2f", px, py, pz)
    end
end

if outOfReach > 0 then
    print(string.format("WARNING: %d/%d points may be out of reach (>%d blocks from base)", outOfReach, steps, MAX_R))
end

local totalTime = steps * TARGET_INTERVAL

if not fs.exists("paths") then fs.makeDir("paths") end
local path = "paths/" .. name
local f = fs.open(path, "w")
f.writeLine(string.format("-- line6  start=%d,%d,%d  end=%d,%d,%d  steps=%d%s",
    sx, sy, sz, ex, ey, ez, steps,
    ftilt and string.format("  orient=%.0f/%.0f/%.0f", ftilt, faz, froll) or ""))
f.writeLine(string.format("-- recommended: load %s %.2f  (~%.1fs total)", name, TARGET_INTERVAL, totalTime))
for _, p in ipairs(points) do f.writeLine(p) end
f.close()

print(string.format("Saved %d points to %s", steps, path))
print(string.format("Run with:  load %s %.2f   (~%.1fs total)", name, TARGET_INTERVAL, totalTime))
