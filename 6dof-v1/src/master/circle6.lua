-- circle6.lua : circle path generator for the 6DOF arm.
-- Writes paths/<name> with lines "x y z" or "x y z tilt az roll" for ik6's load.
-- Orientation modes: none (3-col), fixed, in (tool aimed at center), out.

local cfg   = dofile("arm6_config.lua")
local BASE  = cfg.BASE
local MAX_R = cfg.L1 + cfg.L2 + cfg.L3

local TARGET_STEP_DISTANCE = 0.5
local TARGET_INTERVAL      = cfg.STEP_DURATION or 0.25

local function azOf(dx, dz) return math.deg(math.atan2(-dx, -dz)) end

print("=== 6DOF Circle Path Generator ===")
print(string.format("Base: %d %d %d  |  Max reach: %d blocks", BASE.x, BASE.y, BASE.z, MAX_R))
print("")

io.write("Center (x y z): ")
local raw = read()
local cx, cy, cz = raw:match("(-?[%d%.]+)%s+(-?[%d%.]+)%s+(-?[%d%.]+)")
if not cx then error("Bad input") end
cx, cy, cz = tonumber(cx), tonumber(cy), tonumber(cz)

io.write("Radius (blocks): ")
local radius = tonumber(read())
if not radius or radius <= 0 then error("Invalid radius") end

io.write("Plane (xz / xy / zy) [xz]: ")
local plane = read()
if plane == "" then plane = "xz" end
if plane ~= "xz" and plane ~= "xy" and plane ~= "zy" then error("Plane must be xz, xy, or zy") end

io.write("Orientation (none / fixed / in / out) [in]: ")
local omode = read()
if omode == "" then omode = "in" end
if omode ~= "none" and omode ~= "fixed" and omode ~= "in" and omode ~= "out" then
    error("Orientation must be none, fixed, in, or out")
end

local ftilt, faz, froll = 120, 0, 0
if omode == "fixed" then
    io.write("tilt az roll (deg): ")
    local o = read()
    local t, a, r = o:match("(-?[%d%.]+)%s+(-?[%d%.]+)%s+(-?[%d%.]+)")
    if not t then error("Bad orientation") end
    ftilt, faz, froll = tonumber(t), tonumber(a), tonumber(r)
elseif omode == "in" or omode == "out" then
    io.write("tilt (deg, 90=flat) [120]: ")
    local t = read()
    if t ~= "" then ftilt = tonumber(t) or 120 end
end

local circumference = 2 * math.pi * radius
local autoSteps = math.max(8, math.floor(circumference / TARGET_STEP_DISTANCE + 0.5))
io.write(string.format("Steps [auto=%d]: ", autoSteps))
local stepsInput = read()
local steps = stepsInput == "" and autoSteps or tonumber(stepsInput)
if not steps or steps < 3 then error("Need at least 3 steps") end

io.write("Output filename [circle6]: ")
local name = read()
if name == "" then name = "circle6" end

local points = {}
local outOfReach = 0
for i = 0, steps - 1 do
    local t = (2 * math.pi * i) / steps
    local cosT, sinT = math.cos(t), math.sin(t)
    local px, py, pz
    if plane == "xz" then
        px, py, pz = cx + radius * cosT, cy, cz + radius * sinT
    elseif plane == "xy" then
        px, py, pz = cx + radius * cosT, cy + radius * sinT, cz
    else -- zy
        px, py, pz = cx, cy + radius * sinT, cz + radius * cosT
    end

    local dx, dz = px - BASE.x, pz - BASE.z
    if math.sqrt(dx*dx + dz*dz) > MAX_R then outOfReach = outOfReach + 1 end

    if omode == "none" then
        points[#points+1] = string.format("%.2f %.2f %.2f", px, py, pz)
    else
        local az = faz
        if omode == "in" then
            az = azOf(cx - px, cz - pz)
        elseif omode == "out" then
            az = azOf(px - cx, pz - cz)
        end
        points[#points+1] = string.format("%.2f %.2f %.2f %.1f %.1f %.1f", px, py, pz, ftilt, az, froll)
    end
end

if outOfReach > 0 then
    print(string.format("WARNING: %d/%d points may be out of reach (>%d blocks from base)", outOfReach, steps, MAX_R))
end

local totalTime = steps * TARGET_INTERVAL

if not fs.exists("paths") then fs.makeDir("paths") end
local path = "paths/" .. name
local f = fs.open(path, "w")
f.writeLine(string.format("-- circle6  plane=%s  center=%d,%d,%d  r=%d  steps=%d  orient=%s",
    plane, cx, cy, cz, radius, steps, omode))
f.writeLine(string.format("-- recommended: load %s %.2f  (~%.1fs total)", name, TARGET_INTERVAL, totalTime))
for _, p in ipairs(points) do f.writeLine(p) end
f.close()

print(string.format("Saved %d points to %s", steps, path))
print(string.format("Run with:  load %s %.2f   (~%.1fs total)", name, TARGET_INTERVAL, totalTime))
