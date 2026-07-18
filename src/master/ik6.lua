-- ik6.lua : interactive 6DOF IK master terminal (computer 57).
-- Targets are world coordinates; orientation is (tilt, az, roll) in degrees:
--   tilt 0 = tool straight up, 90 = horizontal, 180 = straight down
--   az   0 faces -Z, +90 faces -X (same heading convention as the 3DOF arm)
--   roll = spin about the tool axis

local arm = dofile("arm6.lua")

if not arm.openModem() then error("No wireless modem found!") end
if arm.initSpeaker() then print("Speaker found.") else print("No speaker (sound disabled).") end

arm.waitAllOnline()

if not arm.loadCfg() then
    print("No config found. Ensure arm is physically at home (straight up), then press Enter.")
    read()
    arm.applyCfg(dofile("calibrate.lua")())
end

local elbow = "high"

print("=== 6DOF IK Master Controller ===")
print(string.format("L1=%.1f  L2=%.1f  L3=%.1f  BaseH=%.1f", arm.L1, arm.L2, arm.L3, arm.BASE_H))

local function help()
    print("Commands:")
    print("  x y z                position only (wrist straight)")
    print("  x y z tilt az roll   full pose (tilt 0=up 90=flat 180=down)")
    print("  orient tilt az roll  re-aim tool, tip stays put")
    print("  j<n> <angle>         jog one joint, e.g. j5 45")
    print("  fk                   show current tip pose")
    print("  elbow high|low       elbow branch (now: " .. elbow .. ")")
    print("  load <name> [secs]   run path file from paths/")
    print("  zero | home | reset | check | recalibrate | help")
end

-- Limits-check, countdown, move, chime. Assumes syncAngles already ran
-- (the solve needs fresh angles for wrist branch selection anyway).
local function execute(j, warn)
    if warn then print("  WARNING: " .. warn) end
    print(string.format("  J1=%.1f J2=%.1f J3=%.1f J4=%.1f J5=%.1f J6=%.1f",
        j[1], j[2], j[3], j[4], j[5], j[6]))
    local ok, bad = arm.checkLimits(j)
    if not ok then
        for _, b in ipairs(bad) do print("  BLOCKED: " .. b) end
        print("  Not sent.")
        return
    end
    arm.countdown()
    arm.moveTo(j)
    arm.chime()
end

-- Path files: one target per line, either "x y z" (position only) or
-- "x y z tilt az roll" (full pose). Comment lines start with --.
-- stepInterval nil = wait-for-done per point; number = timed streaming.
local function runPath(name, stepInterval)
    local path = "paths/" .. name
    if not fs.exists(path) then print("File not found: " .. path) return end

    local lines = {}
    local f = fs.open(path, "r")
    local line = f.readLine()
    while line do
        if not line:match("^%-%-") and line:match("%S") then lines[#lines+1] = line end
        line = f.readLine()
    end
    f.close()
    if #lines == 0 then print("Path file is empty.") return end

    if stepInterval then
        print(string.format("Path '%s': %d points (timed %.2fs/step)", name, #lines, stepInterval))
    else
        print(string.format("Path '%s': %d points (wait-for-done, min %.2fs/step)", name, #lines, arm.STEP_DURATION))
    end

    arm.syncAngles()
    local skipped = 0
    for i, l in ipairs(lines) do
        local n = {}
        for w in l:gmatch("%-?[%d%.]+") do n[#n+1] = tonumber(w) end
        local j, warn
        if #n >= 6 then
            j, warn = arm.solve6({x=n[1], y=n[2], z=n[3]}, n[4], n[5], n[6], {elbow=elbow})
        elseif #n >= 3 then
            j, warn = arm.solve3({x=n[1], y=n[2], z=n[3]}, {elbow=elbow})
        end
        if j and arm.checkLimits(j) then
            print(string.format("  [%d/%d] %.1f %.1f %.1f %.1f %.1f %.1f",
                i, #lines, j[1], j[2], j[3], j[4], j[5], j[6]))
            if stepInterval then
                arm.moveTo(j, {duration = stepInterval, noWait = true})
                sleep(stepInterval)
            else
                arm.moveTo(j)
            end
        elseif #n >= 3 then
            skipped = skipped + 1
            print(string.format("  [%d/%d] SKIPPED (%s)", i, #lines, j and "joint limit" or tostring(warn)))
        end
    end
    -- Timed streaming can't wait on ik6_done: a barely-moving joint finishes
    -- inside the loop's sleep(stepInterval) above and CC's sleep discards the
    -- message. Settle with a fixed delay sized to the one-step lag instead.
    if stepInterval then sleep(stepInterval + 0.5) end
    arm.chime()
    print(string.format("Path complete.%s", skipped > 0 and (" (" .. skipped .. " skipped)") or ""))
end

help()
print("---------------------------------")

while true do
    io.write("> ")
    local raw = read()

    if raw == "" then
        -- ignore
    elseif raw == "help" then
        help()
    elseif raw == "reset" then
        -- Recovery: force-reboot every joint (clears stuck gearshift waits),
        -- wait for them to come back, then leave the arm where it stands.
        print("  Rebooting all joints...")
        arm.waitAllOnline()
        print("  Ready. Use 'zero' to return home.")
    elseif raw == "zero" or raw == "home" then
        print("  Returning to home (straight up)...")
        arm.countdown()
        arm.goHome()   -- staged + ground-checked (syncs angles itself)
        arm.chime()
    elseif raw == "recalibrate" then
        print("  Ensure arm is physically at home (straight up), then press Enter.")
        read()
        local ok, result = pcall(function() return dofile("calibrate.lua")() end)
        if ok then
            arm.applyCfg(result)
            print(string.format("Config updated: L1=%.1f  L2=%.1f  L3=%.1f  BaseH=%.1f",
                arm.L1, arm.L2, arm.L3, arm.BASE_H))
        else
            print("Calibration error: " .. tostring(result))
        end
    elseif raw:match("^elbow%s") then
        local mode = raw:match("^elbow%s+(%a+)")
        if mode == "high" or mode == "low" then
            elbow = mode
            print("  Elbow branch: " .. elbow)
        else
            print("Usage: elbow high|low")
        end
    elseif raw == "check" then
        -- Ground truth: does the physical arm agree with what the bearings
        -- claim? FK predicts where the EE computer should be; EE GPS says
        -- where it actually is. A big mismatch means a bearing/ship slip or
        -- an ongoing jam - bearings are NOT lying software-side, the physical
        -- arm just could not follow them.
        arm.syncAngles()
        local cur = arm.cur
        local tip, _, ax = arm.fk(cur)
        -- The EE computer sits ~2 blocks below the tool tip (the L3_OFF).
        local pred = {x = tip.x - 2 * ax.x, y = tip.y - 2 * ax.y, z = tip.z - 2 * ax.z}
        print(string.format("  J: %.1f %.1f %.1f %.1f %.1f %.1f",
            cur[1], cur[2], cur[3], cur[4], cur[5], cur[6]))
        print(string.format("  FK-predicted EE computer: %.2f %.2f %.2f", pred.x, pred.y, pred.z))
        rednet.broadcast("locate", arm.P_LOCATE)
        local deadline = os.clock() + 5
        local got = nil
        while os.clock() < deadline and not got do
            local _, msg = rednet.receive(arm.P_LOCATE, deadline - os.clock())
            if type(msg) == "table" and msg.joint == 0 and msg.x then got = msg end
        end
        if got then
            local dx, dy, dz = got.x - pred.x, got.y - pred.y, got.z - pred.z
            local err = math.sqrt(dx*dx + dy*dy + dz*dz)
            print(string.format("  EE GPS actual:            %.2f %.2f %.2f", got.x, got.y, got.z))
            if err > 2.5 then
                print(string.format("  MISMATCH %.1f blocks: physical arm has slipped/jammed away", err))
                print("  from the bearing angles. Free the jam, jog the arm straight in")
                print("  forward6, then disassemble/reassemble the bearings so 0 = straight up.")
            else
                print(string.format("  Agreement within %.1f blocks - bearings and arm are in sync.", err))
            end
        else
            print("  No GPS response from the EE (computer 63) - is it on?")
        end
    elseif raw == "fk" then
        arm.syncAngles()
        local c = arm.cur
        local tip, wc, ax = arm.fk(c)
        local tilt, az = arm.tiltAzOf(ax)
        print(string.format("  J: %.1f %.1f %.1f %.1f %.1f %.1f", c[1], c[2], c[3], c[4], c[5], c[6]))
        print(string.format("  Tip:   %.2f %.2f %.2f", tip.x, tip.y, tip.z))
        print(string.format("  Wrist: %.2f %.2f %.2f", wc.x, wc.y, wc.z))
        print(string.format("  Tool:  tilt=%.1f  az=%.1f", tilt, az))
    elseif raw:match("^orient%s") then
        local t, a, r = raw:match("^orient%s+(-?[%d%.]+)%s+(-?[%d%.]+)%s+(-?[%d%.]+)")
        if t then
            arm.syncAngles()
            local tip = arm.fk(arm.cur)
            print(string.format("  Holding tip at %.2f %.2f %.2f", tip.x, tip.y, tip.z))
            local j, warn = arm.solve6(tip, tonumber(t), tonumber(a), tonumber(r), {elbow = elbow})
            if j then execute(j, warn) else print("IK error: " .. tostring(warn)) end
        else
            print("Usage: orient <tilt> <az> <roll>")
        end
    elseif raw:match("^j[1-6]%s") then
        local n, a = raw:match("^j([1-6])%s+(-?[%d%.]+)")
        if n then
            local joint, angle = tonumber(n), tonumber(a)
            local j = {}
            j[joint] = angle
            local ok, bad = arm.checkLimits(j)
            if ok then
                arm.syncAngles()
                arm.countdown()
                arm.moveTo(j)
                arm.chime()
            else
                print("  BLOCKED: " .. bad[1])
            end
        else
            print("Usage: j<1-6> <angle>")
        end
    elseif raw:match("^load%s") then
        local rest = raw:match("^load%s+(.+)$")
        local name, secs = rest:match("^(%S+)%s+([%d%.]+)$")
        if not name then name = rest end
        runPath(name, secs and tonumber(secs))
    else
        local n = {}
        for w in raw:gmatch("%-?[%d%.]+") do n[#n+1] = tonumber(w) end
        if #n == 3 or #n == 6 then
            arm.syncAngles()
            local j, warn
            if #n == 6 then
                j, warn = arm.solve6({x=n[1], y=n[2], z=n[3]}, n[4], n[5], n[6], {elbow = elbow})
            else
                j, warn = arm.solve3({x=n[1], y=n[2], z=n[3]}, {elbow = elbow})
            end
            if j then execute(j, warn) else print("IK error: " .. tostring(warn)) end
        else
            print("Bad input. Type 'help'.")
        end
    end
end
