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
    print("  follow <id> [gap]    track + dock a ship beacon (Enter stops)")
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

-- ---------------------------------------------------------------------------
-- Follow/dock: continuously track a ship-side docking beacon (src/ship
-- startup.lua on any ship computer) and mate the tool's connector with the
-- ship's. The 3DOF arm needed a 2-axis gimbal tower on the ship to aim its
-- connector back at the EE; this arm aims its own tool, so the ship side is
-- just one computer broadcasting a FIXED connector's position and facing
-- (ik6_track carries dx,dy,dz -- the outward face normal) and the extra
-- degrees of freedom do all the aligning.
-- ---------------------------------------------------------------------------
local FOLLOW_RPM     = 8    -- capped so tracker jumps don't fling the arm/ship
local FOLLOW_MIN_DUR = 0.1  -- per-update floor; commands must not queue up
local TRACK_THRESH   = 0.1  -- retarget when the face moved this far (blocks)...
local TRACK_COS      = math.cos(math.rad(2))  -- ...or its normal turned ~2 deg
local BIG_MOVE       = 25   -- deg; bigger retargets run as checked staged
                            -- BLOCKING moves instead of a raw stream step
local SYNC_EVERY     = 3    -- s; refresh M.cur from real bearings while
                            -- streaming (noWait never reads done reports)
local QUIET_SETTLE   = 1.2  -- s without a new command before residuals are
                            -- re-commanded (freeze mop-up while ship is still)

local function runFollow(id, gap)
    -- A converged dock puts the arm's connector block center DOCK_SPACING+gap
    -- from the ship's (centers 2 apart = faces 1 apart, engaged); the arming
    -- gate must sit outside that or it would never trip.
    local standoff    = arm.DOCK_SPACING + gap
    local DOCK_DIST   = standoff + 1    -- arm both connectors inside this
    local UNDOCK_DIST = standoff + 2.5  -- disarm with hysteresis if pulled apart
    print(string.format("Following beacon %d (gap %+.1f). Press Enter (anytime) to stop.", id, gap))
    arm.countdown()
    arm.syncAngles()
    local lastP, lastD, lastRoll = nil, nil, 0
    local docked, armed = false, false
    local lastSkip, lastSkipMsg = 0, nil
    local lastJ = nil                      -- last commanded solution
    local lastCmd, lastSync = 0, os.clock()

    -- Throttled skip print; always prints immediately when the reason changes.
    local function skip(why)
        lastP = nil   -- keep retrying even if the beacon holds still
        if why ~= lastSkipMsg or os.clock() - lastSkip > 1 then
            lastSkip, lastSkipMsg = os.clock(), why
            print("  skip: " .. tostring(why))
            arm.log("FSKIP %s", tostring(why))
        end
    end

    -- Execute a dock pose. Small deltas stream noWait (smooth tracking). Big
    -- deltas are a RECONFIGURATION -- the beacon jumped, turned, or came back
    -- into reach far from where we left off -- and get a collision-checked,
    -- staged, BLOCKING transit instead: in-game (2026-07-18) a raw streamed
    -- jump slewed J1/J2 across 70 deg while the frozen wrist stayed folded.
    -- Blocking moves also run moveTo's settle, which re-commands any joint
    -- the kinetic freeze robbed -- streaming can't.
    local function execDock(j)
        local maxD = 0
        for i = 1, 6 do maxD = math.max(maxD, arm.absDelta(arm.cur[i], j[i])) end
        if maxD <= BIG_MOVE then
            local dur = math.max(maxD / (FOLLOW_RPM * 6), FOLLOW_MIN_DUR)
            arm.moveTo(j, {duration = dur, rpm = FOLLOW_RPM, noWait = true})
        else
            local c = {arm.cur[1], arm.cur[2], arm.cur[3], arm.cur[4], arm.cur[5], arm.cur[6]}
            local tip, wc = arm.fk(c)
            local floor = math.min(tip.y, wc.y, arm.BASE.y) - 1
            local stagings = {
                {j},                                    -- direct
                {{c[1], c[2], c[3], 0, 0, 0}, j},       -- straighten wrist first
                {{c[1], 0, 0, 0, 0, 0}, j},             -- tuck to vertical first
            }
            for _, stages in ipairs(stagings) do
                local prev, clean = c, true
                for _, s in ipairs(stages) do
                    if not arm.slewClean(prev, s, floor) then clean = false break end
                    prev = s
                end
                if clean then
                    print(string.format("  big retarget (%.0f deg): %s transit", maxD,
                        #stages > 1 and "staged" or "checked"))
                    for _, s in ipairs(stages) do
                        arm.moveTo(s, {rpm = FOLLOW_RPM})
                    end
                    return true
                end
            end
            return false, "no collision-safe transit to the new pose"
        end
        return true
    end

    local function follower()
        while true do
            -- Once the connectors engage, STOP: any further tracking move
            -- would drag the now-joined arm+ship. dockMonitor sets `docked`
            -- and ends the parallel too, but this bails the instant we next
            -- run, closing the window where a move could slip out mid-engage.
            if docked then return end
            local _, msg = rednet.receive("ik6_track", 0.5)
            if docked then return end
            local nowc = os.clock()

            -- Periodic truth refresh. Streaming noWait never reads the done
            -- reports, and this build's bearings freeze mid-move under
            -- simultaneous load -- so the optimistic M.cur drifts from the
            -- real arm, gating lies, and (worst) moveTo PRUNES a frozen
            -- joint out of every later command because its fantasy delta is
            -- <0.5 (in-game: J3 sat 70 deg off through a whole session).
            if nowc - lastSync > SYNC_EVERY then
                arm.syncAngles(0.4)
                lastSync = os.clock()
                if lastJ and nowc - lastCmd > QUIET_SETTLE then
                    local worst = 0
                    for i = 1, 6 do worst = math.max(worst, arm.absDelta(arm.cur[i], lastJ[i])) end
                    if worst > 1.5 then
                        print(string.format("  settling %.0f deg residual", worst))
                        arm.moveTo(lastJ, {rpm = FOLLOW_RPM})   -- blocking; self-settles
                        lastCmd = os.clock()
                    end
                end
            end

            if type(msg) == "table" and msg.id == id and msg.x and msg.dx then
                local dl = math.sqrt(msg.dx^2 + msg.dy^2 + msg.dz^2)
                if dl > 0.5 then
                    local d = {x = msg.dx/dl, y = msg.dy/dl, z = msg.dz/dl}

                    -- Connector arming gates on the PHYSICAL tip (the arm's
                    -- own connector face), not the kinematic standoff tip.
                    local _, _, _, tip = arm.fkJoints(arm.cur)
                    local dist = math.sqrt((tip[1]-msg.x)^2 + (tip[2]-msg.y)^2 + (tip[3]-msg.z)^2)
                    if not armed and dist < DOCK_DIST then
                        rednet.broadcast({state = "arm"}, arm.P_DOCK)
                        armed = true
                        print(string.format("  %.1f blocks: connectors armed", dist))
                        arm.log("DOCKARM dist=%.2f", dist)
                    elseif armed and dist > UNDOCK_DIST then
                        rednet.broadcast({state = "disarm"}, arm.P_DOCK)
                        armed = false
                        print(string.format("  %.1f blocks: connectors disarmed", dist))
                        arm.log("DOCKDISARM dist=%.2f", dist)
                    end

                    local moved = (not lastP)
                        or math.abs(msg.x - lastP.x) > TRACK_THRESH
                        or math.abs(msg.y - lastP.y) > TRACK_THRESH
                        or math.abs(msg.z - lastP.z) > TRACK_THRESH
                        or (d.x*lastD.x + d.y*lastD.y + d.z*lastD.z) < TRACK_COS
                    if moved then
                        -- second return is the chosen roll, or the error when
                        -- j is nil; shortBy ~= nil marks a reach-toward pose
                        -- (target outside the shell, arm pointing at it)
                        local j, roll, shortBy = arm.dockPose({x = msg.x, y = msg.y, z = msg.z}, d,
                            {gap = gap, lastRoll = lastRoll, elbow = elbow, reach = true})
                        if j then
                            local ok, why = execDock(j)
                            if ok then
                                lastP  = {x = msg.x, y = msg.y, z = msg.z}
                                lastD, lastRoll = d, roll
                                lastJ, lastCmd = j, os.clock()
                                lastSkipMsg = nil
                                if shortBy and shortBy > 0 then
                                    print(string.format("  reaching: %.1f blocks short (bring the ship closer)", shortBy))
                                elseif shortBy then
                                    print(string.format("  ship %.1f blocks too close, arm backed off", -shortBy))
                                else
                                    print(string.format("  -> %.1f %.1f %.1f (dist %.1f)", msg.x, msg.y, msg.z, dist))
                                end
                            else
                                skip(why)
                            end
                        else
                            skip(roll)
                        end
                    end
                end
            end
        end
    end

    local function stopper()
        read()   -- any line of input ends follow
    end

    local function dockMonitor()
        while true do
            local _, m = rednet.receive(arm.P_DOCKED)
            if type(m) == "table" and m.docked then
                docked = true
                arm.log("DOCKED via=%s name=%s", tostring(m.side or m.joint), tostring(m.name))
                return
            end
        end
    end

    parallel.waitForAny(follower, stopper, dockMonitor)

    if docked then
        -- Hold the engaged dock for a beat, then let go. (No tow-home: the
        -- test ship is hand-held on the physics staff, so towing would fight
        -- the staff and stall; add it back when a real ship needs relocating.)
        print("  Docked! Holding 5s before release.")
        sleep(5)
        print("  Releasing dock.")
    end
    rednet.broadcast({state = "disarm"}, arm.P_DOCK)
    arm.chime()
    print(docked and "  Docked, held, released." or "  Stopped following.")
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
    elseif raw:match("^follow") then
        local id, g = raw:match("^follow%s+(%d+)%s*(%-?[%d%.]*)")
        if id then
            runFollow(tonumber(id), tonumber(g) or 0)
        else
            print("Usage: follow <beacon_id> [gap]   (gap: blocks along the normal, -=closer)")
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
