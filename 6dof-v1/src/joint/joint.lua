-- 6DOF joint servo: receives ik6_arm move commands over rednet and drives one
-- swivel bearing via RSC speed + a sequenced gearshift rotation. Deliberately
-- simple and open-loop: one instruction per move, no mid-move corrections --
-- adaptive control at this layer has repeatedly broken the arm in-game.
-- Accuracy comes from the master's post-move settle passes. File logging is
-- purely additive; the motion control flow stays untouched.
local MY_JOINT     = 1       -- set per computer: 1=base yaw, 2=shoulder, 3=elbow, 4=forearm roll, 5=wrist, 6=tool roll
local INVERT_READ  = false   -- mirrored bearing mount: set together with INVERT_DRIVE
local INVERT_DRIVE = false   -- reversed drive train: set alone
local POLL         = 0.05
local MIN_RPM      = 1       -- RSC clamp lower bound (must be int >= 1)
local MAX_RPM      = 256     -- absolute peripheral ceiling; per-command max_rpm from the master narrows further
local IDLE_RPM     = 64      -- RSC stays at this when clutch is disengaged (kinetic parked but spinning)
local PROTOCOL     = "ik6_arm"

-- ---------- logging ----------
-- Every event appends one "epoch_ms EVENT k=v ..." line to /log.txt (rotated
-- to /log.old at 200KB). os.epoch("utc") is host real time, identical across
-- all computers, so joint and master logs merge into one global timeline for
-- offline debugging. Never throws: a broken filesystem must not stop a joint.
local LOG_MAX = 200 * 1024
local logH, logBytes
local function openLog()
    if fs.exists("log.txt") and fs.getSize("log.txt") > LOG_MAX then
        if fs.exists("log.old") then fs.delete("log.old") end
        fs.move("log.txt", "log.old")
    end
    logBytes = fs.exists("log.txt") and fs.getSize("log.txt") or 0
    logH = fs.open("log.txt", "a")
end
local function LOG(fmt, ...)
    if not logH then return end
    local ok, line = pcall(string.format, fmt, ...)
    if not ok then line = fmt end
    logH.writeLine(string.format("%d J%d ", os.epoch("utc"), MY_JOINT) .. line)
    logH.flush()
    logBytes = logBytes + #line + 20
    if logBytes > LOG_MAX then
        logH.close()
        openLog()
    end
end
pcall(openLog)

local gearshift, bearing, rsc
for _, side in ipairs({"top","bottom","left","right","front","back"}) do
    local p = peripheral.wrap(side)
    if p then
        if not gearshift and p.rotate and p.isRunning then gearshift = p
        elseif not rsc and p.setTargetSpeed and p.getTargetSpeed then rsc = p
        elseif not bearing and p.getTargetAngle then bearing = p end
    end
end
if not gearshift then error("No sequenced gearshift found") end
if not bearing   then error("No bearing found") end
if not rsc       then error("No rotation speed controller found") end

local native = term.current()
local w, h = term.getSize()
local logWin = window.create(native, 1, 2, w, h - 1)
term.redirect(logWin)

local function normalize(a)
    a = a % 360
    if a < 0 then a = a + 360 end
    return a
end

local function shortestDelta(from, to)
    local d = normalize(to) - normalize(from)
    if d >  180 then d = d - 360 end
    if d < -180 then d = d + 360 end
    return d
end

local function readAngle()
    local a = bearing.getTargetAngle()
    if INVERT_READ then a = (360 - a) % 360 end
    return a
end

LOG("BOOT read_inv=%s drive_inv=%s ang=%.2f", tostring(INVERT_READ), tostring(INVERT_DRIVE), readAngle())

local function refreshStatus(angle, status)
    native.setCursorPos(1, 1)
    native.clearLine()
    native.write(string.format("[J%d] %.2f deg  |  %s", MY_JOINT, angle, status))
end

local function rotateTo(targetAngle, duration, maxRpm)
    -- Settle any in-progress rotation BEFORE sampling the bearing. If we read
    -- mid-rotation we plan from a stale position and the prior move's remaining
    -- travel becomes pure overshoot — drift accumulates fast on long paths.
    local tSettle = os.clock()
    while gearshift.isRunning() do sleep(POLL) end
    if os.clock() - tSettle > 0.06 then
        LOG("SETTLE ms=%d ang=%.2f", math.floor((os.clock() - tSettle) * 1000), readAngle())
    end

    local current = readAngle()
    local delta = shortestDelta(current, targetAngle)
    if math.abs(delta) < 0.5 then
        LOG("EARLY cur=%.2f tgt=%.2f", current, targetAngle)
        refreshStatus(current, "idle")
        return current
    end

    -- Master sends duration so all joints finish together. If it's missing,
    -- fall back to whatever the RSC is currently outputting (last commanded speed).
    -- RSC and gearshift peripherals require integers; fractional values are rejected
    -- (or silently retain prior state) which causes wild speed/angle errors.
    local clampMax = math.min(maxRpm or MAX_RPM, MAX_RPM)
    local absDelta = math.abs(delta)
    local peakRpm
    if duration and duration > 0 then
        peakRpm = absDelta / duration / 6
        peakRpm = math.max(MIN_RPM, math.min(clampMax, peakRpm))
        peakRpm = math.floor(peakRpm + 0.5)
        if peakRpm < MIN_RPM then peakRpm = MIN_RPM end
    else
        peakRpm = math.floor(math.abs(rsc.getTargetSpeed()) + 0.5)
        if peakRpm < MIN_RPM then peakRpm = MIN_RPM end
    end
    rsc.setTargetSpeed(peakRpm)
    local degPerSec = peakRpm * 6
    -- Pass the raw float delta; if Create's gearshift accepts non-integer
    -- angles, bearings will settle exactly on the IK-computed target instead
    -- of rounding to the nearest degree (~0.3-block lateral slop at the EE).
    local rotateDeg = absDelta
    if rotateDeg < 0.01 then rotateDeg = 0.01 end

    refreshStatus(targetAngle, string.format("(from %.2f)", current))

    -- Bearings step opposite to the gearshift's positive direction.
    -- INVERT_READ converts the logical delta into a bearing delta;
    -- INVERT_DRIVE flips a reversed drive train.
    local bearingDelta = INVERT_READ and -delta or delta
    local dir = bearingDelta > 0 and -1 or 1
    if INVERT_DRIVE then dir = -dir end
    LOG("ROT cur=%.2f tgt=%.2f delta=%.2f rpm=%d dur=%s deg=%.2f dir=%d",
        current, targetAngle, delta, peakRpm, tostring(duration), rotateDeg, dir)
    local tRot = os.clock()
    gearshift.rotate(rotateDeg, dir)

    -- Wait for BOTH the deadline (prevents the isRunning()==false race that
    -- can fire the first tick after gearshift.rotate() before the gearshift
    -- actually starts) AND for isRunning() to clear (ensures we don't broadcast
    -- ik6_done while the gearshift is still physically rotating).
    local deadline = os.clock() + rotateDeg / degPerSec
    local lastSamp = os.clock()
    while os.clock() < deadline or gearshift.isRunning() do
        sleep(POLL)
        current = readAngle()
        refreshStatus(current, string.format("-> %.2f", targetAngle))
        if os.clock() - lastSamp >= 0.5 then
            lastSamp = os.clock()
            LOG("SAMP ang=%.2f run=%s", current, tostring(gearshift.isRunning()))
        end
    end

    current = readAngle()
    LOG("ROTEND ang=%.2f miss=%.2f ms=%d", current,
        math.abs(shortestDelta(current, targetAngle)), math.floor((os.clock() - tRot) * 1000))
    refreshStatus(current, "idle")
    return current
end

local function announceReady()
    local ok, a = pcall(function() return readAngle() end)
    local angle = ok and a or 0
    refreshStatus(angle, "ready")
    LOG("READY ang=%.2f", angle)
    rednet.broadcast({joint=MY_JOINT, angle=angle}, "ik6_ready")
end

-- Executes a move to firstTarget, but stays interruptible: if a new ik6_arm command
-- arrives mid-move, it cancels the current rotation and immediately retargets.
-- This allows smooth path execution without gaps between steps.
local function executeMove(firstTarget, firstDuration, firstMaxRpm)
    local targetAngle = firstTarget
    local targetDuration = firstDuration
    local targetMaxRpm = firstMaxRpm
    while targetAngle do
        local nextTarget, nextDuration, nextMaxRpm = nil, nil, nil

        local function doMove()
            rotateTo(targetAngle, targetDuration, targetMaxRpm)
        end

        local function watchCommands()
            while true do
                local _, m, p = rednet.receive()
                if p == "ik6_sync" then
                    announceReady()
                elseif p == PROTOCOL and type(m) == "table" and m.joint == MY_JOINT then
                    nextTarget = m.angle
                    nextDuration = m.duration
                    nextMaxRpm = m.max_rpm
                    return
                end
            end
        end

        parallel.waitForAny(doMove, watchCommands)

        if nextTarget then
            LOG("REROUTE tgt=%.2f dur=%s ang=%.2f", nextTarget, tostring(nextDuration), readAngle())
            targetAngle = nextTarget
            targetDuration = nextDuration
            targetMaxRpm = nextMaxRpm
        else
            targetAngle = nil
        end
    end

    -- Spin RSC down to idle so attached flywheels keep turning quietly between moves.
    rsc.setTargetSpeed(IDLE_RPM)
    local final = readAngle()
    LOG("DONE ang=%.2f", final)
    refreshStatus(final, "idle")
    rednet.broadcast({joint=MY_JOINT, angle=final}, "ik6_done")
end

rsc.setTargetSpeed(IDLE_RPM)
announceReady()
print(string.format("[J%d] Online. Waiting for commands...", MY_JOINT))

local function mainLoop()
    while true do
        local _, msg, proto = rednet.receive()
        if proto == "ik6_reboot" then
            LOG("REBOOT")
            sleep(0.5)
            os.reboot()
        elseif proto == "ik6_sync" then
            announceReady()
        elseif proto == "ik6_locate" then
            local sx, sy, sz, n = 0, 0, 0, 0
            for _ = 1, 3 do
                local x, y, z = gps.locate(3)
                if x then sx, sy, sz, n = sx+x, sy+y, sz+z, n+1 end
                sleep(0.1)
            end
            if n > 0 then
                rednet.broadcast({joint=MY_JOINT, x=sx/n, y=sy/n, z=sz/n}, "ik6_locate")
            else
                LOG("ERR gps fix failed")
            end
        elseif proto == PROTOCOL and type(msg) == "table" and msg.joint == MY_JOINT then
            LOG("RX tgt=%s dur=%s maxrpm=%s", tostring(msg.angle), tostring(msg.duration), tostring(msg.max_rpm))
            local ok, err = pcall(executeMove, msg.angle, msg.duration, msg.max_rpm)
            if not ok then
                print(string.format("[J%d] ERROR: %s", MY_JOINT, tostring(err)))
                LOG("ERR %s", tostring(err))
                local _, a = pcall(function() return readAngle() end)
                local final = a or 0
                refreshStatus(final, "ERROR")
                rednet.broadcast({joint=MY_JOINT, angle=final}, "ik6_done")
            end
        end
    end
end

local function rebootListener()
    while true do
        rednet.receive("ik6_reboot")
        LOG("REBOOT")
        sleep(0.5)
        os.reboot()
    end
end

parallel.waitForAny(mainLoop, rebootListener)
