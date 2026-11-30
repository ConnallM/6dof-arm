-- ============================================================================
-- Ship-side docking beacon for the 6DOF arm.
--
-- The 3DOF arm's docking ship needed a whole aiming rig -- a turret brain, a
-- 2-axis gimbal (yaw + pitch bearings) and two GPS reference computers to
-- derive the ship's heading -- because that arm could only PLACE its
-- connector, not aim it; the ship had to do the aiming. The 6DOF arm aims its
-- own tool, so the ship side collapses to: ONE computer + ONE docking
-- connector bolted anywhere on the ship, facing any fixed direction.
--
--   broadcasts ik6_track  @10Hz: {id, x,y,z = connector BLOCK CENTER (world),
--                                 dx,dy,dz = outward face normal (world unit)}
--   listens    ik6_dock   {state="arm"|"disarm"} -> connector redstone power
--   broadcasts ik6_docked {id, docked=true, name, side="ship"} once engaged
--   listens    ik6_reboot -> reboot (the arm master reboots the fleet at boot)
--
-- Connector position = this computer's GPS + CONNECTOR_OFFSET rotated by the
-- ship's CURRENT orientation; facing = CONNECTOR_FACING rotated likewise.
-- Orientation comes from the cc_sable `sublevel` API quaternion, which is
-- identity in the ship's AS-BUILT orientation -- so measure both constants in
-- the ship's build frame (count blocks from this computer to the connector
-- face the way the ship was assembled). Without the API (computer not on a
-- sublevel) it falls back to identity: fine for a bench test or a structure
-- that never rotates, and position tracking still works either way.
-- ============================================================================

-- Outward normal of the connector's working face, in the ship's AS-BUILT
-- frame. THIS is what the arm aligns to -- if the arm approaches from the
-- wrong side, this vector is wrong. After the ship has been flown or moved
-- with the physics staff nobody remembers the as-built axes, so DON'T guess:
-- press Enter in this terminal and follow the calibration prompt (hold the
-- ship so the connector points straight down, Enter again) -- the current
-- orientation quaternion is inverted to recover this vector exactly, and it
-- persists in dock_cal.dat. The value below is only the pre-calibration
-- default.
local CONNECTOR_FACING = {x = 0, y = -1, z = 0}

-- This computer -> the connector BLOCK CENTER, as-built frame. nil =
-- OFFSET_BLOCKS blocks along CONNECTOR_FACING (the usual mounting: connector
-- bolted to the computer, pointing away from it -- e.g. on the computer's back).
local OFFSET_BLOCKS    = 2
local CONNECTOR_OFFSET = nil
local CONJUGATE        = false  -- flip if the in-game aim comes out mirrored
                                -- (Sable's quaternion sense is unverified)
local DOCK_SIDE        = "back" -- redstone OUTPUT powering the docking connector
local INTERVAL         = 0.1    -- ik6_track broadcast cadence
local DOCK_POLL        = 0.1    -- connector engagement poll while armed
local CAL_FILE         = "dock_cal.dat"

-- Calibrated facing (from a previous Enter-Enter calibration) beats the
-- configured default.
if fs.exists(CAL_FILE) then
    local h = fs.open(CAL_FILE, "r")
    local saved = textutils.unserialise(h.readAll() or "")
    h.close()
    if type(saved) == "table" and saved.x then
        CONNECTOR_FACING = saved
        CONNECTOR_OFFSET = nil   -- re-derive from the calibrated facing
    end
end
CONNECTOR_OFFSET = CONNECTOR_OFFSET or
    {x = CONNECTOR_FACING.x * OFFSET_BLOCKS,
     y = CONNECTOR_FACING.y * OFFSET_BLOCKS,
     z = CONNECTOR_FACING.z * OFFSET_BLOCKS}

-- ============================================================================
-- Peripherals
-- ============================================================================

local function openModem()
    for _, side in ipairs({"top","bottom","left","right","front","back"}) do
        if peripheral.getType(side) == "modem" then rednet.open(side); return true end
    end
    return false
end
if not openModem() then error("No wireless modem found") end

local function findDock()
    for _, side in ipairs({"top","bottom","left","right","front","back"}) do
        if peripheral.getType(side) == "docking_connector" then return peripheral.wrap(side) end
    end
    for _, name in ipairs(peripheral.getNames()) do
        if peripheral.getType(name) == "docking_connector" then return peripheral.wrap(name) end
    end
    return nil
end
local dock = findDock()
if not dock then error("No docking_connector peripheral found (adjacent or via wired modem)") end

local MY_ID = os.getComputerID()
rs.setOutput(DOCK_SIDE, false)

-- ============================================================================
-- Orientation
-- ============================================================================

-- Rotate v by quaternion q ({x,y,z,w}), i.e. the standard q*v*q^-1 matrix.
local function qRotate(q, v)
    local x, y, z, w = q.x, q.y, q.z, q.w
    if CONJUGATE then x, y, z = -x, -y, -z end
    return {
        x = (1 - 2*(y*y + z*z))*v.x + 2*(x*y - z*w)*v.y + 2*(x*z + y*w)*v.z,
        y = 2*(x*y + z*w)*v.x + (1 - 2*(x*x + z*z))*v.y + 2*(y*z - x*w)*v.z,
        z = 2*(x*z - y*w)*v.x + 2*(y*z + x*w)*v.y + (1 - 2*(x*x + y*y))*v.z,
    }
end

-- ---- logging (same format as the arm computers: epoch M EVENT k=v) ----
local LOG_MAX = 200 * 1024
local function log(fmt, ...)
    local ok, line = pcall(string.format, fmt, ...)
    if not ok then line = fmt end
    pcall(function()
        if fs.exists("log.txt") and fs.getSize("log.txt") > LOG_MAX then
            if fs.exists("log.old") then fs.delete("log.old") end
            fs.move("log.txt", "log.old")
        end
        local h = fs.open("log.txt", "a")
        h.writeLine(string.format("%d B ", os.epoch("utc")) .. line)
        h.close()
    end)
end

local IDENTITY = {x = 0, y = 0, z = 0, w = 1}
local warnedNoSub, dumpedPose = false, false

-- One-time raw dump of whatever the sublevel API really returns, to screen
-- and /pose_dump.txt -- the shape of Sable's pose table is not documented.
local function dumpPose(pose, why)
    if dumpedPose then return end
    dumpedPose = true
    local s = "unserialisable"
    pcall(function() s = textutils.serialise(pose) end)
    print("[Beacon] " .. why .. "; raw pose:")
    print(s)
    pcall(function()
        local f = fs.open("pose_dump.txt", "w")
        f.write(why .. "\n" .. s .. "\n")
        f.close()
    end)
end

local function shipQuat()
    if sublevel then
        local ok, pose = pcall(sublevel.getLogicalPose)
        if not (ok and type(pose) == "table" and pose.orientation) then
            ok, pose = pcall(sublevel.getLastPose)
        end
        if ok and type(pose) == "table" then
            local q = pose.orientation
            if type(q) == "table" then
                -- Sable serializes its quaternion as {a = scalar, v = {x,y,z}}
                -- (measured in-game 2026-07-18); older cc_sable builds use
                -- plain JOML {x,y,z,w}. Accept both.
                if type(q.a) == "number" and type(q.v) == "table"
                   and type(q.v.x) == "number" then
                    return {x = q.v.x, y = q.v.y, z = q.v.z, w = q.a}
                end
                if type(q.x) == "number" and type(q.y) == "number"
                   and type(q.z) == "number" and type(q.w) == "number" then
                    return q
                end
            end
            -- API answered in yet another shape: dump it once for diagnosis
            -- and keep tracking with as-built orientation.
            dumpPose(pose, "orientation not {a,v} or {x,y,z,w}")
        end
    end
    if not warnedNoSub then
        warnedNoSub = true
        print("[Beacon] No usable sublevel orientation; assuming as-built.")
    end
    return IDENTITY
end

-- Rotate by the INVERSE of q. Conjugating the argument stays correct whether
-- or not the global CONJUGATE flag is set (double conjugation cancels).
local function qConj(q) return {x = -q.x, y = -q.y, z = -q.z, w = q.w} end
local function qRotateInv(q, v) return qRotate(qConj(q), v) end

-- ============================================================================
-- State + status line
-- ============================================================================

local armed   = false  -- master wants to dock
local latched = false  -- connector engaged; hold power until disarm
local lastPos, lastDir -- last broadcast face pos / normal (for the status bar)

local native = term.current()
local termW, termH = term.getSize()
local logWin = window.create(native, 1, 2, termW, termH - 1)
term.redirect(logWin)

local function updateDockRedstone()
    rs.setOutput(DOCK_SIDE, armed or latched)
end

local function refreshStatus()
    native.setCursorPos(1, 1)
    native.clearLine()
    local p = lastPos and string.format("%.0f,%.0f,%.0f", lastPos.x, lastPos.y, lastPos.z) or "?"
    local d = lastDir and string.format("%.1f,%.1f,%.1f", lastDir.x, lastDir.y, lastDir.z) or "?"
    native.write(string.format("[Beacon %d] p=%s n=%s arm=%s lat=%s",
        MY_ID, p, d, armed and "Y" or "N", latched and "Y" or "N"))
end

-- ============================================================================
-- Coroutines
-- ============================================================================

-- Once a second, log BOTH pose sources raw. Sable's getLogicalPose showed a
-- near-identity quaternion on a ship that had been staff-moved around --
-- unclear whether it tracks attitude at all or only getLastPose does. This
-- log answers that: rotate the ship, read which quaternion moves.
local lastQLog = 0
local function logQuats(gx, gy, gz)
    if os.clock() - lastQLog < 1 then return end
    lastQLog = os.clock()
    local parts = {string.format("gps=%.1f,%.1f,%.1f dir=%.2f,%.2f,%.2f",
        gx, gy, gz, lastDir and lastDir.x or 0, lastDir and lastDir.y or 0, lastDir and lastDir.z or 0)}
    for name, fn in pairs({logi = "getLogicalPose", last = "getLastPose"}) do
        local s = "n/a"
        if sublevel then
            local ok, pose = pcall(sublevel[fn])
            if ok and type(pose) == "table" and type(pose.orientation) == "table" then
                local q = pose.orientation
                if q.a then s = string.format("a=%.3f v=%.3f,%.3f,%.3f", q.a, q.v.x, q.v.y, q.v.z)
                elseif q.w then s = string.format("w=%.3f x=%.3f,%.3f,%.3f", q.w, q.x, q.y, q.z) end
            elseif not ok then
                s = "err"
            end
        end
        parts[#parts+1] = name .. "[" .. s .. "]"
    end
    log("QUATS %s", table.concat(parts, " "))
end

local function trackerLoop()
    while true do
        local gx, gy, gz = gps.locate(2)
        if gx then
            local q   = shipQuat()
            local off = qRotate(q, CONNECTOR_OFFSET)
            local dir = qRotate(q, CONNECTOR_FACING)
            local dl  = math.sqrt(dir.x^2 + dir.y^2 + dir.z^2)
            if dl > 1e-6 then
                lastPos = {x = gx + off.x, y = gy + off.y, z = gz + off.z}
                lastDir = {x = dir.x/dl, y = dir.y/dl, z = dir.z/dl}
                rednet.broadcast({id = MY_ID,
                                  x = lastPos.x, y = lastPos.y, z = lastPos.z,
                                  dx = lastDir.x, dy = lastDir.y, dz = lastDir.z}, "ik6_track")
                refreshStatus()
            end
            logQuats(gx, gy, gz)
        else
            print("[Beacon] GPS fix failed")
        end
        sleep(INTERVAL)
    end
end

local function messageLoop()
    while true do
        local _, msg, proto = rednet.receive()
        if proto == "ik6_dock" and type(msg) == "table" then
            if msg.state == "arm" then
                armed = true
                print("[Beacon] Armed")
                log("ARM")
            elseif msg.state == "disarm" then
                armed, latched = false, false
                print("[Beacon] Disarmed")
                log("DISARM")
            end
            updateDockRedstone()
            refreshStatus()
        elseif proto == "ik6_reboot" then
            sleep(0.5); os.reboot()
        end
    end
end

-- When the connector reports an engaged sublevel, latch power on (so it stays
-- engaged through the master's tow-home + 5s hold) and notify the master once.
local function dockMonitor()
    local reported = false
    while true do
        updateDockRedstone()
        if armed then
            local ok, name = pcall(function() return dock.getConnectedName() end)
            -- Log the raw connector reading periodically while armed so we can
            -- see whether the connector ever reports an engaged partner at all.
            if not reported then
                log("CONN armed name=%q", ok and tostring(name) or "ERR")
                reported = true
            end
            if not latched and ok and name and name ~= "" then
                latched = true
                rednet.broadcast({id = MY_ID, docked = true, name = name, side = "ship"}, "ik6_docked")
                print(string.format("[Beacon] Docked to '%s'", name))
                log("DOCKED name=%q", tostring(name))
                updateDockRedstone()
                refreshStatus()
            end
        else
            reported = false
        end
        sleep(DOCK_POLL)
    end
end

-- World-frame direction words -> unit vectors (MC: +X east, +Z south, +Y up).
local COMPASS = {
    north = {x = 0, y = 0, z = -1}, south = {x = 0, y = 0, z = 1},
    east  = {x = 1, y = 0, z = 0},  west  = {x = -1, y = 0, z = 0},
    up    = {x = 0, y = 1, z = 0},  down  = {x = 0, y = -1, z = 0},
    n = {x = 0, y = 0, z = -1}, s = {x = 0, y = 0, z = 1},
    e = {x = 1, y = 0, z = 0},  w = {x = -1, y = 0, z = 0},
}

-- Store `worldDir` (the direction the connector points RIGHT NOW, in the
-- world) as the connector's as-built facing. We invert the ship's current
-- quaternion so the stored value is in the ship frame: if the ship is
-- axis-aligned (or the pose API isn't tracking attitude), the quaternion is
-- identity and we simply store the world vector -- either way the next
-- broadcast comes out pointing `worldDir`.
local function saveFacing(worldDir, note)
    local q = shipQuat()
    local f = qRotateInv(q, worldDir)
    local fl = math.sqrt(f.x^2 + f.y^2 + f.z^2)
    if fl < 1e-6 then print("[Cal] Bad direction."); return end
    f = {x = f.x/fl, y = f.y/fl, z = f.z/fl}
    CONNECTOR_FACING = f
    CONNECTOR_OFFSET = {x = f.x * OFFSET_BLOCKS, y = f.y * OFFSET_BLOCKS, z = f.z * OFFSET_BLOCKS}
    local h = fs.open(CAL_FILE, "w"); h.write(textutils.serialise(f)); h.close()
    print(string.format("[Cal] Saved (%s). Connector now broadcasts %.2f,%.2f,%.2f (world).",
        note, worldDir.x, worldDir.y, worldDir.z))
    log("CAL %s q=%.3f,%.3f,%.3f,%.3f world=%.2f,%.2f,%.2f local=%.3f,%.3f,%.3f",
        note, q.w, q.x, q.y, q.z, worldDir.x, worldDir.y, worldDir.z, f.x, f.y, f.z)
end

-- Yaw the STORED as-built facing a quarter turn about the ship's own up
-- axis and persist it. This is the fix for "the arm aims at the wrong SIDE
-- of the ship": that error is always a multiple of 90 deg in the ship frame
-- (a hold-down capture that was a quarter turn out, or the connector simply
-- being on a different face than assumed). It needs no attitude, no
-- eyeballing and no world directions -- tap until the arm lines up, then
-- it's right at every attitude forever.
local function yawFacing(sign)
    local f = CONNECTOR_FACING
    -- rotate about +Y (as-built up): +90 deg maps (x,z) -> (z,-x)
    local nf = sign > 0 and {x = f.z, y = f.y, z = -f.x}
                        or {x = -f.z, y = f.y, z = f.x}
    CONNECTOR_FACING = nf
    CONNECTOR_OFFSET = {x = nf.x * OFFSET_BLOCKS, y = nf.y * OFFSET_BLOCKS,
                        z = nf.z * OFFSET_BLOCKS}
    local h = fs.open(CAL_FILE, "w"); h.write(textutils.serialise(nf)); h.close()
    print(string.format("[Cal] Yawed %s90. As-built facing now %.2f,%.2f,%.2f",
        sign > 0 and "+" or "-", nf.x, nf.y, nf.z))
    print("[Cal] Watch the arm re-aim; repeat if it's still on the wrong side.")
    log("CAL yaw%s local=%.3f,%.3f,%.3f", sign > 0 and "+" or "-", nf.x, nf.y, nf.z)
end

-- Enter opens the prompt. Normal fix for a wrong SIDE is `yaw` (quarter turn
-- at a time, no measuring). You can also name the world direction the
-- connector points (compass word or "x y z") at the ship's current attitude,
-- or bare Enter to capture by holding the connector straight down.
local function calibrateLoop()
    while true do
        read()
        print(string.format("[Cal] As-built facing is %.2f,%.2f,%.2f",
            CONNECTOR_FACING.x, CONNECTOR_FACING.y, CONNECTOR_FACING.z))
        print("[Cal]   yaw        = turn it 90 deg around the ship (wrong SIDE fix)")
        print("[Cal]   -yaw       = the other way")
        print("[Cal]   north/south/east/west/up/down or 'x y z' = set explicitly")
        print("[Cal]   (bare Enter = capture by holding the connector straight down)")
        io.write("[Cal] > ")
        local a = read()
        local word = a:lower():gsub("%s+", "")
        if word == "yaw" or word == "y" then
            yawFacing(1)
        elseif word == "-yaw" or word == "-y" then
            yawFacing(-1)
        elseif a == "" then
            saveFacing({x = 0, y = -1, z = 0}, "held-down")
            local q = shipQuat()
            if math.abs(q.w) > 0.99 then
                print("[Cal] NOTE: ship reads barely rotated. If the connector really")
                print("[Cal] pointed down, the pose API isn't tracking attitude -- use a")
                print("[Cal] compass word at the ship's normal attitude instead.")
            end
        elseif COMPASS[word] then
            saveFacing(COMPASS[word], word)
        else
            local n = {}
            for w in a:gmatch("%-?[%d%.]+") do n[#n+1] = tonumber(w) end
            if #n == 3 then saveFacing({x = n[1], y = n[2], z = n[3]}, "vector")
            else print("[Cal] Unrecognised. Try a compass word or 'x y z'.") end
        end
    end
end

print(string.format("[Beacon %d] Online.%s Press Enter to set the connector facing.",
    MY_ID, fs.exists(CAL_FILE) and " (calibrated)" or " (UNCALIBRATED - using default DOWN)"))
refreshStatus()
parallel.waitForAny(trackerLoop, messageLoop, dockMonitor, calibrateLoop)
