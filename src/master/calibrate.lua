-- GPS calibration for the 6DOF arm. Assumes the arm is at home (straight up),
-- so every joint computer sits on the base's vertical axis and link lengths
-- fall out of the Y deltas between joint computers.
--
-- Offset constants: correct for each computer not sitting exactly on its
-- bearing's axis. Start at 0, test with known targets, then tune. (On the 3DOF
-- arm these ended up at -1 and +4, so expect to touch these.)
local BASE_H_OFF = 0   -- shoulder height:   y(J2) - y(J1) + this
local L1_OFF     = 0   -- upper arm:         y(J3) - y(J2) + this
local L2_OFF     = 0   -- forearm to wrist:  y(J5) - y(J3) + this
local L3_OFF     = 5   -- wrist to tool tip: y(EE) - y(J5) + this (EE computer sits 5 below the tip)
-- Every joint computer is mounted this many blocks ABOVE its joint's true
-- rotation axis (uniform offset). It cancels for the interior links (BASE_H, L1,
-- L2 each difference two joint computers) but NOT at the chain ends: raw it makes
-- BASE.y read 1 high and L3 read 1 short. Those two happen to cancel at the
-- upright home pose (tip lands right) but not in bent poses -- so subtract it off
-- each joint reading to get true axis-to-axis geometry.
local JOINT_ABOVE_AXIS = 1
local DEFAULT_SPEED = 8

-- Returns a cfg table derived from live GPS positions and writes arm6_config.lua.
-- Usage: local cfg = dofile("calibrate.lua")()
return function()
    print("[CAL] Rebooting arm computers...")
    local calReady = {}
    local rebootDeadline = os.clock() + 15
    local nextBroadcast  = os.clock()
    local rebootUntil    = os.clock() + 10
    local function allReady()
        for _, k in ipairs({0, 1, 2, 3, 4, 5, 6}) do
            if not calReady[k] then return false end
        end
        return true
    end
    while not allReady() do
        if os.clock() >= rebootDeadline then
            print("[CAL] WARNING: not all devices ready, proceeding anyway")
            break
        end
        if os.clock() >= nextBroadcast then
            if os.clock() < rebootUntil then
                rednet.broadcast("reboot", "ik6_reboot")
            else
                rednet.broadcast("sync", "ik6_sync")
            end
            nextBroadcast = os.clock() + 2
        end
        local t = math.min(nextBroadcast, rebootDeadline) - os.clock()
        local _, msg = rednet.receive("ik6_ready", t)
        if msg and type(msg) == "table" and type(msg.joint) == "number" and not calReady[msg.joint] then
            calReady[msg.joint] = true
            local label = msg.joint == 0 and "EE" or ("J" .. msg.joint)
            print(string.format("[CAL] %s ready.", label))
        end
    end

    print("[CAL] Reading GPS positions (arm must be straight up)...")
    rednet.broadcast("locate", "ik6_locate")

    local locs = {}
    local deadline = os.clock() + 6
    while os.clock() < deadline do
        if locs[0] and locs[1] and locs[2] and locs[3] and locs[4] and locs[5] and locs[6] then break end
        local _, msg = rednet.receive("ik6_locate", deadline - os.clock())
        if msg and type(msg) == "table" and msg.x and type(msg.joint) == "number" then
            if not locs[msg.joint] then
                locs[msg.joint] = {x = msg.x, y = msg.y, z = msg.z}
                local label = msg.joint == 0 and "EE" or ("J" .. msg.joint)
                print(string.format("[CAL] %s: x=%.2f  y=%.2f  z=%.2f", label, msg.x, msg.y, msg.z))
            end
        end
    end

    -- Geometry needs J1, J2, J3, J5 and the EE; J4/J6 are roll joints whose
    -- positions don't enter the link lengths.
    local missing = {}
    for _, k in ipairs({0, 1, 2, 3, 5}) do
        if not locs[k] then missing[#missing + 1] = k == 0 and "EE" or "J" .. k end
    end
    if #missing > 0 then
        error("Calibration failed: no GPS response from " .. table.concat(missing, ", "))
    end

    -- True axis heights = joint-computer height minus the uniform mounting offset.
    -- The EE (0) is not a joint, so it keeps its raw reading; L3_OFF alone maps it
    -- to the tool tip.
    local j1y = locs[1].y - JOINT_ABOVE_AXIS
    local j2y = locs[2].y - JOINT_ABOVE_AXIS
    local j3y = locs[3].y - JOINT_ABOVE_AXIS
    local j5y = locs[5].y - JOINT_ABOVE_AXIS
    local bx = locs[0].x
    local by = j1y
    local bz = locs[0].z
    local bh = (j2y - j1y) + BASE_H_OFF
    local l1 = (j3y - j2y) + L1_OFF
    local l2 = (j5y - j3y) + L2_OFF
    local l3 = (locs[0].y - j5y) + L3_OFF

    print(string.format("[CAL] BASE={%.2f,%.2f,%.2f}  BASE_H=%.2f", bx, by, bz, bh))
    print(string.format("[CAL] L1=%.2f  L2=%.2f  L3=%.2f", l1, l2, l3))
    if locs[4] then
        print(string.format("[CAL] (J4 roll sits %.2f above the elbow)", locs[4].y - locs[3].y))
    end

    -- Preserve user-set tunables across recalibrations; only geometry is
    -- rewritten from the new GPS readings.
    local prev = {}
    if fs.exists("arm6_config.lua") then
        local ok, loaded = pcall(dofile, "arm6_config.lua")
        if ok and type(loaded) == "table" then prev = loaded end
    end
    local speed        = prev.SPEED or DEFAULT_SPEED
    local stepDuration = prev.STEP_DURATION

    local f = fs.open("arm6_config.lua", "w")
    f.writeLine("return {")
    f.writeLine(string.format("    BASE   = {x = %.4f, y = %.4f, z = %.4f},", bx, by, bz))
    f.writeLine(string.format("    BASE_H = %.4f,", bh))
    f.writeLine(string.format("    L1     = %.4f,", l1))
    f.writeLine(string.format("    L2     = %.4f,", l2))
    f.writeLine(string.format("    L3     = %.4f,", l3))
    f.writeLine(string.format("    SPEED  = %s,", tostring(speed)))
    if stepDuration then
        f.writeLine(string.format("    STEP_DURATION = %s,", tostring(stepDuration)))
    end
    f.writeLine("}")
    f.close()

    print("[CAL] arm6_config.lua saved.")
    local result = {BASE = {x = bx, y = by, z = bz}, BASE_H = bh,
                    L1 = l1, L2 = l2, L3 = l3, SPEED = speed}
    if stepDuration then result.STEP_DURATION = stepDuration end
    return result
end
