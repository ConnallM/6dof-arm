-- End effector for the 6DOF arm (computer 63). Ported from the 3DOF arm's EE
-- (computer 46), on ik6_* protocols. Announces as joint 0, provides the
-- tool-tip GPS reference for calibration, and drives an optional docking
-- connector via redstone.

local DOCK_SIDE = "top"  -- redstone OUTPUT powering the docking connector
local POLL      = 0.1    -- dock-status check cadence while armed

local function openModem()
    for _, side in ipairs({"top","bottom","left","right","front","back"}) do
        if peripheral.getType(side) == "modem" then
            rednet.open(side)
            return true
        end
    end
    return false
end

if not openModem() then error("No wireless modem found!") end

-- Find the docking connector peripheral: direct sides first, then any wired
-- modem network names. Optional — without one, dock commands are ignored.
local function findDock()
    for _, side in ipairs({"top","bottom","left","right","front","back"}) do
        if peripheral.getType(side) == "docking_connector" then
            return peripheral.wrap(side)
        end
    end
    for _, name in ipairs(peripheral.getNames()) do
        if peripheral.getType(name) == "docking_connector" then
            return peripheral.wrap(name)
        end
    end
    return nil
end

local dock = findDock()

-- Default state: dock unpowered. Only ik6_dock arms it.
rs.setOutput(DOCK_SIDE, false)
local armed = false

if dock then
    print("[EE] Online. Dock peripheral attached, disarmed.")
else
    print("[EE] Online. No docking_connector found; dock features disabled.")
end

local function announceReady()
    rednet.broadcast({joint = 0}, "ik6_ready")
end

announceReady()
local announceUntil = os.clock() + 10  -- keep re-announcing for 10s after boot

while true do
    -- Short rednet timeout so we can poll the dock status between messages.
    local _, msg, proto = rednet.receive(nil, POLL)

    -- While armed, ask the connector if it's connected. getConnectedName()
    -- returns "" when not docked. We notify the master immediately but DO NOT
    -- cut DOCK_SIDE — that's the master's job (via ik6_dock disarm) so the
    -- connector stays latched while the dock handshake settles.
    if armed and dock then
        local ok, name = pcall(function() return dock.getConnectedName() end)
        if ok and name and name ~= "" then
            armed = false
            rednet.broadcast({joint = 0, docked = true, name = name}, "ik6_docked")
            print(string.format("[EE] Docked to '%s'! Master notified; dock still powered.", name))
        end
    end

    if proto == nil then
        -- timeout: re-announce if still in the boot window
        if os.clock() < announceUntil then
            announceReady()
        end
    elseif proto == "ik6_reboot" then
        sleep(0.5)
        os.reboot()
    elseif proto == "ik6_sync" then
        announceReady()
        announceUntil = os.clock() + 10
    elseif proto == "ik6_dock" and type(msg) == "table" then
        if msg.state == "arm" then
            if dock then
                armed = true
                rs.setOutput(DOCK_SIDE, true)
                print("[EE] Dock armed (powered).")
            else
                print("[EE] Dock arm requested but no connector present.")
            end
        elseif msg.state == "disarm" then
            armed = false
            rs.setOutput(DOCK_SIDE, false)
            print("[EE] Dock disarmed (unpowered).")
        end
    elseif proto == "ik6_locate" then
        local sx, sy, sz, n = 0, 0, 0, 0
        for _ = 1, 3 do
            local x, y, z = gps.locate(3)
            if x then sx, sy, sz, n = sx + x, sy + y, sz + z, n + 1 end
            sleep(0.1)
        end
        if n > 0 then
            rednet.broadcast({joint = 0, x = sx/n, y = sy/n, z = sz/n}, "ik6_locate")
        else
            print("[EE] GPS fix failed!")
        end
    end
end
