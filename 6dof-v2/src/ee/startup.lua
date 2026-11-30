-- Clutch-arm end effector (computer 90). Position reference for checking
-- accuracy: answers cl6_locate with an averaged GPS fix of this computer.
-- Talks cl6_* only, so the old arm (ik6_*) is untouched.
if _G.__CL6_STARTUP_RAN then return end
_G.__CL6_STARTUP_RAN = true

local P       = "cl6_"
local SAMPLES = 5

local modem = peripheral.find("modem", function(_, m) return m.isWireless() end)
if not modem then error("No wireless/ender modem found") end
rednet.open(peripheral.getName(modem))

local function log(fmt, ...)
    local ok, line = pcall(string.format, fmt, ...)
    if not ok then line = fmt end
    pcall(function()
        if fs.exists("log.txt") and fs.getSize("log.txt") > 200 * 1024 then
            if fs.exists("log.old") then fs.delete("log.old") end
            fs.move("log.txt", "log.old")
        end
        local h = fs.open("log.txt", "a")
        h.writeLine(string.format("%d E ", os.epoch("utc")) .. line)
        h.close()
    end)
end

-- Average several fixes and report the spread, so a noisy fix is visible
-- instead of being mistaken for arm error.
local function locate()
    local xs, ys, zs = {}, {}, {}
    for _ = 1, SAMPLES do
        local x, y, z = gps.locate(2)
        if x then xs[#xs + 1], ys[#ys + 1], zs[#zs + 1] = x, y, z end
        sleep(0.05)
    end
    local n = #xs
    if n == 0 then return nil end
    local function mean(t) local s = 0 for _, v in ipairs(t) do s = s + v end return s / n end
    local mx, my, mz = mean(xs), mean(ys), mean(zs)
    local spread = 0
    for i = 1, n do
        local d = math.sqrt((xs[i] - mx)^2 + (ys[i] - my)^2 + (zs[i] - mz)^2)
        if d > spread then spread = d end
    end
    return mx, my, mz, spread, n
end

term.clear() term.setCursorPos(1, 1)
print("[EE] online (cl6). Waiting for locate requests...")
log("BOOT")
rednet.broadcast({joint = 0}, P .. "ready")

local function mainEE()
while true do
    local _, msg, proto = rednet.receive()
    if proto == P .. "reboot" and (type(msg) ~= "table" or not msg.joint or msg.joint == 0) then
        log("REBOOT") os.reboot()
    elseif proto == P .. "sync" then
        rednet.broadcast({joint = 0}, P .. "ready")
    elseif proto == P .. "locate" and type(msg) == "table" and msg.request then
        local x, y, z, spread, n = locate()
        if x then
            print(string.format("%.3f %.3f %.3f  (+/-%.3f, %d fixes)", x, y, z, spread, n))
            log("LOC x=%.3f y=%.3f z=%.3f spread=%.3f n=%d", x, y, z, spread, n)
            rednet.broadcast({joint = 0, x = x, y = y, z = z, spread = spread, n = n}, P .. "locate")
        else
            print("GPS fix failed")
            log("LOC fail")
            rednet.broadcast({joint = 0, fail = true}, P .. "locate")
        end
    end
end
end

-- Body telemetry for body 6 (the part J6 turns) runs alongside the locate service.
local tele = dofile("tele.lua")
parallel.waitForAny(mainEE, function() tele.loop(P, 6) end)
