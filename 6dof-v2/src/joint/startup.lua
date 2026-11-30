-- Clutch-arm joint: hold the clutch off immediately, then run joint.lua
-- (which powers it again first thing) and restart it if it crashes.
-- A crash (e.g. "No bearing found" at startup) is written to log.txt as
-- "Jn? CRASH ..." so it can be read from the PC, not just this screen.
for _, s in ipairs(redstone.getSides()) do
    redstone.setOutput(s, true)   -- every side, peripheral or not: powered clutch = no stress
end
-- Guard against a second copy driving the same clutch if startup is re-run.
if _G.__CL6_STARTUP_RAN then return end
_G.__CL6_STARTUP_RAN = true
local function logCrash(msg)
    pcall(function()
        local f = fs.open("log.txt", "a")
        f.writeLine(string.format("%d J? CRASH %s", os.epoch("utc"), tostring(msg)))
        f.close()
    end)
end
local lastMsg
while true do
    local fn, lerr = loadfile("joint.lua", nil, _ENV)
    local ok, err
    if fn then ok, err = pcall(fn) else ok, err = false, lerr end
    if not ok then
        printError(tostring(err))
        if err ~= lastMsg then logCrash(err) end   -- don't flood the log while it retries
        lastMsg = err
    end
    print("joint.lua stopped - clutch stays held, restarting in 5s")
    sleep(5)
end
