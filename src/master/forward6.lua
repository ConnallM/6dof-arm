-- forward6.lua : manual joint-angle controller for the 6DOF arm.
-- This is also the commissioning tool: jog each joint (j<n> 20 then j<n> 0)
-- and check it moves the right way (J1 yaw + = -Z toward -X; pitch + = toward
-- heading; roll + = J1's sense when vertical). Wrong way but returns to start:
-- set INVERT_READ and INVERT_DRIVE true in that joint.lua. Second jog runs
-- further away instead of returning: set INVERT_DRIVE only.

local arm = dofile("arm6.lua")

if not arm.openModem() then error("No wireless modem found!") end
arm.initSpeaker()
arm.waitAllOnline()
arm.loadCfg()  -- optional here: only SPEED/STEP_DURATION matter for jogging

print("=== 6DOF Manual Joint Controller ===")
print("Enter angles as: j1 j2 j3 j4 j5 j6")
print("Single joint:    j<n> <angle>   e.g. j4 90")
print("Or: zero | home | sync | quit")
print("------------------------------------")

while true do
    io.write("Angles: ")
    local raw = read()

    if raw == "quit" then
        return
    elseif raw == "zero" or raw == "home" then
        print("  Returning all joints to 0 (straight up)...")
        arm.syncAngles()
        arm.countdown()
        arm.moveTo({0, 0, 0, 0, 0, 0})
        arm.chime()
    elseif raw == "sync" then
        local n = arm.syncAngles()
        local c = arm.cur
        print(string.format("  %d/6 joints: %.1f %.1f %.1f %.1f %.1f %.1f",
            n, c[1], c[2], c[3], c[4], c[5], c[6]))
    elseif raw:match("^j[1-6]%s") then
        local n, a = raw:match("^j([1-6])%s+(-?[%d%.]+)")
        if n then
            local j = {}
            j[tonumber(n)] = tonumber(a)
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
    else
        local n = {}
        for w in raw:gmatch("%-?[%d%.]+") do n[#n+1] = tonumber(w) end
        if #n == 6 then
            local ok, bad = arm.checkLimits(n)
            if ok then
                arm.syncAngles()
                arm.countdown()
                arm.moveTo(n)
                arm.chime()
            else
                for _, b in ipairs(bad) do print("  BLOCKED: " .. b) end
            end
        else
            print("Bad input. Six angles, or j<n> <angle>, or zero.")
        end
    end
end
