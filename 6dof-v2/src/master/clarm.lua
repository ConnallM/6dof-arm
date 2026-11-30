-- clarm: test terminal for the clutch prototype arm (master 89).
-- Joints J1..J6 = computers 83..88, end effector = 90. cl6_* protocols only,
-- so the old arm on ik6_* (master 57) never hears these commands.
-- Joint space moves, plus IK demos (cdemo.lua: points, trace, dance). Every move is checked against a voxel model of the
-- arm built from clarm.nbt (armkin.lua) and timed so all joints arrive together.

local P = "cl6_"
local NJ = 6
local maxRpm               -- cruise cap, set below to the bearing limit ("slow" = 1, "speed n")
local FAST_RPM             -- "fast" = the bearing limit; the ramps decide the real speed
local settleAfter = false   -- wait for the arm to stop swinging after every move ("settle on|off")
local prof = dofile("profile.lua")   -- shared motion profile (same file on every joint)
local rampT = prof.RAMP_T   -- s per speed ramp (profile.lua explains the choice); "ramp <s>" to change
-- Default to the RSC limit (256). Each joint clamps it to what its bearing allows
-- (prof.capRsc: 96 / gear), and with 1 s ramps a 180 deg move only peaks around
-- 30 bearing RPM anyway. Geared joints are where the high RSC speeds get used.
maxRpm = prof.RSC_MAX
FAST_RPM = prof.RSC_MAX
local kin  = dofile("armkin.lua")    -- voxel model: self-collision / ground / joint limits
local dyn  = dofile("dyn.lua")       -- dynamics model + ring-down measurement (cc_sable telemetry)
local ik   = dofile("ik.lua")        -- inverse kinematics on the same model
ik.init(kin)
local markers = dofile("markers.lua")   -- demo marker blocks (world coords)
local cdemo = dofile("cdemo.lua")    -- points / trace / dance demos
ik.yield = cdemo.yield
kin.yield = cdemo.yield
-- Keep every move out of the demo markers and the builds next to the arm.
do
    local obs = markers.all()
    for _, b in ipairs(dofile("worldobs.lua")) do obs[#obs + 1] = b end
    kin.setObstacles(obs, ik.toSchem)
end

-- ---------- logging ----------
-- Same format as the joints/EE ("epoch_ms WHO EVENT ..."), os.epoch("utc") is
-- shared real time, so all eight logs merge into one timeline. Every command
-- typed (CMD) and every line printed (OUT) is recorded. Never throws.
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
    pcall(function()
        logH.writeLine(string.format("%d M ", os.epoch("utc")) .. line)
        logH.flush()
        logBytes = logBytes + #line + 20
        if logBytes > LOG_MAX then logH.close() openLog() end
    end)
end
pcall(openLog)
local _print = print
local function print(...)
    _print(...)
    local parts = {}
    for i = 1, select("#", ...) do parts[#parts + 1] = tostring(select(i, ...)) end
    for l in table.concat(parts, " "):gmatch("[^\n]+") do LOG("OUT %s", l) end
end
LOG("START clarm")

-- ---------- master power clutch ----------
-- The redstone relay on this computer's wired network IS the master clutch (all
-- six relay sides together). Powered = clutch disconnected = arm has NO kinetic
-- power. It starts OFF (startup.lua does this at boot too) and 'power on' only
-- releases it once all six joints report their own clutches held. With no relay,
-- falls back to this computer's own sides.
local outs, relayNames = {}, {}
for _, n in ipairs(peripheral.getNames()) do
    if peripheral.getType(n) == "redstone_relay" then
        relayNames[#relayNames + 1] = n
        local r = peripheral.wrap(n)
        for _, s in ipairs(redstone.getSides()) do outs[#outs + 1] = function(on) r.setOutput(s, on) end end
    end
end
if #outs == 0 then
    print("WARNING: no redstone relay - master clutch uses this computer's own sides")
    for _, s in ipairs(redstone.getSides()) do
        outs[#outs + 1] = function(on) redstone.setOutput(s, on) end
    end
end
local powered = false
local needSync = true      -- re-read joint angles before the next move (cleared after a clean move)
local function powerOff()
    for _, f in ipairs(outs) do f(true) end
    if powered then LOG("POWER off") end
    needSync = true
    powered = false
end
local function powerOnRaw() for _, f in ipairs(outs) do f(false) end powered = true LOG("POWER on") end
powerOff()
if #relayNames > 0 then
    for _, s in ipairs(redstone.getSides()) do redstone.setOutput(s, false) end   -- relay is the clutch
end

local modem = peripheral.find("modem", function(_, m) return m.isWireless() end)
if not modem then error("No wireless/ender modem found") end
rednet.open(peripheral.getName(modem))

local angles, online, info = {}, {}, {}
local eeOnline = false

local function sync(timeout)
    online, eeOnline = {}, false
    rednet.broadcast({}, P .. "sync")
    local deadline = os.clock() + (timeout or 1.5)
    while true do
        local rem = deadline - os.clock()
        if rem <= 0 then break end
        local id, m = rednet.receive(P .. "ready", rem)
        if not id then break end
        if type(m) == "table" then
            if m.joint == 0 then eeOnline = true
            elseif m.joint then
                online[m.joint] = true
                angles[m.joint] = m.angle
                info[m.joint] = {held = m.held, clutch = m.clutch, sign = m.sign, id = id,
                    relays = m.relays or 0, needIdent = m.need_ident and true or false}
            end
        end
    end
end

local function printStatus()
    for j = 1, NJ do
        if online[j] then
            local s = info[j].sign
            print(string.format(" J%d  %8.2f  %s via %s  dir %s  (#%d)", j, angles[j],
                info[j].held and "held" or "ENGAGED", tostring(info[j].clutch), s == 0 and "unlearned" or tostring(s), info[j].id))
        else
            print(string.format(" J%d  OFFLINE", j))
        end
    end
    print(" EE  " .. (eeOnline and "online" or "OFFLINE"))
    print(" MASTER POWER " .. (powered and "ON" or "off"))
    print(string.format(" max RPM %d%s", maxRpm, maxRpm == 1 and " (constant 1 RPM test mode)" or ""))
end

local function shortestDelta(a, b)
    local d = (b - a) % 360
    if d > 180 then d = d - 360 end
    return d
end

-- Send targets {[j]=angle} with one shared duration so the joints finish
-- roughly together, then wait for every cl6_done. Space bar = emergency stop.
-- Release the master clutch only when every joint is online and holding its clutch.
local function powerOn()
    sync(2)
    local bad = {}
    for j = 1, NJ do
        if not online[j] then bad[#bad + 1] = "J" .. j .. " offline"
        elseif not info[j].held then bad[#bad + 1] = "J" .. j .. " clutch not held" end
    end
    if #bad > 0 then
        powerOff()
        print("Master power stays OFF: " .. table.concat(bad, ", "))
        return false
    end
    powerOnRaw()
    print("Master power ON")
    return true
end

local FAULTS = {stall = true, wrongway = true, error = true, timeout = true, bearing_lost = true, noident = true}

-- One shared duration for every joint so they all arrive together: the time the
-- slowest joint needs at max RPM under the same profile the joints drive with
-- (profile.lua). Each joint then picks its own cruise RPM to fill it.
local function planDuration(deltas)
    local d = 0
    for j, delta in pairs(deltas) do d = math.max(d, prof.sim(j, math.abs(delta), maxRpm, rampT)) end
    return d
end

local function rawMove(targets)
    local deltas, list = {}, {}
    for j, a in pairs(targets) do
        list[#list + 1] = j
        deltas[j] = shortestDelta(angles[j], a)
    end
    table.sort(list)
    if #list == 0 then return {} end
    local duration = planDuration(deltas)
    for _, j in ipairs(list) do
        rednet.broadcast({joint = j, angle = targets[j], duration = duration, max_rpm = maxRpm, ramp = rampT}, P .. "arm")
        LOG("SEND J%d tgt=%.2f from=%.2f dur=%.2f maxrpm=%d cruise=%d", j, targets[j], angles[j] or 0, duration,
            maxRpm, prof.cruiseFor(j, math.abs(deltas[j]), duration, maxRpm, rampT))
    end
    local t0 = os.clock()
    -- profiled move + up to two 1 RPM correction passes, plus margin
    local timer = os.startTimer(duration * 2 + 20)
    local pending, results = #list, {}
    local waiting = {}
    for _, j in ipairs(list) do waiting[j] = true end
    print(string.format("moving %d joint(s), plan %.1fs at max %d RPM  [space = STOP]", #list, duration, maxRpm))
    while pending > 0 do
        local e, a, b, c = os.pullEvent()
        if e == "rednet_message" and c == P .. "done" and type(b) == "table" and waiting[b.joint] then
            waiting[b.joint] = nil
            pending = pending - 1
            angles[b.joint] = b.angle
            b.t = os.clock() - t0
            results[b.joint] = b
            LOG("DONE J%d ang=%.2f tgt=%.2f miss=%.2f why=%s t=%.2f", b.joint, b.angle or 0, b.target or 0,
                b.miss or 0, tostring(b.why), b.t)
        elseif e == "key" and a == keys.space then
            powerOff()
            rednet.broadcast({}, P .. "stop")
            print("STOP: master power off, clutches released")
        elseif e == "timer" and a == timer then
            for j in pairs(waiting) do print("J" .. j .. " timed out") end
            powerOff()
            rednet.broadcast({}, P .. "stop")
            print("Master power OFF (timeout)")
            break
        end
    end
    for _, r in pairs(results) do
        if FAULTS[r.why] and powered then
            powerOff()
            print("Master power OFF: J" .. r.joint .. " reported " .. r.why)
        end
    end
    local first, last = math.huge, 0
    for _, j in ipairs(list) do
        local r = results[j]
        if r then
            if r.why == "ok" then first, last = math.min(first, r.t), math.max(last, r.t) end
            print(string.format(" J%d  -> %8.2f  got %8.2f  miss %+.2f  %.1fs %s", j, r.target, r.angle, r.miss, r.t,
                (r.why == "ok" or r.why == "small") and "" or ("[" .. tostring(r.why) .. "]")))
        end
    end
    local clean = powered
    for _, j in ipairs(list) do
        local r = results[j]
        if not r or (r.why ~= "ok" and r.why ~= "small") then clean = false end
    end
    needSync = not clean
    if settleAfter and powered then
        local waited, rate = dyn.settle(6)
        if waited then
            print(string.format(" settled in %.2fs (%.3f rad/s)", waited, rate))
            LOG("SETTLE t=%.2f rate=%.4f", waited, rate)
        end
    end
    if last > 0 and first < math.huge then
        print(string.format(" arrivals spread %.2fs (plan %.2fs)", last - first, duration))
        LOG("ARRIVE spread=%.2f plan=%.2f last=%.2f", last - first, duration, last)
    end
    return results
end

-- Safe move: refuses poses / paths the voxel model says collide, and splits a
-- move whose limited joint would otherwise take the short way round through
-- its limit (joints always turn the short way).
local function move(targets, opts)
    opts = opts or {}
    if not powered and not powerOn() then return {} end   -- auto power on (re-checks every clutch is held)
    local known = true
    for j = 1, NJ do if angles[j] == nil or not online[j] then known = false end end
    if needSync or not known then sync(1) end
    for j in pairs(targets) do
        if info[j] and info[j].needIdent then
            print("J" .. j .. " doesn't know which relay is its clutch yet - run: ident")
            return {}
        end
    end
    local from, to = {}, {}
    for j = 1, NJ do
        if not online[j] then
            if targets[j] then print("J" .. j .. " is offline - not moving") return {} end
        end
        from[j] = angles[j] or 0
        to[j] = targets[j] or from[j]
    end
    if not opts.unsafe then
        local why = kin.poseProblem(to)
        if why then print("REFUSED: target pose unsafe - " .. why) LOG("REFUSE pose %s", why) return {} end
        local pwhy, at = kin.pathProblem(from, to)
        if pwhy then
            print("REFUSED: path unsafe - " .. pwhy)
            print(string.format("  at J=%.0f %.0f %.0f %.0f %.0f %.0f", at[1], at[2], at[3], at[4], at[5], at[6]))
            LOG("REFUSE path %s", pwhy)
            return {}
        end
    end
    -- limited joint moving more than 180: go via the midpoint so the joint's
    -- shortest-way turn matches the checked path
    for j = 1, NJ do
        local lim = kin.LIMITS[j]
        if (lim[1] > -180 or lim[2] < 180) and math.abs(to[j] - from[j]) > 180 then
            local via = {}
            for k = 1, NJ do via[k] = targets[k] and (from[k] + (to[k] - from[k]) / 2) or nil end
            LOG("SPLIT J%d %.1f -> %.1f via %.1f", j, from[j], to[j], via[j])
            local r1 = rawMove(via)
            if not powered then return r1 end
            return rawMove(targets)
        end
    end
    return rawMove(targets)
end

-- ---------- smooth trajectories (traces, dance) ----------
-- qs = list of full poses (unwrapped degrees), one every dt seconds. The arm
-- first moves precisely to qs[1]; then every joint that moves gets its own
-- angle list and a shared start time, follows it with its clutch engaged, and
-- lands the last angle precisely. Joints that don't move stay held. Space =
-- stop. opts.beat(t0) runs alongside (music). Returns the joints' cl6_tdone
-- replies (with the angles they actually had at every sample), or nil.
local TRAJ_FAULTS = {stall = true, wrongway = true, error = true, timeout = true, bearing_lost = true,
    trackerr = true, far = true, nosign = true, badtraj = true, stopped = true, noident = true}

local function runTraj(qs, dt, opts)
    opts = opts or {}
    local n = #qs
    if n < 2 then return nil end
    local moving = {}
    for j = 1, NJ do
        for i = 2, n do
            if math.abs(qs[i][j] - qs[1][j]) > 0.05 then moving[#moving + 1] = j break end
        end
    end
    local start = {}
    for j = 1, NJ do start[j] = ik.norm180(qs[1][j]) end
    move(start)
    if not powered then return nil end
    sync(1)
    for j = 1, NJ do
        if not online[j] or math.abs(shortestDelta(angles[j] or 0, start[j])) > 0.5 then
            print(string.format("J%d isn't at the trajectory start (%.2f vs %.2f) - not starting", j, angles[j] or 0, start[j]))
            return nil
        end
    end
    if #moving == 0 then return {} end
    local t0 = os.epoch("utc") + 800
    for _, j in ipairs(moving) do
        local series = {}
        for i = 1, n do series[i] = qs[i][j] end
        rednet.broadcast({joint = j, t0 = t0, dt = dt, q = series}, P .. "traj")
    end
    local dur = (n - 1) * dt
    LOG("TRAJ send joints=%s n=%d dt=%.2f dur=%.1f", table.concat(moving, ","), n, dt, dur)
    print(string.format("following a %.1fs trajectory on %d joint(s)  [space = STOP]", dur, #moving))
    local results, waiting, pending = {}, {}, #moving
    for _, j in ipairs(moving) do waiting[j] = true end
    local function collect()
        local timer = os.startTimer(dur + 25)
        while pending > 0 do
            local e, a, b, c = os.pullEvent()
            if e == "rednet_message" and c == P .. "tdone" and type(b) == "table" and waiting[b.joint] then
                waiting[b.joint] = nil
                pending = pending - 1
                angles[b.joint] = b.angle
                results[b.joint] = b
                LOG("TDONE J%d ang=%.2f miss=%.2f why=%s max_err=%.3f rms=%.3f track_miss=%.3f", b.joint, b.angle or 0,
                    b.miss or 0, tostring(b.why), b.max_err or 0, b.rms or 0, b.track_miss or 0)
                if TRAJ_FAULTS[b.why] and powered then
                    powerOff()
                    rednet.broadcast({}, P .. "stop")
                    print("Master power OFF: J" .. b.joint .. " reported " .. tostring(b.why))
                end
            elseif e == "key" and a == keys.space then
                powerOff()
                rednet.broadcast({}, P .. "stop")
                print("STOP: master power off, clutches released")
            elseif e == "timer" and a == timer then
                for j in pairs(waiting) do print("J" .. j .. " timed out") end
                powerOff()
                rednet.broadcast({}, P .. "stop")
                print("Master power OFF (timeout)")
                return
            end
        end
    end
    if opts.beat then parallel.waitForAny(collect, function() opts.beat(t0) end) else collect() end
    needSync = true
    return results
end

-- ---------- ident: which relay is the clutch (joints with 2+ relays) ----------
-- Joints J1/J4/J6 have a second relay that keeps a gearshift powered. They work
-- it out from the wiring at boot; `ident` checks it by movement instead (each
-- joint drops one relay at a time with its RSC turning slowly - only the clutch
-- relay makes the bearing move, ~1 deg) and saves the answer on the joint.
local function ident(only)
    sync(2)
    local list = {}
    for j = 1, NJ do
        if online[j] and (info[j].relays or 0) > 1 and (not only or only == j) then list[#list + 1] = j end
    end
    if #list == 0 then print("No joint has more than one relay - nothing to identify") return true end
    if not powered and not powerOn() then return false end
    for _, j in ipairs(list) do
        print(string.format("J%d: dropping its %d relays one at a time (expect a ~1 deg twitch)...", j, info[j].relays))
        rednet.broadcast({joint = j}, P .. "ident")
        local m
        local deadline = os.clock() + 12
        while true do
            local rem = deadline - os.clock()
            if rem <= 0 then m = nil break end
            local _, mm = rednet.receive(P .. "identd", rem)
            if not mm then m = nil break end
            if type(mm) == "table" and mm.joint == j then m = mm break end
        end
        if not m then print("  J" .. j .. " didn't answer - master power off") powerOff() return false end
        LOG("IDENT J%d result=%s clutch=%s report=%s", j, tostring(m.result), tostring(m.clutch), tostring(m.report))
        print(string.format("  J%d: %s  clutch = %s   (moved: %s)", j,
            m.result == "changed" and "CORRECTED the wiring guess" or tostring(m.result), tostring(m.clutch), tostring(m.report)))
        if m.result ~= "ok" and m.result ~= "changed" and m.result ~= "single" then
            print("  J" .. j .. ": couldn't tell (no relay or more than one moved it) - master power off")
            powerOff()
            return false
        end
    end
    needSync = true
    sync(1.5)
    return true
end

local function where()
    local waited, rate = dyn.settle(6)   -- a fix taken mid-swing measures the swing, not the pose
    if waited then LOG("SETTLE before_fix t=%.2f rate=%.4f", waited, rate) end
    rednet.broadcast({request = true}, P .. "locate")
    local deadline = os.clock() + 6
    while true do
        local rem = deadline - os.clock()
        if rem <= 0 then print("EE did not answer (is computer 90 on, and GPS hosts in range?)") return nil end
        local id, m = rednet.receive(P .. "locate", rem)
        if id and type(m) == "table" and m.joint == 0 then
            if m.fail then print("EE: GPS fix failed") return nil end
            LOG("EE x=%.3f y=%.3f z=%.3f spread=%.3f n=%d", m.x, m.y, m.z, m.spread or 0, m.n or 0)
            print(string.format(" EE  %.3f %.3f %.3f  (+/-%.3f over %d fixes)", m.x, m.y, m.z, m.spread, m.n))
            -- compare with where the model says the EE should be for the current joint angles
            local q = {} for j = 1, NJ do q[j] = angles[j] or 0 end
            local px, py, pz = kin.eeWorld(q)
            m.err = math.sqrt((m.x - px)^2 + (m.y - py)^2 + (m.z - pz)^2)
            print(string.format(" model %.3f %.3f %.3f  -> off by %.3f blocks", px, py, pz, m.err))
            LOG("EE model x=%.3f y=%.3f z=%.3f err=%.3f", px, py, pz, m.err)
            return m
        end
    end
end

-- Step test for one joint: out-and-back moves of shrinking size, so you can see
-- the miss at each step size and whether returning to the start is repeatable.
local function test(j, steps)
    sync(1)
    if not online[j] then print("J" .. j .. " offline") return end
    local a0 = angles[j]
    local sizes = steps or {10, 5, 2, 1, 0.5}
    local sum, n, worst = 0, 0, 0
    for _, s in ipairs(sizes) do
        for _, t in ipairs({a0 + s, a0, a0 - s, a0}) do
            local r = move({[j] = t})[j]
            if not r or not powered then print("aborted") return end
            local m = math.abs(r.miss)
            sum, n, worst = sum + m, n + 1, math.max(worst, m)
        end
    end
    print(string.format("J%d test: %d moves, mean |miss| %.2f, worst %.2f deg (at max RPM %d)", j, n, sum / n, worst, maxRpm))
end

-- Repeatability: go to a pose, locate EE, go home, come back, locate again.
local function repeatability(targets, reps)
    local pts = {}
    for i = 1, reps do
        local home = {}
        for j in pairs(targets) do home[j] = 0 end
        move(home)
        move(targets)
        if not powered then print("aborted") return end
        sleep(0.5)
        local p = where()
        if p then pts[#pts + 1] = p end
    end
    if #pts < 2 then return end
    local mx, my, mz = 0, 0, 0
    for _, p in ipairs(pts) do mx, my, mz = mx + p.x, my + p.y, mz + p.z end
    mx, my, mz = mx / #pts, my / #pts, mz / #pts
    local worst = 0
    for _, p in ipairs(pts) do
        worst = math.max(worst, math.sqrt((p.x - mx)^2 + (p.y - my)^2 + (p.z - mz)^2))
    end
    print(string.format("EE repeatability over %d runs: worst %.3f blocks from mean", #pts, worst))
end

local function parsePose(words, from)
    local t = {}
    for j = 1, NJ do
        local w = words[from + j - 1]
        if w and w ~= "_" then
            local v = tonumber(w)
            if not v then return nil end
            t[j] = v
        end
    end
    return t
end

-- ---------- assemble: first turn of a swivel bearing, done safely ----------
-- A swivel bearing assembles its glued blocks the first time its cog turns.
-- That moves every computer and redstone relay riding on it: the computers
-- reboot and the relays reset to unpowered, so every joint above lets go of its
-- clutch at once. With master power on, they all start driving together and the
-- arm breaks. Here power is OFF before anything moves; only the target joint is
-- engaged; power is pulsed for ~2 ticks to start the assembly, cut again before
-- the moved relays matter, and we wait for every joint to be back and holding.
local ASM_PULSE = 0.1      -- s of master power (2 ticks)

-- Quiet every joint except `except`: RSC 0 + clutch relay off (see joint.lua).
-- Needed because before a bearing assembles, the next joint's clutch relay is a
-- plain world block that can power this joint's clutch through a neighbour.
local function quiet(except, on)
    rednet.broadcast({except = except, on = on}, P .. "quiet")
    local want, got = 0, {}
    for j = 1, NJ do if j ~= except and online[j] then want = want + 1 end end
    local deadline = os.clock() + 3
    local n = 0
    while n < want do
        local rem = deadline - os.clock()
        if rem <= 0 then break end
        local _, m2 = rednet.receive(P .. "quieted", rem)
        if not m2 then break end
        if type(m2) == "table" and m2.joint and not got[m2.joint] then got[m2.joint] = true n = n + 1 end
    end
    LOG("QUIET %s except J%d acks=%d/%d", on and "on" or "off", except, n, want)
    return n >= want
end

local function assemble(j)
    powerOff()
    sync(2)
    for k = 1, NJ do
        if not online[k] then print("J" .. k .. " offline - not assembling") return false end
        if k ~= j and not info[k].held then print("J" .. k .. " clutch not held - not assembling") return false end
    end
    rednet.broadcast({joint = j}, P .. "assemble")
    local ack = false
    local deadline = os.clock() + 3
    while os.clock() < deadline do
        local _, m = rednet.receive(P .. "asmack", deadline - os.clock())
        if type(m) == "table" and m.joint == j then ack = true break end
    end
    if not ack then print("J" .. j .. " did not acknowledge assemble") return false end
    if not quiet(j, true) then quiet(j, false) print("Some joints didn't go quiet - not assembling") return false end
    LOG("ASSEMBLE J%d pulse=%.2f", j, ASM_PULSE)
    powerOnRaw()
    sleep(ASM_PULSE)
    powerOff()
    quiet(j, false)
    rednet.broadcast({joint = j}, P .. "asmdone")
    print(string.format("J%d: pulsed %.2fs, waiting for the computers above it to come back...", j, ASM_PULSE))
    -- computers carried by the new sub-level reboot; give them time, then confirm
    local t0 = os.clock()
    while true do
        sleep(1)
        sync(1.5)
        local ok, waitingFor = true, {}
        for k = 1, NJ do
            if not online[k] or not info[k].held then ok = false waitingFor[#waitingFor + 1] = "J" .. k end
        end
        if ok then break end
        if os.clock() - t0 > 20 then
            print("Still waiting on " .. table.concat(waitingFor, ", ") .. " after 20s - giving up")
            return false
        end
    end
    print(string.format("J%d assembled step done, all joints holding (J%d at %.2f)", j, j, angles[j] or 0))
    return true
end

-- Top-down so each assembly carries as little as possible.
local function assembleAll()
    for j = NJ, 1, -1 do
        if not assemble(j) then print("Stopped at J" .. j) return false end
    end
    print("All joints assembled. Master power is off - next move turns it on.")
    return true
end

-- ---------- demo: exercise every joint and measure accuracy ----------
-- Joint space only (no IK yet). Amplitudes are deliberately modest because the
-- new arm's collision limits haven't been measured; raise them once you've seen
-- the arm clear everything. Joint types (from the build): J1 yaw, J2 pitch,
-- J3 pitch, J4 roll, J5 pitch, J6 roll.
local DEMO_AMP = {45, 20, 30, 45, 30, 90}       -- single-joint sweep: 0 -> +A -> 0 -> -A -> 0
local DEMO_POSES = {                            -- combined poses, each visited twice for EE repeatability
    {30,  15,  25,  30,  20,  45},
    {-30, -15, -25, -30, -20, -45},
    {0,   20, -30,  45,  25,  90},
}

local function demo()
    sync(2)
    local missing = {}
    for j = 1, NJ do if not online[j] then missing[#missing + 1] = "J" .. j end end
    if #missing > 0 then print("Demo needs every joint online; missing " .. table.concat(missing, ", ")) return end

    local stats = {}
    for j = 1, NJ do stats[j] = {n = 0, sum = 0, worst = 0, faults = 0} end
    local t0 = os.clock()
    LOG("DEMO start maxrpm=%d", maxRpm)

    -- One demo move: record each joint's miss; false = stop/fault, abort the demo.
    local function dmove(targets, label)
        print(">> " .. label)
        local res = move(targets)
        if not powered then return false end      -- space / fault / leak cut power
        for j in pairs(targets) do
            local r = res[j]
            if not r then stats[j].faults = stats[j].faults + 1 return false end
            local m = math.abs(r.miss or 0)
            local s = stats[j]
            s.n, s.sum, s.worst = s.n + 1, s.sum + m, math.max(s.worst, m)
            if r.why ~= "ok" and r.why ~= "small" then s.faults = s.faults + 1 end   -- small = already on target
        end
        return true
    end
    local function home(label)
        local t = {} for j = 1, NJ do t[j] = 0 end
        return dmove(t, label or "home")
    end
    local function pose(p) local t = {} for j = 1, NJ do t[j] = p[j] end return t end

    local aborted = false
    -- Phase 1: start from home
    if not home("start at home") then aborted = true end
    -- Phase 2: each joint on its own, tip first (J6 -> J1), so the lightest joints
    -- prove themselves before the heavy base joints swing the whole arm. Each
    -- joint's first move also learns its drive direction.
    for j = NJ, 1, -1 do                         -- tip first: J6 -> J1
        if aborted then break end
        local a = DEMO_AMP[j]
        for _, t in ipairs({a, 0, -a, 0}) do
            if not dmove({[j] = t}, string.format("J%d -> %g", j, t)) then aborted = true break end
        end
    end
    -- Phase 3: combined poses, each visited twice with home in between; EE position each time
    local eePts = {}
    for rep = 1, 2 do
        for i, p in ipairs(DEMO_POSES) do
            if aborted then break end
            if not dmove(pose(p), string.format("pose %d (visit %d)", i, rep)) then aborted = true break end
            sleep(0.5)                              -- let the arm stop swaying before the GPS fix
            local e = eeOnline and where() or nil
            if e then eePts[i] = eePts[i] or {} table.insert(eePts[i], e) end
            if not home("home") then aborted = true break end
        end
    end
    if not aborted then home("finish at home") end

    -- Summary
    print("")
    print(aborted and "DEMO ABORTED - partial results:" or "DEMO COMPLETE")
    print(string.format(" %.0fs at max %d RPM", os.clock() - t0, maxRpm))
    print(" joint  moves  mean|miss|  worst  faults")
    for j = 1, NJ do
        local s = stats[j]
        print(string.format("  J%d    %3d     %5.2f     %5.2f   %d", j, s.n, s.n > 0 and s.sum / s.n or 0, s.worst, s.faults))
        LOG("DEMO J%d moves=%d mean=%.3f worst=%.3f faults=%d", j, s.n, s.n > 0 and s.sum / s.n or 0, s.worst, s.faults)
    end
    for i = 1, #DEMO_POSES do
        local pts = eePts[i]
        if pts and #pts >= 2 then
            local a, b = pts[1], pts[2]
            local d = math.sqrt((a.x - b.x)^2 + (a.y - b.y)^2 + (a.z - b.z)^2)
            print(string.format(" pose %d EE repeat error %.3f blocks (GPS +/-%.3f)", i, d,
                math.max(a.spread or 0, b.spread or 0)))
            LOG("DEMO pose%d ee_repeat=%.3f", i, d)
        end
    end
    if not eeOnline then print(" (EE offline - no position check)") end
    LOG("DEMO %s", aborted and "aborted" or "done")
end

dyn.init({P = P, NJ = NJ, kin = kin, prof = prof, move = move, sync = sync, angles = angles,    LOG = LOG, print = print, getMaxRpm = function() return maxRpm end, getRamp = function() return rampT end})
cdemo.init({kin = kin, ik = ik, markers = markers, move = move, runTraj = runTraj, sync = sync, angles = angles,
    where = where, LOG = LOG, print = print, isPowered = function() return powered end,
    eeOnline = function() return eeOnline end})
local HELP = [[
status              joints, clutches, EE, master power
power on | off      master power (auto-on at start and before moves;
                    needs all 6 clutches held; faults cut it at once)
j <n> <deg>         move joint n to an absolute angle
jr <n> <deg>        move joint n by a relative amount
pose a1 .. a6       move several joints together (_ = leave)
home                all joints to 0
test <n>            out-and-back step test on joint n
demo                every joint, then combined poses + EE repeatability
markers             how to place / clear the demo marker blocks
points              touch every red marker
trace square|circle [hover] [speed]
                    glide the tip around the lime square / blue ring
                    (hover: blocks above them, default 1; speed: blocks/s, default 1.5)
dance [beats]       mechanical-arm jukebox rave (default 32 beats)
touch x y z         touch the top (or a side) of any world block
replan              forget saved demo plans (after changing markers/model)
assemble <n|all>    first turn of a bearing, safely (all = J6 down to J1)
spin <n> [s] [rpm] [quiet]
                    diagnostic: hold joint n's clutch engaged for s seconds
                    (default 6) at a slow RSC speed (default 2) - watch the drive;
                    quiet = every other joint at RSC 0 with its clutch relay off
ident [n]           find each joint's clutch relay by movement (joints with a
                    second, always-on gearshift relay; runs by itself if needed)
where               EE GPS position vs where the model says it should be
check a1 .. a6      would this pose collide? (_ = current angle)
limits              joint limits from the voxel model
dyn                 predicted oscillation / damping / sag per joint
ring <n> [deg]      step joint n and measure the real ring-down (default 20)
rep <reps> a1..a6   EE repeatability at a pose (home between)
slow | fast         max 1 RPM | max (bearing limit, default; ramps set real speed)
speed <rpm>         set max RSC RPM (1-256; each joint caps at 96 / its gear)
ramp <s>            speed-ramp length (default 1.0; longer = less ringing, slower)
settle on|off       wait for the arm to stop swinging after each move
stop                master power off + release every clutch
outputs             show what every side is outputting (debug)
(a joint that moves while held = clutch not wired: power cuts automatically)
recal [n]           forget drive direction (relearned next move)
reboot [n]          reboot joints (cuts master power first)
help | quit         (quit / Ctrl+T also cut master power)]]

-- One command line, from the keyboard or the remote file. Returns "quit" to exit.
local busy = false   -- only one command runs at a time (keyboard and remote share it)
local function runCommand(line)
        local w = {}
        for s in (line or ""):gmatch("%S+") do w[#w + 1] = s end
        local cmd = w[1]
        local n = tonumber(w[2])
        if cmd == nil then
        elseif cmd == "help" then print(HELP)
        elseif cmd == "quit" or cmd == "exit" then return "quit"
        elseif cmd == "status" then sync(1.5) printStatus()
        elseif cmd == "power" and w[2] == "on" then powerOn()
        elseif cmd == "power" and w[2] == "off" then powerOff() print("Master power off")
        elseif cmd == "outputs" then
            for _, s in ipairs(redstone.getSides()) do
                print(string.format(" %-6s out=%-5s  %s", s, tostring(redstone.getOutput(s)),
                    peripheral.getType(s) or "-"))
            end
            for _, r in ipairs(relayNames) do
                local rp = peripheral.wrap(r)
                print(string.format(" relay %s top=%s (master clutch)", r, tostring(rp.getOutput("top"))))
            end
            print(" master power " .. (powered and "ON (clutch unpowered)" or "off (clutch powered)"))
        elseif cmd == "j" and n and tonumber(w[3]) then move({[n] = tonumber(w[3])})
        elseif cmd == "jr" and n and tonumber(w[3]) then
            sync(1)
            if angles[n] then move({[n] = angles[n] + tonumber(w[3])}) else print("J" .. n .. " offline") end
        elseif cmd == "pose" then
            local t = parsePose(w, 2)
            if t then move(t) else print("usage: pose a1 a2 a3 a4 a5 a6 (_ to skip)") end
        elseif cmd == "home" then
            local t = {} for j = 1, NJ do t[j] = 0 end move(t)
        elseif cmd == "test" and n then test(n)
        elseif cmd == "demo" then demo()
        elseif cmd == "ident" then ident(n)
        elseif cmd == "spin" and n then
            -- diagnostic: hold joint n's clutch engaged at a slow speed for a few seconds
            local secs = math.max(0.5, math.min(15, tonumber(w[3]) or 6))
            local rpm = math.max(-8, math.min(8, math.floor(tonumber(w[4]) or 2)))
            local hush = (w[5] == "quiet")
            sync(1)
            local maxDeg = math.abs(rpm) * 6 * prof.gear(n) * secs + 2
            for _, sgn in ipairs({1, -1}) do
                local q = {} for j = 1, NJ do q[j] = angles[j] or 0 end
                q[n] = q[n] + sgn * maxDeg
                local why = kin.poseProblem(q)
                if why then print(string.format("spin refused: J%d up to %+.0f deg could be unsafe - %s", n, sgn * maxDeg, why)) return end
            end
            if not powered and not powerOn() then return end
            if hush and not quiet(n, true) then quiet(n, false) print("Some joints didn't go quiet - not spinning") return end
            print(string.format("J%d: clutch engaged at %d RSC RPM for %.1fs (up to %.0f deg)%s - watch its drive", n, rpm, secs, maxDeg,
                hush and ", every other joint quiet (RSC 0, relay off)" or ""))
            rednet.broadcast({joint = n, secs = secs, rpm = rpm}, P .. "spin")
            local _, m = rednet.receive(P .. "spun", secs + 5)
            if hush then quiet(n, false) end
            if type(m) == "table" then
                print(string.format("J%d moved %.2f deg; angle every 0.5s: %s", n, m.moved or 0, tostring(m.trace)))
                if m.relays then print("  while engaged: " .. tostring(m.relays)) end
            else print("J" .. n .. " didn't report back") powerOff() end
            needSync = true
        elseif cmd == "markers" then cdemo.markers()
        elseif cmd == "points" then cdemo.points()
        elseif cmd == "trace" and (w[2] == "square" or w[2] == "circle") then
            cdemo.trace(w[2], tonumber(w[3]), tonumber(w[4]))
        elseif cmd == "dance" then cdemo.dance(n)
        elseif cmd == "touch" and n and tonumber(w[3]) and tonumber(w[4]) then
            cdemo.touch(math.floor(n), math.floor(tonumber(w[3])), math.floor(tonumber(w[4])))
        elseif cmd == "replan" then cdemo.replan()
        elseif cmd == "assemble" and w[2] == "all" then assembleAll()
        elseif cmd == "assemble" and n then assemble(n)
        elseif cmd == "where" then where()
        elseif cmd == "check" then
            sync(1)
            local t = parsePose(w, 2)
            if not t then print("usage: check a1 .. a6 (_ = current)")
            else
                local q = {} for j = 1, NJ do q[j] = t[j] or angles[j] or 0 end
                local from = {} for j = 1, NJ do from[j] = angles[j] or 0 end
                local why = kin.poseProblem(q)
                local pwhy = kin.pathProblem(from, q)
                print(why and ("pose UNSAFE: " .. why) or "pose clear")
                print(pwhy and ("path from here UNSAFE: " .. pwhy) or "path from here clear")
                local x, y, z = kin.eeWorld(q)
                print(string.format("EE would be at %.2f %.2f %.2f", x, y, z))
            end
        elseif cmd == "dyn" then dyn.dyn()
        elseif cmd == "ring" and n then dyn.ring(n, tonumber(w[3]))
        elseif cmd == "limits" then
            for j = 1, NJ do
                local l = kin.LIMITS[j]
                print(string.format(" J%d  %s", j, (l[1] <= -180 and l[2] >= 180) and "free" or (l[1] .. " .. " .. l[2])))
            end
            print(" (plus a full-arm voxel collision check on every move)")
        elseif cmd == "rep" and n then
            local t = parsePose(w, 3)
            if t then repeatability(t, n) else print("usage: rep <reps> a1 .. a6") end
        elseif cmd == "ramp" and n then rampT = math.max(0.05, n) print(string.format("ramp %.2fs", rampT)) LOG("RAMP %.2f", rampT)
        elseif cmd == "settle" then settleAfter = (w[2] == "on") print("settle after moves: " .. (settleAfter and "on" or "off"))
        elseif cmd == "slow" then maxRpm = 1 print("max RPM 1")
        elseif cmd == "fast" then maxRpm = FAST_RPM print("max RPM " .. FAST_RPM)
        elseif cmd == "speed" and n then
            maxRpm = math.max(1, math.min(prof.RSC_MAX, math.floor(n)))
            print("max RPM " .. maxRpm .. (n > prof.RSC_MAX and (" (RSC limit is " .. prof.RSC_MAX .. ")") or "") .. " - each joint also caps at its bearing limit")
        elseif cmd == "stop" then
            powerOff() rednet.broadcast({}, P .. "stop") print("STOP: master power off, clutches released")
        elseif cmd == "recal" then
            rednet.broadcast({joint = n}, P .. "recal")
            print("Drive direction forgotten for" .. (n and (" J" .. n) or " all joints") ..
                "; the next move of each relearns it at 1 RPM")
            sleep(0.5) sync(1.5) printStatus()
        elseif cmd == "reboot" then
            -- A rebooting computer drops its outputs for a moment, which would
            -- engage that joint's clutch, so the arm loses power first.
            powerOff()
            rednet.broadcast({joint = n}, P .. "reboot")
            print("Master power off; reboot sent") sleep(3) sync(3) printStatus()
        else print("unknown / bad arguments - 'help'") end
end

local function repl()
    term.clear() term.setCursorPos(1, 1)
    print("clarm - clutch prototype arm (cl6). 'help' for commands.")
    sync(2)
    printStatus()
    powerOn()   -- auto: stays on between tests; faults still cut it instantly
    local unknown = {}
    for j = 1, NJ do if online[j] and info[j].needIdent then unknown[#unknown + 1] = j end end
    if #unknown > 0 and powered then
        print("Clutch relay not known yet on J" .. table.concat(unknown, ", J") .. " - identifying by movement")
        for _, j in ipairs(unknown) do if not ident(j) then break end end
    end
    local history = {}
    while true do
        write(powered and "clarm[ON]> " or "clarm> ")
        local line = read(nil, history)
        if line and line ~= "" then table.insert(history, line) LOG("CMD %s", line) end
        while busy do sleep(0.1) end
        busy = true
        local ok2, r = pcall(runCommand, line)
        busy = false
        if not ok2 then error(r, 0) end      -- keep Ctrl+T / crash behaviour (power cut below)
        if r == "quit" then return end
    end
end

-- Remote control through the computer's own disk: write clarm commands, one
-- per line, into /remote.cmd (on the PC: computercraft/computer/89/remote.cmd).
-- They run exactly like typed commands - every safety check still applies -
-- and show on screen as "[remote] ...". The file is deleted once read.
local REMOTE_FILE = "remote.cmd"
local function remoteWatch()
    while true do
        sleep(0.5)
        if not busy and fs.exists(REMOTE_FILE) then
            local f = fs.open(REMOTE_FILE, "r")
            local text = f and f.readAll() or ""
            if f then f.close() end
            fs.delete(REMOTE_FILE)
            for line in text:gmatch("[^\r\n]+") do
                if line:match("%S") then
                    print("[remote] " .. line)
                    LOG("RCMD %s", line)
                    busy = true
                    local ok2, r = pcall(runCommand, line)
                    busy = false
                    if not ok2 then
                        powerOff()
                        print("[remote] error: " .. tostring(r) .. " - master power off")
                        LOG("RERR %s", tostring(r))
                        break
                    end
                    if r == "quit" then print("[remote] quit ignored (type it here instead)") end
                end
            end
            LOG("RDONE")
        end
    end
end

-- Runs alongside the prompt: a joint that moves while it should be held means
-- its clutch isn't getting redstone, so the whole arm loses power at once.
local function leakWatch()
    while true do
        local _, m = rednet.receive(P .. "leak")
        if type(m) == "table" then LOG("LEAK J%s drift=%.2f ang=%.2f", tostring(m.joint), tonumber(m.drift) or 0, tonumber(m.angle) or 0) end
        if type(m) == "table" then
            local wasOn = powered
            powerOff()
            rednet.broadcast({}, P .. "stop")
            if m.lost then
                print(string.format("\n!! J%s BEARING LOST (popped off / disassembled) at %.2f deg.%s",
                    tostring(m.joint), tonumber(m.angle) or 0, wasOn and " Master power OFF." or ""))
            else
                print(string.format("\n!! J%s moved %.2f deg while held - its clutch is NOT getting redstone.%s",
                    tostring(m.joint), tonumber(m.drift) or 0, wasOn and " Master power OFF." or ""))
            end
        end
    end
end

local ok, err = pcall(parallel.waitForAny, repl, leakWatch, remoteWatch)
powerOff()
print("Master power OFF")
if not ok then LOG("FATAL %s", tostring(err)) error(err, 0) end
LOG("EXIT clarm")
