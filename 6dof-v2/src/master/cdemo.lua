-- cdemo: showcase demos for the clutch arm (master 89), driven from clarm.
--
--   points            touch every red marker (tool tip just short of the block)
--   trace square|circle [hover] [speed]
--                     glide the tip continuously around the lime square / blue
--                     ring with the tool pointing down, hover blocks above them
--   dance [beats]     Create mechanical-arm jukebox rave, as one smooth motion
--   touch x y z       touch the top of any world block (tool down)
--   markers           the /function commands that place / clear the markers
--
-- Point-to-point moves use clarm's normal precise move. Traces and the dance
-- are trajectories: every joint gets a list of angles every DT seconds and
-- follows it with its clutch engaged (joint.lua trajFollow), so the motion is
-- continuous instead of a hop per point. Every pose of every plan is checked
-- against the voxel model, the ground, the markers and the nearby builds
-- before anything moves.
--
-- Plans take a while to compute on a CC computer, so each is saved in plans/
-- and reused; `replan` clears them (needed after changing markers or the model).
local M = {}
local C               -- context from clarm (see M.init)
local kin, ik, mk

M.DT        = 0.1     -- s between trajectory samples
M.RAMP      = 1.0     -- s to speed up / slow down (about 1.5x the arm's ring period)
M.STANDOFF  = 0.3     -- blocks between the tip and a touched block face
M.APPROACH  = 2.0     -- blocks backed off along the tool before the final approach
M.HOVER     = 1.0     -- default trace height of the tip above the marker tops
M.SPEED     = 1.5     -- default trace tip speed, blocks/s
M.PATH_DS   = 0.2     -- blocks between IK solutions along a traced path
M.MAX_JSPEED = 200    -- deg/s any joint may be asked for in a trajectory
M.PLAN_DIR  = "plans"
M.PLAN_VER  = 2     -- 2: end-effector cube kept square to the world grid (J6)

function M.init(ctx)
    C = ctx
    kin, ik, mk = ctx.kin, ctx.ik, ctx.markers
end

local function yield()
    if os and os.queueEvent and os.pullEvent then os.queueEvent("cdemo_yield") os.pullEvent("cdemo_yield") end
end
M.yield = yield

-- ---------- small helpers ----------
local function v3(x, y, z) return {x, y, z} end
local function add(a, b) return {a[1] + b[1], a[2] + b[2], a[3] + b[3]} end
local function sub(a, b) return {a[1] - b[1], a[2] - b[2], a[3] - b[3]} end
local function mul(a, s) return {a[1] * s, a[2] * s, a[3] * s} end
local function len(a) return math.sqrt(a[1] * a[1] + a[2] * a[2] + a[3] * a[3]) end
local function unit(a) local l = len(a) return {a[1] / l, a[2] / l, a[3] / l} end
local DOWN = v3(0, -1, 0)
local AXIS = {-272.5, 1808.5}      -- J1 axis, world x / z

local function copy(q) return {q[1], q[2], q[3], q[4], q[5], q[6]} end
local HOME = {0, 0, 0, 0, 0, 0}

-- Roll J6 so the end-effector cube sits square to the world's blocks, choosing
-- the aligned roll nearest `near` (the previous pose's J6), so J6 never jumps.
local function squareUp(q, near)
    q[6] = ik.alignRoll(q, near or q[6] or 0)
    return q
end
M.squareUp = squareUp

-- bring free joints (J1, J4, J6) next to `prev` so a chain of solutions has no 360 jumps
local function unwrapNear(q, prev)
    for _, i in ipairs({1, 4, 6}) do
        while q[i] - prev[i] > 180 do q[i] = q[i] - 360 end
        while q[i] - prev[i] < -180 do q[i] = q[i] + 360 end
    end
    return q
end

-- ---------- plan cache (plain Lua tables in plans/<key>.lua) ----------
local function ser(v)
    local t = type(v)
    if t == "number" then
        if v == math.floor(v) and math.abs(v) < 1e9 then return string.format("%d", v) end
        return string.format("%.5f", v)
    elseif t == "string" then return string.format("%q", v)
    elseif t == "boolean" then return tostring(v)
    elseif t == "table" then
        local parts, n = {}, #v
        for i = 1, n do parts[#parts + 1] = ser(v[i]) end
        for k, x in pairs(v) do
            if not (type(k) == "number" and k >= 1 and k <= n and k == math.floor(k)) then
                parts[#parts + 1] = "[" .. ser(k) .. "]=" .. ser(x)
            end
        end
        return "{" .. table.concat(parts, ",") .. "}"
    end
    return "nil"
end
M.ser = ser

local function planPath(key) return M.PLAN_DIR .. "/" .. key .. ".lua" end
local function loadPlan(key)
    local p = planPath(key)
    if not fs.exists(p) then return nil end
    local f = fs.open(p, "r")
    local txt = f.readAll()
    f.close()
    local fn = load("return " .. txt)
    local ok, plan = pcall(fn)
    if ok and type(plan) == "table" and plan.ver == M.PLAN_VER then return plan end
    return nil
end
local function savePlan(key, plan)
    plan.ver = M.PLAN_VER
    if not fs.exists(M.PLAN_DIR) then fs.makeDir(M.PLAN_DIR) end
    local f = fs.open(planPath(key), "w")
    f.write(ser(plan))
    f.close()
end
local function cached(key, build)
    local plan = loadPlan(key)
    if plan then return plan end
    C.print("  planning " .. key .. " (first time only; saved in " .. M.PLAN_DIR .. "/)...")
    local why
    plan, why = build()
    if plan then savePlan(key, plan) end
    return plan, why
end
function M.replan()
    if fs.exists(M.PLAN_DIR) then fs.delete(M.PLAN_DIR) end
    C.print("Saved plans cleared; the next run of each demo replans.")
end

-- ---------- time scaling ----------
-- Smooth speed profile over a distance L at cruise V with ramps of R seconds
-- (cosine-shaped acceleration, so speed AND acceleration start and end at 0
-- smoothly). Returns total time and s(t).
local function profile(L, V, R)
    if L <= 0 then return 0, function() return 0 end end
    if L < V * R then V = L / R end         -- too short to reach V: lower it, keep the ramp length
    local dRamp = V * R / 2                 -- distance covered by one ramp
    local Tc = (L - 2 * dRamp) / V
    local T = 2 * R + Tc
    local function s(t)
        if t <= 0 then return 0 end
        if t >= T then return L end
        if t < R then                       -- v = V(1-cos(pi t/R))/2
            return V / 2 * (t - R / math.pi * math.sin(math.pi * t / R))
        elseif t < R + Tc then
            return dRamp + V * (t - R)
        else
            local u = T - t
            return L - V / 2 * (u - R / math.pi * math.sin(math.pi * u / R))
        end
    end
    return T, s
end
M.profile = profile

-- Sample a chain of joint poses (with cumulative distances `dist`) along a leg
-- of length L, at speed V: returns poses every DT.
local function timeLeg(poses, dist, V, out)
    local L = dist[#dist]
    local T, s = profile(L, V, M.RAMP)
    local n = math.max(1, math.ceil(T / M.DT))
    local k = 1
    for i = (#out == 0 and 0 or 1), n do
        local d = s(math.min(T, i * M.DT))
        while k < #dist - 1 and dist[k + 1] < d do k = k + 1 end
        local span = dist[k + 1] - dist[k]
        local f = span > 0 and (d - dist[k]) / span or 0
        if f < 0 then f = 0 elseif f > 1 then f = 1 end
        local a, b = poses[k], poses[k + 1] or poses[k]
        local q = {}
        for j = 1, 6 do q[j] = a[j] + (b[j] - a[j]) * f end
        out[#out + 1] = q
    end
    return out
end

-- Check every sample of a trajectory: pose clear, joint speeds sane.
local function checkTraj(qs)
    for i, q in ipairs(qs) do
        if i % 10 == 0 then yield() end
        local bad = kin.poseProblem(q)
        if bad then return string.format("sample %d (t=%.1fs): %s", i, (i - 1) * M.DT, bad) end
        if i > 1 then
            for j = 1, 6 do
                local v = math.abs(q[j] - qs[i - 1][j]) / M.DT
                if v > M.MAX_JSPEED then return string.format("J%d needs %.0f deg/s at t=%.1fs", j, v, (i - 1) * M.DT) end
            end
        end
    end
    return nil
end
M.checkTraj = checkTraj

-- ---------- traced paths (tool down) ----------
-- legs = list of tip polylines (world coords, already densified)
local function solvePath(legs, ref)
    local prev = ref
    local solved = {}
    for li, pts in ipairs(legs) do
        local poses, dist = {}, {0}
        for i, p in ipairs(pts) do
            if i % 5 == 0 then yield() end
            local q = ik.solve(p, DOWN, {ref = prev, fast = true})
            if q then unwrapNear(q, prev) end
            if not q or ik.jointDist(prev, q) > 15 then
                -- lost the branch: full search, but it must stay close to the previous pose
                local q2, why = ik.solve(p, DOWN, {ref = prev})
                if q2 then unwrapNear(q2, prev) end
                if not q2 or (i > 1 or li > 1) and ik.jointDist(prev, q2) > 15 then
                    return nil, string.format("no smooth solution at %.1f %.1f %.1f (%s)", p[1], p[2], p[3], why or "jump")
                end
                q = q2
            end
            squareUp(q, prev[6])
            poses[#poses + 1] = q
            if i > 1 then dist[#dist + 1] = dist[#dist] + len(sub(p, pts[i - 1])) end
            prev = q
        end
        solved[li] = {poses = poses, dist = dist}
    end
    return solved
end

local function densify(a, b)
    local n = math.max(1, math.ceil(len(sub(b, a)) / M.PATH_DS))
    local out = {}
    for i = 0, n do out[#out + 1] = add(a, mul(sub(b, a), i / n)) end
    return out
end

local function shapeLegs(shape, hover)
    if shape == "square" then
        local s = mk.square
        local y = s.y + 1 + hover
        local cx, cz, h = s.cx, s.cz, s.half
        local c = {v3(cx - h, y, cz - h), v3(cx + h, y, cz - h), v3(cx + h, y, cz + h), v3(cx - h, y, cz + h)}
        return {densify(c[1], c[2]), densify(c[2], c[3]), densify(c[3], c[4]), densify(c[4], c[1])}
    elseif shape == "circle" then
        local c = mk.circle
        local y = c.y + 1 + hover
        local cx, cz, r = c.cx, c.cz, c.r
        local n = math.max(24, math.ceil(2 * math.pi * r / M.PATH_DS))
        local pts = {}
        for i = 0, n do
            local a = 2 * math.pi * i / n
            pts[#pts + 1] = v3(cx + r * math.cos(a), y, cz + r * math.sin(a))
        end
        return {pts}
    end
    return nil
end

local function planTrace(shape, hover, speed)
    local legs = shapeLegs(shape, hover)
    if not legs then return nil, "unknown shape" end
    -- the start pose: best full-search solution near home
    local start = legs[1][1]
    local q0, why = ik.solve(start, DOWN, {ref = HOME})
    if not q0 then return nil, "start not reachable: " .. tostring(why) end
    squareUp(q0, 0)
    local solved, why2 = solvePath(legs, q0)
    if not solved then return nil, why2 end
    local qs, tips = {}, {}
    for li, leg in ipairs(solved) do
        timeLeg(leg.poses, leg.dist, speed, qs)
        if li < #solved then                    -- brief pause at each corner
            for _ = 1, 2 do qs[#qs + 1] = copy(qs[#qs]) end
        end
    end
    local bad = checkTraj(qs)
    if bad then return nil, bad end
    for i, q in ipairs(qs) do
        if i % 20 == 0 then yield() end
        tips[i] = ik.tipWorld(q)
    end
    -- lift-off point above the start / end (tip APPROACH higher)
    local above = add(start, v3(0, M.APPROACH, 0))
    local qa = ik.solve(above, DOWN, {ref = q0})
    if not qa then return nil, "can't reach above the start" end
    squareUp(qa, q0[6])
    local last = qs[#qs]
    local endTip = tips[#tips]
    local qe = ik.solve(add(endTip, v3(0, M.APPROACH, 0)), DOWN, {ref = last})
    if not qe then return nil, "can't lift off at the end" end
    unwrapNear(qe, last)
    squareUp(qe, last[6])
    return {shape = shape, hover = hover, speed = speed, dt = M.DT, qs = qs, tips = tips,
            above = qa, lift = qe, dur = (#qs - 1) * M.DT}
end

-- ---------- reporting ----------
-- How far the real tip was from the planned path: rebuild the tip from the
-- angles each joint actually had at every sample (it reports them back).
local function tipDeviation(plan, results)
    local maxD, sum, n = 0, 0, 0
    for i, q in ipairs(plan.qs) do
        local qa = copy(q)
        for j = 1, 6 do
            local r = results[j]
            if r and type(r.act) == "table" and r.act[i] then qa[j] = r.act[i] end
        end
        local d = len(sub(ik.tipWorld(qa), plan.tips[i]))
        maxD = math.max(maxD, d)
        sum, n = sum + d * d, n + 1
        if i % 20 == 0 then yield() end
    end
    return maxD, n > 0 and math.sqrt(sum / n) or 0
end

local function report(results)
    local ok = true
    for j = 1, 6 do
        local r = results[j]
        if r then
            C.print(string.format("  J%d  tracking max %.2f  rms %.2f deg   landed %+.2f  [%s]", j,
                r.max_err or 0, r.rms or 0, r.miss or 0, tostring(r.why)))
            if r.why ~= "ok" then ok = false end
        end
    end
    return ok
end

-- ---------- markers ----------
function M.markers()
    C.print("Markers (datapack clarmpoints - run /reload once after it's added):")
    C.print("  /function clarm:points      red test points (" .. #mk.points .. ")")
    C.print("  /function clarm:shapes      lime square + light blue ring")
    C.print("  /function clarm:clear       remove all of them")
    C.print("  /function clarm:clear_previous   remove the markers of the layout before this one")
    C.print(string.format("  square centre %.1f %d %.1f (half %.1f), ring centre %.1f %d %.1f (r %.1f)",
        mk.square.cx, mk.square.y, mk.square.cz, mk.square.half, mk.circle.cx, mk.circle.y, mk.circle.cz, mk.circle.r))
end

-- ---------- touch a block ----------
-- Approach candidates for block (x, y, z): tool straight down onto the top,
-- then from the sides (the side facing the arm first), then 45 deg down.
local function touchCandidates(b)
    local c = v3(b[1] + 0.5, b[2] + 0.5, b[3] + 0.5)
    local out = {}
    out[#out + 1] = {name = "from above", dir = DOWN, tip = add(c, v3(0, 0.5 + M.STANDOFF, 0))}
    local hx, hz = c[1] - AXIS[1], c[3] - AXIS[2]
    local sides = {v3(1, 0, 0), v3(-1, 0, 0), v3(0, 0, 1), v3(0, 0, -1)}
    table.sort(sides, function(a, bb) return a[1] * hx + a[3] * hz > bb[1] * hx + bb[3] * hz end)
    for _, d in ipairs(sides) do
        out[#out + 1] = {name = "from the side", dir = d, tip = sub(c, mul(d, 0.5 + M.STANDOFF))}
    end
    local h = len(v3(hx, 0, hz))
    if h > 0 then
        local d = unit(v3(hx / h, -1, hz / h))
        out[#out + 1] = {name = "45 deg down", dir = d, tip = add(c, v3(0, 0.5 + M.STANDOFF + 0.4, 0))}
    end
    return out
end

-- Plan touching block b: {pre, touch, how} with the approach path checked.
local function planTouch(b)
    for _, cand in ipairs(touchCandidates(b)) do
        local pre = sub(cand.tip, mul(cand.dir, M.APPROACH))
        local qp = ik.solve(pre, cand.dir, {ref = HOME})
        if qp then
            squareUp(qp, 0)
            local qt = ik.solve(cand.tip, cand.dir, {ref = qp, fast = true})
            if qt and ik.jointDist(qp, qt) < 40 then
                unwrapNear(qt, qp)
                squareUp(qt, qp[6])
                if not (kin.poseProblem(qp) or kin.poseProblem(qt) or kin.pathProblem(qp, qt)) then
                    return {pre = qp, touch = qt, how = cand.name, tip = cand.tip}
                end
            end
        end
        yield()
    end
    return nil
end
M.planTouch = planTouch

local function planPoints()
    local plan = {}
    for i, p in ipairs(mk.points) do
        local t = planTouch(p)
        plan[i] = t or false
    end
    return plan
end

local function at(q) return C.move(q) end
local function poseOf(q) local t = {} for j = 1, 6 do t[j] = ik.norm180(q[j]) end return t end

-- go from wherever we are to q, through home if the direct path isn't clear
local function goTo(q)
    C.sync(1)
    local cur = {}
    for j = 1, 6 do cur[j] = C.angles[j] or 0 end
    local tgt = poseOf(q)
    if kin.pathProblem(cur, tgt) then
        at(HOME)
        if not C.isPowered() then return false end
    end
    at(tgt)
    return C.isPowered()
end

local function touchOne(t, label)
    C.print(string.format(">> %s: %s", label, t.how))
    if not goTo(t.pre) then return false end
    at(poseOf(t.touch))
    if not C.isPowered() then return false end
    local tw = ik.tipWorld(t.touch)
    C.print(string.format("   tip at %.2f %.2f %.2f (planned %.2f %.2f %.2f)", tw[1], tw[2], tw[3], t.tip[1], t.tip[2], t.tip[3]))
    local e = C.eeOnline() and C.where() or nil
    sleep(0.5)
    at(poseOf(t.pre))
    return C.isPowered(), e
end

function M.points()
    local plan = cached("points", function() return planPoints() end)
    local n, errs = 0, {}
    for i, p in ipairs(mk.points) do
        local t = plan[i]
        local label = string.format("point %d (%d %d %d, %s)", i, p[1], p[2], p[3], p[4])
        if not t then
            C.print(">> " .. label .. ": UNREACHABLE without hitting something - skipped")
        else
            local ok, e = touchOne(t, label)
            if not ok then C.print("aborted") return end
            n = n + 1
            if e and e.err then errs[#errs + 1] = e.err end
        end
    end
    at(HOME)
    local worst, sum = 0, 0
    for _, e in ipairs(errs) do worst, sum = math.max(worst, e), sum + e end
    C.print(string.format("points: %d/%d touched%s", n, #mk.points,
        #errs > 0 and string.format(", EE vs model mean %.3f worst %.3f blocks", sum / #errs, worst) or ""))
    C.LOG("CDEMO points n=%d worst=%.3f", n, worst)
end

function M.touch(x, y, z)
    local t = planTouch({x, y, z})
    if not t then C.print("Can't touch that block without hitting something (or it's out of reach).") return end
    touchOne(t, string.format("block %d %d %d", x, y, z))
    at(HOME)
end

-- ---------- trace ----------
function M.trace(shape, hover, speed)
    hover = hover or M.HOVER
    speed = speed or M.SPEED
    if hover < 0.25 then C.print("hover must be at least 0.25 blocks") return end
    local key = string.format("trace_%s_h%.2f_v%.2f", shape, hover, speed)
    local plan, why = cached(key, function() return planTrace(shape, hover, speed) end)
    if not plan then C.print("Can't trace the " .. tostring(shape) .. ": " .. tostring(why)) return end
    C.print(string.format(">> trace %s: tip %.2f above the markers at %.1f blocks/s, %.1fs, %d samples",
        shape, hover, speed, plan.dur, #plan.qs))
    if not goTo(plan.above) then return end
    at(poseOf(plan.qs[1]))
    if not C.isPowered() then return end
    local results = C.runTraj(plan.qs, plan.dt)
    if not results then return end
    local ok = report(results)
    local maxD, rmsD = tipDeviation(plan, results)
    C.print(string.format("  tip vs planned path: max %.3f  rms %.3f blocks  (from the joints' own angles)", maxD, rmsD))
    C.LOG("CDEMO trace %s hover=%.2f speed=%.2f dur=%.1f dev_max=%.3f dev_rms=%.3f ok=%s", shape, hover, speed,
        plan.dur, maxD, rmsD, tostring(ok))
    if not C.isPowered() then return end
    local e = C.eeOnline() and C.where() or nil
    if e then C.LOG("CDEMO trace_end ee_err=%.3f", e.err or -1) end
    at(poseOf(plan.lift))
    at(HOME)
end

-- ---------- dance ----------
-- Homage to Create's mechanical arm, which raves when a record plays next to
-- it (ArmRenderer: the base spins, the two arm segments ride sines at a 2:1
-- ratio, the head bobs). Here it's one continuous trajectory: the base turns a
-- full circle every 16 beats, shoulder and elbow sway at 2 and 4 beats, the
-- wrist keeps the tool upright with a nod on every beat, and the two rolls
-- shimmy every 4 beats. Everything fades in and out over 2 s, so it starts and ends at rest.
M.BEAT = 0.9   -- s per beat; 0.6 outran the joints' ~0.15 s response (J2/J5 fell 4+ deg behind)
local GROOVE = {0, 15, 35, 0, 20, 0}    -- leaning pose the dance sways around (tool up)

local function dancePose(t, env, spin)
    local b = t / M.BEAT
    local s2 = math.sin(2 * math.pi * b / 2)
    local s4 = math.sin(2 * math.pi * b / 4)
    local j2 = GROOVE[2] + env * 10 * s2
    local j3 = GROOVE[3] + env * 20 * s4
    return {spin,
            j2,
            j3,
            env * 20 * s4,
            (j3 - j2) + env * 4 * math.sin(2 * math.pi * b / 2),   -- tool pitch = -J2 + J3 - J5 ~ 0, plus a nod every 2 beats
            env * 40 * math.sin(2 * math.pi * b / 4)}
end

local function planDance(beats)
    local T = beats * M.BEAT
    local fade = 2.0
    local spinRate = 360 / (16 * M.BEAT)          -- deg/s at full groove
    local qs, spin = {}, 0
    local n = math.ceil((T + 2 * fade) / M.DT)
    for i = 0, n do
        local t = i * M.DT
        local env
        if t < fade then env = (1 - math.cos(math.pi * t / fade)) / 2
        elseif t > T + fade then env = (1 + math.cos(math.pi * (t - T - fade) / fade)) / 2
        else env = 1 end
        if i > 0 then spin = spin + spinRate * env * M.DT end
        qs[#qs + 1] = dancePose(t, env, spin)
        if i % 20 == 0 then yield() end
    end
    local bad = checkTraj(qs)
    if bad then return nil, bad end
    return {dt = M.DT, qs = qs, beats = beats, fade = fade, dur = n * M.DT}
end

local DRUM = {"basedrum", "hat", "snare", "hat", "basedrum", "hat", "snare", "snare"}
local TUNE = {6, 10, 13, 18, 6, 10, 13, 10}

function M.dance(beats)
    beats = math.max(8, math.min(64, math.floor(beats or 32)))
    local plan, why = cached("dance_" .. beats, function() return planDance(beats) end)
    if not plan then C.print("Dance plan failed: " .. tostring(why)) return end
    C.print(string.format(">> dance: %d beats, %.0fs. A record starts spinning somewhere.", beats, plan.dur))
    at(HOME)
    if not C.isPowered() then return end
    local speaker = peripheral.find and peripheral.find("speaker")
    local function music(t0)
        if not speaker then while true do os.pullEvent("__no_speaker") end end
        local k = 0
        while true do
            local beatAt = t0 + (plan.fade + k * M.BEAT) * 1000
            local wait = (beatAt - os.epoch("utc")) / 1000
            if wait > 0 then sleep(wait) end
            local b = k % 8 + 1
            pcall(speaker.playNote, DRUM[b], 1.5, 3)
            pcall(speaker.playNote, "bit", 1, TUNE[b])
            k = k + 1
            if k >= plan.beats then while true do os.pullEvent("__done") end end
        end
    end
    local results = C.runTraj(plan.qs, plan.dt, {beat = music})
    if results then report(results) end
    if C.isPowered() then at(HOME) end
end

return M
