-- demo.lua : showcase / test patterns for the 6DOF arm.
--
--   square    traces a horizontal square, tool straight down (corners + edge mids)
--   circle    touches 12 points around a horizontal ring, tool straight down
--   axes      pins the tip at one point and aims the tool -X, -Y, -Z (6DOF showcase)
--   pickplace transfers between two pads: hover, touch, hover, across, touch, hover
--   dance     Create mechanical-arm jukebox rave, reimplemented for 6 joints
--   test      reaches a spread of target points across the whole envelope
--   stress    folds the arm to its joint limits in one motion (technical test)
--   testall   the tour: test -> pickplace -> square -> axes in one pass
--
-- REFERENCE BLOCKS: the marked patterns (square/circle/axes/pickplace/test)
-- use FIXED world coordinates -- see FIXED below -- so physical marker blocks
-- line up exactly with what the arm traces. Place/clear them with the `armpoints`
-- datapack: `/reload` then e.g. `/function arm:square` (and `/function
-- arm:square_clear`). Each demo prints its marker command when it runs.
--
-- All patterns are point-to-point: single synchronized moves between held poses,
-- which is what this arm does well. Streaming dense waypoints (the old
-- circle/helix and square edges) stutters -- integer-RPM joints can't pace tiny
-- per-step deltas -- so continuous curves were retired; `circle` touches 12
-- discrete marks instead of pretending to be smooth.
--
-- Add the word `loop` to any pattern (e.g. `square loop`, `loop circle`) to
-- repeat it until Enter is pressed; the stop lands at the end of the cycle.

local arm = dofile("arm6.lua")

if not arm.openModem() then error("No wireless modem found!") end
arm.initSpeaker()
if not arm.loadCfg() then
    error("No arm6_config.lua found - run ik6.lua once to calibrate first")
end

-- Lightweight sync first (arm already up from ik6). If a joint doesn't answer --
-- e.g. it was left hung by an interrupted move -- fall back to the same reboot
-- handshake ik6 uses, which force-reboots the stuck joint and waits for all six,
-- instead of bailing out (a bare sync can't wake a hung joint; a reboot can).
local n = arm.syncAngles(2)
if n < 6 then
    print(string.format("Only %d/6 answered sync; rebooting the arm...", n))
    arm.waitAllOnline()
end

local shoulderY = arm.BASE.y + arm.BASE_H

-- Staged, ground-checked return to home -- see goHome in arm6.lua for why the
-- staging must be picked per pose (straighten-in-place from a horizontal aim
-- sweeps the tool through the ground; the tuck dips from swept-into poses).
local goHome = arm.goHome

-- FIXED demo coordinates. These are the single source of truth that the
-- `armpoints` datapack marker functions mirror -- change one, change the other
-- (the datapack lives in saves/<world>/datapacks/armpoints/data/arm/function/).
-- All were host-verified reachable, inside the joint limits, and self-collision
-- free at the real geometry (L1=12 L2=20 L3=24, shoulder ~-301,79,1735).
--   square/circle share a center 15 blocks in front of the base (-Z);
--   the horizontal traces sit at y=69 (tool hovers ~4 above, the standoff);
--   the axes tip sits out to the -X/-Z front, clear of the pick/place pads so
--   its marker isn't in the way when the other demos run alongside it.
local FIXED = {
    square    = {cx = -301, cy = 69, cz = 1720, half = 8},
    circle    = {cx = -301, cy = 69, cz = 1720, r = 8, n = 12},
    axes      = {x = -316, y = 74, z = 1715},
    pickplace = {a = {x = -310, y = 69, z = 1720}, b = {x = -292, y = 69, z = 1720}, lift = 6},
}

-- Uniform tip pace for the traced patterns (blocks/s). Without it the tip
-- speed depends on radius: hops near the base swing big joint angles (slow,
-- smooth) while far-side hops collapse to the duration floor and whip the tip
-- at 20+ blocks/s, ringing the elastic arm at every stop (the jerky far edge
-- of the square). 6 b/s is just above the measured pace of the near edge --
-- the motion that looks right. Lower = silkier, higher = brisker; TRACE_MAX_S
-- bounds how long the pacing may stretch any single move so the big entry hop
-- from home stays a normal transit.
local TRACE_SPEED, TRACE_MAX_S = 6, 4
local TRACE = {tipSpeed = TRACE_SPEED, tipMaxDur = TRACE_MAX_S}

-- Tell the user which datapack function drops (and clears) this demo's markers.
local MARKER_FN = {
    square = "square", circle = "circle", axes = "axes",
    pickplace = "pickplace", test = "place",
}
local function markerHint(name)
    local fn = MARKER_FN[name]
    if fn then
        print(string.format("  Markers: /function arm:%s   (clear: /function arm:%s_clear)",
            fn, fn == "place" and "clear" or fn))
    end
end

-- Run a pattern once, or -- with the `loop` keyword -- over and over until the
-- user presses Enter. Enter only raises a flag: the current cycle always plays
-- out to its goHome, so the stop is clean and the arm is never abandoned
-- mid-move. (The watcher parks forever after flagging; parallel.waitForAny
-- returns when the pattern coroutine finishes its cycle and sees the flag.)
-- Drive a demo. `motion` runs ONE pass of the pattern's moves (and its own safe
-- transits within a pass -- e.g. test homes between far-apart points), but does
-- NOT sync, count down, or home at the end -- this driver does those, ONCE. So a
-- looped square/circle/pickplace/axes flows straight from one pass into the next
-- with no return to home between them; the arm only homes when the loop ends.
-- Each pass must leave the arm somewhere the next pass can start smoothly.
-- (Enter only raises a flag; the running pass always finishes before the loop
-- exits, so the arm is never abandoned mid-move.)
local function runDemo(loop, motion, name)
    arm.log("DEMO %s loop=%s", name or "?", tostring(loop))
    arm.syncAngles()
    arm.countdown()
    if not loop then
        arm.log("PASS 1")
        motion()
    else
        print("  Looping; press Enter to stop after the current pass.")
        local stop = false
        parallel.waitForAny(
            function()
                local n = 0
                repeat
                    n = n + 1
                    arm.log("PASS %d", n)
                    motion()
                until stop
            end,
            function()
                while true do
                    local _, k = os.pullEvent("key")
                    if k == keys.enter then break end
                end
                stop = true
                print("  Enter pressed - stopping after this pass.")
                while true do os.pullEvent("__parked__") end
            end)
    end
    arm.log("DEMOEND %s", name or "?")
    goHome()
    arm.chime()
end

-- ---------- shared ----------

-- Worst-case distance (deg) of a pose from any joint limit; used to pick the
-- most comfortable orientation for a target point.
local function limitMargin(j)
    local m = math.huge
    for i = 2, 6 do
        local lo, hi = arm.LIMITS[i][1], arm.LIMITS[i][2]
        m = math.min(m, j[i] - lo, hi - j[i])
    end
    return m
end

-- ---------- test ----------

-- Find the most comfortably-reachable pose for a bare target point by searching
-- tool orientations (the long tool held straight can't reach points closer than
-- L2+L3-L1 from the shoulder, so near points only solve with a bent wrist).
local function bestPose(pt)
    local best, bestM, bestReason
    for tilt = 0, 180, 6 do
        for az = -180, 179, 6 do
            for _, elbow in ipairs({"high", "low"}) do
                local j, warn = arm.solve6(pt, tilt, az, 0, {elbow = elbow})
                if j and not warn then
                    if arm.checkLimits(j) then
                        local m = limitMargin(j)
                        if not bestM or m > bestM then
                            bestM = m
                            best = {j = j, tilt = tilt, az = az}
                        end
                    end
                elseif warn then
                    bestReason = warn
                end
            end
        end
    end
    if best then best.margin = bestM end
    return best, bestReason
end

-- test: reach a spread of points that map out the whole workspace -- the inner
-- edge (near the shoulder, only a folded wrist reaches it), the outer edge (near
-- full extension), overhead, behind, and to either side -- each at its
-- best-margin orientation. Homes between every point: unlike the old 3 clustered
-- points, these extremes are far enough apart that a direct point-to-point
-- transit would sweep the long tool through the arm or the ground, so it returns
-- to a safe pose (goHome's staged, ground-checked return) between reaches.
-- Points marked * are original (kept so /function arm:place still fits).
-- Every point was ALSO transit-checked against every marker block in the world
-- (all sets stay placed): the arm's swept path to each point clears all other
-- markers, and the axes demo's swept arc clears these. Two in-game-confirmed
-- traps before moving anything (re-run the transit check!): the first overhead
-- point (-301,98,1718) sat in the corridor the arm sweeps reaching far -Z and
-- got clipped; and (-316,82,1723) sat exactly in the axes demo's -Y->-Z sweep
-- plane (x = the axes tip's x).
local function runTest()
    local targets = {
        {x = -286, y = 80, z = 1740, tag = "inner edge (folded wrist)"},
        {x = -320, y = 82, z = 1723, tag = "up, front-left"},
        {x = -330, y = 80, z = 1735, tag = "out to -X *"},
        {x = -293, y = 71, z = 1749, tag = "low, +Z *"},
        {x = -313, y = 98, z = 1743, tag = "high up"},
        {x = -301, y = 74, z = 1687, tag = "outer edge, far -Z"},
        {x = -301, y = 78, z = 1770, tag = "reaching behind (+Z)"},
        {x = -270, y = 78, z = 1735, tag = "far to +X"},
    }
    markerHint("test")
    goHome()
    local hits = 0
    for idx, pt in ipairs(targets) do
        local pose, reason = bestPose(pt)
        if pose then
            local j = pose.j
            print(string.format("  [%d/%d] %.0f %.0f %.0f  %s -> tilt=%d az=%d J5=%.0f (margin %.0f)",
                idx, #targets, pt.x, pt.y, pt.z, pt.tag, pose.tilt, pose.az, j[5], pose.margin))
            arm.moveTo(j)
            arm.ding()
            sleep(0.6)
            goHome()
            hits = hits + 1
        else
            print(string.format("  [%d/%d] %.0f %.0f %.0f  %s  UNREACHABLE (%s)",
                idx, #targets, pt.x, pt.y, pt.z, pt.tag, reason or "no orientation fits the joint limits"))
        end
    end
    print(string.format("  %d/%d points reached.", hits, #targets))
end

-- ---------- square ----------

-- square: visit the corners of a world-axis-aligned horizontal square with the
-- tool pointing straight down, each edge ONE synchronized point-to-point move
-- (all joints start together and, with the integer-RPM finish sync in moveTo,
-- stop together). Streaming interpolated edge points rode the 1-RPM hardware
-- floor on the tiny wrist deltas -- visible stutter -- so the demo plays to the
-- arm's strength instead; the tip bows slightly between corners (joint-space
-- blend, not a Cartesian line) and that's fine. Straight-down needs a deep
-- wrist fold with the long tool, so the square is kept small enough that |J5|
-- stays within the safe wrist cap along the WHOLE perimeter (the fit check
-- still solves the full interpolated outline, execution just skips it).
--
-- Safe-wrist cap for the aim/trace demos, tied to the measured structural J5
-- limit. If the wrist ever visibly self-collides before that, lower LIMITS[5]
-- in arm6.lua and this follows.
local J5_SAFE = arm.LIMITS[5][2]

local function runSquare(c, halfArg)
    local F = FIXED.square
    c = c or {x = F.cx, y = F.cy, z = F.cz}
    local PER = 2   -- points per edge: corners + edge midpoints -> 8 marks traced
    local function perimeter(half)
        local cor = {{c.x-half, c.z-half}, {c.x+half, c.z-half},
                     {c.x+half, c.z+half}, {c.x-half, c.z+half}}
        local pts = {}
        for i = 1, 4 do
            local a, b = cor[i], cor[i % 4 + 1]
            for k = 0, PER - 1 do
                local t = k / PER
                pts[#pts+1] = {x = a[1] + (b[1]-a[1])*t, y = c.y, z = a[2] + (b[2]-a[2])*t}
            end
        end
        pts[#pts+1] = {x = cor[1][1], y = c.y, z = cor[1][2]}   -- close the loop
        return pts
    end
    local function solveAll(pts)
        local js, probe = {}, {0, 0, 0, 0, 0, 0}
        for _, pt in ipairs(pts) do
            local j, w = arm.solve6(pt, 180, 0, 0, {elbow = "high", curJ = probe})
            if not (j and not w and arm.checkLimits(j) and math.abs(j[5]) <= J5_SAFE) then
                return nil
            end
            probe = j
            js[#js+1] = j
        end
        return js
    end

    -- Default is the fixed, marker-backed size; a `square x y z` override falls
    -- back to shrinking until straight-down fits (the tool needs a deep wrist).
    local js, half
    for _, h in ipairs(halfArg and {halfArg} or {F.half, 6, 5, 4, 3}) do
        js = solveAll(perimeter(h))
        if js then half = h break end
    end
    if not js then
        print("  Square doesn't fit here (straight-down needs too much wrist). Try: square x y z")
        return
    end
    print(string.format("  Square half-size %d around %.0f %.0f %.0f, tool straight down.",
        half, c.x, c.y, c.z))
    markerHint("square")

    -- Trace every perimeter mark (corners + edge midpoints) as its own
    -- synchronized point-to-point hop at a uniform tip pace; the tip bows
    -- slightly between marks (joint-space blend) which is fine and reads as
    -- tracing the outline. Skip the closing duplicate (js[#js] == js[1]) so a
    -- looped square flows straight from the last edge back into the first.
    for i = 1, #js - 1 do
        arm.moveTo(js[i], TRACE)
        arm.ding()
    end
end

-- ---------- circle ----------

-- circle: touch N points evenly around a horizontal ring, tool straight down.
-- Discrete synchronized hops with a beep at each mark -- honest to the arm's
-- strength (repeatable precision) rather than faking a smooth curve the
-- integer-RPM joints can't pace. The integer-rounded ring points are computed
-- the same way the datapack markers are, so tool and blocks agree.
local function runCircle(c)
    local F = FIXED.circle
    c = c or {x = F.cx, y = F.cy, z = F.cz}
    local pts, probe = {}, {0, 0, 0, 0, 0, 0}
    for k = 0, F.n do
        local a = 2 * math.pi * (k % F.n) / F.n
        pts[#pts+1] = {x = math.floor(c.x + F.r*math.cos(a) + 0.5),
                       y = c.y,
                       z = math.floor(c.z - F.r*math.sin(a) + 0.5)}
    end
    local js = {}
    for _, pt in ipairs(pts) do
        local j, w = arm.solve6(pt, 180, 0, 0, {elbow = "high", curJ = probe})
        if not (j and not w and arm.checkLimits(j) and math.abs(j[5]) <= J5_SAFE) then
            print("  Circle doesn't fit here (straight-down needs too much wrist). Try: circle x y z")
            return
        end
        probe = j
        js[#js+1] = j
    end
    print(string.format("  Circle radius %d around %.0f %.0f %.0f (%d points), tool straight down.",
        F.r, c.x, c.y, c.z, F.n))
    markerHint("circle")
    -- Skip the closing duplicate (js[#js] == js[1]) so a looped circle keeps
    -- going smoothly around the ring instead of pausing at the start each pass.
    for i = 1, #js - 1 do
        arm.moveTo(js[i], TRACE)
        arm.ding()
    end
end

-- ---------- axes ----------

-- axes: pin the TIP at one point and aim the tool so L3 lies along each world
-- axis in turn. The WHOLE POINT of this demo is that the tip position never
-- changes -- only the orientation does -- so between aims the tool re-aims
-- with the tip planted: each transition is solved as 8 intermediate tip-pinned
-- orientations executed as ordinary synchronized point-to-point hops (the tip
-- re-lands exactly on the pin at every waypoint, staying within ~0.3 blocks
-- between them).
--
-- Aim ORDER is the arc -X -> -Y -> -Z (per user; -Y-first meant the awkward
-- Y X Y Z with an extra return leg): -Y (straight down) sits naturally in the
-- middle of the two horizontal aims, so one pass is just two pinned sweeps
-- with no backtracking -- and it never sweeps -X directly to -Z, which
-- over-folds the elbow. A looped run PING-PONGS the arc (X Y Z, Z Y X, ...)
-- so every pass is equally smooth and the tip never leaves the pin.
local AXES_DIRS = {
    {name = "-X", tilt = 90, az = 90},
    {name = "-Y (straight down)", tilt = 180, az = 0},
    {name = "-Z", tilt = 90, az = 0},
}

-- Which end of the -X/-Y/-Z arc the arm is currently aimed at: nil = not
-- entered yet (next pass tucks in from home), 1 or 3 = an AXES_DIRS index.
-- Reset by the menu before each axes run; looped passes flip it back and forth.
local axesAt = nil

-- Tip-pinned re-aim from orientation `from` to `to`: solve N intermediate
-- orientations at the same tip and hop through them as blocking synchronized
-- moves. All-or-nothing: returns false (moving nothing) if any waypoint is
-- unreachable or needs |J5| past the safe wrist.
local function sweepTo(tip, from, to)
    local N, steps, probe = 8, {}, arm.cur
    for k = 1, N do
        local t = k / N
        local j, w = arm.solve6(tip, from.tilt + (to.tilt - from.tilt) * t,
                                     from.az + (to.az - from.az) * t, 0,
                                     {elbow = "high", curJ = probe})
        if not (j and not w and arm.checkLimits(j) and math.abs(j[5]) <= J5_SAFE) then
            return false
        end
        steps[#steps+1] = j
        probe = j
    end
    for _, j in ipairs(steps) do arm.moveTo(j) end
    return true
end

local function runAxes(tip)
    local F = FIXED.axes
    tip = tip or {x = F.x, y = F.y, z = F.z}

    -- Solve all three aims (branch-chained so the wrist doesn't flip mid-arc).
    local aims, probe = {}, arm.cur
    for i, a in ipairs(AXES_DIRS) do
        local j, w = arm.solve6(tip, a.tilt, a.az, 0, {elbow = "high", curJ = probe})
        if not (j and not w and arm.checkLimits(j) and math.abs(j[5]) <= J5_SAFE) then
            print(string.format("  %s not reachable at this tip (%s); pass another: axes x y z",
                a.name, w or "limits/wrist"))
            return
        end
        aims[i] = j
        probe = j
    end

    -- Sweep the pinned arc from aim ai to aim bi (through -Y when they're the
    -- two horizontal ends -- AXES_DIRS order makes any adjacent pair direct).
    -- Falls back to a tuck through vertical if the pinned sweep doesn't fit.
    local function leg(ai, bi)
        print("  tool along " .. AXES_DIRS[bi].name)
        if not sweepTo(tip, AXES_DIRS[ai], AXES_DIRS[bi]) then
            print("    (pinned sweep doesn't fit here; tucking to the aim)")
            arm.moveTo({aims[bi][1], 0, 0, 0, 0, 0})
            arm.moveTo(aims[bi])
        end
        arm.ding(); sleep(0.5)
    end

    if not axesAt then
        print(string.format("  Tip pinned at %.0f %.0f %.0f; aiming -X, -Y, -Z (tip held fixed).",
            tip.x, tip.y, tip.z))
        markerHint("axes")
        -- Enter at the -X aim: tuck up through vertical first so the long tool
        -- doesn't sweep through the arm on the way in.
        arm.moveTo({aims[1][1], 0, 0, 0, 0, 0})
        arm.moveTo(aims[1]); arm.ding(); sleep(0.5)
        print("  tool along " .. AXES_DIRS[1].name)
        axesAt = 1
    end
    -- One pass = walk the arc to the far end; looped passes ping-pong
    -- (X Y Z, Z Y X, ...) so the tip never leaves the pin between passes.
    if axesAt == 1 then
        leg(1, 2); leg(2, 3)
        axesAt = 3
    else
        leg(3, 2); leg(2, 1)
        axesAt = 1
    end
end

-- ---------- pickplace ----------

-- pickplace: the classic industrial transfer, six endpoints per pass (per
-- user -- the old three-transfer version double-touched the far pad and felt
-- draggy): hover A, straight down to A, straight up, one motion across to
-- hover B, down to B, up. A looped pass swings back to hover A in one motion;
-- a single pass goes home from hover B. Every move is a synchronized
-- point-to-point hop; the down/up strokes are pure vertical so the long tool
-- never sweeps sideways at pad height.
--
-- The ENTRY from home is STAGED (aim J1/J6 with the arm still vertical, then
-- fold down onto hover A) and deliberately NOT trace-paced: as one paced move
-- its 62-block tip distance stretched the duration to 4s, which pushed J1's
-- ideal speed to 1.29 RPM -- rounding DOWN to the 1-RPM floor and crawling for
-- 5.1s while J2 snapped in 0.6s. The arm folded itself before the base reached
-- the pad azimuth and hung in mid-air waiting for J1 (the in-game "stuck in
-- random poses above the pads"). Staged, both legs are tight: 0.6s synced aim
-- + 2.4s coherent fold. TRACE pacing stays on the small pad moves only.
local ppAtPads = false   -- true once the arm is at the pads; looped passes go direct

local function runPickPlace()
    local F = FIXED.pickplace
    local A, B, lift = F.a, F.b, F.lift
    -- Solve the four poses branch-chained so the wrist doesn't flip mid-transit.
    local probe = {0, 0, 0, 0, 0, 0}
    local function s(p, dy)
        local j = arm.solve6({x = p.x, y = p.y + dy, z = p.z}, 180, 0, 0, {elbow = "high", curJ = probe})
        if j then probe = j end
        return j
    end
    local jAu = s(A, lift)
    local jAd = s(A, 0)
    local jBu = s(B, lift)
    local jBd = s(B, 0)
    for _, j in ipairs({jAu, jAd, jBu, jBd}) do
        if not (j and arm.checkLimits(j)) then
            print("  Both pads must reach straight-down (edit FIXED.pickplace).")
            return
        end
    end
    print(string.format("  Pick & place: pad A %.0f,%.0f,%.0f  <->  pad B %.0f,%.0f,%.0f  (lift %d).",
        A.x, A.y, A.z, B.x, B.y, B.z, lift))
    markerHint("pickplace")
    arm.log("PP jAu=%.1f,%.1f,%.1f,%.1f,%.1f,%.1f jAd=%.1f,%.1f,%.1f,%.1f,%.1f,%.1f jBu=%.1f,%.1f,%.1f,%.1f,%.1f,%.1f jBd=%.1f,%.1f,%.1f,%.1f,%.1f,%.1f",
        jAu[1],jAu[2],jAu[3],jAu[4],jAu[5],jAu[6], jAd[1],jAd[2],jAd[3],jAd[4],jAd[5],jAd[6],
        jBu[1],jBu[2],jBu[3],jBu[4],jBu[5],jBu[6], jBd[1],jBd[2],jBd[3],jBd[4],jBd[5],jBd[6])

    if not ppAtPads then
        arm.log("STEP pp entry-aim")
        arm.moveTo({jAu[1], 0, 0, 0, 0, jAu[6]})       -- aim base+roll, arm vertical
        arm.log("STEP pp entry-fold")
        arm.moveTo(jAu)                                -- fold down onto hover A
        ppAtPads = true
    else
        arm.log("STEP pp backA")
        arm.moveTo(jAu, TRACE)                         -- 1 swing back above pad A
    end
    arm.log("STEP pp touchA")
    arm.moveTo(jAd, TRACE); arm.ding(); sleep(0.4)     -- 2 straight down: touch A
    arm.log("STEP pp upA")
    arm.moveTo(jAu, TRACE)                             -- 3 straight back up
    arm.log("STEP pp across")
    arm.moveTo(jBu, TRACE)                             -- 4 across to above pad B, one motion
    arm.log("STEP pp touchB")
    arm.moveTo(jBd, TRACE); arm.ding(); sleep(0.4)     -- 5 straight down: touch B
    arm.log("STEP pp upB")
    arm.moveTo(jBu, TRACE)                             -- 6 straight back up
    -- looped: the next pass's first move swings back to hover A in one motion
end

-- ---------- dance ----------

-- dance: homage to Create's mechanical arm rave. When a record spins next to a
-- Create arm, ArmRenderer.java does exactly this: the base spins continuously
-- ((tick*10)%360), the lower arm rides a sine between -45..15, the upper arm a
-- half-speed sine between -45..25, the head mirrors the lower arm, and the
-- whole thing cycles rainbow. Reimplemented for 6 joints as an 8-beat phrase:
-- J1 steps a full revolution per phrase, J2/J3 ride two sines at Create's 2:1
-- period ratio, the wrist counter-pitches so the tool stays upright while the
-- body grooves (our "head mirrors the arm"), and the J4/J6 rolls headbang on
-- alternate beats. No rainbow shader available, so the speaker lays down its
-- own groove instead (Create arms need a jukebox; ours brings the jukebox).
-- Pure joint-space -- no IK. The whole dance happens above y~103, and entry,
-- two full phrases (including the loop seam) and the staged home were
-- host-validated: limits, self-collision, ground and every marker clear >=2.5.
local DANCE_BEAT = 0.8    -- seconds per beat
local DANCE_RPM  = 24     -- rpm cap so the roll flourishes land on the beat

local function dancePose(k)
    local j2 = 27.5 + 17.5 * math.sin(2 * math.pi * k / 4)      -- shoulder bob
    local j3 = -45 + 25 * math.cos(2 * math.pi * k / 8)         -- slower elbow flex
    local j5 = -(j2 + j3) + ((k % 2 == 0) and -8 or 8)          -- head stays up, nodding
    return {(45 * k) % 360, j2, j3,                             -- base spins the phrase round
            (k % 2 == 0) and -40 or 40, j5,                     -- forearm headbang
            (k % 2 == 0) and 45 or -45}                         -- tool shimmy
end

-- one drum + one melody note per beat (CC speaker note-block instruments)
local DANCE_DRUM = {"basedrum", "hat", "snare", "hat", "basedrum", "hat", "snare", "snare"}
local DANCE_TUNE = {6, 10, 13, 18, 6, 10, 13, 10}

local danceK = nil   -- beat counter; persists across looped passes so the spin never resets

local function runDance()
    if not danceK then
        print("  A record starts spinning somewhere. The arm remembers the factory days.")
        arm.moveTo(dancePose(0))   -- take the floor
        danceK = 0
    end
    for _ = 1, 8 do
        danceK = danceK + 1
        local b = (danceK - 1) % 8 + 1
        if arm.speaker then
            pcall(function()
                arm.speaker.playNote(DANCE_DRUM[b], 1.5, 3)
                arm.speaker.playNote("bit", 1, DANCE_TUNE[b])
            end)
        end
        arm.moveTo(dancePose(danceK), {duration = DANCE_BEAT, rpm = DANCE_RPM, noSettle = true})
    end
end

-- ---------- testall ----------

-- testall: the full tour -- test, pickplace, square and axes back to back as
-- one pass (add `loop` to cycle until Enter). Homes between segments so every
-- demo runs its validated from-home entry path, and resets the pickplace/axes
-- entry state each pass so looped cycles stage their entries exactly like
-- fresh runs (a skipped staged entry from an arbitrary pose is how pickplace
-- used to wander).
local function runTestAll()
    ppAtPads = false
    axesAt = nil
    print("== testall 1/4: test ==")
    runTest()                      -- ends homed (test homes after each point)
    print("== testall 2/4: pickplace ==")
    runPickPlace()
    goHome()
    print("== testall 3/4: square ==")
    runSquare()
    goHome()
    print("== testall 4/4: axes ==")
    runAxes()
    -- runDemo homes once more after the pass
end

-- ---------- stress (limit test) ----------

-- Fold the arm as tight as it goes in ONE motion: shoulder, elbow and wrist all
-- driven to within ~6 deg of their MEASURED limits at once (J2 128/134, J3
-- -140/146, J5 128/134), curling the tool right up beside the shoulder. The pose
-- is host-verified collision-free (selfCollides() clear, ~2-block clearance) and
-- the straight slew from home to it stays clear too -- so you watch the arm
-- approach its own forearm/base without touching. Home, one move in, hold, home.
local STRESS_POSE = {0, 128, -140, 0, 128, 0}

local function runStress()
    local okL, badL = arm.checkLimits(STRESS_POSE)
    local coll = arm.selfCollides(STRESS_POSE)
    print(string.format("  Full fold {%s}: limits %s, self-collision %s",
        table.concat(STRESS_POSE, ","),
        okL and "OK" or ("BAD " .. (badL[1] or "")),
        coll and "PREDICTED (skipping)" or "clear"))
    if not okL or coll then
        print("  Pose no longer verifies clear -- not running (check LIMITS/geometry).")
        return
    end
    goHome()                         -- start from a known straight pose
    arm.moveTo(STRESS_POSE)          -- one continuous fold to the limits
    arm.ding()
    print("  Held at full fold -- watch the wrist/forearm clearance to the shoulder.")
    sleep(2.5)                       -- hold so you can inspect it
    -- unfold back toward home before the next pass (runDemo homes at the very end)
    goHome()
    print("  If anything actually touched, tighten LIMITS in arm6.lua.")
end

-- ---------- menu ----------

print("=== 6DOF Demos ===")
print(string.format("Geometry: L1=%.1f L2=%.1f L3=%.1f BaseH=%.1f  Base=%.0f,%.0f,%.0f",
    arm.L1, arm.L2, arm.L3, arm.BASE_H, arm.BASE.x, arm.BASE.y, arm.BASE.z))
print("Patterns: square [x y z] | circle [x y z] | axes [x y z]")
print("          pickplace | dance | test | stress | testall")
print("Markers:  /reload then /function arm:<demo>  (clear: arm:<demo>_clear)")
print("Also:     home | quit   (add 'loop' to a pattern; Enter ends the loop)")
print("----------------------------")

while true do
    io.write("demo> ")
    local raw = read()
    local name, loop, nums = nil, false, {}
    for w in raw:gmatch("%S+") do
        if w:lower() == "loop" then loop = true
        elseif w:match("^%-?[%d%.]+$") then nums[#nums+1] = tonumber(w)
        elseif not name then name = w:lower() end
    end
    local c = #nums >= 3 and {x = nums[1], y = nums[2], z = nums[3]} or nil

    if name == "quit" then
        return
    elseif name == "home" or name == "zero" then
        print("  Homing (straight up)...")
        arm.countdown()
        goHome()
        arm.chime()
    elseif name == "test" then
        print("  Reach test: home between 8 points across the whole envelope.")
        runDemo(loop, runTest, "test")
    elseif name == "square" then
        runDemo(loop, function() runSquare(c) end, "square")
    elseif name == "circle" then
        runDemo(loop, function() runCircle(c) end, "circle")
    elseif name == "axes" then
        axesAt = nil   -- fresh run: enter the arc from home at the -X aim
        runDemo(loop, function() runAxes(c) end, "axes")
    elseif name == "pickplace" or name == "pnp" then
        print("  Pick & place between two pads.")
        ppAtPads = false   -- fresh run: staged entry from home
        runDemo(loop, runPickPlace, "pickplace")
    elseif name == "dance" or name == "rave" then
        danceK = nil   -- fresh dance: take the floor from home
        runDemo(loop, runDance, "dance")
    elseif name == "stress" then
        print("  Limit test: fold the arm to its joint limits in one motion.")
        runDemo(loop, runStress, "stress")
    elseif name == "testall" or name == "all" then
        print("  Full tour: test -> pickplace -> square -> axes.")
        runDemo(loop, runTestAll, "testall")
    elseif name then
        print("Unknown pattern. Try: square circle axes pickplace dance test stress testall home quit")
    end
end
