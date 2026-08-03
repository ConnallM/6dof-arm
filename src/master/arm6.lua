-- arm6.lua : shared kinematics + comms library for the 6DOF manipulator.
-- Usage:  local arm = dofile("arm6.lua")
--
-- Joint layout (all bearings read 0 deg at the straight-up home pose):
--   J1 yaw       base, vertical axis; 0 faces -Z, +90 faces -X (same as 3DOF arm)
--   J2 shoulder  pitch; + tilts the arm toward the current heading
--   J3 elbow     pitch; relative to the upper arm
--   J4 forearm   roll;  + matches J1's sense when the arm is vertical
--   J5 wrist     pitch; same sense as J2/J3
--   J6 tool      roll;  same sense as J4
--
-- Orientation targets are (tilt, az, roll), degrees:
--   tilt : tool angle from straight up (0=up, 90=horizontal, 180=straight down)
--   az   : world heading of the tool's horizontal component (J1 convention)
--   roll : spin about the tool axis
--
-- All comms use ik6_* protocols so the 3DOF arm (ik_* on terminal 42) is
-- completely unaffected and both arms can run at once.

local M = {}

M.PROTO    = "ik6_arm"
M.P_SYNC   = "ik6_sync"
M.P_READY  = "ik6_ready"
M.P_DONE   = "ik6_done"
M.P_REBOOT = "ik6_reboot"
M.P_LOCATE = "ik6_locate"
M.P_DOCK   = "ik6_dock"
M.P_DOCKED = "ik6_docked"

-- Joint limits, degrees. MEASURED from the disassembled-arm NBT via a voxel
-- collision model (2026-07-16), not guessed: J2 hits the base at ~140 (safe
-- 134), J3 self-collides at ~150 (safe 146), J5 wrist-vs-forearm at ~140 (safe
-- 134, roll-invariant). J1/J4/J6 wrap freely. Poses inside these box limits can
-- still self-collide by folding the arm back onto its base -- selfCollides()
-- below catches that.
M.LIMITS = {
    {-99999, 99999},   -- J1 yaw
    {  -134,   134},   -- J2 shoulder pitch (base contact ~140)
    {  -146,   146},   -- J3 elbow pitch (self-collide ~150)
    {  -180,   180},   -- J4 forearm roll
    {  -134,   134},   -- J5 wrist pitch (wrist-vs-forearm ~140)
    {  -180,   180},   -- J6 tool roll
}

-- Physical tool length (wrist J5 -> docking connector tip) for COLLISION only.
-- The kinematic L3 (cfg, ~24) is deliberately longer: a standoff so the tool
-- stops short of target blocks (+1 more when the connector engages). Collision
-- must use the real 20-block tool, not the standoff.
M.COLLIDE_L3 = 20

M.BASE_RPM      = 8     -- overwritten by cfg.SPEED
M.STEP_DURATION = 0.25  -- overwritten by cfg.STEP_DURATION
M.cur   = {0, 0, 0, 0, 0, 0}
M.hasEE = false

-- ---------- logging ----------

-- Every event appends one "epoch_ms M EVENT k=v ..." line to /log.txt on this
-- computer (rotated to /log.old at 200KB). The joints keep the same format in
-- their own log.txt, and os.epoch("utc") is host real time on every computer,
-- so all seven files merge into one global timeline for offline debugging
-- (host paths: computercraft/computer/<id>/log.txt). Never throws.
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
function M.log(fmt, ...)
    if not logH then return end
    local ok, line = pcall(string.format, fmt, ...)
    if not ok then line = fmt end
    logH.writeLine(string.format("%d M ", os.epoch("utc")) .. line)
    logH.flush()
    logBytes = logBytes + #line + 18
    if logBytes > LOG_MAX then
        logH.close()
        openLog()
    end
end
pcall(openLog)

-- "j1=0.0 j3=45.2 ..." for a (possibly sparse) angle array; compact log form.
local function jstr(j)
    local parts = {}
    for i = 1, 6 do
        if j[i] then parts[#parts+1] = string.format("j%d=%.1f", i, j[i]) end
    end
    return table.concat(parts, " ")
end

-- ---------- small math ----------

function M.norm180(a)
    a = a % 360
    if a > 180 then a = a - 360 end
    return a
end

function M.absDelta(a, b)
    return math.abs(M.norm180(b - a))
end

local function clamp(v, lo, hi) return math.max(lo, math.min(hi, v)) end

local function mmul(A, B)
    local C = {{}, {}, {}}
    for r = 1, 3 do
        for c = 1, 3 do
            C[r][c] = A[r][1]*B[1][c] + A[r][2]*B[2][c] + A[r][3]*B[3][c]
        end
    end
    return C
end

local function mtrans(A)
    return {{A[1][1], A[2][1], A[3][1]},
            {A[1][2], A[2][2], A[3][2]},
            {A[1][3], A[2][3], A[3][3]}}
end

local function mvec(A, v)
    return {A[1][1]*v[1] + A[1][2]*v[2] + A[1][3]*v[3],
            A[2][1]*v[1] + A[2][2]*v[2] + A[2][3]*v[3],
            A[3][1]*v[1] + A[3][2]*v[2] + A[3][3]*v[3]}
end

local function rotY(deg)
    local t = math.rad(deg)
    local c, s = math.cos(t), math.sin(t)
    return {{c, 0, s}, {0, 1, 0}, {-s, 0, c}}
end

-- Rot_x(-deg): tilts +Y toward -Z, which is "pitch toward the heading" in our frames.
local function rotXn(deg)
    local t = math.rad(deg)
    local c, s = math.cos(t), math.sin(t)
    return {{1, 0, 0}, {0, c, s}, {0, -s, c}}
end

-- Heading of a world-space horizontal direction, in the J1/az convention
-- (0 faces -Z, +90 faces -X). Matches the 3DOF arm's atan2(-dx, -dz).
function M.azOf(dx, dz)
    return math.deg(math.atan2(-dx, -dz))
end

-- ---------- config ----------

function M.applyCfg(cfg)
    M.BASE, M.BASE_H = cfg.BASE, cfg.BASE_H
    M.L1, M.L2, M.L3 = cfg.L1, cfg.L2, cfg.L3
    if cfg.SPEED         then M.BASE_RPM      = cfg.SPEED end
    if cfg.STEP_DURATION then M.STEP_DURATION = cfg.STEP_DURATION end
end

function M.loadCfg()
    if not fs.exists("arm6_config.lua") then return false end
    M.applyCfg(dofile("arm6_config.lua"))
    return true
end

-- ---------- kinematics ----------

-- Target orientation matrix from (tilt, az, roll). The tool axis is its 2nd column.
function M.orientMatrix(tilt, az, roll)
    return mmul(mmul(rotY(az), rotXn(tilt)), rotY(roll))
end

-- Forward kinematics. j = array of 6 joint angles (deg).
-- Returns tip{x,y,z}, wristCenter{x,y,z}, toolAxis{x,y,z} (unit, wrist -> tip).
function M.fk(j)
    local R12 = mmul(rotY(j[1]), rotXn(j[2]))
    local R13 = mmul(R12, rotXn(j[3]))
    local R15 = mmul(mmul(R13, rotY(j[4])), rotXn(j[5]))
    local u  = mvec(R12, {0, M.L1, 0})
    local f  = mvec(R13, {0, M.L2, 0})
    local ax = mvec(R15, {0, 1, 0})
    local wc = {x = M.BASE.x + u[1] + f[1],
                y = M.BASE.y + M.BASE_H + u[2] + f[2],
                z = M.BASE.z + u[3] + f[3]}
    local tip = {x = wc.x + M.L3*ax[1], y = wc.y + M.L3*ax[2], z = wc.z + M.L3*ax[3]}
    return tip, wc, {x = ax[1], y = ax[2], z = ax[3]}
end

-- Tilt/az of a direction vector, for display.
function M.tiltAzOf(v)
    local tilt = math.deg(math.acos(clamp(v.y, -1, 1)))
    local az = 0
    if math.abs(v.x) > 1e-6 or math.abs(v.z) > 1e-6 then az = M.azOf(v.x, v.z) end
    return tilt, az
end

-- Two-link position solve to point pt using upper arm L1 and effective forearm l2.
-- opts.elbow = "high" (default: elbow above the shoulder->target line, natural
-- reaching pose) or "low" (elbow below the line — the 3DOF arm's docking branch,
-- which approaches overhead targets from underneath but eats J2 range at
-- shoulder height).
-- Returns {j1=?, j2=, j3=}, warn   (j1 is nil when pt sits on the yaw axis)
-- or nil, err.
function M.solvePos(pt, l2, opts)
    local dx, dz = pt.x - M.BASE.x, pt.z - M.BASE.z
    local r = math.sqrt(dx*dx + dz*dz)
    local j1 = nil
    if r >= 0.1 then j1 = M.azOf(dx, dz) end
    local yw = pt.y - (M.BASE.y + M.BASE_H)
    local d = math.sqrt(r*r + yw*yw)
    local warn = nil
    local j2, j3
    if d < 0.001 then
        j2, j3 = 0, 0
    elseif d >= M.L1 + l2 then
        j2, j3 = math.deg(math.atan2(r, yw)), 0
        if d > M.L1 + l2 + 0.05 then
            warn = string.format("%.1f blocks out of reach, pointing at it fully extended", d - (M.L1 + l2))
        end
    elseif d <= math.abs(M.L1 - l2) + 0.001 then
        return nil, "target inside the dead zone near the shoulder"
    else
        local phi  = math.deg(math.atan2(r, yw))
        local sign = (opts and opts.elbow == "low") and 1 or -1
        local cosA = clamp((M.L1*M.L1 + d*d - l2*l2) / (2 * M.L1 * d), -1, 1)
        j2 = phi + sign * math.deg(math.acos(cosA))
        local re = M.L1 * math.sin(math.rad(j2))
        local ye = M.L1 * math.cos(math.rad(j2))
        j3 = math.deg(math.atan2(r - re, yw - ye)) - j2
    end
    return {j1 = j1, j2 = M.norm180(j2), j3 = M.norm180(j3)}, warn
end

-- Position-only solve with the wrist locked straight (J4..J6 = 0), treating
-- forearm + wrist + tool as one rigid link. This is the 3DOF-compatible mode.
function M.solve3(pt, opts)
    local pos, warn = M.solvePos(pt, M.L2 + M.L3, opts)
    if not pos then return nil, warn end
    local cur = (opts and opts.curJ) or M.cur
    return {pos.j1 or cur[1], pos.j2, pos.j3, 0, 0, 0}, warn
end

-- Full 6DOF solve: tip position + (tilt, az, roll) orientation.
-- opts: elbow = "high"|"low", curJ = current angles (used for wrist branch
-- selection and singularity tie-breaks; defaults to M.cur).
-- Returns j[1..6], warn   or nil, err.
function M.solve6(p, tilt, az, roll, opts)
    opts = opts or {}
    local cur = opts.curJ or M.cur
    local Rt = M.orientMatrix(tilt, az, roll)
    local a = {Rt[1][2], Rt[2][2], Rt[3][2]}          -- tool axis (unit)
    local wc = {x = p.x - M.L3*a[1], y = p.y - M.L3*a[2], z = p.z - M.L3*a[3]}
    local pos, warn = M.solvePos(wc, M.L2, opts)
    if not pos then return nil, warn end
    local j1 = pos.j1 or cur[1]

    local R03 = mmul(rotY(j1), rotXn(pos.j2 + pos.j3))
    local R36 = mmul(mtrans(R03), Rt)
    local tx, ty, tz = R36[1][2], R36[2][2], R36[3][2] -- tool axis in the forearm frame

    local j4, j5, j6
    if ty > 0.99997 then
        -- Wrist singularity: tool inline with the forearm. J4/J6 are redundant;
        -- keep J4 where it is and put the whole roll into J6.
        local total = math.deg(math.atan2(R36[1][3], R36[1][1]))
        j4 = cur[4]
        j5 = 0
        j6 = M.norm180(total - j4)
    else
        local b = math.deg(math.acos(clamp(ty, -1, 1)))
        local function wristBranch(j5v)
            local s = math.sin(math.rad(j5v))
            local j4v = math.deg(math.atan2(-tx/s, -tz/s))
            local N = mmul(rotY(-j4v), R36)
            local j6v = math.deg(math.atan2(N[1][3], N[1][1]))
            return {j4v, j5v, j6v}
        end
        -- Two wrist solutions (J5 folded either way); prefer one inside the J5
        -- limits, then the one needing the least wrist travel from here.
        local wA, wB = wristBranch(b), wristBranch(-b)
        local function score(w)
            local penalty = 0
            if w[2] < M.LIMITS[5][1] or w[2] > M.LIMITS[5][2] then penalty = 100000 end
            return penalty + math.max(M.absDelta(cur[4], w[1]),
                                      M.absDelta(cur[5], w[2]),
                                      M.absDelta(cur[6], w[3]))
        end
        local w = (score(wA) <= score(wB)) and wA or wB
        j4, j5, j6 = w[1], w[2], w[3]
    end

    return {j1, pos.j2, pos.j3, M.norm180(j4), M.norm180(j5), M.norm180(j6)}, warn
end

-- Returns true, or false plus a list of violation strings. Sparse j is fine.
function M.checkLimits(j)
    local bad = {}
    for i = 1, 6 do
        if j[i] then
            local lo, hi = M.LIMITS[i][1], M.LIMITS[i][2]
            if j[i] < lo or j[i] > hi then
                bad[#bad+1] = string.format("J%d=%.1f outside [%d, %d]", i, j[i], lo, hi)
            end
        end
    end
    return #bad == 0, bad
end

-- Full-chain world positions for collision: shoulder(J2 axis), elbow(J3),
-- wrist(J5 center), tip (PHYSICAL tool end, COLLIDE_L3 not the standoff L3).
function M.fkJoints(j)
    local R12 = mmul(rotY(j[1]), rotXn(j[2]))
    local R13 = mmul(R12, rotXn(j[3]))
    local R15 = mmul(mmul(R13, rotY(j[4])), rotXn(j[5]))
    local shoulder = {M.BASE.x, M.BASE.y + M.BASE_H, M.BASE.z}
    local u = mvec(R12, {0, M.L1, 0})
    local f = mvec(R13, {0, M.L2, 0})
    local elbow = {shoulder[1]+u[1], shoulder[2]+u[2], shoulder[3]+u[3]}
    local wrist = {elbow[1]+f[1], elbow[2]+f[2], elbow[3]+f[3]}
    local ax = mvec(R15, {0, 1, 0})
    local tip = {wrist[1]+M.COLLIDE_L3*ax[1], wrist[2]+M.COLLIDE_L3*ax[2], wrist[3]+M.COLLIDE_L3*ax[3]}
    return shoulder, elbow, wrist, tip
end

local function ptBoxDist(p, mn, mx)
    local dx = math.max(mn[1]-p[1], p[1]-mx[1], 0)
    local dy = math.max(mn[2]-p[2], p[2]-mx[2], 0)
    local dz = math.max(mn[3]-p[3], p[3]-mx[3], 0)
    return math.sqrt(dx*dx + dy*dy + dz*dz)
end

-- Closest distance between two line segments (clamped, Ericson).
local function segSegDist(p1,q1,p2,q2)
    local function dot(a,b) return a[1]*b[1]+a[2]*b[2]+a[3]*b[3] end
    local d1={q1[1]-p1[1],q1[2]-p1[2],q1[3]-p1[3]}
    local d2={q2[1]-p2[1],q2[2]-p2[2],q2[3]-p2[3]}
    local r ={p1[1]-p2[1],p1[2]-p2[2],p1[3]-p2[3]}
    local a,e,f = dot(d1,d1), dot(d2,d2), dot(d2,r)
    local s,t
    if a<1e-9 and e<1e-9 then return math.sqrt(dot(r,r))
    elseif a<1e-9 then s=0; t=math.max(0,math.min(1,f/e))
    else
        local c=dot(d1,r)
        if e<1e-9 then t=0; s=math.max(0,math.min(1,-c/a))
        else
            local b=dot(d1,d2); local den=a*e-b*b
            s = den>1e-9 and math.max(0,math.min(1,(b*f-c*e)/den)) or 0
            t=(b*s+f)/e
            if t<0 then t=0; s=math.max(0,math.min(1,-c/a))
            elseif t>1 then t=1; s=math.max(0,math.min(1,(b-c)/a)) end
        end
    end
    local ux=(p1[1]+d1[1]*s)-(p2[1]+d2[1]*t)
    local uy=(p1[2]+d1[2]*s)-(p2[2]+d2[2]*t)
    local uz=(p1[3]+d1[3]*s)-(p2[3]+d2[3]*t)
    return math.sqrt(ux*ux+uy*uy+uz*uz)
end

-- Self-collision predicate for the folds the box LIMITS don't catch: forearm or
-- tool folded back into the base, and tool into the upper arm. (Wrist-vs-forearm
-- is already LIMITS[5].) Tuned against the NBT voxel model: ~99% recall, ~4%
-- false-positive -- deliberately over-cautious, so it may reject a few safe
-- near-limit poses but rarely passes a real collision. Base modeled as a box,
-- links as segments. Returns true if the pose (probably) self-collides.
function M.selfCollides(j)
    local shoulder, elbow, wrist, tip = M.fkJoints(j)
    local sy = M.BASE.y + M.BASE_H
    local bmn = {M.BASE.x-3, sy-7.5, M.BASE.z-3}
    local bmx = {M.BASE.x+3, sy-0.5, M.BASE.z+3}
    local function lerp(a,b,t) return {a[1]+(b[1]-a[1])*t, a[2]+(b[2]-a[2])*t, a[3]+(b[3]-a[3])*t} end
    for _, t in ipairs({0, 0.25, 0.5, 0.75, 1}) do
        if ptBoxDist(lerp(elbow, wrist, t), bmn, bmx) < 4.5 then return true end  -- forearm vs base
        if ptBoxDist(lerp(wrist, tip,  t), bmn, bmx) < 4.0 then return true end   -- tool vs base
    end
    if segSegDist(wrist, tip, shoulder, elbow) < 3.0 then return true end         -- tool vs upper arm
    return false
end

-- Interpolated joint-space slew from pose a to b stays self-collision-free
-- and keeps the tool above `floor` (world y). Same 25-sample interpolation as
-- slewFloor (all joints share one duration and take the shortest angular
-- path, like moveTo + rotateTo really do).
function M.slewClean(a, b, floor)
    for k = 0, 24 do
        local t = k / 24
        local j = {}
        for i = 1, 6 do j[i] = a[i] + M.norm180(b[i] - a[i]) * t end
        local tip, wc = M.fk(j)
        if math.min(tip.y, wc.y) < floor then return false end
        if M.selfCollides(j) then return false end
    end
    return true
end

-- ---------- docking ----------

-- Pose that mates the tool's docking connector with a ship connector whose
-- BLOCK CENTER is world point `face` and whose outward normal is `dir`
-- (unit): the arm's connector block center lands DOCK_SPACING+gap along dir
-- from it with the tool axis anti-parallel to dir, so the two connector
-- faces look straight at each other. DOCK_SPACING=2 puts the two 1-block
-- connectors face-to-face across a 1-block engagement gap -- on the
-- reference builds (each computer 1 block behind its connector) a converged
-- dock puts the EE computer and the ship computer exactly 4 apart. The demo
-- standoff (kinematic L3 minus the physical COLLIDE_L3 tool) deliberately
-- keeps the tool AWAY from targets and must be cancelled here, not applied
-- -- docking wants contact. Roll is free -- the connector mates at any spin
-- -- so search a coarse ring, scoring by least joint travel from here with a
-- stickiness bonus for opts.lastRoll (continuity while tracking a moving
-- ship). Out-of-reach, limit-violating and self-colliding candidates are
-- rejected outright (a "pointing at it fully extended" solve is useless for
-- docking).
-- opts: gap (blocks, default 0), lastRoll (deg), elbow, curJ (as solve6),
-- reach (when the target is outside the reachable shell, don't fail -- pull
-- the wrist target onto the shell along the shoulder->target line, tool
-- still aligned, so the arm visibly REACHES TOWARD the ship the way the
-- 3DOF's point-at-it-fully-extended solve did; the operator steers the ship
-- until the arm locks on).
-- Returns j, roll, shortBy   or nil, err.
-- shortBy: nil for a true dock pose; >0 = reaching, that many blocks short;
-- <0 = ship too close, backed off that many blocks.
M.DOCK_SPACING = 2   -- engaged connector block centers, along dir
M.DOCK_J5_MAX  = 140  -- wrist box limit while DOCKING (measured hard-touch;
                      -- normal LIMITS[5]=134 is a safety margin selfCollides
                      -- makes unnecessary for the deliberate dock approach)

-- Limits check for dock poses: normal box limits, except the wrist gets the
-- wider DOCK_J5_MAX (selfCollides remains the real collision guard). Sparse j.
function M.dockLimitsOK(j)
    for i = 1, 6 do
        if j[i] then
            local lo, hi = M.LIMITS[i][1], M.LIMITS[i][2]
            if i == 5 then lo, hi = -M.DOCK_J5_MAX, M.DOCK_J5_MAX end
            if j[i] < lo or j[i] > hi then return false end
        end
    end
    return true
end

function M.dockPose(face, dir, opts)
    opts = opts or {}
    local gap = opts.gap or 0
    local lastRoll = opts.lastRoll or 0
    local cur = opts.curJ or M.cur
    local u = {x = -dir.x, y = -dir.y, z = -dir.z}
    local tilt, az = M.tiltAzOf(u)
    -- Kinematic tip target: physical connector center at DOCK_SPACING+gap
    -- along dir, plus the kinematic-vs-physical tool difference back OUT
    -- along the tool axis (= -dir), because solve6 places the L3 tip.
    local off = M.DOCK_SPACING + gap - (M.L3 - M.COLLIDE_L3)
    local p = {x = face.x + off*dir.x, y = face.y + off*dir.y, z = face.z + off*dir.z}
    -- The wrist center is roll-independent (p minus L3 along the tool axis),
    -- so reach can be judged once, up front -- and with a USEFUL distance:
    -- "out of reach" told the operator nothing about how far to move the ship.
    local sy = M.BASE.y + M.BASE_H
    local wdx = (p.x - M.L3*u.x) - M.BASE.x
    local wdy = (p.y - M.L3*u.y) - sy
    local wdz = (p.z - M.L3*u.z) - M.BASE.z
    local wd = math.sqrt(wdx*wdx + wdy*wdy + wdz*wdz)
    local maxR, minR = M.L1 + M.L2, math.abs(M.L1 - M.L2)
    local shortBy = nil
    if wd > maxR + 0.001 then
        if not opts.reach then
            return nil, string.format("out of reach by %.1f blocks (bring the connector closer)",
                wd - maxR)
        end
        shortBy = wd - maxR
    elseif wd <= minR + 0.001 then
        if not opts.reach or wd < 0.5 then
            return nil, string.format("%.1f blocks inside the shoulder dead zone (back the ship off)",
                minR - wd)
        end
        shortBy = -(minR - wd)
    end
    if shortBy then
        -- Clamp the wrist target onto the reach shell, keep the orientation.
        local f = (shortBy > 0 and (maxR - 0.05) or (minR + 0.05)) / wd
        p = {x = M.BASE.x + wdx*f + M.L3*u.x,
             y = sy       + wdy*f + M.L3*u.y,
             z = M.BASE.z + wdz*f + M.L3*u.z}
    end
    local bestJ, bestRoll, bestScore, firstErr
    for _, dr in ipairs({0, 45, -45, 90, -90, 135, -135, 180}) do
        local roll = M.norm180(lastRoll + dr)
        local j, warn = M.solve6(p, tilt, az, roll, opts)
        if j and warn then
            j = nil                       -- fully-extended point-at is not a dock
            warn = "out of reach"
        end
        -- Docking may need the wrist past the CONSERVATIVE box limit (134)
        -- toward the measured hard-touch (140) -- e.g. a tilted ship whose
        -- exact dock pose lands J5 at ~136, 2 deg over 134, which stranded
        -- the arm 1.7 blocks out, aligned, unable to commit (2026-07-19).
        -- selfCollides (coupling-aware) is the REAL guard and stays strict;
        -- only J5's coarse box is relaxed to DOCK_J5_MAX here.
        if j and not M.dockLimitsOK(j) then j = nil; warn = "joint limits" end
        if j and M.selfCollides(j) then j = nil; warn = "self-collision" end
        if j then
            local travel = 0
            for i = 1, 6 do travel = math.max(travel, M.absDelta(cur[i], j[i])) end
            local score = travel + (dr == 0 and 0 or 15)
            if not bestJ or score < bestScore then
                bestJ, bestRoll, bestScore = j, roll, score
            end
        elseif not firstErr then
            firstErr = warn
        end
    end
    if not bestJ then return nil, firstErr or "no reachable dock pose" end
    return bestJ, bestRoll, shortBy
end

-- ---------- peripherals ----------

function M.openModem()
    for _, side in ipairs({"top", "bottom", "left", "right", "front", "back"}) do
        if peripheral.getType(side) == "modem" then
            rednet.open(side)
            return true
        end
    end
    return false
end

function M.initSpeaker()
    for _, side in ipairs({"top", "bottom", "left", "right", "front", "back"}) do
        if peripheral.getType(side) == "speaker" then
            M.speaker = peripheral.wrap(side)
            return true
        end
    end
    return false
end

function M.beep()  if M.speaker then M.speaker.playSound("minecraft:block.note_block.bell",  1.0, 1.0) end end
function M.ding()  if M.speaker then M.speaker.playSound("minecraft:block.note_block.bell",  1.0, 2.0) end end
function M.chime() if M.speaker then M.speaker.playSound("minecraft:block.note_block.chime", 1.0, 1.2) end end

function M.countdown()
    print("  3..."); M.beep(); sleep(1)
    print("  2..."); M.beep(); sleep(1)
    print("  1..."); M.beep(); sleep(1)
    M.ding()
end

-- ---------- comms ----------

-- Boot handshake: reboot all joints for a clean state, then wait until J1..J6
-- announce. The EE announce (joint 0, from the J6 computer) is optional so a
-- missing dock setup can't brick startup.
function M.waitAllOnline()
    print("Waiting for J1..J6 (+EE)...")
    local ready, count = {}, 0
    local nextB = os.clock()
    local rebootUntil = os.clock() + 10
    while count < 6 do
        local remaining = nextB - os.clock()
        if remaining <= 0 then
            if os.clock() < rebootUntil then
                rednet.broadcast("reboot", M.P_REBOOT)
            else
                rednet.broadcast("sync", M.P_SYNC)
            end
            nextB = os.clock() + 2
            remaining = 2
        end
        local _, msg = rednet.receive(M.P_READY, remaining)
        if msg and type(msg) == "table" and type(msg.joint) == "number" and not ready[msg.joint] then
            ready[msg.joint] = true
            if msg.joint == 0 then
                M.hasEE = true
            elseif msg.joint >= 1 and msg.joint <= 6 then
                count = count + 1
                M.cur[msg.joint] = msg.angle or 0
            end
        end
    end
    if not M.hasEE then
        local deadline = os.clock() + 3
        while not M.hasEE and os.clock() < deadline do
            local _, msg = rednet.receive(M.P_READY, deadline - os.clock())
            if msg and type(msg) == "table" and msg.joint == 0 then M.hasEE = true end
        end
    end
    print(M.hasEE and "All online." or "Joints online. (No EE announce; dock features unavailable.)")
    M.log("ONLINE ee=%s cur[%s]", tostring(M.hasEE), jstr(M.cur))
end

-- Lightweight, non-rebooting sync: refreshes M.cur from live bearing angles.
-- Returns how many of the 6 joints responded.
function M.syncAngles(timeout)
    rednet.broadcast("sync", M.P_SYNC)
    local synced, n = {}, 0
    local deadline = os.clock() + (timeout or 0.8)
    while n < 6 and os.clock() < deadline do
        local _, msg = rednet.receive(M.P_READY, deadline - os.clock())
        if msg and type(msg) == "table" and type(msg.joint) == "number"
           and msg.joint >= 1 and msg.joint <= 6 and not synced[msg.joint] then
            synced[msg.joint] = true
            n = n + 1
            M.cur[msg.joint] = msg.angle or M.cur[msg.joint]
        end
    end
    M.log("SYNC n=%d cur[%s]", n, jstr(M.cur))
    return n
end

function M.waitForDone(joints, timeout)
    local pending, count = {}, 0
    for _, j in ipairs(joints) do
        if not pending[j] then pending[j] = true; count = count + 1 end
    end
    local deadline = os.clock() + (timeout or 30)
    while count > 0 do
        local t = deadline - os.clock()
        if t <= 0 then
            local missing = {}
            for jn in pairs(pending) do missing[#missing+1] = "J" .. jn end
            table.sort(missing)
            print("  WARNING: timeout waiting for " .. table.concat(missing, ", ")
                .. " - likely a physical jam (details in log.txt)")
            M.log("TIMEOUT %s after=%.1f", table.concat(missing, ","), timeout or 30)
            break
        end
        local _, msg = rednet.receive(M.P_DONE, t)
        if msg and type(msg) == "table" and msg.joint and pending[msg.joint] then
            pending[msg.joint] = nil
            count = count - 1
            if msg.joint >= 1 and msg.joint <= 6 then
                M.cur[msg.joint] = msg.angle or M.cur[msg.joint]
                M.log("DN j%d ang=%.2f", msg.joint, msg.angle or 0)
            end
        end
    end
end

-- Command a move. j may be sparse (nil entries are not commanded).
-- opts: rpm (cap, default BASE_RPM), duration (seconds; default = dominant-joint
-- rule: max delta at rpm, floored at STEP_DURATION), noWait (fire and forget,
-- for timed path streaming).
-- Returns duration, commandedJointList.
function M.moveTo(j, opts)
    opts = opts or {}
    local rpm = opts.rpm or M.BASE_RPM
    local duration = opts.duration
    if not duration then
        local deltas, maxD = {}, 0
        for i = 1, 6 do
            if j[i] then
                deltas[i] = M.absDelta(M.cur[i], j[i])
                maxD = math.max(maxD, deltas[i])
            end
        end
        duration = math.max(maxD / (rpm * 6), M.STEP_DURATION)
        -- Uniform TIP pacing (opts.tipSpeed, blocks/s): joint-angle-based
        -- durations make the tip speed depend on radius -- an 8-block hop near
        -- the base swings J1 ~48 deg (long move, gentle), but the same hop on
        -- the far side is only ~19 deg, collapses toward STEP_DURATION, and
        -- whips the tip at 20+ blocks/s -- ringing the elastic arm at the stop
        -- (measured on the square demo: near edge 5 b/s smooth, far edge 20 b/s
        -- jerky). So cap the Cartesian tip speed by stretching the shared
        -- duration; the move is still ONE constant-speed gearshift instruction
        -- per joint (mid-move RSC ramps are proven in-game to break the drive
        -- -- this shapes the only safe lever, the duration). Never shortens a
        -- move, and opts.tipMaxDur bounds the stretch so a long transit (e.g.
        -- the entry hop from home) doesn't crawl.
        if opts.tipSpeed then
            local t = {}
            for i = 1, 6 do t[i] = j[i] or M.cur[i] end
            local ta = M.fk(M.cur)
            local tb = M.fk(t)
            local dist = math.sqrt((ta.x-tb.x)^2 + (ta.y-tb.y)^2 + (ta.z-tb.z)^2)
            duration = math.max(duration,
                math.min(dist / opts.tipSpeed, opts.tipMaxDur or math.huge))
        end
        -- Joints round their speed to a whole RPM (the RSC is integer-only), so
        -- with an arbitrary shared duration each joint really finishes at
        -- delta/(6*roundedRpm) -- the small movers land well off the big ones and
        -- the move looks ragged. Best-effort finish-together within integer
        -- speeds: try slightly longer durations and keep the one whose rounded
        -- per-joint RPMs put every moving joint's finish nearest the shared mark.
        -- Starts stay simultaneous (staggering starts changes the motion path and
        -- is proven harmful); a joint whose ideal speed is under ~1 RPM still
        -- finishes early (the cosmetic snap) -- 1 RPM is the hardware floor.
        if maxD >= 0.5 then
            local nominal, bestWorst = duration, math.huge
            for k = 100, 170, 2 do
                local d = nominal * k / 100
                local worst = 0
                for i = 1, 6 do
                    if deltas[i] and deltas[i] >= 0.5 then
                        -- same clamp+round the joint's rotateTo applies
                        local r = math.floor(math.max(1, math.min(rpm, deltas[i] / (6 * d))) + 0.5)
                        worst = math.max(worst, math.abs(deltas[i] / (6 * r) - d))
                    end
                end
                if worst < bestWorst then bestWorst, duration = worst, d end
            end
        end
    end
    -- Variable speed, exactly like the 3DOF: every joint gets the SAME duration
    -- and starts at the same instant, each picking its own RPM to fill it. Do
    -- NOT stagger the starts to also cancel the small-joint snap -- delaying some
    -- joints changes the motion path (the arm travels through more-folded
    -- intermediate poses) and sweeps the long tool into the structure, which
    -- breaks homing. The integer-RPM "snap" on tiny moves is cosmetic and the
    -- 3DOF has it too; leave it alone.
    -- Only command joints that actually need to move. A joint already at its
    -- target early-returns in its own rotateTo anyway, but broadcasting the
    -- no-op still makes it re-assert idle and emit a done. Crucially, firing
    -- those redundant commands alongside a real one is exactly what made a full
    -- `home` misbehave where the single-joint jog didn't: `home` from a pose
    -- with only J5 off sent six commands (J5 + five no-ops) and J5 moved only a
    -- little, while `j5 0` (one command) worked. Pruning makes `home` issue the
    -- SAME command set the working jog does. 0.5 deg matches rotateTo's own
    -- early-return threshold, so a pruned joint is one that wouldn't have moved.
    local before = {}
    for i = 1, 6 do before[i] = M.cur[i] end
    local cmd = {}
    for i = 1, 6 do
        if j[i] and M.absDelta(M.cur[i], j[i]) >= 0.5 then
            rednet.broadcast({joint = i, angle = j[i], duration = duration, max_rpm = rpm}, M.PROTO)
            cmd[#cmd+1] = i
            M.cur[i] = j[i]   -- optimistic; waitForDone corrects from real bearings
        end
    end
    M.log("MV tgt[%s] cur[%s] dur=%.2f rpm=%d cmd=%s%s%s",
        jstr(j), jstr(before), duration, rpm, table.concat(cmd, ","),
        opts.tipSpeed and string.format(" tip=%s", tostring(opts.tipSpeed)) or "",
        opts.noWait and " nowait" or "")
    if not opts.noWait then
        local t0 = os.clock()
        M.waitForDone(cmd, duration + 5)
        M.log("MVDONE ms=%d cur[%s]", math.floor((os.clock() - t0) * 1000), jstr(M.cur))
        -- SETTLE: simultaneous multi-joint moves on this build often freeze the
        -- distal bearings (J3..J6) ~0.2s in -- the gearshift completes its feed
        -- but the bearing stops (Aeronautics sublevel physics; measured
        -- in-game 2026-07-18: victims move a time-quantum then halt; WHICH
        -- moves suffer is stateful, so it can't be pre-compensated). Single
        -- joints always deliver perfectly and re-commands always converge, so
        -- after every blocking move re-command any joint still >1.5 deg off,
        -- up to 3 extra passes. Joints' done reports give real angles, and
        -- passes shrink geometrically (typically 1-2 passes, tiny deltas).
        -- opts.noSettle skips (dance keeps its beat and accepts slop).
        if not opts.noSettle then
            for pass = 1, 3 do
                local res = {}
                local n = 0
                for i = 1, 6 do
                    if j[i] and M.absDelta(M.cur[i], j[i]) > 1.5 then
                        res[i] = j[i]
                        n = n + 1
                    end
                end
                if n == 0 then break end
                local parts = {}
                for i = 1, 6 do
                    if res[i] then parts[#parts+1] = string.format("J%d=%.1f", i, M.absDelta(M.cur[i], j[i])) end
                end
                M.log("MVSETTLE pass=%d res %s", pass, table.concat(parts, " "))
                -- explicit duration: nil would make joints fall back to their
                -- idle RSC speed (64 RPM) and snap violently
                local maxRes = 0
                for i = 1, 6 do
                    if res[i] then maxRes = math.max(maxRes, M.absDelta(M.cur[i], j[i])) end
                end
                local rdur = math.max(maxRes / (rpm * 6), M.STEP_DURATION)
                local rcmd = {}
                for i = 1, 6 do
                    if res[i] then
                        rednet.broadcast({joint = i, angle = res[i], duration = rdur, max_rpm = rpm}, M.PROTO)
                        rcmd[#rcmd+1] = i
                        M.cur[i] = res[i]
                    end
                end
                M.waitForDone(rcmd, rdur + 5)
            end
        end
    end
    return duration, cmd
end

-- ---------- homing ----------

-- Lowest height the tool (the wrist-center -> tip segment) reaches while
-- slewing joint-space from pose a to pose b (all joints share one duration,
-- like moveTo, and each takes the shortest angular path, like rotateTo).
function M.slewFloor(a, b)
    local worst = math.huge
    for k = 0, 24 do
        local t = k / 24
        local j = {}
        for i = 1, 6 do j[i] = a[i] + M.norm180(b[i] - a[i]) * t end
        local tip, wc = M.fk(j)
        worst = math.min(worst, tip.y, wc.y)
    end
    return worst
end

-- Return to home (straight up, all zeros) via a SAFE staged transit from ANY
-- pose. Two hazards, both because the tool is half the reach:
--   * a direct all-joints slew from a folded/reaching pose drags the tool
--     through the arm/structure (why streamed patterns' manual home stalled);
--   * straightening the wrist IN PLACE after a horizontal aim (poke/axes -Z:
--     the forearm points steeply down to the wrist there) sweeps the tool
--     ~20 blocks through the ground.
-- No single staging is safe from every pose, so pick per pose: FK-sample each
-- candidate's whole path and run the first that never takes the tool more
-- than a block below the ground at the base OR below wherever the tool
-- already is (terrain isn't flat -- real targets can sit below BASE.y, so the
-- check is relative, not a hard plane). Order = in-game trust:
--   1. straighten the wrist in place, then up (proven from folded/down poses)
--   2. tuck straight up to vertical           (proven: poke's inter-aim tucks)
--   3. raise the arm with the wrist still folded, unfold at the top -- clears
--      by construction (the wrist center ends L1+L2 above the shoulder);
--      needed from swept-into aim poses where 1 plows and 2 dips mid-slew.
-- opts.rpm caps every home sub-move's speed (used by follow's tow-home so the
-- arm doesn't yank a docked ship); default is the normal BASE_RPM behavior.
function M.goHome(opts)
    local mvOpts = (opts and opts.rpm) and {rpm = opts.rpm} or nil
    -- Release any docking connector BEFORE moving, so home never drags a
    -- docked ship. Harmless when nothing is docked; the brief pause lets the
    -- connector physically disengage before the arm starts to slew.
    rednet.broadcast({state = "disarm"}, M.P_DOCK)
    M.log("HOME predisarm")
    sleep(0.3)
    M.syncAngles()
    local c = {M.cur[1], M.cur[2], M.cur[3], M.cur[4], M.cur[5], M.cur[6]}
    local home = {0, 0, 0, 0, 0, 0}
    -- Instrumented move: snapshot before, move, then read the joints' real
    -- landing angles (waitForDone wrote them into M.cur) and log per joint the
    -- commanded travel vs how far it actually got and the leftover miss. Lets us
    -- see whether the same joint drops every home (systematic) or a different
    -- one each time (interference between simultaneously-moving joints).
    -- All joints move together, in sync (moveTo's finish-sync makes them arrive
    -- together). Log-only: the per-move detail lives in log.txt.
    local moveNum = 0
    local function homeMove(target)
        local before = {}
        for i = 1, 6 do before[i] = M.cur[i] end
        M.moveTo(target, mvOpts)
        moveNum = moveNum + 1
        local parts = {}
        for i = 1, 6 do
            local cmd = M.absDelta(before[i], target[i])
            if cmd >= 0.5 then
                parts[#parts+1] = string.format("J%d cmd%.0f got%.0f miss%.0f", i,
                    cmd, M.absDelta(before[i], M.cur[i]), M.absDelta(M.cur[i], target[i]))
            end
        end
        if #parts > 0 then
            M.log("HOMEMV %d %s", moveNum, table.concat(parts, " "))
        end
    end
    -- Preferred home is ONE move: all six joints at once, synchronized (per
    -- user -- no separate wrist-straightening stage). The FK ground check
    -- gates it; the staged transits below are FALLBACKS, used only from poses
    -- where the direct slew would sweep the tool below the ground (at current
    -- geometry that's just the axes swept-branch aim pose). The floor is
    -- relative to wherever the tool already is, not a hard plane, because the
    -- terrain isn't flat.
    local tip, wc = M.fk(c)
    local floor = math.min(tip.y, wc.y, M.BASE.y) - 1
    local stagings = {
        {home},                                     -- direct: everything at once
        {{c[1], c[2], c[3], 0, 0, 0}, home},        -- straighten the wrist first
        {{c[1], 0, 0, 0, 0, 0}, home},              -- tuck up to vertical first
        {{c[1], 0, 0, c[4], c[5], c[6]}, {c[1], 0, 0, 0, 0, 0}, home},  -- raise frozen, unfold on top
    }
    for si, stages in ipairs(stagings) do
        local prev, clean = c, true
        for _, s in ipairs(stages) do
            if M.slewFloor(prev, s) < floor then clean = false break end
            prev = s
        end
        if clean or si == #stagings then
            if not clean then
                print("  WARNING: every home staging dips below the start; using the wrist-frozen raise")
            end
            M.log("HOME staging=%d clean=%s from[%s]", si, tostring(clean), jstr(c))
            for _, s in ipairs(stages) do homeMove(s) end
            break
        end
    end
    -- Big single rotations land slightly short on this build (open-loop: a
    -- joint commands one fixed gearshift angle and never corrects, and the
    -- miss scales with the commanded angle -- so it shows on whichever joint
    -- swung furthest, e.g. J3 after a reaching pose). The joints report their
    -- real landing angles in their done messages, so mop up here: re-command
    -- home while anything is >1.5 deg off, at most twice -- the follow-up move
    -- is tiny and converges immediately. (In looped patterns the NEXT cycle's
    -- start-home used to do this by accident, which is why start homes looked
    -- right while end homes sat visibly short.)
    for _ = 1, 2 do
        local worst, wi = 0, nil
        for i = 1, 6 do
            local d = M.absDelta(M.cur[i], 0)
            if d > worst then worst, wi = d, i end
        end
        if worst <= 1.5 then break end
        M.log("HOMESETTLE J%d res=%.1f", wi, worst)
        homeMove(home)
    end
    M.log("HOMED cur[%s]", jstr(M.cur))
end

return M
