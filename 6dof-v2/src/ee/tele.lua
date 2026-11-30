-- Body telemetry for the clutch arm. Runs alongside the joint program (and on
-- the EE). Each arm body is a Sable sub-level; the computer riding on body k
-- can read that body's physics through cc_sable's `sublevel` API:
--   body 1 (moved by J1) = computer 84, body 2 = 85, ... body 5 = 88, body 6 = EE 90.
-- Computer 83 (J1) sits on the base, which is not a sub-level: no telemetry.
--
-- cl6_probe  -> reply cl6_probed {body, snap = mass, com, inertia, pose}
-- cl6_rec {dur, tag} -> record the body's orientation + angular velocity every
--                tick for dur seconds, then reply cl6_recd with the samples.
local M = {}

local function v3(t) return {t.x, t.y, t.z} end

-- cc_sable's Lua wrapper turns orientations into quaternion objects {a = w, v = vector};
-- the raw native API gives {x, y, z, w}. Accept both, return {w, x, y, z}.
local function quat(o)
    if o.a ~= nil and o.v ~= nil then return {o.a, o.v.x, o.v.y, o.v.z} end
    return {o.w, o.x, o.y, o.z}
end

-- Matrix tables come over as {[i] = {[j] = v}}; accept 0- or 1-based keys.
local function mat(m)
    local base = (m[0] ~= nil) and 0 or 1
    local out = {}
    for i = 1, 3 do
        out[i] = {}
        for j = 1, 3 do out[i][j] = m[i - 1 + base][j - 1 + base] end
    end
    return out
end

function M.available()
    return sublevel ~= nil and sublevel.isInPlotGrid ~= nil and sublevel.isInPlotGrid()
end

function M.snapshot()
    if not M.available() then return nil end
    local ok, res = pcall(function()
        local p = sublevel.getLogicalPose()
        return {
            mass = sublevel.getMass(),
            com = v3(sublevel.getCenterOfMass()),
            inertia = mat(sublevel.getInertiaTensor()),
            pos = v3(p.position),
            rot = v3(p.rotationPoint),
            q = quat(p.orientation),
            scale = type(p.scale) == "table" and v3(p.scale) or p.scale,
            w = v3(sublevel.getAngularVelocity()),
        }
    end)
    return ok and res or nil
end

function M.loop(P, body)
    if body < 1 then
        while true do os.pullEvent("__cl6_no_telemetry") end   -- base: nothing to report
    end
    while true do
        local id, m, proto = rednet.receive()
        if proto == P .. "probe" then
            rednet.send(id, {body = body, snap = M.snapshot()}, P .. "probed")
        elseif proto == P .. "rec" and type(m) == "table" and M.available() then
            local dur = math.min(tonumber(m.dur) or 5, 40)
            local ts, qs, ws = {}, {}, {}
            local t0 = os.epoch("utc")
            local stopAt = t0 + dur * 1000
            while os.epoch("utc") < stopAt do
                local ok, pose = pcall(sublevel.getLogicalPose)
                local ok2, w = pcall(sublevel.getAngularVelocity)
                if ok and ok2 and pose and w then

                    ts[#ts + 1] = os.epoch("utc")
                    qs[#qs + 1] = quat(pose.orientation)
                    ws[#ws + 1] = {w.x, w.y, w.z}
                end
                sleep(0.05)
            end
            rednet.send(id, {body = body, tag = m.tag, t = ts, q = qs, w = ws}, P .. "recd")
        end
    end
end

return M
