-- Shared motion profile for the clutch arm. The SAME file lives on every joint
-- (83-88) and the master (89): joints drive with step(), the master predicts
-- move times with sim(), so "everyone arrives together" plans match reality.
--
-- Units: speeds here are the RSC's own RPM (Create's setTargetSpeed(int) is
-- whole RPM only, 1..256). A joint geared down between the RSC and the bearing
-- turns slower: bearing RPM = RSC RPM * GEAR[j]. Gearing is how to get below
-- the 0.3 deg/tick of 1 RPM - two 1:2 reductions (GEAR 0.25) give 0.075 deg/tick.
--
-- Vibration-cancelling ramps. Every locked swivel bearing is a soft spring
-- (measured ring ~1.4-1.7 Hz, zeta ~0.13-0.20 with swivel_damping 40). The
-- speed-up and the slow-down each last RAMP_T seconds with constant
-- acceleration, which leaves very little ripple when RAMP_T is about 1.5x the
-- ring period. Moves too short to reach cruise lower their peak so each ramp
-- still lasts RAMP_T. The last TAIL degrees (scaled by GEAR) are crawled at
-- 1 RSC RPM and the clutch is cut STOP_LEAD_TICKS ticks early.
local M = {}

-- ---- per-joint gearing: bearing RPM per RSC RPM (1 = direct, 0.25 = 1:2 then 1:2)
M.GEAR = {0.25, 0.25, 0.25, 0.25, 0.25, 0.25}   -- clarm9: every gearshift on a redstone block, 1:4 everywhere (2026-11-30)

M.DPT             = 0.3   -- bearing degrees per tick per bearing RPM (6 deg/s per RPM, 20 ticks/s)
M.TICK            = 0.05
M.SLOW_RPM        = 1     -- slowest RSC speed (whole RPM)
M.RSC_MAX         = 256   -- RSC limit
M.BEARING_MAX     = 96    -- Simulated's max_swivel_bearing_speed (server config)
M.MAX_RPM         = M.RSC_MAX
M.RAMP_T          = 1.0   -- s per speed ramp. ~1.5x the measured ring period: in simulation
                          -- against the measured rings (1.38-1.66 Hz) this left ~4x less ripple
                          -- than exactly one period, because integer RPM steps + the 1 RPM tail
                          -- spoil the exact cancellation; longer barely helps.
M.TAIL            = 1.0   -- degrees crawled at 1 RSC RPM before the stop, at GEAR 1 (scales with GEAR)
M.LAG_TICKS       = 2     -- an RSC speed change takes effect this many ticks later
M.STOP_LEAD_TICKS = 1.5   -- cut the clutch this many slowest-speed ticks before the target
M.START_DELAY     = 0.1   -- s between setting the speed and engaging the clutch
M.SETTLE          = 0.15  -- s after cutting the clutch before reading the angle

function M.gear(j) return M.GEAR[j] or 1 end
-- bearing degrees per tick per RSC RPM for joint j
function M.dpt(j) return M.DPT * M.gear(j) end
-- highest RSC speed joint j may use (RSC limit and the bearing's speed limit)
function M.capRsc(j) return math.max(M.SLOW_RPM, math.min(M.RSC_MAX, math.floor(M.BEARING_MAX / M.gear(j)))) end
function M.stopAt(j) return M.dpt(j) * M.SLOW_RPM * M.STOP_LEAD_TICKS end
function M.skipBelow(j) return M.dpt(j) * M.SLOW_RPM * 0.5 end
function M.tol(j) return M.dpt(j) * M.SLOW_RPM * 1.2 end   -- accept a landing within this

-- Planner state for joint j moving d degrees, cruise cap `cruise` RSC RPM.
function M.new(j, d, cruise, rampT)
    local dpt = M.dpt(j)
    local tail = M.TAIL * M.gear(j)
    local rampTicks = math.max(1, (rampT or M.RAMP_T) / M.TICK)
    -- peak speed that still gives a full-length ramp up AND down on this distance
    local fit = math.max(0, d - tail) / (dpt * rampTicks)
    local peak = math.max(M.SLOW_RPM, math.min(cruise, M.capRsc(j), fit))
    return {peak = peak, a = math.max(0.05, peak / rampTicks), v = 0, dpt = dpt, tail = tail}
end

-- Integer RSC RPM to command now, r = bearing degrees still to go.
function M.step(st, r)
    local brake = math.sqrt(math.max(0, 2 * st.a * (r - st.tail) / st.dpt))
    st.v = math.min(st.peak, st.v + st.a, brake)
    local rpm = math.floor(st.v + 0.5)
    if rpm < M.SLOW_RPM then rpm = M.SLOW_RPM end
    return rpm
end

-- Predicted seconds for joint j moving d degrees. Mirrors the joint's loop
-- tick for tick, with the RSC applying each new speed LAG_TICKS ticks late.
function M.sim(j, d, cruise, rampT)
    if d <= M.skipBelow(j) then return 0 end
    local stopAt = M.stopAt(j)
    local st = M.new(j, d, cruise, rampT)
    local pipe = {}
    for i = 1, M.LAG_TICKS do pipe[i] = M.SLOW_RPM end
    pipe[#pipe + 1] = M.step(st, d)
    local r, ticks = d, 0
    while r > stopAt and ticks < 200000 do
        local applied = table.remove(pipe, 1)
        r = r - st.dpt * applied
        ticks = ticks + 1
        pipe[#pipe + 1] = M.step(st, r)
    end
    return M.START_DELAY + ticks * M.TICK + M.SETTLE
end

-- Lowest cruise RSC RPM (<= cap) that still finishes joint j's d-degree move
-- within `duration`; the cap if even that can't make it.
function M.cruiseFor(j, d, duration, cap, rampT)
    cap = math.max(M.SLOW_RPM, math.min(cap, M.capRsc(j)))
    if not duration or duration <= 0 or M.sim(j, d, cap, rampT) >= duration then return cap end
    local lo, hi = M.SLOW_RPM, cap
    while lo < hi do
        local mid = math.floor((lo + hi) / 2)
        if M.sim(j, d, mid, rampT) <= duration then hi = mid else lo = mid + 1 end
    end
    return lo
end

return M
