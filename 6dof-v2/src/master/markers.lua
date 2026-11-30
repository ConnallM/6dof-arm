-- Test markers for the clutch arm demos, in WORLD block coordinates.
-- Single source of truth: the clarmpoints datapack (/function clarm:...) is
-- generated from this file by tools/markers.py, and the demos aim at the same
-- blocks. Change a marker here, regenerate the datapack, /reload.
--
-- The arm's J1 axis is at world x -272.5, z 1808.5; its base sits on the
-- sandstone at y 56. For the clarm5 build, tool-down reach at ground level is
-- a ring 5.25-12.25 blocks out from that axis (3-11 at 6 blocks up), so
-- everything lives in that ring, on the side away from the builds at x <= -288.
local M = {}

M.points = {   -- red concrete: the `points` demo touches each one (tools/layout.py, seed 7)
    {-269, 60, 1810, "east, 4 out, 4 up"},
    {-273, 61, 1796, "north, 12 out, 5 up"},
    {-270, 56, 1804, "northeast, 5 out, on the ground"},
    {-265, 66, 1796, "northeast, 14 out, 10 up"},
    {-286, 72, 1809, "west, 13 out, 16 up"},
    {-277, 67, 1823, "south, 16 out, 11 up"},
    {-265, 66, 1821, "southeast, 15 out, 10 up"},
    {-276, 60, 1817, "south, 9 out, 4 up"},
}

-- Concentric circle and square (side = diameter), centred on J1. A shift toward the front (east)
-- does not fit: the base sticks out 5.5 blocks west, the east corners would leave reach. tools/layout.py.
M.square = {cx = -272.5, y = 56, cz = 1808.5, half = 8.0}   -- lime outline, traced through its block centres
M.circle = {cx = -272.5, y = 56, cz = 1808.5, r = 8.0}        -- light blue ring

-- Blocks of the square outline: {x, y, z}
function M.squareCells()
    local s, out = M.square, {}
    for dx = -s.half, s.half do                 -- block centres sit at cx + dx
        for dz = -s.half, s.half do
            if math.abs(dx) == s.half or math.abs(dz) == s.half then
                out[#out + 1] = {math.floor(s.cx + dx), s.y, math.floor(s.cz + dz)}
            end
        end
    end
    return out
end

-- Blocks of the ring: every cell whose centre is within half a block of radius r.
function M.circleCells()
    local c, out = M.circle, {}
    local n = math.ceil(c.r + 1)
    for bx = math.floor(c.cx) - n, math.floor(c.cx) + n do
        for bz = math.floor(c.cz) - n, math.floor(c.cz) + n do
            local dx, dz = bx + 0.5 - c.cx, bz + 0.5 - c.cz
            if math.abs(math.sqrt(dx * dx + dz * dz) - c.r) < 0.5 then out[#out + 1] = {bx, c.y, bz} end
        end
    end
    return out
end

-- Every marker block, tagged, for the collision checker.
function M.all()
    local out = {}
    for _, p in ipairs(M.points) do out[#out + 1] = {p[1], p[2], p[3], "red marker"} end
    for _, b in ipairs(M.squareCells()) do out[#out + 1] = {b[1], b[2], b[3], "square marker"} end
    for _, b in ipairs(M.circleCells()) do out[#out + 1] = {b[1], b[2], b[3], "circle marker"} end
    return out
end

return M
