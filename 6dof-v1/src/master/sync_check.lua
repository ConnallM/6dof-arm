-- Broadcast a sync and report which joints answer within 2s.
for _, side in ipairs({"top","bottom","left","right","front","back"}) do
    if peripheral.getType(side) == "modem" then rednet.open(side) end
end
rednet.broadcast("sync", "ik6_sync")
local seen = {}
local deadline = os.clock() + 2
while os.clock() < deadline do
    local _, msg = rednet.receive("ik6_ready", deadline - os.clock())
    if type(msg) == "table" and msg.joint then
        seen[msg.joint] = msg.angle
    end
end
for j = 1, 6 do
    print(string.format("J%d: %s", j, seen[j] and string.format("%.2f", seen[j]) or "NO ANSWER"))
end
