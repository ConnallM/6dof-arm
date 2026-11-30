-- Reboot a single joint computer by ID (targeted ik6_reboot).
local id = tonumber(({...})[1] or "")
if not id then print("usage: reboot_one <computerID>") return end
for _, side in ipairs({"top","bottom","left","right","front","back"}) do
    if peripheral.getType(side) == "modem" then rednet.open(side) end
end
rednet.send(id, "reboot", "ik6_reboot")
print("Reboot sent to computer " .. id)
