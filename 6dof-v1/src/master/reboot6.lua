-- Broadcast a reboot to all 6DOF joints (they listen on ik6_reboot).
for _, side in ipairs({"top","bottom","left","right","front","back"}) do
    if peripheral.getType(side) == "modem" then rednet.open(side) end
end
rednet.broadcast("reboot", "ik6_reboot")
print("Reboot broadcast sent to all joints.")
