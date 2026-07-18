-- Joint computer startup: run the joint controller.
-- The guard makes startup idempotent -- if anything ever re-runs /startup.lua
-- (e.g. a secondary shell), a SECOND joint.lua must not start: two instances
-- driving the same gearshift stack rotate() instructions and corrupt every move.
if _G.__ARM_STARTUP_RAN then return end
_G.__ARM_STARTUP_RAN = true

shell.run("joint.lua")
