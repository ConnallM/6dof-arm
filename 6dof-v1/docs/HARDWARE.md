# 6DOF Arm — Hardware, Mods & Construction Notes

Living reference for how the physical arm is built and how the mods/peripherals
interact. Code lives beside this file (computer 57). Mark anything unverified.

_Last updated: 2026-07-18._

---

## 1. Mods involved (MC 1.21.1, NeoForge)

| Mod | Role in the arm |
|---|---|
| **CC:Tweaked** (`cc-tweaked-1.21.1`) | The computers, wireless modems, rednet. One computer per joint + a master terminal + an EE computer. |
| **Create** (`create-1.21.1-6.0.10`) | Kinetics. Provides the **Rotation Speed Controller (RSC)** and **Sequenced Gearshift** CC peripherals, and the base bearing/peripheral CC classes (`getTargetAngle`, `setTargetSpeed`, etc.). |
| **Create: Aeronautics** (`create-aeronautics-bundled-1.21.1-1.3.0`) | Wrapper jar — jarjar-bundles **Create: Simulated** (`dev.simulated_team.simulated`), which actually provides the **swivel bearings** (and their `SwivelBearingPeripheral`) that each joint rotates. Assembles arm segments as physics sub-levels. |
| **Sable** (`sable-neoforge-1.21.1-2.0.3`) | The sub-level / physics-body system the arm segments live on (elastic constraints). |
| **cc_sable** (`cc_sable-neoforge-1.3.4`) | CC integration for Sable/Aeronautics. Ships Lua APIs in `rom/apis/`: `aero`, `sublevel`, `matrix`, `quaternion`. NOT "Create: Avionics" — this pack uses cc_sable, no separate bridge mod. |

`cc_sable` Lua APIs (from `rom/help/`):
- `aero.*` — `getAirPressure(vector)`, `getGravity()`, `getMagneticNorth()`, `getUniversalDrag()`, `getRaw()`, `getDefault()`
- `sublevel.*` — `isInPlotGrid()`, `getUniqueId()`, `getName()/setName()`, `getLogicalPose()`, `getLastPose()`, `getVelocity()`, `getLinearVelocity()`, `getAngularVelocity()`, `getCenterOfMass()`, `getMass()/getInverseMass()`, `getInertiaTensor()/getInverseInertiaTensor()`
- `matrix`, `quaternion` — math helpers for poses/orientation.

---

## 2. How one joint is driven

Each joint is a stack of blocks + one CC computer + a wireless modem. The
computer (`joint.lua`) auto-detects three peripherals by method signature:

- **gearshift** = has `.rotate` and `.isRunning` → Create **Sequenced Gearshift**
- **rsc** = has `.setTargetSpeed`/`.getTargetSpeed` → Create **RSC**
- **bearing** = has `.getTargetAngle` → Aeronautics **swivel bearing**

Drive chain per move:
1. `rsc.setTargetSpeed(rpm)` sets the kinetic speed feeding the joint.
2. `gearshift.rotate(degrees, dir)` rotates the shaft by a set angle at that speed.
3. The swivel bearing turns the arm segment (sub-level); `bearing.getTargetAngle()`
   reads back the resulting angle.
4. `gearshift.isRunning()` is polled to know when the rotation has finished.

### Value-type limits (VERIFIED at the bytecode level — javap on the actual jars)
- `rsc.setTargetSpeed(int)` — parameter is literally `int` (Create
  `SpeedControllerPeripheral`), clamped ~[-256, 256]. A Lua float is **truncated**
  toward zero (1.5 -> 1), not rounded, not rejected. `getTargetSpeed()` -> `float`.
- `gearshift.rotate(angle, modifier)` — Create `SequencedGearshiftPeripheral`
  parses the angle with CC's `IArguments.getInt`, which is
  `(int)((Number)arg).longValue()` -> **truncates** a float toward zero (45.5 -> 45).
  Modifier likewise an int [-2, 2] (the code uses ±1 as direction).
- **`bearing` (Aeronautics/Simulated `SwivelBearingPeripheral`) is READ-ONLY**:
  its ONLY methods are `getTargetAngle()` -> `double` and `getTargetAngleRad()` ->
  `double`. No setAngle/setSpeed/rotate. So you can READ a fractional angle but
  CANNOT command the bearing directly.
- Net: **float SENSING yes, float CONTROL no.** Both drive commands (RSC speed,
  gearshift angle) truncate floats to ints. The joint code's float-angle passthrough
  is silently truncated to whole degrees (~0.3-block EE slop). Integer speed
  quantization is why small-delta joints "snap" (can't go below 1 RPM = 6°/s) and it
  CANNOT be fixed with fractional RPM.
- (The `setAngle`/`setSpeed` strings seen in the Create jar belong to OTHER
  classes, not the swivel bearing peripheral — not a usable drive path. Verified by
  javap of `SwivelBearingPeripheral` in the bundled Create: Simulated jar
  `dev.simulated_team.simulated`.)
- The one thing the float readback enables: closed-loop correction (read exact
  angle, issue integer-degree nudges to converge) -- but that's the adaptive-control
  path that has repeatedly broken the arm; do not add without in-game evidence.

---

## 3. Physical construction

6-DOF serial arm. Segments are Create: Aeronautics / Sable physics sub-levels on
elastic constraints, so instant velocity steps ring the arm (overshoot/hover is
physical, not a command error).

### Joint chain (base → tool)
| Joint | Type | Axis | Computer ID |
|---|---|---|---|
| J1 | yaw | vertical (base) | **64** |
| J2 | pitch | shoulder | **58** |
| J3 | pitch | elbow | **59** |
| J4 | roll | forearm | **60** |
| J5 | pitch | wrist | **61** |
| J6 | roll | tool | **62** |
| — | end effector | — | **63** (standalone, announces "joint 0") |
| — | master terminal | — | **57** (runs ik6/demo/forward6/calibrate) |

### Geometry (from `arm6_config.lua`, changes over time — check the live file)
- BASE ≈ (-300.99, 72, 1735.09), BASE_H = 7 (base to shoulder axis)
- L1 ≈ 12 (upper arm), L2 ≈ 20 (forearm), L3 = 24 (kinematic tool length — the
  physical tool is 20 blocks (`COLLIDE_L3`); the extra 4 is a deliberate
  standoff so the tip stops short of target blocks)
- SPEED = 8 (RPM cap broadcast as max_rpm)
- Max tip reach = L1+L2+L3. Min reach with wrist straight = L2+L3−L1 (the
  "dead zone": points closer than that need a bent wrist).

### Home & conventions
- **Home = straight up, every bearing reads 0.**
- Orientation target = (tilt, az, roll) degrees. tilt 0 = tool up, 90 = horizontal,
  180 = straight down. az: 0 faces −Z, +90 faces −X. Orientation matrix
  `Ry(az)·Rx(−tilt)·Ry(roll)`; wrist solved as YXY Euler.
- Joint limits (`arm6.lua` LIMITS): J1/J4/J6 free; J2 ±134 (base contact ~140);
  J3 ±146 (self-collide ~150); J5 ±134 (wrist-vs-forearm ~140). MEASURED from
  the disassembled-arm NBT schematic via a voxel collision model, not guessed.
  `selfCollides()` in arm6.lua catches the folded poses the box limits miss.

### Per-joint direction flags (in each `joint.lua`)
Two independent booleans correct mounting/gearing handedness:
- `INVERT_READ` — bearing reading is mirrored (set with DRIVE for a mirrored mount).
- `INVERT_DRIVE` — drive train is reversed (set alone for a reversed gear train).
- Diagnose by jogging 20° then 0°: wrong way but returns = both flags; runs further
  = DRIVE only. On the current build every joint is wired so both flags are false.

---

## 4. Communication (rednet, `ik6_*` protocols)

Master (57) ↔ joints (58-62,64) ↔ EE (63) ↔ ship beacon (65) over wireless
modems. `ik6_*` prefix so the separate 3DOF arm (`ik_*`, terminal 42) is
unaffected.

- `ik6_arm` — move command `{joint, angle, duration, max_rpm}`. Joint computes its
  own integer RPM = round(delta/duration/6) clamped [1, max_rpm] so all joints
  share one `duration` and finish ~together (this is the "variable speed").
- `ik6_ready` / `ik6_sync` — online/status handshake (`syncAngles`, `waitAllOnline`).
- `ik6_done` — joint finished its move (angle reported back).
- `ik6_reboot` — force-reboot a joint (clears a hung gearshift wait).
- `ik6_locate` — GPS position (calibration / `check`).
- `ik6_track` — ship beacon @10Hz: `{id, x,y,z, dx,dy,dz}` = docking connector
  block center + outward facing in world coords (beacon GPS + cc_sable
  `sublevel` quaternion `{a,v={x,y,z}}`; facing set in-game by
  naming the world direction the connector points). Consumed by ik6's `follow`.
- `ik6_dock` — `{state="arm"|"disarm"}` from the master; both the EE (63) and
  the beacon (65) power their docking connectors via redstone while armed.
- `ik6_docked` — engagement report (`getConnectedName() ~= ""`) from either
  side; triggers follow's tow-home.

CC gotcha: `sleep()` discards non-timer events, so `ik6_done` broadcast during a
master `sleep()` is lost. Joints catch commands mid-move because they run a
`parallel` watch coroutine; the master does not, so it must not `waitForDone`
right after a bare `sleep`.

---

## 5. Gotchas / hard-won lessons
- Joint `joint.lua` is a byte-faithful port of the proven 3DOF joint (computer 43)
  + only: MY_JOINT, `ik6_*` names, peripheral auto-detect, J5's INVERT flags.
  Control-layer cleverness over that baseline (gain learning, stall watchdogs,
  mid-move speed ramps, master-side arrival-**stagger**) has repeatedly broken the
  arm in-game and been removed. Don't re-add without in-game evidence.
- A blocked/overstressed Create gearshift reports `isRunning()==true` forever; the
  clean port waits unbounded, so a physical stall hangs the joint → master times
  out. Recover with `reset` (ik6) / the demo's reboot fallback.
- The long tool (L3=24, half the reach) sweeps through structure on direct
  pose-to-pose transits → demos tuck through vertical between far-apart aims;
  `goHome` FK-checks candidate stagings and runs the first ground-clean one.
- **Kinetic cross-coupling / bearing freeze**: simultaneous multi-joint moves on
  nested Aeronautics sublevels sometimes freeze distal bearings ~0.2s in — the
  gearshift completes its feed but the bearing stops. Which moves suffer is
  stateful (not a fixed ratio/matrix), so it can't be pre-compensated.
  Single-joint moves always deliver perfectly, so `moveTo` settles: after every
  blocking move it re-commands any joint still >1.5° off (up to 3 passes,
  converges in 1). Do not remove the settle passes.
