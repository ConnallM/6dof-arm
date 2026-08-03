# 6DOF Robot Arm — Create: Aeronautics + CC:Tweaked

A fully working six-axis robot arm in survival-buildable Minecraft: Create
kinetics drive Aeronautics swivel bearings, one ComputerCraft computer per
joint runs the servo loop, and a master terminal does full position +
orientation inverse kinematics, self-collision checking, and showcase demos
(square/circle traces, a tip-pinned orientation sweep, pick & place, and a
jukebox dance).

Joint order, base to tip: **yaw, pitch, pitch, roll, pitch, roll** — a classic
6R arm. Home pose = every bearing at 0 = arm pointing straight up.

## Requirements

Minecraft **1.21.1 / NeoForge** with:

| Mod | Why |
|---|---|
| [CC:Tweaked](https://modrinth.com/mod/cc-tweaked) | the computers, wireless modems, rednet |
| [Create](https://modrinth.com/mod/create) (6.0.x) | rotation speed controllers + sequenced gearshifts |
| [Create: Aeronautics](https://modrinth.com/mod/create-aeronautics) (bundled 1.3.0) | swivel bearings; arm segments become physics sub-levels |
| Sable | the sub-level physics system Aeronautics builds on |
| cc_sable | CC integration for Sable/Aeronautics |

You also need a CC **GPS constellation** covering the arm's airspace — the
calibration step reads every joint computer's position via `gps.locate`.

## Printing the arm

`schematics/6dof_arm.nbt` is the complete arm (7×61×7, 1125 blocks), exported
**disassembled** — all blocks in the main world, straight-up home pose — so it
can be printed with a Create schematicannon and then assembled in place. Each
of the six `simulated:swivel_bearing` blocks carries the arm segment above it
as a nested physics sub-level once assembled.

Printed computers come up blank with fresh IDs; IDs don't matter to the
software (each joint identifies itself via `MY_JOINT` in its own `joint.lua`).

## Installing the software

One computer per role; copy files from `src/`:

| Role | Files | Notes |
|---|---|---|
| master terminal | `src/master/*` | needs a wireless modem; speaker optional (countdowns, dings, the dance's beat) |
| each of the 6 joints | `src/joint/joint.lua` + `startup.lua` | set `MY_JOINT` (1 = base yaw … 6 = tool roll); needs wireless modem, sequenced gearshift, swivel bearing, RSC adjacent (auto-detected) |
| end effector | `src/ee/startup.lua` | rides at the tool tip; GPS reference for calibration, announces as "joint 0", optionally drives a docking connector |
| ship docking beacon (optional) | `src/ship/startup.lua` | one computer + one docking connector anywhere on a ship; broadcasts the connector's position **and facing** for `ik6`'s `follow` — set `CONNECTOR_OFFSET`, `CONNECTOR_FACING`, `DOCK_SIDE` at the top |

Easiest install routes: drop the files into
`saves/<world>/computercraft/computer/<id>/` on disk, or `wget` the raw
GitHub URLs in-game.

All comms use `ik6_*` rednet protocols with per-joint addressing, so several
arms (or an unrelated 3DOF sibling on `ik_*`) can share the airwaves.

## Commissioning

1. Boot all joint computers (startup runs `joint.lua`).
2. On the master run `forward6` → jog each joint `j<n> 20` then `j<n> 0` and
   verify direction: J1 yaw + swings from -Z toward -X; pitch + tilts toward
   the current heading; roll + matches yaw's sense when vertical. If a joint
   misbehaves:
   - moves the wrong way but returns to start → mirrored bearing mount: set
     `INVERT_READ = true` **and** `INVERT_DRIVE = true` in its `joint.lua`
   - second jog runs further away (20 → 40) → reversed drive train: set
     `INVERT_DRIVE = true` only
3. Physically home the arm (straight up, all bearings 0).
4. Run `ik6` — with no config it walks you through GPS calibration and writes
   `arm6_config.lua` (geometry is derived from the Y positions of the joint
   computers, so the arm must really be straight up).
5. Test a target; if the tip lands consistently off, tune the `*_OFF`
   constants in `calibrate.lua` and `recalibrate`.
6. The joint limits in `arm6.lua` (`LIMITS`, `selfCollides`) were measured for
   this exact structure — if you modify the arm, re-derive or re-tighten them.

## Programs (master)

- **`ik6`** — interactive IK terminal. `x y z` (position, wrist straight),
  `x y z tilt az roll` (full pose; tilt 0 = tool up, 90 = horizontal,
  180 = straight down; az 0 faces -Z, +90 faces -X), `orient` (re-aim, tip
  stays put), `fk`, `j<n> <deg>`, `home`, `elbow high|low`,
  `load <path> [secs]`, `follow <id> [gap]` (dock with a ship — see below),
  `check` (FK vs EE GPS ground truth), `reset`, `recalibrate`.
- **`forward6`** — raw joint jogging; the commissioning tool.
- **`demo`** — showcase patterns, all point-to-point synchronized moves (the
  arm's strength): `square`, `circle` (12-point ring), `axes` (the 6DOF
  showcase: tip pinned while the tool sweeps -X → -Y → -Z), `pickplace`,
  `dance` (Create's mechanical-arm jukebox rave, reimplemented for 6 joints),
  `test` (8 points spanning the reach envelope), `stress` (folds to the joint
  limits), `testall`. Add `loop` to any pattern to repeat until Enter.
- **`circle6` / `line6`** — path-file generators for `ik6`'s `load`.
- **`reboot6` / `reboot_one <id>` / `sync_check`** — fleet utilities.

## Docking with a ship

The 3DOF sibling arm needed a whole aiming rig on the ship — a turret brain, a
2-axis gimbal and two GPS reference computers — because that arm could only
place its end effector, not aim it. The 6DOF arm aims its own tool, so the
ship side is just **one computer and one docking connector in any fixed spot**
(`src/ship/startup.lua`):

- The beacon reads its own GPS and the ship's orientation quaternion (the
  cc_sable `sublevel` API) and broadcasts the connector's block-center world
  position + outward facing as `ik6_track` at 10 Hz. **Set the facing once**:
  press Enter in the beacon's terminal. If the arm aims at the wrong **side**
  of the ship, type `yaw` to turn the stored facing a quarter turn (repeat
  until it lines up — no measuring, and it then holds at every attitude);
  otherwise name the direction the connector points — a compass word
  (`north`/`south`/`east`/`west`/`up`/`down`) or `x y z`. This works whether or not the pose API tracks attitude
  (persists in `dock_cal.dat`); bare Enter instead captures by holding the
  connector straight down (needs a rotation-tracking ship). If a rotated ship
  aims mirrored, set `CONJUGATE = true`.
- On the master, `follow <beacon id>` tracks the beacon: every update solves a
  full 6DOF pose with the tool axis anti-parallel to the connector normal
  (roll is free — the solver picks the reachable roll with the least wrist
  travel and sticks to it). Within ~1 block of mating distance both
  connectors are armed (`ik6_dock` → redstone); once either side reports
  engagement (`ik6_docked`) the arm stops tracking, holds the dock 5 s, and
  releases. Any `home` also disarms the connectors first, so homing never
  drags a docked ship. `Enter` stops the follow at any time.
- With `gap 0` the two connector blocks converge to centers 2 apart (faces 1
  apart — the engaged spacing; the two computers end up exactly 4 apart when
  each sits 1 block behind its connector). `gap` adds/removes blocks from
  that spacing: `follow 65 1` stops one block further out, `follow 65 -1`
  presses in.
- Out-of-reach targets aren't ignored: the arm reaches toward the ship along
  the shoulder→target line with the connector already aligned, and the
  terminal prints how many blocks short it is — steer the ship until it locks
  on. The reachable bubble is real, though: the wrist (24 blocks behind the
  connector target, opposite its facing) must land 8–32 blocks from the
  shoulder.

### Demo markers

The marked demos run at **fixed world coordinates** (the `FIXED` table at the
top of `demo.lua`) so physical marker blocks line up with what the arm traces.
`datapack/armpoints` places/clears them: `/reload`, then `/function
arm:<demo>` and `/function arm:<demo>_clear` (`arm:place`/`arm:clear` for
test, `arm:clear_all` for everything). **These coordinates are for the
reference build's world** — after moving/printing the arm, update `FIXED` and
the datapack functions together.

## Logging

The computers keep their terminals quiet and write rich event logs instead:
every computer appends one line per event to its own `/log.txt` (auto-rotated
to `/log.old` at 200 KB), format `<epoch_ms> <who> <EVENT> k=v ...`.
`os.epoch("utc")` is identical host real time on all computers, so the seven
files merge into one global timeline — invaluable for debugging motion issues.
Master events: MV/DN/MVDONE/MVSETTLE, SYNC, TIMEOUT, HOME/HOMEMV/HOMESETTLE,
DEMO/PASS/STEP. Joint events: BOOT, RX, ROT, SAMP (angle every 0.5 s
mid-move), ROTEND, SETTLE, REROUTE, EARLY, DONE, ERR, REBOOT.

## Hardware notes

[docs/HARDWARE.md](docs/HARDWARE.md) documents the drive chain (RSC →
sequenced gearshift → swivel bearing), the integer-only control limits
verified at the bytecode level, the measured self-collision limits, and the
hard-won lessons (why the joints stay dumb-and-faithful, why moves settle,
what broke when we tried to be clever).

## Repository layout

```
schematics/6dof_arm.nbt      the arm, printable (Create schematic, disassembled)
src/master/                  master terminal programs + shared arm6.lua library
src/joint/                   per-joint servo controller
src/ee/                      end-effector computer
datapack/armpoints/          demo marker blocks (world-specific coordinates)
docs/HARDWARE.md             construction / mod-interaction reference
```

## License

MIT — see [LICENSE](LICENSE).
