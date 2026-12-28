# Perilune — Apollo 11 AGC Observatory

Every push to `main` publishes this page to https://frontierarcana.com/perilune/. Before changing it, read https://raw.githubusercontent.com/chris-arsenault/frontier-arcana/main/INTEGRATION.md

## Overview

Perilune is a static-only, opcode-level Block II Apollo Guidance Computer (AGC) observatory and 6-DOF super-HD wireframe simulator flying Apollo 11 as a **single seamless, continuous zero-reset mission** from Kennedy Space Center Launch Complex 39A to Statio Tranquillitatis (Sea of Tranquility) and back up to lunar orbit hard dock with CSM-107 Columbia:

- **`LAUNCH_TLI`** — Saturn V (SA-506) ascent from KSC LC-39A through Max-Q, S-IC/S-II/S-IVB staging, and Earth Parking Orbit insertion (`SECO-1`), carrying folded-gear LM-5 Eagle inside the SLA and the full mission propellant tree (`FullVehiclePropellantTree`) from `T+0`.
- **`CISLUNAR_LOI`** — Exact `kscEnuToEci` frame handoff from EPO into dynamically solved S-IVB Trans-Lunar Injection (`TLI` / `SECO-2`), Transposition, Docking & Extraction (`TD&E`), 3-body Translunar Coast with Passive Thermal Control & `MCC-2`, far-side SPS Lunar Orbit Insertion (`LOI-1`), LM-5 Eagle undocking & landing-gear deployment (`LM_UNDOCKING`), and Descent Orbit Insertion (`DOI_BURN`).
- **`POWERED_DESCENT`** — Exact `moonInertialToTranquilityEnu` frame handoff from DOI into LM-5 Eagle Powered Descent from PDI (`P63`) through High Gate (`P64`), Terminal Landing (`P65`/`P66`), and Statio Tranquillitatis touchdown (`P68`) with CSM-107 Columbia orbiting overhead.
- **`LUNAR_ASCENT_RENDEZVOUS`** — Seamless Tranquility Base surface stay awaiting live CSM-107 Columbia overflight (`ascentWindowSec`), pyrotechnic staging leaving the Descent Stage behind (`lmStaged`), Block II LGC `P12` Powered Ascent with the fixed 15.57 kN RS-18 APS into retrograde lunar orbit, Coelliptic Rendezvous (`P32` CSI → `P33` CDH → `P34` 26.6° TPI Lambert intercept → `P35` TPF braking) guided by Rendezvous Radar, and lunar-orbit hard dock with CSM-107 Columbia.

The default entry preset is `FULL_MISSION` on `LAUNCH_TLI` (a single unbroken LC-39A → Tranquility Base → Lunar Orbit Hard Dock flight). Stage tabs (`LAUNCH` / `CISLUNAR` / `DESCENT` / `ASCENT`) and scenario presets (such as `MAX_Q`, `TDE_DOCKING`, `LUNAR_ORBIT_DOI`, `ALARM_1202`, `FINAL_HOVER`, `ASCENT_LIFTOFF`, `CSI_BURN`, `TPI_RENDEZVOUS`, `LUNAR_DOCKING`) act strictly as **jump-in exploration and debug checkpoints**—from any checkpoint, the simulation continues seamlessly forward across subsequent mission legs.

### Zero-Reset Continuity & Framing Invariants

- **Folded-Gear LM-5 & Full Propellant Continuity from `T+0`**: LM-5 Eagle rides stowed with folded landing gear (`lmGearDeployFrac = 0`) inside the Saturn V SLA from Pad 39A liftoff, and S-IVB / CSM SPS / LM DPS, APS & RCS propellants (plus `lmUndocked` / `lmStaged`) are tracked continuously in `FullVehiclePropellantTree` with zero refills or checkpoint resets.
- **Exact Coordinate Frame Handoffs**: Leg transitions (`LAUNCH -> CISLUNAR` via `kscEnuToEci`, `CISLUNAR -> DESCENT` via `moonInertialToTranquilityEnu`, `DESCENT -> ASCENT` on Tranquility Base & into Moon Inertial MCI) are pure mathematical frame transforms preserving exact 6-DOF position, velocity, attitude, angular rate, GET/MET, mass, and propellants (`handoffCount` increments; state is never reset).
- **Bounding-Sphere + HUD Safe-Area Camera Framing**: Default and transition camera distances are derived mathematically from the active spacecraft stack's bounding sphere, viewport aspect ratio, and the unobstructed HUD safe area between the open left/right docks and top/bottom chrome so vehicles remain centered without HUD overlap.

## Architecture Boundaries

All simulation, guidance, flight software, and computer emulation modules MUST remain 100% pure TypeScript with **zero** React or DOM dependencies so they execute identically in Web Workers and Vitest (`environment: "node"`):

- `frontend/src/contracts/` — Pure TypeScript shared domain types, SI physical constants, Block II AGC channel definitions, LVDC telemetry contracts, telemetry snapshots, and Web Worker / renderer interfaces. Also the facts physics and the renderer must agree on: lunar terrain relief, the Tranquility Base site, Saturn V dimensions, and LM-5 dimensions.
- `frontend/src/agc/` — Pure TypeScript Block II AGC CPU (15-bit ones'-complement ISA, memory banking, hardware counters, interrupt controller, DSKY relay decoder, assembler/disassembler).
- `frontend/src/lvdc/` — Pure TypeScript IBM Saturn V Launch Vehicle Digital Computer (LVDC) + ST-124M inertial platform for Saturn V atmospheric pitch program, staging/jettison sequencing, Iterative Guidance Mode (IGM) orbital insertion, and S-IVB TLI guidance.
- `frontend/src/physics/` — Pure TypeScript 6-DOF rigid-body dynamics for Saturn V launch (US-76 atmosphere, transonic aero, 3-stage propulsion), Earth–Moon 3-body cislunar flight (S-IVB J-2, CSM SPS & 16-jet SM RCS), LM-5 Powered Descent (lunar gravity, DPS & 16-jet RCS, IMU/PIPA quantization, 4-beam Landing Radar, and Tranquility Base crater/boulder terrain), and LM-5 Lunar Ascent & Coelliptic Rendezvous (pyrotechnic staging, fixed RS-18 APS, Rendezvous Radar, and universal-variable Lambert targeting).
- `frontend/src/fsw/` — Pure TypeScript clean-room Block II `.agc` flight software ROM images: Colossus 249 (`P11` Launch Monitor/Backup, `P15`/`P20`/`P00`/`P40` Cislunar & LOI) and Luminary 099 (`P63`–`P68` Klumpp Powered Descent guidance, `P12` Powered Ascent, `P32`–`P35` Coelliptic Rendezvous, and phase-plane DAP).
- `frontend/src/crew/` — Pure TypeScript Apollo 11 crew: the scripted `AutomatedCrew` that acts in AUTO (procedures, alarm response), the voice callout tape, and the hand controller mirror. It sees the clock and the DSKY, and acts through the same commands a person uses.
- `frontend/src/sim/` — Pure TypeScript headless simulation loops for all 4 legs and the unified continuous mission orchestrator (`UnifiedMissionSimulation`, `LaunchSimulation`, `CislunarSimulation`, `MissionSimulation`, `AscentSimulation`), computer-to-vehicle hardware I/O wiring, AGC telemetry decoding, scenario jump-in checkpoints, and Web Worker entry point.
- `frontend/src/renderer/` — WebGL2 super-HD anti-aliased wireframe & volumetric bloom renderer (Saturn V, CSM/S-IVB/LM spacecraft meshes with animated SLA petals, folding/deploying LM landing gear, and separated Ascent/Descent Stage meshes, Earth/Moon bodies, terrain contour mesh, Landing & Rendezvous Radar beams, velocity/thrust vectors, LPD reticle, trajectory ribbons, and bounding-sphere + HUD safe-area camera framing).
- `frontend/src/audio/` — Web Audio sound effects and stage-reactive soundtrack.
- `frontend/src/ui/` — React HUD, authentic Block II DSKY console, live AGC core/opcode inspector, DAP phase-plane oscilloscope, FDAI 8-ball, mission timeline controls, and the introduction: splash screen, help window (`helpContent.ts`) and driver.js tour (`guidedTour.ts`). Phones get their own layout (`PhoneShell.tsx`): the 3D view plus one panel at a time, reusing the desktop panels.

Allowed imports between these modules are listed in `ALLOWED_IMPORTS` in `frontend/eslint.config.js`, and `frontend/tsconfig.pure.json` compiles the pure modules without DOM types.

### Flight Computer & Crew Authority Rules

- **Saturn V Ascent & S-IVB TLI (`AUTO` / `LVDC_PRIMARY`)**: The IBM Saturn V LVDC (`src/lvdc/`) steers F-1/J-2 TVC gimbals and commands staging & engine cutoffs, while the Block II AGC (CMC `COLOSSUS`) executes real `.agc` opcodes in **P11/P15 Monitor** (and takes over as **CMC Backup** in `MANUAL` via the hand controller).
- **TD&E (`P20`), Translunar Coast (`P00`), LOI-1 (`P40`), DOI (`P30`/`P40`), Powered Descent (`P63`–`P68`), and Lunar Ascent & Rendezvous (`P12`, `P32`–`P35`)**: The Block II AGC (CMC / LGC) is 100% in command strictly through hardware I/O channels, counters, and interrupts. The AGC learns about the vehicle only through I/O channels, counter cells, and interrupts, and the vehicle obeys only AGC output channels. Outcomes such as program alarms come out of the flight software; the simulation never dictates them.
- **All stages (`AUTO` vs `MANUAL`)**: In `AUTO`, the scripted `AutomatedCrew` (`src/crew/`) observes the clock and DSKY and enters real cockpit commands (`DSKY_KEY`, alarm `KEY_REL`); in `MANUAL`, the human at the page operates them.

## Coordinate Conventions

- **Local Landing Site ENU Frame (`enu`)**: Origin at nominal Tranquility Base surface (`0.67408° N, 23.47297° E`); `+X` = East, `+Y` = North, `+Z` = Up (radially outward from Moon center).
- **LM Body Frame (`body`)**: Right-handed spacecraft frame: `+X` = Forward (out Commander/LMP windows & LPD), `+Y` = Left / Port (toward Commander station), `+Z` = Up / DPS thrust axis (pointing upward through the Ascent Stage; `Forward × Left = Up`).
- **Quaternions (`Quat`)**: Unit Hamilton quaternions `[w, x, y, z]` mapping vectors from Body frame to ENU frame (`v_enu = q * [0, v_body] * q*`).
- **Units**: Strict SI throughout (`m`, `kg`, `s`, `rad`, `N`, `N·m`).

## Verification

Run the full CI gate locally from the repository root before committing or opening a PR:

```bash
make ci
```

Individual targets: `make lint`, `make lint-fix`, `make format`, `make format-check`, `make typecheck`, `make test`, `make build`, `make dev`.

After changing anything visible, also run `make phone-check`. It opens the built site at phone sizes in Chrome and checks for clipped text, small touch targets, overlap and touch behaviour.
