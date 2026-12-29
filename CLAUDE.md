# Perilune — Apollo 11 AGC Observatory

Every push to `main` publishes this page to https://frontierarcana.com/perilune/. Before changing it, read https://raw.githubusercontent.com/chris-arsenault/frontier-arcana/main/INTEGRATION.md

## Overview

Perilune is a static-only, opcode-level Block II Apollo Guidance Computer (AGC) observatory and 6-DOF super-HD wireframe simulator flying Apollo 11 as a **single seamless, 195-hour continuous zero-reset mission** from Kennedy Space Center Launch Complex 39A to Statio Tranquillitatis (Sea of Tranquility), back up to lunar orbit hard dock with CSM-107 Columbia, and all the way home to Pacific Ocean splashdown near USS Hornet (CV-12):

- **`LAUNCH_TLI`** — Saturn V (SA-506) ascent from KSC LC-39A through Max-Q, S-IC/S-II/S-IVB staging, and Earth Parking Orbit insertion (`SECO-1`), carrying folded-gear LM-5 Eagle inside the SLA and the full mission propellant tree (`FullVehiclePropellantTree`) from `T+0`.
- **`CISLUNAR_LOI`** — Exact `kscEnuToEci` frame handoff from EPO into dynamically solved S-IVB Trans-Lunar Injection (`TLI` / `SECO-2`), Transposition, Docking & Extraction (`TD&E`), 3-body Translunar Coast with Passive Thermal Control & `MCC-2`, far-side SPS Lunar Orbit Insertion (`LOI-1`), LM-5 Eagle undocking & landing-gear deployment (`LM_UNDOCKING`), and Descent Orbit Insertion (`DOI_BURN`).
- **`POWERED_DESCENT`** — Mission Control uplinks Eagle's state vector and landing site to the LGC when Eagle comes round the Moon and reads up the ignition time; the crew keys it and selects `P63`; the LGC navigates, turns, and ignites on its own clock. The `moonInertialToTranquilityEnu` handoff 10 s before ignition only changes axes. LM-5 Eagle then flies Powered Descent from PDI (`P63`) through High Gate (`P64`), Terminal Landing (`P65`/`P66`), and Statio Tranquillitatis touchdown (`P68`, which the crew confirms with `V37E68E`; the LGC itself senses only the contact probes) with CSM-107 Columbia orbiting overhead.
- **`LUNAR_ASCENT_RENDEZVOUS`** — Tranquility Base surface stay until Mission Control sends the liftoff time, the insertion target and Columbia's state vector by radio, crew-thrown staging and engine-arm switches (`lmStaged`), LGC `P12` Powered Ascent on the fixed 15.57 kN RS-18 APS, radar navigation in `P20`, Coelliptic Rendezvous (`P32` CSI → `P33` CDH → `P34` 26.6° TPI → `P35` corrections) with RCS burns under `P41`, and braking and docking with CSM-107 Columbia flown by the crew's hand controllers.
- **`TEI_REENTRY_SPLASHDOWN`** — Seamless lunar-orbit LM-5 Ascent Stage jettison, far-side AJ10-137 SPS Trans-Earth Injection (`P40` TEI, `teiWindowSec`), 60-hour 3-body Transearth Coast & `MCC-5` (`mccReturnDeltaVMps`), Service Module jettison (`P62`, `smJettisoned`), exact Earth-Inertial → Pacific Recovery ENU (`EARTH_RECOVERY_ENU`) frame handoff at 400,000 ft Entry Interface (`P63`), hypersonic lifting bank-angle entry (`P64`/`P67`, `L/D ≈ 0.30`, ~2,700 K AVCOAT ablation, S-band plasma comm blackout, 12-jet CM-RCS), Earth Landing System 2× conical ribbon drogues & 3× Ringsail main parachutes, and Pacific Ocean splashdown near USS Hornet (CV-12).

The default entry preset is `FULL_MISSION` on `LAUNCH_TLI` (a single unbroken 195-hour LC-39A → Earth Orbit → TLI → Moon Landing → Lunar Ascent & Rendezvous → TEI → Reentry → Pacific Ocean Splashdown flight). Stage tabs (`LAUNCH` / `CISLUNAR` / `DESCENT` / `ASCENT` / `RETURN`) and scenario presets (such as `MAX_Q`, `TDE_DOCKING`, `LUNAR_ORBIT_DOI`, `ALARM_1202`, `FINAL_HOVER`, `ASCENT_LIFTOFF`, `CSI_BURN`, `TPI_RENDEZVOUS`, `LUNAR_DOCKING`, `TEI_FULL`, `TRANSEARTH_COAST`, `SM_JETTISON`, `ENTRY_INTERFACE`, `CHUTES_SPLASHDOWN`) act strictly as **jump-in exploration and debug checkpoints**—from any checkpoint, the simulation continues seamlessly forward across subsequent mission legs.

### Zero-Reset Continuity & Framing Invariants

- **Folded-Gear LM-5 & Full Propellant Continuity from `T+0`**: LM-5 Eagle rides stowed with folded landing gear (`lmGearDeployFrac = 0`) inside the Saturn V SLA from Pad 39A liftoff, and S-IVB / CSM SPS / LM DPS, APS & RCS propellants (plus `lmUndocked` / `lmStaged` / `smJettisoned`) are tracked continuously in `FullVehiclePropellantTree` with zero refills or checkpoint resets.
- **Exact Coordinate Frame Handoffs**: Leg transitions (`LAUNCH -> CISLUNAR` via `kscEnuToEci`, `CISLUNAR -> DESCENT` via `moonInertialToTranquilityEnu`, `DESCENT -> ASCENT` on Tranquility Base & into Moon Inertial MCI, `ASCENT -> RETURN` into Earth Inertial ECI, and Entry Interface into Pacific Recovery ENU `EARTH_RECOVERY_ENU`) are pure mathematical frame transforms preserving exact 6-DOF position, velocity, attitude, angular rate, GET/MET, mass, and propellants (`handoffCount` increments; state is never reset).
- **Bounding-Sphere + HUD Safe-Area Camera Framing**: Default and transition camera distances are derived mathematically from the active spacecraft stack's bounding sphere, viewport aspect ratio, and the unobstructed HUD safe area between the open left/right docks and top/bottom chrome so vehicles remain centered without HUD overlap.

## Architecture Boundaries

All simulation, guidance, flight software, and computer emulation modules MUST remain 100% pure TypeScript with **zero** React or DOM dependencies so they execute identically in Web Workers and Vitest (`environment: "node"`):

- `frontend/src/contracts/` — Pure TypeScript shared domain types, SI physical constants, Block II AGC channel definitions, LVDC telemetry contracts, telemetry snapshots, and Web Worker / renderer interfaces. Also the facts physics and the renderer must agree on: lunar terrain relief, the Tranquility Base site, Saturn V dimensions, and LM-5 dimensions.
- `frontend/src/agc/` — Pure TypeScript Block II AGC CPU (15-bit ones'-complement ISA, memory banking, hardware counters, interrupt controller, DSKY relay decoder, assembler/disassembler).
- `frontend/src/lvdc/` — Pure TypeScript IBM Saturn V Launch Vehicle Digital Computer (LVDC) + ST-124M inertial platform for Saturn V atmospheric pitch program, staging/jettison sequencing, Iterative Guidance Mode (IGM) orbital insertion, and S-IVB TLI guidance.
- `frontend/src/physics/` — Pure TypeScript 6-DOF rigid-body dynamics for Saturn V launch (US-76 atmosphere, transonic aero, 3-stage propulsion), Earth–Moon 3-body cislunar flight (S-IVB J-2, CSM SPS & 16-jet SM RCS), LM-5 Powered Descent (lunar gravity, DPS & 16-jet RCS, IMU/PIPA quantization, 4-beam Landing Radar, and Tranquility Base crater/boulder terrain), LM-5 ascent stage (`ascentStageFlight.ts`: staging, fixed RS-18 APS, 16-jet RCS), the Rendezvous Radar's measurements (`rendezvousRadar.ts`), and probe-and-drogue contact (`docking.ts`, `eagleDocking.ts`), and CM-107 Earth Return, Hypersonic Lifting Reentry & Splashdown (far-side TEI SPS, SM jettison, Sutton-Graves AVCOAT heating & ablation, S-band plasma blackout, 12-jet CM-RCS bank control, 2× drogue / 3× main Ringsail chutes, and Pacific Recovery ENU splashdown).
- `frontend/src/fsw/` — Pure TypeScript clean-room Block II `.agc` flight software ROM images: Colossus 249 (`P11` Launch Monitor/Backup, `P15`/`P20`/`P00`/`P40` Cislunar, LOI & TEI, `P61`–`P67` Atmospheric Entry) and Luminary 099 (`P63`–`P68` Klumpp Powered Descent guidance, `P12` Powered Ascent, `P20` radar navigation, `P32`–`P35` and `P41` Coelliptic Rendezvous, and phase-plane DAP). The ascent and rendezvous mathematics are listings in a small interpretive language (`rendezvousListings.ts`); `interpretive.ts` assembles them and the opcodes in `interpreterSource.ts` run them in idle time.
- `frontend/src/crew/` — Pure TypeScript Apollo 11 crew: the scripted `AutomatedCrew` that acts in AUTO (procedures, alarm response), the voice callout tape, and the hand controller mirror. It sees the clock and the DSKY, and acts through the same commands a person uses.
- `frontend/src/sim/` — Pure TypeScript headless simulation loops for all 5 legs and the unified continuous mission orchestrator (`UnifiedMissionSimulation`, `LaunchSimulation`, `CislunarSimulation`, `MissionSimulation`, `AscentSimulation`, `ReentrySimulation`), computer-to-vehicle hardware I/O wiring, AGC telemetry decoding, scenario jump-in checkpoints, and Web Worker entry point.
- `frontend/src/renderer/` — WebGL2 super-HD anti-aliased wireframe & volumetric bloom renderer (Saturn V, CSM/S-IVB/LM spacecraft meshes with animated SLA petals, folding/deploying LM landing gear, separated Ascent/Descent Stage meshes, glowing AVCOAT heat shield & plasma wake, drogue/main Ringsail parachutes, USS Hornet Pacific recovery beacon, Earth/Moon bodies, terrain contour mesh, Landing & Rendezvous Radar beams, velocity/thrust vectors, LPD reticle, trajectory ribbons, and bounding-sphere + HUD safe-area camera framing).
- `frontend/src/audio/` — Web Audio sound effects and stage-reactive soundtrack.
- `frontend/src/ui/` — React HUD, authentic Block II DSKY console, live AGC core/opcode inspector, DAP phase-plane oscilloscope, FDAI 8-ball, mission timeline controls, and the introduction: splash screen, help window (`helpContent.ts`) and driver.js tour (`guidedTour.ts`). Phones get their own layout (`PhoneShell.tsx`): the 3D view plus one panel at a time, reusing the desktop panels.

Allowed imports between these modules are listed in `ALLOWED_IMPORTS` in `frontend/eslint.config.js`, and `frontend/tsconfig.pure.json` compiles the pure modules without DOM types.

### Flight Computer & Crew Authority Rules

- **Saturn V Ascent & S-IVB TLI (`AUTO` / `LVDC_PRIMARY`)**: The IBM Saturn V LVDC (`src/lvdc/`) steers F-1/J-2 TVC gimbals and commands staging & engine cutoffs, while the Block II AGC (CMC `COLOSSUS`) executes real `.agc` opcodes in **P11/P15 Monitor** (and takes over as **CMC Backup** in `MANUAL` via the hand controller).
- **TD&E (`P20`), Translunar Coast (`P00`), LOI-1 (`P40`), DOI (`P30`/`P40`), Powered Descent (`P63`–`P68`), Lunar Ascent & Rendezvous (`P12`, `P20`, `P32`–`P35`, `P41`), and TEI, Reentry & Splashdown (`P40`, `P61`–`P67`)**: The Block II AGC (CMC / LGC) is 100% in command strictly through hardware I/O channels, counters, and interrupts. The AGC learns about the vehicle only through I/O channels, counter cells, and interrupts, and the vehicle obeys only AGC output channels. Outcomes such as program alarms come out of the flight software; the simulation never dictates them. One LGC runs from undocking to touchdown; the simulator writes LGC memory only in `sim/agcCheckpoint.ts`, for presets that start in mid-descent or mid-ascent.
- **Eagle's ascent and rendezvous**: The LGC keeps running from undocking to docking, and nothing outside it writes to its erasable memory except the ascent checkpoints (`loadAscentCheckpoint`). It gets Columbia's state vector by uplink in `P00`, and the crew keys the PAD. `P00` and `P12` are refused on the surface until the crew has keyed `V37E68E`. Columbia pointing her docking probe at Eagle is the simulator's work, and the log says so.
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
