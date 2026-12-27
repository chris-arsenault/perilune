# Perilune — Apollo 11 AGC Observatory

Every push to `main` publishes this page to https://frontierarcana.com/perilune/. Before changing it, read https://raw.githubusercontent.com/chris-arsenault/frontier-arcana/main/INTEGRATION.md

## Overview

Perilune is a static-only, opcode-level Block II Apollo Guidance Computer (AGC) observatory and 6-DOF super-HD wireframe simulator of Apollo 11 Powered Descent (PDI through Statio Tranquillitatis touchdown).

## Architecture Boundaries

All simulation, guidance, flight software, and computer emulation modules MUST remain 100% pure TypeScript with **zero** React or DOM dependencies so they execute identically in Web Workers and Vitest (`environment: "node"`):

- `frontend/src/contracts/` — Pure TypeScript shared domain types, SI physical constants, Block II AGC channel definitions, telemetry snapshots, and Web Worker / renderer interfaces. Also the facts physics and the renderer must agree on: lunar terrain relief, the Tranquility Base site, and LM-5 dimensions.
- `frontend/src/agc/` — Pure TypeScript Block II AGC CPU (15-bit ones'-complement ISA, memory banking, hardware counters, interrupt controller, DSKY relay decoder, assembler/disassembler).
- `frontend/src/physics/` — Pure TypeScript 6-DOF Lunar Module rigid-body dynamics, lunar gravity (central + J2 + Coriolis/centrifugal), DPS & 16-jet RCS propulsion, propellant depletion/slosh, IMU/PIPA quantization, 4-beam Landing Radar raycasting, and Tranquility Base procedural crater/boulder terrain.
- `frontend/src/fsw/` — Pure TypeScript Luminary 099-inspired AGC flight software ROM image & executive/waitlist/PINBALL/SERVICER/P63–P68 Klumpp guidance & phase-plane DAP.
- `frontend/src/crew/` — Pure TypeScript Apollo 11 crew: the scripted crew that acts in AUTO (procedures, alarm response), the voice callout tape, and the hand controller mirror. It sees the clock and the DSKY, and acts through the same commands a person uses.
- `frontend/src/sim/` — Pure TypeScript headless simulation loop, the wiring between AGC and vehicle (`agcInterface.ts`), AGC telemetry decoding, scenario presets, and Web Worker entry point.
- `frontend/src/renderer/` — WebGL2 super-HD anti-aliased wireframe & volumetric bloom renderer (LM spacecraft mesh, terrain contour mesh, radar cones, velocity/thrust vectors, LPD reticle, trajectory ribbons).
- `frontend/src/audio/` — Web Audio sound effects and stage-reactive soundtrack.
- `frontend/src/ui/` — React HUD, authentic Block II DSKY console, live AGC core/opcode inspector, DAP phase-plane oscilloscope, FDAI 8-ball, mission timeline controls, and the introduction: splash screen, help window (`helpContent.ts`) and driver.js tour (`guidedTour.ts`). Phones get their own layout (`PhoneShell.tsx`): the 3D view plus one panel at a time, reusing the desktop panels.

Allowed imports between these modules are listed in `ALLOWED_IMPORTS` in `frontend/eslint.config.js`, and `frontend/tsconfig.pure.json` compiles the pure modules without DOM types.

The AGC learns about the vehicle only through I/O channels, counter cells and interrupts, and the vehicle obeys only AGC output channels. Outcomes such as program alarms come out of the flight software; the simulation never dictates them.

In AUTO the scripted crew is at the controls, in MANUAL the person at the page is.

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
