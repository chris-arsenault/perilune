# Architecture Separation Audit — Working Log

Recorded from the read-only `Architecture Separation Auditor` pass over `frontend/src/` against the designed 12-module component separation (`contracts`, `agc`, `lvdc`, `physics`, `fsw`, `crew`, `mission-control`, `radio`, `sim`, `renderer`, `audio`, `ui`).

**Target OOP Architecture (5-Phase Migration Plan):**
- **Physical Vehicle Hierarchy (`frontend/src/sim/vehicle/`):** `SpaceVehicle` (AS-506 assembly) composes `SaturnV` (S-IC/S-II/S-IVB + LVDC), `Columbia` (CSM-107: SM, CM, CMC Colossus, docking probe, `controls`, `cockpitView`), and `Eagle` (LM-5: descent stage, ascent stage, LGC Luminary, landing/rendezvous radars, `controls`, `cockpitView`). Each craft owns its own engines, tanks, computers, sensors, and manipulable cockpit controls across the full 195-hour mission; numerical coordinate frames (`KSC_ENU`, `ECI`, `TRANQUILITY_ENU`, `RECOVERY_ENU`) stay internal to the vehicle.
- **Two Halves of Mission Legs:** `MissionControl` owns what ground plans (transmitting strictly through `RadioLink` via `GroundLink`); `ApolloCrew` owns what the crew does (reading only `CockpitView` + `PadBook`, driving only `controls`).
- **Thin Top-Level Coordinator:** `UnifiedMissionSimulation` shrinks from 5,889 lines to <500 lines once `GroundLink`, `SaturnV`, `Columbia`, `Eagle`, `SpaceVehicle`, `ApolloCrew`, `ScenarioFactory`, and `SnapshotProjector` are extracted.
- **Phases:** 1. Seal H1/H2 leaks (Done) → 2. `GroundLink` + `SaturnV` + `Columbia` (Done) → 3. `Eagle` + `SpaceVehicle` (Done) → 4. Unified `ApolloCrew` + `ScenarioFactory` (Done) → 5. `SnapshotProjector` + `MissionDirector` + ESLint Guardrails + Full 96-File Gate (Done).
- **Result:** `frontend/src/sim/unifiedMissionSimulation.ts` reduced from **5,889 lines → 460 lines (-92.2%)**.

---

## 1. Verdict Summary

- **Clean leaf layers:** `contracts/`, `agc/`, `lvdc/`, `fsw/`, `crew/`, `radio/`, and `renderer/` honor their static import graphs and core responsibilities. Live-flight AGC/LVDC hardware I/O boundaries hold across all 5 legs (zero mid-flight `cpu.memory.erasable` writes in `FULL_MISSION`, and `MANUAL -> AUTO` does not run recovery/re-planning loops).
- **Main leaks (concentrated in `sim/` and `physics/`):**
  1. `sim/unifiedMissionSimulation.ts` acts as an overgrown crew brain for Cislunar, Lunar Orbit/DOI/PDI, and Return/Entry — peeking into LGC erasable memory (`readDescentPreparation`) and consulting a direct 3-body predictor (`returnPredEi`) when no Entry PAD arrived.
  2. `physics/teiTargeting.ts` hosts ground-oracle trajectory prediction and finite-burn solvers (`predictEntryInterfaceEci`, `propagateReturn3BodyEci`, `simulateFiniteSpsBurnEci`), and `physics/saturnTarget.ts` embeds a passive S-IVB attitude controller.
  3. Three simulator-played seams in `sim/` and `physics/` are undocumented in `CLAUDE.md` (or omit simulator disclosure in event logs).
  4. `frontend/eslint.config.js` leaves `App.tsx`/`main.tsx`, `new URL(...)`/dynamic `import()`, non-`mission-control` deep imports, and internal `sim/` checkpoint-vs-live-flight boundaries unguarded.

---

## 2. Module-by-Module Scorecard (Pre-Fix Baseline)

| Module | Status | Notes |
| --- | --- | --- |
| `contracts/` | Clean | Zero external imports; shared types, SI constants, geometry/terrain facts only. |
| `agc/` | Clean | Imports `contracts` only; generic Block II hardware emulator, zero mission/FSW/vehicle knowledge. |
| `lvdc/` | Clean | Imports `contracts` only; navigates strictly on ST-124M readings, launch targets, and uplinked TLI command. |
| `physics/` | Violation | Hosts ground-oracle 3-body prediction/finite-burn solvers (`teiTargeting.ts`), an offline FSW table generator (`entryReference.ts`), and an embedded S-IVB attitude-hold controller (`saturnTarget.ts`). |
| `fsw/` | Clean | Imports `contracts` and `agc` only; communicates solely via AGC memory, channels, counters, and interrupts. |
| `crew/` | Clean | Imports `contracts` only; `AutomatedCrew`, `AscentCrew`, `DockingPilot`, and `BrakingPilot` observe only clock/DSKY/PADs/sight and emit `CrewAction`s. |
| `mission-control/` | Minor Leak | `mission-control/index.ts` exports targeting/planning helpers (`planEntry`, `stateUplink`, `flightPlanPad`) rather than restricting live outputs strictly to radio. |
| `radio/` | Clean | Imports `contracts` and `physics` only; pure `|r|/c` delay + Moon occultation link. |
| `sim/` | Violation | Holds live-flight crew scheduling state machines outside `AscentCrew`, peeks into LGC erasable memory & a direct 3-body predictor for crew steps, calls `flightPlanPad()` during live flight, scatters CMC checkpoint writes outside `agcCheckpoint.ts`, and includes undocumented seams. |
| `renderer/` | Clean | Imports `contracts` only; pure WebGL2 presentation and camera framing from `ObservatorySnapshot`. |
| `audio/` | Minor Leak | `missionRadio.ts:25-27` hardcodes uncontracted internal `crew/` callout ID strings (`"cont-tli_go"`, `"ascent-ascent_insertion"`) and deep-imports `../contracts/crew`. |
| `ui/` | Minor Leak | Pure snapshot rendering + `SimCommand` dispatch; `ui/simClient.ts:37` crosses into `../sim/sim.worker.ts` via `new Worker(new URL(...))` inside `src/ui/` instead of root shell, and `ui/format.ts:62` deep-imports `../contracts/crew`. |

---

## 3. Confirmed Architectural Violations & Responsibility Leaks

### High Severity (Fixed in Phase 1)

- [x] **H1 — Ground-oracle trajectory prediction in `physics/` leaked directly into `sim/` and `AUTO` crew decisions (bypassing `mission-control/` and `radio/`)**
  - **Fix:** Deleted dead `propagateReturn3BodyEci` and `simulateFiniteSpsBurnEci` from `frontend/src/physics/teiTargeting.ts`; moved `predictEntryInterfaceEci` / `EntryInterfacePrediction` into `frontend/src/sim/entryPrediction.ts` strictly for observatory display telemetry (keeping `mission-control/` radio-only and ESLint-preventing `crew/` from importing it); removed `returnPredEi` from crew entry-prep decisions (`FlightCrew.nextEntryStepSec` / `stepEntryPrep` use `EntryPad` or pre-launch `FLIGHT_PLAN`).

- [x] **H2 — Crew timetable & live-flight crew decision state machines live inside `sim/` instead of `crew/` — and peek into LGC erasable memory**
  - **Fix:** Published shared `GYRO_TORQUE_RATE_DPS` and `P63_MIN_LEAD_SEC` in `frontend/src/contracts/agc.ts`; moved `crewTimetable.ts` from `sim/` into `frontend/src/crew/crewTimetable.ts`; extracted Cislunar, Lunar-Orbit/DOI/PDI, and Return/Entry crew decision/scheduling state machines into `frontend/src/crew/flightCrew.ts` (+ 18 isolated unit tests in `frontend/src/crew/flightCrew.test.ts`); eliminated LGC erasable-memory peeking for PDI crew prep (now observes `uplinkBusy` lamp only) and CMC erasable-memory peeking for pre-undock P40 clear (now observes DSKY `prog === "40"` only).

### Medium Severity (Logged — Deferred)

- [ ] **M1 — Live-flight calls from `sim/` into `mission-control/` solver-backed `flightPlanPad()`**
  - `frontend/src/mission-control/index.ts:6,9` exports `planEntry`, `stateUplink`, `flightPlanPad` (`missionControl.ts:154-158` calls `referenceMission()` + `writePad()`).
  - `frontend/src/sim/unifiedMissionSimulation.ts:2630,2776,2984` invoke `flightPlanPad()` during live flight instead of static `FLIGHT_PLAN` timestamps or radio-delivered PADs.
- [ ] **M2 — Embedded S-IVB attitude-hold controller inside `physics/saturnTarget.ts`**
  - `frontend/src/physics/saturnTarget.ts:93-102` (`holdTorque()`) runs a quaternion PD controller on the separated S-IVB target inside `physics/` (stepped by `physics/cislunarPhysics.ts:81`), bypassing `lvdc/`.
- [x] **M3 — CMC jump-in checkpoint erasable-memory writes scattered across live flight harnesses (Fixed in Phase 4)**
  - Consolidated all CMC pad/checkpoint erasable-memory writers (`writeLaunchPadMemory`, `writeLaunchAscentCheckpointMemory`, `writeCislunarCheckpointMemory`, `writeCmcReturnUplinkMemory`, `writeCmcReturnCheckpointExtras`) into `frontend/src/sim/agcCheckpoint.ts`; `launchComputerHarness.ts` and `cislunarComputerHarness.ts` now contain zero production `erasable[...] =` writes.

### Low Severity (Logged — Deferred)

- [ ] **L1 — Offline FSW reference-table generator placed in `physics/`:** `frontend/src/physics/entryReference.ts:1-147` (`buildEntryReference`, zero production callers, offline tooling for `fsw/entryReferenceTable.ts:2`).
- [ ] **L2 — Uncontracted string coupling between `crew/` tape IDs and `audio/` / `sim/`:** `frontend/src/audio/missionRadio.ts:25-27` (`"cont-tli_go"`, `"ascent-ascent_insertion"`) and `frontend/src/sim/ascentLeg.ts:660` (`"ascent-ascent_liftoff"`).
- [ ] **L3 — Worker shell seam lives inside `src/ui/`:** `frontend/src/ui/simClient.ts:37` (`new Worker(new URL("../sim/sim.worker.ts", import.meta.url))`) should live in root shell rather than `src/ui/`.

---

## 4. Documented vs. Undocumented Simulator-Played Seams (Logged — Deferred)

| Seam / Exception | Location | In `CLAUDE.md`? | Logged Honestly? | Status |
| --- | --- | --- | --- | --- |
| Columbia attitude hold & 0.12 m/s separation backing away during descent | `sim/unifiedMissionSimulation.ts:3029-3105,3269-3282` | Yes | Yes (`COLUMBIA HELD BY THE SIMULATOR`) | Clean |
| Columbia pointing docking probe at Eagle & holding within 60 m | `sim/ascentFlight.ts:302-322` | Yes | Yes (`ascentLeg.ts:644,754`) | Clean |
| Eagle docking jet cutoff once captured | `sim/ascentFlight.ts:190` | Yes | Yes (`ascentLeg.ts:742`) | Clean |
| Fallback SM separation at 400,000 ft if unseparated in `MANUAL` | `sim/unifiedMissionSimulation.ts:4984-4988` | Yes | Yes (`FLOWN_BY_SIMULATOR`) | Clean |
| LM Ascent Stage jettison 2 s timer | `sim/unifiedMissionSimulation.ts:5014-5036` | Yes | Incomplete (log omits simulator-timer disclosure) | Open (Deferred) |
| LM-5 Eagle undocking & landing gear deployment timer | `sim/unifiedMissionSimulation.ts:2982-2995,3021-3149` | No | No (fires automatically even in `MANUAL` without disclosure) | Open (Deferred) |
| Simulator pressing `V37E00E` on Columbia's CMC at undocking | `sim/unifiedMissionSimulation.ts:3067-3081` | No | Yes (`:3072`) | Open (Deferred) |
| S-IVB target attitude hold during TD&E | `physics/saturnTarget.ts:93-102` | No | No | Open (Deferred) |
| Worker client shell boundary | `ui/simClient.ts:37` | Sanctioned | N/A | Open (Deferred — L3) |

---

## 5. Boundary Enforcement Gaps (`eslint.config.js` & `tsconfig.pure.json`)

- [x] **E1 — Root shell (`src/App.tsx`, `src/main.tsx`) import restrictions (Fixed in Phase 5):** Enforced via `no-restricted-imports` banning `sim`, `physics`, `mission-control`, `agc`, `lvdc`, `fsw`, `crew`, and `radio`.
- [x] **E2 — `new URL(..., import.meta.url)` and dynamic `import()` guard in `ui/` (Fixed in Phase 5):** Enforced via `no-restricted-syntax` on `src/ui/**/*.{ts,tsx}` (explicitly allowing only `src/ui/simClient.ts` and tests).
- [ ] **E3 — Deep imports into allowed sibling modules outside `mission-control/` (Deferred):** Present in `audio/missionRadio.ts:2`, `ui/format.ts:62`, and `App.tsx:76,77,198`.
- [x] **E4 — Internal sub-boundaries inside `sim/` (Fixed in Phase 5):** Checkpoint/oracle imports (`ascentCheckpoint`, `cislunarCheckpoint`, `lunarOrbitCheckpoint`, `returnCheckpoint`, `planEntry`, `stateUplink`) banned outside `scenarioFactory.ts`/tests; direct `*.erasable[...]=` and destructured `erasable[...]=` writes banned outside `agcCheckpoint.ts`/tests.
- [x] **E5 — Pure-module glob in `eslint.config.js` (Fixed in Phase 5):** Updated to include `mission-control` and `radio`.
