/**
 * Continuous 5-leg Apollo 11 Mission Director (`LAUNCH` -> `CISLUNAR` -> `DESCENT` -> `ASCENT` -> `RETURN`).
 *
 * Owns mission timeline state, burn/entry/undocking/parking-orbit watchers, per-leg step dispatch,
 * high-warp 3-body orbital coast budgeting & substepping, automatic time-warp pacing, and
 * effective phase/ETA calculators. Coordinates `SpaceVehicle`, `ApolloCrew`, and `GroundLink`
 * strictly through `MissionDirectorHost` with zero duplicated state.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  CISLUNAR_LOI_STAGE,
  CSM_SPEC,
  EARTH_INERTIAL_FRAME_DESCRIPTOR,
  EARTH_RADIUS,
  EARTH_RECOVERY_FRAME_DESCRIPTOR,
  LAUNCH_TLI_STAGE,
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  MOON_INERTIAL_FRAME_DESCRIPTOR,
  POWERED_DESCENT_STAGE,
  RAD_TO_DEG,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  type AgcRomImage,
  type BurnId,
  type ControlMode,
  type CrewKeypress,
  type GuidancePhase,
  type LvdcAuthority,
  type ManeuverPad,
  type MissionLegId,
  type MissionStageDescriptor,
  type OperationMode,
  type ReentryPhase,
  type SimCommand,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  PAD_ENTRY_LEAD_SEC,
  PARKING_ORBIT_KEYS,
  type ApolloCrew,
  type ContinuousMilestoneCalloutId,
  type ReentryMilestoneCalloutId,
} from "../crew";
import {
  FLIGHT_PLAN,
  flightPlanPad,
  SEPARATION_BEFORE_ENTRY_SEC,
  type TrackedPhase,
  type TrajectoryState,
} from "../mission-control";
import {
  clamp,
  computeLunarOrbitElements,
  computeSoloCsmDryMassKg,
  getEarthAltitudeM,
  getMoonStateEci,
  LM5_DRY_PLUS_ASCENT_KG,
  lookThroughDockingSight,
  vecNorm,
  vecSub,
  type LmOrbitPhysicsEngine,
} from "../physics";
import type { AscentLeg, AscentLegStart } from "./ascentLeg";
import { FIXED_TICK_SEC, type StageComputerHandle } from "./baseSimulation";
import type { CislunarComputerHarness } from "./cislunarComputerHarness";
import type { LuminaryLgcHarness } from "./computerHarness";
import type { FlightRecorder } from "./flightRecorder";
import { BURN_NAMES, type GroundLink, type RecordEventFn } from "./groundLink";
import type { MissionLog } from "./missionLog";
import type { CislunarSubMode, CoastBurnId, ScenarioLegState } from "./scenarioFactory";
import { buildEagleOrbitalCislunarTelemetry } from "./snapshotProjector";
import { computeContinuousAutoTimeScale } from "./timeWarp";
import type { ReturnSubMode } from "./vehicle/columbia";
import type { SpaceVehicle } from "./vehicle/spaceVehicle";

// ---------------------------------------------------------------------------
// Stage Descriptors & Constants
// ---------------------------------------------------------------------------

/** Stage 4 descriptor with `MOON_INERTIAL` reference frame after Handoff 3 (orbital rendezvous & docking). */
export const LUNAR_ASCENT_ORBIT_STAGE: MissionStageDescriptor = {
  ...LUNAR_ASCENT_RENDEZVOUS_STAGE,
  frame: MOON_INERTIAL_FRAME_DESCRIPTOR,
};

/** Stage 5 descriptor during ECI lunar-orbit TEI, Transearth Coast, MCC-5 & SM Jettison. */
export const RETURN_ECI_STAGE: MissionStageDescriptor = {
  ...TEI_REENTRY_SPLASHDOWN_STAGE,
  frame: EARTH_INERTIAL_FRAME_DESCRIPTOR,
  maxTimeScale: 4096,
};

/** Stage 5 descriptor during `EARTH_RECOVERY_ENU` atmospheric entry, parachutes & splashdown. */
export const RETURN_ENTRY_STAGE: MissionStageDescriptor = {
  ...TEI_REENTRY_SPLASHDOWN_STAGE,
  frame: EARTH_RECOVERY_FRAME_DESCRIPTOR,
  maxTimeScale: 16,
};

/** Farthest from the Earth's surface that the capsule can be flown on its own (m). */
const CAPSULE_MAX_ALTITUDE_M = 10_000_000;
/** Event horizon while the platform turns in lunar orbit, which holds automatic warp at 8x (s). */
const PLATFORM_WATCH_SEC = 200;
/** How long the crew stays after cutoff, or waits for a late ignition, before moving on (s). */
const BURN_WATCH_SEC = 30;
/** The longest undocking waits for the crew to take a burn out of the CMC (s). */
const CLEAR_P40_SEC = 15;
/** Automatic warp stays low for this long after somebody at the page presses a DSKY key (s). */
const TYPING_PAUSE_SEC = 60;
/** Ignition time that never comes (s). */
const NEVER_SEC = 1e9;
/** In orbit with nothing scheduled, automatic warp goes as if the next event were this far off (s). */
const NOTHING_DUE_SEC = 7_200;
/** Largest gap between perilune and apolune in an orbit called circular (m). */
const CIRCULAR_ORBIT_SPREAD_M = 30_000;

/** High-warp 3-body Transearth Coast substep ceiling (s). */
const RETURN_HIGH_WARP_DEEP_SUBSTEP_SEC = 30.0;
/** High-warp lunar-orbit coast substep before TEI (s). */
const RETURN_HIGH_WARP_ORBIT_SUBSTEP_SEC = 2.0;
/** Tick of the ascent leg (s). */
const ASCENT_TICK_SEC = 0.05;
/** High-warp coast substeps (s). */
const HIGH_WARP_TRANSLUNAR_SUBSTEP_SEC = 10.0;
const HIGH_WARP_ORBIT_SUBSTEP_SEC = 2.0;
/** Lead time before MCC-2 at which high-warp coast returns to 40 Hz ticks (s). */
const COAST_EXIT_BEFORE_CREW_SEC = 30;
/** Slowest roll the crew takes for an established PTC (rad/s). */
const PTC_ESTABLISHED_RAD_S = (0.2 * Math.PI) / 180;
/** Eagle turning no faster than this is held (rad/s). */
const EAGLE_HELD_RAD_S = (0.5 * Math.PI) / 180;
/** Lead time before the crew or the LVDC next acts at which EPO coast returns to 40 Hz ticks (s). */
const EPO_COAST_EXIT_BEFORE_EVENT_SEC = 10;
/** How long after the planned ignition the crew gives up on an injection that has not come (s). */
const TLI_OVERDUE_SEC = 15;
/** 40 Hz ticks resume this long before P63, for the LGC to bring its state vector up to date (s). */
const COAST_EXIT_BEFORE_P63_SEC = 30.0;
/** Reported while Eagle's crew or computer is at work, to hold the time scale at 8x (s). */
const EAGLE_BUSY_EVENT_SEC = 100;

/** The burn currently keyed into the active flight computer and watched through cutoff. */
export interface KeyedBurnState {
  readonly pad: ManeuverPad;
  lit: boolean;
  cutoffSec: number | null;
}

/** Explicit host contract connecting `MissionDirector` to `UnifiedMissionSimulation`. */
export interface MissionDirectorHost {
  readonly vehicle: SpaceVehicle;
  readonly ground: GroundLink;
  readonly crew: ApolloCrew;
  readonly eventRecorder: FlightRecorder;
  readonly descentLog: MissionLog;
  getOperationMode(): OperationMode;
  getAutoTimeScale(): boolean;
  getLastKeypress(): CrewKeypress | null;
  getTimeScale(): number;
  setTimeScale(value: number): void;
  getTickResidualSec(): number;
  setTickResidualSec(value: number): void;
  advanceFixedAgcTick(dtSec: number): number;
  executeCommand(cmd: SimCommand, by: CrewKeypress["by"]): void;
  defaultControlMode(mode: OperationMode): ControlMode;
  setControlMode(mode: ControlMode): void;
  refreshAutoTimeScale(): void;
  recordEvent: RecordEventFn;
  workGroundLoop(
    phase: TrackedPhase | null,
    state: TrajectoryState,
    burnMassKg: number,
    receiverEciM?: Vec3
  ): void;
  beginLmUndocking(): void;
  performHandoff2CislunarToDescent(orbiting: LmOrbitPhysicsEngine): void;
}

/**
 * Coordinates the 5-leg Apollo 11 mission timeline, burn/entry/undocking watchers,
 * high-warp coast budgeting, and automatic time-warp pacing.
 */
export class MissionDirector {
  // Active leg & Leg 2 (Cislunar) mission-phase state
  public activeLeg: MissionLegId = "LAUNCH";
  public cislunarMode: CislunarSubMode = "EPO_COAST";
  /** Burns still ahead that the crew keys into the CMC on this coast. */
  public coastBurns: CoastBurnId[] = [];
  /** The burn the crew has keyed in and is seeing through. */
  public keyedBurn: KeyedBurnState | null = null;
  public mcc2DeltaVMps: number | null = null;
  public epoCoastElapsedSec = 0;
  public doiWindowSec: number | null = null;
  public injectionFlown = false;
  public injectionMissed = false;
  /** The LVDC was counting down to an ignition of its own. */
  public lvdcCountedDown = false;

  // Leg 5 (TEI, Transearth Coast, Atmospheric Entry & Pacific Splashdown) mission-phase state
  public returnMode: ReturnSubMode = "LM_JETTISON";
  public returnMccCompleted = false;
  public returnMccDeltaVMps: number | null = null;

  private readonly host: MissionDirectorHost;

  constructor(host: MissionDirectorHost) {
    this.host = host;
  }

  // -------------------------------------------------------------------------
  // Lifecycle & Derived Accessors
  // -------------------------------------------------------------------------

  public resetForPreset(): void {
    this.injectionFlown = false;
    this.injectionMissed = false;
    this.lvdcCountedDown = false;
    this.coastBurns = [];
    this.keyedBurn = null;
    this.mcc2DeltaVMps = null;
    this.epoCoastElapsedSec = 0;
    this.doiWindowSec = null;
    this.resetReturnStateFields();
  }

  public resetReturnStateFields(): void {
    this.returnMode = "LM_JETTISON";
    this.returnMccCompleted = false;
    this.returnMccDeltaVMps = null;
    this.host.crew.clearReturnCallout();
    this.host.crew.flight.resetEntryPrep();
    this.host.vehicle.columbia.resetReturnState();
  }

  public applyScenarioState(patch: Partial<ScenarioLegState>): void {
    if (patch.activeLeg !== undefined) this.activeLeg = patch.activeLeg;
    if (patch.cislunarMode !== undefined) this.cislunarMode = patch.cislunarMode;
    if (patch.coastBurns !== undefined) this.coastBurns = patch.coastBurns;
    if (patch.injectionFlown !== undefined) this.injectionFlown = patch.injectionFlown;
    if (patch.returnMode !== undefined) this.returnMode = patch.returnMode;
    if (patch.returnMccCompleted !== undefined) {
      this.returnMccCompleted = patch.returnMccCompleted;
    }
  }

  /** Active mission stage descriptor dynamically reflecting the current leg and coordinate frame. */
  public get stage(): MissionStageDescriptor {
    if (this.activeLeg === "LAUNCH") return LAUNCH_TLI_STAGE;
    if (this.activeLeg === "CISLUNAR") return CISLUNAR_LOI_STAGE;
    if (this.activeLeg === "DESCENT") return POWERED_DESCENT_STAGE;
    if (this.activeLeg === "RETURN") {
      return this.returnMode === "ATMOSPHERIC_ENTRY" ? RETURN_ENTRY_STAGE : RETURN_ECI_STAGE;
    }
    return this.host.vehicle.eagle.isAscentInMciOrbit
      ? LUNAR_ASCENT_ORBIT_STAGE
      : LUNAR_ASCENT_RENDEZVOUS_STAGE;
  }

  /** Active Block II AGC ROM dynamically reflecting the active onboard computer. */
  public get rom(): AgcRomImage {
    if (this.activeLeg === "LAUNCH") return this.host.vehicle.columbia.launchCmc.rom;
    if (this.activeLeg === "CISLUNAR") return this.orbitComputer.rom;
    if (this.activeLeg === "RETURN") return this.host.vehicle.columbia.cmc.rom;
    return this.host.vehicle.eagle.lgc.rom;
  }

  /** The ascent leg divides its own ticks to follow the computer's outputs. */
  public get tickSec(): number {
    return this.activeLeg === "ASCENT" ? ASCENT_TICK_SEC : FIXED_TICK_SEC;
  }

  /** The computer flying this leg: Columbia's, then Eagle's own from undocking. */
  public get orbitComputer(): CislunarComputerHarness | LuminaryLgcHarness {
    return this.host.vehicle.eagle.orbitPhysics
      ? this.host.vehicle.eagle.lgc
      : this.host.vehicle.columbia.cmc;
  }

  public getActiveComputer(): StageComputerHandle {
    if (this.activeLeg === "LAUNCH") return this.host.vehicle.columbia.launchCmc;
    if (this.activeLeg === "CISLUNAR") return this.orbitComputer;
    if (this.activeLeg === "RETURN") return this.host.vehicle.columbia.cmc;
    if (this.activeLeg === "ASCENT" && this.host.vehicle.eagle.ascentLeg) {
      return this.host.vehicle.eagle.ascentLeg.cockpit;
    }
    return this.host.vehicle.eagle.lgc;
  }

  public getActiveVehicle(): VehicleState6Dof {
    const { vehicle } = this.host;
    if (this.activeLeg === "LAUNCH") return vehicle.saturnV.stepResult.state;
    if (this.activeLeg === "CISLUNAR") {
      if (vehicle.eagle.orbitPhysics) {
        return vehicle.eagle.buildOrbitalVehicleState(
          vehicle.columbia.cislunarStep.state,
          vehicle.propTree
        );
      }
      return vehicle.columbia.cislunarStep.state;
    }
    if (this.activeLeg === "ASCENT") {
      return vehicle.eagle.ascentLeg!.readVehicle();
    }
    if (this.activeLeg === "RETURN") {
      return this.returnMode === "ATMOSPHERIC_ENTRY" && vehicle.columbia.reentryStep
        ? vehicle.columbia.reentryStep.state
        : vehicle.columbia.buildReturnEciVehicleState(vehicle.propTree);
    }
    return vehicle.eagle.descentVehicle;
  }

  public getMinTrajectorySpacingM(pos: Vec3): number {
    if (this.activeLeg === "LAUNCH") {
      const alt = getEarthAltitudeM(pos);
      return alt < 2_000 ? 50 : alt < 50_000 ? 1_000 : 12_000;
    }
    if (
      this.activeLeg === "CISLUNAR" ||
      (this.activeLeg === "RETURN" && this.returnMode !== "ATMOSPHERIC_ENTRY")
    ) {
      const rE = vecNorm(pos);
      if (rE < 15_000_000) return 50_000;
      if (rE > 320_000_000) return 100_000;
      return 2_000_000;
    }
    if (this.activeLeg === "RETURN" && this.returnMode === "ATMOSPHERIC_ENTRY") {
      const alt = pos[2];
      return alt < 10_000 ? 250 : 12_000;
    }
    if (this.activeLeg === "ASCENT" && this.host.vehicle.eagle.isAscentInMciOrbit) {
      return 10_000;
    }
    return 100;
  }

  /** Where a burn can be keyed in now. Not for the entry, which no coasting ship comes with. */
  private get burnDeck() {
    const eagle = this.host.vehicle.eagle.orbitPhysics;
    return eagle
      ? {
          computer: this.host.vehicle.eagle.lgc,
          nowSec: eagle.state.missionTimeSec,
          engineLit: eagle.state.dps.thrustN > 0,
        }
      : {
          computer: this.host.vehicle.columbia.cmc,
          nowSec: this.host.vehicle.columbia.cislunarStep.state.missionTimeSec,
          engineLit: this.host.vehicle.columbia.cislunarStep.cislunar.engineIgnited,
        };
  }

  private get tliPlan(): ManeuverPad | null {
    return this.host.ground.crewPads.pad("TLI");
  }
  private get doiPlan(): ManeuverPad | null {
    return this.host.ground.crewPads.pad("DOI");
  }
  private get returnTeiPlan(): ManeuverPad | null {
    return this.host.ground.crewPads.pad("TEI");
  }
  private get operationMode(): OperationMode {
    return this.host.getOperationMode();
  }
  private get autoTimeScale(): boolean {
    return this.host.getAutoTimeScale();
  }
  private get lastKeypress(): CrewKeypress | null {
    return this.host.getLastKeypress();
  }
  private get timeScale(): number {
    return this.host.getTimeScale();
  }
  private set timeScale(value: number) {
    this.host.setTimeScale(value);
  }
  private get tickResidualSec(): number {
    return this.host.getTickResidualSec();
  }
  private set tickResidualSec(value: number) {
    this.host.setTickResidualSec(value);
  }

  // -------------------------------------------------------------------------
  // Dual-Mode Stepping Loop (High-Warp Coast + 40 Hz Closed-Loop Ticks)
  // -------------------------------------------------------------------------

  public stepDuration(dtSec: number): number {
    let remaining = dtSec;
    let totalMcts = 0;

    while (remaining > 1e-12) {
      if (this.activeLeg === "CISLUNAR") {
        const coastCap = this.computeHighWarpCoastBudget(remaining);
        if (coastCap !== null) {
          const { budgetSec, maxSubstepSec } = coastCap;
          const legBefore = this.activeLeg;
          const modeBefore = this.cislunarMode;
          if (budgetSec >= maxSubstepSec - 1e-9) {
            totalMcts += this.stepCislunarHighWarpSubstep(maxSubstepSec);
            remaining -= maxSubstepSec;
            this.host.refreshAutoTimeScale();
            if (
              this.activeLeg !== legBefore ||
              (this.cislunarMode !== modeBefore && this.autoTimeScale && this.timeScale <= 16)
            ) {
              break;
            }
            continue;
          }
          if (budgetSec > 1e-6) {
            totalMcts += this.stepCislunarHighWarpSubstep(budgetSec);
            remaining -= budgetSec;
            this.host.refreshAutoTimeScale();
            if (this.activeLeg !== legBefore || (this.autoTimeScale && this.timeScale <= 16)) {
              break;
            }
            continue;
          }
          this.host.refreshAutoTimeScale();
          if (this.autoTimeScale && this.timeScale <= 16) {
            break;
          }
        }
      }

      if (this.activeLeg === "ASCENT" && this.timeScale > 16) {
        const hSec = Math.min(remaining, HIGH_WARP_ORBIT_SUBSTEP_SEC);
        if (this.host.vehicle.eagle.ascentLeg!.canCoast(this.operationMode)) {
          this.stepAscentCoast(hSec);
          remaining -= hSec;
          this.host.refreshAutoTimeScale();
          continue;
        }
      }

      if (this.activeLeg === "RETURN") {
        const returnCoastCap = this.computeReturnHighWarpCoastBudget(remaining);
        if (returnCoastCap !== null) {
          const { budgetSec, maxSubstepSec } = returnCoastCap;
          const modeBefore = this.returnMode;
          if (budgetSec >= maxSubstepSec - 1e-9) {
            totalMcts += this.stepReturnHighWarpSubstep(maxSubstepSec);
            remaining -= maxSubstepSec;
            this.host.refreshAutoTimeScale();
            if (this.returnMode !== modeBefore && this.autoTimeScale && this.timeScale <= 16) {
              break;
            }
            continue;
          }
          if (budgetSec > 1e-6) {
            totalMcts += this.stepReturnHighWarpSubstep(budgetSec);
            remaining -= budgetSec;
            this.host.refreshAutoTimeScale();
            if (this.autoTimeScale && this.timeScale <= 16) {
              break;
            }
            continue;
          }
          this.host.refreshAutoTimeScale();
          if (this.autoTimeScale && this.timeScale <= 16) {
            break;
          }
        }
      }

      // Exact 40 Hz (`FIXED_TICK_SEC = 0.025 s`) closed-loop stepping
      this.tickResidualSec += remaining;
      remaining = 0;
      while (this.tickResidualSec >= this.tickSec - 1e-12) {
        const tickSec = this.tickSec;
        this.tickResidualSec = Math.max(0, this.tickResidualSec - tickSec);
        const legBefore = this.activeLeg;
        const returnModeBefore = this.returnMode;
        totalMcts += this.stepClosedLoopTick(tickSec);

        // If a frame handoff just occurred or we entered a high-warp coast window mid-call,
        // hand control back cleanly so time warp & stage state adjust immediately.
        const crossedEntryInterface =
          this.activeLeg === "RETURN" &&
          returnModeBefore !== "ATMOSPHERIC_ENTRY" &&
          this.returnMode === "ATMOSPHERIC_ENTRY";
        if (this.activeLeg !== legBefore || crossedEntryInterface) {
          this.host.refreshAutoTimeScale();
          if (crossedEntryInterface || (this.autoTimeScale && this.timeScale <= 16)) {
            this.tickResidualSec = 0;
            remaining = 0;
          } else {
            remaining = this.tickResidualSec;
            this.tickResidualSec = 0;
          }
          break;
        }

        if (this.activeLeg === "CISLUNAR" && this.tickResidualSec >= HIGH_WARP_ORBIT_SUBSTEP_SEC) {
          this.host.refreshAutoTimeScale();
          if (
            this.timeScale > 16 &&
            this.computeHighWarpCoastBudget(this.tickResidualSec) !== null
          ) {
            remaining = this.tickResidualSec;
            this.tickResidualSec = 0;
            break;
          }
        }

        if (
          this.activeLeg === "RETURN" &&
          this.tickResidualSec >= RETURN_HIGH_WARP_ORBIT_SUBSTEP_SEC
        ) {
          this.host.refreshAutoTimeScale();
          if (
            this.timeScale > 16 &&
            this.computeReturnHighWarpCoastBudget(this.tickResidualSec) !== null
          ) {
            remaining = this.tickResidualSec;
            this.tickResidualSec = 0;
            break;
          }
        }
      }
    }

    return totalMcts;
  }

  public stepClosedLoopTick(dtSec: number): number {
    if (this.activeLeg === "LAUNCH") {
      return this.stepLaunchTick(dtSec);
    }
    if (this.activeLeg === "CISLUNAR") {
      return this.stepCislunarTick(dtSec);
    }
    if (this.activeLeg === "ASCENT") {
      return this.stepAscentTick(dtSec);
    }
    if (this.activeLeg === "RETURN") {
      return this.stepReturnTick(dtSec);
    }
    return this.stepDescentTick(dtSec);
  }

  public observe(): void {
    const { vehicle, recordEvent } = this.host;
    if (this.activeLeg === "LAUNCH") {
      vehicle.saturnV.observeLaunchEvents(vehicle.columbia.launchCmc, recordEvent);
    } else if (this.activeLeg === "CISLUNAR") {
      this.observeCislunar();
    } else if (this.activeLeg === "ASCENT") {
      vehicle.eagle.lgc.syncDisplayAlarms();
    } else if (this.activeLeg === "RETURN") {
      vehicle.columbia.cmc.syncDisplayAlarms();
    } else {
      this.observeDescent();
    }
  }

  // -------------------------------------------------------------------------
  // Operation Mode Changes & Auto Time-Warp Pacing
  // -------------------------------------------------------------------------

  public onOperationModeChanged(mode: OperationMode): void {
    const { vehicle, crew, recordEvent } = this.host;
    const t = this.getActiveVehicle().missionTimeSec;
    if (this.activeLeg === "LAUNCH") {
      if (mode === "AUTO") {
        crew.resumeAuto("LAUNCH", t);
        this.checkAutoResumeAlignment();
        recordEvent(
          "PHASE",
          "info",
          "LVDC PRIMARY AUTHORITY",
          "LV Guidance switch set to IBM Saturn V LVDC primary ascent steering."
        );
      } else {
        recordEvent(
          "PHASE",
          "warn",
          "CMC BACKUP AUTHORITY",
          "LV Guidance switch set to Block II AGC (CMC) manual backup steering."
        );
      }
      return;
    }

    if (this.activeLeg === "CISLUNAR") {
      if (mode === "AUTO") {
        crew.resumeAuto("CISLUNAR", t);
        this.checkAutoResumeAlignment();
        this.startDocking();
      } else {
        crew.dockingPilot.standDown();
      }
      if (
        !vehicle.eagle.orbitPhysics &&
        vehicle.columbia.cislunarStep.cislunar.stackConfig === "SIVB_STACK"
      ) {
        if (mode === "AUTO") {
          recordEvent(
            "PHASE",
            "info",
            "LVDC PRIMARY AUTHORITY",
            "S-IVB TLI steering authority returned to IBM Saturn V LVDC."
          );
        } else if (this.getCislunarLvdcAuthority() === "CMC_BACKUP") {
          recordEvent(
            "PHASE",
            "warn",
            "CMC BACKUP AUTHORITY",
            "S-IVB TLI steering authority switched to Block II AGC (CMC) manual backup."
          );
        }
      }
      return;
    }

    if (this.activeLeg === "ASCENT") {
      if (mode === "AUTO") {
        vehicle.eagle.ascentLeg!.resumeCrew();
      }
      return;
    }

    if (this.activeLeg === "RETURN") {
      if (mode === "AUTO") {
        crew.resumeAuto("RETURN", t);
        this.checkAutoResumeAlignment();
      }
      return;
    }

    if (mode === "AUTO") {
      crew.resumeAuto("DESCENT", Math.max(0, t - vehicle.eagle.pdiStartTimeSec));
      this.checkAutoResumeAlignment();
    }
  }

  /** Expected computer program(s) for the current AUTO leg/phase, or `null` when unconstrained. */
  public expectedAutoPrograms(): readonly number[] | null {
    const { vehicle, crew } = this.host;
    if (this.activeLeg === "LAUNCH") return [11];
    if (this.activeLeg === "DESCENT") return [63, 64, 65, 66, 68];
    if (this.activeLeg === "CISLUNAR") {
      if (vehicle.eagle.orbitPhysics) {
        if (this.cislunarMode === "LM_UNDOCKING") return [0];
        if (this.cislunarMode === "DOI_BURN") return [30, 40];
        if (this.cislunarMode === "DOI_COAST_TO_PDI") return [0, 30, 63];
        return null;
      }
      if (this.cislunarMode === "EPO_COAST") return [0, 11, 15];
      if (this.cislunarMode === "LOI1_AGC" || this.cislunarMode === "LOI2_AGC") return [30, 40];
      if (this.cislunarMode === "AGC_TLI_TDE_COAST") {
        return this.keyedBurn ? [30, 40] : [0, 15, 20, 40];
      }
      return [0, 40];
    }
    if (this.activeLeg === "RETURN") {
      if (this.returnMode === "TEI_BURN" || this.returnMode === "MCC_RETURN_BURN") return [30, 40];
      if (crew.flight.entryStep === "P62") return [61];
      if (this.returnMode === "SM_JETTISON") return [62, 63];
      if (this.returnMode === "ATMOSPHERIC_ENTRY") return [63, 64, 65, 67];
      return [0, 40];
    }
    return null;
  }

  /** Warn if resuming AUTO from MANUAL finds the computer or ship out of alignment. */
  private checkAutoResumeAlignment(): void {
    const { vehicle, crew, recordEvent } = this.host;
    const activeProg =
      this.activeLeg === "LAUNCH"
        ? vehicle.columbia.launchCmc.readProgramState().progId
        : this.activeLeg === "DESCENT"
          ? vehicle.eagle.lgc.readProgramState().progId
          : this.activeLeg === "RETURN"
            ? vehicle.columbia.cmc.readProgramState().progId
            : this.orbitComputer.readProgramState().progId;
    const rateDps =
      Math.max(...this.getActiveVehicle().angularVelocityBodyRadPerSec.map(Math.abs)) * RAD_TO_DEG;
    const check = crew.checkAutoResumeAlignment(this.expectedAutoPrograms(), activeProg, rateDps);
    if (!check) return;
    recordEvent("ALARM", "warn", "AUTO RESUMED OUT OF ALIGNMENT", check.detail);
  }

  public paceForLeg(): void {
    const { vehicle } = this.host;
    if (this.activeLeg === "LAUNCH") {
      const { phase, alarmCode } = vehicle.columbia.launchCmc.readProgramState();
      this.timeScale = computeContinuousAutoTimeScale({
        activeLeg: "LAUNCH",
        vehicle: vehicle.saturnV.stepResult.state,
        launch: vehicle.saturnV.stepResult.launch,
        phase,
        alarmCode,
      });
      return;
    }

    if (this.activeLeg === "CISLUNAR") {
      const { alarmCode } = this.orbitComputer.readProgramState();
      const phase = this.getEffectiveCislunarPhase();
      const eagleInOrbit = vehicle.eagle.orbitPhysics !== null;
      const cislunarStep = vehicle.columbia.cislunarStep;
      const cislunar = eagleInOrbit
        ? buildEagleOrbitalCislunarTelemetry(vehicle, this.cislunarMode, this.timeScale)
        : cislunarStep.cislunar;
      const activeVehicle = eagleInOrbit
        ? vehicle.eagle.buildOrbitalVehicleState(cislunarStep.state, vehicle.propTree)
        : cislunarStep.state;

      this.timeScale = computeContinuousAutoTimeScale({
        activeLeg: "CISLUNAR",
        vehicle: activeVehicle,
        cislunar,
        phase,
        alarmCode,
        epoCoastElapsedSec: this.epoCoastElapsedSec,
        timeToNextEventSec: this.estimateTimeToNextCislunarEventSec(),
        doiBurnActive: this.keyedBurn?.lit ?? false,
      });
      if (this.isFlownByHand()) this.timeScale = Math.min(this.timeScale, 1);
      else if (this.burnDeck.engineLit && !this.keyedBurn?.lit) {
        this.timeScale = Math.min(this.timeScale, 1);
      } else if (
        this.lastKeypress?.by === "USER" &&
        this.burnDeck.nowSec - this.lastKeypress.missionTimeSec < TYPING_PAUSE_SEC
      ) {
        this.timeScale = Math.min(this.timeScale, 8);
      }
      if (!eagleInOrbit && this.cislunarMode !== "EPO_COAST") this.waitForCmc();
      return;
    }

    if (this.activeLeg === "ASCENT") {
      this.timeScale = Math.min(
        vehicle.eagle.ascentLeg!.autoTimeScale(this.operationMode),
        this.stage.maxTimeScale
      );
      return;
    }

    if (this.activeLeg === "RETURN") {
      const columbia = vehicle.columbia;
      const { alarmCode } = columbia.cmc.readProgramState();
      const phase = this.getEffectiveReturnPhase();
      const reentry =
        this.returnMode === "ATMOSPHERIC_ENTRY" && columbia.reentryStep
          ? columbia.reentryStep.reentry
          : columbia.buildReturnEciReentryTelemetry(
              this.returnMode,
              vehicle.propTree,
              this.returnTeiPlan,
              this.estimateReturnNextEventEtaSec()
            );
      const activeVehicle = this.getActiveVehicle();
      this.timeScale = computeContinuousAutoTimeScale({
        activeLeg: "RETURN",
        vehicle: activeVehicle,
        reentry,
        phase,
        alarmCode,
        returnCoastElapsedSec: columbia.returnCoastElapsedSec,
        timeToNextEventSec: this.estimateReturnNextEventEtaSec(),
      });
      if (
        this.isFlownByHand() ||
        (!columbia.reentryStep && columbia.spsIgnited && !this.keyedBurn?.lit)
      ) {
        this.timeScale = Math.min(this.timeScale, 1);
      }
      if (this.returnMode === "LM_JETTISON" || this.returnMode === "TRANSEARTH_COAST") {
        this.waitForCmc();
      }
      return;
    }

    const { phase, alarmCode } = vehicle.eagle.lgc.readProgramState();
    this.timeScale = computeContinuousAutoTimeScale({
      activeLeg: "DESCENT",
      vehicle: vehicle.eagle.descentVehicle,
      phase,
      alarmCode,
      radarOverloadActive: vehicle.eagle.rendezvousRadar.isActive(),
      descentElapsedSec: Math.max(
        0,
        vehicle.eagle.descentVehicle.missionTimeSec - vehicle.eagle.pdiStartTimeSec
      ),
    });
  }

  // -------------------------------------------------------------------------
  // Ground Loop Helpers (delegating to host.workGroundLoop for test hooks)
  // -------------------------------------------------------------------------

  private cislunarGroundLoop(): void {
    const { vehicle } = this.host;
    const { totalMassKg } = vehicle.columbia.cislunarStep.state.mass;
    const state = vehicle.columbia.trackSpacecraft();
    if (this.cislunarMode === "LOI2_COAST") {
      this.host.workGroundLoop("LUNAR_CAPTURE_ORBIT", state, totalMassKg);
    } else if (this.cislunarMode === "CIRCULAR_ORBIT") {
      const { lmDpsFuelKg, lmDpsOxKg, lmRcsPropKg } = vehicle.propTree;
      const lmMassKg = LM5_DRY_PLUS_ASCENT_KG + lmDpsFuelKg + lmDpsOxKg + lmRcsPropKg;
      this.host.workGroundLoop("LUNAR_PARKING_ORBIT", state, lmMassKg);
    } else {
      const coasting =
        this.cislunarMode === "AGC_TLI_TDE_COAST" &&
        this.getEffectiveCislunarPhase() === "TRANSLUNAR_COAST";
      this.host.workGroundLoop(coasting ? "TRANSLUNAR_COAST" : null, state, totalMassKg);
    }
  }

  /** Eagle on the descent orbit: ground support, then the crew's part in starting P63. */
  private eagleGroundLoop(lm: LmOrbitPhysicsEngine): void {
    const { ground, crew, vehicle } = this.host;
    const { missionTimeSec: tSec, positionEciM, velocityEciMps, mass } = lm.state;
    this.host.workGroundLoop(
      "DESCENT_ORBIT",
      { tSec, posEciM: positionEciM, velEciMps: velocityEciMps },
      mass.totalMassKg
    );
    ground.stepEagleUplinkStatus(tSec, vehicle.eagle.lgc.readDescentPreparation());
    crew.flight.stepDescentPrep({
      missionTimeSec: tSec,
      pad: ground.crewPads.descent,
      uplinkBusy: ground.eagleUplink.busy,
      keyboard: crew.cislunar,
    });
  }

  private returnGroundLoop(): void {
    const { vehicle } = this.host;
    if (!vehicle.columbia.returnCsm) return;
    const coasting = this.returnMode === "TRANSEARTH_COAST";
    this.host.workGroundLoop(
      coasting ? "TRANSEARTH_COAST" : null,
      vehicle.columbia.trackReturnCsm(),
      computeSoloCsmDryMassKg(vehicle.propTree.smRcsPropKg) + vehicle.propTree.spsPropKg
    );
  }

  // -------------------------------------------------------------------------
  // LEG 1: Saturn V Launch -> Exact Zero-Reset Handoff 1
  // -------------------------------------------------------------------------

  private stepLaunchTick(dtSec: number): number {
    const { vehicle, crew, eventRecorder, recordEvent } = this.host;
    return vehicle.saturnV.stepLaunchTick({
      dtSec,
      operationMode: this.operationMode,
      launchCmc: vehicle.columbia.launchCmc,
      propTree: vehicle.propTree,
      advanceAgcTick: (dt) => this.host.advanceFixedAgcTick(dt),
      stepLaunchCrew: (missionTimeSec, progLampLit) => {
        for (const action of crew.stepLaunch({ missionTimeSec, progLampLit })) {
          this.host.executeCommand(action, "CREW");
        }
      },
      recordEvent,
      recordPosition: (posEnuM) => eventRecorder.recordPosition(posEnuM),
      onParkingOrbitTick: (orbit, totalMassKg) => {
        this.host.workGroundLoop(
          "PARKING_ORBIT",
          {
            tSec: orbit.missionTimeSec,
            posEciM: orbit.positionEciM,
            velEciMps: orbit.velocityEciMps,
          },
          totalMassKg
        );
      },
      onHandoff1Ready: () => this.performHandoff1LaunchToCislunar(),
    });
  }

  private performHandoff1LaunchToCislunar(): void {
    const { vehicle, crew, eventRecorder, recordEvent } = this.host;
    vehicle.handoffLaunchToCislunar({
      onSwitchToCislunar: (cislunarStep) => {
        const { missionTimeSec } = cislunarStep.state;
        crew.resetForCislunar(missionTimeSec);
        crew.cislunar.scheduleProcedure({
          id: "epo-p00",
          missionTimeSec: missionTimeSec + 2,
          keys: PARKING_ORBIT_KEYS,
        });
        this.activeLeg = "CISLUNAR";
        this.cislunarMode = "EPO_COAST";
        // The stick that could steer the Saturn in ascent now belongs to a ship in orbit
        if (this.operationMode === "MANUAL") {
          this.host.setControlMode(CISLUNAR_LOI_STAGE.defaultControlMode.MANUAL);
        }
        this.epoCoastElapsedSec = 0;
        this.coastBurns = ["MCC2", "LOI1"];
      },
      resetHistoryOnly: (posEciM) => eventRecorder.resetHistoryOnly(posEciM),
      triggerCallout: (id) => this.triggerContinuousCallout(id),
      recordEvent,
    });
  }

  // -------------------------------------------------------------------------
  // LEG 2: Cislunar (EPO Coast -> TLI -> TD&E -> Coast/MCC-2 -> LOI-1/2 -> Undock -> DOI -> PDI)
  // -------------------------------------------------------------------------

  private computeHighWarpCoastBudget(remaining: number): {
    readonly budgetSec: number;
    readonly maxSubstepSec: number;
  } | null {
    const { vehicle, ground } = this.host;
    const columbia = vehicle.columbia;
    const eagle = vehicle.eagle;

    // Long steps do not carry the CMC's attitude loop, active burns, or scheduled burn slews
    if (this.timeScale <= 16 || this.isFlownByHand() || this.burnDeck.engineLit) return null;
    if (this.keyedBurn) return null;
    const pending = this.burnDeck.computer.readPendingBurn();
    if (
      pending?.armed &&
      pending.tIgnSec !== null &&
      pending.tIgnSec + BURN_WATCH_SEC > this.burnDeck.nowSec
    ) {
      const waitSec = pending.tIgnSec - PAD_ENTRY_LEAD_SEC - this.burnDeck.nowSec;
      if (waitSec <= 1e-6) return null;
      remaining = Math.min(remaining, waitSec);
    }
    const flownByCmc = !eagle.orbitPhysics && this.cislunarMode !== "EPO_COAST";
    if (flownByCmc && columbia.isSettling()) return null;

    if (this.cislunarMode === "EPO_COAST") {
      if (this.isCrewBusy() || columbia.cmc.readProgramState().progId === 15) return null;
      // Only the LVDC's attitude loop is carried through long steps, not the CMC's
      if (this.getCislunarLvdcAuthority() !== "LVDC_PRIMARY") return null;
      const nextSec = this.nextParkingOrbitEventSec();
      const dist =
        nextSec === null
          ? remaining
          : nextSec - EPO_COAST_EXIT_BEFORE_EVENT_SEC - columbia.cislunarStep.state.missionTimeSec;
      if (dist <= 1e-6) return null;
      return {
        budgetSec: Math.min(remaining, dist),
        maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC,
      };
    }

    if (this.cislunarMode === "AGC_TLI_TDE_COAST") {
      const phase = this.getEffectiveCislunarPhase();
      if (phase !== "TRANSLUNAR_COAST" || this.isCrewBusy() || this.isTurningPlatform()) {
        return null;
      }

      const tNow = columbia.cislunarStep.state.missionTimeSec;
      const crewStartSec = this.nextCrewStartSec();
      const dist =
        crewStartSec === null ? remaining : crewStartSec - COAST_EXIT_BEFORE_CREW_SEC - tNow;
      if (dist <= 1e-6) return null;
      return {
        budgetSec: Math.min(remaining, dist),
        maxSubstepSec: HIGH_WARP_TRANSLUNAR_SUBSTEP_SEC,
      };
    }

    if (this.cislunarMode === "CIRCULAR_ORBIT" && !this.doiPlan) {
      // Coasting until the next PAD comes up.
      return { budgetSec: remaining, maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC };
    }

    if (this.cislunarMode === "LOI2_COAST") {
      if (this.isTurningPlatform()) return null;
      const tToCrew = this.estimateTimeToCrewStartSec();
      if (tToCrew !== null && tToCrew <= COAST_EXIT_BEFORE_CREW_SEC) return null;
      return {
        budgetSec: Math.min(remaining, (tToCrew ?? Infinity) - COAST_EXIT_BEFORE_CREW_SEC),
        maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC,
      };
    }

    if (this.cislunarMode === "CIRCULAR_ORBIT") {
      const tToUndock = this.estimateTimeToUndockingSec();
      if (tToUndock !== null && tToUndock > 45) {
        return {
          budgetSec: Math.min(remaining, tToUndock - 30),
          maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC,
        };
      }
      return null;
    }

    // The LGC has to run without gaps from P63 selection to ignition.
    if (eagle.orbitPhysics && eagle.lgc.readDescentPreparation().inP63) {
      return null;
    }

    if (this.cislunarMode === "LM_ORBIT") {
      return { budgetSec: remaining, maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC };
    }

    if (this.cislunarMode === "DOI_COAST_TO_PDI") {
      if (this.isEagleBusy()) return null;
      const pad = ground.crewPads.descent;
      const dist = pad
        ? pad.selectP63Sec - COAST_EXIT_BEFORE_P63_SEC - eagle.orbitalTimeSec
        : remaining;
      if (dist <= 1e-6) return null;
      return {
        budgetSec: Math.min(remaining, dist),
        maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC,
      };
    }

    return null;
  }

  private stepCislunarHighWarpSubstep(hSec: number): number {
    const { vehicle, eventRecorder, recordEvent } = this.host;
    if (vehicle.eagle.orbitPhysics) {
      return vehicle.eagle.stepHighWarpOrbitCoast({
        hSec,
        cislunarStepState: vehicle.columbia.cislunarStep.state,
        propTree: vehicle.propTree,
        coastColumbia: (dt) => this.coastColumbia(dt),
        recordEvent,
        recordPosition: (posEciM) => eventRecorder.recordPosition(posEciM),
        onOrbitWatch: (dt) => this.watchEagleOrbit(dt),
      });
    }

    const isEpo = this.cislunarMode === "EPO_COAST";
    const isLunarOrb = this.cislunarMode === "LOI2_COAST" || this.cislunarMode === "CIRCULAR_ORBIT";
    // In parking orbit the LVDC goes on holding the attitude, with the same loop as at 40 Hz
    const holding = isEpo
      ? vehicle.saturnV.stepOrbitGuidance(
          hSec,
          vehicle.columbia.cislunarStep,
          vehicle.columbia.cmc.switches.input.engineStop,
          this.getCislunarLvdcAuthority()
        ).command
      : null;

    return vehicle.columbia.stepCislunarHighWarpSubstep({
      hSec,
      isEpo,
      isLunarOrb,
      holdTorqueBodyNm: holding?.rcsTorqueCmdBodyNm,
      onAfterPhysics: (result) => {
        if (isEpo) {
          this.epoCoastElapsedSec += hSec;
          vehicle.saturnV.senseOrbit(hSec, result.state);
          this.watchForMissedInjection();
        }
        this.cislunarGroundLoop();
        if (this.cislunarMode === "LOI2_COAST") {
          this.workNextCoastBurn();
        } else if (this.cislunarMode === "CIRCULAR_ORBIT") {
          this.checkCircularOrbitUndockingWindow();
        }
      },
      onObserve: () => this.observeCislunar(),
      recordPosition: (posEciM) => eventRecorder.recordPosition(posEciM),
    });
  }

  private stepCislunarTick(dtSec: number): number {
    const { vehicle, crew, eventRecorder } = this.host;
    // 1. Scripted Apollo 11 crew operates CMC/LGC DSKY in AUTO
    if (this.operationMode === "AUTO") {
      const tCrew = vehicle.eagle.orbitPhysics
        ? vehicle.eagle.orbitalTimeSec
        : vehicle.columbia.cislunarStep.state.missionTimeSec;
      const seen = {
        missionTimeSec: tCrew,
        progLampLit: this.orbitComputer.isProgLampLit(),
      };
      for (const action of crew.stepCislunar(seen)) {
        this.host.executeCommand(action, "CREW");
      }
      this.flyDocking();
    }

    // 2. Dispatch active Cislunar sub-mode
    if (vehicle.eagle.orbitPhysics) return this.stepEagleOrbitalTick(dtSec);

    // Standard 40 Hz closed-loop LVDC + COLOSSUS-249 stepping
    const isEpoCoast = this.cislunarMode === "EPO_COAST";
    if (isEpoCoast) {
      this.epoCoastElapsedSec += dtSec;
    }
    if (isEpoCoast) this.watchParkingOrbit();
    else if (this.lvdcCountedDown) this.watchForMissedInjection();

    const authority = this.getCislunarLvdcAuthority();
    const { command: lvdcCmd, snapshot: lvdcSnap } = vehicle.saturnV.stepOrbitGuidance(
      dtSec,
      vehicle.columbia.cislunarStep,
      vehicle.columbia.cmc.switches.input.engineStop,
      authority
    );

    const mctsAdvanced = vehicle.columbia.stepCislunarTick({
      dtSec,
      authority,
      lvdcCmd,
      lvdcSnap,
      propTree: vehicle.propTree,
      advanceAgcTick: (dt) => this.host.advanceFixedAgcTick(dt),
      onSenseOrbit: (dt, state) => vehicle.saturnV.senseOrbit(dt, state),
      onObserve: () => this.observeCislunar(),
      recordPosition: (posEciM) => eventRecorder.recordPosition(posEciM),
    });
    vehicle.syncSaturnVStagePropellants();

    this.cislunarGroundLoop();
    // Check continuous state-machine transitions after AGC & physics step
    this.evaluateCislunarModeTransitions();

    return mctsAdvanced;
  }

  /** Whether the hand controllers are off centre on the ship being followed. */
  private isFlownByHand(): boolean {
    const { input, translation } = this.orbitComputer.switches;
    return (
      this.operationMode === "MANUAL" &&
      this.host.vehicle.columbia.reentryStep === null &&
      [input.pitchRateCmd, input.rollRateCmd, input.yawRateCmd, ...translation].some((c) => c !== 0)
    );
  }

  /** The crew is at the DSKY, or watching the PTC roll build up. */
  private isCrewBusy(): boolean {
    const { vehicle, crew } = this.host;
    const { missionTimeSec, angularVelocityBodyRadPerSec } = vehicle.columbia.cislunarStep.state;
    const typing = this.operationMode === "AUTO" && crew.isCislunarTyping(missionTimeSec);
    const rollRate = angularVelocityBodyRadPerSec[2];
    const startingPtc = vehicle.columbia.isSteering() && vehicle.columbia.cmc.isRollingForPtc();
    return typing || (startingPtc && rollRate < PTC_ESTABLISHED_RAD_S);
  }

  /** Injection time the LVDC is waiting for or flying, or `null` with no target aboard. */
  private get injectionTimeSec(): number | null {
    return this.host.vehicle.saturnV.injectionTimeSec;
  }

  /** The crew's PAD entry or the LVDC's ignition, whichever is next, or `null` for neither. */
  private nextParkingOrbitEventSec(): number | null {
    const now = this.host.vehicle.columbia.cislunarStep.state.missionTimeSec;
    const times = [this.injectionTimeSec ?? NEVER_SEC];
    const keySec = this.host.crew.flight.nextParkingOrbitKeySec(now, this.tliPlan);
    if (keySec !== null) times.push(keySec);
    if (!this.injectionMissed) times.push(this.expectedInjectionSec());
    const next = Math.min(...times);
    return next === NEVER_SEC ? null : next;
  }

  /** When the crew expects the S-IVB to light: from their PAD, or from the flight plan. */
  private expectedInjectionSec(): number {
    return (this.tliPlan ?? flightPlanPad("TLI")).tIgnSec;
  }

  /** The last minutes in parking orbit: the crew keys P15, and the LVDC counts down by itself. */
  private watchParkingOrbit(): void {
    const { vehicle, crew, recordEvent } = this.host;
    const { missionTimeSec } = vehicle.columbia.cislunarStep.state;
    crew.flight.stepParkingOrbit(missionTimeSec, this.tliPlan, crew.cislunar);

    const tIgnSec = this.injectionTimeSec;
    if (vehicle.columbia.cislunarStep.cislunar.engineIgnited) {
      this.cislunarMode = "AGC_TLI_TDE_COAST";
    } else if (tIgnSec !== null && tIgnSec - missionTimeSec <= 10) {
      this.cislunarMode = "AGC_TLI_TDE_COAST";
      this.lvdcCountedDown = true;
      this.triggerContinuousCallout("TLI_GO");
      const onCmc = this.getCislunarLvdcAuthority() === "CMC_BACKUP";
      const cmcReady = vehicle.columbia.cmc.hasInjectionLoaded();
      const who = onCmc
        ? cmcReady
          ? "The CMC has the S-IVB, and P15 will relight it at the time keyed in."
          : "The CMC has the S-IVB, but its P15 has no injection keyed in and will not relight it."
        : `The LVDC will relight the S-IVB at T+${tIgnSec.toFixed(1)} s for ${vehicle.saturnV.getLvdcSnapshot().velocityToGoMps.toFixed(1)} m/s`;
      recordEvent(
        onCmc && !cmcReady ? "ALARM" : "PHASE",
        onCmc && !cmcReady ? "warn" : "info",
        "GO FOR TLI — 10-SECOND COUNTDOWN",
        `${who}${onCmc ? "" : ` (${Math.round(vehicle.propTree.s4bPropKg)} kg S-IVB propellant).`}`
      );
    }
    this.watchForMissedInjection();
  }

  /** Say so when the injection time goes by and the S-IVB is still cold. The flight stays in orbit. */
  private watchForMissedInjection(): void {
    if (this.injectionMissed || this.injectionFlown || this.injectionTimeSec !== null) return;
    const { state, cislunar } = this.host.vehicle.columbia.cislunarStep;
    if (cislunar.engineIgnited || cislunar.stackConfig !== "SIVB_STACK") return;
    const countedDown = this.lvdcCountedDown;
    if (!countedDown && state.missionTimeSec < this.expectedInjectionSec() + TLI_OVERDUE_SEC) {
      return;
    }
    this.injectionMissed = true;
    this.lvdcCountedDown = false;
    this.cislunarMode = "EPO_COAST";
    const [cause, detail] = this.whyInjectionWasMissed(countedDown);
    this.host.recordEvent(
      "ALARM",
      "warn",
      `TLI NOT FLOWN — ${cause}`,
      `The planned ignition time passed. ${detail} The stack stays in parking orbit.`
    );
  }

  private whyInjectionWasMissed(
    lvdcCountedDown: boolean
  ): readonly [cause: string, detail: string] {
    if (!lvdcCountedDown) {
      return [
        "NO TARGET IN THE LVDC",
        "No usable injection command reached the LVDC from Mission Control, so it did not relight the S-IVB.",
      ];
    }
    if (this.host.vehicle.columbia.cmc.switches.input.engineStop) {
      return [
        "ENGINE STOP",
        "The crew held the engine stop, and the LVDC's ignition window closed.",
      ];
    }
    return [
      "CMC HAD THE S-IVB",
      "The crew had taken the S-IVB from the LVDC and given it to the CMC, whose P15 did not light it. By now it is too late for the LVDC to.",
    ];
  }

  /** The crew takes the hand controllers for transposition and docking, if there is any left. */
  public startDocking(): void {
    const { vehicle, crew } = this.host;
    const { stackConfig, lmDocked } = vehicle.columbia.cislunarStep.cislunar;
    if (this.operationMode !== "AUTO" || !this.injectionFlown || vehicle.eagle.orbitPhysics) {
      return;
    }
    if (stackConfig === "CSM_LM_DOCKED") return;
    crew.dockingPilot.takeOver(
      vehicle.columbia.cislunarStep.state.missionTimeSec,
      stackConfig === "SIVB_STACK" ? "ON_SATURN" : lmDocked ? "CAPTURED" : "LOOSE"
    );
  }

  /** What the crew sees through the docking window, and what their hands do about it. */
  private flyDocking(): void {
    const { vehicle, crew } = this.host;
    if (!crew.dockingPilot.flying) return;
    const { lmDocked } = vehicle.columbia.cislunarStep.cislunar;
    const bodies = lmDocked ? null : vehicle.columbia.cislunarPhysics.dockingBodies();
    const actions = crew.stepDocking({
      missionTimeSec: vehicle.columbia.cislunarStep.state.missionTimeSec,
      sight: bodies ? lookThroughDockingSight(...bodies) : null,
      captured: lmDocked,
    });
    for (const action of actions) this.host.executeCommand(action, "CREW");
  }

  private evaluateCislunarModeTransitions(): void {
    const phase = this.getEffectiveCislunarPhase();

    if (this.cislunarMode === "AGC_TLI_TDE_COAST") {
      if (this.keyedBurn) this.watchKeyedBurn(this.keyedBurn);
      else if (phase === "TRANSLUNAR_COAST") this.workNextCoastBurn();
      return;
    }

    if (this.cislunarMode === "LOI1_AGC" || this.cislunarMode === "LOI2_AGC") {
      if (this.keyedBurn) this.watchKeyedBurn(this.keyedBurn);
      return;
    }

    if (this.cislunarMode === "LOI2_COAST") {
      this.workNextCoastBurn();
      return;
    }

    if (this.cislunarMode === "CIRCULAR_ORBIT") {
      this.checkCircularOrbitUndockingWindow();
    }
  }

  /** Ignition time of a burn: from its PAD, or from the flight plan. */
  private coastBurnTimeSec(burn: CoastBurnId): number {
    const pad = this.host.ground.crewPads.pad(burn);
    if (pad) return pad.tIgnSec;
    if (burn === "MCC2") return FLIGHT_PLAN.mcc2Sec;
    if (burn === "MCC5") return FLIGHT_PLAN.mcc5Sec;
    return flightPlanPad(burn).tIgnSec;
  }

  /** When the crew next has something to key in, or `null`. */
  private nextCrewStartSec(): number | null {
    const burn = this.coastBurns[0];
    if (!burn) return null;
    return this.host.crew.flight.nextCoastBurnKeySec(
      burn,
      this.host.ground.crewPads.pad(burn),
      this.coastBurnTimeSec(burn)
    );
  }

  /** From the crew keying the torquing angles until they key the burn itself. */
  private isTurningPlatform(): boolean {
    return (
      this.host.vehicle.columbia.cmc.isTorquingPlatform() ||
      this.host.crew.flight.isPlatformTurnedFor(this.coastBurns[0])
    );
  }

  /** The crew turns the platform if the PAD says so, then keys the burn in. The CMC flies it. */
  public workNextCoastBurn(): void {
    const { vehicle, crew, ground, recordEvent } = this.host;
    const { missionTimeSec } = vehicle.columbia.cislunarStep.state;
    const keyboard = this.activeLeg === "RETURN" ? crew.return : crew.cislunar;
    const burn = this.coastBurns[0];
    if (!burn) return;

    const pad = ground.crewPads.pad(burn);
    const action = crew.flight.stepCoastBurn({
      missionTimeSec,
      burn,
      pad,
      burnTimeSec: this.coastBurnTimeSec(burn),
      keyboard,
    });
    if (action === null) return;

    if (action === "PLATFORM_TURN") {
      recordEvent(
        "PHASE",
        "info",
        `${this.operationMode === "AUTO" ? "TURNING" : "TIME TO TURN"} THE PLATFORM FOR ${BURN_NAMES[burn]}`,
        "The burn attitude would be too near gimbal lock at the present alignment."
      );
      return;
    }

    this.coastBurns.shift();
    if (action === "NO_PAD" || !pad) {
      if (!ground.crewPads.isNotNeeded(burn)) this.reportMissingPad(burn);
      else if (burn === "LOI2") this.enterLunarParkingOrbit();
      if (burn === "MCC5") this.finishReturnMidcourse(false);
      return;
    }
    this.reportPadDue(burn, "The CMC turns the ship, ignites and cuts off.");
    this.keyedBurn = { pad, lit: false, cutoffSec: null };
    if (burn === "LOI1") this.cislunarMode = "LOI1_AGC";
    else if (burn === "LOI2") this.cislunarMode = "LOI2_AGC";
    else if (burn === "TEI") this.returnMode = "TEI_BURN";
    else if (burn === "MCC5") this.returnMode = "MCC_RETURN_BURN";
    else this.triggerContinuousCallout("MCC2_BURN");
  }

  /** See a keyed burn through to its cutoff, or give it up if the engine never lights. */
  private watchKeyedBurn(burn: KeyedBurnState): void {
    const { vehicle, crew } = this.host;
    const { missionTimeSec } = vehicle.columbia.cislunarStep.state;
    const { burn: id } = burn.pad;
    if (burn.cutoffSec !== null) {
      if (id === "LOI1") this.checkLunarCapture();
      else if (id === "LOI2") this.enterLunarParkingOrbit();
      else if (missionTimeSec < burn.cutoffSec + BURN_WATCH_SEC) return;
      else if (id === "MCC2") {
        crew.flight.schedulePostBurnCoast("MCC2", missionTimeSec, crew.cislunar);
      }
    } else {
      if (burn.lit || vehicle.columbia.cislunarStep.cislunar.engineIgnited) return;
      if (missionTimeSec < burn.pad.tIgnSec + BURN_WATCH_SEC) return;
      this.reportBurnNotFlown(id);
      this.coastWithout(id);
    }
    this.keyedBurn = null;
  }

  /** Mark the scheduled burn as lit when the SPS ignites. */
  private markScheduledBurnLit(): BurnId | null {
    const { ground } = this.host;
    if (this.keyedBurn) {
      this.keyedBurn.lit = true;
      ground.received.actedOn(this.keyedBurn.pad.burn);
      return this.keyedBurn.pad.burn;
    }
    const next = this.coastBurns[0];
    const pad = next ? ground.crewPads.pad(next) : null;
    if (!pad) return null;
    this.coastBurns.shift();
    if (pad.burn === "LOI1") this.cislunarMode = "LOI1_AGC";
    else if (pad.burn === "LOI2") this.cislunarMode = "LOI2_AGC";
    this.keyedBurn = { pad, lit: true, cutoffSec: null };
    ground.received.actedOn(pad.burn);
    return pad.burn;
  }

  /** Back to the coast that this burn was to end. */
  private coastWithout(burn: BurnId): void {
    if (burn === "LOI2") this.cislunarMode = "LOI2_COAST";
    else if (burn === "LOI1" || burn === "MCC2") this.cislunarMode = "AGC_TLI_TDE_COAST";
    else if (burn === "TEI") this.returnMode = "LM_JETTISON";
    else if (burn === "MCC5") this.returnMode = "TRANSEARTH_COAST";
  }

  private checkLunarCapture(): void {
    const { vehicle, recordEvent } = this.host;
    const { positionEnuM, velocityEnuMps, missionTimeSec } = vehicle.columbia.cislunarStep.state;
    const orbit = computeLunarOrbitElements(positionEnuM, velocityEnuMps, missionTimeSec);
    if (!orbit.isClosedOrbit) {
      this.cislunarMode = "AGC_TLI_TDE_COAST";
      recordEvent(
        "ALARM",
        "warn",
        "NOT CAPTURED BY THE MOON",
        "LOI-1 ended without a closed lunar orbit; the spacecraft is leaving the Moon."
      );
      return;
    }
    this.cislunarMode = "LOI2_COAST";
    this.coastBurns = ["LOI2"];
    const { moonAltitudeM, spsPropellantKg } = vehicle.columbia.cislunarStep.cislunar;
    recordEvent(
      "PHASE",
      "success",
      "LUNAR ORBIT ACHIEVED",
      `Captured into closed lunar orbit at alt ${(moonAltitudeM / 1000).toFixed(1)} km, SPS prop ${Math.round(spsPropellantKg)} kg remaining.`
    );
    recordEvent(
      "PHASE",
      "info",
      "COASTING TO LOI-2 PERILUNE",
      `Captured lunar orbit (${Math.round(orbit.periluneAltM / 1000)} x ${Math.round(orbit.apoluneAltM / 1000)} km); coasting to perilune for LOI-2 circularization.`
    );
  }

  private reportBurnNotFlown(burn: BurnId): void {
    this.host.recordEvent(
      "ALARM",
      "warn",
      `${BURN_NAMES[burn]} NOT FLOWN`,
      "The ignition time passed and the engine did not light for it."
    );
  }

  /** A burn whose PAD never reached the crew is not flown. */
  private reportMissingPad(burn: BurnId): void {
    this.host.recordEvent(
      "ALARM",
      "warn",
      `${BURN_NAMES[burn]} NOT FLOWN`,
      `The crew has no ${BURN_NAMES[burn]} PAD from Mission Control.`
    );
  }

  /** LOI-2 is done: coast in whatever orbit it left until undocking. */
  private enterLunarParkingOrbit(): void {
    const { positionEnuM, velocityEnuMps, missionTimeSec } =
      this.host.vehicle.columbia.cislunarStep.state;
    const { periluneAltM, apoluneAltM } = computeLunarOrbitElements(
      positionEnuM,
      velocityEnuMps,
      missionTimeSec
    );
    this.cislunarMode = "CIRCULAR_ORBIT";
    const tToUndock = this.estimateTimeToUndockingSec();
    this.doiWindowSec =
      tToUndock !== null ? missionTimeSec + tToUndock + FLIGHT_PLAN.undockBeforeDoiSec : null;
    const orbit = `${Math.round(periluneAltM / 1000)} x ${Math.round(apoluneAltM / 1000)} km`;
    const circular = apoluneAltM - periluneAltM < CIRCULAR_ORBIT_SPREAD_M;
    this.host.recordEvent(
      circular ? "PHASE" : "ALARM",
      circular ? "success" : "warn",
      circular
        ? "CIRCULAR LUNAR ORBIT — STATIO TRANQUILLITATIS PLANE"
        : "LUNAR ORBIT NOT CIRCULARIZED",
      `The orbit after LOI-2 is ${orbit}, retrograde.`
    );
  }

  private checkCircularOrbitUndockingWindow(): void {
    const { vehicle } = this.host;
    if (!this.doiPlan) {
      const late =
        vehicle.columbia.cislunarStep.state.missionTimeSec > flightPlanPad("DOI").tIgnSec;
      if (late && !vehicle.eagle.doiMissed) this.reportMissingPad("DOI");
      vehicle.eagle.doiMissed ||= late;
      return;
    }
    const tToUndock = this.estimateTimeToUndockingSec();
    if (tToUndock !== null) {
      this.doiWindowSec =
        vehicle.columbia.cislunarStep.state.missionTimeSec +
        tToUndock +
        FLIGHT_PLAN.undockBeforeDoiSec;
      if (tToUndock <= 0 && !this.isCrewClearingP40(tToUndock)) this.host.beginLmUndocking();
    }
  }

  /** In `AUTO` the crew takes a burn still held in P40 out of the CMC before Eagle leaves. */
  private isCrewClearingP40(tToUndockSec: number): boolean {
    const { vehicle, crew, recordEvent } = this.host;
    const { holding, justScheduled } = crew.flight.stepClearP40BeforeUndock({
      missionTimeSec: vehicle.columbia.cislunarStep.state.missionTimeSec,
      dskyProg: vehicle.columbia.cmc.readDsky().prog,
      tToUndockSec,
      clearWindowSec: CLEAR_P40_SEC,
      isAuto: this.operationMode === "AUTO",
      keyboard: crew.cislunar,
    });
    if (justScheduled) {
      recordEvent(
        "ALARM",
        "warn",
        "COLUMBIA'S BURN WILL NOT BE FLOWN",
        "Columbia's P40 was holding a burn. Before undocking the crew puts her CMC back in P00."
      );
    }
    return holding;
  }

  public beginLmUndocking(): void {
    this.host.vehicle.undockEagle({
      resolveEagleControlMode: () => this.host.defaultControlMode(this.operationMode),
      onUndocked: () => {
        this.keyedBurn = null;
        this.cislunarMode = "LM_UNDOCKING";
      },
      triggerCallout: (id) => this.triggerContinuousCallout(id),
      recordEvent: this.host.recordEvent,
    });
  }

  /** Eagle under its own computer, from undocking to powered descent. */
  private stepEagleOrbitalTick(dtSec: number): number {
    const { vehicle, ground, eventRecorder, recordEvent } = this.host;
    return vehicle.eagle.stepOrbitalTick({
      dtSec,
      isUndocking: this.cislunarMode === "LM_UNDOCKING",
      isDoiBurn: this.cislunarMode === "DOI_BURN",
      isLost: this.cislunarMode === "LM_LOST",
      cislunarStepState: vehicle.columbia.cislunarStep.state,
      propTree: vehicle.propTree,
      coastColumbia: (dt) => this.coastColumbia(dt),
      stepUplinkWord: (dt) => ground.eagleUplink.step(dt),
      advanceAgcTick: (dt) => this.host.advanceFixedAgcTick(dt),
      triggerCallout: (id) => this.triggerContinuousCallout(id),
      recordEvent,
      recordPosition: (posEciM) => eventRecorder.recordPosition(posEciM),
      onUndockingStep: () => this.keyInDoi(),
      onDoiBurnStep: (lm, dt) => {
        if (!this.keyedBurn) return;
        vehicle.eagle.watchDoi({
          lm,
          dtSec: dt,
          keyedBurn: this.keyedBurn,
          propTree: vehicle.propTree,
          onDoiIgnited: (missionTimeSec) => {
            ground.received.actedOn("DOI");
            this.doiWindowSec = missionTimeSec;
          },
          onDoiNotFlown: () => {
            this.keyedBurn = null;
            this.cislunarMode = "LM_ORBIT";
          },
          onDoiCutoff: () => {
            this.keyedBurn = null;
            this.cislunarMode = "DOI_COAST_TO_PDI";
          },
          triggerCallout: (id) => this.triggerContinuousCallout(id),
          recordEvent,
        });
      },
      onOrbitWatch: (dt) => this.watchEagleOrbit(dt),
    });
  }

  /** At the usual time before ignition, the crew keys the DOI PAD into the LGC. */
  private keyInDoi(): void {
    const pad = this.doiPlan;
    const { vehicle, crew } = this.host;
    if (!pad || !crew.flight.stepDoiPrep(vehicle.eagle.orbitalTimeSec, pad, crew.cislunar)) {
      return;
    }
    this.keyedBurn = { pad, lit: false, cutoffSec: null };
    this.cislunarMode = "DOI_BURN";
    this.reportPadDue("DOI", "The LGC turns Eagle, ignites and cuts off.");
  }

  /** The usual time to key a PAD in has come. In MANUAL nobody but the person at the page will. */
  private reportPadDue(burn: BurnId, whatFollows: string): void {
    const name = BURN_NAMES[burn];
    const byCrew = this.operationMode === "AUTO";
    this.host.recordEvent(
      "PHASE",
      "info",
      `${byCrew ? "KEYING" : "TIME TO KEY"} IN ${name}`,
      `${byCrew ? `The crew is entering the ${name} PAD.` : `The ${name} PAD is yours to enter: see MESSAGES.`} ${whatFollows}`
    );
  }

  private coastColumbia(hSec: number): void {
    this.host.vehicle.columbia.coastInLunarOrbit(
      this.host.vehicle.eagle.orbitalTimeSec - hSec,
      hSec
    );
  }

  /** The crew or the uplink is putting data into Eagle's computer. */
  private isEagleBusy(): boolean {
    const { ground, crew, vehicle } = this.host;
    return (
      ground.eagleUplink.busy ||
      ground.eagleUplinkPending ||
      crew.flight.isKeyingDescentPad(vehicle.eagle.orbitalTimeSec)
    );
  }

  /** Watch Eagle's orbit, and follow it into powered descent once P63 is flying. */
  private watchEagleOrbit(dtSec: number): void {
    const { vehicle, ground, recordEvent } = this.host;
    vehicle.eagle.watchOrbit({
      dtSec,
      isDoiCoastToPdi: this.cislunarMode === "DOI_COAST_TO_PDI",
      getDescentPad: () => ground.crewPads.descent,
      onMoonImpact: () => {
        this.cislunarMode = "LM_LOST";
      },
      onHandoff2: (lm) => this.host.performHandoff2CislunarToDescent(lm),
      onEagleGroundLoop: (lm) => this.eagleGroundLoop(lm),
      isStillDoiCoastToPdi: () => this.cislunarMode === "DOI_COAST_TO_PDI",
      onGiveUpDescent: (reason) => this.giveUpDescent(reason),
      recordEvent,
    });
  }

  public giveUpDescent(reason: string): void {
    if (this.activeLeg === "CISLUNAR") this.cislunarMode = "LM_ORBIT";
    this.host.vehicle.eagle.pdiEstimatedTimeSec = null;
    this.host.recordEvent(
      "ALARM",
      "warn",
      "NO POWERED DESCENT",
      `${reason} Eagle is still in orbit.`
    );
  }

  /**
   * Follow Eagle on landing-site axes from here on. This changes the axes it is described in and
   * nothing else: the vehicle, its platform and its computer carry on as they were.
   */
  public performHandoff2CislunarToDescent(orbiting: LmOrbitPhysicsEngine): void {
    const { vehicle, crew, descentLog, eventRecorder, recordEvent } = this.host;
    vehicle.handoffOrbitToDescent(orbiting, {
      onSwitchToDescent: ({ vehicle: descentVehicle, phase }) => {
        crew.resetForDescent(0);
        descentLog.reset(descentVehicle, phase);
        this.activeLeg = "DESCENT";
        this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
      },
      resetHistoryOnly: (posEnuM) => eventRecorder.resetHistoryOnly(posEnuM),
      recordEvent,
    });
  }

  public getCislunarLvdcAuthority(): LvdcAuthority {
    const { vehicle } = this.host;
    if (
      vehicle.eagle.orbitPhysics ||
      vehicle.columbia.cislunarStep.cislunar.stackConfig !== "SIVB_STACK"
    ) {
      return "DETACHED";
    }
    // The CMC can only steer the Saturn while it runs P15.
    const backup =
      this.operationMode === "MANUAL" && vehicle.columbia.cmc.readProgramState().progId === 15;
    return backup ? "CMC_BACKUP" : "LVDC_PRIMARY";
  }

  private observeCislunar(): void {
    const { vehicle, ground, recordEvent } = this.host;
    this.orbitComputer.syncDisplayAlarms();
    if (vehicle.eagle.orbitPhysics) return;
    vehicle.columbia.observeCislunarEvents({
      effectivePhase: this.getEffectiveCislunarPhase(),
      isCircularOrbit: this.cislunarMode === "CIRCULAR_ORBIT",
      keyedBurn: this.keyedBurn,
      markScheduledBurnLit: () => this.markScheduledBurnLit(),
      onActedOnTli: () => ground.received.actedOn("TLI"),
      onInjectionComplete: () => {
        ground.missionControl.trackInjection(vehicle.columbia.trackSpacecraft());
        this.injectionFlown = true;
        this.startDocking();
      },
      onMcc2Cutoff: (gainedMps) => {
        this.mcc2DeltaVMps = gainedMps;
      },
      triggerCallout: (id) => this.triggerContinuousCallout(id),
      recordEvent,
    });
  }

  public getEffectiveCislunarPhase(): GuidancePhase {
    switch (this.cislunarMode) {
      case "EPO_COAST":
        return "EARTH_ORBIT";
      case "LOI1_AGC":
      case "LOI2_AGC":
        return "LOI_BURN";
      case "LOI2_COAST":
      case "CIRCULAR_ORBIT":
        return "LUNAR_ORBIT";
      case "LM_UNDOCKING":
        return "LM_UNDOCKING";
      case "DOI_BURN":
      case "DOI_COAST_TO_PDI":
        return "DOI_BURN";
      case "LM_ORBIT":
      case "LM_LOST":
        return "LUNAR_ORBIT";
      default:
        return this.getCoastingShipPhase();
    }
  }

  /** From injection to LOI: what the CMC is doing, if the state of the ship allows it. */
  private getCoastingShipPhase(): GuidancePhase {
    const { vehicle, crew } = this.host;
    const { phase } = vehicle.columbia.cmc.readProgramState();
    const { stackConfig } = vehicle.columbia.cislunarStep.cislunar;
    if (stackConfig === "SIVB_STACK") return this.injectionFlown ? "TDE_DOCKING" : "TLI_BURN";
    if (stackConfig === "CSM_FREE_TDE") return "TDE_DOCKING";
    // P30 or P40 left running with nobody working on a burn is a coast like any other.
    const idle = !this.keyedBurn && !vehicle.columbia.cislunarStep.cislunar.engineIgnited;
    if (phase === "MCC_BURN" && idle) return "TRANSLUNAR_COAST";
    // P20 left running after the job is done is only holding attitude.
    return phase === "TDE_DOCKING" && !crew.dockingPilot.flying ? "TRANSLUNAR_COAST" : phase;
  }

  /** Automatic warp stays where every autopilot pass is run while the CMC steadies the ship. */
  private waitForCmc(): void {
    if (this.host.vehicle.columbia.isSettling()) {
      this.timeScale = Math.min(this.timeScale, 8);
    }
  }

  public estimateTimeToNextCislunarEventSec(): number | null {
    const { vehicle, ground } = this.host;
    const columbia = vehicle.columbia;
    const eagle = vehicle.eagle;

    if (this.cislunarMode === "EPO_COAST") {
      const nextSec = this.nextParkingOrbitEventSec();
      return nextSec === null
        ? null
        : Math.max(0, nextSec - columbia.cislunarStep.state.missionTimeSec);
    }
    if (this.cislunarMode === "AGC_TLI_TDE_COAST") {
      if (this.keyedBurn) return 0;
      if (this.isTurningPlatform() || this.isCrewBusy()) return PAD_ENTRY_LEAD_SEC;
      const crewStartSec = this.nextCrewStartSec();
      return crewStartSec === null
        ? null
        : Math.max(
            0,
            crewStartSec + PAD_ENTRY_LEAD_SEC - columbia.cislunarStep.state.missionTimeSec
          );
    }
    if (this.cislunarMode === "LOI2_COAST") {
      if (this.isTurningPlatform()) return PLATFORM_WATCH_SEC;
      return this.estimateTimeToCrewStartSec() ?? NOTHING_DUE_SEC;
    }
    if (this.cislunarMode === "CIRCULAR_ORBIT") {
      if (!this.doiPlan && (eagle.doiMissed || ground.crewPads.hasAnswer("DOI"))) {
        return NOTHING_DUE_SEC;
      }
      return this.estimateTimeToUndockingSec();
    }
    if (this.cislunarMode === "LM_UNDOCKING" && this.doiPlan && eagle.gearLockedLogged) {
      return this.doiPlan.tIgnSec - PAD_ENTRY_LEAD_SEC - eagle.orbitalTimeSec;
    }
    if (this.cislunarMode === "DOI_BURN" && this.keyedBurn) {
      // Kept within the 8x band: the autopilot is flying.
      return clamp(this.timeToDoiSec(this.keyedBurn.pad), 0, PLATFORM_WATCH_SEC);
    }
    if (eagle.orbitPhysics) {
      const { inP63, tIgnSec } = eagle.lgc.readDescentPreparation();
      if (inP63) return Math.max(0, tIgnSec - eagle.orbitalTimeSec);
    }
    if (this.cislunarMode === "DOI_COAST_TO_PDI" && eagle.pdiEstimatedTimeSec !== null) {
      if (this.isEagleBusy()) return EAGLE_BUSY_EVENT_SEC;
      const now = eagle.orbitalTimeSec;
      const pad = ground.crewPads.descent;
      const nextSec =
        pad && now < pad.selectP63Sec
          ? pad.selectP63Sec
          : (pad?.tIgnSec ?? eagle.pdiEstimatedTimeSec);
      return Math.max(0, nextSec - now);
    }
    if (this.cislunarMode === "LM_ORBIT") {
      // A long step stops Eagle turning, so the autopilot has to have done that first.
      const turning = Math.hypot(...eagle.orbitPhysics!.state.angularVelocityBodyRadPerSec);
      return turning > EAGLE_HELD_RAD_S ? PLATFORM_WATCH_SEC : NOTHING_DUE_SEC;
    }
    return null;
  }

  /** Time to DOI's ignition: the PAD's, or in MANUAL the one keyed in, if there is one (s). */
  private timeToDoiSec(pad: ManeuverPad): number {
    const eagle = this.host.vehicle.eagle;
    const now = eagle.orbitalTimeSec;
    if (this.operationMode === "AUTO") return pad.tIgnSec - now;
    const keyedSec = eagle.lgc.readPendingBurn()?.tIgnSec ?? null;
    if (keyedSec !== null && now < keyedSec + BURN_WATCH_SEC) return keyedSec - now;
    // Past the PAD's time, somebody is still at the keys.
    return now < pad.tIgnSec ? pad.tIgnSec - now : PLATFORM_WATCH_SEC;
  }

  private estimateTimeToCrewStartSec(): number | null {
    const startSec = this.nextCrewStartSec();
    return startSec === null
      ? null
      : Math.max(0, startSec - this.host.vehicle.columbia.cislunarStep.state.missionTimeSec);
  }

  private estimateTimeToUndockingSec(): number | null {
    if (!this.doiPlan) return null;
    return (
      this.doiPlan.tIgnSec -
      FLIGHT_PLAN.undockBeforeDoiSec -
      this.host.vehicle.columbia.cislunarStep.state.missionTimeSec
    );
  }

  private triggerContinuousCallout(id: ContinuousMilestoneCalloutId): void {
    const v = this.getActiveVehicle();
    this.host.crew.triggerContinuousCallout(id, v.missionTimeSec, v.getSec);
  }

  // -------------------------------------------------------------------------
  // LEG 3: Lunar Powered Descent (Block II LGC LUMINARY-099-PERILUNE)
  // -------------------------------------------------------------------------

  private stepDescentTick(dtSec: number): number {
    const { vehicle, crew, ground, descentLog, eventRecorder, recordEvent } = this.host;
    return vehicle.eagle.stepDescentTick({
      dtSec,
      operationMode: this.operationMode,
      columbia: vehicle.columbia,
      propTree: vehicle.propTree,
      stepDescentCrew: (descentElapsedSec, progLampLit, onSurface) => {
        for (const action of crew.stepDescent({
          missionTimeSec: descentElapsedSec,
          progLampLit,
          onSurface,
        })) {
          this.host.executeCommand(action, "CREW");
        }
      },
      advanceAgcTick: (dt) => this.host.advanceFixedAgcTick(dt),
      onPdiIgnited: () => ground.received.actedOn("DESCENT"),
      onGiveUpDescent: (reason) => this.giveUpDescent(reason),
      onObserveDescent: () => this.observeDescent(),
      recordDescentPosition: (v) => {
        descentLog.recordPosition(v);
        eventRecorder.recordPosition(v.positionEnuM);
      },
      onSurfaceStayReady: () => this.transitionDescentToAscent(),
      recordEvent,
    });
  }

  private observeDescent(): void {
    const { vehicle, descentLog, eventRecorder } = this.host;
    const lmVehicle = vehicle.eagle.descentVehicle;
    const program = vehicle.eagle.lgc.syncDisplayAlarms();
    // By identity, not by count: a full log drops an old event for each new one
    const before = new Set(descentLog.getEvents());
    descentLog.observe(program, lmVehicle);
    for (const evt of descentLog.getEvents()) {
      if (before.has(evt)) continue;
      eventRecorder.addEvent(
        lmVehicle.missionTimeSec,
        evt.kind,
        evt.severity,
        evt.title,
        evt.detail
      );
    }
  }

  // -------------------------------------------------------------------------
  // LEG 4: Lunar Ascent, Coelliptic Rendezvous & Lunar Orbit Docking
  // -------------------------------------------------------------------------

  public beginAscentLeg(start: AscentLegStart): AscentLeg {
    const { vehicle, ground, recordEvent } = this.host;
    const { spsPropKg, smRcsPropKg } = vehicle.propTree;
    return vehicle.eagle.beginAscentLeg(start, {
      uplink: ground.eagleUplink,
      pad: () => ground.crewPads.ascent,
      columbiaPropellant: { spsKg: spsPropKg, smRcsKg: smRcsPropKg },
      recordEvent,
      act: (action) => this.host.executeCommand(action, "CREW"),
    });
  }

  /**
   * `DESCENT -> ASCENT` on the surface: Eagle, her tanks, her computer's memory and Columbia's
   * orbit carry on as they are. The crew idles the computer and waits for Mission Control.
   */
  private transitionDescentToAscent(): void {
    const { vehicle, ground, recordEvent } = this.host;
    vehicle.handoffDescentToAscent({
      operationMode: this.operationMode,
      ascentHost: {
        uplink: ground.eagleUplink,
        pad: () => ground.crewPads.ascent,
        recordEvent,
        act: (action) => this.host.executeCommand(action, "CREW"),
      },
      onSwitchToAscent: () => {
        this.activeLeg = "ASCENT";
        this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
      },
      recordEvent,
    });
  }

  private stepAscentTick(dtSec: number): number {
    const { vehicle, eventRecorder } = this.host;
    return vehicle.eagle.stepAscentTick({
      dtSec,
      operationMode: this.operationMode,
      onEnteredOrbit: (displayPositionM) => {
        // The display changes to the Moon's inertial axes. Nothing about the flight does.
        vehicle.handoffCount += 1;
        eventRecorder.resetHistoryOnly(displayPositionM);
      },
      recordPosition: (displayPositionM) => eventRecorder.recordPosition(displayPositionM),
      onFollowAscent: (dt) => this.followAscentLeg(dt),
    });
  }

  /** The surface stay with only the clocks running. */
  private stepAscentCoast(dtSec: number): void {
    this.host.vehicle.eagle.stepAscentHighWarp(dtSec, (dt) => this.followAscentLeg(dt));
  }

  private followAscentLeg(dtSec: number): void {
    const { vehicle, ground } = this.host;
    const leg = vehicle.eagle.ascentLeg!;
    vehicle.eagle.syncAscentPropellants(vehicle.propTree);
    if (leg.lost) return;
    const { positionEciM, velocityEciMps } = leg.flight.columbia;
    const columbia = { tSec: leg.missionTimeSec, posEciM: positionEciM, velEciMps: velocityEciMps };
    const massKg =
      computeSoloCsmDryMassKg(vehicle.propTree.smRcsPropKg) + vehicle.propTree.spsPropKg;
    const onTheMoon = leg.flight.eagle.state.site !== null;
    this.host.workGroundLoop(
      leg.docked ? "RENDEZVOUS_COMPLETE" : onTheMoon ? "LUNAR_SURFACE" : null,
      columbia,
      massKg,
      leg.flight.eagle.state.positionEciM
    );
    ground.stepColumbiaUplinkStatus(
      leg.missionTimeSec,
      vehicle.eagle.lgc.readDescentPreparation().hasColumbiaState
    );
    if (leg.flight.eagle.state.aps.ignited || leg.inOrbit) ground.received.actedOn("ASCENT");
    if (!leg.docked) return;
    // The crew stays docked until Mission Control has answered about the way home.
    if (vehicle.eagle.advanceDockedHold(dtSec, ground.crewPads.hasAnswer("TEI"))) {
      this.transitionAscentToReturn();
    }
  }

  // -------------------------------------------------------------------------
  // LEG 5: Trans-Earth Injection (TEI), Transearth Coast, Atmospheric Reentry & Splashdown
  // -------------------------------------------------------------------------

  /**
   * Seamless zero-reset `ASCENT -> RETURN` handoff from `DOCKED_LUNAR_ORBIT`.
   */
  private transitionAscentToReturn(): void {
    const { vehicle, ground, crew, eventRecorder, recordEvent } = this.host;
    vehicle.handoffAscentToReturn({
      operationMode: this.operationMode,
      timeScale: this.timeScale,
      teiPlan: ground.crewPads.pad("TEI"),
      onResetReturnState: () => this.resetReturnStateFields(),
      onSwitchToReturn: (tCur, csmPosEci) => {
        this.activeLeg = "RETURN";
        this.returnMode = "LM_JETTISON";
        this.coastBurns = ["TEI"];
        crew.resetForReturn(tCur);
        eventRecorder.resetHistoryOnly(csmPosEci);
        this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
      },
      recordEvent,
    });
  }

  private computeReturnHighWarpCoastBudget(remaining: number): {
    readonly budgetSec: number;
    readonly maxSubstepSec: number;
  } | null {
    const columbia = this.host.vehicle.columbia;
    if (this.timeScale <= 16 || this.isFlownByHand() || columbia.spsIgnited) return null;
    if (!columbia.returnCsm) return null;
    if (columbia.returnCoastElapsedSec < 8.0) return null;

    if (
      this.keyedBurn ||
      this.isReturnCrewTyping() ||
      columbia.isSettling() ||
      this.isTurningPlatform()
    ) {
      return null;
    }
    const pending = columbia.cmc.readPendingBurn();
    if (
      pending?.armed &&
      pending.tIgnSec !== null &&
      pending.tIgnSec + BURN_WATCH_SEC > columbia.returnTimeSec
    ) {
      const waitSec = pending.tIgnSec - PAD_ENTRY_LEAD_SEC - columbia.returnTimeSec;
      if (waitSec <= 1e-6) return null;
      remaining = Math.min(remaining, waitSec);
    }
    const crewStartSec = this.nextCrewStartSec();
    const beforeCrew =
      crewStartSec === null
        ? remaining
        : crewStartSec - COAST_EXIT_BEFORE_CREW_SEC - columbia.returnTimeSec;
    if (beforeCrew <= 1e-6) return null;

    if (this.returnMode === "LM_JETTISON" && columbia.lmJettisoned) {
      return {
        budgetSec: Math.min(remaining, beforeCrew),
        maxSubstepSec: RETURN_HIGH_WARP_ORBIT_SUBSTEP_SEC,
      };
    }

    if (this.returnMode === "TRANSEARTH_COAST") {
      if (vecNorm(columbia.returnCsm.posEci) <= EARTH_RADIUS + 2_500_000) return null;
      let maxBeforeEvent = Math.min(remaining, beforeCrew);
      const entryStepSec = this.nextEntryStepSec();
      if (entryStepSec !== null) {
        const beforeStep = entryStepSec - COAST_EXIT_BEFORE_CREW_SEC - columbia.returnTimeSec;
        if (beforeStep <= 1e-6) return null;
        maxBeforeEvent = Math.min(maxBeforeEvent, beforeStep);
      }

      const rE = vecNorm(columbia.returnCsm.posEci);
      const rM = vecNorm(
        vecSub(columbia.returnCsm.posEci, getMoonStateEci(columbia.returnTimeSec).positionEciM)
      );
      const maxSubstepSec =
        rM < 4_000_000
          ? 4.0
          : rE < 15_000_000
            ? 5.0
            : rE < 45_000_000
              ? 15.0
              : RETURN_HIGH_WARP_DEEP_SUBSTEP_SEC;
      return {
        budgetSec: maxBeforeEvent,
        maxSubstepSec,
      };
    }

    return null;
  }

  private isReturnCrewTyping(): boolean {
    return (
      this.operationMode === "AUTO" &&
      this.host.crew.isReturnTyping(this.host.vehicle.columbia.returnTimeSec)
    );
  }

  private stepReturnHighWarpSubstep(hSec: number): number {
    const { vehicle, eventRecorder } = this.host;
    return vehicle.columbia.stepReturnHighWarpSubstep({
      hSec,
      returnMode: this.returnMode,
      propTree: vehicle.propTree,
      onGroundLoop: () => this.returnGroundLoop(),
      recordPosition: (posEciM) => eventRecorder.recordPosition(posEciM),
    });
  }

  private stepReturnTick(dtSec: number): number {
    if (this.returnMode === "ATMOSPHERIC_ENTRY") {
      return this.stepReturnEntryTick(dtSec);
    }
    return this.stepReturnEciTick(dtSec);
  }

  /** `AutomatedCrew` acts only in `AUTO`, on the keys and switches a person has. */
  private workReturnCrew(): void {
    if (this.operationMode !== "AUTO") return;
    const { vehicle, crew } = this.host;
    const seen = {
      missionTimeSec: vehicle.columbia.returnTimeSec,
      progLampLit: vehicle.columbia.cmc.isProgLampLit(),
    };
    for (const action of crew.stepReturn(seen)) this.host.executeCommand(action, "CREW");
  }

  private stepReturnEciTick(dtSec: number): number {
    const { vehicle, crew, eventRecorder, recordEvent } = this.host;
    return vehicle.columbia.stepReturnEciTick({
      dtSec,
      getReturnMode: () => this.returnMode,
      propTree: vehicle.propTree,
      advanceAgcTick: (dt) => this.host.advanceFixedAgcTick(dt),
      onGroundLoop: () => this.returnGroundLoop(),
      onWorkCrew: () => this.workReturnCrew(),
      onObserveEngineAndBurns: () => {
        this.observeReturnEngine();
        this.workReturnBurns();
      },
      onProgram67: () =>
        crew.flight.scheduleEntryMonitor("N67", vehicle.columbia.returnTimeSec, crew.return),
      onAutoSeparateAtEi: (detail) => this.separateServiceModule(detail),
      onEntryInterfaceReached: () => this.performHandoffEntryInterface(),
      triggerCallout: (id, missionTimeSec, getSec) =>
        this.triggerReturnCallout(id, missionTimeSec, getSec),
      recordEvent,
      recordPosition: (posM) => eventRecorder.recordPosition(posM),
    });
  }

  /** Report the engine lighting and cutting off, whoever keyed the burn. */
  private observeReturnEngine(): void {
    const { vehicle, recordEvent } = this.host;
    const columbia = vehicle.columbia;
    const { engineIgnited } = columbia.cislunarStep.cislunar;
    if (engineIgnited === columbia.prevCislunarIgnited) return;
    columbia.prevCislunarIgnited = engineIgnited;

    if (engineIgnited) {
      const burn = this.markScheduledBurnLit();
      if (!burn) {
        recordEvent(
          "PROP",
          "info",
          "SPS IGNITION — AJ10-137",
          `CMC P40 lit the engine with ${Math.round(vehicle.propTree.spsPropKg)} kg of SPS propellant aboard.`
        );
        return;
      }
      const leavingMoon = burn === "TEI";
      this.returnMode = leavingMoon ? "TEI_BURN" : "MCC_RETURN_BURN";
      if (leavingMoon) {
        this.triggerReturnCallout("TEI_IGNITION", columbia.returnTimeSec, columbia.returnGetSec);
      }
      recordEvent(
        "PROP",
        "success",
        `${leavingMoon ? "TEI" : "MCC-5"} IGNITION — AJ10-137 SPS`,
        `CMC P40 lit the engine with ${Math.round(vehicle.propTree.spsPropKg)} kg of SPS propellant aboard.`
      );
      return;
    }

    if (!this.keyedBurn?.lit) {
      recordEvent(
        "PROP",
        "info",
        "SPS CUTOFF",
        `The engine stopped after ${columbia.cmc.readAccumulatedDeltaVMps().toFixed(1)} m/s on the CMC's accelerometers.`
      );
      columbia.refreshReturnPrediction(this.returnMode === "LM_JETTISON");
      return;
    }
    this.keyedBurn = null;
    if (this.returnMode === "TEI_BURN") this.finishTransearthInjection();
    else this.finishReturnMidcourse(true);
  }

  private finishTransearthInjection(): void {
    const { vehicle, crew, recordEvent } = this.host;
    const columbia = vehicle.columbia;
    const { positionEnuM, velocityEnuMps, missionTimeSec } = columbia.cislunarStep.state;
    const gained = `CMC P40 cut off after ${columbia.cmc.readAccumulatedDeltaVMps().toFixed(1)} m/s on its accelerometers (${Math.round(vehicle.propTree.spsPropKg)} kg SPS prop remaining).`;
    columbia.returnCoastElapsedSec = 0;
    const stuck = computeLunarOrbitElements(
      positionEnuM,
      velocityEnuMps,
      missionTimeSec
    ).isClosedOrbit;
    crew.flight.schedulePostBurnCoast(
      stuck ? "TEI_STUCK" : "TEI_COAST",
      columbia.returnTimeSec,
      crew.return
    );
    this.triggerReturnCallout("TEI_CUTOFF", columbia.returnTimeSec, columbia.returnGetSec);

    if (stuck) {
      this.returnMode = "LM_JETTISON";
      columbia.refreshReturnPrediction(true);
      recordEvent(
        "ALARM",
        "warn",
        "TEI CUTOFF — STILL IN LUNAR ORBIT",
        `${gained} Too little to leave the Moon.`
      );
      return;
    }
    columbia.returnCompanion = null;
    columbia.returnCompanionKind = null;
    this.returnMode = "TRANSEARTH_COAST";
    this.coastBurns = ["MCC5"];
    columbia.refreshReturnPrediction(false);
    recordEvent(
      "PROP",
      "success",
      "TEI CUTOFF — TRANSEARTH COAST INITIATED",
      `${gained} ${this.describeEntryAngle()}`
    );
  }

  private describeEntryAngle(): string {
    const gammaDeg = this.host.vehicle.columbia.returnPredEi?.entryGammaDeg;
    return gammaDeg === null || gammaDeg === undefined
      ? "This path does not reach the Earth's atmosphere."
      : `Predicted entry angle ${gammaDeg.toFixed(2)} deg.`;
  }

  /** The midcourse correction is over, flown or not: coast on to entry. */
  private finishReturnMidcourse(flown: boolean): void {
    const { vehicle, crew, recordEvent } = this.host;
    const columbia = vehicle.columbia;
    this.returnMode = "TRANSEARTH_COAST";
    columbia.returnCoastElapsedSec = 0;
    this.returnMccCompleted = true;
    columbia.refreshReturnPrediction(false);
    crew.flight.schedulePostBurnCoast("MCC5", columbia.returnTimeSec, crew.return);
    if (flown) {
      this.returnMccDeltaVMps = columbia.cmc.readAccumulatedDeltaVMps();
      this.triggerReturnCallout("MCC_RETURN", columbia.returnTimeSec, columbia.returnGetSec);
    }
    recordEvent(
      flown ? "PROP" : "PHASE",
      flown ? "success" : "info",
      flown ? "MCC-5 COMPLETE" : "CONTINUING WITHOUT MCC-5",
      `${flown ? `CMC P40 cut off after ${this.returnMccDeltaVMps!.toFixed(2)} m/s on its accelerometers. ` : ""}${this.describeEntryAngle()}`
    );
  }

  /** When the crew takes the next step towards entry, or `null` if there is none. */
  private nextEntryStepSec(): number | null {
    return this.host.crew.flight.nextEntryStepSec(
      this.returnMccCompleted,
      this.host.ground.crewPads.entryPad(),
      FLIGHT_PLAN.entryInterfaceSec - SEPARATION_BEFORE_ENTRY_SEC
    );
  }

  private workReturnBurns(): void {
    const columbia = this.host.vehicle.columbia;
    if (this.keyedBurn) {
      const { pad, lit } = this.keyedBurn;
      if (lit || columbia.spsIgnited) return;
      if (columbia.returnTimeSec < pad.tIgnSec + BURN_WATCH_SEC) return;
      this.keyedBurn = null;
      this.reportBurnNotFlown(pad.burn);
      if (pad.burn === "TEI") this.returnMode = "LM_JETTISON";
      else this.finishReturnMidcourse(false);
      return;
    }
    if (columbia.spsIgnited) return;
    const due = this.coastBurns[0];
    const isDueNow = due === "MCC5" || due === "TEI";
    if (this.operationMode === "AUTO" && (columbia.lmJettisoned || !columbia.returnCompanion)) {
      if (isDueNow && columbia.returnTimeSec >= this.coastBurnTimeSec(due) + BURN_WATCH_SEC) {
        this.dropReturnBurn(due);
        return;
      }
      this.workNextCoastBurn();
    } else if (
      this.operationMode === "MANUAL" &&
      isDueNow &&
      columbia.returnTimeSec >= this.coastBurnTimeSec(due) + BURN_WATCH_SEC
    ) {
      this.dropReturnBurn(due);
    }
    if (this.operationMode === "AUTO") this.workEntryPreparation();
  }

  private dropReturnBurn(burn: "TEI" | "MCC5"): void {
    this.coastBurns.shift();
    if (burn === "TEI") this.reportBurnNotFlown(burn);
    else this.finishReturnMidcourse(false);
  }

  /** The crew works through the entry PAD: turn the platform, `P61`, `P62`, separation. */
  private workEntryPreparation(): void {
    const { vehicle, ground, crew, recordEvent } = this.host;
    const pad = ground.crewPads.entryPad();
    const action = crew.flight.stepEntryPrep({
      missionTimeSec: vehicle.columbia.returnTimeSec,
      mccCompleted: this.returnMccCompleted,
      pad,
      plannedSeparationSec: FLIGHT_PLAN.entryInterfaceSec - SEPARATION_BEFORE_ENTRY_SEC,
      keyboard: crew.return,
    });
    if (action === "NO_PAD") {
      recordEvent(
        "ALARM",
        "warn",
        "NO ENTRY PAD",
        "No entry PAD reached the crew. They will separate at the flight-plan time."
      );
    } else if (action === "PLATFORM_TURN") {
      recordEvent(
        "PHASE",
        "info",
        "TURNING THE PLATFORM FOR ENTRY",
        "Its Y axis goes square to the trajectory, clear of gimbal lock at every bank angle."
      );
    } else if (action === "P62") {
      this.returnMode = "SM_JETTISON";
      recordEvent(
        "PHASE",
        "info",
        "PROGRAM 62 — CM/SM SEPARATION PREP",
        pad
          ? "The CMC turns the ship to the PAD's separation attitude."
          : "Without a PAD the CMC has no attitude to turn to."
      );
    }
  }

  /** The CM/SM SEP switches, thrown by the scripted crew or from the page. */
  public throwSeparationSwitch(by: CrewKeypress["by"]): void {
    const columbia = this.host.vehicle.columbia;
    if (this.activeLeg !== "RETURN" || columbia.smJettisoned) return;
    const altitudeM = vecNorm(columbia.returnCsm!.posEci) - EARTH_RADIUS;
    const coasting = this.returnMode === "TRANSEARTH_COAST" || this.returnMode === "SM_JETTISON";
    if (!coasting || altitudeM > CAPSULE_MAX_ALTITUDE_M) {
      this.host.recordEvent(
        "ALARM",
        "warn",
        "CM/SM SEP SWITCHES GUARDED",
        `The capsule cannot last on its own yet: separate below ${CAPSULE_MAX_ALTITUDE_M / 1_000} km on the way in.`
      );
      return;
    }
    this.separateServiceModule(
      `${by === "CREW" ? "The crew" : "You"} threw the CM/SM SEP switches. ${columbia.describeEntryPilot()}`
    );
  }

  /** Cut the modules apart. The capsule keeps the exact motion the ship had. */
  private separateServiceModule(detail: string): void {
    const { vehicle, ground, crew, recordEvent } = this.host;
    ground.received.actedOn("ENTRY_PAD");
    this.returnMode = "SM_JETTISON";
    crew.flight.markEntryDone();
    vehicle.columbia.separateServiceModule({
      detail,
      propTree: vehicle.propTree,
      triggerCallout: (id, missionTimeSec, getSec) =>
        this.triggerReturnCallout(id, missionTimeSec, getSec),
      recordEvent,
    });
    crew.flight.scheduleEntryMonitor("N64", vehicle.columbia.returnTimeSec, crew.return);
  }

  /**
   * At 400,000 ft the display goes over from inertial axes to the recovery frame at the ship. The
   * capsule, its computer and its clock carry on untouched.
   */
  private performHandoffEntryInterface(): void {
    const { vehicle, eventRecorder, recordEvent } = this.host;
    this.returnMode = "ATMOSPHERIC_ENTRY";
    vehicle.handoffCount += 1;
    this.timeScale = clamp(this.timeScale, 0.1, RETURN_ENTRY_STAGE.maxTimeScale);
    vehicle.columbia.performEntryInterfaceHandoff({
      resetHistoryOnly: (posEnuM) => eventRecorder.resetHistoryOnly(posEnuM),
      triggerCallout: (id, missionTimeSec, getSec) =>
        this.triggerReturnCallout(id, missionTimeSec, getSec),
      recordEvent,
    });
  }

  private stepReturnEntryTick(dtSec: number): number {
    const { vehicle, crew, eventRecorder, recordEvent } = this.host;
    this.workReturnCrew();
    const mctsAdvanced = vehicle.columbia.stepCapsuleTick({
      dtSec,
      isAtmosphericEntry: true,
      advanceAgcTick: (dt) => this.host.advanceFixedAgcTick(dt),
      recordPosition: (posM) => eventRecorder.recordPosition(posM),
      recordEvent,
      onProgram67: () =>
        crew.flight.scheduleEntryMonitor("N67", vehicle.columbia.returnTimeSec, crew.return),
    });
    vehicle.columbia.observeAtmosphericEntry(
      dtSec,
      (id, missionTimeSec, getSec) => this.triggerReturnCallout(id, missionTimeSec, getSec),
      recordEvent
    );
    return mctsAdvanced;
  }

  private triggerReturnCallout(
    id: ReentryMilestoneCalloutId,
    missionTimeSec: number,
    getSec: number
  ): void {
    this.host.crew.triggerReturnCallout(id, missionTimeSec, getSec);
  }

  public getEffectiveReturnPhase(): ReentryPhase {
    const columbia = this.host.vehicle.columbia;
    if (this.returnMode === "ATMOSPHERIC_ENTRY" && columbia.reentryStep) {
      return columbia.reentryStep.phase;
    }
    switch (this.returnMode) {
      case "LM_JETTISON":
        return "LM_JETTISON";
      case "TEI_BURN":
        return "TEI_BURN";
      case "TRANSEARTH_COAST":
        return "TRANSEARTH_COAST";
      case "MCC_RETURN_BURN":
        return "MCC_RETURN_BURN";
      case "SM_JETTISON":
        return "SM_JETTISON";
      default:
        return "ENTRY_INTERFACE";
    }
  }

  public estimateReturnNextEventEtaSec(): number | null {
    const columbia = this.host.vehicle.columbia;
    const sinceNow = (tSec: number) => Math.max(0, tSec - columbia.returnTimeSec);
    const burning = this.returnMode === "TEI_BURN" || this.returnMode === "MCC_RETURN_BURN";
    if (burning || columbia.spsIgnited) {
      if (!columbia.spsIgnited && this.keyedBurn && !this.keyedBurn.lit) {
        return sinceNow(this.keyedBurn.pad.tIgnSec);
      }
      const { state, cislunar } = columbia.cislunarStep;
      return (cislunar.vgoMps * state.mass.totalMassKg) / CSM_SPEC.spsThrustVacN;
    }
    if (this.returnMode === "LM_JETTISON" || this.returnMode === "TRANSEARTH_COAST") {
      if (this.isTurningPlatform()) return PLATFORM_WATCH_SEC;
      const crewStartSec = this.nextCrewStartSec();
      // Counted to ignition, which keeps automatic warp up until the crew starts keying.
      if (crewStartSec !== null) return sinceNow(crewStartSec + PAD_ENTRY_LEAD_SEC);
      const entryStepSec = this.nextEntryStepSec();
      if (entryStepSec !== null) return sinceNow(entryStepSec);
      if (this.returnMode !== "LM_JETTISON") return null;
      return NOTHING_DUE_SEC;
    }
    if (this.returnMode === "SM_JETTISON") {
      if (!columbia.smJettisoned) {
        const separationSec = this.nextEntryStepSec();
        return separationSec === null ? null : sinceNow(separationSec);
      }
      if (columbia.returnPredEi && columbia.returnPredEi.entryTimeSec !== null) {
        return Math.max(0, columbia.returnPredEi.entryTimeSec - columbia.returnTimeSec);
      }
      return null;
    }
    return null;
  }
}
