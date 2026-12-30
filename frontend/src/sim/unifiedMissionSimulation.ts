/**
 * Unified Zero-Reset Continuous Apollo 11 Mission Simulation Controller
 * (KSC LC-39A T+0 -> Saturn V Ascent -> Earth Parking Orbit -> Dynamic LVDC TLI ->
 * TD&E -> 73h Translunar Coast & MCC-2 -> Far-Side LOI-1 & LOI-2 -> LM-5 Undocking &
 * Landing Gear Deploy -> DOI Burn -> Powered Descent P63/P64/P65/P68 -> Statio Tranquillitatis).
 *
 * CORE ARCHITECTURAL INVARIANTS:
 * - Zero background state resets and zero checkpoint value-warping across all 3 legs!
 * - Exact invertible coordinate transforms at Handoff 1 (`EARTH_KSC_ENU -> EARTH_INERTIAL`)
 *   and Handoff 2 (`MOON_INERTIAL -> MOON_TRANQUILITY_ENU`), preserving exact 3D inertial
 *   state, total vehicle mass, full propellant tree, and strictly monotonic GET.
 * - Strict Block II AGC hardware boundary: ZERO mid-flight `cpu.memory.erasable` writes;
 *   memory is only written when a jump-in preset sets up its computer. Eagle's LGC is switched on
 *   at undocking with nothing but the time, takes its state vector from Mission Control's digital
 *   uplink (`INLINK`/`UPRUPT`), and runs without a restart to touchdown.
 * - Strict IBM Saturn V LVDC boundary: ZERO truth position/velocity in `LvdcLaunchSensors`
 *   or `LvdcTliSensors`; independent ST-124M inertial navigation throughout Launch & TLI.
 * - `AutomatedCrew` presses genuine DSKY keys across all legs in `AUTO` and yields
 *   immediately to the user in `MANUAL`.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  buildCislunarAttitude,
  CISLUNAR_CMC_REFSMMAT,
  clamp,
  landingSitePlatform,
  LmOrbitPhysicsEngine,
  computeLunarOrbitElements,
  predictCislunarTrajectoryEci,
  computeSoloCsmDryMassKg,
  convertLunarOrbitToLmInitial,
  createPresetInitialState,
  createInitialFullPropellantTree,
  getEarthAltitudeM,
  getMoonStateEci,
  computeCislunarMassProperties,
  computeLmMassProperties,
  undock,
  lookThroughDockingSight,
  getTerrainMeta,
  isOccultedByMoon,
  LM5_APS_PROP_INITIAL_KG,
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_DRY_PLUS_ASCENT_KG,
  LM5_RCS_PROP_INITIAL_KG,
  LmPhysicsEngine,
  quatRotateVec,
  quatToEulerZYX,
  torquePlatform,
  torqueToYAxis,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
  vecSub,
  type CislunarStepResult,
  LUNAR_EQUATOR_FRAME,
} from "../physics";
import {
  formatAlarmCode,
  P63_REFUSAL_ALARMS,
  programAlarmMeaning,
  CISLUNAR_LOI_STAGE,
  CM_REENTRY_SPEC,
  CSM_SPEC,
  DEFAULT_PERTURBATIONS,
  EARTH_INERTIAL_FRAME_DESCRIPTOR,
  EARTH_RADIUS,
  EARTH_RECOVERY_FRAME_DESCRIPTOR,
  LAUNCH_TLI_STAGE,
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  MOON_INERTIAL_FRAME_DESCRIPTOR,
  MOON_RADIUS,
  POWERED_DESCENT_STAGE,
  RAD_TO_DEG,
  SATURN_V_STAGES,
  SIVB_TLI_SPEC,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  ZERO_VEC3,
  type AgcRomImage,
  type AscentPad,
  type AscentScenarioPreset,
  type CislunarScenarioPreset,
  type CislunarTelemetry,
  type CompanionBodyState,
  type CrewKeypress,
  type CrewTapeEvent,
  type CrewTaskId,
  type DskyKey,
  type GuidancePhase,
  type LaunchScenarioPreset,
  type LvdcAuthority,
  type MissionContinuityTelemetry,
  type MissionEvent,
  type MissionLegId,
  type MissionStageDescriptor,
  type MutableFullVehiclePropellantTree,
  type ObservatorySnapshot,
  type ControlMode,
  type OperationMode,
  type PerturbationConfig,
  type PoweredDescentPreset,
  type ReentryPhase,
  type ReentryScenarioPreset,
  type SimScenarioPreset,
  type TerrainPatchMeta,
  type Vec3,
  type VehicleState6Dof,
  type BurnId,
  type EntryPad,
  type ManeuverPad,
  type CrewSwitchId,
} from "../contracts";
import {
  APOLLO11_PROCEDURES,
  AutomatedCrew,
  FlightCrew,
  PAD_ENTRY_LEAD_SEC,
  type PadBook,
  buildContinuousCrewCallout,
  buildReentryCrewCallout,
  dapEquivalentStick,
  DockingPilot,
  gimbalEquivalentStick,
  LAUNCH_PROCEDURES,
  PARKING_ORBIT_KEYS,
  SELECT_P66_KEYS,
  type ContinuousMilestoneCalloutId,
  type ReentryMilestoneCalloutId,
} from "../crew";
import { CISLUNAR_SUBPHASE } from "../fsw";
import { predictTrajectory, withTargetRanges } from "./agcDownlink";
import { AscentLeg, loadAscentCheckpoint, type AscentLegStart } from "./ascentLeg";
import {
  BaseStageSimulation,
  FIXED_TICK_SEC,
  type StageComputerHandle,
  type StageSpecificCommand,
} from "./baseSimulation";
import type { CislunarComputerHarness } from "./cislunarComputerHarness";
import {
  ascentCheckpoint,
  cislunarCheckpoint,
  columbiaAt,
  columbiaSpsPropellantKg,
  FLIGHT_PLAN,
  flightPlanPad,
  lunarOrbitCheckpoint,
  planEntry,
  returnCheckpoint,
  SEPARATION_BEFORE_ENTRY_SEC,
  stateUplink,
  type TrackedPhase,
  type TrajectoryState,
} from "../mission-control";
import type { RadioLink } from "../radio";
import { LuminaryLgcHarness } from "./computerHarness";
import { predictEntryInterfaceEci } from "./entryPrediction";
import { FlightRecorder } from "./flightRecorder";
import { BURN_NAMES, GroundLink } from "./groundLink";
import { launchPlatform } from "./instrumentUnit";
import { MissionLog } from "./missionLog";
import { RendezvousRadarInterference } from "./rendezvousRadar";
import { computeContinuousAutoTimeScale } from "./timeWarp";
import {
  Columbia,
  predictReturnEciArc,
  predictReturnEntryArc,
  rk4Step3BodyPointMass,
  type FreeBodyEciState,
  type ReturnSubMode,
} from "./vehicle/columbia";
import { SaturnV } from "./vehicle/saturnV";

// ---------------------------------------------------------------------------
// Constants & Preset Classification
// ---------------------------------------------------------------------------

const LAUNCH_PRESETS: ReadonlySet<string> = new Set<LaunchScenarioPreset>([
  "LAUNCH_FULL",
  "MAX_Q",
  "STAGING_S1C",
  "SII_BURN",
  "ORBIT_INSERT",
]);

const CISLUNAR_PRESETS: ReadonlySet<string> = new Set<CislunarScenarioPreset>([
  "TLI_FULL",
  "TLI_BURN",
  "TDE_DOCKING",
  "TRANSLUNAR_COAST",
  "LOI_BURN",
]);

const DESCENT_PRESETS: ReadonlySet<string> = new Set<PoweredDescentPreset>([
  "PDI_FULL",
  "ALARM_1202",
  "HIGH_GATE_P64",
  "LOW_GATE_P66",
  "FINAL_HOVER",
]);

const ASCENT_PRESETS: ReadonlySet<string> = new Set<AscentScenarioPreset>([
  "ASCENT_FULL",
  "ASCENT_LIFTOFF",
  "CSI_BURN",
  "TPI_RENDEZVOUS",
  "LUNAR_DOCKING",
]);

const REENTRY_PRESETS: ReadonlySet<string> = new Set<ReentryScenarioPreset>([
  "TEI_FULL",
  "TRANSEARTH_COAST",
  "SM_JETTISON",
  "ENTRY_INTERFACE",
  "CHUTES_SPLASHDOWN",
]);

/** Stage 4 descriptor with `MOON_INERTIAL` reference frame after Handoff 3 (orbital rendezvous & docking). */
const LUNAR_ASCENT_ORBIT_STAGE: MissionStageDescriptor = {
  ...LUNAR_ASCENT_RENDEZVOUS_STAGE,
  frame: MOON_INERTIAL_FRAME_DESCRIPTOR,
};

/** Stage 5 descriptor during ECI lunar-orbit TEI, Transearth Coast, MCC-5 & SM Jettison. */
const RETURN_ECI_STAGE: MissionStageDescriptor = {
  ...TEI_REENTRY_SPLASHDOWN_STAGE,
  frame: EARTH_INERTIAL_FRAME_DESCRIPTOR,
  maxTimeScale: 4096,
};

/** Stage 5 descriptor during `EARTH_RECOVERY_ENU` atmospheric entry, parachutes & splashdown. */
const RETURN_ENTRY_STAGE: MissionStageDescriptor = {
  ...TEI_REENTRY_SPLASHDOWN_STAGE,
  frame: EARTH_RECOVERY_FRAME_DESCRIPTOR,
  maxTimeScale: 16,
};

/** Viewing hold in `DOCKED_LUNAR_ORBIT` before seamless `ASCENT -> RETURN` handoff (s). */
const DOCKED_HOLD_BEFORE_RETURN_SEC = 15.0;

type CoastBurnId = "MCC2" | "LOI1" | "LOI2" | "TEI" | "MCC5";

/** Farthest from the Earth's surface that the capsule can be flown on its own (m). */
const CAPSULE_MAX_ALTITUDE_M = 10_000_000;
/** Event horizon while the platform turns in lunar orbit, which holds automatic warp at 8x (s). */
const PLATFORM_WATCH_SEC = 200;
/** How long the crew stays after cutoff, or waits for a late ignition, before moving on (s). */
const BURN_WATCH_SEC = 30;
/** The longest undocking waits for the crew to take a burn out of the CMC (s). */
const CLEAR_P40_SEC = 15;
/** One revolution of a low lunar orbit (s). In orbit, a burn can always be put off by one. */
const LUNAR_REVOLUTION_SEC = 7_100;
/** Automatic warp stays low for this long after somebody at the page presses a DSKY key (s). */
const TYPING_PAUSE_SEC = 60;
/** Ignition time that never comes (s). */
const NEVER_SEC = 1e9;
/** In orbit with nothing scheduled, automatic warp goes as if the next event were this far off (s). */
const NOTHING_DUE_SEC = 7_200;
/** Largest gap between perilune and apolune in an orbit called circular (m). */
const CIRCULAR_ORBIT_SPREAD_M = 30_000;
/** The landing-site alignment Eagle's platform is given before undocking. */
const LM_PLATFORM = landingSitePlatform(FLIGHT_PLAN.landingSec);

/** High-warp 3-body Transearth Coast substep ceiling (s). */
const RETURN_HIGH_WARP_DEEP_SUBSTEP_SEC = 30.0;

/** High-warp lunar-orbit coast substep before TEI (s). */
const RETURN_HIGH_WARP_ORBIT_SUBSTEP_SEC = 2.0;

/** Tick of the ascent leg (s). */
const ASCENT_TICK_SEC = 0.05;

/** Tranquility Base touchdown hold in `P68_LANDED` before seamless transition to Stage 4 `SURFACE_STAY` (s). */
const LANDED_HOLD_BEFORE_ASCENT_SEC = 15.0;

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

/** Landing gear deployment duration during LM_UNDOCKING (s). */
const LM_GEAR_DEPLOY_DURATION_SEC = 25.0;

/** Coast time between lightweight AGC monitor updates during high-warp LM coast (s). */
const COAST_AGC_MONITOR_INTERVAL_SEC = 60.0;
const COAST_AGC_MONITOR_MCTS = 1_000;

type CislunarSubMode =
  | "EPO_COAST"
  | "AGC_TLI_TDE_COAST"
  | "LOI1_AGC"
  | "LOI2_COAST"
  | "LOI2_AGC"
  | "CIRCULAR_ORBIT"
  | "LM_UNDOCKING"
  | "DOI_BURN"
  | "DOI_COAST_TO_PDI"
  | "LM_ORBIT"
  | "LM_LOST";

// ---------------------------------------------------------------------------
// Pure Math & Trajectory Helpers
// ---------------------------------------------------------------------------

function predictOrbitalLunarArcEci(
  pos0: Vec3,
  vel0: Vec3,
  t0: number,
  horizonSec: number,
  pert: Pick<PerturbationConfig, "j2Gravity">,
  samples = 80
): Vec3[] {
  const pts: Vec3[] = [pos0];
  let pos = pos0;
  let vel = vel0;
  let t = t0;
  const h = Math.max(1, horizonSec / Math.max(1, samples - 1));
  for (let i = 1; i < samples; i++) {
    const substeps = Math.max(1, Math.ceil(h / 10));
    const subH = h / substeps;
    for (let s = 0; s < substeps; s++) {
      const next = rk4Step3BodyPointMass(pos, vel, t, subH, pert);
      pos = next.pos;
      vel = next.vel;
      t += subH;
    }
    pts.push(pos);
  }
  return pts;
}

// ---------------------------------------------------------------------------
// UnifiedMissionSimulation
// ---------------------------------------------------------------------------

/**
 * Seamless zero-reset continuous Apollo 11 mission controller spanning all 4 legs
 * (`LAUNCH` -> `CISLUNAR` -> `DESCENT` -> `ASCENT`) through one `MissionStageController` interface.
 */
export class UnifiedMissionSimulation extends BaseStageSimulation {
  public readonly terrainMeta: TerrainPatchMeta = getTerrainMeta();

  // Physical vehicles, ground link, and remaining sub-engines (Eagle extracted in Phase 3)
  private readonly ground = new GroundLink();
  private readonly saturnV: SaturnV;
  private readonly columbia: Columbia;
  private readonly lmPhysics: LmPhysicsEngine;
  private readonly descentComputer = new LuminaryLgcHarness();
  private readonly rendezvousRadar = new RendezvousRadarInterference();

  // Scripted Apollo 11 crews for each leg
  private readonly launchCrew = new AutomatedCrew(LAUNCH_PROCEDURES);
  private readonly cislunarCrew = new AutomatedCrew([]);
  private readonly dockingPilot = new DockingPilot((id, keys) => {
    const { missionTimeSec } = this.cislunarStep.state;
    this.cislunarCrew.scheduleProcedure({ id, missionTimeSec, keys });
  });
  private readonly descentCrew = new AutomatedCrew(APOLLO11_PROCEDURES);
  private readonly returnCrew = new AutomatedCrew([]);
  private readonly flightCrew = new FlightCrew();

  // Unified event log + per-leg trajectory history recorders
  private readonly eventRecorder = new FlightRecorder({
    idPrefix: "mission-evt",
    maxEvents: 120,
    maxHistoryPoints: 500,
    minSpacingFn: (pos) => {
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
      if (this.activeLeg === "ASCENT" && this.isAscentInMciOrbit()) {
        return 10_000;
      }
      return 100;
    },
  });
  private readonly descentLog = new MissionLog();

  // Active leg & continuous mission state
  private activeLeg: MissionLegId = "LAUNCH";
  private currentPreset: SimScenarioPreset = "FULL_MISSION";
  private handoffCount = 0;
  private perturbations: PerturbationConfig;
  private propTree: MutableFullVehiclePropellantTree = { ...createInitialFullPropellantTree() };

  // Leg 2 (Cislunar) mission-phase state
  private cislunarMode: CislunarSubMode = "EPO_COAST";
  private isDynamicContinuousCislunar = true;
  /** P63 was running in orbit when last seen, on its way to ignition. */
  private eagleInP63 = false;
  /** Why P63 last ended before ignition, unless it has been selected again since. */
  private p63Ended: string | null = null;
  /** Last LGC alarm logged in orbit, with the restart count then. */
  private eagleAlarm: { readonly code: number; readonly restarts: number } | null = null;
  /** Powered descent has a scheduled ignition that has not happened yet. */
  private awaitingPdi = false;
  /** The descent leg has logged that the ignition time passed without a burn. */
  private descentGivenUp = false;
  /** Burns still ahead that the crew keys into the CMC on this coast. */
  private coastBurns: CoastBurnId[] = [];
  /** The burn the crew has keyed in and is seeing through. */
  private keyedBurn: { readonly pad: ManeuverPad; lit: boolean; cutoffSec: number | null } | null =
    null;
  private mcc2DeltaVMps: number | null = null;
  private epoCoastElapsedSec = 0;
  private doiWindowSec: number | null = null;
  private injectionFlown = false;
  private injectionMissed = false;
  /** The LVDC was counting down to an ignition of its own. */
  private lvdcCountedDown = false;

  // Free-flying LM-5 Eagle state during LM_UNDOCKING / DOI / DESCENT
  private lmOrbit: LmOrbitPhysicsEngine | null = null;
  private gearDeployElapsedSec = 0;
  private gearLockedLogged = false;
  private doiBurnDurationSec = 0;
  private doiMissed = false;
  private pdiEstimatedTimeSec: number | null = null;

  // Dynamic continuous callout tracker (used during Leg 2 dynamic flight)
  private activeContinuousCallout: CrewTapeEvent | null = null;

  // Leg 3 (Descent) state
  private lmVehicle!: VehicleState6Dof;
  private pdiStartTimeSec = 0;
  private landedStayElapsedSec = 0;

  // Leg 4 (Lunar Ascent & Rendezvous) state
  private ascentLeg: AscentLeg | null = null;
  private dockedHoldElapsedSec = 0;

  // Leg 5 (TEI, Transearth Coast, Atmospheric Entry & Pacific Splashdown) mission-phase state
  private returnMode: ReturnSubMode = "LM_JETTISON";
  private returnMccCompleted = false;
  private returnMccDeltaVMps: number | null = null;
  private returnActiveCallout: CrewTapeEvent | null = null;

  constructor(
    preset: SimScenarioPreset = "FULL_MISSION",
    perturbations: Partial<PerturbationConfig> = {}
  ) {
    super();
    this.perturbations = { ...DEFAULT_PERTURBATIONS, ...perturbations };
    this.saturnV = new SaturnV(this.perturbations);
    this.columbia = new Columbia(this.perturbations);
    this.lmPhysics = new LmPhysicsEngine("PDI_FULL", this.perturbations);
    this.loadPreset(preset);
  }

  // Test-compatibility delegating accessors to extracted vehicles & ground link
  protected get radio(): RadioLink {
    return this.ground.radio;
  }
  private get crewPads(): PadBook {
    return this.ground.crewPads;
  }
  private get cislunarComputer(): CislunarComputerHarness {
    return this.columbia.cmc;
  }
  private get cislunarStep(): CislunarStepResult {
    return this.columbia.cislunarStep;
  }
  private set cislunarStep(value: CislunarStepResult) {
    this.columbia.cislunarStep = value;
  }
  private get csmOrbital(): FreeBodyEciState | null {
    return this.columbia.csmOrbital;
  }
  private get returnCsm(): FreeBodyEciState | null {
    return this.columbia.returnCsm;
  }
  private get returnCompanion(): FreeBodyEciState | null {
    return this.columbia.returnCompanion;
  }

  /** Active mission stage descriptor dynamically reflecting the current leg and coordinate frame. */
  public get stage(): MissionStageDescriptor {
    if (this.activeLeg === "LAUNCH") return LAUNCH_TLI_STAGE;
    if (this.activeLeg === "CISLUNAR") return CISLUNAR_LOI_STAGE;
    if (this.activeLeg === "DESCENT") return POWERED_DESCENT_STAGE;
    if (this.activeLeg === "RETURN") {
      return this.returnMode === "ATMOSPHERIC_ENTRY" ? RETURN_ENTRY_STAGE : RETURN_ECI_STAGE;
    }
    return this.isAscentInMciOrbit() ? LUNAR_ASCENT_ORBIT_STAGE : LUNAR_ASCENT_RENDEZVOUS_STAGE;
  }

  /** Active Block II AGC ROM dynamically reflecting the active onboard computer. */
  public get rom(): AgcRomImage {
    if (this.activeLeg === "LAUNCH") return this.columbia.launchCmc.rom;
    if (this.activeLeg === "CISLUNAR") return this.orbitComputer.rom;
    if (this.activeLeg === "RETURN") return this.cislunarComputer.rom;
    return this.descentComputer.rom;
  }

  /** Current active mission leg (`LAUNCH`, `CISLUNAR`, `DESCENT`, or `ASCENT`). */
  public getActiveLeg(): MissionLegId {
    return this.activeLeg;
  }

  /** The computer flying this leg: Columbia's, then Eagle's own from undocking. */
  private get orbitComputer(): CislunarComputerHarness | LuminaryLgcHarness {
    return this.lmOrbit ? this.descentComputer : this.cislunarComputer;
  }

  /** Where a burn can be keyed in now. Not for the entry, which no coasting ship comes with. */
  private get burnDeck() {
    const eagle = this.lmOrbit;
    return eagle
      ? {
          computer: this.descentComputer,
          nowSec: eagle.state.missionTimeSec,
          engineLit: eagle.state.dps.thrustN > 0,
        }
      : {
          computer: this.cislunarComputer,
          nowSec: this.cislunarStep.state.missionTimeSec,
          engineLit: this.cislunarStep.cislunar.engineIgnited,
        };
  }

  private isAscentInMciOrbit(): boolean {
    return this.ascentLeg?.inOrbit ?? false;
  }

  // The crew's PADs are the only burn targets aboard; each is null until it has been read up.
  private get tliPlan(): ManeuverPad | null {
    return this.crewPads.pad("TLI");
  }
  private get doiPlan(): ManeuverPad | null {
    return this.crewPads.pad("DOI");
  }
  /** Eagle in free flight, or `null` while it is docked. */
  private get lmOrbital(): FreeBodyEciState | null {
    const s = this.lmOrbit?.state;
    return s
      ? {
          posEci: s.positionEciM,
          velEci: s.velocityEciMps,
          attitude: s.attitude,
          omegaBody: s.angularVelocityBodyRadPerSec,
        }
      : null;
  }
  private get lmOrbitalTimeSec(): number {
    return this.lmOrbit?.state.missionTimeSec ?? 0;
  }
  private get returnTeiPlan(): ManeuverPad | null {
    return this.crewPads.pad("TEI");
  }

  private openMissionControl(): void {
    this.ground.reset();
    this.flightCrew.resetDescentPrep();
    this.awaitingPdi = false;
    this.eagleInP63 = false;
    this.p63Ended = null;
    this.eagleAlarm = null;
  }

  /** Let Mission Control follow the flight, and hand the crew whatever has reached them. */
  private workGroundLoop(
    phase: TrackedPhase | null,
    state: TrajectoryState,
    burnMassKg: number,
    receiverEciM: Vec3 = state.posEciM
  ): void {
    this.mctResidual -= this.ground.trackAndDeliver({
      phase,
      state,
      burnMassKg,
      receiverEciM,
      readPlatform: () => this.columbia.cmc.readPlatform(),
      uplinkLvdcInjection: (message) => this.saturnV.uplinkInjection(message),
      uplinkCmcState: (message) => this.columbia.uplinkState(message),
      onNoDescent: (reason) => this.giveUpDescent(reason),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
    });
  }

  /** A PAD that is aboard when a checkpoint begins, with these tasks behind the crew. */
  private haveAboard(
    pad: ManeuverPad | EntryPad | AscentPad,
    tSec: number,
    ...done: CrewTaskId[]
  ): void {
    this.ground.haveAboard(pad, tSec, ...done);
  }

  private cislunarGroundLoop(): void {
    const { totalMassKg } = this.cislunarStep.state.mass;
    const state = this.columbia.trackSpacecraft();
    if (this.cislunarMode === "LOI2_COAST") {
      this.workGroundLoop("LUNAR_CAPTURE_ORBIT", state, totalMassKg);
    } else if (this.cislunarMode === "CIRCULAR_ORBIT") {
      const { lmDpsFuelKg, lmDpsOxKg, lmRcsPropKg } = this.propTree;
      const lmMassKg = LM5_DRY_PLUS_ASCENT_KG + lmDpsFuelKg + lmDpsOxKg + lmRcsPropKg;
      this.workGroundLoop("LUNAR_PARKING_ORBIT", state, lmMassKg);
    } else {
      const coasting =
        this.cislunarMode === "AGC_TLI_TDE_COAST" &&
        this.getEffectiveCislunarPhase() === "TRANSLUNAR_COAST";
      this.workGroundLoop(coasting ? "TRANSLUNAR_COAST" : null, state, totalMassKg);
    }
  }

  /** Eagle on the descent orbit: ground support, then the crew's part in starting P63. */
  private eagleGroundLoop(lm: LmOrbitPhysicsEngine): void {
    const { missionTimeSec: tSec, positionEciM, velocityEciMps, mass } = lm.state;
    this.workGroundLoop(
      "DESCENT_ORBIT",
      { tSec, posEciM: positionEciM, velEciMps: velocityEciMps },
      mass.totalMassKg
    );
    this.ground.stepEagleUplinkStatus(tSec, this.descentComputer.readDescentPreparation());
    this.flightCrew.stepDescentPrep({
      missionTimeSec: tSec,
      pad: this.crewPads.descent,
      uplinkBusy: this.ground.eagleUplink.busy,
      keyboard: this.cislunarCrew,
    });
  }

  private returnGroundLoop(): void {
    if (!this.returnCsm) return;
    const coasting = this.returnMode === "TRANSEARTH_COAST";
    this.workGroundLoop(
      coasting ? "TRANSEARTH_COAST" : null,
      this.columbia.trackReturnCsm(),
      computeSoloCsmDryMassKg(this.propTree.smRcsPropKg) + this.propTree.spsPropKg
    );
  }

  /** Reset and load any Apollo 11 preset (continuous full mission or any mid-flight checkpoint). */
  public loadPreset(preset: SimScenarioPreset): ObservatorySnapshot {
    this.currentPreset = preset;
    this.resetTickAccumulators();
    this.handoffCount = 0;
    this.openMissionControl();
    // Aligned for launch, and left so unless the crew torques it. Later checkpoints start from the
    // alignment their PADs were worked out for.
    const fromLaunch = preset === "FULL_MISSION" || LAUNCH_PRESETS.has(preset);
    this.columbia.resetPlatform(fromLaunch ? launchPlatform() : CISLUNAR_CMC_REFSMMAT);
    this.columbia.resetForPreset();
    this.dockingPilot.standDown();
    this.flightCrew.resetAll();
    this.injectionFlown = false;
    this.injectionMissed = false;
    this.lvdcCountedDown = false;
    this.coastBurns = [];
    this.keyedBurn = null;
    this.mcc2DeltaVMps = null;
    this.epoCoastElapsedSec = 0;
    this.doiWindowSec = null;
    this.lmOrbit = null;
    this.doiBurnDurationSec = 0;
    this.doiMissed = false;
    this.pdiEstimatedTimeSec = null;
    this.activeContinuousCallout = null;
    this.landedStayElapsedSec = 0;
    this.ascentLeg = null;
    this.resetReturnStateFields();

    if (preset === "FULL_MISSION" || LAUNCH_PRESETS.has(preset)) {
      this.initLaunchPreset(
        preset === "FULL_MISSION" ? "LAUNCH_FULL" : (preset as LaunchScenarioPreset)
      );
    } else if (preset === "LUNAR_ORBIT_DOI") {
      this.initLunarOrbitDoiPreset();
    } else if (CISLUNAR_PRESETS.has(preset)) {
      this.initCislunarPreset(preset as CislunarScenarioPreset);
    } else if (DESCENT_PRESETS.has(preset)) {
      this.initDescentPreset(preset as PoweredDescentPreset);
    } else if (ASCENT_PRESETS.has(preset)) {
      this.initAscentPreset(preset as AscentScenarioPreset);
    } else if (REENTRY_PRESETS.has(preset)) {
      this.initReentryPreset(preset as ReentryScenarioPreset);
    } else {
      this.initLaunchPreset("LAUNCH_FULL");
    }

    this.refreshAutoTimeScale();
    this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
    return this.getSnapshot();
  }

  /**
   * Dual-mode deterministic stepping supporting exact 40 Hz (`0.025 s`) closed-loop Block II AGC
   * ticks during all active maneuvers AND fast deterministic high-warp 3-body orbital coast across
   * EPO coast, Translunar Coast, Lunar Orbit coast, and DOI -> PDI transfer coast without ever
   * overshooting any maneuver or frame handoff!
   */
  public override step(dtSec: number): ObservatorySnapshot {
    const t0 = performance.now();
    if (Number.isFinite(dtSec) && dtSec > 0) {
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
              this.refreshAutoTimeScale();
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
              this.refreshAutoTimeScale();
              if (this.activeLeg !== legBefore || (this.autoTimeScale && this.timeScale <= 16)) {
                break;
              }
              continue;
            }
            this.refreshAutoTimeScale();
            if (this.autoTimeScale && this.timeScale <= 16) {
              break;
            }
          }
        }

        if (this.activeLeg === "ASCENT" && this.timeScale > 16) {
          const hSec = Math.min(remaining, HIGH_WARP_ORBIT_SUBSTEP_SEC);
          if (this.ascentLeg!.canCoast(this.operationMode)) {
            this.stepAscentCoast(hSec);
            remaining -= hSec;
            this.refreshAutoTimeScale();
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
              this.refreshAutoTimeScale();
              if (this.returnMode !== modeBefore && this.autoTimeScale && this.timeScale <= 16) {
                break;
              }
              continue;
            }
            if (budgetSec > 1e-6) {
              totalMcts += this.stepReturnHighWarpSubstep(budgetSec);
              remaining -= budgetSec;
              this.refreshAutoTimeScale();
              if (this.autoTimeScale && this.timeScale <= 16) {
                break;
              }
              continue;
            }
            this.refreshAutoTimeScale();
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
            this.refreshAutoTimeScale();
            if (crossedEntryInterface || (this.autoTimeScale && this.timeScale <= 16)) {
              this.tickResidualSec = 0;
              remaining = 0;
            } else {
              remaining = this.tickResidualSec;
              this.tickResidualSec = 0;
            }
            break;
          }

          if (
            this.activeLeg === "CISLUNAR" &&
            this.tickResidualSec >= HIGH_WARP_ORBIT_SUBSTEP_SEC
          ) {
            this.refreshAutoTimeScale();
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
            this.refreshAutoTimeScale();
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

      this.perf = {
        stepMs: performance.now() - t0,
        agcCyclesPerStep: totalMcts,
        fpsTarget: 60,
      };
      this.mindColumbia();
    }

    this.refreshAutoTimeScale();
    return this.getSnapshot();
  }

  /** The ascent leg divides its own ticks to follow the computer's outputs. */
  private get tickSec(): number {
    return this.activeLeg === "ASCENT" ? ASCENT_TICK_SEC : FIXED_TICK_SEC;
  }

  /** Build the complete immutable `ObservatorySnapshot` for the active leg. */
  public getSnapshot(): ObservatorySnapshot {
    return { ...this.buildLegSnapshot(), received: this.ground.received.view };
  }

  private buildLegSnapshot(): ObservatorySnapshot {
    if (this.activeLeg === "LAUNCH") {
      return this.buildLaunchSnapshot();
    }
    if (this.activeLeg === "CISLUNAR") {
      return this.buildCislunarSnapshot();
    }
    if (this.activeLeg === "ASCENT") {
      return this.buildAscentSnapshot();
    }
    if (this.activeLeg === "RETURN") {
      return this.buildReturnSnapshot();
    }
    return this.buildDescentSnapshot();
  }

  // -------------------------------------------------------------------------
  // BaseStageSimulation Hooks
  // -------------------------------------------------------------------------

  protected getComputer(): StageComputerHandle {
    if (this.activeLeg === "LAUNCH") return this.columbia.launchCmc;
    if (this.activeLeg === "CISLUNAR") return this.orbitComputer;
    if (this.activeLeg === "RETURN") return this.cislunarComputer;
    if (this.activeLeg === "ASCENT" && this.ascentLeg) return this.ascentLeg.cockpit;
    return this.descentComputer;
  }

  protected getActiveVehicle(): VehicleState6Dof {
    if (this.activeLeg === "LAUNCH") return this.saturnV.stepResult.state;
    if (this.activeLeg === "CISLUNAR") {
      if (this.lmOrbital) return this.buildLmOrbitalVehicleState();
      return this.cislunarStep.state;
    }
    if (this.activeLeg === "ASCENT") {
      return this.ascentLeg!.readVehicle();
    }
    if (this.activeLeg === "RETURN") {
      return this.returnMode === "ATMOSPHERIC_ENTRY" && this.columbia.reentryStep
        ? this.columbia.reentryStep.state
        : this.columbia.buildReturnEciVehicleState(this.propTree);
    }
    return this.lmVehicle;
  }

  protected getCurrentPreset(): SimScenarioPreset {
    return this.currentPreset;
  }

  protected setPerturbations(patch: Partial<PerturbationConfig>): void {
    this.perturbations = { ...this.perturbations, ...patch };
    this.saturnV.setPerturbations(this.perturbations);
    this.columbia.setPerturbations(this.perturbations);
    this.lmPhysics.setPerturbations(this.perturbations);
    this.ascentLeg?.setPerturbations(this.perturbations);
    if (this.activeLeg === "CISLUNAR" && !this.lmOrbital) {
      this.columbia.refreshCislunarPrediction(true);
    }
  }

  protected recordEvent(
    kind: MissionEvent["kind"],
    severity: MissionEvent["severity"],
    title: string,
    detail: string
  ): void {
    const t = this.getActiveVehicle().missionTimeSec;
    this.eventRecorder.addEvent(t, kind, severity, title, detail);
  }

  protected override defaultControlMode(mode: OperationMode): ControlMode {
    // In lunar orbit Eagle's computer has no attitude hold to fly on, so the stick works the jets
    if (this.lmOrbit && mode === "MANUAL") return "MANUAL_DIRECT";
    return super.defaultControlMode(mode);
  }

  protected override onOperationModeChanged(mode: OperationMode): void {
    const t = this.getActiveVehicle().missionTimeSec;
    if (this.activeLeg === "LAUNCH") {
      if (mode === "AUTO") {
        this.launchCrew.takeOver(t);
        this.checkAutoResumeAlignment();
        this.recordEvent(
          "PHASE",
          "info",
          "LVDC PRIMARY AUTHORITY",
          "LV Guidance switch set to IBM Saturn V LVDC primary ascent steering."
        );
      } else {
        this.recordEvent(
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
        if (this.isDynamicContinuousCislunar) {
          this.cislunarCrew.resumeDynamic(t);
        } else {
          this.cislunarCrew.takeOver(t);
        }
        this.checkAutoResumeAlignment();
        this.startDocking();
      } else {
        this.dockingPilot.standDown();
      }
      if (!this.lmOrbital && this.cislunarStep.cislunar.stackConfig === "SIVB_STACK") {
        if (mode === "AUTO") {
          this.recordEvent(
            "PHASE",
            "info",
            "LVDC PRIMARY AUTHORITY",
            "S-IVB TLI steering authority returned to IBM Saturn V LVDC."
          );
        } else if (this.getCislunarLvdcAuthority() === "CMC_BACKUP") {
          this.recordEvent(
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
        this.ascentLeg!.resumeCrew();
      }
      return;
    }

    if (this.activeLeg === "RETURN") {
      if (mode === "AUTO") {
        this.returnCrew.resumeDynamic(t);
        this.checkAutoResumeAlignment();
      }
      return;
    }

    if (mode === "AUTO") {
      this.descentCrew.takeOver(Math.max(0, t - this.pdiStartTimeSec));
      this.checkAutoResumeAlignment();
    }
  }

  /** Expected computer program(s) for the current AUTO leg/phase, or `null` when unconstrained. */
  private expectedAutoPrograms(): readonly number[] | null {
    if (this.activeLeg === "LAUNCH") return [11];
    if (this.activeLeg === "DESCENT") return [63, 64, 65, 66, 68];
    if (this.activeLeg === "CISLUNAR") {
      if (this.lmOrbit) {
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
      if (this.flightCrew.entryStep === "P62") return [61];
      if (this.returnMode === "SM_JETTISON") return [62, 63];
      if (this.returnMode === "ATMOSPHERIC_ENTRY") return [63, 64, 65, 67];
      return [0, 40];
    }
    return null;
  }

  /** Warn if resuming AUTO from MANUAL finds the computer or ship out of alignment. */
  private checkAutoResumeAlignment(): void {
    const activeProg =
      this.activeLeg === "LAUNCH"
        ? this.columbia.launchCmc.readProgramState().progId
        : this.activeLeg === "DESCENT"
          ? this.descentComputer.readProgramState().progId
          : this.activeLeg === "RETURN"
            ? this.cislunarComputer.readProgramState().progId
            : this.orbitComputer.readProgramState().progId;
    const expected = this.expectedAutoPrograms();
    const mismatch = expected !== null && !expected.includes(activeProg);
    const rateDps =
      Math.max(...this.getActiveVehicle().angularVelocityBodyRadPerSec.map(Math.abs)) * RAD_TO_DEG;
    const highRate = rateDps > 10;
    if (!mismatch && !highRate) return;
    const reasons: string[] = [];
    if (mismatch) {
      reasons.push(
        `computer shows P${String(activeProg).padStart(2, "0")} (expected ${expected.map((p) => `P${String(p).padStart(2, "0")}`).join("/")})`
      );
    }
    if (highRate) {
      reasons.push(`attitude rate ${rateDps.toFixed(1)} deg/s`);
    }
    this.recordEvent(
      "ALARM",
      "warn",
      "AUTO RESUMED OUT OF ALIGNMENT",
      `Resumed AUTO from MANUAL with ${reasons.join(" and ")}. Continuing forward script from current mission time.`
    );
  }

  protected override pressDskyKey(key: DskyKey, by: CrewKeypress["by"]): void {
    super.pressDskyKey(key, by);
    this.ground.received.keyPressed(key);
  }

  protected override engineStopReleases(): boolean {
    return this.activeLeg === "DESCENT" || this.activeLeg === "ASCENT";
  }

  protected override handleStageCommand(cmd: StageSpecificCommand, by: CrewKeypress["by"]): void {
    if (cmd.type === "SEPARATE_SM") return this.throwSeparationSwitch(by);
    if (this.activeLeg !== "DESCENT") return;

    switch (cmd.type) {
      case "INJECT_RR_OVERLOAD":
        this.rendezvousRadar.startTestBurst();
        this.refreshAutoTimeScale();
        return;

      case "REDESIGNATE_LPD": {
        this.descentComputer.clickLpd(cmd.downrangeClicks, cmd.crossrangeClicks);
        const [east, north] = this.descentComputer.readGuidance(
          this.lmVehicle,
          this.perturbations.boulderFieldAtLanding
        ).redesignationOffsetEnuM;
        this.recordEvent(
          "PHASE",
          "info",
          "LPD Redesignation",
          `Landing target shifted to E ${east} m, N ${north} m via HANDRUPT.`
        );
        return;
      }

      case "ROD_CLICK":
        this.descentComputer.clickRod(cmd.deltaClicks);
        this.recordEvent(
          "PHASE",
          "info",
          "P66 ROD Click",
          `Vertical descent rate target set to ${this.descentComputer.readNavigation().rodCmdMps.toFixed(2)} m/s via HANDRUPT.`
        );
        return;

      case "ENGAGE_P66":
        this.setControlMode("P66_ROD");
        for (const key of SELECT_P66_KEYS) {
          this.pressDskyKey(key, by);
        }
        return;
    }
  }

  protected stepClosedLoopTick(dtSec: number): number {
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

  protected observe(): void {
    if (this.activeLeg === "LAUNCH") {
      this.saturnV.observeLaunchEvents(this.columbia.launchCmc, (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail)
      );
    } else if (this.activeLeg === "CISLUNAR") {
      this.observeCislunar();
    } else if (this.activeLeg === "ASCENT") {
      this.descentComputer.syncDisplayAlarms();
    } else if (this.activeLeg === "RETURN") {
      this.cislunarComputer.syncDisplayAlarms();
    } else {
      this.observeDescent();
    }
  }

  protected refreshAutoTimeScale(): void {
    if (!this.autoTimeScale) return;
    this.paceForLeg();
    if (this.operationMode === "MANUAL") {
      const { missionTimeSec } = this.getActiveVehicle();
      this.timeScale = Math.min(this.timeScale, this.ground.received.warpLimit(missionTimeSec));
    }
  }

  private paceForLeg(): void {
    if (this.activeLeg === "LAUNCH") {
      const { phase, alarmCode } = this.columbia.launchCmc.readProgramState();
      this.timeScale = computeContinuousAutoTimeScale({
        activeLeg: "LAUNCH",
        vehicle: this.saturnV.stepResult.state,
        launch: this.saturnV.stepResult.launch,
        phase,
        alarmCode,
      });
      return;
    }

    if (this.activeLeg === "CISLUNAR") {
      const { alarmCode } = this.orbitComputer.readProgramState();
      const phase = this.getEffectiveCislunarPhase();
      const cislunar = this.lmOrbital
        ? this.buildLmOrbitalCislunarTelemetry()
        : this.cislunarStep.cislunar;
      const vehicle = this.lmOrbital ? this.buildLmOrbitalVehicleState() : this.cislunarStep.state;

      this.timeScale = computeContinuousAutoTimeScale({
        activeLeg: "CISLUNAR",
        vehicle,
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
      if (!this.lmOrbit && this.cislunarMode !== "EPO_COAST") this.waitForCmc();
      return;
    }

    if (this.activeLeg === "ASCENT") {
      this.timeScale = Math.min(
        this.ascentLeg!.autoTimeScale(this.operationMode),
        this.stage.maxTimeScale
      );
      return;
    }

    if (this.activeLeg === "RETURN") {
      const { alarmCode } = this.cislunarComputer.readProgramState();
      const phase = this.getEffectiveReturnPhase();
      const reentry =
        this.returnMode === "ATMOSPHERIC_ENTRY" && this.columbia.reentryStep
          ? this.columbia.reentryStep.reentry
          : this.columbia.buildReturnEciReentryTelemetry(
              this.returnMode,
              this.propTree,
              this.returnTeiPlan,
              this.estimateReturnNextEventEtaSec()
            );
      const vehicle = this.getActiveVehicle();
      this.timeScale = computeContinuousAutoTimeScale({
        activeLeg: "RETURN",
        vehicle,
        reentry,
        phase,
        alarmCode,
        returnCoastElapsedSec: this.columbia.returnCoastElapsedSec,
        timeToNextEventSec: this.estimateReturnNextEventEtaSec(),
      });
      if (
        this.isFlownByHand() ||
        (!this.columbia.reentryStep && this.columbia.spsIgnited && !this.keyedBurn?.lit)
      ) {
        this.timeScale = Math.min(this.timeScale, 1);
      }
      if (this.returnMode === "LM_JETTISON" || this.returnMode === "TRANSEARTH_COAST") {
        this.waitForCmc();
      }
      return;
    }

    const { phase, alarmCode } = this.descentComputer.readProgramState();
    this.timeScale = computeContinuousAutoTimeScale({
      activeLeg: "DESCENT",
      vehicle: this.lmVehicle,
      phase,
      alarmCode,
      radarOverloadActive: this.rendezvousRadar.isActive(),
      descentElapsedSec: Math.max(0, this.lmVehicle.missionTimeSec - this.pdiStartTimeSec),
    });
  }

  // -------------------------------------------------------------------------
  // Preset Initializers
  // -------------------------------------------------------------------------

  private initLaunchPreset(launchPreset: LaunchScenarioPreset): void {
    this.activeLeg = "LAUNCH";
    this.isDynamicContinuousCislunar = true;
    this.propTree = { ...createInitialFullPropellantTree() };

    const { stepResult: stepRes, progId } = this.saturnV.resetForPreset({
      launchPreset,
      isFullMission: this.currentPreset === "FULL_MISSION",
      launchCmc: this.columbia.launchCmc,
      controlMode: LAUNCH_TLI_STAGE.defaultControlMode[this.operationMode],
      propTree: this.propTree,
    });
    this.launchCrew.takeOver(stepRes.state.missionTimeSec);
    this.eventRecorder.reset(stepRes.state.positionEnuM);

    this.recordEvent(
      "PHASE",
      "info",
      `Mission Loaded: ${this.currentPreset}`,
      `CMC ${this.columbia.launchCmc.rom.name} initialized in P${progId} (${stepRes.launch.stageName}) at T${stepRes.state.missionTimeSec < 0 ? "" : "+"}${stepRes.state.missionTimeSec.toFixed(1)} s.`
    );
  }

  private initCislunarPreset(cislunarPreset: CislunarScenarioPreset): void {
    this.activeLeg = "CISLUNAR";
    this.isDynamicContinuousCislunar = true;
    this.columbia.resetSwitches(CISLUNAR_LOI_STAGE.defaultControlMode[this.operationMode]);

    const tli = flightPlanPad("TLI");
    this.haveAboard(tli, cislunarCheckpoint(cislunarPreset).missionTimeSec, "KEY_INJECTION");
    this.flightCrew.markInjectionKeyed();
    const stepRes = this.columbia.cislunarPhysics.resetFromExactEciState(
      cislunarCheckpoint(cislunarPreset)
    );
    this.cislunarStep = stepRes;
    this.columbia.cachedPredictedArc =
      this.columbia.cislunarPhysics.predictTrajectory(80).pointsEciM;

    this.propTree = {
      ...createInitialFullPropellantTree(),
      s1cPropKg: 0,
      s2PropKg: 0,
      s4bPropKg: stepRes.cislunar.s4bPropellantKg,
      spsPropKg: stepRes.cislunar.spsPropellantKg,
      smRcsPropKg: stepRes.cislunar.smRcsPropellantKg,
      lmGearDeployFrac: 0,
      lmUndocked: false,
    };

    this.saturnV.loadOrbitCheckpoint(stepRes.state.attitude, {
      missionTimeSec: stepRes.state.missionTimeSec,
      stage: 4,
      positionEciM: stepRes.state.positionEnuM,
      velocityEciMps: stepRes.state.velocityEnuMps,
      injection: { tIgnSec: tli.tIgnSec, deltaVMps: tli.deltaVMps },
      detached: stepRes.cislunar.stackConfig !== "SIVB_STACK",
    });
    this.injectionFlown = stepRes.cislunar.stackConfig !== "SIVB_STACK";
    if (this.injectionFlown || stepRes.cislunar.engineIgnited) this.ground.received.actedOn("TLI");
    this.cislunarCrew.resetDynamic(stepRes.state.missionTimeSec);
    const { progId, phase } = this.cislunarComputer.loadCheckpoint(
      cislunarPreset,
      stepRes.state,
      stepRes.cislunar,
      { tliPad: tli }
    );

    this.cislunarMode = "AGC_TLI_TDE_COAST";
    this.coastBurns =
      stepRes.state.missionTimeSec < FLIGHT_PLAN.mcc2Sec ? ["MCC2", "LOI1"] : ["LOI1"];
    // Behind the Moon by now, with the PAD read up before contact was lost.
    if (cislunarPreset === "LOI_BURN") {
      this.haveAboard(flightPlanPad("LOI1"), stepRes.state.missionTimeSec);
    }

    this.eventRecorder.reset(stepRes.state.positionEnuM);
    this.columbia.resetCislunarObservers({
      phase,
      ignited: stepRes.cislunar.engineIgnited,
      engine: stepRes.cislunar.engineIgnited ? stepRes.cislunar.activeEngine : "NONE",
      stackConfig: stepRes.cislunar.stackConfig,
      dominantBody: stepRes.cislunar.dominantBody,
      losBehindMoon: stepRes.cislunar.losBehindMoon,
      ptcRolling: this.cislunarComputer.isRollingForPtc(),
    });

    this.recordEvent(
      "PHASE",
      "info",
      `Preset Loaded: ${cislunarPreset}`,
      `CMC ${this.cislunarComputer.rom.name} initialized in P${String(progId).padStart(2, "0")} (${stepRes.cislunar.stackConfig}) at T+${stepRes.state.missionTimeSec.toFixed(1)} s.`
    );
    if (cislunarPreset === "LOI_BURN") this.workNextCoastBurn();
    this.startDocking();
  }

  private initLunarOrbitDoiPreset(): void {
    this.activeLeg = "CISLUNAR";
    this.isDynamicContinuousCislunar = true;
    this.columbia.resetSwitches(CISLUNAR_LOI_STAGE.defaultControlMode[this.operationMode]);

    const init = lunarOrbitCheckpoint();
    this.cislunarStep = this.columbia.cislunarPhysics.resetFromExactEciState(init);

    this.propTree = {
      s1cPropKg: 0,
      s2PropKg: 0,
      s4bPropKg: 0,
      spsPropKg: init.spsPropellantKg,
      smRcsPropKg: init.smRcsPropellantKg,
      lmDpsFuelKg: LM5_DPS_FUEL_INITIAL_KG,
      lmDpsOxKg: LM5_DPS_OXIDIZER_INITIAL_KG,
      lmApsPropKg: LM5_APS_PROP_INITIAL_KG,
      lmRcsPropKg: LM5_RCS_PROP_INITIAL_KG,
      lmGearDeployFrac: 0,
      lmUndocked: false,
    };

    this.saturnV.loadOrbitCheckpoint(init.attitude, {
      missionTimeSec: init.missionTimeSec,
      stage: 4,
      positionEciM: init.positionEciM,
      velocityEciMps: init.velocityEciMps,
      detached: true,
    });
    this.cislunarComputer.loadCheckpoint(
      "LOI_BURN",
      this.cislunarStep.state,
      this.cislunarStep.cislunar,
      { inLunarOrbit: true }
    );
    this.cislunarCrew.resetDynamic(this.cislunarStep.state.missionTimeSec);
    this.eventRecorder.reset(this.cislunarStep.state.positionEnuM);

    this.columbia.resetCislunarObservers({
      phase: "LUNAR_ORBIT",
      ignited: false,
      engine: "NONE",
      stackConfig: "CSM_LM_DOCKED",
      dominantBody: "MOON",
      losBehindMoon: this.cislunarStep.cislunar.losBehindMoon,
      ptcRolling: false,
    });

    this.recordEvent(
      "PHASE",
      "info",
      "Preset Loaded: LUNAR_ORBIT_DOI",
      "Apollo 11 in 110 km circular retrograde lunar orbit over Statio Tranquillitatis corridor; initiating LM-5 Eagle undocking."
    );

    this.haveAboard(flightPlanPad("DOI"), this.cislunarStep.state.missionTimeSec);
    // Begin LM-5 Eagle undocking immediately so gear unfolds 0 -> 1 before DOI ignition
    this.beginLmUndocking();
  }

  private initDescentPreset(descentPreset: PoweredDescentPreset): void {
    this.activeLeg = "DESCENT";
    this.descentComputer.resetSwitches(
      POWERED_DESCENT_STAGE.defaultControlMode[this.operationMode]
    );
    const init = createPresetInitialState(descentPreset);
    const elapsedSec = init.missionTimeSec;
    this.pdiStartTimeSec = FLIGHT_PLAN.poweredDescentSec;
    const missionTimeSec = this.pdiStartTimeSec + elapsedSec;
    const vehicle = this.lmPhysics.resetFromExactState({
      ...init,
      missionTimeSec,
      getSec: missionTimeSec,
    });
    this.lmVehicle = vehicle;
    this.columbia.hasLiveCsmCompanion = false;
    this.columbia.cachedCsmCompanionEnu = null;

    this.propTree = {
      s1cPropKg: 0,
      s2PropKg: 0,
      s4bPropKg: 0,
      spsPropKg: 6_800,
      smRcsPropKg: 520,
      lmDpsFuelKg: vehicle.propellant.dpsFuelKg,
      lmDpsOxKg: vehicle.propellant.dpsOxidizerKg,
      lmApsPropKg: LM5_APS_PROP_INITIAL_KG,
      lmRcsPropKg: vehicle.propellant.rcsPropellantKg,
      lmGearDeployFrac: 1.0,
      lmUndocked: true,
    };

    this.rendezvousRadar.reset(elapsedSec);
    this.descentCrew.takeOver(elapsedSec);

    const { progId, phase } = this.descentComputer.loadCheckpoint(
      descentPreset,
      vehicle,
      [0, 0, 0]
    );
    this.descentLog.reset(vehicle, phase);
    this.eventRecorder.reset(vehicle.positionEnuM);
    this.recordEvent(
      "PHASE",
      "info",
      `Preset Loaded: ${descentPreset}`,
      `AGC ${this.descentComputer.rom.name} initialized in P${progId} at alt ${Math.round(vehicle.altitudeM)} m.`
    );
  }

  // -------------------------------------------------------------------------
  // LEG 1: Saturn V Launch -> Exact Zero-Reset Handoff 1
  // -------------------------------------------------------------------------

  private stepLaunchTick(dtSec: number): number {
    return this.saturnV.stepLaunchTick({
      dtSec,
      operationMode: this.operationMode,
      launchCmc: this.columbia.launchCmc,
      propTree: this.propTree,
      advanceAgcTick: (dt) => this.advanceFixedAgcTick(dt),
      stepLaunchCrew: (missionTimeSec, progLampLit) => {
        for (const action of this.launchCrew.step({ missionTimeSec, progLampLit })) {
          this.executeCommand(action, "CREW");
        }
      },
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
      recordPosition: (posEnuM) => this.eventRecorder.recordPosition(posEnuM),
      onParkingOrbitTick: (orbit, totalMassKg) => {
        this.workGroundLoop(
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
    // Exact mathematical EARTH_KSC_ENU -> EARTH_INERTIAL transform (zero propellant/mass reset!)
    const cislunarInit = this.saturnV.computeHandoff1InitialState(this.propTree);
    this.cislunarStep = this.columbia.cislunarPhysics.resetFromExactEciState(cislunarInit);

    // The computer and its platform fly on. Only the wiring around them changes.
    this.cislunarComputer.takeOver(this.columbia.launchCmc.switches);
    const { missionTimeSec } = this.cislunarStep.state;
    this.cislunarCrew.resetDynamic(missionTimeSec);
    this.cislunarCrew.scheduleProcedure({
      id: "epo-p00",
      missionTimeSec: missionTimeSec + 2,
      keys: PARKING_ORBIT_KEYS,
    });

    this.handoffCount += 1;
    this.activeLeg = "CISLUNAR";
    this.cislunarMode = "EPO_COAST";
    // The stick that could steer the Saturn in ascent now belongs to a ship in orbit
    if (this.operationMode === "MANUAL") {
      this.setControlMode(CISLUNAR_LOI_STAGE.defaultControlMode.MANUAL);
    }
    this.epoCoastElapsedSec = 0;
    this.isDynamicContinuousCislunar = true;
    this.coastBurns = ["MCC2", "LOI1"];
    this.columbia.cachedPredictedArc =
      this.columbia.cislunarPhysics.predictTrajectory(80).pointsEciM;

    this.columbia.resetCislunarObservers({
      phase: "EARTH_ORBIT",
      ignited: false,
      engine: "NONE",
      stackConfig: "SIVB_STACK",
      dominantBody: "EARTH",
      losBehindMoon: false,
      ptcRolling: false,
    });

    // Preserve unified mission event log while resetting trajectory history to the new ECI frame
    this.eventRecorder.resetHistoryOnly(this.cislunarStep.state.positionEnuM);
    this.triggerContinuousCallout("EPO_COAST");
    this.recordEvent(
      "STAGE",
      "success",
      "HANDOFF 1 — EARTH PARKING ORBIT (ECI)",
      `Zero-reset KSC ENU -> ECI transform complete (${Math.round(this.propTree.s4bPropKg)} kg S-IVB fuel, ${this.injectionTimeSec === null ? "no TLI target in the LVDC" : `TLI at T+${Math.round(this.injectionTimeSec)} s`}).`
    );
  }

  // -------------------------------------------------------------------------
  // LEG 2: Cislunar (EPO Coast -> TLI -> TD&E -> Coast/MCC-2 -> LOI-1/2 -> Undock -> DOI -> PDI)
  // -------------------------------------------------------------------------

  private computeHighWarpCoastBudget(remaining: number): {
    readonly budgetSec: number;
    readonly maxSubstepSec: number;
  } | null {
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
    const flownByCmc = !this.lmOrbit && this.cislunarMode !== "EPO_COAST";
    if (flownByCmc && this.columbia.isSettling()) return null;

    if (this.cislunarMode === "EPO_COAST") {
      if (this.isCrewBusy() || this.cislunarComputer.readProgramState().progId === 15) return null;
      // Only the LVDC's attitude loop is carried through long steps, not the CMC's
      if (this.getCislunarLvdcAuthority() !== "LVDC_PRIMARY") return null;
      const nextSec = this.nextParkingOrbitEventSec();
      const dist =
        nextSec === null
          ? remaining
          : nextSec - EPO_COAST_EXIT_BEFORE_EVENT_SEC - this.cislunarStep.state.missionTimeSec;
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

      const tNow = this.cislunarStep.state.missionTimeSec;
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
    if (this.lmOrbit && this.descentComputer.readDescentPreparation().inP63) return null;

    if (this.cislunarMode === "LM_ORBIT") {
      return { budgetSec: remaining, maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC };
    }

    if (this.cislunarMode === "DOI_COAST_TO_PDI") {
      if (this.isEagleBusy()) return null;
      const pad = this.crewPads.descent;
      const dist = pad
        ? pad.selectP63Sec - COAST_EXIT_BEFORE_P63_SEC - this.lmOrbitalTimeSec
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
    if (this.lmOrbit) return this.coastLm(this.lmOrbit, hSec);

    const isEpo = this.cislunarMode === "EPO_COAST";
    const isLunarOrb = this.cislunarMode === "LOI2_COAST" || this.cislunarMode === "CIRCULAR_ORBIT";
    // In parking orbit the LVDC goes on holding the attitude, with the same loop as at 40 Hz
    const holding = isEpo
      ? this.saturnV.stepOrbitGuidance(
          hSec,
          this.cislunarStep,
          this.cislunarComputer.switches.input.engineStop,
          this.getCislunarLvdcAuthority()
        ).command
      : null;

    return this.columbia.stepCislunarHighWarpSubstep({
      hSec,
      isEpo,
      isLunarOrb,
      holdTorqueBodyNm: holding?.rcsTorqueCmdBodyNm,
      onAfterPhysics: (result) => {
        if (isEpo) {
          this.epoCoastElapsedSec += hSec;
          this.saturnV.senseOrbit(hSec, result.state);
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
      recordPosition: (posEciM) => this.eventRecorder.recordPosition(posEciM),
    });
  }

  private stepCislunarTick(dtSec: number): number {
    // 1. Scripted Apollo 11 crew operates CMC DSKY in AUTO
    if (this.operationMode === "AUTO") {
      const tCrew = this.lmOrbital ? this.lmOrbitalTimeSec : this.cislunarStep.state.missionTimeSec;
      const seen = {
        missionTimeSec: tCrew,
        progLampLit: this.orbitComputer.isProgLampLit(),
      };
      for (const action of this.cislunarCrew.step(seen)) {
        this.executeCommand(action, "CREW");
      }
      this.flyDocking();
    }

    // 2. Dispatch active Cislunar sub-mode
    if (this.lmOrbit) return this.stepLmOrbitalTick(dtSec);

    // Standard 40 Hz closed-loop LVDC + COLOSSUS-249 stepping
    const isEpoCoast = this.cislunarMode === "EPO_COAST";
    if (isEpoCoast) {
      this.epoCoastElapsedSec += dtSec;
    }
    if (isEpoCoast) this.watchParkingOrbit();
    else if (this.lvdcCountedDown) this.watchForMissedInjection();

    const authority = this.getCislunarLvdcAuthority();
    const { command: lvdcCmd, snapshot: lvdcSnap } = this.saturnV.stepOrbitGuidance(
      dtSec,
      this.cislunarStep,
      this.cislunarComputer.switches.input.engineStop,
      authority
    );

    const mctsAdvanced = this.columbia.stepCislunarTick({
      dtSec,
      authority,
      lvdcCmd,
      lvdcSnap,
      propTree: this.propTree,
      advanceAgcTick: (dt) => this.advanceFixedAgcTick(dt),
      onSenseOrbit: (dt, vehicle) => this.saturnV.senseOrbit(dt, vehicle),
      onObserve: () => this.observeCislunar(),
      recordPosition: (posEciM) => this.eventRecorder.recordPosition(posEciM),
    });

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
      this.columbia.reentryStep === null &&
      [input.pitchRateCmd, input.rollRateCmd, input.yawRateCmd, ...translation].some((c) => c !== 0)
    );
  }

  /** The crew is at the DSKY, or watching the PTC roll build up. */
  private isCrewBusy(): boolean {
    const { missionTimeSec, angularVelocityBodyRadPerSec } = this.cislunarStep.state;
    const typing = this.operationMode === "AUTO" && this.cislunarCrew.isTyping(missionTimeSec);
    const rollRate = angularVelocityBodyRadPerSec[2];
    const startingPtc = this.columbia.isSteering() && this.cislunarComputer.isRollingForPtc();
    return typing || (startingPtc && rollRate < PTC_ESTABLISHED_RAD_S);
  }

  /** Injection time the LVDC is waiting for or flying, or `null` with no target aboard. */
  private get injectionTimeSec(): number | null {
    return this.saturnV.injectionTimeSec;
  }

  /** The crew's PAD entry or the LVDC's ignition, whichever is next, or `null` for neither. */
  private nextParkingOrbitEventSec(): number | null {
    const now = this.cislunarStep.state.missionTimeSec;
    const times = [this.injectionTimeSec ?? NEVER_SEC];
    const keySec = this.flightCrew.nextParkingOrbitKeySec(now, this.tliPlan);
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
    const { missionTimeSec } = this.cislunarStep.state;
    this.flightCrew.stepParkingOrbit(missionTimeSec, this.tliPlan, this.cislunarCrew);

    const tIgnSec = this.injectionTimeSec;
    if (this.cislunarStep.cislunar.engineIgnited) {
      this.cislunarMode = "AGC_TLI_TDE_COAST";
    } else if (tIgnSec !== null && tIgnSec - missionTimeSec <= 10) {
      this.cislunarMode = "AGC_TLI_TDE_COAST";
      this.lvdcCountedDown = true;
      this.triggerContinuousCallout("TLI_GO");
      const onCmc = this.getCislunarLvdcAuthority() === "CMC_BACKUP";
      const cmcReady = this.cislunarComputer.hasInjectionLoaded();
      const who = onCmc
        ? cmcReady
          ? "The CMC has the S-IVB, and P15 will relight it at the time keyed in."
          : "The CMC has the S-IVB, but its P15 has no injection keyed in and will not relight it."
        : `The LVDC will relight the S-IVB at T+${tIgnSec.toFixed(1)} s for ${this.saturnV.getLvdcSnapshot().velocityToGoMps.toFixed(1)} m/s`;
      this.recordEvent(
        onCmc && !cmcReady ? "ALARM" : "PHASE",
        onCmc && !cmcReady ? "warn" : "info",
        "GO FOR TLI — 10-SECOND COUNTDOWN",
        `${who}${onCmc ? "" : ` (${Math.round(this.propTree.s4bPropKg)} kg S-IVB propellant).`}`
      );
    }
    this.watchForMissedInjection();
  }

  /** Say so when the injection time goes by and the S-IVB is still cold. The flight stays in orbit. */
  private watchForMissedInjection(): void {
    if (this.injectionMissed || this.injectionFlown || this.injectionTimeSec !== null) return;
    const { state, cislunar } = this.cislunarStep;
    if (cislunar.engineIgnited || cislunar.stackConfig !== "SIVB_STACK") return;
    const countedDown = this.lvdcCountedDown;
    if (!countedDown && state.missionTimeSec < this.expectedInjectionSec() + TLI_OVERDUE_SEC)
      return;
    this.injectionMissed = true;
    this.lvdcCountedDown = false;
    this.cislunarMode = "EPO_COAST";
    const [cause, detail] = this.whyInjectionWasMissed(countedDown);
    this.recordEvent(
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
    if (this.cislunarComputer.switches.input.engineStop) {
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
  private startDocking(): void {
    const { stackConfig, lmDocked } = this.cislunarStep.cislunar;
    if (this.operationMode !== "AUTO" || !this.injectionFlown || this.lmOrbit) return;
    if (stackConfig === "CSM_LM_DOCKED") return;
    this.dockingPilot.takeOver(
      this.cislunarStep.state.missionTimeSec,
      stackConfig === "SIVB_STACK" ? "ON_SATURN" : lmDocked ? "CAPTURED" : "LOOSE"
    );
  }

  /** What the crew sees through the docking window, and what their hands do about it. */
  private flyDocking(): void {
    if (!this.dockingPilot.flying) return;
    const { lmDocked } = this.cislunarStep.cislunar;
    const bodies = lmDocked ? null : this.columbia.cislunarPhysics.dockingBodies();
    const actions = this.dockingPilot.step({
      missionTimeSec: this.cislunarStep.state.missionTimeSec,
      sight: bodies ? lookThroughDockingSight(...bodies) : null,
      captured: lmDocked,
    });
    for (const action of actions) this.executeCommand(action, "CREW");
  }

  protected override operateSwitch(id: CrewSwitchId): void {
    if (this.activeLeg === "ASCENT") return this.ascentLeg!.operateSwitch(id);
    if (this.activeLeg !== "CISLUNAR" || this.lmOrbit) return;
    this.columbia.throwSwitch(id);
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
    const pad = this.crewPads.pad(burn);
    if (pad) return pad.tIgnSec;
    if (burn === "MCC2") return FLIGHT_PLAN.mcc2Sec;
    if (burn === "MCC5") return FLIGHT_PLAN.mcc5Sec;
    return flightPlanPad(burn).tIgnSec;
  }

  /** When the crew next has something to key in, or `null`. */
  private nextCrewStartSec(): number | null {
    const burn = this.coastBurns[0];
    if (!burn) return null;
    return this.flightCrew.nextCoastBurnKeySec(
      burn,
      this.crewPads.pad(burn),
      this.coastBurnTimeSec(burn)
    );
  }

  /** From the crew keying the torquing angles until they key the burn itself. */
  private isTurningPlatform(): boolean {
    return (
      this.cislunarComputer.isTorquingPlatform() ||
      this.flightCrew.isPlatformTurnedFor(this.coastBurns[0])
    );
  }

  /** The crew turns the platform if the PAD says so, then keys the burn in. The CMC flies it. */
  private workNextCoastBurn(): void {
    const { missionTimeSec } = this.cislunarStep.state;
    const crew = this.activeLeg === "RETURN" ? this.returnCrew : this.cislunarCrew;
    const burn = this.coastBurns[0];
    if (!burn) return;

    const pad = this.crewPads.pad(burn);
    const action = this.flightCrew.stepCoastBurn({
      missionTimeSec,
      burn,
      pad,
      burnTimeSec: this.coastBurnTimeSec(burn),
      keyboard: crew,
    });
    if (action === null) return;

    if (action === "PLATFORM_TURN") {
      this.recordEvent(
        "PHASE",
        "info",
        `${this.operationMode === "AUTO" ? "TURNING" : "TIME TO TURN"} THE PLATFORM FOR ${BURN_NAMES[burn]}`,
        "The burn attitude would be too near gimbal lock at the present alignment."
      );
      return;
    }

    this.coastBurns.shift();
    if (action === "NO_PAD" || !pad) {
      if (!this.crewPads.isNotNeeded(burn)) this.reportMissingPad(burn);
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
  private watchKeyedBurn(burn: NonNullable<typeof this.keyedBurn>): void {
    const { missionTimeSec } = this.cislunarStep.state;
    const { burn: id } = burn.pad;
    if (burn.cutoffSec !== null) {
      if (id === "LOI1") this.checkLunarCapture();
      else if (id === "LOI2") this.enterLunarParkingOrbit();
      else if (missionTimeSec < burn.cutoffSec + BURN_WATCH_SEC) return;
      else if (id === "MCC2") {
        this.flightCrew.schedulePostBurnCoast("MCC2", missionTimeSec, this.cislunarCrew);
      }
    } else {
      if (burn.lit || this.cislunarStep.cislunar.engineIgnited) return;
      if (missionTimeSec < burn.pad.tIgnSec + BURN_WATCH_SEC) return;
      this.reportBurnNotFlown(id);
      this.coastWithout(id);
    }
    this.keyedBurn = null;
  }

  /** Mark the scheduled burn as lit when the SPS ignites. */
  private markScheduledBurnLit(): BurnId | null {
    if (this.keyedBurn) {
      this.keyedBurn.lit = true;
      this.ground.received.actedOn(this.keyedBurn.pad.burn);
      return this.keyedBurn.pad.burn;
    }
    const next = this.coastBurns[0];
    const pad = next ? this.crewPads.pad(next) : null;
    if (!pad) return null;
    this.coastBurns.shift();
    if (pad.burn === "LOI1") this.cislunarMode = "LOI1_AGC";
    else if (pad.burn === "LOI2") this.cislunarMode = "LOI2_AGC";
    this.keyedBurn = { pad, lit: true, cutoffSec: null };
    this.ground.received.actedOn(pad.burn);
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
    const { positionEnuM, velocityEnuMps, missionTimeSec } = this.cislunarStep.state;
    const orbit = computeLunarOrbitElements(positionEnuM, velocityEnuMps, missionTimeSec);
    if (!orbit.isClosedOrbit) {
      this.cislunarMode = "AGC_TLI_TDE_COAST";
      this.recordEvent(
        "ALARM",
        "warn",
        "NOT CAPTURED BY THE MOON",
        "LOI-1 ended without a closed lunar orbit; the spacecraft is leaving the Moon."
      );
      return;
    }
    this.cislunarMode = "LOI2_COAST";
    this.coastBurns = ["LOI2"];
    const { moonAltitudeM, spsPropellantKg } = this.cislunarStep.cislunar;
    this.recordEvent(
      "PHASE",
      "success",
      "LUNAR ORBIT ACHIEVED",
      `Captured into closed lunar orbit at alt ${(moonAltitudeM / 1000).toFixed(1)} km, SPS prop ${Math.round(spsPropellantKg)} kg remaining.`
    );
    this.recordEvent(
      "PHASE",
      "info",
      "COASTING TO LOI-2 PERILUNE",
      `Captured lunar orbit (${Math.round(orbit.periluneAltM / 1000)} x ${Math.round(orbit.apoluneAltM / 1000)} km); coasting to perilune for LOI-2 circularization.`
    );
  }

  private reportBurnNotFlown(burn: BurnId): void {
    this.recordEvent(
      "ALARM",
      "warn",
      `${BURN_NAMES[burn]} NOT FLOWN`,
      "The ignition time passed and the engine did not light for it."
    );
  }

  /** A burn whose PAD never reached the crew is not flown. */
  private reportMissingPad(burn: BurnId): void {
    this.recordEvent(
      "ALARM",
      "warn",
      `${BURN_NAMES[burn]} NOT FLOWN`,
      `The crew has no ${BURN_NAMES[burn]} PAD from Mission Control.`
    );
  }

  /** LOI-2 is done: coast in whatever orbit it left until undocking. */
  private enterLunarParkingOrbit(): void {
    const { positionEnuM, velocityEnuMps, missionTimeSec } = this.cislunarStep.state;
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
    this.recordEvent(
      circular ? "PHASE" : "ALARM",
      circular ? "success" : "warn",
      circular
        ? "CIRCULAR LUNAR ORBIT — STATIO TRANQUILLITATIS PLANE"
        : "LUNAR ORBIT NOT CIRCULARIZED",
      `The orbit after LOI-2 is ${orbit}, retrograde.`
    );
  }

  private checkCircularOrbitUndockingWindow(): void {
    if (!this.doiPlan) {
      const late = this.cislunarStep.state.missionTimeSec > flightPlanPad("DOI").tIgnSec;
      if (late && !this.doiMissed) this.reportMissingPad("DOI");
      this.doiMissed ||= late;
      return;
    }
    const tToUndock = this.estimateTimeToUndockingSec();
    if (tToUndock !== null) {
      this.doiWindowSec =
        this.cislunarStep.state.missionTimeSec + tToUndock + FLIGHT_PLAN.undockBeforeDoiSec;
      if (tToUndock <= 0 && !this.isCrewClearingP40(tToUndock)) this.beginLmUndocking();
    }
  }

  /** In `AUTO` the crew takes a burn still held in P40 out of the CMC before Eagle leaves. */
  private isCrewClearingP40(tToUndockSec: number): boolean {
    const { holding, justScheduled } = this.flightCrew.stepClearP40BeforeUndock({
      missionTimeSec: this.cislunarStep.state.missionTimeSec,
      dskyProg: this.cislunarComputer.readDsky().prog,
      tToUndockSec,
      clearWindowSec: CLEAR_P40_SEC,
      isAuto: this.operationMode === "AUTO",
      keyboard: this.cislunarCrew,
    });
    if (justScheduled) {
      this.recordEvent(
        "ALARM",
        "warn",
        "COLUMBIA'S BURN WILL NOT BE FLOWN",
        "Columbia's P40 was holding a burn. Before undocking the crew puts her CMC back in P00."
      );
    }
    return holding;
  }

  private beginLmUndocking(): void {
    const state = this.cislunarStep.state;
    this.propTree.lmUndocked = true;
    this.propTree.lmGearDeployFrac = 0;
    this.gearDeployElapsedSec = 0;
    this.gearLockedLogged = false;

    // Both keep the place, attitude and velocity they had docked, and Columbia backs away
    const { lmDpsFuelKg, lmDpsOxKg, lmRcsPropKg, spsPropKg, smRcsPropKg } = this.propTree;
    const [columbia, eagle] = undock(
      state,
      computeCislunarMassProperties(
        "CSM_FREE_TDE",
        0,
        spsPropKg,
        smRcsPropKg,
        this.perturbations.cgShiftWithBurn
      ),
      computeLmMassProperties(
        lmDpsFuelKg,
        lmDpsOxKg,
        lmRcsPropKg,
        this.perturbations.cgShiftWithBurn
      )
    );
    this.lmOrbit = new LmOrbitPhysicsEngine(
      {
        missionTimeSec: state.missionTimeSec,
        ...eagle,
        dpsFuelKg: lmDpsFuelKg,
        dpsOxidizerKg: lmDpsOxKg,
        rcsPropellantKg: lmRcsPropKg,
        platform: LM_PLATFORM,
      },
      this.perturbations
    );
    this.keyedBurn = null;
    this.columbia.enterUndockedOrbit(
      columbia,
      state.missionTimeSec,
      (kind, severity, title, detail) => this.recordEvent(kind, severity, title, detail)
    );
    this.descentComputer.resetSwitches(this.defaultControlMode(this.operationMode));
    this.descentComputer.powerUpInOrbit(this.buildLmOrbitalVehicleState());
    this.cislunarMode = "LM_UNDOCKING";
    this.columbia.cachedPredictedArc = predictOrbitalLunarArcEci(
      state.positionEnuM,
      state.velocityEnuMps,
      state.missionTimeSec,
      3_600,
      this.perturbations
    );

    this.triggerContinuousCallout("LM_UNDOCKING");
    this.recordEvent(
      "STAGE",
      "success",
      "LM-5 EAGLE UNDOCKING — COLUMBIA & EAGLE SEPARATE",
      `LM-5 Eagle undocked from CSM-107 Columbia at alt ${(this.cislunarStep.cislunar.moonAltitudeM / 1000).toFixed(1)} km; unfolding landing gear. Eagle's own computer is in control, idling in P00.`
    );
    this.recordEvent(
      "PHASE",
      "info",
      "COLUMBIA HELD BY THE SIMULATOR",
      "The simulator, not a computer or a crew, backs Columbia away at 0.12 m/s and holds her attitude while Eagle is gone. Her own computer runs as in any long coast."
    );
    const { gimbalAnglesRad, gimbalLockWarning } = this.lmOrbit.state.imu;
    if (gimbalLockWarning) {
      this.recordEvent(
        "ALARM",
        "warn",
        "EAGLE UNDOCKED NEAR GIMBAL LOCK",
        `Eagle's platform has its middle gimbal at ${(gimbalAnglesRad[2] * RAD_TO_DEG).toFixed(0)}°, beyond the 70° warning. At 90° it cannot hold its alignment.`
      );
    }
  }

  /** Eagle under its own computer, from undocking to powered descent. */
  private stepLmOrbitalTick(dtSec: number): number {
    const lm = this.lmOrbit;
    if (!lm || this.cislunarMode === "LM_LOST") return 0;

    if (this.cislunarMode === "LM_UNDOCKING") this.unfoldLandingGear(dtSec);
    const pulses = lm.step(dtSec, this.descentComputer.readActuators(), this.perturbations);
    this.propTree.lmDpsFuelKg = lm.state.dpsFuelKg;
    this.propTree.lmDpsOxKg = lm.state.dpsOxidizerKg;
    this.propTree.lmRcsPropKg = lm.state.rcsPropellantKg;
    this.coastColumbia(dtSec);

    this.descentComputer.pushSensors(this.buildLmOrbitalVehicleState(), pulses);
    const uplinkWord = this.ground.eagleUplink.step(dtSec);
    if (uplinkWord !== null) this.descentComputer.receiveUplinkWord(uplinkWord);
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);
    this.observeEagleAlarm();
    this.descentComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(lm.state.positionEciM);

    if (this.cislunarMode === "LM_UNDOCKING") this.keyInDoi();
    else if (this.cislunarMode === "DOI_BURN") this.watchDoi(lm, dtSec);
    else this.watchLmOrbit(dtSec);
    return mctsAdvanced;
  }

  private unfoldLandingGear(dtSec: number): void {
    this.gearDeployElapsedSec += dtSec;
    this.propTree.lmGearDeployFrac = clamp(
      this.gearDeployElapsedSec / LM_GEAR_DEPLOY_DURATION_SEC,
      0,
      1
    );
    if (this.gearLockedLogged || this.propTree.lmGearDeployFrac < 1) return;
    this.gearLockedLogged = true;
    this.triggerContinuousCallout("GEAR_DEPLOYED");
    this.recordEvent(
      "STAGE",
      "success",
      "LANDING GEAR DEPLOYED & LOCKED",
      "All four legs are down and locked."
    );
  }

  /** At the usual time before ignition, the crew keys the DOI PAD into the LGC. */
  private keyInDoi(): void {
    const pad = this.doiPlan;
    if (!pad || !this.flightCrew.stepDoiPrep(this.lmOrbitalTimeSec, pad, this.cislunarCrew)) {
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
    this.recordEvent(
      "PHASE",
      "info",
      `${byCrew ? "KEYING" : "TIME TO KEY"} IN ${name}`,
      `${byCrew ? `The crew is entering the ${name} PAD.` : `The ${name} PAD is yours to enter: see MESSAGES.`} ${whatFollows}`
    );
  }

  /** See DOI through from ignition to cutoff, or give it up if the engine never lights. */
  private watchDoi(lm: LmOrbitPhysicsEngine, dtSec: number): void {
    const burn = this.keyedBurn;
    if (!burn) return;
    const { missionTimeSec, dps } = lm.state;
    if (dps.thrustN > 0) {
      this.doiBurnDurationSec += dtSec;
      if (burn.lit) return;
      burn.lit = true;
      this.ground.received.actedOn("DOI");
      this.doiWindowSec = missionTimeSec;
      this.triggerContinuousCallout("DOI_IGNITION");
      this.recordEvent(
        "PROP",
        "success",
        "DOI IGNITION — LM-5 EAGLE DPS",
        `LGC P40 lit the descent engine at T+${missionTimeSec.toFixed(1)} s.`
      );
      return;
    }
    if (!burn.lit) {
      if (missionTimeSec < burn.pad.tIgnSec + BURN_WATCH_SEC) return;
      this.recordEvent(
        "ALARM",
        "warn",
        "DOI NOT FLOWN",
        "The ignition time passed and the descent engine did not light. Eagle stays in orbit."
      );
      this.keyedBurn = null;
      this.cislunarMode = "LM_ORBIT";
      return;
    }

    this.keyedBurn = null;
    const perilune = this.periluneAhead();
    this.pdiEstimatedTimeSec = perilune.tSec;
    this.cislunarMode = "DOI_COAST_TO_PDI";
    this.refreshLmArc();
    const stopped = this.descentComputer.switches.input.engineStop;
    if (!stopped) this.triggerContinuousCallout("DOI_COAST");
    this.recordEvent(
      "PROP",
      stopped ? "warn" : "success",
      stopped ? "DOI ABORTED — ENGINE STOP" : "DOI CUTOFF — DESCENT TRANSFER ORBIT",
      `LGC P40 cut off after ${this.descentComputer.readOrbitBurn().gainedMps.toFixed(1)} m/s on its accelerometers. Perilune ${perilune.text}, ${Math.round(this.propTree.lmDpsFuelKg + this.propTree.lmDpsOxKg)} kg of descent propellant left.`
    );
  }

  /** Where Eagle's orbit next comes closest to the Moon. */
  private periluneAhead(): { readonly tSec: number; readonly text: string } {
    const { positionEciM, velocityEciMps, missionTimeSec } = this.lmOrbit!.state;
    const { timeToPeriluneSec, lunarPeriluneAltM } = predictCislunarTrajectoryEci(
      positionEciM,
      velocityEciMps,
      missionTimeSec,
      this.perturbations
    );
    return {
      tSec: missionTimeSec + (timeToPeriluneSec ?? LUNAR_REVOLUTION_SEC / 2),
      text: lunarPeriluneAltM === null ? "unknown" : `${(lunarPeriluneAltM / 1000).toFixed(2)} km`,
    };
  }

  /** Coast without running the autopilot, holding attitude. */
  private coastLm(lm: LmOrbitPhysicsEngine, hSec: number): number {
    lm.coast(hSec, this.perturbations);
    this.coastColumbia(hSec);
    let mctsAdvanced = 0;
    this.columbia.coastAgcAccumSec += hSec;
    if (this.columbia.coastAgcAccumSec >= COAST_AGC_MONITOR_INTERVAL_SEC - 1e-9) {
      this.columbia.coastAgcAccumSec = 0;
      this.descentComputer.pushSensors(this.buildLmOrbitalVehicleState(), ZERO_VEC3);
      mctsAdvanced = this.descentComputer.advanceMcts(COAST_AGC_MONITOR_MCTS).mctsAdvanced;
      this.descentComputer.recordTelemetry(mctsAdvanced);
    }
    this.descentComputer.runClockOnly(hSec - (mctsAdvanced * 3) / 256_000);
    this.eventRecorder.recordPosition(lm.state.positionEciM);
    this.observeEagleAlarm();
    this.watchLmOrbit(hSec);
    return mctsAdvanced;
  }

  private coastColumbia(hSec: number): void {
    this.columbia.coastInLunarOrbit(this.lmOrbitalTimeSec - hSec, hSec);
  }

  /** Keep Columbia's computer going, as in any long coast, while the flight is followed from Eagle. */
  private mindColumbia(): void {
    const leg = this.ascentLeg;
    const nowSec = this.getActiveVehicle().missionTimeSec;
    const attitude = leg ? leg.flight.columbia.attitude : this.csmOrbital?.attitude;
    this.columbia.mindComputerWhileUndocked(nowSec, attitude);
  }

  private refreshLmArc(): void {
    const { positionEciM, velocityEciMps, missionTimeSec } = this.lmOrbit!.state;
    const endSec = this.pdiEstimatedTimeSec ?? missionTimeSec + 3_600;
    this.columbia.simTimeSincePredictSec = 0;
    this.columbia.cachedPredictedArc = predictOrbitalLunarArcEci(
      positionEciM,
      velocityEciMps,
      missionTimeSec,
      Math.max(60, endSec - missionTimeSec),
      this.perturbations
    );
  }

  /** The crew or the uplink is putting data into Eagle's computer. */
  private isEagleBusy(): boolean {
    return (
      this.ground.eagleUplink.busy ||
      this.ground.eagleUplinkPending ||
      this.flightCrew.isKeyingDescentPad(this.lmOrbitalTimeSec)
    );
  }

  /** Show an LGC alarm raised in orbit on the panel and in the log. */
  private observeEagleAlarm(): void {
    const { alarmCode, restartCount } = this.descentComputer.syncDisplayAlarms();
    const last = this.eagleAlarm;
    this.eagleAlarm = alarmCode === null ? null : { code: alarmCode, restarts: restartCount };
    if (alarmCode === null) return;
    if (last?.code === alarmCode && last.restarts === restartCount) return;
    const { name, detail } = programAlarmMeaning(alarmCode);
    this.recordEvent(
      "ALARM",
      "critical",
      `PROGRAM ALARM ${formatAlarmCode(alarmCode)}`,
      `${name}. ${detail}`
    );
  }

  /** Why P63 stopped before ignition, from the downlink and the panel. */
  private p63EndReason(): string {
    // The LGC drops the ignition time when it gives up P63, but not when the crew leaves it.
    if (this.descentComputer.readDescentPreparation().hasIgnitionTime) {
      return "The crew left P63 for P00 before ignition.";
    }
    const { alarmCode } = this.descentComputer.readProgramState();
    if (!this.descentComputer.switches.input.engineStop && alarmCode !== null) {
      if (P63_REFUSAL_ALARMS.has(alarmCode)) {
        const { name, detail } = programAlarmMeaning(alarmCode);
        return `The LGC gave up P63 with alarm ${formatAlarmCode(alarmCode)}: ${name}. ${detail}`;
      }
    }
    return "ENGINE STOP ended P63 before ignition.";
  }

  /** Log it when P63 ends before ignition. The crew can still select it again. */
  private watchP63(inP63: boolean): void {
    if (inP63) {
      this.p63Ended = null;
    } else if (this.eagleInP63) {
      this.p63Ended = this.p63EndReason();
      this.recordEvent("ALARM", "warn", "P63 ENDED BEFORE IGNITION", this.p63Ended);
    }
    this.eagleInP63 = inP63;
  }

  /** Watch Eagle's orbit, and follow it into powered descent once P63 is flying. */
  private watchLmOrbit(dtSec: number): void {
    const lm = this.lmOrbit!;
    const { positionEciM, missionTimeSec } = lm.state;
    this.columbia.simTimeSincePredictSec += dtSec;
    if (this.columbia.simTimeSincePredictSec >= 60) this.refreshLmArc();

    const moon = getMoonStateEci(missionTimeSec);
    if (vecNorm(vecSub(positionEciM, moon.positionEciM)) <= MOON_RADIUS) {
      this.cislunarMode = "LM_LOST";
      this.recordEvent("ALARM", "critical", "EAGLE HIT THE MOON", "The orbit met the surface.");
      return;
    }
    // Go by what the LGC is doing, whatever time was keyed in and whatever was expected of it.
    const lgc = this.descentComputer.readDescentPreparation();
    if (lgc.averageG) {
      this.performHandoff2CislunarToDescent(lm);
      return;
    }
    this.watchP63(lgc.inP63);
    if (this.cislunarMode !== "DOI_COAST_TO_PDI") return;

    this.eagleGroundLoop(lm);
    if (lgc.inP63 || this.cislunarMode !== "DOI_COAST_TO_PDI") return;

    const pad = this.crewPads.descent;
    const expectedSec = this.pdiEstimatedTimeSec ?? missionTimeSec;
    const lastChanceSec = (pad?.tIgnSec ?? expectedSec) + BURN_WATCH_SEC;
    if (missionTimeSec < lastChanceSec) return;
    this.giveUpDescent(
      this.p63Ended ??
        (!pad
          ? "No descent PAD reached Eagle."
          : lgc.hasStateVector && lgc.hasLandingSite
            ? "The ignition time passed and P63 was not running."
            : "The LGC has no state vector and landing site from Mission Control, so it cannot run P63.")
    );
  }

  private giveUpDescent(reason: string): void {
    if (this.activeLeg === "CISLUNAR") this.cislunarMode = "LM_ORBIT";
    this.pdiEstimatedTimeSec = null;
    this.recordEvent("ALARM", "warn", "NO POWERED DESCENT", `${reason} Eagle is still in orbit.`);
  }

  /**
   * Follow Eagle on landing-site axes from here on. This changes the axes it is described in and
   * nothing else: the vehicle, its platform and its computer carry on as they were.
   */
  private performHandoff2CislunarToDescent(orbiting: LmOrbitPhysicsEngine): void {
    const lm = this.lmOrbital!;
    const csm = this.csmOrbital!;
    const tCur = this.lmOrbitalTimeSec;
    const moon = getMoonStateEci(tCur);

    const handoff = convertLunarOrbitToLmInitial(
      vecSub(lm.posEci, moon.positionEciM),
      vecSub(lm.velEci, moon.velocityEciMps),
      lm.attitude,
      lm.omegaBody,
      tCur,
      this.propTree,
      {
        getSec: tCur,
        csmStateMci: {
          positionMciM: vecSub(csm.posEci, moon.positionEciM),
          velocityMciMps: vecSub(csm.velEci, moon.velocityEciMps),
          attitudeMci: csm.attitude,
        },
      }
    );

    this.lmVehicle = this.lmPhysics.resetFromExactState({
      ...handoff.lmInitial,
      platform: LM_PLATFORM,
      carried: orbiting.carried,
    });
    const { tIgnSec } = this.descentComputer.readDescentPreparation();
    this.pdiStartTimeSec = tIgnSec;
    this.awaitingPdi = true;
    this.descentGivenUp = false;
    this.columbia.hasLiveCsmCompanion = true;
    this.columbia.cachedCsmCompanionEnu = handoff.csmCompanion;

    const { progId, phase } = this.descentComputer.readProgramState();
    this.rendezvousRadar.reset(0);
    this.descentCrew.takeOver(0);
    this.descentLog.reset(this.lmVehicle, phase);

    this.handoffCount += 1;
    this.activeLeg = "DESCENT";
    this.lmOrbit = null; // From here on Eagle is `lmVehicle`
    this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
    this.activeContinuousCallout = null;
    this.eventRecorder.resetHistoryOnly(this.lmVehicle.positionEnuM);

    this.recordEvent(
      "STAGE",
      "success",
      "HANDOFF 2 — P63 AVERAGE-G",
      `The LGC is in P${progId}, navigating on its accelerometers from the state vector it was sent, with ignition in ${(tIgnSec - tCur).toFixed(1)} s. Alt ${(this.lmVehicle.altitudeM / 1000).toFixed(2)} km, ${(this.lmVehicle.downrangeToTargetM / 1000).toFixed(1)} km East (${Math.round(this.propTree.lmDpsFuelKg + this.propTree.lmDpsOxKg)} kg DPS prop carried). Only the simulator's axes change here.`
    );
  }

  /** Log powered descent ignition, or that it did not happen. */
  private watchPdi(): void {
    if (!this.awaitingPdi) return;
    const { dps, missionTimeSec, altitudeM } = this.lmVehicle;
    if (dps.thrustN > 0) {
      this.awaitingPdi = false;
      this.ground.received.actedOn("DESCENT");
      this.recordEvent(
        "PROP",
        "success",
        "PDI — POWERED DESCENT IGNITION",
        `LGC P63 lit the descent engine at T+${missionTimeSec.toFixed(1)} s, ${(altitudeM / 1000).toFixed(2)} km up.`
      );
      return;
    }
    // P63 stays the program from average-G to ignition, unless it ends early.
    const inP63 = this.descentComputer.readProgramState().progId === 63;
    this.watchP63(inP63);
    if (inP63 || this.p63Ended === null || this.descentGivenUp) return;
    if (missionTimeSec < this.pdiStartTimeSec + BURN_WATCH_SEC) return;
    this.descentGivenUp = true;
    this.giveUpDescent(this.p63Ended);
  }

  private getCislunarLvdcAuthority(): LvdcAuthority {
    if (this.lmOrbital || this.cislunarStep.cislunar.stackConfig !== "SIVB_STACK") {
      return "DETACHED";
    }
    // The CMC can only steer the Saturn while it runs P15.
    const backup =
      this.operationMode === "MANUAL" && this.cislunarComputer.readProgramState().progId === 15;
    return backup ? "CMC_BACKUP" : "LVDC_PRIMARY";
  }

  private observeCislunar(): void {
    this.orbitComputer.syncDisplayAlarms();
    if (this.lmOrbit) return;
    this.columbia.observeCislunarEvents({
      effectivePhase: this.getEffectiveCislunarPhase(),
      isDynamicContinuous: this.isDynamicContinuousCislunar,
      isCircularOrbit: this.cislunarMode === "CIRCULAR_ORBIT",
      keyedBurn: this.keyedBurn,
      markScheduledBurnLit: () => this.markScheduledBurnLit(),
      onActedOnTli: () => this.ground.received.actedOn("TLI"),
      onInjectionComplete: () => {
        this.ground.missionControl.trackInjection(this.columbia.trackSpacecraft());
        this.injectionFlown = true;
        this.startDocking();
      },
      onMcc2Cutoff: (gainedMps) => {
        this.mcc2DeltaVMps = gainedMps;
      },
      triggerCallout: (id) => this.triggerContinuousCallout(id),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
    });
  }

  private getEffectiveCislunarPhase(): GuidancePhase {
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
    const { phase } = this.cislunarComputer.readProgramState();
    const { stackConfig } = this.cislunarStep.cislunar;
    if (stackConfig === "SIVB_STACK") return this.injectionFlown ? "TDE_DOCKING" : "TLI_BURN";
    if (stackConfig === "CSM_FREE_TDE") return "TDE_DOCKING";
    // P30 or P40 left running with nobody working on a burn is a coast like any other.
    const idle = !this.keyedBurn && !this.cislunarStep.cislunar.engineIgnited;
    if (phase === "MCC_BURN" && idle) return "TRANSLUNAR_COAST";
    // P20 left running after the job is done is only holding attitude.
    return phase === "TDE_DOCKING" && !this.dockingPilot.flying ? "TRANSLUNAR_COAST" : phase;
  }

  /** Automatic warp stays where every autopilot pass is run while the CMC steadies the ship. */
  private waitForCmc(): void {
    if (this.columbia.isSettling()) this.timeScale = Math.min(this.timeScale, 8);
  }

  private estimateTimeToNextCislunarEventSec(): number | null {
    if (this.cislunarMode === "EPO_COAST") {
      const nextSec = this.nextParkingOrbitEventSec();
      return nextSec === null
        ? null
        : Math.max(0, nextSec - this.cislunarStep.state.missionTimeSec);
    }
    if (this.cislunarMode === "AGC_TLI_TDE_COAST") {
      if (this.keyedBurn) return 0;
      if (this.isTurningPlatform() || this.isCrewBusy()) return PAD_ENTRY_LEAD_SEC;
      const crewStartSec = this.nextCrewStartSec();
      return crewStartSec === null
        ? null
        : Math.max(0, crewStartSec + PAD_ENTRY_LEAD_SEC - this.cislunarStep.state.missionTimeSec);
    }
    if (this.cislunarMode === "LOI2_COAST") {
      if (this.isTurningPlatform()) return PLATFORM_WATCH_SEC;
      return this.estimateTimeToCrewStartSec() ?? NOTHING_DUE_SEC;
    }
    if (this.cislunarMode === "CIRCULAR_ORBIT") {
      if (!this.doiPlan && (this.doiMissed || this.crewPads.hasAnswer("DOI"))) {
        return NOTHING_DUE_SEC;
      }
      return this.estimateTimeToUndockingSec();
    }
    if (this.cislunarMode === "LM_UNDOCKING" && this.doiPlan && this.gearLockedLogged) {
      return this.doiPlan.tIgnSec - PAD_ENTRY_LEAD_SEC - this.lmOrbitalTimeSec;
    }
    if (this.cislunarMode === "DOI_BURN" && this.keyedBurn) {
      // Kept within the 8x band: the autopilot is flying.
      return clamp(this.timeToDoiSec(this.keyedBurn.pad), 0, PLATFORM_WATCH_SEC);
    }
    if (this.lmOrbit) {
      const { inP63, tIgnSec } = this.descentComputer.readDescentPreparation();
      if (inP63) return Math.max(0, tIgnSec - this.lmOrbitalTimeSec);
    }
    if (this.cislunarMode === "DOI_COAST_TO_PDI" && this.pdiEstimatedTimeSec !== null) {
      if (this.isEagleBusy()) return EAGLE_BUSY_EVENT_SEC;
      const now = this.lmOrbitalTimeSec;
      const pad = this.crewPads.descent;
      const nextSec =
        pad && now < pad.selectP63Sec
          ? pad.selectP63Sec
          : (pad?.tIgnSec ?? this.pdiEstimatedTimeSec);
      return Math.max(0, nextSec - now);
    }
    if (this.cislunarMode === "LM_ORBIT") {
      // A long step stops Eagle turning, so the autopilot has to have done that first.
      const turning = Math.hypot(...this.lmOrbit!.state.angularVelocityBodyRadPerSec);
      return turning > EAGLE_HELD_RAD_S ? PLATFORM_WATCH_SEC : NOTHING_DUE_SEC;
    }
    return null;
  }

  /** Time to DOI's ignition: the PAD's, or in MANUAL the one keyed in, if there is one (s). */
  private timeToDoiSec(pad: ManeuverPad): number {
    const now = this.lmOrbitalTimeSec;
    if (this.operationMode === "AUTO") return pad.tIgnSec - now;
    const keyedSec = this.descentComputer.readPendingBurn()?.tIgnSec ?? null;
    if (keyedSec !== null && now < keyedSec + BURN_WATCH_SEC) return keyedSec - now;
    // Past the PAD's time, somebody is still at the keys.
    return now < pad.tIgnSec ? pad.tIgnSec - now : PLATFORM_WATCH_SEC;
  }

  private estimateTimeToCrewStartSec(): number | null {
    const startSec = this.nextCrewStartSec();
    return startSec === null
      ? null
      : Math.max(0, startSec - this.cislunarStep.state.missionTimeSec);
  }

  private estimateTimeToUndockingSec(): number | null {
    if (!this.doiPlan) return null;
    return (
      this.doiPlan.tIgnSec - FLIGHT_PLAN.undockBeforeDoiSec - this.cislunarStep.state.missionTimeSec
    );
  }

  private triggerContinuousCallout(id: ContinuousMilestoneCalloutId): void {
    const v = this.getActiveVehicle();
    this.activeContinuousCallout = buildContinuousCrewCallout(id, v.missionTimeSec, v.getSec);
  }

  // -------------------------------------------------------------------------
  // LEG 3: Lunar Powered Descent (Block II LGC LUMINARY-099-PERILUNE)
  // -------------------------------------------------------------------------

  private stepDescentTick(dtSec: number): number {
    const descentElapsedSec = Math.max(0, this.lmVehicle.missionTimeSec - this.pdiStartTimeSec);

    if (this.operationMode === "AUTO") {
      const seen = {
        missionTimeSec: descentElapsedSec,
        progLampLit: this.descentComputer.isProgLampLit(),
        onSurface: this.lmVehicle.touchdownStatus.startsWith("LANDED"),
      };
      for (const action of this.descentCrew.step(seen)) {
        this.executeCommand(action, "CREW");
      }
    }

    this.descentComputer.injectCycleSteal(
      this.rendezvousRadar.step(descentElapsedSec, dtSec, this.perturbations.rrSlewAlarm1202)
    );

    const result = this.lmPhysics.step(dtSec, this.descentComputer.readActuators());
    this.lmVehicle = result.state;

    // Continuously synchronize LM propellant tree from actual DPS/RCS burn
    this.propTree.lmDpsFuelKg = result.state.propellant.dpsFuelKg;
    this.propTree.lmDpsOxKg = result.state.propellant.dpsOxidizerKg;
    this.propTree.lmRcsPropKg = result.state.propellant.rcsPropellantKg;

    // Propagate live overhead CSM-107 Columbia companion in 3-body lunar orbit
    this.columbia.coastInLunarOrbitAndUpdateEnuCompanion(this.lmVehicle.missionTimeSec, dtSec);

    this.descentComputer.pushSensors(result.state, result.pipaDeltaPulses);
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);

    this.watchPdi();
    this.observeDescent();
    this.descentComputer.recordTelemetry(mctsAdvanced);
    this.descentLog.recordPosition(result.state);
    this.eventRecorder.recordPosition(result.state.positionEnuM);

    // Seamless DESCENT -> ASCENT continuation after a brief Tranquility Base surface hold
    const { phase } = this.descentComputer.readProgramState();
    if (
      phase === "P68_LANDED" &&
      (this.lmVehicle.touchdownStatus === "LANDED_NOMINAL" ||
        this.lmVehicle.touchdownStatus === "LANDED_HARD") &&
      !this.descentComputer.switches.input.engineStop
    ) {
      this.landedStayElapsedSec += dtSec;
      if (this.landedStayElapsedSec >= LANDED_HOLD_BEFORE_ASCENT_SEC - 1e-9) {
        this.transitionDescentToAscent();
      }
    }

    return mctsAdvanced;
  }

  private observeDescent(): void {
    const program = this.descentComputer.syncDisplayAlarms();
    // By identity, not by count: a full log drops an old event for each new one
    const before = new Set(this.descentLog.getEvents());
    this.descentLog.observe(program, this.lmVehicle);
    for (const evt of this.descentLog.getEvents()) {
      if (before.has(evt)) continue;
      this.eventRecorder.addEvent(
        this.lmVehicle.missionTimeSec,
        evt.kind,
        evt.severity,
        evt.title,
        evt.detail
      );
    }
  }

  // -------------------------------------------------------------------------
  // Snapshot Builders
  // -------------------------------------------------------------------------

  private buildMissionContinuity(vehicle: VehicleState6Dof): MissionContinuityTelemetry {
    const getOffset = vehicle.getSec - vehicle.missionTimeSec;
    return {
      continuousMission:
        this.currentPreset === "FULL_MISSION" || this.currentPreset === "LAUNCH_FULL",
      activeLeg: this.activeLeg,
      missionElapsedSec: vehicle.getSec,
      propellants: { ...this.propTree },
      handoffCount: this.handoffCount,
      tliWindowSec: this.tliPlan ? this.tliPlan.tIgnSec : null,
      mcc2DeltaVMps: this.mcc2DeltaVMps,
      doiWindowSec: this.doiWindowSec,
      ascentWindowSec: this.crewPads.ascent ? this.crewPads.ascent.liftoffSec + getOffset : null,
      teiWindowSec: this.returnTeiPlan ? this.returnTeiPlan.tIgnSec + getOffset : null,
      mccReturnDeltaVMps: this.returnMccDeltaVMps,
      smJettisoned: this.propTree.smJettisoned === true,
    };
  }

  private buildLaunchSnapshot(): ObservatorySnapshot {
    const { phase } = this.columbia.launchCmc.readProgramState();
    const vehicle = this.saturnV.stepResult.state;
    const launch = this.saturnV.stepResult.launch;
    const klumpp = this.columbia.launchCmc.readGuidance(vehicle);
    const dap = this.columbia.launchCmc.readDap();
    const { controlMode, input } = this.columbia.launchCmc.switches;
    const authority = this.saturnV.getLaunchAuthority(this.operationMode);

    const gimbalMaxRad =
      launch.activeStage <= 3 ? SATURN_V_STAGES[launch.activeStage - 1].gimbalMaxRad : 0;
    const autoStick =
      gimbalMaxRad > 0
        ? gimbalEquivalentStick(launch.gimbalPitchRad, launch.gimbalYawRad, gimbalMaxRad, dap.roll)
        : dapEquivalentStick(dap);

    return {
      stage: LAUNCH_TLI_STAGE,
      companionBodies: this.saturnV.stepResult.companionBodies,
      launch,
      lvdc: this.saturnV.getLvdcSnapshot(authority),
      mission: this.buildMissionContinuity(vehicle),
      simTimeSec: vehicle.missionTimeSec,
      paused: this.paused,
      timeScale: this.timeScale,
      autoTimeScale: this.autoTimeScale,
      phase: launch.holdDownReleased ? phase : "PRE_LAUNCH",
      controlMode,
      perturbations: this.perturbations,
      vehicle,
      klumpp,
      dap,
      agc: this.columbia.launchCmc.readSnapshot(),
      crew: {
        operationMode: this.operationMode,
        stick:
          this.operationMode === "AUTO"
            ? autoStick
            : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
        lastKeypress: this.lastKeypress,
      },
      events: this.eventRecorder.getEvents(),
      activeCrewCallout: null,
      trajectoryHistoryEnuM: this.eventRecorder.getTrajectoryHistory(),
      predictedTrajectoryEnuM: this.saturnV.predictedArc,
      perf: { ...this.perf },
    };
  }

  private buildLmOrbitalVehicleState(): VehicleState6Dof {
    const lm = this.lmOrbital!;
    const { mass, dps, rcsJets, imu, slosh } = this.lmOrbit!.state;
    const moon = getMoonStateEci(this.lmOrbitalTimeSec);
    const rRel = vecSub(lm.posEci, moon.positionEciM);
    const vRel = vecSub(lm.velEci, moon.velocityEciMps);
    const moonDist = vecNorm(rRel);
    const moonAlt = moonDist - MOON_RADIUS;
    const uUp = vecNormalize(rRel, [0, 0, 1]);
    const vr = vecDot(vRel, uUp);
    const vh = vecNorm(vecAddScaled(vRel, uUp, -vr));
    const dpsPropTotal = this.propTree.lmDpsFuelKg + this.propTree.lmDpsOxKg;
    const dpsPropInit = LM5_DPS_FUEL_INITIAL_KG + LM5_DPS_OXIDIZER_INITIAL_KG;
    return {
      ...this.cislunarStep.state,
      missionTimeSec: this.lmOrbitalTimeSec,
      getSec: this.lmOrbitalTimeSec,
      positionEnuM: lm.posEci,
      velocityEnuMps: lm.velEci,
      attitude: lm.attitude,
      angularVelocityBodyRadPerSec: lm.omegaBody,
      eulerAnglesRad: quatToEulerZYX(lm.attitude),
      altitudeM: moonAlt,
      verticalSpeedMps: vr,
      horizontalSpeedMps: vh,
      slantRangeToTargetM: moonDist,
      downrangeToTargetM: vecNorm(lm.posEci),
      mass,
      propellant: {
        dpsFuelKg: this.propTree.lmDpsFuelKg,
        dpsOxidizerKg: this.propTree.lmDpsOxKg,
        dpsPropellantTotalKg: dpsPropTotal,
        dpsPropellantInitialKg: dpsPropInit,
        dpsPropellantPct: clamp((dpsPropTotal / dpsPropInit) * 100, 0, 100),
        hoverSecondsRemaining:
          dps.massFlowKgPerSec > 1e-6 ? dpsPropTotal / dps.massFlowKgPerSec : 0,
        rcsPropellantKg: this.propTree.lmRcsPropKg,
        rcsPropellantInitialKg: LM5_RCS_PROP_INITIAL_KG,
        sloshAngleRad: slosh.angleRad,
        lowLevelLight: dpsPropTotal < 400,
      },
      dps,
      rcsJets,
      imu,
    };
  }

  private buildLmOrbitalCislunarTelemetry(): CislunarTelemetry {
    const lm = this.lmOrbital!;
    const moon = getMoonStateEci(this.lmOrbitalTimeSec);
    const rRel = vecSub(lm.posEci, moon.positionEciM);
    const vRel = vecSub(lm.velEci, moon.velocityEciMps);
    const moonDist = vecNorm(rRel);
    const elems = computeLunarOrbitElements(lm.posEci, lm.velEci, this.lmOrbitalTimeSec);
    const earthDist = vecNorm(lm.posEci);
    let dockingRangeM = 0;
    let dockingClosureMps = 0;
    if (this.csmOrbital) {
      const relToCsm = vecSub(this.csmOrbital.posEci, lm.posEci);
      dockingRangeM = vecNorm(relToCsm);
      if (dockingRangeM > 1e-6) {
        const losDir = vecScale(relToCsm, 1 / dockingRangeM);
        dockingClosureMps = vecDot(vecSub(lm.velEci, this.csmOrbital.velEci), losDir);
      }
    }
    return {
      ...this.cislunarStep.cislunar,
      stackConfig: "CSM_FREE_TDE",
      // CSM main propulsion is idle during free-flying LM phases; live LM DPS thrust lives on `vehicle.dps`
      activeEngine: "NONE",
      engineIgnited: false,
      engineThrustN: 0,
      engineIspSec: 0,
      s4bPropellantKg: this.propTree.s4bPropKg,
      spsPropellantKg: this.propTree.spsPropKg,
      smRcsPropellantKg: this.propTree.smRcsPropKg,
      dominantBody: "MOON",
      earthDistanceM: earthDist,
      earthAltitudeM: earthDist - EARTH_RADIUS,
      earthSpeedMps: vecNorm(lm.velEci),
      moonPositionEciM: moon.positionEciM,
      moonVelocityEciMps: moon.velocityEciMps,
      moonDistanceM: moonDist,
      moonAltitudeM: moonDist - MOON_RADIUS,
      moonRelativeSpeedMps: vecNorm(vRel),
      lunarPeriluneAltM: elems.periluneAltM,
      timeToPeriluneSec:
        this.pdiEstimatedTimeSec !== null
          ? Math.max(0, this.pdiEstimatedTimeSec - this.lmOrbitalTimeSec)
          : null,
      losBehindMoon: isOccultedByMoon(lm.posEci, moon.positionEciM),
      lmDocked: false,
      dockingRangeM,
      dockingClosureMps,
      vgoMps: this.cislunarMode === "DOI_BURN" ? this.descentComputer.readOrbitBurn().vgoMps : 0,
      burnDurationSec: this.doiBurnDurationSec,
      ptcRollActive: false,
      coastIntegratorActive: this.cislunarMode === "DOI_COAST_TO_PDI" && this.timeScale > 16,
    };
  }

  private buildCislunarSnapshot(): ObservatorySnapshot {
    const phase = this.getEffectiveCislunarPhase();
    const vehicle = this.lmOrbital ? this.buildLmOrbitalVehicleState() : this.cislunarStep.state;
    const cislunar = this.lmOrbital
      ? this.buildLmOrbitalCislunarTelemetry()
      : this.cislunarStep.cislunar;

    const companionBodies: CompanionBodyState[] =
      this.lmOrbital && this.csmOrbital
        ? [
            {
              id: "csm-columbia",
              label: "CSM-107 Columbia",
              vehicleModel: "CSM_COLUMBIA",
              positionM: this.csmOrbital.posEci,
              velocityMps: this.csmOrbital.velEci,
              attitude: this.csmOrbital.attitude,
              docked: false,
            },
          ]
        : [...this.cislunarStep.companionBodies];

    const computer = this.orbitComputer;
    const klumpp = this.lmOrbit
      ? this.descentComputer.readOrbitGuidance(vehicle, cislunar, LM_PLATFORM)
      : this.cislunarComputer.readGuidance(vehicle, cislunar);
    const dap = computer.readDap();
    const { controlMode, input } = computer.switches;
    const authority = this.getCislunarLvdcAuthority();

    const gimbalMaxRad =
      cislunar.activeEngine === "J2_TLI"
        ? SIVB_TLI_SPEC.gimbalMaxRad
        : cislunar.activeEngine === "SPS"
          ? CSM_SPEC.spsGimbalMaxRad
          : 0;
    const autoStick =
      cislunar.engineIgnited && gimbalMaxRad > 0
        ? gimbalEquivalentStick(
            cislunar.gimbalPitchRad,
            cislunar.gimbalYawRad,
            gimbalMaxRad,
            dap.roll
          )
        : dapEquivalentStick(dap);

    const recentContinuous =
      this.activeContinuousCallout &&
      vehicle.missionTimeSec - this.activeContinuousCallout.missionTimeSec <= 30
        ? this.activeContinuousCallout
        : null;

    return {
      stage: CISLUNAR_LOI_STAGE,
      companionBodies,
      cislunar,
      lvdc: this.saturnV.getLvdcSnapshot(authority),
      mission: this.buildMissionContinuity(vehicle),
      simTimeSec: vehicle.missionTimeSec,
      paused: this.paused,
      timeScale: this.timeScale,
      autoTimeScale: this.autoTimeScale,
      phase,
      controlMode,
      perturbations: this.perturbations,
      vehicle,
      klumpp,
      dap,
      agc: computer.readSnapshot(),
      crew: {
        operationMode: this.operationMode,
        stick:
          this.operationMode === "AUTO" && !this.dockingPilot.flying
            ? autoStick
            : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
        lastKeypress: this.lastKeypress,
      },
      events: this.eventRecorder.getEvents(),
      activeCrewCallout: recentContinuous,
      trajectoryHistoryEnuM: this.eventRecorder.getTrajectoryHistory(),
      predictedTrajectoryEnuM: this.columbia.cachedPredictedArc,
      perf: { ...this.perf },
    };
  }

  private buildDescentSnapshot(): ObservatorySnapshot {
    const { phase } = this.descentComputer.readProgramState();
    const klumpp = this.descentComputer.readGuidance(
      this.lmVehicle,
      this.perturbations.boulderFieldAtLanding
    );
    const vehicle = withTargetRanges(this.lmVehicle, klumpp.lpdTargetEnuM);
    const dap = this.descentComputer.readDap();
    const { controlMode, input } = this.descentComputer.switches;

    return {
      stage: POWERED_DESCENT_STAGE,
      companionBodies: this.columbia.cachedCsmCompanionEnu
        ? [this.columbia.cachedCsmCompanionEnu]
        : [],
      mission: this.buildMissionContinuity(vehicle),
      simTimeSec: vehicle.missionTimeSec,
      paused: this.paused,
      timeScale: this.timeScale,
      autoTimeScale: this.autoTimeScale,
      phase,
      controlMode,
      perturbations: this.perturbations,
      vehicle,
      klumpp,
      dap,
      agc: this.descentComputer.readSnapshot(),
      crew: {
        operationMode: this.operationMode,
        stick:
          this.operationMode === "AUTO"
            ? dapEquivalentStick(dap)
            : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
        lastKeypress: this.lastKeypress,
        engineStopLatched: input.engineStop,
      },
      events: this.eventRecorder.getEvents(),
      activeCrewCallout: null,
      trajectoryHistoryEnuM: this.descentLog.getTrajectory(),
      predictedTrajectoryEnuM: predictTrajectory(vehicle, klumpp),
      perf: { ...this.perf },
    };
  }

  // -------------------------------------------------------------------------
  // LEG 4: Lunar Ascent, Coelliptic Rendezvous & Lunar Orbit Docking
  // -------------------------------------------------------------------------

  private initAscentPreset(preset: AscentScenarioPreset): void {
    this.activeLeg = "ASCENT";
    this.descentComputer.resetSwitches(
      LUNAR_ASCENT_RENDEZVOUS_STAGE.defaultControlMode[this.operationMode]
    );
    const checkpoint = ascentCheckpoint(preset);
    this.propTree = {
      s1cPropKg: 0,
      s2PropKg: 0,
      s4bPropKg: 0,
      spsPropKg: columbiaSpsPropellantKg(),
      smRcsPropKg: 520,
      lmDpsFuelKg: 0,
      lmDpsOxKg: 0,
      lmApsPropKg: checkpoint.apsPropellantKg,
      lmRcsPropKg: checkpoint.rcsPropellantKg,
      lmGearDeployFrac: 1.0,
      lmUndocked: true,
      lmStaged: checkpoint.eagle !== null,
    };
    // Read up before the checkpoint, except where the crew is still waiting for it
    if (preset !== "ASCENT_FULL") {
      if (preset === "ASCENT_LIFTOFF") {
        this.haveAboard(checkpoint.pad, checkpoint.missionTimeSec, "KEY_ASCENT");
      } else {
        this.crewPads.copy(checkpoint.pad);
      }
      this.ground.missionControl.trackAscentReady();
    }
    const start = loadAscentCheckpoint(this.descentComputer, checkpoint);
    const leg = this.beginAscentLeg(start);
    this.eventRecorder.reset(leg.displayPositionM);
    const { progId } = this.descentComputer.readProgramState();
    this.recordEvent(
      "PHASE",
      "info",
      `Preset Loaded: ${preset}`,
      `The LGC is in P${String(progId).padStart(2, "0")} with what it would know by now written into its memory. ${Math.round(leg.apsPropellantKg)} kg of ascent propellant and ${Math.round(leg.rcsPropellantKg)} kg of RCS propellant aboard.`
    );
  }

  private beginAscentLeg(start: AscentLegStart): AscentLeg {
    const { spsPropKg, smRcsPropKg } = this.propTree;
    this.dockedHoldElapsedSec = 0;
    this.ascentLeg = new AscentLeg(start, {
      computer: this.descentComputer,
      uplink: this.ground.eagleUplink,
      perturbations: () => this.perturbations,
      pad: () => this.crewPads.ascent,
      columbiaPropellant: { spsKg: spsPropKg, smRcsKg: smRcsPropKg },
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
      act: (action) => this.executeCommand(action, "CREW"),
    });
    return this.ascentLeg;
  }

  /**
   * `DESCENT -> ASCENT` on the surface: Eagle, her tanks, her computer's memory and Columbia's
   * orbit carry on as they are. The crew idles the computer and waits for Mission Control.
   */
  private transitionDescentToAscent(): void {
    const { missionTimeSec, positionEnuM, attitude } = this.lmVehicle;
    const planned = columbiaAt(missionTimeSec);
    const moon = getMoonStateEci(missionTimeSec);
    // A descent checkpoint has no Columbia of its own; use the planned mission's.
    const columbia =
      this.columbia.hasLiveCsmCompanion && this.csmOrbital
        ? {
            positionEciM: this.csmOrbital.posEci,
            velocityEciMps: this.csmOrbital.velEci,
            attitude: this.csmOrbital.attitude,
          }
        : {
            positionEciM: vecAdd(moon.positionEciM, planned.posMciM),
            velocityEciMps: vecAdd(moon.velocityEciMps, planned.velMciMps),
          };
    const { lmApsPropKg, lmRcsPropKg, lmDpsFuelKg, lmDpsOxKg } = this.propTree;
    this.activeLeg = "ASCENT";
    this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
    this.descentComputer.switches = {
      ...this.descentComputer.switches,
      controlMode: LUNAR_ASCENT_RENDEZVOUS_STAGE.defaultControlMode[this.operationMode],
    };
    this.beginAscentLeg({
      missionTimeSec,
      start: { positionEnuM, attitudeEnu: attitude },
      staged: false,
      descentStageKg: lmDpsFuelKg + lmDpsOxKg,
      apsPropellantKg: lmApsPropKg,
      rcsPropellantKg: lmRcsPropKg,
      columbia,
      situation: "LANDED",
    });
    this.recordEvent(
      "STAGE",
      "success",
      "TRANQUILITY BASE — SURFACE STAY",
      `${Math.round(lmApsPropKg)} kg of ascent propellant and ${Math.round(lmRcsPropKg)} kg of RCS propellant aboard. Mission Control sends the liftoff time, the insertion target and Columbia's state vector about an hour before liftoff.`
    );
  }

  private stepAscentTick(dtSec: number): number {
    const leg = this.ascentLeg!;
    const wasInOrbit = leg.inOrbit;
    const mctsAdvanced = leg.step(dtSec, this.operationMode);
    if (leg.inOrbit && !wasInOrbit) {
      // The display changes to the Moon's inertial axes. Nothing about the flight does.
      this.handoffCount += 1;
      this.eventRecorder.resetHistoryOnly(leg.displayPositionM);
    }
    this.eventRecorder.recordPosition(leg.displayPositionM);
    this.followAscentLeg(dtSec);
    return mctsAdvanced;
  }

  /** The surface stay with only the clocks running. */
  private stepAscentCoast(dtSec: number): void {
    this.ascentLeg!.coast(dtSec);
    this.followAscentLeg(dtSec);
  }

  private followAscentLeg(dtSec: number): void {
    const leg = this.ascentLeg!;
    this.propTree.lmApsPropKg = leg.apsPropellantKg;
    this.propTree.lmRcsPropKg = leg.rcsPropellantKg;
    this.propTree.lmStaged = leg.staged;
    if (leg.lost) return;
    const { positionEciM, velocityEciMps } = leg.flight.columbia;
    const columbia = { tSec: leg.missionTimeSec, posEciM: positionEciM, velEciMps: velocityEciMps };
    const massKg = computeSoloCsmDryMassKg(this.propTree.smRcsPropKg) + this.propTree.spsPropKg;
    const onTheMoon = leg.flight.eagle.state.site !== null;
    this.workGroundLoop(
      leg.docked ? "RENDEZVOUS_COMPLETE" : onTheMoon ? "LUNAR_SURFACE" : null,
      columbia,
      massKg,
      leg.flight.eagle.state.positionEciM
    );
    this.ground.stepColumbiaUplinkStatus(
      leg.missionTimeSec,
      this.descentComputer.readDescentPreparation().hasColumbiaState
    );
    if (leg.flight.eagle.state.aps.ignited || leg.inOrbit) this.ground.received.actedOn("ASCENT");
    if (!leg.docked) return;
    // The crew stays docked until Mission Control has answered about the way home.
    this.dockedHoldElapsedSec += dtSec;
    if (
      this.dockedHoldElapsedSec >= DOCKED_HOLD_BEFORE_RETURN_SEC - 1e-9 &&
      this.crewPads.hasAnswer("TEI")
    ) {
      this.transitionAscentToReturn();
    }
  }

  private buildAscentSnapshot(): ObservatorySnapshot {
    const leg = this.ascentLeg!;
    const vehicle = leg.readVehicle();
    const dap = this.descentComputer.readDap();
    const { controlMode, input } = this.descentComputer.switches;
    return {
      stage: this.stage,
      companionBodies: leg.readCompanions(),
      ascent: leg.readTelemetry(),
      mission: this.buildMissionContinuity(vehicle),
      simTimeSec: vehicle.missionTimeSec,
      paused: this.paused,
      timeScale: this.timeScale,
      autoTimeScale: this.autoTimeScale,
      phase: leg.readPhase(),
      controlMode,
      perturbations: this.perturbations,
      vehicle,
      klumpp: {
        ...this.descentComputer.readGuidance(vehicle, this.perturbations.boulderFieldAtLanding),
        tgoSec: leg.timeToGoSec,
      },
      dap,
      agc: this.descentComputer.readSnapshot(),
      crew: {
        operationMode: this.operationMode,
        // The crew's own hand is on the stick once they dock
        stick:
          this.operationMode === "AUTO" && controlMode === "PGNS_AUTO"
            ? dapEquivalentStick(dap)
            : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
        lastKeypress: this.lastKeypress,
        engineStopLatched: input.engineStop,
      },
      events: this.eventRecorder.getEvents(),
      activeCrewCallout: leg.callout,
      trajectoryHistoryEnuM: this.eventRecorder.getTrajectoryHistory(),
      predictedTrajectoryEnuM: leg.inOrbit ? leg.arc : [vehicle.positionEnuM],
      perf: { ...this.perf },
    };
  }

  // -------------------------------------------------------------------------
  // LEG 5: Trans-Earth Injection (TEI), Transearth Coast, Atmospheric Reentry & Splashdown
  // -------------------------------------------------------------------------

  private resetReturnStateFields(): void {
    this.returnMode = "LM_JETTISON";
    this.returnMccCompleted = false;
    this.returnMccDeltaVMps = null;
    this.returnActiveCallout = null;
    this.flightCrew.resetEntryPrep();
    this.columbia.resetReturnState();
  }

  private initReentryPreset(preset: ReentryScenarioPreset): void {
    this.activeLeg = "RETURN";
    this.resetReturnStateFields();
    this.columbia.resetSwitches(
      TEI_REENTRY_SPLASHDOWN_STAGE.defaultControlMode[this.operationMode]
    );

    const init = returnCheckpoint(preset);
    if (preset === "TEI_FULL") this.haveAboard(flightPlanPad("TEI"), init.missionTimeSec);
    this.columbia.returnTimeSec = init.missionTimeSec;
    this.columbia.returnGetSec = init.missionTimeSec;
    this.columbia.lmJettisoned = init.lmJettisoned;
    this.columbia.smJettisoned = init.smJettisoned;
    this.columbia.cmRcsPropKg = init.cmRcsPropellantKg;

    this.propTree = {
      s1cPropKg: 0,
      s2PropKg: 0,
      s4bPropKg: 0,
      spsPropKg: init.spsPropellantKg,
      smRcsPropKg: init.smRcsPropellantKg,
      lmDpsFuelKg: 0,
      lmDpsOxKg: 0,
      lmApsPropKg: 0,
      lmRcsPropKg: 0,
      lmGearDeployFrac: 1.0,
      lmUndocked: true,
      lmStaged: true,
      smJettisoned: init.smJettisoned,
    };

    if (init.frameId === "EARTH_RECOVERY_ENU") {
      this.returnMode = "ATMOSPHERIC_ENTRY";
      this.returnMccCompleted = true;
      this.columbia.reentryPhysics.reset(
        {
          missionTimeSec: init.missionTimeSec,
          getSec: init.missionTimeSec,
          positionEnuM: init.positionM,
          velocityEnuMps: init.velocityMps,
          attitude: init.attitude,
          angularVelocityBodyRadPerSec: ZERO_VEC3,
          cmRcsPropellantKg: init.cmRcsPropellantKg,
          spsPropellantKg: 0,
        },
        this.perturbations
      );
      const progId = preset === "CHUTES_SPLASHDOWN" ? 67 : 63;
      const inertial = this.columbia.reentryPhysics.getInertialState();
      const state = {
        tSec: init.missionTimeSec,
        posEciM: inertial.positionEciM,
        velEciMps: inertial.velocityEciMps,
      };
      const across = vecNormalize(vecCross(state.posEciM, state.velEciMps));
      const platform = torquePlatform(
        CISLUNAR_CMC_REFSMMAT,
        torqueToYAxis(CISLUNAR_CMC_REFSMMAT, across)
      );
      this.columbia.followCapsule(this.columbia.reentryPhysics.step(0, { platform }));
      this.cislunarComputer.loadReturnCheckpoint({
        vehicle: this.columbia.buildReturnEciVehicleState(this.propTree),
        cislunar: this.columbia.buildReturnEciCislunarTelemetry(this.propTree, this.timeScale),
        platform,
        progId,
      });
      this.mctResidual -= this.cislunarComputer.uplinkState(stateUplink(state, platform));
      this.flightCrew.markEntryDone();
      this.columbia.returnEntryProgId = progId;
      this.columbia.returnCachedArc = predictReturnEntryArc(init.positionM, false);

      const isChutes = preset === "CHUTES_SPLASHDOWN";
      this.returnCrew.resetDynamic(init.missionTimeSec);
      this.eventRecorder.reset(init.positionM);
      if (!isChutes) {
        this.triggerReturnCallout("ENTRY_INTERFACE", init.missionTimeSec, init.missionTimeSec);
      }
      this.recordEvent(
        "PHASE",
        "info",
        `Preset Loaded: ${preset}`,
        isChutes
          ? "CM-107 Columbia descending subsonically at 8.5 km over the Pacific Recovery Zone — ready for drogue and Ringsail main parachutes."
          : `CM-107 Columbia at Earth Entry Interface (121.92 km, Mach 36, -6.48 deg). The CMC flies the entry from its own navigation.`
      );
      return;
    }

    // ECI presets: TEI_FULL, TRANSEARTH_COAST, SM_JETTISON
    this.columbia.returnCsm = {
      posEci: init.positionM,
      velEci: init.velocityMps,
      attitude: init.attitude,
      omegaBody: ZERO_VEC3,
    };

    if (preset === "TEI_FULL") {
      this.returnMode = "LM_JETTISON";
      this.coastBurns = ["TEI"];
      const fwd = quatRotateVec(init.attitude, [0, 0, 1]);
      this.columbia.returnCompanion = {
        posEci: vecAddScaled(init.positionM, fwd, 7.9),
        velEci: [...init.velocityMps] as Vec3,
        attitude: buildCislunarAttitude(vecScale(fwd, -1), LUNAR_EQUATOR_FRAME.basisZ),
        omegaBody: ZERO_VEC3,
      };
      this.columbia.returnCompanionKind = "LM_ASCENT";
      this.columbia.returnCachedArc = predictReturnEciArc(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        this.perturbations,
        true
      );
    } else if (preset === "TRANSEARTH_COAST") {
      this.returnMode = "TRANSEARTH_COAST";
      this.columbia.returnPredEi = predictEntryInterfaceEci(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        84 * 3600,
        this.perturbations
      );
      this.coastBurns = ["MCC5"];
      this.columbia.returnCachedArc = predictReturnEciArc(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        this.perturbations,
        false
      );
    } else {
      // SM_JETTISON
      this.returnMode = "SM_JETTISON";
      this.returnMccCompleted = true;
      this.columbia.returnPredEi = predictEntryInterfaceEci(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        12 * 3600,
        this.perturbations
      );
      this.columbia.returnCachedArc = predictReturnEciArc(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        this.perturbations,
        false
      );
    }

    this.columbia.flyReturnCsmFrom(this.columbia.returnCsm, this.propTree);
    const veh = this.columbia.buildReturnEciVehicleState(this.propTree);
    const cis = this.columbia.buildReturnEciCislunarTelemetry(this.propTree, this.timeScale);
    const earthDistanceKm = Math.round(cis.earthDistanceM / 1_000);

    if (preset === "SM_JETTISON") {
      const plan = planEntry(this.columbia.trackReturnCsm(), CISLUNAR_CMC_REFSMMAT);
      if (!plan) throw new Error("The SM_JETTISON checkpoint does not reach the atmosphere");
      this.columbia.returnCsm = { ...this.columbia.returnCsm!, attitude: plan.separationAttitude };
      this.columbia.flyReturnCsmFrom(this.columbia.returnCsm, this.propTree);
      this.haveAboard(plan.pad, init.missionTimeSec, "TURN_PLATFORM", "KEY_ENTRY");
      this.cislunarComputer.loadReturnCheckpoint({
        vehicle: this.columbia.buildReturnEciVehicleState(this.propTree),
        cislunar: cis,
        platform: plan.platform,
        progId: 61,
        keyedGimbalDeg: plan.pad.gimbalDeg,
      });
      this.mctResidual -= this.cislunarComputer.uplinkState(plan.uplink);
      this.flightCrew.resetEntryPrep("P62");
    } else {
      this.cislunarComputer.resetWithReturnUplink(
        veh,
        cis,
        preset === "TRANSEARTH_COAST" ? CISLUNAR_SUBPHASE.COAST : CISLUNAR_SUBPHASE.LUNAR_ORBIT
      );
    }
    const countdownSec = this.estimateReturnNextEventEtaSec() ?? 0;

    this.returnCrew.resetDynamic(init.missionTimeSec);

    this.eventRecorder.reset(init.positionM);
    this.recordEvent(
      "PHASE",
      "info",
      `Preset Loaded: ${preset}`,
      preset === "TEI_FULL"
        ? `CSM-107 Columbia in 110 km retrograde lunar orbit (${Math.round(this.propTree.spsPropKg)} kg SPS prop); LM jettison & far-side TEI ignition in ${Math.round(countdownSec)} s.`
        : preset === "TRANSEARTH_COAST"
          ? `CSM-107 Columbia 15 hours into Transearth Coast (${earthDistanceKm} km from Earth); MCC-5 return trim pending.`
          : "CSM-107 Columbia approaching Earth Entry Interface (EI - 15 min) — preparing P62 Service Module jettison."
    );
  }

  /**
   * Seamless zero-reset `ASCENT -> RETURN` handoff from `DOCKED_LUNAR_ORBIT`:
   * transforms Columbia's exact live MCI state into `EARTH_INERTIAL` (`posEci = moonPos + csmPosMci`,
   * `velEci = moonVel + csmVelMci`), carries exact remaining `spsPropKg` & `smRcsPropKg`, continuous
   * `GET`, and `moonPlane`, increments `handoffCount`, carries on with the CMC as it has been running
   * since before undocking, jettisons empty LM-5 Ascent Stage, and solves the exact far-side TEI window!
   */
  private transitionAscentToReturn(): void {
    const { flight, missionTimeSec: tCur } = this.ascentLeg!;
    const getCur = tCur;
    const { positionEciM: csmPosEci, velocityEciMps: csmVelEci, attitude } = flight.columbia;
    const [, eagle] = flight.dockingBodies();

    const teiPlan = this.crewPads.pad("TEI");

    this.resetReturnStateFields();
    this.activeLeg = "RETURN";
    this.returnMode = "LM_JETTISON";
    this.columbia.returnTimeSec = tCur;
    this.columbia.returnGetSec = getCur;
    this.columbia.lmJettisoned = false;
    this.columbia.smJettisoned = false;
    this.propTree.smJettisoned = false;
    this.columbia.cmRcsPropKg = CM_REENTRY_SPEC.cmRcsPropellantKg;

    this.columbia.returnCsm = {
      posEci: csmPosEci,
      velEci: csmVelEci,
      attitude,
      omegaBody: ZERO_VEC3,
    };
    this.columbia.returnCompanion = {
      posEci: eagle.originM,
      velEci: csmVelEci,
      attitude: eagle.attitude,
      omegaBody: ZERO_VEC3,
    };
    this.columbia.returnCompanionKind = "LM_ASCENT";

    this.columbia.returnCachedArc = predictReturnEciArc(
      csmPosEci,
      csmVelEci,
      tCur,
      this.perturbations,
      true
    );

    this.handoffCount += 1;

    this.coastBurns = ["TEI"];
    this.columbia.flyReturnCsmFrom(this.columbia.returnCsm, this.propTree);
    const flewHere = this.columbia.columbiaRanToSec !== null;
    if (flewHere) this.columbia.runComputerWhileUndocked(tCur, attitude);
    this.columbia.columbiaRanToSec = null;
    this.columbia.resetSwitches(
      TEI_REENTRY_SPLASHDOWN_STAGE.defaultControlMode[this.operationMode]
    );
    if (flewHere) {
      this.cislunarComputer.takeOver(this.cislunarComputer.switches);
    } else {
      // A preset that began with Eagle already alone has no computer for Columbia yet
      this.cislunarComputer.resetWithReturnUplink(
        this.columbia.buildReturnEciVehicleState(this.propTree),
        this.columbia.buildReturnEciCislunarTelemetry(this.propTree, this.timeScale),
        CISLUNAR_SUBPHASE.LUNAR_ORBIT
      );
    }
    this.returnCrew.resetDynamic(tCur);

    this.eventRecorder.resetHistoryOnly(csmPosEci);
    this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
    this.recordEvent(
      "STAGE",
      "success",
      "HANDOFF — MCI -> ECI RETURN & TEI PREP",
      `Zero-reset MCI -> ECI handoff complete (${Math.round(this.propTree.spsPropKg)} kg SPS prop carried). ${teiPlan ? `TEI is ${teiPlan.deltaVMps.toFixed(1)} m/s in ${Math.round(teiPlan.tIgnSec - tCur)} s.` : "The crew has no TEI PAD."}`
    );
  }

  private computeReturnHighWarpCoastBudget(remaining: number): {
    readonly budgetSec: number;
    readonly maxSubstepSec: number;
  } | null {
    if (this.timeScale <= 16 || this.isFlownByHand() || this.columbia.spsIgnited) return null;
    if (!this.returnCsm) return null;
    if (this.columbia.returnCoastElapsedSec < 8.0) return null;

    if (
      this.keyedBurn ||
      this.isReturnCrewTyping() ||
      this.columbia.isSettling() ||
      this.isTurningPlatform()
    ) {
      return null;
    }
    const pending = this.cislunarComputer.readPendingBurn();
    if (
      pending?.armed &&
      pending.tIgnSec !== null &&
      pending.tIgnSec + BURN_WATCH_SEC > this.columbia.returnTimeSec
    ) {
      const waitSec = pending.tIgnSec - PAD_ENTRY_LEAD_SEC - this.columbia.returnTimeSec;
      if (waitSec <= 1e-6) return null;
      remaining = Math.min(remaining, waitSec);
    }
    const crewStartSec = this.nextCrewStartSec();
    const beforeCrew =
      crewStartSec === null
        ? remaining
        : crewStartSec - COAST_EXIT_BEFORE_CREW_SEC - this.columbia.returnTimeSec;
    if (beforeCrew <= 1e-6) return null;

    if (this.returnMode === "LM_JETTISON" && this.columbia.lmJettisoned) {
      return {
        budgetSec: Math.min(remaining, beforeCrew),
        maxSubstepSec: RETURN_HIGH_WARP_ORBIT_SUBSTEP_SEC,
      };
    }

    if (this.returnMode === "TRANSEARTH_COAST") {
      if (vecNorm(this.returnCsm.posEci) <= EARTH_RADIUS + 2_500_000) return null;
      let maxBeforeEvent = Math.min(remaining, beforeCrew);
      const entryStepSec = this.nextEntryStepSec();
      if (entryStepSec !== null) {
        const beforeStep = entryStepSec - COAST_EXIT_BEFORE_CREW_SEC - this.columbia.returnTimeSec;
        if (beforeStep <= 1e-6) return null;
        maxBeforeEvent = Math.min(maxBeforeEvent, beforeStep);
      }

      const rE = vecNorm(this.returnCsm.posEci);
      const rM = vecNorm(
        vecSub(this.returnCsm.posEci, getMoonStateEci(this.columbia.returnTimeSec).positionEciM)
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
    return this.operationMode === "AUTO" && this.returnCrew.isTyping(this.columbia.returnTimeSec);
  }

  private stepReturnHighWarpSubstep(hSec: number): number {
    return this.columbia.stepReturnHighWarpSubstep({
      hSec,
      returnMode: this.returnMode,
      propTree: this.propTree,
      onGroundLoop: () => this.returnGroundLoop(),
      recordPosition: (posEciM) => this.eventRecorder.recordPosition(posEciM),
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
    const seen = {
      missionTimeSec: this.columbia.returnTimeSec,
      progLampLit: this.cislunarComputer.isProgLampLit(),
    };
    for (const action of this.returnCrew.step(seen)) this.executeCommand(action, "CREW");
  }

  private stepReturnEciTick(dtSec: number): number {
    return this.columbia.stepReturnEciTick({
      dtSec,
      getReturnMode: () => this.returnMode,
      propTree: this.propTree,
      advanceAgcTick: (dt) => this.advanceFixedAgcTick(dt),
      onGroundLoop: () => this.returnGroundLoop(),
      onWorkCrew: () => this.workReturnCrew(),
      onObserveEngineAndBurns: () => {
        this.observeReturnEngine();
        this.workReturnBurns();
      },
      onProgram67: () =>
        this.flightCrew.scheduleEntryMonitor("N67", this.columbia.returnTimeSec, this.returnCrew),
      onAutoSeparateAtEi: (detail) => this.separateServiceModule(detail),
      onEntryInterfaceReached: () => this.performHandoffEntryInterface(),
      triggerCallout: (id, missionTimeSec, getSec) =>
        this.triggerReturnCallout(id, missionTimeSec, getSec),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
      recordPosition: (posM) => this.eventRecorder.recordPosition(posM),
    });
  }

  /** Report the engine lighting and cutting off, whoever keyed the burn. */
  private observeReturnEngine(): void {
    const { engineIgnited } = this.cislunarStep.cislunar;
    if (engineIgnited === this.columbia.prevCislunarIgnited) return;
    this.columbia.prevCislunarIgnited = engineIgnited;

    if (engineIgnited) {
      const burn = this.markScheduledBurnLit();
      if (!burn) {
        this.recordEvent(
          "PROP",
          "info",
          "SPS IGNITION — AJ10-137",
          `CMC P40 lit the engine with ${Math.round(this.propTree.spsPropKg)} kg of SPS propellant aboard.`
        );
        return;
      }
      const leavingMoon = burn === "TEI";
      this.returnMode = leavingMoon ? "TEI_BURN" : "MCC_RETURN_BURN";
      if (leavingMoon) {
        this.triggerReturnCallout(
          "TEI_IGNITION",
          this.columbia.returnTimeSec,
          this.columbia.returnGetSec
        );
      }
      this.recordEvent(
        "PROP",
        "success",
        `${leavingMoon ? "TEI" : "MCC-5"} IGNITION — AJ10-137 SPS`,
        `CMC P40 lit the engine with ${Math.round(this.propTree.spsPropKg)} kg of SPS propellant aboard.`
      );
      return;
    }

    if (!this.keyedBurn?.lit) {
      this.recordEvent(
        "PROP",
        "info",
        "SPS CUTOFF",
        `The engine stopped after ${this.cislunarComputer.readAccumulatedDeltaVMps().toFixed(1)} m/s on the CMC's accelerometers.`
      );
      this.columbia.refreshReturnPrediction(this.returnMode === "LM_JETTISON");
      return;
    }
    this.keyedBurn = null;
    if (this.returnMode === "TEI_BURN") this.finishTransearthInjection();
    else this.finishReturnMidcourse(true);
  }

  private finishTransearthInjection(): void {
    const { positionEnuM, velocityEnuMps, missionTimeSec } = this.cislunarStep.state;
    const gained = `CMC P40 cut off after ${this.cislunarComputer.readAccumulatedDeltaVMps().toFixed(1)} m/s on its accelerometers (${Math.round(this.propTree.spsPropKg)} kg SPS prop remaining).`;
    this.columbia.returnCoastElapsedSec = 0;
    const stuck = computeLunarOrbitElements(
      positionEnuM,
      velocityEnuMps,
      missionTimeSec
    ).isClosedOrbit;
    this.flightCrew.schedulePostBurnCoast(
      stuck ? "TEI_STUCK" : "TEI_COAST",
      this.columbia.returnTimeSec,
      this.returnCrew
    );
    this.triggerReturnCallout(
      "TEI_CUTOFF",
      this.columbia.returnTimeSec,
      this.columbia.returnGetSec
    );

    if (stuck) {
      this.returnMode = "LM_JETTISON";
      this.columbia.refreshReturnPrediction(true);
      this.recordEvent(
        "ALARM",
        "warn",
        "TEI CUTOFF — STILL IN LUNAR ORBIT",
        `${gained} Too little to leave the Moon.`
      );
      return;
    }
    this.columbia.returnCompanion = null;
    this.columbia.returnCompanionKind = null;
    this.returnMode = "TRANSEARTH_COAST";
    this.coastBurns = ["MCC5"];
    this.columbia.refreshReturnPrediction(false);
    this.recordEvent(
      "PROP",
      "success",
      "TEI CUTOFF — TRANSEARTH COAST INITIATED",
      `${gained} ${this.describeEntryAngle()}`
    );
  }

  private describeEntryAngle(): string {
    const gammaDeg = this.columbia.returnPredEi?.entryGammaDeg;
    return gammaDeg === null || gammaDeg === undefined
      ? "This path does not reach the Earth's atmosphere."
      : `Predicted entry angle ${gammaDeg.toFixed(2)} deg.`;
  }

  /** The midcourse correction is over, flown or not: coast on to entry. */
  private finishReturnMidcourse(flown: boolean): void {
    this.returnMode = "TRANSEARTH_COAST";
    this.columbia.returnCoastElapsedSec = 0;
    this.returnMccCompleted = true;
    this.columbia.refreshReturnPrediction(false);
    this.flightCrew.schedulePostBurnCoast("MCC5", this.columbia.returnTimeSec, this.returnCrew);
    if (flown) {
      this.returnMccDeltaVMps = this.cislunarComputer.readAccumulatedDeltaVMps();
      this.triggerReturnCallout(
        "MCC_RETURN",
        this.columbia.returnTimeSec,
        this.columbia.returnGetSec
      );
    }
    this.recordEvent(
      flown ? "PROP" : "PHASE",
      flown ? "success" : "info",
      flown ? "MCC-5 COMPLETE" : "CONTINUING WITHOUT MCC-5",
      `${flown ? `CMC P40 cut off after ${this.returnMccDeltaVMps!.toFixed(2)} m/s on its accelerometers. ` : ""}${this.describeEntryAngle()}`
    );
  }

  /** When the crew takes the next step towards entry, or `null` if there is none. */
  private nextEntryStepSec(): number | null {
    return this.flightCrew.nextEntryStepSec(
      this.returnMccCompleted,
      this.crewPads.entryPad(),
      FLIGHT_PLAN.entryInterfaceSec - SEPARATION_BEFORE_ENTRY_SEC
    );
  }

  private workReturnBurns(): void {
    if (this.keyedBurn) {
      const { pad, lit } = this.keyedBurn;
      if (lit || this.columbia.spsIgnited) return;
      if (this.columbia.returnTimeSec < pad.tIgnSec + BURN_WATCH_SEC) return;
      this.keyedBurn = null;
      this.reportBurnNotFlown(pad.burn);
      if (pad.burn === "TEI") this.returnMode = "LM_JETTISON";
      else this.finishReturnMidcourse(false);
      return;
    }
    if (this.columbia.spsIgnited) return;
    const due = this.coastBurns[0];
    const isDueNow = due === "MCC5" || due === "TEI";
    if (this.operationMode === "AUTO" && (this.columbia.lmJettisoned || !this.returnCompanion)) {
      if (isDueNow && this.columbia.returnTimeSec >= this.coastBurnTimeSec(due) + BURN_WATCH_SEC) {
        this.dropReturnBurn(due);
        return;
      }
      this.workNextCoastBurn();
    } else if (
      this.operationMode === "MANUAL" &&
      isDueNow &&
      this.columbia.returnTimeSec >= this.coastBurnTimeSec(due) + BURN_WATCH_SEC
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
    const pad = this.crewPads.entryPad();
    const action = this.flightCrew.stepEntryPrep({
      missionTimeSec: this.columbia.returnTimeSec,
      mccCompleted: this.returnMccCompleted,
      pad,
      plannedSeparationSec: FLIGHT_PLAN.entryInterfaceSec - SEPARATION_BEFORE_ENTRY_SEC,
      keyboard: this.returnCrew,
    });
    if (action === "NO_PAD") {
      this.recordEvent(
        "ALARM",
        "warn",
        "NO ENTRY PAD",
        "No entry PAD reached the crew. They will separate at the flight-plan time."
      );
    } else if (action === "PLATFORM_TURN") {
      this.recordEvent(
        "PHASE",
        "info",
        "TURNING THE PLATFORM FOR ENTRY",
        "Its Y axis goes square to the trajectory, clear of gimbal lock at every bank angle."
      );
    } else if (action === "P62") {
      this.returnMode = "SM_JETTISON";
      this.recordEvent(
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
  private throwSeparationSwitch(by: CrewKeypress["by"]): void {
    if (this.activeLeg !== "RETURN" || this.columbia.smJettisoned) return;
    const altitudeM = vecNorm(this.returnCsm!.posEci) - EARTH_RADIUS;
    const coasting = this.returnMode === "TRANSEARTH_COAST" || this.returnMode === "SM_JETTISON";
    if (!coasting || altitudeM > CAPSULE_MAX_ALTITUDE_M) {
      this.recordEvent(
        "ALARM",
        "warn",
        "CM/SM SEP SWITCHES GUARDED",
        `The capsule cannot last on its own yet: separate below ${CAPSULE_MAX_ALTITUDE_M / 1_000} km on the way in.`
      );
      return;
    }
    this.separateServiceModule(
      `${by === "CREW" ? "The crew" : "You"} threw the CM/SM SEP switches. ${this.columbia.describeEntryPilot()}`
    );
  }

  /** Cut the modules apart. The capsule keeps the exact motion the ship had. */
  private separateServiceModule(detail: string): void {
    this.ground.received.actedOn("ENTRY_PAD");
    this.returnMode = "SM_JETTISON";
    this.flightCrew.markEntryDone();
    this.columbia.separateServiceModule({
      detail,
      propTree: this.propTree,
      triggerCallout: (id, missionTimeSec, getSec) =>
        this.triggerReturnCallout(id, missionTimeSec, getSec),
      recordEvent: (kind, severity, title, detailStr) =>
        this.recordEvent(kind, severity, title, detailStr),
    });
    this.flightCrew.scheduleEntryMonitor("N64", this.columbia.returnTimeSec, this.returnCrew);
  }

  /**
   * At 400,000 ft the display goes over from inertial axes to the recovery frame at the ship. The
   * capsule, its computer and its clock carry on untouched.
   */
  private performHandoffEntryInterface(): void {
    this.returnMode = "ATMOSPHERIC_ENTRY";
    this.handoffCount += 1;
    this.timeScale = clamp(this.timeScale, 0.1, RETURN_ENTRY_STAGE.maxTimeScale);
    this.columbia.performEntryInterfaceHandoff({
      resetHistoryOnly: (posEnuM) => this.eventRecorder.resetHistoryOnly(posEnuM),
      triggerCallout: (id, missionTimeSec, getSec) =>
        this.triggerReturnCallout(id, missionTimeSec, getSec),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
    });
  }

  private stepReturnEntryTick(dtSec: number): number {
    this.workReturnCrew();
    const mctsAdvanced = this.columbia.stepCapsuleTick({
      dtSec,
      isAtmosphericEntry: true,
      advanceAgcTick: (dt) => this.advanceFixedAgcTick(dt),
      recordPosition: (posM) => this.eventRecorder.recordPosition(posM),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
      onProgram67: () =>
        this.flightCrew.scheduleEntryMonitor("N67", this.columbia.returnTimeSec, this.returnCrew),
    });
    this.columbia.observeAtmosphericEntry(
      dtSec,
      (id, missionTimeSec, getSec) => this.triggerReturnCallout(id, missionTimeSec, getSec),
      (kind, severity, title, detail) => this.recordEvent(kind, severity, title, detail)
    );
    return mctsAdvanced;
  }

  private triggerReturnCallout(
    id: ReentryMilestoneCalloutId,
    missionTimeSec: number,
    getSec: number
  ): void {
    this.returnActiveCallout = buildReentryCrewCallout(id, missionTimeSec, getSec);
  }

  private getEffectiveReturnPhase(): ReentryPhase {
    if (this.returnMode === "ATMOSPHERIC_ENTRY" && this.columbia.reentryStep) {
      return this.columbia.reentryStep.phase;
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

  private estimateReturnNextEventEtaSec(): number | null {
    const sinceNow = (tSec: number) => Math.max(0, tSec - this.columbia.returnTimeSec);
    const burning = this.returnMode === "TEI_BURN" || this.returnMode === "MCC_RETURN_BURN";
    if (burning || this.columbia.spsIgnited) {
      if (!this.columbia.spsIgnited && this.keyedBurn && !this.keyedBurn.lit)
        return sinceNow(this.keyedBurn.pad.tIgnSec);
      const { state, cislunar } = this.cislunarStep;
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
      if (!this.columbia.smJettisoned) {
        const separationSec = this.nextEntryStepSec();
        return separationSec === null ? null : sinceNow(separationSec);
      }
      if (this.columbia.returnPredEi && this.columbia.returnPredEi.entryTimeSec !== null) {
        return Math.max(0, this.columbia.returnPredEi.entryTimeSec - this.columbia.returnTimeSec);
      }
      return null;
    }
    return null;
  }

  private buildReturnSnapshot(): ObservatorySnapshot {
    const isEntry = this.returnMode === "ATMOSPHERIC_ENTRY" && this.columbia.reentryStep !== null;
    const phase = this.getEffectiveReturnPhase();
    const vehicle = isEntry
      ? this.columbia.reentryStep!.state
      : this.columbia.buildReturnEciVehicleState(this.propTree);
    const reentry = isEntry
      ? this.columbia.buildCapsuleTelemetry()
      : this.columbia.buildReturnEciReentryTelemetry(
          this.returnMode,
          this.propTree,
          this.returnTeiPlan,
          this.estimateReturnNextEventEtaSec()
        );
    const cislunar = isEntry
      ? undefined
      : this.columbia.buildReturnEciCislunarTelemetry(this.propTree, this.timeScale);
    const companionBodies = this.columbia.buildReturnCompanionBodies(isEntry);

    const klumpp = this.cislunarComputer.readReturnGuidance(vehicle, reentry, cislunar);
    const dap = this.cislunarComputer.readDap();
    const { controlMode, input } = this.cislunarComputer.switches;

    const rawBankErrDeg = reentry.commandedBankAngleDeg - reentry.bankAngleDeg;
    const wrappedBankErrDeg = ((((rawBankErrDeg + 180) % 360) + 360) % 360) - 180;
    const autoStick = isEntry
      ? {
          pitch: 0,
          roll: clamp(wrappedBankErrDeg / 45, -1, 1),
          yaw: 0,
        }
      : dapEquivalentStick(dap);

    const recentCallout =
      this.returnActiveCallout &&
      vehicle.missionTimeSec - this.returnActiveCallout.missionTimeSec <= 30
        ? this.returnActiveCallout
        : null;

    return {
      stage: this.stage,
      companionBodies,
      cislunar,
      reentry,
      mission: this.buildMissionContinuity(vehicle),
      simTimeSec: vehicle.missionTimeSec,
      paused: this.paused,
      timeScale: this.timeScale,
      autoTimeScale: this.autoTimeScale,
      phase,
      controlMode,
      perturbations: this.perturbations,
      vehicle,
      klumpp,
      dap,
      agc: this.cislunarComputer.readSnapshot(),
      crew: {
        operationMode: this.operationMode,
        stick:
          this.operationMode === "AUTO"
            ? autoStick
            : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
        lastKeypress: this.lastKeypress,
      },
      events: this.eventRecorder.getEvents(),
      activeCrewCallout: recentCallout,
      trajectoryHistoryEnuM: this.eventRecorder.getTrajectoryHistory(),
      predictedTrajectoryEnuM: this.columbia.returnCachedArc,
      perf: { ...this.perf },
    };
  }
}
