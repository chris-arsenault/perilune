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
  computeLunarOrbitElements,
  computeSoloCsmDryMassKg,
  createInitialFullPropellantTree,
  getEarthAltitudeM,
  getMoonStateEci,
  LM5_APS_PROP_INITIAL_KG,
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_DRY_PLUS_ASCENT_KG,
  LM5_RCS_PROP_INITIAL_KG,
  lookThroughDockingSight,
  LUNAR_EQUATOR_FRAME,
  quatRotateVec,
  torquePlatform,
  torqueToYAxis,
  vecAddScaled,
  vecCross,
  vecNorm,
  vecNormalize,
  vecScale,
  vecSub,
  type CislunarStepResult,
  type LmOrbitPhysicsEngine,
  type LmPhysicsEngine,
} from "../physics";
import {
  CISLUNAR_LOI_STAGE,
  CSM_SPEC,
  DEFAULT_PERTURBATIONS,
  EARTH_INERTIAL_FRAME_DESCRIPTOR,
  EARTH_RADIUS,
  EARTH_RECOVERY_FRAME_DESCRIPTOR,
  LAUNCH_TLI_STAGE,
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  MOON_INERTIAL_FRAME_DESCRIPTOR,
  POWERED_DESCENT_STAGE,
  RAD_TO_DEG,
  SATURN_V_STAGES,
  SIVB_TLI_SPEC,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  ZERO_VEC3,
  type AgcRomImage,
  type AscentPad,
  type AscentScenarioPreset,
  type BurnId,
  type CislunarScenarioPreset,
  type CompanionBodyState,
  type ControlMode,
  type CrewKeypress,
  type CrewSwitchId,
  type CrewTapeEvent,
  type CrewTaskId,
  type DskyKey,
  type EntryPad,
  type GuidancePhase,
  type LaunchScenarioPreset,
  type LvdcAuthority,
  type ManeuverPad,
  type MissionContinuityTelemetry,
  type MissionEvent,
  type MissionLegId,
  type MissionStageDescriptor,
  type ObservatorySnapshot,
  type OperationMode,
  type PerturbationConfig,
  type PoweredDescentPreset,
  type ReentryPhase,
  type ReentryScenarioPreset,
  type SimScenarioPreset,
  type TerrainPatchMeta,
  type Vec3,
  type VehicleState6Dof,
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
import { loadAscentCheckpoint, type AscentLeg, type AscentLegStart } from "./ascentLeg";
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
import type { LuminaryLgcHarness } from "./computerHarness";
import { predictEntryInterfaceEci } from "./entryPrediction";
import { FlightRecorder } from "./flightRecorder";
import { BURN_NAMES, GroundLink } from "./groundLink";
import { launchPlatform } from "./instrumentUnit";
import { MissionLog } from "./missionLog";
import { computeContinuousAutoTimeScale } from "./timeWarp";
import {
  predictReturnEciArc,
  predictReturnEntryArc,
  type FreeBodyEciState,
  type ReturnSubMode,
} from "./vehicle/columbia";
import { LM_PLATFORM } from "./vehicle/eagle";
import { SpaceVehicle } from "./vehicle/spaceVehicle";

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

type CoastBurnId = "MCC2" | "LOI1" | "LOI2" | "TEI" | "MCC5";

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
// UnifiedMissionSimulation
// ---------------------------------------------------------------------------

/**
 * Seamless zero-reset continuous Apollo 11 mission controller spanning all 5 legs
 * (`LAUNCH` -> `CISLUNAR` -> `DESCENT` -> `ASCENT` -> `RETURN`) through one `MissionStageController` interface.
 */
export class UnifiedMissionSimulation extends BaseStageSimulation {
  // Physical AS-506 space vehicle assembly (Saturn V + Columbia + Eagle) and ground link
  private readonly ground = new GroundLink();
  private readonly vehicle: SpaceVehicle;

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
  private perturbations: PerturbationConfig;

  // Leg 2 (Cislunar) mission-phase state
  private cislunarMode: CislunarSubMode = "EPO_COAST";
  private isDynamicContinuousCislunar = true;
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

  // Dynamic continuous callout tracker (used during Leg 2 dynamic flight)
  private activeContinuousCallout: CrewTapeEvent | null = null;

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
    this.vehicle = new SpaceVehicle(this.perturbations);
    this.loadPreset(preset);
  }

  public get terrainMeta(): TerrainPatchMeta {
    return this.vehicle.eagle.terrainMeta;
  }

  // Test-compatibility delegating accessors to extracted vehicles & ground link
  protected get radio(): RadioLink {
    return this.ground.radio;
  }
  private get crewPads(): PadBook {
    return this.ground.crewPads;
  }
  private get cislunarComputer(): CislunarComputerHarness {
    return this.vehicle.columbia.cmc;
  }
  private get cislunarStep(): CislunarStepResult {
    return this.vehicle.columbia.cislunarStep;
  }
  private set cislunarStep(value: CislunarStepResult) {
    this.vehicle.columbia.cislunarStep = value;
  }
  private get csmOrbital(): FreeBodyEciState | null {
    return this.vehicle.columbia.csmOrbital;
  }
  private get returnCsm(): FreeBodyEciState | null {
    return this.vehicle.columbia.returnCsm;
  }
  private get returnCompanion(): FreeBodyEciState | null {
    return this.vehicle.columbia.returnCompanion;
  }
  private get descentComputer(): LuminaryLgcHarness {
    return this.vehicle.eagle.lgc;
  }
  protected get lmPhysics(): LmPhysicsEngine {
    return this.vehicle.eagle.descentPhysics;
  }
  private get lmVehicle(): VehicleState6Dof {
    return this.vehicle.eagle.descentVehicle;
  }
  private get ascentLeg(): AscentLeg | null {
    return this.vehicle.eagle.ascentLeg;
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
    if (this.activeLeg === "LAUNCH") return this.vehicle.columbia.launchCmc.rom;
    if (this.activeLeg === "CISLUNAR") return this.orbitComputer.rom;
    if (this.activeLeg === "RETURN") return this.cislunarComputer.rom;
    return this.descentComputer.rom;
  }

  /** Current active mission leg (`LAUNCH`, `CISLUNAR`, `DESCENT`, `ASCENT`, or `RETURN`). */
  public getActiveLeg(): MissionLegId {
    return this.activeLeg;
  }

  /** The computer flying this leg: Columbia's, then Eagle's own from undocking. */
  private get orbitComputer(): CislunarComputerHarness | LuminaryLgcHarness {
    return this.vehicle.eagle.orbitPhysics ? this.descentComputer : this.cislunarComputer;
  }

  /** Where a burn can be keyed in now. Not for the entry, which no coasting ship comes with. */
  private get burnDeck() {
    const eagle = this.vehicle.eagle.orbitPhysics;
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
    return this.vehicle.eagle.isAscentInMciOrbit;
  }

  // The crew's PADs are the only burn targets aboard; each is null until it has been read up.
  private get tliPlan(): ManeuverPad | null {
    return this.crewPads.pad("TLI");
  }
  private get doiPlan(): ManeuverPad | null {
    return this.crewPads.pad("DOI");
  }
  private get returnTeiPlan(): ManeuverPad | null {
    return this.crewPads.pad("TEI");
  }

  private openMissionControl(): void {
    this.ground.reset();
    this.flightCrew.resetDescentPrep();
    this.vehicle.eagle.resetMissionControlState();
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
      readPlatform: () => this.vehicle.columbia.cmc.readPlatform(),
      uplinkLvdcInjection: (message) => this.vehicle.saturnV.uplinkInjection(message),
      uplinkCmcState: (message) => this.vehicle.columbia.uplinkState(message),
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
    const state = this.vehicle.columbia.trackSpacecraft();
    if (this.cislunarMode === "LOI2_COAST") {
      this.workGroundLoop("LUNAR_CAPTURE_ORBIT", state, totalMassKg);
    } else if (this.cislunarMode === "CIRCULAR_ORBIT") {
      const { lmDpsFuelKg, lmDpsOxKg, lmRcsPropKg } = this.vehicle.propTree;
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
      this.vehicle.columbia.trackReturnCsm(),
      computeSoloCsmDryMassKg(this.vehicle.propTree.smRcsPropKg) + this.vehicle.propTree.spsPropKg
    );
  }

  /** Reset and load any Apollo 11 preset (continuous full mission or any mid-flight checkpoint). */
  public loadPreset(preset: SimScenarioPreset): ObservatorySnapshot {
    this.currentPreset = preset;
    this.resetTickAccumulators();
    this.vehicle.resetForPreset();
    this.openMissionControl();
    // Aligned for launch, and left so unless the crew torques it. Later checkpoints start from the
    // alignment their PADs were worked out for.
    const fromLaunch = preset === "FULL_MISSION" || LAUNCH_PRESETS.has(preset);
    this.vehicle.columbia.resetPlatform(fromLaunch ? launchPlatform() : CISLUNAR_CMC_REFSMMAT);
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
    this.activeContinuousCallout = null;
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
    if (this.activeLeg === "LAUNCH") return this.vehicle.columbia.launchCmc;
    if (this.activeLeg === "CISLUNAR") return this.orbitComputer;
    if (this.activeLeg === "RETURN") return this.cislunarComputer;
    if (this.activeLeg === "ASCENT" && this.ascentLeg) return this.ascentLeg.cockpit;
    return this.descentComputer;
  }

  protected getActiveVehicle(): VehicleState6Dof {
    if (this.activeLeg === "LAUNCH") return this.vehicle.saturnV.stepResult.state;
    if (this.activeLeg === "CISLUNAR") {
      if (this.vehicle.eagle.orbitPhysics) {
        return this.vehicle.eagle.buildOrbitalVehicleState(
          this.cislunarStep.state,
          this.vehicle.propTree
        );
      }
      return this.cislunarStep.state;
    }
    if (this.activeLeg === "ASCENT") {
      return this.ascentLeg!.readVehicle();
    }
    if (this.activeLeg === "RETURN") {
      return this.returnMode === "ATMOSPHERIC_ENTRY" && this.vehicle.columbia.reentryStep
        ? this.vehicle.columbia.reentryStep.state
        : this.vehicle.columbia.buildReturnEciVehicleState(this.vehicle.propTree);
    }
    return this.lmVehicle;
  }

  protected getCurrentPreset(): SimScenarioPreset {
    return this.currentPreset;
  }

  protected setPerturbations(patch: Partial<PerturbationConfig>): void {
    this.perturbations = { ...this.perturbations, ...patch };
    this.vehicle.setPerturbations(this.perturbations);
    if (this.activeLeg === "CISLUNAR" && !this.vehicle.eagle.orbitPhysics) {
      this.vehicle.columbia.refreshCislunarPrediction(true);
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
    if (this.vehicle.eagle.orbitPhysics && mode === "MANUAL") return "MANUAL_DIRECT";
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
      if (
        !this.vehicle.eagle.orbitPhysics &&
        this.cislunarStep.cislunar.stackConfig === "SIVB_STACK"
      ) {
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
      this.descentCrew.takeOver(Math.max(0, t - this.vehicle.eagle.pdiStartTimeSec));
      this.checkAutoResumeAlignment();
    }
  }

  /** Expected computer program(s) for the current AUTO leg/phase, or `null` when unconstrained. */
  private expectedAutoPrograms(): readonly number[] | null {
    if (this.activeLeg === "LAUNCH") return [11];
    if (this.activeLeg === "DESCENT") return [63, 64, 65, 66, 68];
    if (this.activeLeg === "CISLUNAR") {
      if (this.vehicle.eagle.orbitPhysics) {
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
        ? this.vehicle.columbia.launchCmc.readProgramState().progId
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
        this.vehicle.eagle.injectRrOverload();
        this.refreshAutoTimeScale();
        return;

      case "REDESIGNATE_LPD":
        this.vehicle.eagle.redesignateLpd(
          cmd.downrangeClicks,
          cmd.crossrangeClicks,
          (kind, severity, title, detail) => this.recordEvent(kind, severity, title, detail)
        );
        return;

      case "ROD_CLICK":
        this.vehicle.eagle.clickRod(cmd.deltaClicks, (kind, severity, title, detail) =>
          this.recordEvent(kind, severity, title, detail)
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
      this.vehicle.saturnV.observeLaunchEvents(
        this.vehicle.columbia.launchCmc,
        (kind, severity, title, detail) => this.recordEvent(kind, severity, title, detail)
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
      const { phase, alarmCode } = this.vehicle.columbia.launchCmc.readProgramState();
      this.timeScale = computeContinuousAutoTimeScale({
        activeLeg: "LAUNCH",
        vehicle: this.vehicle.saturnV.stepResult.state,
        launch: this.vehicle.saturnV.stepResult.launch,
        phase,
        alarmCode,
      });
      return;
    }

    if (this.activeLeg === "CISLUNAR") {
      const { alarmCode } = this.orbitComputer.readProgramState();
      const phase = this.getEffectiveCislunarPhase();
      const eagleInOrbit = this.vehicle.eagle.orbitPhysics !== null;
      const cislunar = eagleInOrbit
        ? this.buildEagleOrbitalCislunarTelemetry()
        : this.cislunarStep.cislunar;
      const vehicle = eagleInOrbit
        ? this.vehicle.eagle.buildOrbitalVehicleState(
            this.cislunarStep.state,
            this.vehicle.propTree
          )
        : this.cislunarStep.state;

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
      if (!eagleInOrbit && this.cislunarMode !== "EPO_COAST") this.waitForCmc();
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
        this.returnMode === "ATMOSPHERIC_ENTRY" && this.vehicle.columbia.reentryStep
          ? this.vehicle.columbia.reentryStep.reentry
          : this.vehicle.columbia.buildReturnEciReentryTelemetry(
              this.returnMode,
              this.vehicle.propTree,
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
        returnCoastElapsedSec: this.vehicle.columbia.returnCoastElapsedSec,
        timeToNextEventSec: this.estimateReturnNextEventEtaSec(),
      });
      if (
        this.isFlownByHand() ||
        (!this.vehicle.columbia.reentryStep &&
          this.vehicle.columbia.spsIgnited &&
          !this.keyedBurn?.lit)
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
      radarOverloadActive: this.vehicle.eagle.rendezvousRadar.isActive(),
      descentElapsedSec: Math.max(
        0,
        this.lmVehicle.missionTimeSec - this.vehicle.eagle.pdiStartTimeSec
      ),
    });
  }

  // -------------------------------------------------------------------------
  // Preset Initializers
  // -------------------------------------------------------------------------

  private initLaunchPreset(launchPreset: LaunchScenarioPreset): void {
    this.activeLeg = "LAUNCH";
    this.isDynamicContinuousCislunar = true;
    this.vehicle.setPropTree({ ...createInitialFullPropellantTree() });

    const { stepResult: stepRes, progId } = this.vehicle.saturnV.resetForPreset({
      launchPreset,
      isFullMission: this.currentPreset === "FULL_MISSION",
      launchCmc: this.vehicle.columbia.launchCmc,
      controlMode: LAUNCH_TLI_STAGE.defaultControlMode[this.operationMode],
      propTree: this.vehicle.propTree,
    });
    this.launchCrew.takeOver(stepRes.state.missionTimeSec);
    this.eventRecorder.reset(stepRes.state.positionEnuM);

    this.recordEvent(
      "PHASE",
      "info",
      `Mission Loaded: ${this.currentPreset}`,
      `CMC ${this.vehicle.columbia.launchCmc.rom.name} initialized in P${progId} (${stepRes.launch.stageName}) at T${stepRes.state.missionTimeSec < 0 ? "" : "+"}${stepRes.state.missionTimeSec.toFixed(1)} s.`
    );
  }

  private initCislunarPreset(cislunarPreset: CislunarScenarioPreset): void {
    this.activeLeg = "CISLUNAR";
    this.isDynamicContinuousCislunar = true;
    this.vehicle.columbia.resetSwitches(CISLUNAR_LOI_STAGE.defaultControlMode[this.operationMode]);

    const tli = flightPlanPad("TLI");
    this.haveAboard(tli, cislunarCheckpoint(cislunarPreset).missionTimeSec, "KEY_INJECTION");
    this.flightCrew.markInjectionKeyed();
    const stepRes = this.vehicle.columbia.cislunarPhysics.resetFromExactEciState(
      cislunarCheckpoint(cislunarPreset)
    );
    this.cislunarStep = stepRes;
    this.vehicle.columbia.cachedPredictedArc =
      this.vehicle.columbia.cislunarPhysics.predictTrajectory(80).pointsEciM;

    this.vehicle.setPropTree({
      ...createInitialFullPropellantTree(),
      s1cPropKg: 0,
      s2PropKg: 0,
      s4bPropKg: stepRes.cislunar.s4bPropellantKg,
      spsPropKg: stepRes.cislunar.spsPropellantKg,
      smRcsPropKg: stepRes.cislunar.smRcsPropellantKg,
      lmGearDeployFrac: 0,
      lmUndocked: false,
    });

    this.vehicle.saturnV.loadOrbitCheckpoint(stepRes.state.attitude, {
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
    this.vehicle.columbia.resetCislunarObservers({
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
    this.vehicle.columbia.resetSwitches(CISLUNAR_LOI_STAGE.defaultControlMode[this.operationMode]);

    const init = lunarOrbitCheckpoint();
    this.cislunarStep = this.vehicle.columbia.cislunarPhysics.resetFromExactEciState(init);

    this.vehicle.setPropTree({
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
    });

    this.vehicle.saturnV.loadOrbitCheckpoint(init.attitude, {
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

    this.vehicle.columbia.resetCislunarObservers({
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
    const { vehicle, elapsedSec, progId, phase } = this.vehicle.eagle.loadDescentPreset(
      descentPreset,
      POWERED_DESCENT_STAGE.defaultControlMode[this.operationMode]
    );

    this.vehicle.setPropTree({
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
    });

    this.descentCrew.takeOver(elapsedSec);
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
    return this.vehicle.saturnV.stepLaunchTick({
      dtSec,
      operationMode: this.operationMode,
      launchCmc: this.vehicle.columbia.launchCmc,
      propTree: this.vehicle.propTree,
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
    this.vehicle.handoffLaunchToCislunar({
      onSwitchToCislunar: (cislunarStep) => {
        const { missionTimeSec } = cislunarStep.state;
        this.cislunarCrew.resetDynamic(missionTimeSec);
        this.cislunarCrew.scheduleProcedure({
          id: "epo-p00",
          missionTimeSec: missionTimeSec + 2,
          keys: PARKING_ORBIT_KEYS,
        });
        this.activeLeg = "CISLUNAR";
        this.cislunarMode = "EPO_COAST";
        // The stick that could steer the Saturn in ascent now belongs to a ship in orbit
        if (this.operationMode === "MANUAL") {
          this.setControlMode(CISLUNAR_LOI_STAGE.defaultControlMode.MANUAL);
        }
        this.epoCoastElapsedSec = 0;
        this.isDynamicContinuousCislunar = true;
        this.coastBurns = ["MCC2", "LOI1"];
      },
      resetHistoryOnly: (posEciM) => this.eventRecorder.resetHistoryOnly(posEciM),
      triggerCallout: (id) => this.triggerContinuousCallout(id),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
    });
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
    const flownByCmc = !this.vehicle.eagle.orbitPhysics && this.cislunarMode !== "EPO_COAST";
    if (flownByCmc && this.vehicle.columbia.isSettling()) return null;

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
    if (this.vehicle.eagle.orbitPhysics && this.descentComputer.readDescentPreparation().inP63) {
      return null;
    }

    if (this.cislunarMode === "LM_ORBIT") {
      return { budgetSec: remaining, maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC };
    }

    if (this.cislunarMode === "DOI_COAST_TO_PDI") {
      if (this.isEagleBusy()) return null;
      const pad = this.crewPads.descent;
      const dist = pad
        ? pad.selectP63Sec - COAST_EXIT_BEFORE_P63_SEC - this.vehicle.eagle.orbitalTimeSec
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
    if (this.vehicle.eagle.orbitPhysics) {
      return this.vehicle.eagle.stepHighWarpOrbitCoast({
        hSec,
        cislunarStepState: this.cislunarStep.state,
        propTree: this.vehicle.propTree,
        coastColumbia: (dt) => this.coastColumbia(dt),
        recordEvent: (kind, severity, title, detail) =>
          this.recordEvent(kind, severity, title, detail),
        recordPosition: (posEciM) => this.eventRecorder.recordPosition(posEciM),
        onOrbitWatch: (dt) => this.watchEagleOrbit(dt),
      });
    }

    const isEpo = this.cislunarMode === "EPO_COAST";
    const isLunarOrb = this.cislunarMode === "LOI2_COAST" || this.cislunarMode === "CIRCULAR_ORBIT";
    // In parking orbit the LVDC goes on holding the attitude, with the same loop as at 40 Hz
    const holding = isEpo
      ? this.vehicle.saturnV.stepOrbitGuidance(
          hSec,
          this.cislunarStep,
          this.cislunarComputer.switches.input.engineStop,
          this.getCislunarLvdcAuthority()
        ).command
      : null;

    return this.vehicle.columbia.stepCislunarHighWarpSubstep({
      hSec,
      isEpo,
      isLunarOrb,
      holdTorqueBodyNm: holding?.rcsTorqueCmdBodyNm,
      onAfterPhysics: (result) => {
        if (isEpo) {
          this.epoCoastElapsedSec += hSec;
          this.vehicle.saturnV.senseOrbit(hSec, result.state);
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
    // 1. Scripted Apollo 11 crew operates CMC/LGC DSKY in AUTO
    if (this.operationMode === "AUTO") {
      const tCrew = this.vehicle.eagle.orbitPhysics
        ? this.vehicle.eagle.orbitalTimeSec
        : this.cislunarStep.state.missionTimeSec;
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
    if (this.vehicle.eagle.orbitPhysics) return this.stepEagleOrbitalTick(dtSec);

    // Standard 40 Hz closed-loop LVDC + COLOSSUS-249 stepping
    const isEpoCoast = this.cislunarMode === "EPO_COAST";
    if (isEpoCoast) {
      this.epoCoastElapsedSec += dtSec;
    }
    if (isEpoCoast) this.watchParkingOrbit();
    else if (this.lvdcCountedDown) this.watchForMissedInjection();

    const authority = this.getCislunarLvdcAuthority();
    const { command: lvdcCmd, snapshot: lvdcSnap } = this.vehicle.saturnV.stepOrbitGuidance(
      dtSec,
      this.cislunarStep,
      this.cislunarComputer.switches.input.engineStop,
      authority
    );

    const mctsAdvanced = this.vehicle.columbia.stepCislunarTick({
      dtSec,
      authority,
      lvdcCmd,
      lvdcSnap,
      propTree: this.vehicle.propTree,
      advanceAgcTick: (dt) => this.advanceFixedAgcTick(dt),
      onSenseOrbit: (dt, vehicle) => this.vehicle.saturnV.senseOrbit(dt, vehicle),
      onObserve: () => this.observeCislunar(),
      recordPosition: (posEciM) => this.eventRecorder.recordPosition(posEciM),
    });
    this.vehicle.syncSaturnVStagePropellants();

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
      this.vehicle.columbia.reentryStep === null &&
      [input.pitchRateCmd, input.rollRateCmd, input.yawRateCmd, ...translation].some((c) => c !== 0)
    );
  }

  /** The crew is at the DSKY, or watching the PTC roll build up. */
  private isCrewBusy(): boolean {
    const { missionTimeSec, angularVelocityBodyRadPerSec } = this.cislunarStep.state;
    const typing = this.operationMode === "AUTO" && this.cislunarCrew.isTyping(missionTimeSec);
    const rollRate = angularVelocityBodyRadPerSec[2];
    const startingPtc =
      this.vehicle.columbia.isSteering() && this.cislunarComputer.isRollingForPtc();
    return typing || (startingPtc && rollRate < PTC_ESTABLISHED_RAD_S);
  }

  /** Injection time the LVDC is waiting for or flying, or `null` with no target aboard. */
  private get injectionTimeSec(): number | null {
    return this.vehicle.saturnV.injectionTimeSec;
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
        : `The LVDC will relight the S-IVB at T+${tIgnSec.toFixed(1)} s for ${this.vehicle.saturnV.getLvdcSnapshot().velocityToGoMps.toFixed(1)} m/s`;
      this.recordEvent(
        onCmc && !cmcReady ? "ALARM" : "PHASE",
        onCmc && !cmcReady ? "warn" : "info",
        "GO FOR TLI — 10-SECOND COUNTDOWN",
        `${who}${onCmc ? "" : ` (${Math.round(this.vehicle.propTree.s4bPropKg)} kg S-IVB propellant).`}`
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
    if (this.operationMode !== "AUTO" || !this.injectionFlown || this.vehicle.eagle.orbitPhysics) {
      return;
    }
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
    const bodies = lmDocked ? null : this.vehicle.columbia.cislunarPhysics.dockingBodies();
    const actions = this.dockingPilot.step({
      missionTimeSec: this.cislunarStep.state.missionTimeSec,
      sight: bodies ? lookThroughDockingSight(...bodies) : null,
      captured: lmDocked,
    });
    for (const action of actions) this.executeCommand(action, "CREW");
  }

  protected override operateSwitch(id: CrewSwitchId): void {
    if (this.activeLeg === "ASCENT") return this.vehicle.eagle.operateSwitch(id);
    if (this.activeLeg !== "CISLUNAR" || this.vehicle.eagle.orbitPhysics) return;
    this.vehicle.columbia.throwSwitch(id);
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
      if (late && !this.vehicle.eagle.doiMissed) this.reportMissingPad("DOI");
      this.vehicle.eagle.doiMissed ||= late;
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
    this.vehicle.undockEagle({
      resolveEagleControlMode: () => this.defaultControlMode(this.operationMode),
      onUndocked: () => {
        this.keyedBurn = null;
        this.cislunarMode = "LM_UNDOCKING";
      },
      triggerCallout: (id) => this.triggerContinuousCallout(id),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
    });
  }

  /** Eagle under its own computer, from undocking to powered descent. */
  private stepEagleOrbitalTick(dtSec: number): number {
    return this.vehicle.eagle.stepOrbitalTick({
      dtSec,
      isUndocking: this.cislunarMode === "LM_UNDOCKING",
      isDoiBurn: this.cislunarMode === "DOI_BURN",
      isLost: this.cislunarMode === "LM_LOST",
      cislunarStepState: this.cislunarStep.state,
      propTree: this.vehicle.propTree,
      coastColumbia: (dt) => this.coastColumbia(dt),
      stepUplinkWord: (dt) => this.ground.eagleUplink.step(dt),
      advanceAgcTick: (dt) => this.advanceFixedAgcTick(dt),
      triggerCallout: (id) => this.triggerContinuousCallout(id),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
      recordPosition: (posEciM) => this.eventRecorder.recordPosition(posEciM),
      onUndockingStep: () => this.keyInDoi(),
      onDoiBurnStep: (lm, dt) => {
        if (!this.keyedBurn) return;
        this.vehicle.eagle.watchDoi({
          lm,
          dtSec: dt,
          keyedBurn: this.keyedBurn,
          propTree: this.vehicle.propTree,
          onDoiIgnited: (missionTimeSec) => {
            this.ground.received.actedOn("DOI");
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
          recordEvent: (kind, severity, title, detail) =>
            this.recordEvent(kind, severity, title, detail),
        });
      },
      onOrbitWatch: (dt) => this.watchEagleOrbit(dt),
    });
  }

  /** At the usual time before ignition, the crew keys the DOI PAD into the LGC. */
  private keyInDoi(): void {
    const pad = this.doiPlan;
    if (
      !pad ||
      !this.flightCrew.stepDoiPrep(this.vehicle.eagle.orbitalTimeSec, pad, this.cislunarCrew)
    ) {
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

  private coastColumbia(hSec: number): void {
    this.vehicle.columbia.coastInLunarOrbit(this.vehicle.eagle.orbitalTimeSec - hSec, hSec);
  }

  /** Keep Columbia's computer going, as in any long coast, while the flight is followed from Eagle. */
  private mindColumbia(): void {
    this.vehicle.mindUndockedColumbia(this.getActiveVehicle().missionTimeSec);
  }

  /** The crew or the uplink is putting data into Eagle's computer. */
  private isEagleBusy(): boolean {
    return (
      this.ground.eagleUplink.busy ||
      this.ground.eagleUplinkPending ||
      this.flightCrew.isKeyingDescentPad(this.vehicle.eagle.orbitalTimeSec)
    );
  }

  /** Watch Eagle's orbit, and follow it into powered descent once P63 is flying. */
  private watchEagleOrbit(dtSec: number): void {
    this.vehicle.eagle.watchOrbit({
      dtSec,
      isDoiCoastToPdi: this.cislunarMode === "DOI_COAST_TO_PDI",
      getDescentPad: () => this.crewPads.descent,
      onMoonImpact: () => {
        this.cislunarMode = "LM_LOST";
      },
      onHandoff2: (lm) => this.performHandoff2CislunarToDescent(lm),
      onEagleGroundLoop: (lm) => this.eagleGroundLoop(lm),
      isStillDoiCoastToPdi: () => this.cislunarMode === "DOI_COAST_TO_PDI",
      onGiveUpDescent: (reason) => this.giveUpDescent(reason),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
    });
  }

  private giveUpDescent(reason: string): void {
    if (this.activeLeg === "CISLUNAR") this.cislunarMode = "LM_ORBIT";
    this.vehicle.eagle.pdiEstimatedTimeSec = null;
    this.recordEvent("ALARM", "warn", "NO POWERED DESCENT", `${reason} Eagle is still in orbit.`);
  }

  /**
   * Follow Eagle on landing-site axes from here on. This changes the axes it is described in and
   * nothing else: the vehicle, its platform and its computer carry on as they were.
   */
  private performHandoff2CislunarToDescent(orbiting: LmOrbitPhysicsEngine): void {
    this.vehicle.handoffOrbitToDescent(orbiting, {
      onSwitchToDescent: ({ vehicle, phase }) => {
        this.descentCrew.takeOver(0);
        this.descentLog.reset(vehicle, phase);
        this.activeLeg = "DESCENT";
        this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
        this.activeContinuousCallout = null;
      },
      resetHistoryOnly: (posEnuM) => this.eventRecorder.resetHistoryOnly(posEnuM),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
    });
  }

  private getCislunarLvdcAuthority(): LvdcAuthority {
    if (
      this.vehicle.eagle.orbitPhysics ||
      this.cislunarStep.cislunar.stackConfig !== "SIVB_STACK"
    ) {
      return "DETACHED";
    }
    // The CMC can only steer the Saturn while it runs P15.
    const backup =
      this.operationMode === "MANUAL" && this.cislunarComputer.readProgramState().progId === 15;
    return backup ? "CMC_BACKUP" : "LVDC_PRIMARY";
  }

  private observeCislunar(): void {
    this.orbitComputer.syncDisplayAlarms();
    if (this.vehicle.eagle.orbitPhysics) return;
    this.vehicle.columbia.observeCislunarEvents({
      effectivePhase: this.getEffectiveCislunarPhase(),
      isDynamicContinuous: this.isDynamicContinuousCislunar,
      isCircularOrbit: this.cislunarMode === "CIRCULAR_ORBIT",
      keyedBurn: this.keyedBurn,
      markScheduledBurnLit: () => this.markScheduledBurnLit(),
      onActedOnTli: () => this.ground.received.actedOn("TLI"),
      onInjectionComplete: () => {
        this.ground.missionControl.trackInjection(this.vehicle.columbia.trackSpacecraft());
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
    if (this.vehicle.columbia.isSettling()) this.timeScale = Math.min(this.timeScale, 8);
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
      if (!this.doiPlan && (this.vehicle.eagle.doiMissed || this.crewPads.hasAnswer("DOI"))) {
        return NOTHING_DUE_SEC;
      }
      return this.estimateTimeToUndockingSec();
    }
    if (
      this.cislunarMode === "LM_UNDOCKING" &&
      this.doiPlan &&
      this.vehicle.eagle.gearLockedLogged
    ) {
      return this.doiPlan.tIgnSec - PAD_ENTRY_LEAD_SEC - this.vehicle.eagle.orbitalTimeSec;
    }
    if (this.cislunarMode === "DOI_BURN" && this.keyedBurn) {
      // Kept within the 8x band: the autopilot is flying.
      return clamp(this.timeToDoiSec(this.keyedBurn.pad), 0, PLATFORM_WATCH_SEC);
    }
    if (this.vehicle.eagle.orbitPhysics) {
      const { inP63, tIgnSec } = this.descentComputer.readDescentPreparation();
      if (inP63) return Math.max(0, tIgnSec - this.vehicle.eagle.orbitalTimeSec);
    }
    if (
      this.cislunarMode === "DOI_COAST_TO_PDI" &&
      this.vehicle.eagle.pdiEstimatedTimeSec !== null
    ) {
      if (this.isEagleBusy()) return EAGLE_BUSY_EVENT_SEC;
      const now = this.vehicle.eagle.orbitalTimeSec;
      const pad = this.crewPads.descent;
      const nextSec =
        pad && now < pad.selectP63Sec
          ? pad.selectP63Sec
          : (pad?.tIgnSec ?? this.vehicle.eagle.pdiEstimatedTimeSec);
      return Math.max(0, nextSec - now);
    }
    if (this.cislunarMode === "LM_ORBIT") {
      // A long step stops Eagle turning, so the autopilot has to have done that first.
      const turning = Math.hypot(
        ...this.vehicle.eagle.orbitPhysics!.state.angularVelocityBodyRadPerSec
      );
      return turning > EAGLE_HELD_RAD_S ? PLATFORM_WATCH_SEC : NOTHING_DUE_SEC;
    }
    return null;
  }

  /** Time to DOI's ignition: the PAD's, or in MANUAL the one keyed in, if there is one (s). */
  private timeToDoiSec(pad: ManeuverPad): number {
    const now = this.vehicle.eagle.orbitalTimeSec;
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
    return this.vehicle.eagle.stepDescentTick({
      dtSec,
      operationMode: this.operationMode,
      columbia: this.vehicle.columbia,
      propTree: this.vehicle.propTree,
      stepDescentCrew: (descentElapsedSec, progLampLit, onSurface) => {
        for (const action of this.descentCrew.step({
          missionTimeSec: descentElapsedSec,
          progLampLit,
          onSurface,
        })) {
          this.executeCommand(action, "CREW");
        }
      },
      advanceAgcTick: (dt) => this.advanceFixedAgcTick(dt),
      onPdiIgnited: () => this.ground.received.actedOn("DESCENT"),
      onGiveUpDescent: (reason) => this.giveUpDescent(reason),
      onObserveDescent: () => this.observeDescent(),
      recordDescentPosition: (vehicle) => {
        this.descentLog.recordPosition(vehicle);
        this.eventRecorder.recordPosition(vehicle.positionEnuM);
      },
      onSurfaceStayReady: () => this.transitionDescentToAscent(),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
    });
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
      propellants: { ...this.vehicle.propTree },
      handoffCount: this.vehicle.handoffCount,
      tliWindowSec: this.tliPlan ? this.tliPlan.tIgnSec : null,
      mcc2DeltaVMps: this.mcc2DeltaVMps,
      doiWindowSec: this.doiWindowSec,
      ascentWindowSec: this.crewPads.ascent ? this.crewPads.ascent.liftoffSec + getOffset : null,
      teiWindowSec: this.returnTeiPlan ? this.returnTeiPlan.tIgnSec + getOffset : null,
      mccReturnDeltaVMps: this.returnMccDeltaVMps,
      smJettisoned: this.vehicle.propTree.smJettisoned === true,
    };
  }

  private buildLaunchSnapshot(): ObservatorySnapshot {
    const { phase } = this.vehicle.columbia.launchCmc.readProgramState();
    const vehicle = this.vehicle.saturnV.stepResult.state;
    const launch = this.vehicle.saturnV.stepResult.launch;
    const klumpp = this.vehicle.columbia.launchCmc.readGuidance(vehicle);
    const dap = this.vehicle.columbia.launchCmc.readDap();
    const { controlMode, input } = this.vehicle.columbia.launchCmc.switches;
    const authority = this.vehicle.saturnV.getLaunchAuthority(this.operationMode);

    const gimbalMaxRad =
      launch.activeStage <= 3 ? SATURN_V_STAGES[launch.activeStage - 1].gimbalMaxRad : 0;
    const autoStick =
      gimbalMaxRad > 0
        ? gimbalEquivalentStick(launch.gimbalPitchRad, launch.gimbalYawRad, gimbalMaxRad, dap.roll)
        : dapEquivalentStick(dap);

    return {
      stage: LAUNCH_TLI_STAGE,
      companionBodies: this.vehicle.saturnV.stepResult.companionBodies,
      launch,
      lvdc: this.vehicle.saturnV.getLvdcSnapshot(authority),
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
      agc: this.vehicle.columbia.launchCmc.readSnapshot(),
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
      predictedTrajectoryEnuM: this.vehicle.saturnV.predictedArc,
      perf: { ...this.perf },
    };
  }

  private buildEagleOrbitalCislunarTelemetry() {
    return this.vehicle.eagle.buildOrbitalCislunarTelemetry({
      baseCislunar: this.cislunarStep.cislunar,
      propTree: this.vehicle.propTree,
      csmOrbital: this.csmOrbital,
      isDoiBurn: this.cislunarMode === "DOI_BURN",
      isDoiCoastHighWarp: this.cislunarMode === "DOI_COAST_TO_PDI" && this.timeScale > 16,
    });
  }

  private buildCislunarSnapshot(): ObservatorySnapshot {
    const phase = this.getEffectiveCislunarPhase();
    const eagleInOrbit = this.vehicle.eagle.orbitPhysics !== null;
    const vehicle = eagleInOrbit
      ? this.vehicle.eagle.buildOrbitalVehicleState(this.cislunarStep.state, this.vehicle.propTree)
      : this.cislunarStep.state;
    const cislunar = eagleInOrbit
      ? this.buildEagleOrbitalCislunarTelemetry()
      : this.cislunarStep.cislunar;

    const companionBodies: CompanionBodyState[] =
      eagleInOrbit && this.csmOrbital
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
    const klumpp = eagleInOrbit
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
      lvdc: this.vehicle.saturnV.getLvdcSnapshot(authority),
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
      predictedTrajectoryEnuM: eagleInOrbit
        ? this.vehicle.eagle.cachedPredictedArc
        : this.vehicle.columbia.cachedPredictedArc,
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
      companionBodies: this.vehicle.eagle.cachedCsmCompanionEnu
        ? [this.vehicle.eagle.cachedCsmCompanionEnu]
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
    this.vehicle.setPropTree({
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
    });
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
    const { spsPropKg, smRcsPropKg } = this.vehicle.propTree;
    return this.vehicle.eagle.beginAscentLeg(start, {
      uplink: this.ground.eagleUplink,
      pad: () => this.crewPads.ascent,
      columbiaPropellant: { spsKg: spsPropKg, smRcsKg: smRcsPropKg },
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
      act: (action) => this.executeCommand(action, "CREW"),
    });
  }

  /**
   * `DESCENT -> ASCENT` on the surface: Eagle, her tanks, her computer's memory and Columbia's
   * orbit carry on as they are. The crew idles the computer and waits for Mission Control.
   */
  private transitionDescentToAscent(): void {
    this.vehicle.handoffDescentToAscent({
      operationMode: this.operationMode,
      ascentHost: {
        uplink: this.ground.eagleUplink,
        pad: () => this.crewPads.ascent,
        recordEvent: (kind, severity, title, detail) =>
          this.recordEvent(kind, severity, title, detail),
        act: (action) => this.executeCommand(action, "CREW"),
      },
      onSwitchToAscent: () => {
        this.activeLeg = "ASCENT";
        this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
      },
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
    });
  }

  private stepAscentTick(dtSec: number): number {
    return this.vehicle.eagle.stepAscentTick({
      dtSec,
      operationMode: this.operationMode,
      onEnteredOrbit: (displayPositionM) => {
        // The display changes to the Moon's inertial axes. Nothing about the flight does.
        this.vehicle.handoffCount += 1;
        this.eventRecorder.resetHistoryOnly(displayPositionM);
      },
      recordPosition: (displayPositionM) => this.eventRecorder.recordPosition(displayPositionM),
      onFollowAscent: (dt) => this.followAscentLeg(dt),
    });
  }

  /** The surface stay with only the clocks running. */
  private stepAscentCoast(dtSec: number): void {
    this.vehicle.eagle.stepAscentHighWarp(dtSec, (dt) => this.followAscentLeg(dt));
  }

  private followAscentLeg(dtSec: number): void {
    const leg = this.ascentLeg!;
    this.vehicle.eagle.syncAscentPropellants(this.vehicle.propTree);
    if (leg.lost) return;
    const { positionEciM, velocityEciMps } = leg.flight.columbia;
    const columbia = { tSec: leg.missionTimeSec, posEciM: positionEciM, velEciMps: velocityEciMps };
    const massKg =
      computeSoloCsmDryMassKg(this.vehicle.propTree.smRcsPropKg) + this.vehicle.propTree.spsPropKg;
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
    if (this.vehicle.eagle.advanceDockedHold(dtSec, this.crewPads.hasAnswer("TEI"))) {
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
    this.vehicle.columbia.resetReturnState();
  }

  private initReentryPreset(preset: ReentryScenarioPreset): void {
    this.activeLeg = "RETURN";
    this.resetReturnStateFields();
    const columbia = this.vehicle.columbia;
    columbia.resetSwitches(TEI_REENTRY_SPLASHDOWN_STAGE.defaultControlMode[this.operationMode]);

    const init = returnCheckpoint(preset);
    if (preset === "TEI_FULL") this.haveAboard(flightPlanPad("TEI"), init.missionTimeSec);
    columbia.returnTimeSec = init.missionTimeSec;
    columbia.returnGetSec = init.missionTimeSec;
    columbia.lmJettisoned = init.lmJettisoned;
    columbia.smJettisoned = init.smJettisoned;
    columbia.cmRcsPropKg = init.cmRcsPropellantKg;

    this.vehicle.setPropTree({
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
    });

    if (init.frameId === "EARTH_RECOVERY_ENU") {
      this.returnMode = "ATMOSPHERIC_ENTRY";
      this.returnMccCompleted = true;
      columbia.reentryPhysics.reset(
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
      const inertial = columbia.reentryPhysics.getInertialState();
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
      columbia.followCapsule(columbia.reentryPhysics.step(0, { platform }));
      this.cislunarComputer.loadReturnCheckpoint({
        vehicle: columbia.buildReturnEciVehicleState(this.vehicle.propTree),
        cislunar: columbia.buildReturnEciCislunarTelemetry(this.vehicle.propTree, this.timeScale),
        platform,
        progId,
      });
      this.mctResidual -= this.cislunarComputer.uplinkState(stateUplink(state, platform));
      this.flightCrew.markEntryDone();
      columbia.returnEntryProgId = progId;
      columbia.returnCachedArc = predictReturnEntryArc(init.positionM, false);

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
    columbia.returnCsm = {
      posEci: init.positionM,
      velEci: init.velocityMps,
      attitude: init.attitude,
      omegaBody: ZERO_VEC3,
    };

    if (preset === "TEI_FULL") {
      this.returnMode = "LM_JETTISON";
      this.coastBurns = ["TEI"];
      const fwd = quatRotateVec(init.attitude, [0, 0, 1]);
      columbia.returnCompanion = {
        posEci: vecAddScaled(init.positionM, fwd, 7.9),
        velEci: [...init.velocityMps] as Vec3,
        attitude: buildCislunarAttitude(vecScale(fwd, -1), LUNAR_EQUATOR_FRAME.basisZ),
        omegaBody: ZERO_VEC3,
      };
      columbia.returnCompanionKind = "LM_ASCENT";
      columbia.returnCachedArc = predictReturnEciArc(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        this.perturbations,
        true
      );
    } else if (preset === "TRANSEARTH_COAST") {
      this.returnMode = "TRANSEARTH_COAST";
      columbia.returnPredEi = predictEntryInterfaceEci(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        84 * 3600,
        this.perturbations
      );
      this.coastBurns = ["MCC5"];
      columbia.returnCachedArc = predictReturnEciArc(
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
      columbia.returnPredEi = predictEntryInterfaceEci(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        12 * 3600,
        this.perturbations
      );
      columbia.returnCachedArc = predictReturnEciArc(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        this.perturbations,
        false
      );
    }

    columbia.flyReturnCsmFrom(columbia.returnCsm, this.vehicle.propTree);
    const veh = columbia.buildReturnEciVehicleState(this.vehicle.propTree);
    const cis = columbia.buildReturnEciCislunarTelemetry(this.vehicle.propTree, this.timeScale);
    const earthDistanceKm = Math.round(cis.earthDistanceM / 1_000);

    if (preset === "SM_JETTISON") {
      const plan = planEntry(columbia.trackReturnCsm(), CISLUNAR_CMC_REFSMMAT);
      if (!plan) throw new Error("The SM_JETTISON checkpoint does not reach the atmosphere");
      columbia.returnCsm = { ...columbia.returnCsm!, attitude: plan.separationAttitude };
      columbia.flyReturnCsmFrom(columbia.returnCsm, this.vehicle.propTree);
      this.haveAboard(plan.pad, init.missionTimeSec, "TURN_PLATFORM", "KEY_ENTRY");
      this.cislunarComputer.loadReturnCheckpoint({
        vehicle: columbia.buildReturnEciVehicleState(this.vehicle.propTree),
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
        ? `CSM-107 Columbia in 110 km retrograde lunar orbit (${Math.round(this.vehicle.propTree.spsPropKg)} kg SPS prop); LM jettison & far-side TEI ignition in ${Math.round(countdownSec)} s.`
        : preset === "TRANSEARTH_COAST"
          ? `CSM-107 Columbia 15 hours into Transearth Coast (${earthDistanceKm} km from Earth); MCC-5 return trim pending.`
          : "CSM-107 Columbia approaching Earth Entry Interface (EI - 15 min) — preparing P62 Service Module jettison."
    );
  }

  /**
   * Seamless zero-reset `ASCENT -> RETURN` handoff from `DOCKED_LUNAR_ORBIT`.
   */
  private transitionAscentToReturn(): void {
    this.vehicle.handoffAscentToReturn({
      operationMode: this.operationMode,
      timeScale: this.timeScale,
      teiPlan: this.crewPads.pad("TEI"),
      onResetReturnState: () => this.resetReturnStateFields(),
      onSwitchToReturn: (tCur, csmPosEci) => {
        this.activeLeg = "RETURN";
        this.returnMode = "LM_JETTISON";
        this.coastBurns = ["TEI"];
        this.returnCrew.resetDynamic(tCur);
        this.eventRecorder.resetHistoryOnly(csmPosEci);
        this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
      },
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
    });
  }

  private computeReturnHighWarpCoastBudget(remaining: number): {
    readonly budgetSec: number;
    readonly maxSubstepSec: number;
  } | null {
    const columbia = this.vehicle.columbia;
    if (this.timeScale <= 16 || this.isFlownByHand() || columbia.spsIgnited) return null;
    if (!this.returnCsm) return null;
    if (columbia.returnCoastElapsedSec < 8.0) return null;

    if (
      this.keyedBurn ||
      this.isReturnCrewTyping() ||
      columbia.isSettling() ||
      this.isTurningPlatform()
    ) {
      return null;
    }
    const pending = this.cislunarComputer.readPendingBurn();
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
      if (vecNorm(this.returnCsm.posEci) <= EARTH_RADIUS + 2_500_000) return null;
      let maxBeforeEvent = Math.min(remaining, beforeCrew);
      const entryStepSec = this.nextEntryStepSec();
      if (entryStepSec !== null) {
        const beforeStep = entryStepSec - COAST_EXIT_BEFORE_CREW_SEC - columbia.returnTimeSec;
        if (beforeStep <= 1e-6) return null;
        maxBeforeEvent = Math.min(maxBeforeEvent, beforeStep);
      }

      const rE = vecNorm(this.returnCsm.posEci);
      const rM = vecNorm(
        vecSub(this.returnCsm.posEci, getMoonStateEci(columbia.returnTimeSec).positionEciM)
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
      this.operationMode === "AUTO" && this.returnCrew.isTyping(this.vehicle.columbia.returnTimeSec)
    );
  }

  private stepReturnHighWarpSubstep(hSec: number): number {
    return this.vehicle.columbia.stepReturnHighWarpSubstep({
      hSec,
      returnMode: this.returnMode,
      propTree: this.vehicle.propTree,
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
      missionTimeSec: this.vehicle.columbia.returnTimeSec,
      progLampLit: this.cislunarComputer.isProgLampLit(),
    };
    for (const action of this.returnCrew.step(seen)) this.executeCommand(action, "CREW");
  }

  private stepReturnEciTick(dtSec: number): number {
    return this.vehicle.columbia.stepReturnEciTick({
      dtSec,
      getReturnMode: () => this.returnMode,
      propTree: this.vehicle.propTree,
      advanceAgcTick: (dt) => this.advanceFixedAgcTick(dt),
      onGroundLoop: () => this.returnGroundLoop(),
      onWorkCrew: () => this.workReturnCrew(),
      onObserveEngineAndBurns: () => {
        this.observeReturnEngine();
        this.workReturnBurns();
      },
      onProgram67: () =>
        this.flightCrew.scheduleEntryMonitor(
          "N67",
          this.vehicle.columbia.returnTimeSec,
          this.returnCrew
        ),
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
    const columbia = this.vehicle.columbia;
    const { engineIgnited } = this.cislunarStep.cislunar;
    if (engineIgnited === columbia.prevCislunarIgnited) return;
    columbia.prevCislunarIgnited = engineIgnited;

    if (engineIgnited) {
      const burn = this.markScheduledBurnLit();
      if (!burn) {
        this.recordEvent(
          "PROP",
          "info",
          "SPS IGNITION — AJ10-137",
          `CMC P40 lit the engine with ${Math.round(this.vehicle.propTree.spsPropKg)} kg of SPS propellant aboard.`
        );
        return;
      }
      const leavingMoon = burn === "TEI";
      this.returnMode = leavingMoon ? "TEI_BURN" : "MCC_RETURN_BURN";
      if (leavingMoon) {
        this.triggerReturnCallout("TEI_IGNITION", columbia.returnTimeSec, columbia.returnGetSec);
      }
      this.recordEvent(
        "PROP",
        "success",
        `${leavingMoon ? "TEI" : "MCC-5"} IGNITION — AJ10-137 SPS`,
        `CMC P40 lit the engine with ${Math.round(this.vehicle.propTree.spsPropKg)} kg of SPS propellant aboard.`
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
      columbia.refreshReturnPrediction(this.returnMode === "LM_JETTISON");
      return;
    }
    this.keyedBurn = null;
    if (this.returnMode === "TEI_BURN") this.finishTransearthInjection();
    else this.finishReturnMidcourse(true);
  }

  private finishTransearthInjection(): void {
    const columbia = this.vehicle.columbia;
    const { positionEnuM, velocityEnuMps, missionTimeSec } = this.cislunarStep.state;
    const gained = `CMC P40 cut off after ${this.cislunarComputer.readAccumulatedDeltaVMps().toFixed(1)} m/s on its accelerometers (${Math.round(this.vehicle.propTree.spsPropKg)} kg SPS prop remaining).`;
    columbia.returnCoastElapsedSec = 0;
    const stuck = computeLunarOrbitElements(
      positionEnuM,
      velocityEnuMps,
      missionTimeSec
    ).isClosedOrbit;
    this.flightCrew.schedulePostBurnCoast(
      stuck ? "TEI_STUCK" : "TEI_COAST",
      columbia.returnTimeSec,
      this.returnCrew
    );
    this.triggerReturnCallout("TEI_CUTOFF", columbia.returnTimeSec, columbia.returnGetSec);

    if (stuck) {
      this.returnMode = "LM_JETTISON";
      columbia.refreshReturnPrediction(true);
      this.recordEvent(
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
    this.recordEvent(
      "PROP",
      "success",
      "TEI CUTOFF — TRANSEARTH COAST INITIATED",
      `${gained} ${this.describeEntryAngle()}`
    );
  }

  private describeEntryAngle(): string {
    const gammaDeg = this.vehicle.columbia.returnPredEi?.entryGammaDeg;
    return gammaDeg === null || gammaDeg === undefined
      ? "This path does not reach the Earth's atmosphere."
      : `Predicted entry angle ${gammaDeg.toFixed(2)} deg.`;
  }

  /** The midcourse correction is over, flown or not: coast on to entry. */
  private finishReturnMidcourse(flown: boolean): void {
    const columbia = this.vehicle.columbia;
    this.returnMode = "TRANSEARTH_COAST";
    columbia.returnCoastElapsedSec = 0;
    this.returnMccCompleted = true;
    columbia.refreshReturnPrediction(false);
    this.flightCrew.schedulePostBurnCoast("MCC5", columbia.returnTimeSec, this.returnCrew);
    if (flown) {
      this.returnMccDeltaVMps = this.cislunarComputer.readAccumulatedDeltaVMps();
      this.triggerReturnCallout("MCC_RETURN", columbia.returnTimeSec, columbia.returnGetSec);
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
    const columbia = this.vehicle.columbia;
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
    if (this.operationMode === "AUTO" && (columbia.lmJettisoned || !this.returnCompanion)) {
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
    const pad = this.crewPads.entryPad();
    const action = this.flightCrew.stepEntryPrep({
      missionTimeSec: this.vehicle.columbia.returnTimeSec,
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
    if (this.activeLeg !== "RETURN" || this.vehicle.columbia.smJettisoned) return;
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
      `${by === "CREW" ? "The crew" : "You"} threw the CM/SM SEP switches. ${this.vehicle.columbia.describeEntryPilot()}`
    );
  }

  /** Cut the modules apart. The capsule keeps the exact motion the ship had. */
  private separateServiceModule(detail: string): void {
    this.ground.received.actedOn("ENTRY_PAD");
    this.returnMode = "SM_JETTISON";
    this.flightCrew.markEntryDone();
    this.vehicle.columbia.separateServiceModule({
      detail,
      propTree: this.vehicle.propTree,
      triggerCallout: (id, missionTimeSec, getSec) =>
        this.triggerReturnCallout(id, missionTimeSec, getSec),
      recordEvent: (kind, severity, title, detailStr) =>
        this.recordEvent(kind, severity, title, detailStr),
    });
    this.flightCrew.scheduleEntryMonitor(
      "N64",
      this.vehicle.columbia.returnTimeSec,
      this.returnCrew
    );
  }

  /**
   * At 400,000 ft the display goes over from inertial axes to the recovery frame at the ship. The
   * capsule, its computer and its clock carry on untouched.
   */
  private performHandoffEntryInterface(): void {
    this.returnMode = "ATMOSPHERIC_ENTRY";
    this.vehicle.handoffCount += 1;
    this.timeScale = clamp(this.timeScale, 0.1, RETURN_ENTRY_STAGE.maxTimeScale);
    this.vehicle.columbia.performEntryInterfaceHandoff({
      resetHistoryOnly: (posEnuM) => this.eventRecorder.resetHistoryOnly(posEnuM),
      triggerCallout: (id, missionTimeSec, getSec) =>
        this.triggerReturnCallout(id, missionTimeSec, getSec),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
    });
  }

  private stepReturnEntryTick(dtSec: number): number {
    this.workReturnCrew();
    const mctsAdvanced = this.vehicle.columbia.stepCapsuleTick({
      dtSec,
      isAtmosphericEntry: true,
      advanceAgcTick: (dt) => this.advanceFixedAgcTick(dt),
      recordPosition: (posM) => this.eventRecorder.recordPosition(posM),
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
      onProgram67: () =>
        this.flightCrew.scheduleEntryMonitor(
          "N67",
          this.vehicle.columbia.returnTimeSec,
          this.returnCrew
        ),
    });
    this.vehicle.columbia.observeAtmosphericEntry(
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
    if (this.returnMode === "ATMOSPHERIC_ENTRY" && this.vehicle.columbia.reentryStep) {
      return this.vehicle.columbia.reentryStep.phase;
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
    const columbia = this.vehicle.columbia;
    const sinceNow = (tSec: number) => Math.max(0, tSec - columbia.returnTimeSec);
    const burning = this.returnMode === "TEI_BURN" || this.returnMode === "MCC_RETURN_BURN";
    if (burning || columbia.spsIgnited) {
      if (!columbia.spsIgnited && this.keyedBurn && !this.keyedBurn.lit)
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

  private buildReturnSnapshot(): ObservatorySnapshot {
    const columbia = this.vehicle.columbia;
    const isEntry = this.returnMode === "ATMOSPHERIC_ENTRY" && columbia.reentryStep !== null;
    const phase = this.getEffectiveReturnPhase();
    const vehicle = isEntry
      ? columbia.reentryStep!.state
      : columbia.buildReturnEciVehicleState(this.vehicle.propTree);
    const reentry = isEntry
      ? columbia.buildCapsuleTelemetry()
      : columbia.buildReturnEciReentryTelemetry(
          this.returnMode,
          this.vehicle.propTree,
          this.returnTeiPlan,
          this.estimateReturnNextEventEtaSec()
        );
    const cislunar = isEntry
      ? undefined
      : columbia.buildReturnEciCislunarTelemetry(this.vehicle.propTree, this.timeScale);
    const companionBodies = columbia.buildReturnCompanionBodies(isEntry);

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
      predictedTrajectoryEnuM: columbia.returnCachedArc,
      perf: { ...this.perf },
    };
  }
}
