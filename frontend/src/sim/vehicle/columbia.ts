/**
 * Physical CSM-107 Columbia (Command & Service Module + Block II CMC COLOSSUS-249).
 *
 * Encapsulates Columbia from Pad 39A through Saturn V launch, Earth Parking Orbit, TLI,
 * TD&E, Translunar Coast, LOI-1/LOI-2, solo lunar orbit coast while Eagle descends/ascends,
 * TEI, Transearth Coast, MCC-5, SM Jettison, Atmospheric Entry, and Pacific Splashdown.
 *
 * Wraps `CislunarPhysicsEngine`, `CmReentryPhysicsEngine`, `LaunchComputerHarness`, and
 * `CislunarComputerHarness` untouched (with `launchCmc` and `cmc` sharing the exact same
 * underlying Block II `AgcCpu` and IMU platform) so all trajectories stay bit-identical.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  AGC_MCT_SEC,
  AgcChannelIds,
  CM_REENTRY_SPEC,
  CSM_SPEC,
  EARTH_RADIUS,
  LUNAR_SOI_RADIUS_M,
  MOON_RADIUS,
  RAD_TO_DEG,
  SIVB_TLI_SPEC,
  ZERO_VEC3,
  formatGet,
  type BurnId,
  type CelestialBodyId,
  type CislunarEngineId,
  type CislunarStackConfig,
  type CislunarTelemetry,
  type CmcStateUplink,
  type CompanionBodyState,
  type ControlMode,
  type CrewSwitchId,
  type DskyKey,
  type GuidancePhase,
  type LvdcAuthority,
  type LvdcSnapshot,
  type ManeuverPad,
  type Mat3,
  type MutableFullVehiclePropellantTree,
  type PerturbationConfig,
  type Quat,
  type RcsJetState,
  type ReentryTelemetry,
  type Vec3,
  type VehicleState6Dof,
} from "../../contracts";
import {
  SELECT_P00_KEYS,
  type ContinuousMilestoneCalloutId,
  type ReentryMilestoneCalloutId,
} from "../../crew";
import type { LvdcOrbitCommand } from "../../lvdc";
import { cislunarCheckpoint, type TrajectoryState } from "../../mission-control";
import {
  CislunarPhysicsEngine,
  CmReentryPhysicsEngine,
  LUNAR_EQUATOR_FRAME,
  clamp,
  computeCduGimbalAngles,
  computeCislunarGravityEci,
  computeSoloCsmDryMassKg,
  createInitialSmRcsJets,
  getMoonStateEci,
  isOccultedByMoon,
  moonInertialToTranquilityEnu,
  quatDerivative,
  quatNormalize,
  quatRotateVec,
  quatToEulerZYX,
  rk4CombineVec3,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecDistance,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
  vecSub,
  type CislunarActuatorCommand,
  type CislunarStepResult,
  type CmReentryStepResult,
} from "../../physics";
import { IDLE_DPS_STATE } from "../ascentLeg";
import { CislunarComputerHarness } from "../cislunarComputerHarness";
import { predictEntryInterfaceEci, type EntryInterfacePrediction } from "../entryPrediction";
import { BURN_NAMES, type RecordEventFn } from "../groundLink";
import { LaunchComputerHarness } from "../launchComputerHarness";

/** Return-leg sub-modes owned by the mission controller and shared with Columbia telemetry. */
export type ReturnSubMode =
  | "LM_JETTISON"
  | "TEI_BURN"
  | "TRANSEARTH_COAST"
  | "MCC_RETURN_BURN"
  | "SM_JETTISON"
  | "ATMOSPHERIC_ENTRY";

/** Free-body ECI state used for undocked Columbia and jettisoned companions. */
export interface FreeBodyEciState {
  posEci: Vec3;
  velEci: Vec3;
  attitude: Quat;
  omegaBody: Vec3;
}

const FLOWN_BY_SIMULATOR = "Flown by the simulator, not yet by the flight computer.";
/** What Columbia's computer runs for after each key pressed as Eagle leaves. */
const COLUMBIA_KEY_MCTS = 20_000;
/** SM RCS propellant at which the jets no longer fire (kg). */
const SM_RCS_EMPTY_KG = 1e-6;
/** S-IVB propellant left when the J-2 can no longer run (kg). */
const S4B_DEPLETED_KG = 1;
/** Farthest splashdown from the ship that still counts as on target (m). */
const RECOVERY_ZONE_RADIUS_M = 25_000;
/** Slowest roll the crew takes for an established PTC (rad/s). */
const PTC_ESTABLISHED_RAD_S = (0.2 * Math.PI) / 180;
/** Rate on any axis under which the CMC has the ship held (rad/s). */
const HELD_RAD_S = (0.15 * Math.PI) / 180;
/** Rate across the roll axis that the CMC goes on taking out in PTC: 3 of its counts (rad/s). */
const PTC_WOBBLE_RAD_S = (0.33 * Math.PI) / 180;
/** Coast time between lightweight AGC monitor updates during high-warp coast (s). */
const COAST_AGC_MONITOR_INTERVAL_SEC = 60.0;
const COAST_AGC_MONITOR_MCTS = 1_000;
/** Deterministic trajectory predictor refresh intervals (s). */
const ACTIVE_PREDICT_INTERVAL_SEC = 5.0;
const COAST_PREDICT_INTERVAL_DEEP_SEC = 600.0;
const COAST_PREDICT_INTERVAL_SOI_SEC = 60.0;

// ---------------------------------------------------------------------------
// Pure 3-Body & Return Trajectory Helpers
// ---------------------------------------------------------------------------

export function stepReturn3BodyEci(
  pos: Vec3,
  vel: Vec3,
  t: number,
  h: number,
  pert: Pick<PerturbationConfig, "j2Gravity">,
  thrustAccelFn?: (p: Vec3, v: Vec3, tEval: number) => Vec3
): { readonly pos: Vec3; readonly vel: Vec3 } {
  const halfH = 0.5 * h;

  const g1 = computeCislunarGravityEci(pos, t, pert);
  const a1 = thrustAccelFn ? vecAdd(g1, thrustAccelFn(pos, vel, t)) : g1;

  const p2 = vecAddScaled(pos, vel, halfH);
  const v2 = vecAddScaled(vel, a1, halfH);
  const g2 = computeCislunarGravityEci(p2, t + halfH, pert);
  const a2 = thrustAccelFn ? vecAdd(g2, thrustAccelFn(p2, v2, t + halfH)) : g2;

  const p3 = vecAddScaled(pos, v2, halfH);
  const v3 = vecAddScaled(vel, a2, halfH);
  const g3 = computeCislunarGravityEci(p3, t + halfH, pert);
  const a3 = thrustAccelFn ? vecAdd(g3, thrustAccelFn(p3, v3, t + halfH)) : g3;

  const p4 = vecAddScaled(pos, v3, h);
  const v4 = vecAddScaled(vel, a3, h);
  const g4 = computeCislunarGravityEci(p4, t + h, pert);
  const a4 = thrustAccelFn ? vecAdd(g4, thrustAccelFn(p4, v4, t + h)) : g4;

  return {
    pos: rk4CombineVec3(pos, vel, v2, v3, v4, h),
    vel: rk4CombineVec3(vel, a1, a2, a3, a4, h),
  };
}

export function predictReturnEciArc(
  pos0: Vec3,
  vel0: Vec3,
  t0: number,
  pert: Pick<PerturbationConfig, "j2Gravity">,
  isLunarOrbit: boolean
): Vec3[] {
  const pts: Vec3[] = [pos0];
  let pos = pos0;
  let vel = vel0;
  let t = t0;
  const eiRadius = EARTH_RADIUS + CM_REENTRY_SPEC.entryInterfaceAltM;

  if (isLunarOrbit) {
    const dt = 150;
    for (let i = 0; i < 48; i++) {
      const next = stepReturn3BodyEci(pos, vel, t, dt, pert);
      pos = next.pos;
      vel = next.vel;
      t += dt;
      pts.push(pos);
    }
    return pts;
  }

  const tEnd = t0 + 80 * 3600;
  let stepsSinceEmit = 0;
  for (let i = 0; i < 640 && t < tEnd && pts.length < 96; i++) {
    const rE = vecNorm(pos);
    if (rE <= eiRadius) break;
    const rM = vecDistance(pos, getMoonStateEci(t).positionEciM);
    const h = rE < 12_000_000 ? 30 : rE < 40_000_000 ? 120 : rM < 10_000_000 ? 90 : 450;
    const next = stepReturn3BodyEci(pos, vel, t, h, pert);
    pos = next.pos;
    vel = next.vel;
    t += h;
    stepsSinceEmit += 1;
    if (stepsSinceEmit >= 4 || vecNorm(pos) <= eiRadius) {
      pts.push(pos);
      stepsSinceEmit = 0;
    }
  }
  return pts;
}

export function predictReturnEntryArc(posEnu: Vec3, splashedDown: boolean): Vec3[] {
  if (splashedDown) return [posEnu];
  const pts: Vec3[] = [posEnu];
  const segments = 18;
  for (let i = 1; i <= segments; i++) {
    const u = i / segments;
    const oneMinusU = 1 - u;
    pts.push([
      posEnu[0] * oneMinusU,
      posEnu[1] * oneMinusU,
      Math.max(0, posEnu[2] * oneMinusU * oneMinusU),
    ]);
  }
  return pts;
}

export function rk4Step3BodyPointMass(
  pos: Vec3,
  vel: Vec3,
  t: number,
  h: number,
  pert: Pick<PerturbationConfig, "j2Gravity">,
  thrustAccelEci: Vec3 = ZERO_VEC3
): { readonly pos: Vec3; readonly vel: Vec3 } {
  const halfH = 0.5 * h;
  const a1 = vecAdd(computeCislunarGravityEci(pos, t, pert), thrustAccelEci);
  const p2 = vecAddScaled(pos, vel, halfH);
  const v2 = vecAddScaled(vel, a1, halfH);
  const a2 = vecAdd(computeCislunarGravityEci(p2, t + halfH, pert), thrustAccelEci);
  const p3 = vecAddScaled(pos, v2, halfH);
  const v3 = vecAddScaled(vel, a2, halfH);
  const a3 = vecAdd(computeCislunarGravityEci(p3, t + halfH, pert), thrustAccelEci);
  const p4 = vecAddScaled(pos, v3, h);
  const v4 = vecAddScaled(vel, a3, h);
  const a4 = vecAdd(computeCislunarGravityEci(p4, t + h, pert), thrustAccelEci);
  return {
    pos: rk4CombineVec3(pos, vel, v2, v3, v4, h),
    vel: rk4CombineVec3(vel, a1, a2, a3, a4, h),
  };
}

// ---------------------------------------------------------------------------
// Columbia (CSM-107 Command & Service Module)
// ---------------------------------------------------------------------------

export interface CislunarTickOptions {
  readonly dtSec: number;
  readonly authority: LvdcAuthority;
  readonly lvdcCmd: LvdcOrbitCommand;
  readonly lvdcSnap: LvdcSnapshot;
  readonly propTree: MutableFullVehiclePropellantTree;
  readonly advanceAgcTick: (dtSec: number) => number;
  readonly onSenseOrbit: (dtSec: number, vehicle: VehicleState6Dof) => void;
  readonly onObserve: () => void;
  readonly recordPosition: (posEciM: Vec3) => void;
}

export interface CislunarHighWarpOptions {
  readonly hSec: number;
  readonly isEpo: boolean;
  readonly isLunarOrb: boolean;
  readonly holdTorqueBodyNm: Vec3 | undefined;
  readonly onAfterPhysics: (result: CislunarStepResult) => void;
  readonly onObserve: () => void;
  readonly recordPosition: (posEciM: Vec3) => void;
}

export interface CislunarEventObserverContext {
  readonly effectivePhase: GuidancePhase;
  readonly isDynamicContinuous: boolean;
  readonly isCircularOrbit: boolean;
  readonly keyedBurn: { readonly pad: ManeuverPad; lit: boolean; cutoffSec: number | null } | null;
  readonly markScheduledBurnLit: () => BurnId | null;
  readonly onActedOnTli: () => void;
  readonly onInjectionComplete: () => void;
  readonly onMcc2Cutoff: (gainedMps: number) => void;
  readonly triggerCallout: (id: ContinuousMilestoneCalloutId) => void;
  readonly recordEvent: RecordEventFn;
}

export interface ReturnEciTickOptions {
  readonly dtSec: number;
  readonly getReturnMode: () => ReturnSubMode;
  readonly propTree: MutableFullVehiclePropellantTree;
  readonly advanceAgcTick: (dtSec: number) => number;
  readonly onGroundLoop: () => void;
  readonly onWorkCrew: () => void;
  readonly onObserveEngineAndBurns: () => void;
  readonly onProgram67: () => void;
  readonly onAutoSeparateAtEi: (detail: string) => void;
  readonly onEntryInterfaceReached: () => void;
  readonly triggerCallout: (
    id: ReentryMilestoneCalloutId,
    missionTimeSec: number,
    getSec: number
  ) => void;
  readonly recordEvent: RecordEventFn;
  readonly recordPosition: (posM: Vec3) => void;
}

/**
 * Physical CSM-107 Columbia vehicle spanning Launch, Cislunar, Undocked Lunar Orbit,
 * Trans-Earth Injection, Transearth Coast, SM Jettison, Atmospheric Entry & Splashdown.
 */
export class Columbia {
  /** Block II AGC Command Module Computer (COLOSSUS-249). */
  public readonly cmc = new CislunarComputerHarness();
  /** The same computer and IMU platform, wired for Saturn V launch. */
  public readonly launchCmc = new LaunchComputerHarness(this.cmc.cpu, () =>
    this.cmc.readPlatform()
  );
  public readonly cislunarPhysics: CislunarPhysicsEngine;
  public readonly reentryPhysics: CmReentryPhysicsEngine;

  // Cislunar & orbital physical state
  public cislunarStep!: CislunarStepResult;
  public reentryStep: CmReentryStepResult | null = null;
  public csmOrbital: FreeBodyEciState | null = null;
  /** Time Columbia's computer has run to while the flight is followed from Eagle, if it flew here. */
  public columbiaRanToSec: number | null = null;
  public hasLiveCsmCompanion = false;
  public cachedCsmCompanionEnu: CompanionBodyState | null = null;

  // Guarded switches thrown since the last tick
  public readonly thrownSwitches = new Set<CrewSwitchId>();
  public lastDockingContactSec: number | null = null;
  public cachedPredictedArc: readonly Vec3[] = [];
  public simTimeSincePredictSec = 0;
  public coastAgcAccumSec = 0;

  // Cislunar event observers
  public prevCislunarPhase: GuidancePhase = "EARTH_ORBIT";
  public prevCislunarIgnited = false;
  public prevCislunarEngine: CislunarEngineId = "NONE";
  public prevStackConfig: CislunarStackConfig = "SIVB_STACK";
  public prevDominantBody: CelestialBodyId = "EARTH";
  public prevLosBehindMoon = false;
  public prevPtcRolling = false;

  // Return & reentry continuous physical state
  public returnCsm: FreeBodyEciState | null = null;
  public returnCompanion: FreeBodyEciState | null = null;
  public returnCompanionKind: "LM_ASCENT" | "SM" | null = null;
  public returnTimeSec = 0;
  public returnGetSec = 0;
  public lmJettisoned = false;
  public smJettisoned = false;
  public spsIgnited = false;
  public spsThrustN = 0;
  public cmRcsPropKg = CM_REENTRY_SPEC.cmRcsPropellantKg;
  public returnPredEi: EntryInterfacePrediction | null = null;
  public returnCoastElapsedSec = 0;
  public returnCoastAgcAccumSec = 0;
  public returnPredictAccumSec = 0;
  public returnCachedArc: readonly Vec3[] = [];

  // Atmospheric entry event observers
  public returnEntryProgId = 0;
  private returnSawBlackout = false;
  private returnBlackoutExitLogged = false;
  private returnDrogueLogged = false;
  private returnMainChutesLogged = false;
  private returnSplashdownLogged = false;

  private perturbations: PerturbationConfig;

  constructor(perturbations: PerturbationConfig) {
    this.perturbations = { ...perturbations };
    this.cislunarPhysics = new CislunarPhysicsEngine(
      cislunarCheckpoint("TLI_FULL"),
      this.perturbations
    );
    this.reentryPhysics = new CmReentryPhysicsEngine(undefined, this.perturbations);
  }

  // -------------------------------------------------------------------------
  // Configuration, Reset & Cockpit Controls
  // -------------------------------------------------------------------------

  public setPerturbations(perturbations: PerturbationConfig): void {
    this.perturbations = { ...perturbations };
    this.cislunarPhysics.setPerturbations(this.perturbations);
  }

  public resetPlatform(platform: Mat3): void {
    this.cmc.resetPlatform(platform);
  }

  public resetSwitches(controlMode: ControlMode): void {
    this.cmc.resetSwitches(controlMode);
  }

  public setModulesSeparated(separated: boolean): void {
    this.cmc.setModulesSeparated(separated);
  }

  public pressDskyKey(key: DskyKey): number {
    return this.cmc.pressDskyKey(key);
  }

  public throwSwitch(id: CrewSwitchId): void {
    this.thrownSwitches.add(id);
  }

  public uplinkState(message: CmcStateUplink): {
    readonly mctsConsumed: number;
    readonly accepted: boolean;
  } {
    const mctsConsumed = this.cmc.uplinkState(message);
    return { mctsConsumed, accepted: this.cmc.hasEntryState() };
  }

  public resetForPreset(): void {
    this.thrownSwitches.clear();
    this.lastDockingContactSec = null;
    this.csmOrbital = null;
    this.columbiaRanToSec = null;
    this.hasLiveCsmCompanion = false;
    this.cachedCsmCompanionEnu = null;
    this.simTimeSincePredictSec = 0;
    this.coastAgcAccumSec = 0;
    this.resetReturnState();
  }

  public resetReturnState(): void {
    this.returnCsm = null;
    this.returnCompanion = null;
    this.returnCompanionKind = null;
    this.returnTimeSec = 0;
    this.returnGetSec = 0;
    this.lmJettisoned = false;
    this.smJettisoned = false;
    this.spsIgnited = false;
    this.spsThrustN = 0;
    this.returnPredEi = null;
    this.cmRcsPropKg = CM_REENTRY_SPEC.cmRcsPropellantKg;
    this.returnCoastElapsedSec = 0;
    this.returnCoastAgcAccumSec = 0;
    this.returnPredictAccumSec = 0;
    this.returnCachedArc = [];
    this.returnEntryProgId = 0;
    this.returnSawBlackout = false;
    this.returnBlackoutExitLogged = false;
    this.returnDrogueLogged = false;
    this.returnMainChutesLogged = false;
    this.returnSplashdownLogged = false;
    this.reentryStep = null;
  }

  public resetCislunarObservers(opts: {
    readonly phase: GuidancePhase;
    readonly ignited: boolean;
    readonly engine: CislunarEngineId;
    readonly stackConfig: CislunarStackConfig;
    readonly dominantBody: CelestialBodyId;
    readonly losBehindMoon: boolean;
    readonly ptcRolling: boolean;
  }): void {
    this.prevCislunarPhase = opts.phase;
    this.prevCislunarIgnited = opts.ignited;
    this.prevCislunarEngine = opts.engine;
    this.prevStackConfig = opts.stackConfig;
    this.prevDominantBody = opts.dominantBody;
    this.prevLosBehindMoon = opts.losBehindMoon;
    this.prevPtcRolling = opts.ptcRolling;
  }

  // -------------------------------------------------------------------------
  // State Queries & Attitude Settling Predicates
  // -------------------------------------------------------------------------

  /** The spacecraft's track, as Mission Control's targeting takes it. */
  public trackSpacecraft(): TrajectoryState {
    const { missionTimeSec, positionEnuM, velocityEnuMps } = this.cislunarStep.state;
    return { tSec: missionTimeSec, posEciM: positionEnuM, velEciMps: velocityEnuMps };
  }

  public trackReturnCsm(): TrajectoryState {
    const { posEci, velEci } = this.returnCsm!;
    return { tSec: this.returnTimeSec, posEciM: posEci, velEciMps: velEci };
  }

  /** The CMC's autopilot has the jets, and they have propellant. */
  public isSteering(): boolean {
    return (
      this.cmc.switches.controlMode !== "MANUAL_DIRECT" &&
      this.cislunarStep.cislunar.smRcsPropellantKg > SM_RCS_EMPTY_KG
    );
  }

  /** Fastest the ship is turning about any of its axes (rad/s). */
  public fastestRateRadPerSec(): number {
    return Math.max(...this.cislunarStep.state.angularVelocityBodyRadPerSec.map(Math.abs));
  }

  /** Turn a long coast step carries on. Rates are the CMC's to remove, so none is dropped here. */
  public driftRates(): Vec3 {
    // What is left once held is a limit cycle about the attitude held, with no net turn
    return this.isSteering() && (this.cmc.isHoldingAttitude() || this.cmc.isAtBurnAttitude())
      ? ZERO_VEC3
      : this.cislunarStep.state.angularVelocityBodyRadPerSec;
  }

  /** The CMC is still damping a turn, or starting the PTC roll: too soon for long steps. */
  public isSettling(): boolean {
    if (!this.isSteering()) return false;
    const [yaw, pitch, roll] = this.cislunarStep.state.angularVelocityBodyRadPerSec;
    const across = Math.max(Math.abs(yaw), Math.abs(pitch));
    if (this.cmc.isRollingForPtc()) {
      return roll < PTC_ESTABLISHED_RAD_S || across > PTC_WOBBLE_RAD_S;
    }
    return this.cmc.isHoldingAttitude() && this.fastestRateRadPerSec() > HELD_RAD_S;
  }

  /** Who has the Command Module's jets now. */
  public entryPilot(): "HAND" | "CMC" | "UNGUIDED" {
    if (this.cmc.switches.controlMode === "MANUAL_DIRECT") return "HAND";
    return this.cmc.hasEntryState() ? "CMC" : "UNGUIDED";
  }

  public describeEntryPilot(): string {
    return {
      HAND: "You have the Command Module's jets on the hand controller: the CMC does not steer.",
      CMC: "The CMC flies the Command Module on its own jets.",
      UNGUIDED:
        "The CMC only stops the Command Module turning: it has no state vector to steer by.",
    }[this.entryPilot()];
  }

  // -------------------------------------------------------------------------
  // Cislunar Stepping & Observation
  // -------------------------------------------------------------------------

  public syncPropTreeFromCislunar(propTree: MutableFullVehiclePropellantTree): void {
    const c = this.cislunarStep.cislunar;
    propTree.s4bPropKg = c.s4bPropellantKg;
    propTree.spsPropKg = c.spsPropellantKg;
    propTree.smRcsPropKg = c.smRcsPropellantKg;
  }

  public refreshCislunarPrediction(forceSnapshotSync: boolean): void {
    this.simTimeSincePredictSec = 0;
    const pred = this.cislunarPhysics.predictTrajectory(80);
    this.cachedPredictedArc = pred.pointsEciM;
    if (forceSnapshotSync || this.cislunarStep) {
      this.cislunarStep = this.cislunarPhysics.getSnapshot(false);
    }
  }

  /** Execute one exact 40 Hz closed-loop Cislunar tick (LVDC + COLOSSUS-249). */
  public stepCislunarTick(opts: CislunarTickOptions): number {
    const { dtSec, authority, lvdcCmd, lvdcSnap, propTree } = opts;

    // Until the spacecraft leaves it, the Saturn obeys its own computer or, on backup, the CMC.
    const flown: CislunarActuatorCommand =
      authority === "LVDC_PRIMARY"
        ? {
            engineId: lvdcCmd.engineId,
            ignited: lvdcCmd.ignited,
            gimbalPitchRad: lvdcCmd.gimbalPitchRad,
            gimbalYawRad: lvdcCmd.gimbalYawRad,
            rcsTorqueCmdBodyNm: lvdcCmd.rcsTorqueCmdBodyNm,
            rcsTranslationCmdBodyN: ZERO_VEC3,
            vgoMps: lvdcSnap.velocityToGoMps,
          }
        : this.cmc.readActuators();
    const actuatorCmd: CislunarActuatorCommand = {
      ...flown,
      separateLv: this.thrownSwitches.has("CSM_LV_SEP"),
      extractLm: this.thrownSwitches.has("SIVB_LM_SEP"),
    };
    this.thrownSwitches.clear();

    const result = this.cislunarPhysics.step(dtSec, actuatorCmd);
    this.cislunarStep = result;
    if (authority !== "DETACHED") opts.onSenseOrbit(dtSec, result.state);
    this.syncPropTreeFromCislunar(propTree);

    this.simTimeSincePredictSec += dtSec;
    if (this.simTimeSincePredictSec >= ACTIVE_PREDICT_INTERVAL_SEC - 1e-9) {
      this.refreshCislunarPrediction(false);
    }

    this.cmc.pushSensors(result.state, result.pipaDeltaPulses, result.cislunar);
    const mctsAdvanced = opts.advanceAgcTick(dtSec);

    opts.onObserve();
    this.cmc.recordTelemetry(mctsAdvanced);
    opts.recordPosition(result.state.positionEnuM);

    return mctsAdvanced;
  }

  /** Execute one deterministic high-warp 3-body Cislunar coast substep. */
  public stepCislunarHighWarpSubstep(opts: CislunarHighWarpOptions): number {
    const { hSec, isEpo, isLunarOrb, holdTorqueBodyNm } = opts;
    const ptcActive = this.cmc.isRollingForPtc();

    const result = this.cislunarPhysics.stepCoast(hSec, {
      ptcRollActive: ptcActive,
      freeTurnRadPerSec: this.driftRates(),
      holdTorqueBodyNm,
    });
    this.cislunarStep = result;

    opts.onAfterPhysics(result);

    // Refresh trajectory predictor deterministically by sim time
    this.simTimeSincePredictSec += hSec;
    const predictInterval =
      isEpo || isLunarOrb
        ? 120.0
        : this.cislunarStep.cislunar.moonDistanceM < LUNAR_SOI_RADIUS_M
          ? COAST_PREDICT_INTERVAL_SOI_SEC
          : COAST_PREDICT_INTERVAL_DEEP_SEC;
    if (this.simTimeSincePredictSec >= predictInterval - 1e-9) {
      this.refreshCislunarPrediction(false);
    }

    // Periodic lightweight AGC monitor slice so DSKY remains live during high-warp coast
    let mctsAdvanced = 0;
    this.coastAgcAccumSec += hSec;
    if (this.coastAgcAccumSec >= COAST_AGC_MONITOR_INTERVAL_SEC - 1e-9) {
      this.coastAgcAccumSec = 0;
      this.cmc.pushSensors(this.cislunarStep.state, [0, 0, 0], this.cislunarStep.cislunar);
      mctsAdvanced = this.cmc.advanceMcts(COAST_AGC_MONITOR_MCTS).mctsAdvanced;
      this.cmc.recordTelemetry(mctsAdvanced);
    }
    this.cmc.runClockOnly(hSec - (mctsAdvanced * 3) / 256_000);

    opts.onObserve();
    opts.recordPosition(this.cislunarStep.state.positionEnuM);
    return mctsAdvanced;
  }

  /** Report Cislunar engine ignition/cutoff, staging, docking contact, SOI, LOS, PTC, and phase events. */
  public observeCislunarEvents(ctx: CislunarEventObserverContext): void {
    const v = this.cislunarStep.state;
    const c = this.cislunarStep.cislunar;

    if (c.engineIgnited && !this.prevCislunarIgnited) {
      this.prevCislunarEngine = c.activeEngine;
      const burn = c.activeEngine === "SPS" ? ctx.markScheduledBurnLit() : null;
      if (c.activeEngine === "J2_TLI") {
        ctx.triggerCallout("TLI_IGNITION");
        ctx.onActedOnTli();
      } else if (burn === "LOI1") ctx.triggerCallout("LOI1_IGNITION");
      else if (burn === "LOI2") ctx.triggerCallout("LOI2_BURN");
      ctx.recordEvent(
        "PROP",
        "success",
        burn
          ? `${BURN_NAMES[burn]} IGNITION — AJ10-137 SPS`
          : c.activeEngine === "SPS"
            ? "SPS IGNITION — AJ10-137"
            : "TLI IGNITION — S-IVB J-2",
        `${c.activeEngine} ignited at T+${v.missionTimeSec.toFixed(1)} s.`
      );
    } else if (c.engineIgnited) {
      this.prevCislunarEngine = c.activeEngine;
    } else if (!c.engineIgnited && this.prevCislunarIgnited) {
      if (this.prevCislunarEngine === "J2_TLI") {
        ctx.triggerCallout("TLI_SECO2");
        const depleted = c.s4bPropellantKg < S4B_DEPLETED_KG;
        ctx.recordEvent(
          "PROP",
          depleted ? "warn" : "success",
          depleted ? "SECO-2 — S-IVB PROPELLANT DEPLETED" : "SECO-2 — TRANSLUNAR INJECTION",
          `Cutoff at T+${v.missionTimeSec.toFixed(1)} s, ${c.earthSpeedMps.toFixed(1)} m/s.`
        );
        ctx.onInjectionComplete();
      } else if (!ctx.keyedBurn?.lit) {
        ctx.recordEvent(
          "PROP",
          "info",
          "SPS CUTOFF",
          `The engine stopped after ${this.cmc.readAccumulatedDeltaVMps().toFixed(1)} m/s on the CMC's accelerometers.`
        );
      } else {
        const gainedMps = this.cmc.readAccumulatedDeltaVMps();
        const { burn } = ctx.keyedBurn.pad;
        ctx.keyedBurn.cutoffSec = v.missionTimeSec;
        if (burn === "MCC2") ctx.onMcc2Cutoff(gainedMps);
        if (burn === "LOI1") ctx.triggerCallout("LOI1_SECO");
        ctx.recordEvent(
          "PROP",
          "success",
          `${BURN_NAMES[burn]} CUTOFF`,
          `CMC P40 cut off after ${gainedMps.toFixed(1)} m/s on its accelerometers.`
        );
      }
      this.refreshCislunarPrediction(true);
      this.prevCislunarEngine = "NONE";
    }
    this.prevCislunarIgnited = c.engineIgnited;

    if (c.stackConfig !== this.prevStackConfig) {
      if (c.stackConfig === "CSM_FREE_TDE") {
        ctx.triggerCallout("TDE_SEP");
        ctx.recordEvent(
          "STAGE",
          "info",
          "CSM SEPARATION & SLA DEPLOY",
          "The crew threw the separation switch: the adapter panels are open and Columbia is loose."
        );
      } else if (c.stackConfig === "CSM_LM_DOCKED") {
        ctx.recordEvent(
          "STAGE",
          "success",
          "EAGLE EXTRACTED FROM THE S-IVB",
          `The crew threw the S-IVB/LM separation switch. ${Math.round(c.smRcsPropellantKg)} kg of SM RCS propellant left.`
        );
      }
      this.prevStackConfig = c.stackConfig;
    }

    const contact = c.dockingContact;
    if (contact && contact.missionTimeSec !== this.lastDockingContactSec) {
      this.lastDockingContactSec = contact.missionTimeSec;
      const how = `Contact at ${contact.closingMps.toFixed(3)} m/s, ${(contact.lateralM * 100).toFixed(1)} cm and ${contact.misalignmentDeg.toFixed(1)}° off.`;
      if (contact.captured) ctx.triggerCallout("TDE_DOCK");
      ctx.recordEvent(
        contact.captured ? "STAGE" : "ALARM",
        contact.captured ? "success" : "warn",
        contact.captured ? "LM-5 EAGLE HARD-DOCKED" : "NO CAPTURE — PROBE BOUNCED OFF",
        contact.captured ? how : `${how} The probe cannot latch at that.`
      );
    }

    if (c.dominantBody !== this.prevDominantBody) {
      if (c.dominantBody === "MOON") {
        const moonDistKm = (vecDistance(v.positionEnuM, c.moonPositionEciM) / 1000).toFixed(0);
        if (ctx.isDynamicContinuous) {
          ctx.triggerCallout("LUNAR_SOI");
        }
        ctx.recordEvent(
          "PHASE",
          "success",
          "LUNAR SPHERE OF INFLUENCE",
          `Entered Lunar SOI at ${moonDistKm} km from Moon; Moon gravity now dominant.`
        );
      }
      this.prevDominantBody = c.dominantBody;
    }

    if (c.losBehindMoon !== this.prevLosBehindMoon) {
      if (c.losBehindMoon) {
        if (ctx.isDynamicContinuous && !ctx.isCircularOrbit) {
          ctx.triggerCallout("FARSIDE_LOS");
        }
        ctx.recordEvent(
          "PHASE",
          "warn",
          "LOSS OF SIGNAL (FAR SIDE)",
          "Passed behind the Moon. No radio contact with Earth."
        );
      } else {
        ctx.recordEvent(
          "PHASE",
          "info",
          "ACQUISITION OF SIGNAL (AOS)",
          "Emerged from behind the Moon — Earth telemetry link restored."
        );
      }
      this.prevLosBehindMoon = c.losBehindMoon;
    }

    const ptcRolling = this.cmc.isRollingForPtc();
    if (ptcRolling && !this.prevPtcRolling) {
      ctx.recordEvent(
        "PHASE",
        "info",
        "PASSIVE THERMAL CONTROL ROLL",
        "V79 has the CMC roll the ship slowly, so that the Sun warms every side alike."
      );
    }
    this.prevPtcRolling = ptcRolling;

    if (ctx.effectivePhase !== this.prevCislunarPhase) {
      if (ctx.effectivePhase === "TRANSLUNAR_COAST") {
        if (ctx.isDynamicContinuous) {
          ctx.triggerCallout("TRANSLUNAR_COAST");
        }
        ctx.recordEvent(
          "PHASE",
          "info",
          "TRANSLUNAR COAST",
          "Engines off, on the way to the Moon."
        );
      }
      this.prevCislunarPhase = ctx.effectivePhase;
    }
  }

  // -------------------------------------------------------------------------
  // Undocked Solo Lunar Orbit (While Eagle Descends / Stays / Ascends)
  // -------------------------------------------------------------------------

  /** Place Columbia into free solo lunar orbit upon undocking and clear any lingering P40 burn. */
  public enterUndockedOrbit(
    columbia: {
      readonly positionEciM: Vec3;
      readonly velocityEciMps: Vec3;
      readonly attitude: Quat;
    },
    missionTimeSec: number,
    recordEvent: RecordEventFn
  ): void {
    this.csmOrbital = {
      posEci: columbia.positionEciM,
      velEci: columbia.velocityEciMps,
      attitude: columbia.attitude,
      omegaBody: ZERO_VEC3,
    };
    // Until they are docked again the simulator turns Columbia, in the place of a hand on the stick
    this.cmc.resetSwitches("MANUAL_DIRECT");
    this.columbiaRanToSec = missionTimeSec;
    const leftInP40 = this.cmc.readPendingBurn();
    if (leftInP40?.armed && leftInP40.tIgnSec !== null) {
      recordEvent(
        "ALARM",
        "warn",
        "COLUMBIA'S BURN WILL NOT BE FLOWN",
        `Columbia's P40 was holding for ignition at ${formatGet(leftInP40.tIgnSec)}. From undocking on Columbia only coasts. With nobody at her DSKY, the simulator puts her CMC back in P00.`
      );
      // Her computer runs on through the landing and must not light the engine at the end of it
      for (const key of SELECT_P00_KEYS) {
        this.cmc.pressDskyKey(key);
        const { mctsAdvanced } = this.cmc.advanceMcts(COLUMBIA_KEY_MCTS);
        this.columbiaRanToSec += mctsAdvanced * AGC_MCT_SEC;
      }
    }
    this.hasLiveCsmCompanion = true;
  }

  /** Propagate undocked Columbia in 3-body ECI lunar orbit. */
  public coastInLunarOrbit(tBeforeSec: number, dtSec: number): void {
    const csm = this.csmOrbital;
    if (!csm) return;
    const next = rk4Step3BodyPointMass(
      csm.posEci,
      csm.velEci,
      tBeforeSec,
      dtSec,
      this.perturbations
    );
    csm.posEci = next.pos;
    csm.velEci = next.vel;
  }

  /** Propagate live overhead Columbia companion and project into `MOON_TRANQUILITY_ENU`. */
  public coastInLunarOrbitAndUpdateEnuCompanion(tNowSec: number, dtSec: number): void {
    if (!this.hasLiveCsmCompanion || !this.csmOrbital) return;
    this.coastInLunarOrbit(tNowSec - dtSec, dtSec);
    const moonNow = getMoonStateEci(tNowSec);
    const csmPosMci = vecSub(this.csmOrbital.posEci, moonNow.positionEciM);
    const csmVelMci = vecSub(this.csmOrbital.velEci, moonNow.velocityEciMps);
    const csmEnu = moonInertialToTranquilityEnu(
      csmPosMci,
      csmVelMci,
      this.csmOrbital.attitude,
      tNowSec
    );
    this.cachedCsmCompanionEnu = {
      id: "csm-columbia",
      label: "CSM-107 Columbia",
      vehicleModel: "CSM_COLUMBIA",
      positionM: csmEnu.positionEnuM,
      velocityMps: csmEnu.velocityEnuMps,
      attitude: csmEnu.attitudeEnu,
      docked: false,
    };
  }

  /** Keep Columbia's computer going, as in any long coast, while the flight is followed from Eagle. */
  public mindComputerWhileUndocked(nowSec: number, attitude: Quat | undefined): void {
    if (this.columbiaRanToSec === null) return;
    if (!attitude || nowSec - this.columbiaRanToSec < COAST_AGC_MONITOR_INTERVAL_SEC) return;
    this.runComputerWhileUndocked(nowSec, attitude);
  }

  /**
   * Columbia falls freely all this time, so her accelerometers have nothing to report, her engine is
   * off and her tanks stay as they were at undocking. As in every long coast here, the computer runs
   * its program for only a few milliseconds a minute and its clock is moved on for the rest.
   */
  public runComputerWhileUndocked(targetSec: number, attitude: Quat): void {
    const elapsedSec = targetSec - this.columbiaRanToSec!;
    this.columbiaRanToSec = targetSec;
    const { state, cislunar } = this.cislunarStep;
    this.cmc.pushSensors({ ...state, missionTimeSec: targetSec, attitude }, ZERO_VEC3, {
      ...cislunar,
      stackConfig: "CSM_FREE_TDE",
      engineIgnited: false,
      engineThrustN: 0,
    });
    const mcts = Math.min(COAST_AGC_MONITOR_MCTS, Math.floor(elapsedSec / AGC_MCT_SEC));
    const { mctsAdvanced } = this.cmc.advanceMcts(mcts);
    this.cmc.runClockOnly(elapsedSec - mctsAdvanced * AGC_MCT_SEC);
  }

  // -------------------------------------------------------------------------
  // Return Leg (TEI, Transearth Coast, MCC-5, SM Jettison, Atmospheric Entry)
  // -------------------------------------------------------------------------

  /** Put Columbia, alone, into the same vehicle model that flew the outbound leg. */
  public flyReturnCsmFrom(csm: FreeBodyEciState, propTree: MutableFullVehiclePropellantTree): void {
    this.prevCislunarIgnited = false;
    this.followReturnCsm(
      this.cislunarPhysics.resetFromExactEciState({
        missionTimeSec: this.returnTimeSec,
        getSec: this.returnGetSec,
        positionEciM: csm.posEci,
        velocityEciMps: csm.velEci,
        attitude: csm.attitude,
        angularVelocityBodyRadPerSec: csm.omegaBody,
        stackConfig: "CSM_FREE_TDE",
        activeEngine: "NONE",
        engineIgnited: false,
        s4bPropellantKg: 0,
        spsPropellantKg: propTree.spsPropKg,
        smRcsPropellantKg: propTree.smRcsPropKg,
        slaPanelsDeployed: true,
        lmDocked: false,
        ptcRollActive: false,
      }),
      propTree
    );
  }

  public followReturnCsm(
    result: CislunarStepResult,
    propTree: MutableFullVehiclePropellantTree
  ): void {
    const { state, cislunar } = result;
    this.cislunarStep = result;
    this.returnCsm = {
      posEci: state.positionEnuM,
      velEci: state.velocityEnuMps,
      attitude: state.attitude,
      omegaBody: state.angularVelocityBodyRadPerSec,
    };
    this.returnTimeSec = state.missionTimeSec;
    this.returnGetSec = state.getSec;
    propTree.spsPropKg = cislunar.spsPropellantKg;
    propTree.smRcsPropKg = cislunar.smRcsPropellantKg;
    this.spsIgnited = cislunar.engineIgnited;
    this.spsThrustN = cislunar.engineThrustN;
  }

  public followCapsule(result: CmReentryStepResult): void {
    this.reentryStep = result;
    this.returnTimeSec = result.state.missionTimeSec;
    this.returnGetSec = result.state.getSec;
    this.cmRcsPropKg = result.reentry.cmRcsPropellantKg;
    const { positionEciM, velocityEciMps, attitudeEci } = this.reentryPhysics.getInertialState();
    this.returnCsm = {
      posEci: positionEciM,
      velEci: velocityEciMps,
      attitude: attitudeEci,
      omegaBody: result.state.angularVelocityBodyRadPerSec,
    };
  }

  public stepCompanion(tBefore: number, dtSec: number): void {
    if (!this.returnCompanion) return;
    const nextComp = stepReturn3BodyEci(
      this.returnCompanion.posEci,
      this.returnCompanion.velEci,
      tBefore,
      dtSec,
      this.perturbations
    );
    this.returnCompanion.posEci = nextComp.pos;
    this.returnCompanion.velEci = nextComp.vel;
    if (vecNorm(this.returnCompanion.omegaBody) > 1e-6) {
      const qDot = quatDerivative(this.returnCompanion.attitude, this.returnCompanion.omegaBody);
      this.returnCompanion.attitude = quatNormalize([
        this.returnCompanion.attitude[0] + qDot[0] * dtSec,
        this.returnCompanion.attitude[1] + qDot[1] * dtSec,
        this.returnCompanion.attitude[2] + qDot[2] * dtSec,
        this.returnCompanion.attitude[3] + qDot[3] * dtSec,
      ]);
    }
  }

  public refreshReturnPrediction(isLunarOrbit: boolean): void {
    const { posEci, velEci } = this.returnCsm!;
    this.returnPredEi = predictEntryInterfaceEci(
      posEci,
      velEci,
      this.returnTimeSec,
      84 * 3600,
      this.perturbations
    );
    this.returnCachedArc = predictReturnEciArc(
      posEci,
      velEci,
      this.returnTimeSec,
      this.perturbations,
      isLunarOrbit
    );
  }

  public stepReturnHighWarpSubstep(opts: {
    readonly hSec: number;
    readonly returnMode: ReturnSubMode;
    readonly propTree: MutableFullVehiclePropellantTree;
    readonly onGroundLoop: () => void;
    readonly recordPosition: (posEciM: Vec3) => void;
  }): number {
    const { hSec, returnMode, propTree } = opts;
    const tBefore = this.returnTimeSec;
    this.followReturnCsm(
      this.cislunarPhysics.stepCoast(hSec, {
        ptcRollActive: this.cmc.isRollingForPtc(),
        freeTurnRadPerSec: this.driftRates(),
      }),
      propTree
    );
    this.stepCompanion(tBefore, hSec);
    const csm = this.returnCsm!;
    this.returnCoastElapsedSec += hSec;
    opts.onGroundLoop();

    // Refresh predicted Entry Interface & trajectory arc periodically
    this.returnPredictAccumSec += hSec;
    const predInterval = returnMode === "LM_JETTISON" ? 180.0 : 1_800.0;
    if (this.returnPredictAccumSec >= predInterval - 1e-9) {
      this.returnPredictAccumSec = 0;
      if (returnMode === "TRANSEARTH_COAST") {
        this.returnPredEi = predictEntryInterfaceEci(
          csm.posEci,
          csm.velEci,
          this.returnTimeSec,
          84 * 3600,
          this.perturbations
        );
      }
      this.returnCachedArc = predictReturnEciArc(
        csm.posEci,
        csm.velEci,
        this.returnTimeSec,
        this.perturbations,
        returnMode === "LM_JETTISON"
      );
    }

    // Lightweight CMC DSKY monitor slice during high-warp coast
    let mctsAdvanced = 0;
    this.returnCoastAgcAccumSec += hSec;
    if (this.returnCoastAgcAccumSec >= COAST_AGC_MONITOR_INTERVAL_SEC - 1e-9) {
      this.returnCoastAgcAccumSec = 0;
      const { state, cislunar } = this.cislunarStep;
      this.cmc.pushSensors(state, [0, 0, 0], cislunar);
      mctsAdvanced = this.cmc.advanceMcts(COAST_AGC_MONITOR_MCTS).mctsAdvanced;
      this.cmc.syncDisplayAlarms();
      this.cmc.recordTelemetry(mctsAdvanced);
    }

    this.cmc.runClockOnly(hSec - (mctsAdvanced * 3) / 256_000);

    opts.recordPosition(csm.posEci);
    return mctsAdvanced;
  }

  public stepReturnEciTick(opts: ReturnEciTickOptions): number {
    const inCapsule = this.smJettisoned;
    if (!inCapsule) opts.onGroundLoop();
    opts.onWorkCrew();

    const mctsAdvanced = this.smJettisoned
      ? this.stepCapsuleTick({
          dtSec: opts.dtSec,
          isAtmosphericEntry: false,
          advanceAgcTick: opts.advanceAgcTick,
          recordPosition: opts.recordPosition,
          recordEvent: opts.recordEvent,
          onProgram67: opts.onProgram67,
        })
      : this.stepReturnCsmTick({
          dtSec: opts.dtSec,
          isLmJettisonMode: opts.getReturnMode() === "LM_JETTISON",
          propTree: opts.propTree,
          advanceAgcTick: opts.advanceAgcTick,
          recordPosition: opts.recordPosition,
          triggerCallout: opts.triggerCallout,
          recordEvent: opts.recordEvent,
          onObserveEngineAndBurns: opts.onObserveEngineAndBurns,
        });
    const csm = this.returnCsm!;

    // Below 400,000 ft the same capsule is shown in the recovery frame
    const modeNow = opts.getReturnMode();
    if (
      (modeNow === "SM_JETTISON" || modeNow === "TRANSEARTH_COAST") &&
      vecNorm(csm.posEci) - EARTH_RADIUS <= CM_REENTRY_SPEC.entryInterfaceAltM
    ) {
      if (!this.smJettisoned) {
        opts.onAutoSeparateAtEi(
          `Nobody had separated the Service Module by 400,000 ft. ${FLOWN_BY_SIMULATOR}`
        );
      }
      opts.onEntryInterfaceReached();
    }
    return mctsAdvanced;
  }

  /** Columbia with its Service Module: the CMC commands every jet and the engine. */
  private stepReturnCsmTick(opts: {
    readonly dtSec: number;
    readonly isLmJettisonMode: boolean;
    readonly propTree: MutableFullVehiclePropellantTree;
    readonly advanceAgcTick: (dtSec: number) => number;
    readonly recordPosition: (posM: Vec3) => void;
    readonly triggerCallout: (
      id: ReentryMilestoneCalloutId,
      missionTimeSec: number,
      getSec: number
    ) => void;
    readonly recordEvent: RecordEventFn;
    readonly onObserveEngineAndBurns: () => void;
  }): number {
    const { dtSec, propTree } = opts;
    const tBefore = this.returnTimeSec;
    this.returnCoastElapsedSec += dtSec;
    if (opts.isLmJettisonMode) {
      this.jettisonLmAscent(opts.triggerCallout, opts.recordEvent);
    }

    const result = this.cislunarPhysics.step(dtSec, this.cmc.readActuators());
    this.followReturnCsm(result, propTree);
    this.stepCompanion(tBefore, dtSec);
    this.cmc.pushSensors(result.state, result.pipaDeltaPulses, result.cislunar);
    const mctsAdvanced = opts.advanceAgcTick(dtSec);
    this.cmc.syncDisplayAlarms();
    this.cmc.recordTelemetry(mctsAdvanced);
    opts.recordPosition(result.state.positionEnuM);

    opts.onObserveEngineAndBurns();
    return mctsAdvanced;
  }

  public jettisonLmAscent(
    triggerCallout: (id: ReentryMilestoneCalloutId, missionTimeSec: number, getSec: number) => void,
    recordEvent: RecordEventFn
  ): void {
    const moonBefore = getMoonStateEci(this.returnTimeSec);
    const csm = this.returnCsm!;
    if (!this.lmJettisoned && this.returnCoastElapsedSec >= 2.0 - 1e-9) {
      this.lmJettisoned = true;
      if (this.returnCompanion) {
        const uRadMoon = vecNormalize(
          vecSub(csm.posEci, moonBefore.positionEciM),
          LUNAR_EQUATOR_FRAME.basisX
        );
        // Gentle pyro separation pulse pushing empty Eagle ascent stage away from Columbia
        this.returnCompanion.velEci = vecAddScaled(this.returnCompanion.velEci, uRadMoon, -0.4);
        this.returnCompanion.omegaBody = [0.02, -0.015, 0.01];
      }
      triggerCallout("LM_JETTISON", this.returnTimeSec, this.returnGetSec);
      recordEvent(
        "STAGE",
        "success",
        "LM-5 ASCENT STAGE JETTISONED",
        "Empty Eagle ascent stage separated in lunar orbit; CM/SM-107 Columbia solo for Trans-Earth Injection."
      );
    }
  }

  /** Cut the modules apart. The capsule keeps the exact motion the ship had. */
  public separateServiceModule(opts: {
    readonly detail: string;
    readonly propTree: MutableFullVehiclePropellantTree;
    readonly triggerCallout: (
      id: ReentryMilestoneCalloutId,
      missionTimeSec: number,
      getSec: number
    ) => void;
    readonly recordEvent: RecordEventFn;
  }): void {
    const csm = this.returnCsm!;
    this.smJettisoned = true;
    opts.propTree.smJettisoned = true;
    this.spsIgnited = false;
    this.spsThrustN = 0;
    this.returnCoastElapsedSec = 0;

    this.reentryPhysics.resetFromExactEntryState(
      csm.posEci,
      csm.velEci,
      csm.attitude,
      csm.omegaBody,
      this.returnTimeSec,
      this.returnGetSec,
      this.cmRcsPropKg,
      0,
      this.perturbations
    );
    // The Service Module backs away on its own jets.
    const bodyZ = quatRotateVec(csm.attitude, [0, 0, 1]);
    const uRadE = vecNormalize(csm.posEci, [0, 0, 1]);
    const side = vecNormalize(vecCross(uRadE, bodyZ), LUNAR_EQUATOR_FRAME.basisZ);
    this.returnCompanion = {
      posEci: vecAddScaled(csm.posEci, bodyZ, -4.0),
      velEci: vecAdd(vecAddScaled(csm.velEci, bodyZ, -0.9), vecScale(side, 0.25)),
      attitude: csm.attitude,
      omegaBody: [0.04, 0.03, -0.02],
    };
    this.returnCompanionKind = "SM";
    this.cmc.setModulesSeparated(true);
    const { platform } = this.cmc.readEntryJets();
    this.followCapsule(this.reentryPhysics.step(0, { platform }));

    opts.triggerCallout("SM_JETTISON", this.returnTimeSec, this.returnGetSec);
    opts.recordEvent("STAGE", "success", "SM-107 SERVICE MODULE JETTISONED", opts.detail);
  }

  /** One tick of the capsule, from separation to the water. Only the CMC's channels fire jets. */
  public stepCapsuleTick(opts: {
    readonly dtSec: number;
    readonly isAtmosphericEntry: boolean;
    readonly advanceAgcTick: (dtSec: number) => number;
    readonly recordPosition: (posM: Vec3) => void;
    readonly recordEvent: RecordEventFn;
    readonly onProgram67: () => void;
  }): number {
    const { dtSec } = opts;
    const tBefore = this.returnTimeSec;
    const result = this.reentryPhysics.step(dtSec, this.cmc.readEntryJets());
    this.followCapsule(result);
    this.stepCompanion(tBefore, dtSec);
    this.returnCoastElapsedSec += dtSec;

    this.cmc.pushEntrySensors(result.state.imu, result.pipaDeltaPulses);
    const mctsAdvanced = opts.advanceAgcTick(dtSec);
    this.cmc.syncDisplayAlarms();
    this.cmc.recordTelemetry(mctsAdvanced);
    opts.recordPosition(
      opts.isAtmosphericEntry ? result.state.positionEnuM : this.returnCsm!.posEci
    );
    this.noteEntryProgram(opts.recordEvent, opts.onProgram67);
    return mctsAdvanced;
  }

  /** Log each program the CMC goes on to, and call up `N67` for the final phase. */
  private noteEntryProgram(recordEvent: RecordEventFn, onProgram67: () => void): void {
    const { progId } = this.cmc.readProgramState();
    if (progId === this.returnEntryProgId) return;
    this.returnEntryProgId = progId;
    const meaning: Readonly<Record<number, readonly [noticed: string, does: string]>> = {
      63: ["Entry preparation.", "The CMC turns the heat shield into the flight path."],
      64: ["The CMC felt 0.05 g.", "It holds lift up through the pull-out."],
      65: ["The capsule has pulled out.", "The CMC steers for the range the ship needs."],
      67: ["Final phase.", "The CMC flies down its reference trajectory."],
    };
    if (!(progId in meaning)) return;
    const [noticed, does] = meaning[progId];
    const detail = this.entryPilot() === "CMC" ? does : this.describeEntryPilot();
    recordEvent("PHASE", "info", `CMC PROGRAM ${progId}`, `${noticed} ${detail}`);
    if (progId === 67) onProgram67();
  }

  /**
   * At 400,000 ft the display goes over from inertial axes to the recovery frame at the ship. The
   * capsule, its computer and its clock carry on untouched.
   */
  public performEntryInterfaceHandoff(opts: {
    readonly resetHistoryOnly: (posEnuM: Vec3) => void;
    readonly triggerCallout: (
      id: ReentryMilestoneCalloutId,
      missionTimeSec: number,
      getSec: number
    ) => void;
    readonly recordEvent: RecordEventFn;
  }): void {
    const { state, reentry } = this.reentryStep!;
    this.returnCompanion = null;
    this.returnCompanionKind = null;
    this.returnCoastElapsedSec = 0;
    this.returnCachedArc = predictReturnEntryArc(state.positionEnuM, false);
    opts.resetHistoryOnly(state.positionEnuM);

    opts.triggerCallout("ENTRY_INTERFACE", this.returnTimeSec, this.returnGetSec);
    opts.recordEvent(
      "STAGE",
      "success",
      "HANDOFF — EARTH ENTRY INTERFACE (400,000 FT)",
      `ECI -> Pacific Recovery ENU at alt ${(reentry.earthAltitudeM / 1_000).toFixed(2)} km, speed ${Math.round(reentry.earthSpeedMps)} m/s, FPA ${reentry.flightPathAngleDeg.toFixed(2)} deg. ${this.describeEntryPilot()}`
    );
  }

  /** Refresh atmospheric entry predicted arc and log blackout, chutes, and splashdown events. */
  public observeAtmosphericEntry(
    dtSec: number,
    triggerCallout: (id: ReentryMilestoneCalloutId, missionTimeSec: number, getSec: number) => void,
    recordEvent: RecordEventFn
  ): void {
    const res = this.reentryStep!;

    // 1. Refresh predicted atmospheric entry arc periodically
    this.returnPredictAccumSec += dtSec;
    if (this.returnPredictAccumSec >= 2.0 - 1e-9) {
      this.returnPredictAccumSec = 0;
      this.returnCachedArc = predictReturnEntryArc(
        res.state.positionEnuM,
        res.reentry.splashedDown
      );
    }

    // 2. Report what happens to the capsule
    if (res.reentry.commBlackout && !this.returnSawBlackout) {
      this.returnSawBlackout = true;
      triggerCallout("ENTRY_BLACKOUT", res.state.missionTimeSec, res.state.getSec);
      recordEvent(
        "PHASE",
        "warn",
        "S-BAND COMMUNICATIONS BLACKOUT",
        `Ionized plasma sheath exceeding ${CM_REENTRY_SPEC.blackoutHeatFluxThresholdWcm2} W/cm^2. No radio contact.`
      );
    }

    if (!res.reentry.commBlackout && this.returnSawBlackout && !this.returnBlackoutExitLogged) {
      this.returnBlackoutExitLogged = true;
      triggerCallout("BLACKOUT_EXIT", res.state.missionTimeSec, res.state.getSec);
      recordEvent(
        "PHASE",
        "success",
        "AOS — COMMUNICATIONS BLACKOUT EXIT",
        `Signal restored! Peak G ${res.reentry.peakGLoad.toFixed(2)} G, range to USS Hornet ${(res.reentry.rangeToHornetM / 1_000).toFixed(1)} km.`
      );
    }

    if (res.reentry.drogueDeployed && !this.returnDrogueLogged) {
      this.returnDrogueLogged = true;
      triggerCallout("DROGUE_DEPLOY", res.state.missionTimeSec, res.state.getSec);
      recordEvent(
        "STAGE",
        "success",
        "DROGUE PARACHUTES DEPLOYED (24,000 FT)",
        `Two 5.0 m conical ribbon drogues deployed at alt ${Math.round(res.reentry.earthAltitudeM)} m, speed ${Math.round(res.reentry.earthSpeedMps)} m/s.`
      );
    }

    if (res.reentry.mainChutesDeployed && !this.returnMainChutesLogged) {
      this.returnMainChutesLogged = true;
      triggerCallout("MAIN_CHUTES", res.state.missionTimeSec, res.state.getSec);
      recordEvent(
        "STAGE",
        "success",
        "MAIN RINGSAIL PARACHUTES DEPLOYED (10,000 FT)",
        `Three 25.4 m orange-and-white Ringsail main parachutes deployed at alt ${Math.round(res.reentry.earthAltitudeM)} m.`
      );
    }

    if (res.reentry.splashedDown && !this.returnSplashdownLogged) {
      this.returnSplashdownLogged = true;
      triggerCallout("SPLASHDOWN", res.state.missionTimeSec, res.state.getSec);
      const missM = res.reentry.rangeToHornetM;
      const onTarget = missM <= RECOVERY_ZONE_RADIUS_M;
      recordEvent(
        "CONTACT",
        onTarget ? "success" : "warn",
        onTarget
          ? "SPLASHDOWN — USS HORNET RECOVERY ZONE"
          : `SPLASHDOWN — ${Math.round(missM / 1_000)} KM FROM USS HORNET`,
        `Water contact at ${(res.reentry.splashdownSpeedMps ?? 0).toFixed(2)} m/s, ${(missM / 1_000).toFixed(1)} km from the ship, peak ${res.reentry.peakGLoad.toFixed(2)} G, AVCOAT ablated ${res.reentry.avcoatAblatedKg.toFixed(1)} kg.`
      );
    }
  }

  // -------------------------------------------------------------------------
  // Return & Reentry Telemetry Projections
  // -------------------------------------------------------------------------

  public buildReturnEciVehicleState(propTree: MutableFullVehiclePropellantTree): VehicleState6Dof {
    const csm = this.returnCsm!;
    const rE = vecNorm(csm.posEci);
    const vE = vecNorm(csm.velEci);
    const radialSpeedE = rE > 1 ? vecDot(csm.posEci, csm.velEci) / rE : 0;
    const horizSpeedE = Math.sqrt(Math.max(0, vE * vE - radialSpeedE * radialSpeedE));
    if (this.smJettisoned && this.reentryStep) {
      const altitudeM = Math.max(0, rE - EARTH_RADIUS);
      return {
        ...this.reentryStep.state,
        positionEnuM: csm.posEci,
        velocityEnuMps: csm.velEci,
        attitude: quatNormalize(csm.attitude),
        eulerAnglesRad: quatToEulerZYX(csm.attitude),
        altitudeM,
        verticalSpeedMps: radialSpeedE,
        horizontalSpeedMps: horizSpeedE,
        slantRangeToTargetM: altitudeM,
        downrangeToTargetM: altitudeM,
        crossrangeToTargetM: 0,
      };
    }
    const dryMassKg = computeSoloCsmDryMassKg(propTree.smRcsPropKg);
    const totalMassKg = dryMassKg + propTree.spsPropKg;
    const cdu = computeCduGimbalAngles(csm.attitude);
    const baseJets = createInitialSmRcsJets("CSM_FREE_TDE");
    const hasRcsProp = propTree.smRcsPropKg > 1e-6;
    const ch5 = this.cmc.cpu.getChannel(AgcChannelIds.CHAN_PYJETS);
    const ch6 = this.cmc.cpu.getChannel(AgcChannelIds.CHAN_ROLLJETS);
    const rcsJets: RcsJetState[] = baseJets.map((jet) => {
      const chWord = jet.channel === AgcChannelIds.CHAN_ROLLJETS ? ch6 : ch5;
      const firing = hasRcsProp && (chWord & jet.bitMask) !== 0;
      return {
        ...jet,
        firing,
        thrustN: firing ? CSM_SPEC.smRcsJetThrustN : 0,
        dutyCycle: firing ? 1 : 0,
      };
    });

    return {
      missionTimeSec: this.returnTimeSec,
      getSec: this.returnGetSec,
      positionEnuM: csm.posEci,
      velocityEnuMps: csm.velEci,
      accelerationEnuMps2: ZERO_VEC3,
      attitude: quatNormalize(csm.attitude),
      angularVelocityBodyRadPerSec: csm.omegaBody,
      eulerAnglesRad: quatToEulerZYX(csm.attitude),
      altitudeM: Math.max(0, rE - EARTH_RADIUS),
      terrainElevationM: 0,
      verticalSpeedMps: radialSpeedE,
      horizontalSpeedMps: horizSpeedE,
      slantRangeToTargetM: Math.max(0, rE - EARTH_RADIUS),
      downrangeToTargetM: Math.max(0, rE - EARTH_RADIUS),
      crossrangeToTargetM: 0,
      mass: {
        dryMassKg,
        totalMassKg,
        cgBodyM: [0, 0, 5.0],
        inertiaDiagKgM2: [35_000, 35_000, 18_000],
        inertiaProductsKgM2: ZERO_VEC3,
      },
      propellant: {
        dpsFuelKg: 0,
        dpsOxidizerKg: 0,
        dpsPropellantTotalKg: 0,
        dpsPropellantInitialKg: 0,
        dpsPropellantPct: 0,
        hoverSecondsRemaining: 0,
        rcsPropellantKg: propTree.smRcsPropKg,
        rcsPropellantInitialKg: CSM_SPEC.smRcsPropellantInitialKg,
        sloshAngleRad: [0, 0],
        lowLevelLight: false,
      },
      dps: IDLE_DPS_STATE,
      rcsJets,
      legs: [],
      imu: {
        gimbalAnglesRad: cdu.gimbalAnglesRad,
        gimbalLockWarning: cdu.gimbalLockWarning,
        sensedAccelBodyMps2: ZERO_VEC3,
        pipaVelocityAccumMps: ZERO_VEC3,
        pipaPulsesTotal: ZERO_VEC3,
        bodyRatesRadPerSec: csm.omegaBody,
      },
      radar: {
        powered: false,
        antennaPosition: 1,
        rangeLock: false,
        velocityLock: false,
        altitudeM: null,
        slantRangeM: null,
        velocityBodyMps: null,
        beams: [],
        dataGood: false,
        signalStrength: 0,
      },
      contactLight: false,
      touchdownStatus: "IN_FLIGHT",
      touchdownVerticalSpeedMps: null,
      touchdownHorizontalSpeedMps: null,
      touchdownTiltDeg: null,
    };
  }

  public buildReturnEciCislunarTelemetry(
    propTree: MutableFullVehiclePropellantTree,
    timeScale: number
  ): CislunarTelemetry {
    const csm = this.returnCsm!;
    const moon = getMoonStateEci(this.returnTimeSec);
    const rE = vecNorm(csm.posEci);
    const vE = vecNorm(csm.velEci);
    const relMoonPos = vecSub(csm.posEci, moon.positionEciM);
    const relMoonVel = vecSub(csm.velEci, moon.velocityEciMps);
    const moonDistM = vecNorm(relMoonPos);
    const dominantBody: CelestialBodyId = moonDistM < LUNAR_SOI_RADIUS_M ? "MOON" : "EARTH";

    const flown = this.smJettisoned ? null : this.cislunarStep.cislunar;

    return {
      stackConfig: "CSM_FREE_TDE",
      activeEngine: this.spsIgnited ? "SPS" : "NONE",
      engineIgnited: this.spsIgnited,
      engineThrustN: this.spsThrustN,
      engineIspSec: this.spsIgnited ? CSM_SPEC.spsIspVacSec : 0,
      gimbalPitchRad: flown?.gimbalPitchRad ?? 0,
      gimbalYawRad: flown?.gimbalYawRad ?? 0,
      s4bPropellantKg: 0,
      s4bPropellantInitialKg: SIVB_TLI_SPEC.initialPropellantKg,
      spsPropellantKg: this.smJettisoned ? 0 : propTree.spsPropKg,
      spsPropellantInitialKg: CSM_SPEC.spsPropellantLoadedKg,
      smRcsPropellantKg: this.smJettisoned ? 0 : propTree.smRcsPropKg,
      dominantBody,
      earthDistanceM: rE,
      earthAltitudeM: Math.max(0, rE - EARTH_RADIUS),
      earthSpeedMps: vE,
      moonPositionEciM: moon.positionEciM,
      moonVelocityEciMps: moon.velocityEciMps,
      moonDistanceM: moonDistM,
      moonAltitudeM: Math.max(0, moonDistM - MOON_RADIUS),
      moonRelativeSpeedMps: vecNorm(relMoonVel),
      lunarPeriluneAltM: null,
      timeToPeriluneSec: null,
      losBehindMoon: isOccultedByMoon(csm.posEci, moon.positionEciM),
      slaPanelsDeployed: true,
      lmDocked: false,
      dockingRangeM: this.returnCompanion
        ? vecDistance(csm.posEci, this.returnCompanion.posEci)
        : 0,
      dockingClosureMps: 0,
      vgoMps: flown?.vgoMps ?? 0,
      burnDurationSec: flown?.burnDurationSec ?? 0,
      ptcRollActive: flown?.ptcRollActive ?? false,
      coastIntegratorActive: timeScale > 16,
    };
  }

  /** The capsule's telemetry, with the bank angle the CMC is flying to. */
  public buildCapsuleTelemetry(): ReentryTelemetry {
    const { reentry } = this.reentryStep!;
    const steering = !reentry.drogueDeployed;
    return {
      ...reentry,
      commandedBankAngleDeg: steering ? this.cmc.readCommandedBankDeg() : 0,
    };
  }

  public buildReturnEciReentryTelemetry(
    returnMode: ReturnSubMode,
    propTree: MutableFullVehiclePropellantTree,
    teiPlan: ManeuverPad | null,
    nextEventEtaSec: number | null
  ): ReentryTelemetry {
    const csm = this.returnCsm!;
    const rE = vecNorm(csm.posEci);
    const vE = vecNorm(csm.velEci);
    const fpaDeg =
      rE > 1 && vE > 1
        ? Math.asin(clamp(vecDot(csm.posEci, csm.velEci) / (rE * vE), -1, 1)) * RAD_TO_DEG
        : 0;
    if (this.smJettisoned) {
      return {
        ...this.buildCapsuleTelemetry(),
        earthSpeedMps: vE,
        flightPathAngleDeg: fpaDeg,
        predictedEntryPerigeeAltM: this.returnPredEi?.vacuumPerigeeAltM ?? null,
        predictedEntryGammaDeg: this.returnPredEi?.entryGammaDeg ?? null,
      };
    }
    const burning =
      returnMode === "TEI_BURN" || returnMode === "MCC_RETURN_BURN" || this.spsIgnited;
    const teiVgoMps = burning
      ? this.cislunarStep.cislunar.vgoMps
      : returnMode === "LM_JETTISON" && teiPlan
        ? teiPlan.deltaVMps
        : 0;
    const teiBurnTimeRemSec = burning && this.spsIgnited ? (nextEventEtaSec ?? 0) : 0;

    return {
      lmJettisoned: this.lmJettisoned,
      smJettisoned: false,
      spsIgnited: this.spsIgnited,
      spsThrustN: this.spsThrustN,
      spsPropellantKg: propTree.spsPropKg,
      teiVgoMps,
      teiBurnTimeRemSec,
      earthDistanceM: rE,
      earthAltitudeM: Math.max(0, rE - EARTH_RADIUS),
      earthSpeedMps: vE,
      flightPathAngleDeg: fpaDeg,
      predictedEntryPerigeeAltM: this.returnPredEi?.vacuumPerigeeAltM ?? null,
      predictedEntryGammaDeg: this.returnPredEi?.entryGammaDeg ?? null,
      machNumber: 0,
      dynamicPressurePa: 0,
      gLoad: 0,
      peakGLoad: 0,
      bankAngleDeg: 0,
      commandedBankAngleDeg: 0,
      liftToDrag: 0,
      heatFluxWcm2: 0,
      heatLoadJcm2: 0,
      heatShieldTempK: 300,
      avcoatAblatedKg: 0,
      plasmaIntensity: 0,
      commBlackout: false,
      drogueDeployed: false,
      drogueDeployFrac: 0,
      mainChutesDeployed: false,
      mainChutesDeployFrac: 0,
      splashedDown: false,
      splashdownSpeedMps: null,
      rangeToHornetM: Math.max(0, rE - EARTH_RADIUS),
      cmRcsPropellantKg: this.cmRcsPropKg,
      cmRcsPropellantInitialKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
    };
  }

  public buildReturnCompanionBodies(isEntry: boolean): CompanionBodyState[] {
    const companionBodies: CompanionBodyState[] = [];
    if (!isEntry && this.returnCompanion) {
      if (this.returnCompanionKind === "LM_ASCENT") {
        companionBodies.push({
          id: "lm-ascent-jettisoned",
          label: "LM-5 ASCENT STAGE (JETTISONED)",
          vehicleModel: "LM_EAGLE_ASCENT",
          positionM: this.returnCompanion.posEci,
          velocityMps: this.returnCompanion.velEci,
          attitude: this.returnCompanion.attitude,
          docked: !this.lmJettisoned,
        });
      } else if (this.returnCompanionKind === "SM" && this.smJettisoned) {
        companionBodies.push({
          id: "sm-jettisoned",
          label: "SM-107 SERVICE MODULE (JETTISONED)",
          vehicleModel: "CSM_COLUMBIA",
          positionM: this.returnCompanion.posEci,
          velocityMps: this.returnCompanion.velEci,
          attitude: this.returnCompanion.attitude,
          docked: false,
        });
      }
    }
    return companionBodies;
  }
}
