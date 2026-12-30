/**
 * Physical LM-5 Eagle (Lunar Module Descent & Ascent Stages + Block II LGC LUMINARY-099).
 *
 * Encapsulates Eagle across its entire flight lifecycle:
 * - Free-flight lunar orbit after undocking from Columbia (landing gear unfold, DOI burn,
 *   DOI -> PDI transfer coast, P63 Average-G startup)
 * - Powered Descent to Statio Tranquillitatis (P63 / P64 / P65 / P66 / P68, Rendezvous Radar
 *   cycle-stealing interference, LPD redesignation, ROD clicks, live overhead Columbia tracking)
 * - Tranquility Base surface stay, Lunar Ascent staging, Coelliptic Rendezvous, and Hard Dock
 *
 * Wraps `LmOrbitPhysicsEngine`, `LmPhysicsEngine`, `AscentLeg`, `LuminaryLgcHarness`, and
 * `RendezvousRadarInterference` untouched so all trajectories remain bit-identical.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  EARTH_RADIUS,
  MOON_RADIUS,
  P63_REFUSAL_ALARMS,
  ZERO_VEC3,
  formatAlarmCode,
  programAlarmMeaning,
  type CislunarTelemetry,
  type CompanionBodyState,
  type ControlMode,
  type CrewSwitchId,
  type DescentPad,
  type GuidancePhase,
  type ManeuverPad,
  type MutableFullVehiclePropellantTree,
  type OperationMode,
  type PerturbationConfig,
  type PoweredDescentPreset,
  type Quat,
  type TerrainPatchMeta,
  type Vec3,
  type VehicleState6Dof,
} from "../../contracts";
import type { ContinuousMilestoneCalloutId } from "../../crew";
import { FLIGHT_PLAN } from "../../mission-control";
import {
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_RCS_PROP_INITIAL_KG,
  LmOrbitPhysicsEngine,
  LmPhysicsEngine,
  clamp,
  computeLunarOrbitElements,
  createPresetInitialState,
  getMoonStateEci,
  getTerrainMeta,
  isOccultedByMoon,
  landingSitePlatform,
  moonInertialToTranquilityEnu,
  predictCislunarTrajectoryEci,
  quatToEulerZYX,
  vecAddScaled,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
  vecSub,
} from "../../physics";
import { AscentLeg, type AscentLegHost, type AscentLegStart } from "../ascentLeg";
import { LuminaryLgcHarness } from "../computerHarness";
import type { RecordEventFn } from "../groundLink";
import { RendezvousRadarInterference } from "../rendezvousRadar";
import { rk4Step3BodyPointMass, type Columbia, type FreeBodyEciState } from "./columbia";

/** The landing-site alignment Eagle's platform is given before undocking. */
export const LM_PLATFORM = landingSitePlatform(FLIGHT_PLAN.landingSec);

/** Landing gear deployment duration during LM_UNDOCKING (s). */
export const LM_GEAR_DEPLOY_DURATION_SEC = 25.0;

/** Tranquility Base touchdown hold in `P68_LANDED` before seamless transition to Stage 4 `SURFACE_STAY` (s). */
export const LANDED_HOLD_BEFORE_ASCENT_SEC = 15.0;

/** Viewing hold in `DOCKED_LUNAR_ORBIT` before seamless `ASCENT -> RETURN` handoff (s). */
export const DOCKED_HOLD_BEFORE_RETURN_SEC = 15.0;

/** How long the crew stays after cutoff, or waits for a late ignition, before moving on (s). */
const BURN_WATCH_SEC = 30;
/** One revolution of a low lunar orbit (s). In orbit, a burn can always be put off by one. */
const LUNAR_REVOLUTION_SEC = 7_100;
/** Coast time between lightweight AGC monitor updates during high-warp LM coast (s). */
const COAST_AGC_MONITOR_INTERVAL_SEC = 60.0;
const COAST_AGC_MONITOR_MCTS = 1_000;

/** Predict Eagle's lunar orbital arc in `EARTH_INERTIAL`. */
export function predictOrbitalLunarArcEci(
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

export interface EagleEnterFreeFlightOptions {
  readonly missionTimeSec: number;
  readonly positionEciM: Vec3;
  readonly velocityEciMps: Vec3;
  readonly attitude: Quat;
  readonly propTree: MutableFullVehiclePropellantTree;
}

export interface EagleOrbitalTickOptions {
  readonly dtSec: number;
  readonly isUndocking: boolean;
  readonly isDoiBurn: boolean;
  readonly isLost: boolean;
  readonly cislunarStepState: VehicleState6Dof;
  readonly propTree: MutableFullVehiclePropellantTree;
  readonly coastColumbia: (dtSec: number) => void;
  readonly stepUplinkWord: (dtSec: number) => number | null;
  readonly advanceAgcTick: (dtSec: number) => number;
  readonly triggerCallout: (id: ContinuousMilestoneCalloutId) => void;
  readonly recordEvent: RecordEventFn;
  readonly recordPosition: (posEciM: Vec3) => void;
  readonly onUndockingStep: () => void;
  readonly onDoiBurnStep: (lm: LmOrbitPhysicsEngine, dtSec: number) => void;
  readonly onOrbitWatch: (dtSec: number) => void;
}

export interface EagleHighWarpCoastOptions {
  readonly hSec: number;
  readonly cislunarStepState: VehicleState6Dof;
  readonly propTree: MutableFullVehiclePropellantTree;
  readonly coastColumbia: (hSec: number) => void;
  readonly recordEvent: RecordEventFn;
  readonly recordPosition: (posEciM: Vec3) => void;
  readonly onOrbitWatch: (hSec: number) => void;
}

export interface EagleWatchOrbitOptions {
  readonly dtSec: number;
  readonly isDoiCoastToPdi: boolean;
  readonly getDescentPad: () => DescentPad | null;
  readonly onMoonImpact: () => void;
  readonly onHandoff2: (lm: LmOrbitPhysicsEngine) => void;
  readonly onEagleGroundLoop: (lm: LmOrbitPhysicsEngine) => void;
  readonly isStillDoiCoastToPdi: () => boolean;
  readonly onGiveUpDescent: (reason: string) => void;
  readonly recordEvent: RecordEventFn;
}

export interface EagleWatchDoiOptions {
  readonly lm: LmOrbitPhysicsEngine;
  readonly dtSec: number;
  readonly keyedBurn: { readonly pad: ManeuverPad; lit: boolean; cutoffSec: number | null };
  readonly propTree: MutableFullVehiclePropellantTree;
  readonly onDoiIgnited: (missionTimeSec: number) => void;
  readonly onDoiNotFlown: () => void;
  readonly onDoiCutoff: (periluneSec: number) => void;
  readonly triggerCallout: (id: ContinuousMilestoneCalloutId) => void;
  readonly recordEvent: RecordEventFn;
}

export interface EagleDescentTickOptions {
  readonly dtSec: number;
  readonly operationMode: OperationMode;
  readonly columbia: Columbia;
  readonly propTree: MutableFullVehiclePropellantTree;
  readonly stepDescentCrew: (
    descentElapsedSec: number,
    progLampLit: boolean,
    onSurface: boolean
  ) => void;
  readonly advanceAgcTick: (dtSec: number) => number;
  readonly onPdiIgnited: () => void;
  readonly onGiveUpDescent: (reason: string) => void;
  readonly onObserveDescent: () => void;
  readonly recordDescentPosition: (vehicle: VehicleState6Dof) => void;
  readonly onSurfaceStayReady: () => void;
  readonly recordEvent: RecordEventFn;
}

export interface EagleAscentTickOptions {
  readonly dtSec: number;
  readonly operationMode: OperationMode;
  readonly onEnteredOrbit: (displayPositionM: Vec3) => void;
  readonly recordPosition: (displayPositionM: Vec3) => void;
  readonly onFollowAscent: (dtSec: number) => void;
}

/**
 * Physical LM-5 Eagle lunar module spanning orbital free-flight, powered descent,
 * surface stay, lunar ascent, rendezvous, and hard docking.
 */
export class Eagle {
  /** Block II AGC Lunar Module Guidance Computer (LUMINARY-099). */
  public readonly lgc = new LuminaryLgcHarness();
  public readonly descentPhysics: LmPhysicsEngine;
  public readonly rendezvousRadar = new RendezvousRadarInterference();
  public readonly terrainMeta: TerrainPatchMeta = getTerrainMeta();

  // Active physical phase engines / states
  public orbitPhysics: LmOrbitPhysicsEngine | null = null;
  public descentVehicle!: VehicleState6Dof;
  public ascentLeg: AscentLeg | null = null;

  // Orbital, descent & ascent lifecycle state
  public gearDeployElapsedSec = 0;
  public gearLockedLogged = false;
  public doiBurnDurationSec = 0;
  public doiMissed = false;
  public pdiEstimatedTimeSec: number | null = null;
  public pdiStartTimeSec = 0;
  public landedStayElapsedSec = 0;
  public dockedHoldElapsedSec = 0;
  /** P63 was running in orbit when last seen, on its way to ignition. */
  public eagleInP63 = false;
  /** Why P63 last ended before ignition, unless it has been selected again since. */
  public p63Ended: string | null = null;
  /** Last LGC alarm logged in orbit, with the restart count then. */
  public eagleAlarm: { readonly code: number; readonly restarts: number } | null = null;
  /** Powered descent has a scheduled ignition that has not happened yet. */
  public awaitingPdi = false;
  /** The descent leg has logged that the ignition time passed without a burn. */
  public descentGivenUp = false;
  public hasLiveCsmCompanion = false;
  public cachedCsmCompanionEnu: CompanionBodyState | null = null;

  // Eagle's own orbital coast accumulators & predicted trajectory cache (isolated from Columbia)
  public coastAgcAccumSec = 0;
  public simTimeSincePredictSec = 0;
  public cachedPredictedArc: readonly Vec3[] = [];

  private perturbations: PerturbationConfig;

  constructor(perturbations: PerturbationConfig) {
    this.perturbations = { ...perturbations };
    this.descentPhysics = new LmPhysicsEngine("PDI_FULL", this.perturbations);
  }

  // -------------------------------------------------------------------------
  // Configuration, Reset & State Queries
  // -------------------------------------------------------------------------

  public setPerturbations(perturbations: PerturbationConfig): void {
    this.perturbations = { ...perturbations };
    this.descentPhysics.setPerturbations(this.perturbations);
    this.ascentLeg?.setPerturbations(this.perturbations);
  }

  public resetForPreset(): void {
    this.orbitPhysics = null;
    this.ascentLeg = null;
    this.gearDeployElapsedSec = 0;
    this.gearLockedLogged = false;
    this.doiBurnDurationSec = 0;
    this.doiMissed = false;
    this.pdiEstimatedTimeSec = null;
    this.pdiStartTimeSec = 0;
    this.landedStayElapsedSec = 0;
    this.dockedHoldElapsedSec = 0;
    this.resetMissionControlState();
    this.descentGivenUp = false;
    this.hasLiveCsmCompanion = false;
    this.cachedCsmCompanionEnu = null;
    this.coastAgcAccumSec = 0;
    this.simTimeSincePredictSec = 0;
    this.cachedPredictedArc = [];
  }

  public resetMissionControlState(): void {
    this.awaitingPdi = false;
    this.eagleInP63 = false;
    this.p63Ended = null;
    this.eagleAlarm = null;
  }

  /** Eagle in free flight, or `null` while it is docked or not in lunar orbit. */
  public get orbitalState(): FreeBodyEciState | null {
    const s = this.orbitPhysics?.state;
    return s
      ? {
          posEci: s.positionEciM,
          velEci: s.velocityEciMps,
          attitude: s.attitude,
          omegaBody: s.angularVelocityBodyRadPerSec,
        }
      : null;
  }

  public get orbitalTimeSec(): number {
    return this.orbitPhysics?.state.missionTimeSec ?? 0;
  }

  public get isAscentInMciOrbit(): boolean {
    return this.ascentLeg?.inOrbit ?? false;
  }

  // -------------------------------------------------------------------------
  // Orbital Phase (Undocking -> Gear Deploy -> DOI -> PDI Coast)
  // -------------------------------------------------------------------------

  /** Initialize `LmOrbitPhysicsEngine` on undocking. */
  public createOrbitPhysics(opts: EagleEnterFreeFlightOptions): LmOrbitPhysicsEngine {
    this.gearDeployElapsedSec = 0;
    this.gearLockedLogged = false;
    this.coastAgcAccumSec = 0;
    this.simTimeSincePredictSec = 0;
    this.hasLiveCsmCompanion = true;
    this.orbitPhysics = new LmOrbitPhysicsEngine(
      {
        missionTimeSec: opts.missionTimeSec,
        positionEciM: opts.positionEciM,
        velocityEciMps: opts.velocityEciMps,
        attitude: opts.attitude,
        dpsFuelKg: opts.propTree.lmDpsFuelKg,
        dpsOxidizerKg: opts.propTree.lmDpsOxKg,
        rcsPropellantKg: opts.propTree.lmRcsPropKg,
        platform: LM_PLATFORM,
      },
      this.perturbations
    );
    return this.orbitPhysics;
  }

  /** Power up Eagle's LGC in lunar orbit and seed Eagle's initial predicted arc. */
  public powerUpLgcInOrbit(
    controlMode: ControlMode,
    cislunarStepState: VehicleState6Dof,
    propTree: MutableFullVehiclePropellantTree
  ): void {
    this.lgc.resetSwitches(controlMode);
    this.lgc.powerUpInOrbit(this.buildOrbitalVehicleState(cislunarStepState, propTree));
    this.cachedPredictedArc = predictOrbitalLunarArcEci(
      cislunarStepState.positionEnuM,
      cislunarStepState.velocityEnuMps,
      cislunarStepState.missionTimeSec,
      3_600,
      this.perturbations
    );
  }

  public unfoldLandingGear(
    dtSec: number,
    propTree: MutableFullVehiclePropellantTree,
    triggerCallout: (id: ContinuousMilestoneCalloutId) => void,
    recordEvent: RecordEventFn
  ): void {
    this.gearDeployElapsedSec += dtSec;
    propTree.lmGearDeployFrac = clamp(
      this.gearDeployElapsedSec / LM_GEAR_DEPLOY_DURATION_SEC,
      0,
      1
    );
    if (this.gearLockedLogged || propTree.lmGearDeployFrac < 1) return;
    this.gearLockedLogged = true;
    triggerCallout("GEAR_DEPLOYED");
    recordEvent(
      "STAGE",
      "success",
      "LANDING GEAR DEPLOYED & LOCKED",
      "All four legs are down and locked."
    );
  }

  /** Eagle under its own computer, from undocking to powered descent. */
  public stepOrbitalTick(opts: EagleOrbitalTickOptions): number {
    const lm = this.orbitPhysics;
    if (!lm || opts.isLost) return 0;

    if (opts.isUndocking) {
      this.unfoldLandingGear(opts.dtSec, opts.propTree, opts.triggerCallout, opts.recordEvent);
    }
    const pulses = lm.step(opts.dtSec, this.lgc.readActuators(), this.perturbations);
    opts.propTree.lmDpsFuelKg = lm.state.dpsFuelKg;
    opts.propTree.lmDpsOxKg = lm.state.dpsOxidizerKg;
    opts.propTree.lmRcsPropKg = lm.state.rcsPropellantKg;
    opts.coastColumbia(opts.dtSec);

    this.lgc.pushSensors(
      this.buildOrbitalVehicleState(opts.cislunarStepState, opts.propTree),
      pulses
    );
    const uplinkWord = opts.stepUplinkWord(opts.dtSec);
    if (uplinkWord !== null) this.lgc.receiveUplinkWord(uplinkWord);
    const mctsAdvanced = opts.advanceAgcTick(opts.dtSec);
    this.observeOrbitalAlarm(opts.recordEvent);
    this.lgc.recordTelemetry(mctsAdvanced);
    opts.recordPosition(lm.state.positionEciM);

    if (opts.isUndocking) opts.onUndockingStep();
    else if (opts.isDoiBurn) opts.onDoiBurnStep(lm, opts.dtSec);
    else opts.onOrbitWatch(opts.dtSec);
    return mctsAdvanced;
  }

  /** Coast without running the autopilot, holding attitude, using Eagle's own coast accumulators. */
  public stepHighWarpOrbitCoast(opts: EagleHighWarpCoastOptions): number {
    const lm = this.orbitPhysics!;
    lm.coast(opts.hSec, this.perturbations);
    opts.coastColumbia(opts.hSec);
    let mctsAdvanced = 0;
    this.coastAgcAccumSec += opts.hSec;
    if (this.coastAgcAccumSec >= COAST_AGC_MONITOR_INTERVAL_SEC - 1e-9) {
      this.coastAgcAccumSec = 0;
      this.lgc.pushSensors(
        this.buildOrbitalVehicleState(opts.cislunarStepState, opts.propTree),
        ZERO_VEC3
      );
      mctsAdvanced = this.lgc.advanceMcts(COAST_AGC_MONITOR_MCTS).mctsAdvanced;
      this.lgc.recordTelemetry(mctsAdvanced);
    }
    this.lgc.runClockOnly(opts.hSec - (mctsAdvanced * 3) / 256_000);
    opts.recordPosition(lm.state.positionEciM);
    this.observeOrbitalAlarm(opts.recordEvent);
    opts.onOrbitWatch(opts.hSec);
    return mctsAdvanced;
  }

  public refreshOrbitalArc(): void {
    const { positionEciM, velocityEciMps, missionTimeSec } = this.orbitPhysics!.state;
    const endSec = this.pdiEstimatedTimeSec ?? missionTimeSec + 3_600;
    this.simTimeSincePredictSec = 0;
    this.cachedPredictedArc = predictOrbitalLunarArcEci(
      positionEciM,
      velocityEciMps,
      missionTimeSec,
      Math.max(60, endSec - missionTimeSec),
      this.perturbations
    );
  }

  /** Where Eagle's orbit next comes closest to the Moon. */
  public computePeriluneAhead(): { readonly tSec: number; readonly text: string } {
    const { positionEciM, velocityEciMps, missionTimeSec } = this.orbitPhysics!.state;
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

  /** See DOI through from ignition to cutoff, or give it up if the engine never lights. */
  public watchDoi(opts: EagleWatchDoiOptions): void {
    const { lm, dtSec, keyedBurn, propTree } = opts;
    const { missionTimeSec, dps } = lm.state;
    if (dps.thrustN > 0) {
      this.doiBurnDurationSec += dtSec;
      if (keyedBurn.lit) return;
      keyedBurn.lit = true;
      opts.onDoiIgnited(missionTimeSec);
      opts.triggerCallout("DOI_IGNITION");
      opts.recordEvent(
        "PROP",
        "success",
        "DOI IGNITION — LM-5 EAGLE DPS",
        `LGC P40 lit the descent engine at T+${missionTimeSec.toFixed(1)} s.`
      );
      return;
    }
    if (!keyedBurn.lit) {
      if (missionTimeSec < keyedBurn.pad.tIgnSec + BURN_WATCH_SEC) return;
      opts.recordEvent(
        "ALARM",
        "warn",
        "DOI NOT FLOWN",
        "The ignition time passed and the descent engine did not light. Eagle stays in orbit."
      );
      opts.onDoiNotFlown();
      return;
    }

    const perilune = this.computePeriluneAhead();
    this.pdiEstimatedTimeSec = perilune.tSec;
    opts.onDoiCutoff(perilune.tSec);
    this.refreshOrbitalArc();
    const stopped = this.lgc.switches.input.engineStop;
    if (!stopped) opts.triggerCallout("DOI_COAST");
    opts.recordEvent(
      "PROP",
      stopped ? "warn" : "success",
      stopped ? "DOI ABORTED — ENGINE STOP" : "DOI CUTOFF — DESCENT TRANSFER ORBIT",
      `LGC P40 cut off after ${this.lgc.readOrbitBurn().gainedMps.toFixed(1)} m/s on its accelerometers. Perilune ${perilune.text}, ${Math.round(propTree.lmDpsFuelKg + propTree.lmDpsOxKg)} kg of descent propellant left.`
    );
  }

  /** Show an LGC alarm raised in orbit on the panel and in the log. */
  public observeOrbitalAlarm(recordEvent: RecordEventFn): void {
    const { alarmCode, restartCount } = this.lgc.syncDisplayAlarms();
    const last = this.eagleAlarm;
    this.eagleAlarm = alarmCode === null ? null : { code: alarmCode, restarts: restartCount };
    if (alarmCode === null) return;
    if (last?.code === alarmCode && last.restarts === restartCount) return;
    const { name, detail } = programAlarmMeaning(alarmCode);
    recordEvent(
      "ALARM",
      "critical",
      `PROGRAM ALARM ${formatAlarmCode(alarmCode)}`,
      `${name}. ${detail}`
    );
  }

  /** Why P63 stopped before ignition, from the downlink and the panel. */
  public p63EndReason(): string {
    // The LGC drops the ignition time when it gives up P63, but not when the crew leaves it.
    if (this.lgc.readDescentPreparation().hasIgnitionTime) {
      return "The crew left P63 for P00 before ignition.";
    }
    const { alarmCode } = this.lgc.readProgramState();
    if (!this.lgc.switches.input.engineStop && alarmCode !== null) {
      if (P63_REFUSAL_ALARMS.has(alarmCode)) {
        const { name, detail } = programAlarmMeaning(alarmCode);
        return `The LGC gave up P63 with alarm ${formatAlarmCode(alarmCode)}: ${name}. ${detail}`;
      }
    }
    return "ENGINE STOP ended P63 before ignition.";
  }

  /** Log it when P63 ends before ignition. The crew can still select it again. */
  public watchP63(inP63: boolean, recordEvent: RecordEventFn): void {
    if (inP63) {
      this.p63Ended = null;
    } else if (this.eagleInP63) {
      this.p63Ended = this.p63EndReason();
      recordEvent("ALARM", "warn", "P63 ENDED BEFORE IGNITION", this.p63Ended);
    }
    this.eagleInP63 = inP63;
  }

  /** Watch Eagle's orbit, and follow it into powered descent once P63 is flying. */
  public watchOrbit(opts: EagleWatchOrbitOptions): void {
    const lm = this.orbitPhysics!;
    const { positionEciM, missionTimeSec } = lm.state;
    this.simTimeSincePredictSec += opts.dtSec;
    if (this.simTimeSincePredictSec >= 60) this.refreshOrbitalArc();

    const moon = getMoonStateEci(missionTimeSec);
    if (vecNorm(vecSub(positionEciM, moon.positionEciM)) <= MOON_RADIUS) {
      opts.onMoonImpact();
      opts.recordEvent("ALARM", "critical", "EAGLE HIT THE MOON", "The orbit met the surface.");
      return;
    }
    // Go by what the LGC is doing, whatever time was keyed in and whatever was expected of it.
    const lgcPrep = this.lgc.readDescentPreparation();
    if (lgcPrep.averageG) {
      opts.onHandoff2(lm);
      return;
    }
    this.watchP63(lgcPrep.inP63, opts.recordEvent);
    if (!opts.isDoiCoastToPdi) return;

    opts.onEagleGroundLoop(lm);
    if (lgcPrep.inP63 || !opts.isStillDoiCoastToPdi()) return;

    const pad = opts.getDescentPad();
    const expectedSec = this.pdiEstimatedTimeSec ?? missionTimeSec;
    const lastChanceSec = (pad?.tIgnSec ?? expectedSec) + BURN_WATCH_SEC;
    if (missionTimeSec < lastChanceSec) return;
    opts.onGiveUpDescent(
      this.p63Ended ??
        (!pad
          ? "No descent PAD reached Eagle."
          : lgcPrep.hasStateVector && lgcPrep.hasLandingSite
            ? "The ignition time passed and P63 was not running."
            : "The LGC has no state vector and landing site from Mission Control, so it cannot run P63.")
    );
  }

  public buildOrbitalVehicleState(
    cislunarStepState: VehicleState6Dof,
    propTree: MutableFullVehiclePropellantTree
  ): VehicleState6Dof {
    const lm = this.orbitalState!;
    const { mass, dps, rcsJets, imu, slosh } = this.orbitPhysics!.state;
    const tSec = this.orbitalTimeSec;
    const moon = getMoonStateEci(tSec);
    const rRel = vecSub(lm.posEci, moon.positionEciM);
    const vRel = vecSub(lm.velEci, moon.velocityEciMps);
    const moonDist = vecNorm(rRel);
    const moonAlt = moonDist - MOON_RADIUS;
    const uUp = vecNormalize(rRel, [0, 0, 1]);
    const vr = vecDot(vRel, uUp);
    const vh = vecNorm(vecAddScaled(vRel, uUp, -vr));
    const dpsPropTotal = propTree.lmDpsFuelKg + propTree.lmDpsOxKg;
    const dpsPropInit = LM5_DPS_FUEL_INITIAL_KG + LM5_DPS_OXIDIZER_INITIAL_KG;
    return {
      ...cislunarStepState,
      missionTimeSec: tSec,
      getSec: tSec,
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
        dpsFuelKg: propTree.lmDpsFuelKg,
        dpsOxidizerKg: propTree.lmDpsOxKg,
        dpsPropellantTotalKg: dpsPropTotal,
        dpsPropellantInitialKg: dpsPropInit,
        dpsPropellantPct: clamp((dpsPropTotal / dpsPropInit) * 100, 0, 100),
        hoverSecondsRemaining:
          dps.massFlowKgPerSec > 1e-6 ? dpsPropTotal / dps.massFlowKgPerSec : 0,
        rcsPropellantKg: propTree.lmRcsPropKg,
        rcsPropellantInitialKg: LM5_RCS_PROP_INITIAL_KG,
        sloshAngleRad: slosh.angleRad,
        lowLevelLight: dpsPropTotal < 400,
      },
      dps,
      rcsJets,
      imu,
    };
  }

  public buildOrbitalCislunarTelemetry(opts: {
    readonly baseCislunar: CislunarTelemetry;
    readonly propTree: MutableFullVehiclePropellantTree;
    readonly csmOrbital: FreeBodyEciState | null;
    readonly isDoiBurn: boolean;
    readonly isDoiCoastHighWarp: boolean;
  }): CislunarTelemetry {
    const lm = this.orbitalState!;
    const tSec = this.orbitalTimeSec;
    const moon = getMoonStateEci(tSec);
    const rRel = vecSub(lm.posEci, moon.positionEciM);
    const vRel = vecSub(lm.velEci, moon.velocityEciMps);
    const moonDist = vecNorm(rRel);
    const elems = computeLunarOrbitElements(lm.posEci, lm.velEci, tSec);
    const earthDist = vecNorm(lm.posEci);
    let dockingRangeM = 0;
    let dockingClosureMps = 0;
    if (opts.csmOrbital) {
      const relToCsm = vecSub(opts.csmOrbital.posEci, lm.posEci);
      dockingRangeM = vecNorm(relToCsm);
      if (dockingRangeM > 1e-6) {
        const losDir = vecScale(relToCsm, 1 / dockingRangeM);
        dockingClosureMps = vecDot(vecSub(lm.velEci, opts.csmOrbital.velEci), losDir);
      }
    }
    return {
      ...opts.baseCislunar,
      stackConfig: "CSM_FREE_TDE",
      // CSM main propulsion is idle during free-flying LM phases; live LM DPS thrust lives on `vehicle.dps`
      activeEngine: "NONE",
      engineIgnited: false,
      engineThrustN: 0,
      engineIspSec: 0,
      s4bPropellantKg: opts.propTree.s4bPropKg,
      spsPropellantKg: opts.propTree.spsPropKg,
      smRcsPropellantKg: opts.propTree.smRcsPropKg,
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
        this.pdiEstimatedTimeSec !== null ? Math.max(0, this.pdiEstimatedTimeSec - tSec) : null,
      losBehindMoon: isOccultedByMoon(lm.posEci, moon.positionEciM),
      lmDocked: false,
      dockingRangeM,
      dockingClosureMps,
      vgoMps: opts.isDoiBurn ? this.lgc.readOrbitBurn().vgoMps : 0,
      burnDurationSec: this.doiBurnDurationSec,
      ptcRollActive: false,
      coastIntegratorActive: opts.isDoiCoastHighWarp,
    };
  }

  // -------------------------------------------------------------------------
  // Descent Phase (Powered Descent P63 / P64 / P65 / P66 / P68)
  // -------------------------------------------------------------------------

  public loadDescentPreset(
    descentPreset: PoweredDescentPreset,
    controlMode: ControlMode
  ): {
    readonly vehicle: VehicleState6Dof;
    readonly elapsedSec: number;
    readonly progId: number;
    readonly phase: GuidancePhase;
  } {
    this.lgc.resetSwitches(controlMode);
    const init = createPresetInitialState(descentPreset);
    const elapsedSec = init.missionTimeSec;
    this.pdiStartTimeSec = FLIGHT_PLAN.poweredDescentSec;
    const missionTimeSec = this.pdiStartTimeSec + elapsedSec;
    const vehicle = this.descentPhysics.resetFromExactState({
      ...init,
      missionTimeSec,
      getSec: missionTimeSec,
    });
    this.descentVehicle = vehicle;
    this.hasLiveCsmCompanion = false;
    this.cachedCsmCompanionEnu = null;
    this.rendezvousRadar.reset(elapsedSec);
    const { progId, phase } = this.lgc.loadCheckpoint(descentPreset, vehicle, [0, 0, 0]);
    return { vehicle, elapsedSec, progId, phase };
  }

  /** Execute one exact 40 Hz Lunar Powered Descent tick with LUMINARY-099 + Rendezvous Radar. */
  public stepDescentTick(opts: EagleDescentTickOptions): number {
    const { dtSec, operationMode, columbia, propTree } = opts;
    const descentElapsedSec = Math.max(
      0,
      this.descentVehicle.missionTimeSec - this.pdiStartTimeSec
    );

    if (operationMode === "AUTO") {
      opts.stepDescentCrew(
        descentElapsedSec,
        this.lgc.isProgLampLit(),
        this.descentVehicle.touchdownStatus.startsWith("LANDED")
      );
    }

    this.lgc.injectCycleSteal(
      this.rendezvousRadar.step(descentElapsedSec, dtSec, this.perturbations.rrSlewAlarm1202)
    );

    const result = this.descentPhysics.step(dtSec, this.lgc.readActuators());
    this.descentVehicle = result.state;

    // Continuously synchronize LM propellant tree from actual DPS/RCS burn
    propTree.lmDpsFuelKg = result.state.propellant.dpsFuelKg;
    propTree.lmDpsOxKg = result.state.propellant.dpsOxidizerKg;
    propTree.lmRcsPropKg = result.state.propellant.rcsPropellantKg;

    // Propagate live overhead CSM-107 Columbia companion in 3-body lunar orbit
    this.updateOverheadCsmCompanion(columbia, this.descentVehicle.missionTimeSec, dtSec);

    this.lgc.pushSensors(result.state, result.pipaDeltaPulses);
    const mctsAdvanced = opts.advanceAgcTick(dtSec);

    this.watchPdi(opts.onPdiIgnited, opts.onGiveUpDescent, opts.recordEvent);
    opts.onObserveDescent();
    this.lgc.recordTelemetry(mctsAdvanced);
    opts.recordDescentPosition(result.state);

    // Seamless DESCENT -> ASCENT continuation after a brief Tranquility Base surface hold
    const { phase } = this.lgc.readProgramState();
    if (
      phase === "P68_LANDED" &&
      (this.descentVehicle.touchdownStatus === "LANDED_NOMINAL" ||
        this.descentVehicle.touchdownStatus === "LANDED_HARD") &&
      !this.lgc.switches.input.engineStop
    ) {
      this.landedStayElapsedSec += dtSec;
      if (this.landedStayElapsedSec >= LANDED_HOLD_BEFORE_ASCENT_SEC - 1e-9) {
        opts.onSurfaceStayReady();
      }
    }

    return mctsAdvanced;
  }

  /** Log powered descent ignition, or that it did not happen. */
  public watchPdi(
    onPdiIgnited: () => void,
    onGiveUpDescent: (reason: string) => void,
    recordEvent: RecordEventFn
  ): void {
    if (!this.awaitingPdi) return;
    const { dps, missionTimeSec, altitudeM } = this.descentVehicle;
    if (dps.thrustN > 0) {
      this.awaitingPdi = false;
      onPdiIgnited();
      recordEvent(
        "PROP",
        "success",
        "PDI — POWERED DESCENT IGNITION",
        `LGC P63 lit the descent engine at T+${missionTimeSec.toFixed(1)} s, ${(altitudeM / 1000).toFixed(2)} km up.`
      );
      return;
    }
    // P63 stays the program from average-G to ignition, unless it ends early.
    const inP63 = this.lgc.readProgramState().progId === 63;
    this.watchP63(inP63, recordEvent);
    if (inP63 || this.p63Ended === null || this.descentGivenUp) return;
    if (missionTimeSec < this.pdiStartTimeSec + BURN_WATCH_SEC) return;
    this.descentGivenUp = true;
    onGiveUpDescent(this.p63Ended);
  }

  /** Propagate live overhead Columbia companion and project into `MOON_TRANQUILITY_ENU`. */
  public updateOverheadCsmCompanion(columbia: Columbia, tNowSec: number, dtSec: number): void {
    if (!this.hasLiveCsmCompanion || !columbia.csmOrbital) return;
    columbia.coastInLunarOrbit(tNowSec - dtSec, dtSec);
    const moonNow = getMoonStateEci(tNowSec);
    const csmPosMci = vecSub(columbia.csmOrbital.posEci, moonNow.positionEciM);
    const csmVelMci = vecSub(columbia.csmOrbital.velEci, moonNow.velocityEciMps);
    const csmEnu = moonInertialToTranquilityEnu(
      csmPosMci,
      csmVelMci,
      columbia.csmOrbital.attitude,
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

  public injectRrOverload(): void {
    this.rendezvousRadar.startTestBurst();
  }

  public redesignateLpd(
    downrangeClicks: number,
    crossrangeClicks: number,
    recordEvent: RecordEventFn
  ): void {
    this.lgc.clickLpd(downrangeClicks, crossrangeClicks);
    const [east, north] = this.lgc.readGuidance(
      this.descentVehicle,
      this.perturbations.boulderFieldAtLanding
    ).redesignationOffsetEnuM;
    recordEvent(
      "PHASE",
      "info",
      "LPD Redesignation",
      `Landing target shifted to E ${east} m, N ${north} m via HANDRUPT.`
    );
  }

  public clickRod(deltaClicks: number, recordEvent: RecordEventFn): void {
    this.lgc.clickRod(deltaClicks);
    recordEvent(
      "PHASE",
      "info",
      "P66 ROD Click",
      `Vertical descent rate target set to ${this.lgc.readNavigation().rodCmdMps.toFixed(2)} m/s via HANDRUPT.`
    );
  }

  // -------------------------------------------------------------------------
  // Ascent & Rendezvous Phase (Surface Stay -> Liftoff -> CSI/CDH/TPI -> Dock)
  // -------------------------------------------------------------------------

  public beginAscentLeg(
    start: AscentLegStart,
    host: Omit<AscentLegHost, "computer" | "perturbations">
  ): AscentLeg {
    this.dockedHoldElapsedSec = 0;
    this.ascentLeg = new AscentLeg(start, {
      ...host,
      computer: this.lgc,
      perturbations: () => this.perturbations,
    });
    return this.ascentLeg;
  }

  public stepAscentTick(opts: EagleAscentTickOptions): number {
    const leg = this.ascentLeg!;
    const wasInOrbit = leg.inOrbit;
    const mctsAdvanced = leg.step(opts.dtSec, opts.operationMode);
    if (leg.inOrbit && !wasInOrbit) {
      // The display changes to the Moon's inertial axes. Nothing about the flight does.
      opts.onEnteredOrbit(leg.displayPositionM);
    }
    opts.recordPosition(leg.displayPositionM);
    opts.onFollowAscent(opts.dtSec);
    return mctsAdvanced;
  }

  /** The surface stay with only the clocks running. */
  public stepAscentHighWarp(dtSec: number, onFollowAscent: (dtSec: number) => void): void {
    this.ascentLeg!.coast(dtSec);
    onFollowAscent(dtSec);
  }

  public syncAscentPropellants(propTree: MutableFullVehiclePropellantTree): void {
    const leg = this.ascentLeg!;
    propTree.lmApsPropKg = leg.apsPropellantKg;
    propTree.lmRcsPropKg = leg.rcsPropellantKg;
    propTree.lmStaged = leg.staged;
  }

  /** Advance the post-docking hold timer and return true once ready for the return handoff. */
  public advanceDockedHold(dtSec: number, hasTeiAnswer: boolean): boolean {
    this.dockedHoldElapsedSec += dtSec;
    return this.dockedHoldElapsedSec >= DOCKED_HOLD_BEFORE_RETURN_SEC - 1e-9 && hasTeiAnswer;
  }

  public operateSwitch(id: CrewSwitchId): void {
    this.ascentLeg?.operateSwitch(id);
  }
}
