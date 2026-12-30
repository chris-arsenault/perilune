/**
 * Eagle from the surface stay to docking: the crew, the LGC and the ascent stage together, with
 * what the observatory shows of them. The flying itself is in `ascentFlight.ts`.
 */

import {
  FOOTPAD_Z_BODY_M,
  LM_ASCENT_SPEC,
  MOON_RADIUS,
  TRANQUILITY_TERRAIN_META,
  ZERO_VEC3,
  type AscentManeuverId,
  type AscentPad,
  type AscentPhase,
  type AscentRendezvousTelemetry,
  type AscentScenarioPreset,
  type CompanionBodyState,
  type CrewSwitchId,
  type CrewTapeEvent,
  type DpsState,
  type MissionEvent,
  type OperationMode,
  type PerturbationConfig,
  type Quat,
  type UplinkProgress,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  AscentCrew,
  buildAscentCrewCallout,
  type AscentCabin,
  type AscentMilestoneCalloutId,
  type AscentSituation,
  type CrewAction,
} from "../crew";
import { FLIGHT_PLAN, type AscentCheckpoint } from "../mission-control";
import {
  AscentStageEngine,
  buildCislunarAttitude,
  buildTranquilitySurfaceAttitude,
  computeCislunarMassProperties,
  computeLunarOrbitalElementsMci,
  computeRendezvousGeometryMci,
  fallEci,
  getAltitudeAboveTerrain,
  getMoonStateEci,
  getSurfaceEnuZ,
  landingSitePlatform,
  LM5_RCS_PROP_INITIAL_KG,
  mat3MulVec,
  moonInertialToTranquilityEnu,
  quatRotateVec,
  quatToEulerZYX,
  vecNorm,
  vecNormalize,
  vecSub,
  type AscentStageInitialCondition,
} from "../physics";
import { AscentFlight, type ColumbiaState } from "./ascentFlight";
import type { StageComputerHandle } from "./baseSimulation";
import type { LuminaryLgcHarness } from "./computerHarness";
import type { UplinkReceiver } from "./uplinkReceiver";

const PLATFORM = landingSitePlatform(FLIGHT_PLAN.landingSec);

/** Descent propellant left in the tanks at a checkpoint on the surface (kg). */
const CHECKPOINT_DESCENT_RESIDUAL_KG = 350;
/** Ranges at which the approach counts as braking and as docking (m). */
const BRAKING_RANGE_M = 9_500;
const DOCKING_RANGE_M = 150;
/** Pitchover comes this long after liftoff (s). */
const PITCHOVER_SEC = 10;
/** The computer runs this long before a wait on the Moon is hurried through (s). */
const SETTLING_SEC = 3;
/** The path ahead is drawn this far, in this many points, and refreshed this often (s). */
const ARC_SEC = 2_400;
const ARC_POINTS = 72;
const ARC_REFRESH_SEC = 60;
/** Lowest ground near the landing site, below the datum (m). */
const DEEPEST_HOLLOW_M = 10;
/** A burn counts as begun once the jets have given this much of it (m/s, fraction). */
const BURN_BEGUN_MPS = 0.05;
const BURN_BEGUN_FRACTION = 0.25;
/** The jets come on when the count is this close to its end (s). */
const BURN_LEAD_SEC = 0.35;

/** The descent engine stays behind, or stands idle until it does. */
export const IDLE_DPS_STATE: DpsState = {
  armed: false,
  ignited: false,
  throttleCmd: 0,
  throttleActual: 0,
  thrustN: 0,
  massFlowKgPerSec: 0,
  ispSec: 0,
  gimbalPitchRad: 0,
  gimbalRollRad: 0,
  gimbalPitchCmdRad: 0,
  gimbalRollCmdRad: 0,
  chamberTempK: 280,
  exhaustPlumeFactor: 0,
};

export interface AscentLegStart {
  readonly missionTimeSec: number;
  readonly start: AscentStageInitialCondition["start"];
  readonly staged: boolean;
  readonly descentStageKg: number;
  readonly apsPropellantKg: number;
  readonly rcsPropellantKg: number;
  /** Without an attitude she starts out with her nose on Eagle. */
  readonly columbia: Pick<ColumbiaState, "positionEciM" | "velocityEciMps"> & {
    readonly attitude?: Quat;
  };
  readonly situation: AscentSituation;
}

/** What the leg needs from the mission around it. */
export interface AscentLegHost {
  readonly computer: LuminaryLgcHarness;
  readonly uplink: UplinkReceiver;
  readonly perturbations: () => PerturbationConfig;
  readonly pad: () => AscentPad | null;
  readonly uplinkProgress: () => UplinkProgress;
  /** Columbia's propellant (kg). */
  readonly columbiaPropellant: { readonly spsKg: number; readonly smRcsKg: number };
  readonly recordEvent: (
    kind: MissionEvent["kind"],
    severity: MissionEvent["severity"],
    title: string,
    detail: string
  ) => void;
  /** Carry out something the scripted crew does, as if a person had. */
  readonly act: (action: CrewAction) => void;
}

/** Put a checkpoint's knowledge into the LGC and say how the flight starts from there. */
export function loadAscentCheckpoint(
  computer: LuminaryLgcHarness,
  c: AscentCheckpoint
): AscentLegStart {
  const [east, north] = TRANQUILITY_TERRAIN_META.actualTranquilityBaseEnuM;
  const standing: Vec3 = [east, north, getSurfaceEnuZ(east, north, true) - FOOTPAD_Z_BODY_M];
  const moon = getMoonStateEci(c.missionTimeSec);
  const massKg = LM_ASCENT_SPEC.dryMassKg + c.apsPropellantKg + c.rcsPropellantKg;
  computer.loadAscentCheckpoint({
    missionTimeSec: c.missionTimeSec,
    program: c.preset === "ASCENT_FULL" ? 0 : c.eagle ? 20 : 12,
    pad: c.pad,
    uplink: c.uplink,
    standingEnuM: standing,
    eagle: c.eagle && {
      posM: mat3MulVec(PLATFORM, vecSub(c.eagle.positionEciM, moon.positionEciM)),
      velMps: mat3MulVec(PLATFORM, vecSub(c.eagle.velocityEciMps, moon.velocityEciMps)),
      massKg,
    },
  });
  const situations: Record<AscentScenarioPreset, AscentSituation> = {
    ASCENT_FULL: "LANDED",
    ASCENT_LIFTOFF: "COUNTDOWN",
    CSI_BURN: { next: "CSI" },
    TPI_RENDEZVOUS: { next: "TPI" },
    LUNAR_DOCKING: "BRAKING",
  };
  return {
    missionTimeSec: c.missionTimeSec,
    start: c.eagle ?? {
      positionEnuM: standing,
      attitudeEnu: buildTranquilitySurfaceAttitude(standing),
    },
    staged: c.eagle !== null,
    descentStageKg: c.eagle ? 0 : CHECKPOINT_DESCENT_RESIDUAL_KG,
    apsPropellantKg: c.apsPropellantKg,
    rcsPropellantKg: c.rcsPropellantKg,
    columbia: c.columbia,
    situation: situations[c.preset],
  };
}

/** The data for the LGC are on their way, or have to be sent again. */
const isUplinkOpen = (uplink: UplinkProgress): boolean =>
  uplink === "AWAITED" || uplink === "REFUSED" || uplink === "NOT_FREE";

export class AscentLeg {
  public readonly flight: AscentFlight;
  readonly #host: AscentLegHost;
  private readonly crew: AscentCrew;
  readonly #startSec: number;
  /** Where the descent stage stands. */
  #descentStage: { readonly positionEnuM: Vec3; readonly attitude: Quat } | null = null;
  #inOrbit: boolean;
  #lost = false;
  #lit = false;
  #liftoffSec: number | null = null;
  #burn: "CSI" | "CDH" | "TPI" | "MCC" | null = null;
  #burning = false;
  /** Velocity felt up to P41's ignition time (m/s). */
  #feltBeforeMps: Vec3 = ZERO_VEC3;
  /** What P41 has to gain (m/s). */
  #plannedMps = 0;
  #columbiaTurned = false;
  #approach: "FAR" | "BRAKING" | "DOCKING" = "FAR";
  #callout: CrewTapeEvent | null = null;
  #arc: readonly Vec3[] = [];
  #arcSec = -Infinity;
  #missedSec: number | null = null;

  constructor(init: AscentLegStart, host: AscentLegHost) {
    this.#host = host;
    this.#startSec = init.missionTimeSec;
    const { spsKg, smRcsKg } = host.columbiaPropellant;
    const { totalMassKg, cgBodyM } = computeCislunarMassProperties(
      "CSM_FREE_TDE",
      0,
      spsKg,
      smRcsKg
    );
    const rollReferenceEci: Vec3 = [PLATFORM[3], PLATFORM[4], PLATFORM[5]];
    const eagle = new AscentStageEngine(
      {
        missionTimeSec: init.missionTimeSec,
        start: init.start,
        staged: init.staged,
        descentStageKg: init.descentStageKg,
        apsPropellantKg: init.apsPropellantKg,
        rcsPropellantKg: init.rcsPropellantKg,
        platform: PLATFORM,
      },
      host.perturbations()
    );
    const toEagle = vecSub(eagle.state.positionEciM, init.columbia.positionEciM);
    this.flight = new AscentFlight(
      host.computer,
      eagle,
      {
        ...init.columbia,
        attitude:
          init.columbia.attitude ?? buildCislunarAttitude(vecNormalize(toEagle), rollReferenceEci),
        massKg: totalMassKg,
        cgBodyM,
        rollReferenceEci,
      },
      host.perturbations
    );
    this.#inOrbit = eagle.state.site === null;
    this.crew = new AscentCrew(
      (severity, title, detail) =>
        host.recordEvent(severity === "warn" ? "ALARM" : "PHASE", severity, title, detail),
      FLIGHT_PLAN.lunarLiftoffSec
    );
    this.crew.takeOver(init.missionTimeSec, init.situation);
    if (init.situation !== "LANDED" && init.situation !== "COUNTDOWN") {
      this.flight.toggleRadar();
      this.#approach = init.situation === "BRAKING" ? "DOCKING" : "FAR";
    }
    if (this.#inOrbit) this.#refreshArc();
    this.#say(
      init.situation === "BRAKING"
        ? "DOCKING_APPROACH"
        : this.#inOrbit
          ? "ASCENT_INSERTION"
          : "SURFACE_STAY"
    );
  }

  /** The computer as the DSKY and the switches reach it. */
  public readonly cockpit = ((leg: AscentLeg): StageComputerHandle => ({
    get switches() {
      return leg.#host.computer.switches;
    },
    advanceMcts: (mcts) => leg.#host.computer.advanceMcts(mcts),
    stepSingleInstruction: () => leg.#host.computer.stepSingleInstruction(),
    pressDskyKey: (key) => {
      leg.flight.pressKey(key);
      return 0; // The flight keeps its own account of the time
    },
    pushDiscretes: () => undefined, // Read afresh with the sensors on every step
  }))(this);

  public get inOrbit(): boolean {
    return this.#inOrbit;
  }

  public get docked(): boolean {
    return this.flight.docked;
  }

  public get lost(): boolean {
    return this.#lost;
  }

  public get staged(): boolean {
    return this.flight.eagle.state.staged;
  }

  public get missionTimeSec(): number {
    return this.flight.eagle.state.missionTimeSec;
  }

  public get apsPropellantKg(): number {
    return this.flight.eagle.state.apsPropellantKg;
  }

  public get rcsPropellantKg(): number {
    return this.flight.eagle.state.rcsPropellantKg;
  }

  /** Time to go that the LGC's program is counting: to ignition, or to the end of the ascent (s). */
  public get timeToGoSec(): number {
    const { progId, toGoSec } = this.#host.computer.readRendezvous();
    const counts = progId === 12 || (progId >= 32 && progId <= 41);
    return counts ? Math.max(0, toGoSec) : 0;
  }

  public get arc(): readonly Vec3[] {
    return this.#arc;
  }

  public get callout(): CrewTapeEvent | null {
    const c = this.#callout;
    return c && this.missionTimeSec - c.missionTimeSec <= 30 ? c : null;
  }

  public setPerturbations(perturbations: PerturbationConfig): void {
    this.flight.eagle.setPerturbations(perturbations);
  }

  /** The scripted crew takes the controls back. */
  public resumeCrew(): void {
    this.crew.resume(this.missionTimeSec);
  }

  public operateSwitch(id: CrewSwitchId): void {
    const { eagle } = this.flight;
    switch (id) {
      case "LM_ABORT_STAGE_SEP": {
        if (eagle.state.staged) return;
        const { site } = eagle.state;
        if (site) {
          this.#descentStage = {
            positionEnuM: vecSub(
              site.positionEnuM,
              quatRotateVec(site.attitudeEnu, eagle.state.mass.cgBodyM)
            ),
            attitude: site.attitudeEnu,
          };
        }
        eagle.stage();
        this.#say("PYRO_STAGING");
        this.#host.recordEvent(
          "STAGE",
          "info",
          "ABORT STAGE — BOLTS CUT",
          "The crew threw the switch that cuts the descent stage loose."
        );
        return;
      }
      case "LM_ENGINE_ARM_ASCENT":
        this.flight.armEngine();
        return;
      case "LM_RENDEZVOUS_RADAR":
        this.flight.toggleRadar();
        this.#host.recordEvent(
          "PHASE",
          "info",
          `RENDEZVOUS RADAR ${this.flight.switches.radarOn ? "ON" : "OFF"}`,
          "Switched by the crew."
        );
        return;
      default:
        return;
    }
  }

  /** Nothing to do on the Moon for now, so only the clocks need to run. */
  public canCoast(mode: OperationMode): boolean {
    const { computer, uplink } = this.#host;
    if (this.flight.eagle.state.site === null || uplink.busy || this.staged) return false;
    if (isUplinkOpen(this.#host.uplinkProgress())) return false;
    if (this.missionTimeSec - this.#startSec < SETTLING_SEC) return false;
    const { progId } = computer.readProgramState();
    if (mode === "MANUAL") return progId === 0 || progId === 68;
    return (
      progId === 0 && this.crew.task === "SURFACE" && this.crew.quietForSec(this.#cabin()) !== 0
    );
  }

  public coast(dtSec: number): void {
    this.flight.coast(dtSec);
  }

  public step(dtSec: number, mode: OperationMode): number {
    if (this.#lost) return 0;
    const { computer, uplink } = this.#host;
    if (mode === "AUTO") {
      for (const action of this.crew.step(this.#cabin())) this.#host.act(action);
    }
    const word = uplink.step(dtSec);
    if (word !== null) computer.receiveUplinkWord(word);
    const mcts = this.flight.step(dtSec);
    computer.syncDisplayAlarms();
    computer.recordTelemetry(mcts);
    this.#watch();
    return mcts;
  }

  /** Speed-up that suits what is going on. */
  public autoTimeScale(mode: OperationMode): number {
    if (this.#lost || this.docked) return 1;
    const quietSec = this.crew.quietForSec(this.#cabin());
    if (this.canCoast(mode)) {
      if (quietSec === null || quietSec > 600) return 1_024;
      return quietSec > 120 ? 256 : 32;
    }
    if (mode === "MANUAL" || this.#host.computer.readProgramState().alarmCode !== null) return 1;
    const { aps, apsBurnSec } = this.flight.eagle.state;
    if (aps.ignited) {
      const { toGoSec } = this.#host.computer.readRendezvous();
      return apsBurnSec > 35 && toGoSec > 45 ? 4 : 1;
    }
    switch (this.crew.task) {
      case "BRAKE": {
        const rangeM = this.#rangeM();
        return rangeM > 1_500 ? 8 : rangeM > 300 ? 4 : 2;
      }
      case "TRANSFER":
      case "DOCK":
        return 2;
      case "ASCENT":
      case "BURN":
      case "STUCK":
        return 1;
      default:
        return quietSec === null ? 8 : quietSec > 90 ? 64 : quietSec > 20 ? 8 : 1;
    }
  }

  public readPhase(): AscentPhase {
    if (this.docked) return "DOCKED_LUNAR_ORBIT";
    if (!this.#inOrbit) return this.#lit ? "ASCENT_BURN" : "SURFACE_STAY";
    if (this.#approach !== "FAR" && this.crew.task !== "STUCK") {
      return this.#approach === "DOCKING" ? "LUNAR_DOCKING" : "TPF_BRAKING";
    }
    if (this.#burning && this.#burn && this.#burn !== "MCC") return `${this.#burn}_BURN`;
    return "ASCENT_ORBIT";
  }

  /** Eagle's centre of mass in the frame on display: the landing site's, then the Moon's. */
  public get displayPositionM(): Vec3 {
    const { site, missionTimeSec } = this.flight.eagle.state;
    if (site) return site.positionEnuM;
    const { posM, velMps, attitude } = this.#lunar();
    return this.#inOrbit
      ? posM
      : moonInertialToTranquilityEnu(posM, velMps, attitude, missionTimeSec).positionEnuM;
  }

  public readTelemetry(): AscentRendezvousTelemetry {
    const { staged, aps, apsBurnSec, apsPropellantKg, missionTimeSec } = this.flight.eagle.state;
    const eagle = this.#lunar();
    const columbia = this.#columbia();
    const geometry = computeRendezvousGeometryMci(
      eagle.posM,
      eagle.velMps,
      columbia.posM,
      columbia.velMps
    );
    const lgc = this.#host.computer.readRendezvous();
    const maneuver = this.#maneuver(lgc.progId);
    const waiting = lgc.ignitionSec > missionTimeSec;
    const targeting = lgc.progId === 12 || (lgc.progId >= 32 && lgc.progId <= 41);
    const pad = this.#host.pad();
    const planned = pad
      ? [pad.liftoffSec, pad.csiSec, pad.tpiSec].find((sec) => sec > missionTimeSec)
      : undefined;
    const next = targeting && waiting ? lgc.ignitionSec : (planned ?? null);
    const loaded = LM_ASCENT_SPEC.apsPropellantLoadedKg;
    return {
      staged,
      apsIgnited: aps.ignited,
      apsThrustN: aps.thrustN,
      apsIspSec: LM_ASCENT_SPEC.apsIspVacSec,
      apsPropellantKg,
      apsPropellantInitialKg: loaded,
      apsPropellantPct: Math.min(100, (100 * apsPropellantKg) / loaded),
      burnElapsedSec: apsBurnSec,
      targetInsertionAltM: LM_ASCENT_SPEC.targetInsertionAltM,
      targetHorizVelMps: pad?.horizontalMps ?? LM_ASCENT_SPEC.targetInsertionHorizVelMps,
      velocityToGoMps: maneuver === "NONE" || waiting ? 0 : lgc.toGainMps,
      timeToCutoffSec: aps.ignited ? Math.max(0, lgc.toGoSec) : 0,
      csmRangeM: geometry.csmRangeM,
      csmRangeRateMps: this.docked ? 0 : geometry.csmRangeRateMps,
      csmElevationDeg: geometry.csmElevationDeg,
      csmPhaseAngleDeg: geometry.csmPhaseAngleDeg,
      csmAltitudeM: geometry.csmAltitudeM,
      deltaAltitudeM: geometry.deltaAltitudeM,
      radarLocked: this.flight.readRadar() !== null,
      activeManeuver: maneuver,
      nextManeuverEtaSec: next === null ? null : next - missionTimeSec,
      nextManeuverDvMps:
        targeting && waiting && lgc.progId !== 12 && lgc.toGainMps > 0 ? lgc.toGainMps : null,
      docked: this.docked,
      descentStagePosEnuM: this.#inOrbit ? null : (this.#descentStage?.positionEnuM ?? null),
      lunarOrbitPeriluneAltM: geometry.eagleOrbit.periluneAltM,
      lunarOrbitApoluneAltM: geometry.eagleOrbit.apoluneAltM,
      lunarOrbitEccentricity: geometry.eagleOrbit.eccentricity,
    };
  }

  public readVehicle(): VehicleState6Dof {
    const s = this.flight.eagle.state;
    const motion = this.#inOrbit ? this.#orbitalMotion() : this.#siteMotion();
    const { apsPropellantKg, rcsPropellantKg } = s;
    const fuelKg = apsPropellantKg / 2.6;
    const loaded = LM_ASCENT_SPEC.apsPropellantLoadedKg;
    return {
      missionTimeSec: s.missionTimeSec,
      getSec: s.missionTimeSec,
      ...motion,
      accelerationEnuMps2: s.site
        ? ZERO_VEC3
        : quatRotateVec(motion.attitude, s.specificForceBodyMps2),
      angularVelocityBodyRadPerSec: s.angularVelocityBodyRadPerSec,
      eulerAnglesRad: quatToEulerZYX(motion.attitude),
      downrangeToTargetM: motion.slantRangeToTargetM,
      crossrangeToTargetM: 0,
      mass: s.mass,
      propellant: {
        dpsFuelKg: fuelKg,
        dpsOxidizerKg: apsPropellantKg - fuelKg,
        dpsPropellantTotalKg: apsPropellantKg,
        dpsPropellantInitialKg: loaded,
        dpsPropellantPct: Math.min(100, (100 * apsPropellantKg) / loaded),
        hoverSecondsRemaining: 0,
        rcsPropellantKg,
        rcsPropellantInitialKg: LM5_RCS_PROP_INITIAL_KG,
        sloshAngleRad: [0, 0],
        lowLevelLight: rcsPropellantKg < 25,
      },
      dps: IDLE_DPS_STATE,
      rcsJets: s.rcsJets,
      legs: [],
      imu: s.imu,
      radar: {
        powered: false,
        antennaPosition: 2,
        rangeLock: false,
        velocityLock: false,
        altitudeM: null,
        slantRangeM: null,
        velocityBodyMps: null,
        beams: [],
        dataGood: false,
        signalStrength: 0,
      },
      contactLight: s.site !== null,
      touchdownStatus: s.site ? "LANDED_NOMINAL" : "IN_FLIGHT",
      touchdownVerticalSpeedMps: null,
      touchdownHorizontalSpeedMps: null,
      touchdownTiltDeg: null,
    };
  }

  /** The other craft, placed by the origins of their own axes. */
  public readCompanions(): CompanionBodyState[] {
    const { missionTimeSec } = this.flight.eagle.state;
    const [csm] = this.flight.dockingBodies();
    const moon = getMoonStateEci(missionTimeSec);
    const posM = vecSub(csm.originM, moon.positionEciM);
    const velMps = vecSub(csm.velocityMps, moon.velocityEciMps);
    const site = moonInertialToTranquilityEnu(posM, velMps, csm.attitude, missionTimeSec);
    const columbia: CompanionBodyState = {
      id: "csm-columbia",
      label: "CSM-107 COLUMBIA",
      vehicleModel: "CSM_COLUMBIA",
      positionM: this.#inOrbit ? posM : site.positionEnuM,
      velocityMps: this.#inOrbit ? velMps : site.velocityEnuMps,
      attitude: this.#inOrbit ? csm.attitude : site.attitudeEnu,
      docked: this.docked,
    };
    if (this.#inOrbit || !this.#descentStage) return [columbia];
    return [
      {
        id: "lm-descent-stage",
        label: "LM-5 DESCENT STAGE",
        vehicleModel: "LM_EAGLE_DESCENT",
        positionM: this.#descentStage.positionEnuM,
        velocityMps: ZERO_VEC3,
        attitude: this.#descentStage.attitude,
        docked: false,
      },
      columbia,
    ];
  }

  #cabin(): AscentCabin {
    const { computer, pad } = this.#host;
    const { missionTimeSec, aps } = this.flight.eagle.state;
    return {
      missionTimeSec,
      dsky: computer.cpu.dsky.getState(),
      pad: pad(),
      uplink: this.#host.uplinkProgress(),
      engineRunning: aps.ignited,
      captured: this.docked,
      landed: this.flight.eagle.state.site !== null,
      radarOn: this.flight.switches.radarOn,
      engineStop: computer.switches.input.engineStop,
      ...this.flight.lookOut(),
    };
  }

  #watch(): void {
    const { eagle } = this.flight;
    const { aps, site, missionTimeSec } = eagle.state;
    const { recordEvent } = this.#host;
    if (!this.#columbiaTurned) {
      this.#columbiaTurned = true;
      recordEvent(
        "PHASE",
        "info",
        "COLUMBIA TURNED BY THE SIMULATOR",
        "From here until docking the simulator, not a computer or a crew, keeps Columbia's nose on Eagle."
      );
    }
    if (aps.ignited && !this.#lit) {
      this.#lit = true;
      this.#say("ASCENT_LIFTOFF");
      recordEvent(
        "PROP",
        "success",
        "ASCENT ENGINE IGNITION",
        "The LGC switched the engine on through channel 11 after the crew pressed PROCEED."
      );
    }
    if (this.#lit && !site && this.#liftoffSec === null) this.#liftoffSec = missionTimeSec;
    if (
      this.#liftoffSec !== null &&
      !this.#inOrbit &&
      this.#callout?.id === "ascent-ascent_liftoff" &&
      missionTimeSec - this.#liftoffSec > PITCHOVER_SEC
    ) {
      this.#say("ASCENT_PITCHOVER");
    }
    if (!this.#inOrbit && this.#liftoffSec !== null && !aps.ignited) this.#engineOut();

    if (this.#liftoffSec !== null || this.#inOrbit) {
      if (vecNorm(this.#lunar().posM) < MOON_RADIUS - DEEPEST_HOLLOW_M) {
        this.#lost = true;
        recordEvent("ALARM", "critical", "EAGLE HIT THE MOON", "The orbit met the surface.");
        return;
      }
    }
    if (!this.#inOrbit) return;
    if (missionTimeSec - this.#arcSec >= ARC_REFRESH_SEC) this.#refreshArc();
    this.#watchBurn();
    this.#watchApproach();
  }

  #engineOut(): void {
    const { posM, velMps } = this.#lunar();
    const orbit = computeLunarOrbitalElementsMci(posM, velMps);
    const km = (m: number): string => (m / 1_000).toFixed(1);
    this.#inOrbit = true;
    this.#refreshArc();
    const { engineOffBy } = this.flight;
    const cause =
      engineOffBy === "EMPTY"
        ? "PROPELLANT RAN OUT"
        : engineOffBy === "ENGINE_STOP"
          ? "ENGINE STOP WAS PRESSED"
          : engineOffBy === "LGC"
            ? "LGC CUT THE ENGINE OFF"
            : "ENGINE WENT OUT";
    const path = `Path ${km(orbit.periluneAltM)} by ${km(orbit.apoluneAltM)} km, ${Math.round(this.apsPropellantKg)} kg of ascent propellant left.`;
    if (orbit.periluneAltM < 0) {
      this.#host.recordEvent(
        "ALARM",
        "critical",
        `ASCENT STOPPED SHORT — ${cause}`,
        `The path comes down on the Moon again. ${path}`
      );
      return;
    }
    this.#say("ASCENT_INSERTION");
    const severity = engineOffBy === "LGC" ? "success" : "warn";
    this.#host.recordEvent("STAGE", severity, `INSERTION — ${cause}`, path);
  }

  /** P41 past its ignition time with the jets pushing, by the velocity they have given. */
  #watchBurn(): void {
    const { progId, toGoSec } = this.#host.computer.readRendezvous();
    const names = { 32: "CSI", 33: "CDH", 34: "TPI", 35: "MCC" } as const;
    if (progId in names) this.#burn = names[progId as keyof typeof names];
    if (progId !== 41 || toGoSec > BURN_LEAD_SEC) {
      this.#burning = false;
      this.#feltBeforeMps = this.flight.feltMps;
      if (progId === 41) this.#plannedMps = this.#host.computer.readRendezvous().toGainMps;
      return;
    }
    const gained = vecNorm(vecSub(this.flight.feltMps, this.#feltBeforeMps));
    if (this.#burning || !this.#burn) return;
    if (gained < Math.max(BURN_BEGUN_MPS, Math.min(0.5, BURN_BEGUN_FRACTION * this.#plannedMps))) {
      return;
    }
    this.#burning = true;
    if (this.#burn === "CSI") this.#say("CSI_BURN");
    if (this.#burn === "CDH") this.#say("CDH_BURN");
    if (this.#burn === "TPI") this.#say("TPI_IGNITION");
    this.#host.recordEvent(
      "PROP",
      "info",
      `${this.#burn === "MCC" ? "MIDCOURSE CORRECTION" : this.#burn} — RCS THRUSTING`,
      `P41 has the jets pushing. It asked for ${this.#plannedMps.toFixed(1)} m/s.`
    );
  }

  #watchApproach(): void {
    const rangeM = this.#rangeM();
    const { contact } = this.flight;
    if (this.docked && this.#approach !== "FAR") {
      this.#approach = "FAR";
      this.#say("HARD_DOCK");
      if (contact) {
        this.#host.recordEvent(
          "STAGE",
          "success",
          "CAPTURE — DOCKED WITH COLUMBIA",
          `Probe met drogue at ${contact.closingMps.toFixed(2)} m/s, ${(contact.lateralM * 100).toFixed(0)} cm off centre and ${contact.misalignmentDeg.toFixed(1)}° out of line. ${Math.round(this.rcsPropellantKg)} kg of RCS propellant left. The simulator shuts Eagle's jets off.`
        );
      }
      return;
    }
    if (this.docked) return;
    if (this.#approach === "FAR" && rangeM < BRAKING_RANGE_M) {
      this.#approach = "BRAKING";
      this.#say("TPF_BRAKING");
      this.#host.recordEvent(
        "PHASE",
        "info",
        "TERMINAL BRAKING",
        "From here the crew flies by hand, from the radar tape, the needles and the view outside. The simulator keeps Columbia facing Eagle, and holds her still from 60 m."
      );
    }
    if (this.#approach === "BRAKING" && rangeM < DOCKING_RANGE_M) {
      this.#approach = "DOCKING";
      this.#say("DOCKING_APPROACH");
    }
    if (contact && !contact.captured && contact.missionTimeSec !== this.#missedSec) {
      this.#missedSec = contact.missionTimeSec;
      this.#host.recordEvent(
        "ALARM",
        "warn",
        "CONTACT WITHOUT CAPTURE",
        `Closing ${contact.closingMps.toFixed(2)} m/s, ${(contact.lateralM * 100).toFixed(0)} cm off centre moving ${contact.lateralMps.toFixed(2)} m/s sideways, ${contact.misalignmentDeg.toFixed(1)}° out of line. The latches did not take, and the ships bounced apart.`
      );
    }
  }

  #maneuver(progId: number): AscentManeuverId {
    if (!this.#inOrbit) return this.#lit ? "P12_ASCENT" : "NONE";
    if (this.docked) return "NONE";
    if (this.#approach !== "FAR") return this.#approach === "DOCKING" ? "DOCKING" : "TPF";
    if (progId !== 41 || !this.#burning || !this.#burn) return "NONE";
    return this.#burn === "MCC" ? "TPI" : this.#burn;
  }

  #lunar(): { readonly posM: Vec3; readonly velMps: Vec3; readonly attitude: Quat } {
    const { positionEciM, velocityEciMps, attitude, missionTimeSec } = this.flight.eagle.state;
    const moon = getMoonStateEci(missionTimeSec);
    return {
      posM: vecSub(positionEciM, moon.positionEciM),
      velMps: vecSub(velocityEciMps, moon.velocityEciMps),
      attitude,
    };
  }

  #columbia(): { readonly posM: Vec3; readonly velMps: Vec3 } {
    const { positionEciM, velocityEciMps } = this.flight.columbia;
    const moon = getMoonStateEci(this.missionTimeSec);
    return {
      posM: vecSub(positionEciM, moon.positionEciM),
      velMps: vecSub(velocityEciMps, moon.velocityEciMps),
    };
  }

  #rangeM(): number {
    return vecNorm(vecSub(this.flight.columbia.positionEciM, this.flight.eagle.state.positionEciM));
  }

  #refreshArc(): void {
    const s = this.flight.eagle.state;
    this.#arcSec = s.missionTimeSec;
    const step = ARC_SEC / (ARC_POINTS - 1);
    let at = { positionEciM: s.positionEciM, velocityEciMps: s.velocityEciMps };
    const points: Vec3[] = [];
    for (let i = 0; i < ARC_POINTS; i++) {
      const tSec = s.missionTimeSec + i * step;
      points.push(vecSub(at.positionEciM, getMoonStateEci(tSec).positionEciM));
      at = fallEci(at.positionEciM, at.velocityEciMps, tSec, step, this.#host.perturbations());
    }
    this.#arc = points;
  }

  #orbitalMotion() {
    const { posM, velMps, attitude } = this.#lunar();
    const orbit = computeLunarOrbitalElementsMci(posM, velMps);
    return {
      positionEnuM: posM,
      velocityEnuMps: velMps,
      attitude,
      altitudeM: orbit.altitudeM,
      terrainElevationM: 0,
      verticalSpeedMps: orbit.radialSpeedMps,
      horizontalSpeedMps: orbit.horizontalSpeedMps,
      slantRangeToTargetM: this.#rangeM(),
    };
  }

  #siteMotion() {
    const { site, missionTimeSec } = this.flight.eagle.state;
    const lunar = this.#lunar();
    const orbit = computeLunarOrbitalElementsMci(lunar.posM, lunar.velMps);
    const { positionEnuM, velocityEnuMps, attitudeEnu } = moonInertialToTranquilityEnu(
      lunar.posM,
      lunar.velMps,
      lunar.attitude,
      missionTimeSec
    );
    const position = site?.positionEnuM ?? positionEnuM;
    const boulders = this.#host.perturbations().boulderFieldAtLanding;
    const home =
      this.#descentStage?.positionEnuM ?? TRANQUILITY_TERRAIN_META.actualTranquilityBaseEnuM;
    return {
      positionEnuM: position,
      velocityEnuMps: site ? ZERO_VEC3 : velocityEnuMps,
      attitude: site?.attitudeEnu ?? attitudeEnu,
      altitudeM: getAltitudeAboveTerrain(position, boulders),
      terrainElevationM: getSurfaceEnuZ(position[0], position[1], boulders),
      verticalSpeedMps: site ? 0 : orbit.radialSpeedMps,
      horizontalSpeedMps: site ? 0 : Math.hypot(velocityEnuMps[0], velocityEnuMps[1]),
      slantRangeToTargetM: vecNorm(vecSub(position, home)),
    };
  }

  #say(id: AscentMilestoneCalloutId): void {
    this.#callout = buildAscentCrewCallout(id, this.missionTimeSec, this.missionTimeSec);
  }
}
