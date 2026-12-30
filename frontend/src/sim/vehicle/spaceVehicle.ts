/**
 * Physical AS-506 Space Vehicle Assembly (Saturn V + CSM-107 Columbia + LM-5 Eagle).
 *
 * Composes the three physical craft and owns the unified full-vehicle propellant tree,
 * handoff counter, and all physical mating/separation and internal coordinate-frame
 * handoff transitions:
 * - Handoff 1: Launch (`EARTH_KSC_ENU`) -> Cislunar (`EARTH_INERTIAL`) at SECO-1
 * - Undocking: CSM-107 Columbia & LM-5 Eagle separation in lunar orbit
 * - Handoff 2: Lunar Orbit (`MOON_INERTIAL`) -> Powered Descent (`MOON_TRANQUILITY_ENU`) at P63 Average-G
 * - Handoff 3: Tranquility Base Surface (`P68_LANDED`) -> Lunar Ascent & Rendezvous (`AscentLeg`)
 * - Handoff 4: Docked Lunar Orbit (`MOON_INERTIAL`) -> Return (`EARTH_INERTIAL`) & TEI Prep
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  CM_REENTRY_SPEC,
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  RAD_TO_DEG,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  ZERO_VEC3,
  type ControlMode,
  type GuidancePhase,
  type ManeuverPad,
  type MutableFullVehiclePropellantTree,
  type OperationMode,
  type PerturbationConfig,
  type Vec3,
  type VehicleState6Dof,
} from "../../contracts";
import type { ContinuousMilestoneCalloutId } from "../../crew";
import { CISLUNAR_SUBPHASE } from "../../fsw";
import { columbiaAt } from "../../mission-control";
import {
  computeCislunarMassProperties,
  computeLmMassProperties,
  convertLunarOrbitToLmInitial,
  createInitialFullPropellantTree,
  getMoonStateEci,
  undock,
  vecAdd,
  vecSub,
  type CislunarStepResult,
  type LmOrbitPhysicsEngine,
} from "../../physics";
import type { AscentLeg, AscentLegHost } from "../ascentLeg";
import type { RecordEventFn } from "../groundLink";
import { Columbia, predictReturnEciArc } from "./columbia";
import { Eagle, LM_PLATFORM } from "./eagle";
import { SaturnV } from "./saturnV";

export interface HandoffLaunchToCislunarOptions {
  readonly onSwitchToCislunar: (cislunarStep: CislunarStepResult) => void;
  readonly resetHistoryOnly: (posEciM: Vec3) => void;
  readonly triggerCallout: (id: ContinuousMilestoneCalloutId) => void;
  readonly recordEvent: RecordEventFn;
}

export interface UndockEagleOptions {
  readonly resolveEagleControlMode: () => ControlMode;
  readonly onUndocked: () => void;
  readonly triggerCallout: (id: ContinuousMilestoneCalloutId) => void;
  readonly recordEvent: RecordEventFn;
}

export interface HandoffOrbitToDescentOptions {
  readonly onSwitchToDescent: (info: {
    readonly vehicle: VehicleState6Dof;
    readonly phase: GuidancePhase;
  }) => void;
  readonly resetHistoryOnly: (posEnuM: Vec3) => void;
  readonly recordEvent: RecordEventFn;
}

export interface HandoffDescentToAscentOptions {
  readonly operationMode: OperationMode;
  readonly ascentHost: Omit<AscentLegHost, "computer" | "perturbations" | "columbiaPropellant">;
  readonly onSwitchToAscent: () => void;
  readonly recordEvent: RecordEventFn;
}

export interface HandoffAscentToReturnOptions {
  readonly operationMode: OperationMode;
  readonly timeScale: number;
  readonly teiPlan: ManeuverPad | null;
  readonly onResetReturnState: () => void;
  readonly onSwitchToReturn: (missionTimeSec: number, csmPosEci: Vec3) => void;
  readonly recordEvent: RecordEventFn;
}

/**
 * Physical AS-506 Space Vehicle Assembly composing Saturn V, CSM-107 Columbia, and LM-5 Eagle.
 */
export class SpaceVehicle {
  public readonly saturnV: SaturnV;
  public readonly columbia: Columbia;
  public readonly eagle: Eagle;

  public handoffCount = 0;
  public propTree: MutableFullVehiclePropellantTree = { ...createInitialFullPropellantTree() };

  private perturbations: PerturbationConfig;

  constructor(perturbations: PerturbationConfig) {
    this.perturbations = { ...perturbations };
    this.saturnV = new SaturnV(this.perturbations);
    this.columbia = new Columbia(this.perturbations);
    this.eagle = new Eagle(this.perturbations);
  }

  // -------------------------------------------------------------------------
  // Configuration, Reset & Propellant Synchronization
  // -------------------------------------------------------------------------

  public setPerturbations(perturbations: PerturbationConfig): void {
    this.perturbations = { ...perturbations };
    this.saturnV.setPerturbations(this.perturbations);
    this.columbia.setPerturbations(this.perturbations);
    this.eagle.setPerturbations(this.perturbations);
  }

  public resetForPreset(): void {
    this.handoffCount = 0;
    this.columbia.resetForPreset();
    this.eagle.resetForPreset();
    this.setPropTree({ ...createInitialFullPropellantTree() });
  }

  /** Replace the full-vehicle propellant tree and synchronize Saturn V stage propellant mirrors. */
  public setPropTree(tree: MutableFullVehiclePropellantTree): void {
    this.propTree = tree;
    this.syncSaturnVStagePropellants();
  }

  /** Keep `saturnV`'s S-IC / S-II / S-IVB propellant fields aligned with `propTree`. */
  public syncSaturnVStagePropellants(): void {
    this.saturnV.s1cPropKg = this.propTree.s1cPropKg;
    this.saturnV.s2PropKg = this.propTree.s2PropKg;
    this.saturnV.s4bPropKg = this.propTree.s4bPropKg;
  }

  /** Keep Columbia's CMC ticking during long coasts while the flight is followed from Eagle. */
  public mindUndockedColumbia(nowSec: number): void {
    const leg = this.eagle.ascentLeg;
    const attitude = leg ? leg.flight.columbia.attitude : this.columbia.csmOrbital?.attitude;
    this.columbia.mindComputerWhileUndocked(nowSec, attitude);
  }

  // -------------------------------------------------------------------------
  // Physical Mating / Separation & Coordinate-Frame Handoff Transitions
  // -------------------------------------------------------------------------

  /**
   * Handoff 1 (`EARTH_KSC_ENU -> EARTH_INERTIAL` at SECO-1):
   * Exact zero-reset transform from Saturn V launch frame to ECI Earth Parking Orbit.
   */
  public handoffLaunchToCislunar(opts: HandoffLaunchToCislunarOptions): CislunarStepResult {
    const cislunarInit = this.saturnV.computeHandoff1InitialState(this.propTree);
    this.columbia.cislunarStep = this.columbia.cislunarPhysics.resetFromExactEciState(cislunarInit);

    // The computer and its platform fly on. Only the wiring around them changes.
    this.columbia.cmc.takeOver(this.columbia.launchCmc.switches);

    this.handoffCount += 1;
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

    opts.onSwitchToCislunar(this.columbia.cislunarStep);

    // Preserve unified mission event log while resetting trajectory history to the new ECI frame
    opts.resetHistoryOnly(this.columbia.cislunarStep.state.positionEnuM);
    opts.triggerCallout("EPO_COAST");
    const injectionTimeSec = this.saturnV.injectionTimeSec;
    opts.recordEvent(
      "STAGE",
      "success",
      "HANDOFF 1 — EARTH PARKING ORBIT (ECI)",
      `Zero-reset KSC ENU -> ECI transform complete (${Math.round(this.propTree.s4bPropKg)} kg S-IVB fuel, ${injectionTimeSec === null ? "no TLI target in the LVDC" : `TLI at T+${Math.round(injectionTimeSec)} s`}).`
    );
    return this.columbia.cislunarStep;
  }

  /**
   * Physical CSM-107 Columbia / LM-5 Eagle undocking in lunar orbit:
   * conserves linear momentum across both craft, puts Columbia on solo lunar orbit coast
   * (with simulator P00 fallback if P40 was still armed), and powers up Eagle's LGC.
   */
  public undockEagle(opts: UndockEagleOptions): void {
    const state = this.columbia.cislunarStep.state;
    this.propTree.lmUndocked = true;
    this.propTree.lmGearDeployFrac = 0;

    // Both keep the place, attitude and velocity they had docked, and Columbia backs away
    const { lmDpsFuelKg, lmDpsOxKg, lmRcsPropKg, spsPropKg, smRcsPropKg } = this.propTree;
    const [columbiaState, eagleState] = undock(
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
    const lmOrbit = this.eagle.createOrbitPhysics({
      missionTimeSec: state.missionTimeSec,
      ...eagleState,
      propTree: this.propTree,
    });
    opts.onUndocked();
    this.columbia.enterUndockedOrbit(columbiaState, state.missionTimeSec, opts.recordEvent);
    this.eagle.powerUpLgcInOrbit(opts.resolveEagleControlMode(), state, this.propTree);

    opts.triggerCallout("LM_UNDOCKING");
    opts.recordEvent(
      "STAGE",
      "success",
      "LM-5 EAGLE UNDOCKING — COLUMBIA & EAGLE SEPARATE",
      `LM-5 Eagle undocked from CSM-107 Columbia at alt ${(this.columbia.cislunarStep.cislunar.moonAltitudeM / 1000).toFixed(1)} km; unfolding landing gear. Eagle's own computer is in control, idling in P00.`
    );
    opts.recordEvent(
      "PHASE",
      "info",
      "COLUMBIA HELD BY THE SIMULATOR",
      "The simulator, not a computer or a crew, backs Columbia away at 0.12 m/s and holds her attitude while Eagle is gone. Her own computer runs as in any long coast."
    );
    const { gimbalAnglesRad, gimbalLockWarning } = lmOrbit.state.imu;
    if (gimbalLockWarning) {
      opts.recordEvent(
        "ALARM",
        "warn",
        "EAGLE UNDOCKED NEAR GIMBAL LOCK",
        `Eagle's platform has its middle gimbal at ${(gimbalAnglesRad[2] * RAD_TO_DEG).toFixed(0)}°, beyond the 70° warning. At 90° it cannot hold its alignment.`
      );
    }
  }

  /**
   * Handoff 2 (`MOON_INERTIAL -> MOON_TRANQUILITY_ENU` at P63 Average-G):
   * changes only the axes Eagle is described in; vehicle, platform, and LGC carry on untouched.
   */
  public handoffOrbitToDescent(
    orbiting: LmOrbitPhysicsEngine,
    opts: HandoffOrbitToDescentOptions
  ): void {
    const lm = this.eagle.orbitalState!;
    const csm = this.columbia.csmOrbital!;
    const tCur = this.eagle.orbitalTimeSec;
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

    this.eagle.descentVehicle = this.eagle.descentPhysics.resetFromExactState({
      ...handoff.lmInitial,
      platform: LM_PLATFORM,
      carried: orbiting.carried,
    });
    const { tIgnSec } = this.eagle.lgc.readDescentPreparation();
    this.eagle.pdiStartTimeSec = tIgnSec;
    this.eagle.awaitingPdi = true;
    this.eagle.descentGivenUp = false;
    this.eagle.hasLiveCsmCompanion = true;
    this.eagle.cachedCsmCompanionEnu = handoff.csmCompanion;

    const { progId, phase } = this.eagle.lgc.readProgramState();
    this.eagle.rendezvousRadar.reset(0);

    this.handoffCount += 1;
    this.eagle.orbitPhysics = null; // From here on Eagle is `descentVehicle`
    opts.onSwitchToDescent({ vehicle: this.eagle.descentVehicle, phase });
    opts.resetHistoryOnly(this.eagle.descentVehicle.positionEnuM);

    opts.recordEvent(
      "STAGE",
      "success",
      "HANDOFF 2 — P63 AVERAGE-G",
      `The LGC is in P${progId}, navigating on its accelerometers from the state vector it was sent, with ignition in ${(tIgnSec - tCur).toFixed(1)} s. Alt ${(this.eagle.descentVehicle.altitudeM / 1000).toFixed(2)} km, ${(this.eagle.descentVehicle.downrangeToTargetM / 1000).toFixed(1)} km East (${Math.round(this.propTree.lmDpsFuelKg + this.propTree.lmDpsOxKg)} kg DPS prop carried). Only the simulator's axes change here.`
    );
  }

  /**
   * Handoff 3 (`DESCENT -> ASCENT` on the Tranquility Base surface):
   * Eagle, her tanks, her LGC memory, and Columbia's orbit carry on untouched into `AscentLeg`.
   */
  public handoffDescentToAscent(opts: HandoffDescentToAscentOptions): AscentLeg {
    const { missionTimeSec, positionEnuM, attitude } = this.eagle.descentVehicle;
    const planned = columbiaAt(missionTimeSec);
    const moon = getMoonStateEci(missionTimeSec);
    // A descent checkpoint has no Columbia of its own; use the planned mission's.
    const columbiaState =
      this.eagle.hasLiveCsmCompanion && this.columbia.csmOrbital
        ? {
            positionEciM: this.columbia.csmOrbital.posEci,
            velocityEciMps: this.columbia.csmOrbital.velEci,
            attitude: this.columbia.csmOrbital.attitude,
          }
        : {
            positionEciM: vecAdd(moon.positionEciM, planned.posMciM),
            velocityEciMps: vecAdd(moon.velocityEciMps, planned.velMciMps),
          };
    const { lmApsPropKg, lmRcsPropKg, lmDpsFuelKg, lmDpsOxKg, spsPropKg, smRcsPropKg } =
      this.propTree;

    this.eagle.lgc.switches = {
      ...this.eagle.lgc.switches,
      controlMode: LUNAR_ASCENT_RENDEZVOUS_STAGE.defaultControlMode[opts.operationMode],
    };
    const leg = this.eagle.beginAscentLeg(
      {
        missionTimeSec,
        start: { positionEnuM, attitudeEnu: attitude },
        staged: false,
        descentStageKg: lmDpsFuelKg + lmDpsOxKg,
        apsPropellantKg: lmApsPropKg,
        rcsPropellantKg: lmRcsPropKg,
        columbia: columbiaState,
        situation: "LANDED",
      },
      {
        ...opts.ascentHost,
        columbiaPropellant: { spsKg: spsPropKg, smRcsKg: smRcsPropKg },
      }
    );
    opts.onSwitchToAscent();
    opts.recordEvent(
      "STAGE",
      "success",
      "TRANQUILITY BASE — SURFACE STAY",
      `${Math.round(lmApsPropKg)} kg of ascent propellant and ${Math.round(lmRcsPropKg)} kg of RCS propellant aboard. Mission Control sends the liftoff time, the insertion target and Columbia's state vector about an hour before liftoff.`
    );
    return leg;
  }

  /**
   * Handoff 4 (`ASCENT -> RETURN` from docked lunar orbit `MCI -> ECI`):
   * transforms Columbia's live state into `EARTH_INERTIAL`, carries remaining propellants,
   * runs Columbia's CMC forward to current time, and prepares LM ascent stage jettison & TEI.
   */
  public handoffAscentToReturn(opts: HandoffAscentToReturnOptions): void {
    const { flight, missionTimeSec: tCur } = this.eagle.ascentLeg!;
    const getCur = tCur;
    const { positionEciM: csmPosEci, velocityEciMps: csmVelEci, attitude } = flight.columbia;
    const [, eagleBody] = flight.dockingBodies();

    opts.onResetReturnState();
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
      posEci: eagleBody.originM,
      velEci: csmVelEci,
      attitude: eagleBody.attitude,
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

    this.columbia.flyReturnCsmFrom(this.columbia.returnCsm, this.propTree);
    const flewHere = this.columbia.columbiaRanToSec !== null;
    if (flewHere) this.columbia.runComputerWhileUndocked(tCur, attitude);
    this.columbia.columbiaRanToSec = null;
    this.columbia.resetSwitches(
      TEI_REENTRY_SPLASHDOWN_STAGE.defaultControlMode[opts.operationMode]
    );
    if (flewHere) {
      this.columbia.cmc.takeOver(this.columbia.cmc.switches);
    } else {
      // A preset that began with Eagle already alone has no computer for Columbia yet
      this.columbia.cmc.resetWithReturnUplink(
        this.columbia.buildReturnEciVehicleState(this.propTree),
        this.columbia.buildReturnEciCislunarTelemetry(this.propTree, opts.timeScale),
        CISLUNAR_SUBPHASE.LUNAR_ORBIT
      );
    }

    opts.onSwitchToReturn(tCur, csmPosEci);
    opts.recordEvent(
      "STAGE",
      "success",
      "HANDOFF — MCI -> ECI RETURN & TEI PREP",
      `Zero-reset MCI -> ECI handoff complete (${Math.round(this.propTree.spsPropKg)} kg SPS prop carried). ${opts.teiPlan ? `TEI is ${opts.teiPlan.deltaVMps.toFixed(1)} m/s in ${Math.round(opts.teiPlan.tIgnSec - tCur)} s.` : "The crew has no TEI PAD."}`
    );
  }
}
