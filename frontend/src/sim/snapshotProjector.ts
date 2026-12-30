/**
 * Pure read-only snapshot projection for `UnifiedMissionSimulation`.
 *
 * Projects live physical spacecraft, flight computers, crew telemetry, recorders,
 * and mission director state into immutable `ObservatorySnapshot` payloads across all
 * 5 Apollo 11 legs (`LAUNCH`, `CISLUNAR`, `DESCENT`, `ASCENT`, `RETURN`).
 *
 * Zero simulation state mutation, zero React or DOM dependencies.
 */

import {
  CISLUNAR_LOI_STAGE,
  CSM_SPEC,
  LAUNCH_TLI_STAGE,
  POWERED_DESCENT_STAGE,
  SATURN_V_STAGES,
  SIVB_TLI_SPEC,
  type CislunarTelemetry,
  type CompanionBodyState,
  type CrewKeypress,
  type GuidancePhase,
  type LvdcAuthority,
  type ManeuverPad,
  type MissionContinuityTelemetry,
  type MissionLegId,
  type MissionStageDescriptor,
  type ObservatorySnapshot,
  type OperationMode,
  type PerturbationConfig,
  type ReceivedMessageView,
  type ReentryPhase,
  type SimPerfStats,
  type SimScenarioPreset,
  type VehicleState6Dof,
} from "../contracts";
import { dapEquivalentStick, gimbalEquivalentStick, type ApolloCrew, type PadBook } from "../crew";
import { clamp } from "../physics";
import { predictTrajectory, withTargetRanges } from "./agcDownlink";
import type { CislunarComputerHarness } from "./cislunarComputerHarness";
import type { LuminaryLgcHarness } from "./computerHarness";
import type { FlightRecorder } from "./flightRecorder";
import type { MissionLog } from "./missionLog";
import type { CislunarSubMode } from "./scenarioFactory";
import type { ReturnSubMode } from "./vehicle/columbia";
import { LM_PLATFORM } from "./vehicle/eagle";
import type { SpaceVehicle } from "./vehicle/spaceVehicle";

/** Read-only inputs required to project a complete `ObservatorySnapshot`. */
export interface SnapshotProjectionContext {
  readonly currentPreset: SimScenarioPreset;
  readonly activeLeg: MissionLegId;
  readonly stage: MissionStageDescriptor;
  readonly vehicle: SpaceVehicle;
  readonly crew: ApolloCrew;
  readonly crewPads: PadBook;
  readonly eventRecorder: FlightRecorder;
  readonly descentLog: MissionLog;
  readonly received: readonly ReceivedMessageView[];
  readonly operationMode: OperationMode;
  readonly paused: boolean;
  readonly timeScale: number;
  readonly autoTimeScale: boolean;
  readonly perturbations: PerturbationConfig;
  readonly lastKeypress: CrewKeypress | null;
  readonly perf: SimPerfStats;
  readonly cislunarMode: CislunarSubMode;
  readonly returnMode: ReturnSubMode;
  readonly mcc2DeltaVMps: number | null;
  readonly doiWindowSec: number | null;
  readonly returnMccDeltaVMps: number | null;
  readonly orbitComputer: CislunarComputerHarness | LuminaryLgcHarness;
  readonly getEffectiveCislunarPhase: () => GuidancePhase;
  readonly getCislunarLvdcAuthority: () => LvdcAuthority;
  readonly getEffectiveReturnPhase: () => ReentryPhase;
  readonly estimateReturnNextEventEtaSec: () => number | null;
}

/** Build the cross-leg continuous mission telemetry block shared across all 5 legs. */
export function buildMissionContinuity(
  ctx: Pick<
    SnapshotProjectionContext,
    | "currentPreset"
    | "activeLeg"
    | "vehicle"
    | "crewPads"
    | "mcc2DeltaVMps"
    | "doiWindowSec"
    | "returnMccDeltaVMps"
  >,
  vehicle: VehicleState6Dof
): MissionContinuityTelemetry {
  const getOffset = vehicle.getSec - vehicle.missionTimeSec;
  const tliPlan: ManeuverPad | null = ctx.crewPads.pad("TLI");
  const returnTeiPlan: ManeuverPad | null = ctx.crewPads.pad("TEI");
  return {
    continuousMission: ctx.currentPreset === "FULL_MISSION" || ctx.currentPreset === "LAUNCH_FULL",
    activeLeg: ctx.activeLeg,
    missionElapsedSec: vehicle.getSec,
    propellants: { ...ctx.vehicle.propTree },
    handoffCount: ctx.vehicle.handoffCount,
    tliWindowSec: tliPlan ? tliPlan.tIgnSec : null,
    mcc2DeltaVMps: ctx.mcc2DeltaVMps,
    doiWindowSec: ctx.doiWindowSec,
    ascentWindowSec: ctx.crewPads.ascent ? ctx.crewPads.ascent.liftoffSec + getOffset : null,
    teiWindowSec: returnTeiPlan ? returnTeiPlan.tIgnSec + getOffset : null,
    mccReturnDeltaVMps: ctx.returnMccDeltaVMps,
    smJettisoned: ctx.vehicle.propTree.smJettisoned === true,
  };
}

/** Build cislunar telemetry view when Eagle is flying free in lunar orbit. */
export function buildEagleOrbitalCislunarTelemetry(
  vehicle: SpaceVehicle,
  cislunarMode: CislunarSubMode,
  timeScale: number
): CislunarTelemetry {
  return vehicle.eagle.buildOrbitalCislunarTelemetry({
    baseCislunar: vehicle.columbia.cislunarStep.cislunar,
    propTree: vehicle.propTree,
    csmOrbital: vehicle.columbia.csmOrbital,
    isDoiBurn: cislunarMode === "DOI_BURN",
    isDoiCoastHighWarp: cislunarMode === "DOI_COAST_TO_PDI" && timeScale > 16,
  });
}

/** Project Leg 1 (Saturn V Launch & Earth Parking Orbit Insertion) snapshot. */
export function buildLaunchSnapshot(ctx: SnapshotProjectionContext): ObservatorySnapshot {
  const { phase } = ctx.vehicle.columbia.launchCmc.readProgramState();
  const vehicle = ctx.vehicle.saturnV.stepResult.state;
  const launch = ctx.vehicle.saturnV.stepResult.launch;
  const klumpp = ctx.vehicle.columbia.launchCmc.readGuidance(vehicle);
  const dap = ctx.vehicle.columbia.launchCmc.readDap();
  const { controlMode, input } = ctx.vehicle.columbia.launchCmc.switches;
  const authority = ctx.vehicle.saturnV.getLaunchAuthority(ctx.operationMode);

  const gimbalMaxRad =
    launch.activeStage <= 3 ? SATURN_V_STAGES[launch.activeStage - 1].gimbalMaxRad : 0;
  const autoStick =
    gimbalMaxRad > 0
      ? gimbalEquivalentStick(launch.gimbalPitchRad, launch.gimbalYawRad, gimbalMaxRad, dap.roll)
      : dapEquivalentStick(dap);

  return {
    stage: LAUNCH_TLI_STAGE,
    companionBodies: ctx.vehicle.saturnV.stepResult.companionBodies,
    launch,
    lvdc: ctx.vehicle.saturnV.getLvdcSnapshot(authority),
    mission: buildMissionContinuity(ctx, vehicle),
    simTimeSec: vehicle.missionTimeSec,
    paused: ctx.paused,
    timeScale: ctx.timeScale,
    autoTimeScale: ctx.autoTimeScale,
    phase: launch.holdDownReleased ? phase : "PRE_LAUNCH",
    controlMode,
    perturbations: ctx.perturbations,
    vehicle,
    klumpp,
    dap,
    agc: ctx.vehicle.columbia.launchCmc.readSnapshot(),
    crew: {
      operationMode: ctx.operationMode,
      stick:
        ctx.operationMode === "AUTO"
          ? autoStick
          : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
      lastKeypress: ctx.lastKeypress,
    },
    events: ctx.eventRecorder.getEvents(),
    activeCrewCallout: null,
    trajectoryHistoryEnuM: ctx.eventRecorder.getTrajectoryHistory(),
    predictedTrajectoryEnuM: ctx.vehicle.saturnV.predictedArc,
    perf: { ...ctx.perf },
  };
}

/** Project Leg 2 (EPO Coast -> TLI -> TD&E -> Translunar Coast -> LOI -> Undock -> DOI -> PDI) snapshot. */
export function buildCislunarSnapshot(ctx: SnapshotProjectionContext): ObservatorySnapshot {
  const phase = ctx.getEffectiveCislunarPhase();
  const eagleInOrbit = ctx.vehicle.eagle.orbitPhysics !== null;
  const cislunarStep = ctx.vehicle.columbia.cislunarStep;
  const csmOrbital = ctx.vehicle.columbia.csmOrbital;

  const vehicle = eagleInOrbit
    ? ctx.vehicle.eagle.buildOrbitalVehicleState(cislunarStep.state, ctx.vehicle.propTree)
    : cislunarStep.state;
  const cislunar = eagleInOrbit
    ? buildEagleOrbitalCislunarTelemetry(ctx.vehicle, ctx.cislunarMode, ctx.timeScale)
    : cislunarStep.cislunar;

  const companionBodies: CompanionBodyState[] =
    eagleInOrbit && csmOrbital
      ? [
          {
            id: "csm-columbia",
            label: "CSM-107 Columbia",
            vehicleModel: "CSM_COLUMBIA",
            positionM: csmOrbital.posEci,
            velocityMps: csmOrbital.velEci,
            attitude: csmOrbital.attitude,
            docked: false,
          },
        ]
      : [...cislunarStep.companionBodies];

  const computer = ctx.orbitComputer;
  const klumpp = eagleInOrbit
    ? ctx.vehicle.eagle.lgc.readOrbitGuidance(vehicle, cislunar, LM_PLATFORM)
    : ctx.vehicle.columbia.cmc.readGuidance(vehicle, cislunar);
  const dap = computer.readDap();
  const { controlMode, input } = computer.switches;
  const authority = ctx.getCislunarLvdcAuthority();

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
    ctx.crew.activeContinuousCallout &&
    vehicle.missionTimeSec - ctx.crew.activeContinuousCallout.missionTimeSec <= 30
      ? ctx.crew.activeContinuousCallout
      : null;

  return {
    stage: CISLUNAR_LOI_STAGE,
    companionBodies,
    cislunar,
    lvdc: ctx.vehicle.saturnV.getLvdcSnapshot(authority),
    mission: buildMissionContinuity(ctx, vehicle),
    simTimeSec: vehicle.missionTimeSec,
    paused: ctx.paused,
    timeScale: ctx.timeScale,
    autoTimeScale: ctx.autoTimeScale,
    phase,
    controlMode,
    perturbations: ctx.perturbations,
    vehicle,
    klumpp,
    dap,
    agc: computer.readSnapshot(),
    crew: {
      operationMode: ctx.operationMode,
      stick:
        ctx.operationMode === "AUTO" && !ctx.crew.dockingPilot.flying
          ? autoStick
          : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
      lastKeypress: ctx.lastKeypress,
    },
    events: ctx.eventRecorder.getEvents(),
    activeCrewCallout: recentContinuous,
    trajectoryHistoryEnuM: ctx.eventRecorder.getTrajectoryHistory(),
    predictedTrajectoryEnuM: eagleInOrbit
      ? ctx.vehicle.eagle.cachedPredictedArc
      : ctx.vehicle.columbia.cachedPredictedArc,
    perf: { ...ctx.perf },
  };
}

/** Project Leg 3 (Lunar Powered Descent P63/P64/P65/P66/P68) snapshot. */
export function buildDescentSnapshot(ctx: SnapshotProjectionContext): ObservatorySnapshot {
  const descentComputer = ctx.vehicle.eagle.lgc;
  const lmVehicle = ctx.vehicle.eagle.descentVehicle;
  const { phase } = descentComputer.readProgramState();
  const klumpp = descentComputer.readGuidance(lmVehicle, ctx.perturbations.boulderFieldAtLanding);
  const vehicle = withTargetRanges(lmVehicle, klumpp.lpdTargetEnuM);
  const dap = descentComputer.readDap();
  const { controlMode, input } = descentComputer.switches;

  return {
    stage: POWERED_DESCENT_STAGE,
    companionBodies: ctx.vehicle.eagle.cachedCsmCompanionEnu
      ? [ctx.vehicle.eagle.cachedCsmCompanionEnu]
      : [],
    mission: buildMissionContinuity(ctx, vehicle),
    simTimeSec: vehicle.missionTimeSec,
    paused: ctx.paused,
    timeScale: ctx.timeScale,
    autoTimeScale: ctx.autoTimeScale,
    phase,
    controlMode,
    perturbations: ctx.perturbations,
    vehicle,
    klumpp,
    dap,
    agc: descentComputer.readSnapshot(),
    crew: {
      operationMode: ctx.operationMode,
      stick:
        ctx.operationMode === "AUTO"
          ? dapEquivalentStick(dap)
          : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
      lastKeypress: ctx.lastKeypress,
      engineStopLatched: input.engineStop,
    },
    events: ctx.eventRecorder.getEvents(),
    activeCrewCallout: null,
    trajectoryHistoryEnuM: ctx.descentLog.getTrajectory(),
    predictedTrajectoryEnuM: predictTrajectory(vehicle, klumpp),
    perf: { ...ctx.perf },
  };
}

/** Project Leg 4 (Lunar Surface Stay, Ascent, Rendezvous & Docking) snapshot. */
export function buildAscentSnapshot(ctx: SnapshotProjectionContext): ObservatorySnapshot {
  const leg = ctx.vehicle.eagle.ascentLeg!;
  const descentComputer = ctx.vehicle.eagle.lgc;
  const vehicle = leg.readVehicle();
  const dap = descentComputer.readDap();
  const { controlMode, input } = descentComputer.switches;

  return {
    stage: ctx.stage,
    companionBodies: leg.readCompanions(),
    ascent: leg.readTelemetry(),
    mission: buildMissionContinuity(ctx, vehicle),
    simTimeSec: vehicle.missionTimeSec,
    paused: ctx.paused,
    timeScale: ctx.timeScale,
    autoTimeScale: ctx.autoTimeScale,
    phase: leg.readPhase(),
    controlMode,
    perturbations: ctx.perturbations,
    vehicle,
    klumpp: {
      ...descentComputer.readGuidance(vehicle, ctx.perturbations.boulderFieldAtLanding),
      tgoSec: leg.timeToGoSec,
    },
    dap,
    agc: descentComputer.readSnapshot(),
    crew: {
      operationMode: ctx.operationMode,
      // The crew's own hand is on the stick once they dock
      stick:
        ctx.operationMode === "AUTO" && controlMode === "PGNS_AUTO"
          ? dapEquivalentStick(dap)
          : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
      lastKeypress: ctx.lastKeypress,
      engineStopLatched: input.engineStop,
    },
    events: ctx.eventRecorder.getEvents(),
    activeCrewCallout: leg.callout,
    trajectoryHistoryEnuM: ctx.eventRecorder.getTrajectoryHistory(),
    predictedTrajectoryEnuM: leg.inOrbit ? leg.arc : [vehicle.positionEnuM],
    perf: { ...ctx.perf },
  };
}

/** Project Leg 5 (LM Jettison, TEI, Transearth Coast, MCC-5, SM Jettison, Entry & Splashdown) snapshot. */
export function buildReturnSnapshot(ctx: SnapshotProjectionContext): ObservatorySnapshot {
  const columbia = ctx.vehicle.columbia;
  const cislunarComputer = columbia.cmc;
  const isEntry = ctx.returnMode === "ATMOSPHERIC_ENTRY" && columbia.reentryStep !== null;
  const phase = ctx.getEffectiveReturnPhase();
  const vehicle = isEntry
    ? columbia.reentryStep!.state
    : columbia.buildReturnEciVehicleState(ctx.vehicle.propTree);
  const reentry = isEntry
    ? columbia.buildCapsuleTelemetry()
    : columbia.buildReturnEciReentryTelemetry(
        ctx.returnMode,
        ctx.vehicle.propTree,
        ctx.crewPads.pad("TEI"),
        ctx.estimateReturnNextEventEtaSec()
      );
  const cislunar = isEntry
    ? undefined
    : columbia.buildReturnEciCislunarTelemetry(ctx.vehicle.propTree, ctx.timeScale);
  const companionBodies = columbia.buildReturnCompanionBodies(isEntry);

  const klumpp = cislunarComputer.readReturnGuidance(vehicle, reentry, cislunar);
  const dap = cislunarComputer.readDap();
  const { controlMode, input } = cislunarComputer.switches;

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
    ctx.crew.returnActiveCallout &&
    vehicle.missionTimeSec - ctx.crew.returnActiveCallout.missionTimeSec <= 30
      ? ctx.crew.returnActiveCallout
      : null;

  return {
    stage: ctx.stage,
    companionBodies,
    cislunar,
    reentry,
    mission: buildMissionContinuity(ctx, vehicle),
    simTimeSec: vehicle.missionTimeSec,
    paused: ctx.paused,
    timeScale: ctx.timeScale,
    autoTimeScale: ctx.autoTimeScale,
    phase,
    controlMode,
    perturbations: ctx.perturbations,
    vehicle,
    klumpp,
    dap,
    agc: cislunarComputer.readSnapshot(),
    crew: {
      operationMode: ctx.operationMode,
      stick:
        ctx.operationMode === "AUTO"
          ? autoStick
          : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
      lastKeypress: ctx.lastKeypress,
    },
    events: ctx.eventRecorder.getEvents(),
    activeCrewCallout: recentCallout,
    trajectoryHistoryEnuM: ctx.eventRecorder.getTrajectoryHistory(),
    predictedTrajectoryEnuM: columbia.returnCachedArc,
    perf: { ...ctx.perf },
  };
}

/** Pure read-only snapshot projector dispatching across all 5 Apollo 11 mission legs. */
export class SnapshotProjector {
  public static project(ctx: SnapshotProjectionContext): ObservatorySnapshot {
    let snapshot: ObservatorySnapshot;
    if (ctx.activeLeg === "LAUNCH") {
      snapshot = buildLaunchSnapshot(ctx);
    } else if (ctx.activeLeg === "CISLUNAR") {
      snapshot = buildCislunarSnapshot(ctx);
    } else if (ctx.activeLeg === "ASCENT") {
      snapshot = buildAscentSnapshot(ctx);
    } else if (ctx.activeLeg === "RETURN") {
      snapshot = buildReturnSnapshot(ctx);
    } else {
      snapshot = buildDescentSnapshot(ctx);
    }
    return { ...snapshot, received: ctx.received };
  }
}
