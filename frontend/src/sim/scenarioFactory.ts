/**
 * Jump-in preset & continuous-mission scenario initializers for `UnifiedMissionSimulation`.
 *
 * Classifies all 27 Apollo 11 presets (`FULL_MISSION` + 5 legs) and sets up the initial
 * physical assembly, propellants, computers, crew procedures, and ground state for each leg.
 */

import {
  CISLUNAR_LOI_STAGE,
  LAUNCH_TLI_STAGE,
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  POWERED_DESCENT_STAGE,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  ZERO_VEC3,
  type AscentScenarioPreset,
  type CislunarScenarioPreset,
  type LaunchScenarioPreset,
  type MissionEvent,
  type MissionLegId,
  type OperationMode,
  type PerturbationConfig,
  type PoweredDescentPreset,
  type ReentryScenarioPreset,
  type SimScenarioPreset,
  type Vec3,
} from "../contracts";
import type { ApolloCrew } from "../crew";
import { CISLUNAR_SUBPHASE } from "../fsw";
import {
  ascentCheckpoint,
  cislunarCheckpoint,
  columbiaSpsPropellantKg,
  FLIGHT_PLAN,
  flightPlanPad,
  lunarOrbitCheckpoint,
  planEntry,
  returnCheckpoint,
  stateUplink,
} from "../mission-control";
import {
  buildCislunarAttitude,
  CISLUNAR_CMC_REFSMMAT,
  createInitialFullPropellantTree,
  LM5_APS_PROP_INITIAL_KG,
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_RCS_PROP_INITIAL_KG,
  LUNAR_EQUATOR_FRAME,
  quatRotateVec,
  torquePlatform,
  torqueToYAxis,
  vecAddScaled,
  vecCross,
  vecNormalize,
  vecScale,
} from "../physics";
import { loadAscentCheckpoint, type AscentLeg, type AscentLegStart } from "./ascentLeg";
import { predictEntryInterfaceEci } from "./entryPrediction";
import type { FlightRecorder } from "./flightRecorder";
import type { GroundLink } from "./groundLink";
import type { MissionLog } from "./missionLog";
import { predictReturnEciArc, predictReturnEntryArc, type ReturnSubMode } from "./vehicle/columbia";
import type { SpaceVehicle } from "./vehicle/spaceVehicle";

// ---------------------------------------------------------------------------
// Preset Classification & Shared Mission Sub-Mode Types
// ---------------------------------------------------------------------------

export const LAUNCH_PRESETS: ReadonlySet<string> = new Set<LaunchScenarioPreset>([
  "LAUNCH_FULL",
  "MAX_Q",
  "STAGING_S1C",
  "SII_BURN",
  "ORBIT_INSERT",
]);

export const CISLUNAR_PRESETS: ReadonlySet<string> = new Set<CislunarScenarioPreset>([
  "TLI_FULL",
  "TLI_BURN",
  "TDE_DOCKING",
  "TRANSLUNAR_COAST",
  "LOI_BURN",
]);

export const DESCENT_PRESETS: ReadonlySet<string> = new Set<PoweredDescentPreset>([
  "PDI_FULL",
  "ALARM_1202",
  "HIGH_GATE_P64",
  "LOW_GATE_P66",
  "FINAL_HOVER",
]);

export const ASCENT_PRESETS: ReadonlySet<string> = new Set<AscentScenarioPreset>([
  "ASCENT_FULL",
  "ASCENT_LIFTOFF",
  "CSI_BURN",
  "TPI_RENDEZVOUS",
  "LUNAR_DOCKING",
]);

export const REENTRY_PRESETS: ReadonlySet<string> = new Set<ReentryScenarioPreset>([
  "TEI_FULL",
  "TRANSEARTH_COAST",
  "SM_JETTISON",
  "ENTRY_INTERFACE",
  "CHUTES_SPLASHDOWN",
]);

/** Whether a preset starts from the KSC launch pad or Saturn V ascent (uses launch REFSMMAT). */
export function fromLaunchPreset(preset: SimScenarioPreset): boolean {
  return preset === "FULL_MISSION" || LAUNCH_PRESETS.has(preset);
}

export type CoastBurnId = "MCC2" | "LOI1" | "LOI2" | "TEI" | "MCC5";

export type CislunarSubMode =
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

/** Simulation leg/mode fields updated by preset initializers on the host controller. */
export interface ScenarioLegState {
  activeLeg: MissionLegId;
  isDynamicContinuousCislunar: boolean;
  cislunarMode: CislunarSubMode;
  coastBurns: CoastBurnId[];
  injectionFlown: boolean;
  returnMode: ReturnSubMode;
  returnMccCompleted: boolean;
}

/** Narrow host contract required by `ScenarioFactory` to initialize any scenario preset. */
export interface ScenarioHost {
  readonly currentPreset: SimScenarioPreset;
  readonly operationMode: OperationMode;
  readonly timeScale: number;
  readonly perturbations: PerturbationConfig;
  readonly vehicle: SpaceVehicle;
  readonly ground: GroundLink;
  readonly crew: ApolloCrew;
  readonly eventRecorder: FlightRecorder;
  readonly descentLog: MissionLog;
  setSimulationState(patch: Partial<ScenarioLegState>): void;
  resetReturnStateFields(): void;
  deductMctResidual(mcts: number): void;
  beginAscentLeg(start: AscentLegStart): AscentLeg;
  beginLmUndocking(): void;
  workNextCoastBurn(): void;
  startDocking(): void;
  estimateReturnNextEventEtaSec(): number | null;
  recordEvent(
    kind: MissionEvent["kind"],
    severity: MissionEvent["severity"],
    title: string,
    detail: string
  ): void;
}

// ---------------------------------------------------------------------------
// Preset Initializers
// ---------------------------------------------------------------------------

export function initLaunchPreset(host: ScenarioHost, launchPreset: LaunchScenarioPreset): void {
  host.setSimulationState({ activeLeg: "LAUNCH", isDynamicContinuousCislunar: true });
  host.vehicle.setPropTree({ ...createInitialFullPropellantTree() });

  const { stepResult: stepRes, progId } = host.vehicle.saturnV.resetForPreset({
    launchPreset,
    isFullMission: host.currentPreset === "FULL_MISSION",
    launchCmc: host.vehicle.columbia.launchCmc,
    controlMode: LAUNCH_TLI_STAGE.defaultControlMode[host.operationMode],
    propTree: host.vehicle.propTree,
  });
  host.crew.resetForLaunch(stepRes.state.missionTimeSec);
  host.eventRecorder.reset(stepRes.state.positionEnuM);

  host.recordEvent(
    "PHASE",
    "info",
    `Mission Loaded: ${host.currentPreset}`,
    `CMC ${host.vehicle.columbia.launchCmc.rom.name} initialized in P${progId} (${stepRes.launch.stageName}) at T${stepRes.state.missionTimeSec < 0 ? "" : "+"}${stepRes.state.missionTimeSec.toFixed(1)} s.`
  );
}

export function initCislunarPreset(
  host: ScenarioHost,
  cislunarPreset: CislunarScenarioPreset
): void {
  const columbia = host.vehicle.columbia;
  host.setSimulationState({ activeLeg: "CISLUNAR", isDynamicContinuousCislunar: true });
  columbia.resetSwitches(CISLUNAR_LOI_STAGE.defaultControlMode[host.operationMode]);

  const tli = flightPlanPad("TLI");
  host.ground.haveAboard(tli, cislunarCheckpoint(cislunarPreset).missionTimeSec, "KEY_INJECTION");
  host.crew.flight.markInjectionKeyed();
  const stepRes = columbia.cislunarPhysics.resetFromExactEciState(
    cislunarCheckpoint(cislunarPreset)
  );
  columbia.cislunarStep = stepRes;
  columbia.cachedPredictedArc = columbia.cislunarPhysics.predictTrajectory(80).pointsEciM;

  host.vehicle.setPropTree({
    ...createInitialFullPropellantTree(),
    s1cPropKg: 0,
    s2PropKg: 0,
    s4bPropKg: stepRes.cislunar.s4bPropellantKg,
    spsPropKg: stepRes.cislunar.spsPropellantKg,
    smRcsPropKg: stepRes.cislunar.smRcsPropellantKg,
    lmGearDeployFrac: 0,
    lmUndocked: false,
  });

  host.vehicle.saturnV.loadOrbitCheckpoint(stepRes.state.attitude, {
    missionTimeSec: stepRes.state.missionTimeSec,
    stage: 4,
    positionEciM: stepRes.state.positionEnuM,
    velocityEciMps: stepRes.state.velocityEnuMps,
    injection: { tIgnSec: tli.tIgnSec, deltaVMps: tli.deltaVMps },
    detached: stepRes.cislunar.stackConfig !== "SIVB_STACK",
  });
  const injectionFlown = stepRes.cislunar.stackConfig !== "SIVB_STACK";
  if (injectionFlown || stepRes.cislunar.engineIgnited) host.ground.received.actedOn("TLI");
  host.crew.resetForCislunar(stepRes.state.missionTimeSec);
  const { progId, phase } = columbia.cmc.loadCheckpoint(
    cislunarPreset,
    stepRes.state,
    stepRes.cislunar,
    { tliPad: tli }
  );

  host.setSimulationState({
    injectionFlown,
    cislunarMode: "AGC_TLI_TDE_COAST",
    coastBurns: stepRes.state.missionTimeSec < FLIGHT_PLAN.mcc2Sec ? ["MCC2", "LOI1"] : ["LOI1"],
  });
  // Behind the Moon by now, with the PAD read up before contact was lost.
  if (cislunarPreset === "LOI_BURN") {
    host.ground.haveAboard(flightPlanPad("LOI1"), stepRes.state.missionTimeSec);
  }

  host.eventRecorder.reset(stepRes.state.positionEnuM);
  columbia.resetCislunarObservers({
    phase,
    ignited: stepRes.cislunar.engineIgnited,
    engine: stepRes.cislunar.engineIgnited ? stepRes.cislunar.activeEngine : "NONE",
    stackConfig: stepRes.cislunar.stackConfig,
    dominantBody: stepRes.cislunar.dominantBody,
    losBehindMoon: stepRes.cislunar.losBehindMoon,
    ptcRolling: columbia.cmc.isRollingForPtc(),
  });

  host.recordEvent(
    "PHASE",
    "info",
    `Preset Loaded: ${cislunarPreset}`,
    `CMC ${columbia.cmc.rom.name} initialized in P${String(progId).padStart(2, "0")} (${stepRes.cislunar.stackConfig}) at T+${stepRes.state.missionTimeSec.toFixed(1)} s.`
  );
  if (cislunarPreset === "LOI_BURN") host.workNextCoastBurn();
  host.startDocking();
}

export function initLunarOrbitDoiPreset(host: ScenarioHost): void {
  const columbia = host.vehicle.columbia;
  host.setSimulationState({ activeLeg: "CISLUNAR", isDynamicContinuousCislunar: true });
  columbia.resetSwitches(CISLUNAR_LOI_STAGE.defaultControlMode[host.operationMode]);

  const init = lunarOrbitCheckpoint();
  columbia.cislunarStep = columbia.cislunarPhysics.resetFromExactEciState(init);

  host.vehicle.setPropTree({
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

  host.vehicle.saturnV.loadOrbitCheckpoint(init.attitude, {
    missionTimeSec: init.missionTimeSec,
    stage: 4,
    positionEciM: init.positionEciM,
    velocityEciMps: init.velocityEciMps,
    detached: true,
  });
  columbia.cmc.loadCheckpoint(
    "LOI_BURN",
    columbia.cislunarStep.state,
    columbia.cislunarStep.cislunar,
    {
      inLunarOrbit: true,
    }
  );
  host.crew.resetForCislunar(columbia.cislunarStep.state.missionTimeSec);
  host.eventRecorder.reset(columbia.cislunarStep.state.positionEnuM);

  columbia.resetCislunarObservers({
    phase: "LUNAR_ORBIT",
    ignited: false,
    engine: "NONE",
    stackConfig: "CSM_LM_DOCKED",
    dominantBody: "MOON",
    losBehindMoon: columbia.cislunarStep.cislunar.losBehindMoon,
    ptcRolling: false,
  });

  host.recordEvent(
    "PHASE",
    "info",
    "Preset Loaded: LUNAR_ORBIT_DOI",
    "Apollo 11 in 110 km circular retrograde lunar orbit over Statio Tranquillitatis corridor; initiating LM-5 Eagle undocking."
  );

  host.ground.haveAboard(flightPlanPad("DOI"), columbia.cislunarStep.state.missionTimeSec);
  // Begin LM-5 Eagle undocking immediately so gear unfolds 0 -> 1 before DOI ignition
  host.beginLmUndocking();
}

export function initDescentPreset(host: ScenarioHost, descentPreset: PoweredDescentPreset): void {
  host.setSimulationState({ activeLeg: "DESCENT" });
  const { vehicle, elapsedSec, progId, phase } = host.vehicle.eagle.loadDescentPreset(
    descentPreset,
    POWERED_DESCENT_STAGE.defaultControlMode[host.operationMode]
  );

  host.vehicle.setPropTree({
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

  host.crew.resetForDescent(elapsedSec);
  host.descentLog.reset(vehicle, phase);
  host.eventRecorder.reset(vehicle.positionEnuM);
  host.recordEvent(
    "PHASE",
    "info",
    `Preset Loaded: ${descentPreset}`,
    `AGC ${host.vehicle.eagle.lgc.rom.name} initialized in P${progId} at alt ${Math.round(vehicle.altitudeM)} m.`
  );
}

export function initAscentPreset(host: ScenarioHost, preset: AscentScenarioPreset): void {
  const lgc = host.vehicle.eagle.lgc;
  host.setSimulationState({ activeLeg: "ASCENT" });
  lgc.resetSwitches(LUNAR_ASCENT_RENDEZVOUS_STAGE.defaultControlMode[host.operationMode]);
  const checkpoint = ascentCheckpoint(preset);
  host.vehicle.setPropTree({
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
      host.ground.haveAboard(checkpoint.pad, checkpoint.missionTimeSec, "KEY_ASCENT");
    } else {
      host.ground.crewPads.copy(checkpoint.pad);
    }
    host.ground.missionControl.trackAscentReady();
  }
  const start = loadAscentCheckpoint(lgc, checkpoint);
  const leg = host.beginAscentLeg(start);
  host.eventRecorder.reset(leg.displayPositionM);
  const { progId } = lgc.readProgramState();
  host.recordEvent(
    "PHASE",
    "info",
    `Preset Loaded: ${preset}`,
    `The LGC is in P${String(progId).padStart(2, "0")} with what it would know by now written into its memory. ${Math.round(leg.apsPropellantKg)} kg of ascent propellant and ${Math.round(leg.rcsPropellantKg)} kg of RCS propellant aboard.`
  );
}

export function initReentryPreset(host: ScenarioHost, preset: ReentryScenarioPreset): void {
  host.setSimulationState({ activeLeg: "RETURN" });
  host.resetReturnStateFields();
  const columbia = host.vehicle.columbia;
  columbia.resetSwitches(TEI_REENTRY_SPLASHDOWN_STAGE.defaultControlMode[host.operationMode]);

  const init = returnCheckpoint(preset);
  if (preset === "TEI_FULL") host.ground.haveAboard(flightPlanPad("TEI"), init.missionTimeSec);
  columbia.returnTimeSec = init.missionTimeSec;
  columbia.returnGetSec = init.missionTimeSec;
  columbia.lmJettisoned = init.lmJettisoned;
  columbia.smJettisoned = init.smJettisoned;
  columbia.cmRcsPropKg = init.cmRcsPropellantKg;

  host.vehicle.setPropTree({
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
    host.setSimulationState({ returnMode: "ATMOSPHERIC_ENTRY", returnMccCompleted: true });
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
      host.perturbations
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
    columbia.cmc.loadReturnCheckpoint({
      vehicle: columbia.buildReturnEciVehicleState(host.vehicle.propTree),
      cislunar: columbia.buildReturnEciCislunarTelemetry(host.vehicle.propTree, host.timeScale),
      platform,
      progId,
    });
    host.deductMctResidual(columbia.cmc.uplinkState(stateUplink(state, platform)));
    host.crew.flight.markEntryDone();
    columbia.returnEntryProgId = progId;
    columbia.returnCachedArc = predictReturnEntryArc(init.positionM, false);

    const isChutes = preset === "CHUTES_SPLASHDOWN";
    host.crew.resetForReturn(init.missionTimeSec);
    host.eventRecorder.reset(init.positionM);
    if (!isChutes) {
      host.crew.triggerReturnCallout("ENTRY_INTERFACE", init.missionTimeSec, init.missionTimeSec);
    }
    host.recordEvent(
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
    host.setSimulationState({ returnMode: "LM_JETTISON", coastBurns: ["TEI"] });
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
      host.perturbations,
      true
    );
  } else if (preset === "TRANSEARTH_COAST") {
    host.setSimulationState({ returnMode: "TRANSEARTH_COAST", coastBurns: ["MCC5"] });
    columbia.returnPredEi = predictEntryInterfaceEci(
      init.positionM,
      init.velocityMps,
      init.missionTimeSec,
      84 * 3600,
      host.perturbations
    );
    columbia.returnCachedArc = predictReturnEciArc(
      init.positionM,
      init.velocityMps,
      init.missionTimeSec,
      host.perturbations,
      false
    );
  } else {
    // SM_JETTISON
    host.setSimulationState({ returnMode: "SM_JETTISON", returnMccCompleted: true });
    columbia.returnPredEi = predictEntryInterfaceEci(
      init.positionM,
      init.velocityMps,
      init.missionTimeSec,
      12 * 3600,
      host.perturbations
    );
    columbia.returnCachedArc = predictReturnEciArc(
      init.positionM,
      init.velocityMps,
      init.missionTimeSec,
      host.perturbations,
      false
    );
  }

  columbia.flyReturnCsmFrom(columbia.returnCsm, host.vehicle.propTree);
  const veh = columbia.buildReturnEciVehicleState(host.vehicle.propTree);
  const cis = columbia.buildReturnEciCislunarTelemetry(host.vehicle.propTree, host.timeScale);
  const earthDistanceKm = Math.round(cis.earthDistanceM / 1_000);

  if (preset === "SM_JETTISON") {
    const plan = planEntry(columbia.trackReturnCsm(), CISLUNAR_CMC_REFSMMAT);
    if (!plan) throw new Error("The SM_JETTISON checkpoint does not reach the atmosphere");
    columbia.returnCsm = { ...columbia.returnCsm!, attitude: plan.separationAttitude };
    columbia.flyReturnCsmFrom(columbia.returnCsm, host.vehicle.propTree);
    host.ground.haveAboard(plan.pad, init.missionTimeSec, "TURN_PLATFORM", "KEY_ENTRY");
    columbia.cmc.loadReturnCheckpoint({
      vehicle: columbia.buildReturnEciVehicleState(host.vehicle.propTree),
      cislunar: cis,
      platform: plan.platform,
      progId: 61,
      keyedGimbalDeg: plan.pad.gimbalDeg,
    });
    host.deductMctResidual(columbia.cmc.uplinkState(plan.uplink));
    host.crew.flight.resetEntryPrep("P62");
  } else {
    columbia.cmc.resetWithReturnUplink(
      veh,
      cis,
      preset === "TRANSEARTH_COAST" ? CISLUNAR_SUBPHASE.COAST : CISLUNAR_SUBPHASE.LUNAR_ORBIT
    );
  }
  const countdownSec = host.estimateReturnNextEventEtaSec() ?? 0;

  host.crew.resetForReturn(init.missionTimeSec);

  host.eventRecorder.reset(init.positionM);
  host.recordEvent(
    "PHASE",
    "info",
    `Preset Loaded: ${preset}`,
    preset === "TEI_FULL"
      ? `CSM-107 Columbia in 110 km retrograde lunar orbit (${Math.round(host.vehicle.propTree.spsPropKg)} kg SPS prop); LM jettison & far-side TEI ignition in ${Math.round(countdownSec)} s.`
      : preset === "TRANSEARTH_COAST"
        ? `CSM-107 Columbia 15 hours into Transearth Coast (${earthDistanceKm} km from Earth); MCC-5 return trim pending.`
        : "CSM-107 Columbia approaching Earth Entry Interface (EI - 15 min) — preparing P62 Service Module jettison."
  );
}

/** Dispatches any Apollo 11 scenario preset to its corresponding leg initializer. */
export class ScenarioFactory {
  public static loadPreset(preset: SimScenarioPreset, host: ScenarioHost): void {
    if (fromLaunchPreset(preset)) {
      initLaunchPreset(
        host,
        preset === "FULL_MISSION" ? "LAUNCH_FULL" : (preset as LaunchScenarioPreset)
      );
    } else if (preset === "LUNAR_ORBIT_DOI") {
      initLunarOrbitDoiPreset(host);
    } else if (CISLUNAR_PRESETS.has(preset)) {
      initCislunarPreset(host, preset as CislunarScenarioPreset);
    } else if (DESCENT_PRESETS.has(preset)) {
      initDescentPreset(host, preset as PoweredDescentPreset);
    } else if (ASCENT_PRESETS.has(preset)) {
      initAscentPreset(host, preset as AscentScenarioPreset);
    } else if (REENTRY_PRESETS.has(preset)) {
      initReentryPreset(host, preset as ReentryScenarioPreset);
    } else {
      initLaunchPreset(host, "LAUNCH_FULL");
    }
  }
}
