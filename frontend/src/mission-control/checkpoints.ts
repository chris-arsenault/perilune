/**
 * Jump-in checkpoints, cut from the planned mission.
 *
 * Every state is at its real mission time, where `missionTimeSec` is time since liftoff.
 */

import {
  CM_REENTRY_SPEC,
  CSM_SPEC,
  DEG_TO_RAD,
  EARTH_RADIUS,
  LM_ASCENT_SPEC,
  SIVB_TLI_SPEC,
  ZERO_VEC3,
  type AscentPad,
  type AscentScenarioPreset,
  type CislunarScenarioPreset,
  type ColumbiaUplink,
  type ReentryPhase,
  type ReentryScenarioPreset,
  type Quat,
  type Vec3,
} from "../contracts";
import {
  buildCislunarAttitude,
  DEFAULT_PTC_ROLL_RATE_RAD_S,
  eciToRecoveryEnu,
  landingSitePlatform,
  quatFromBasisEnu,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecNormalize,
  vecScale,
  vecSub,
  type CislunarInitialCondition,
} from "../physics";
import { ascentPad, columbiaUplink, planAscent, rendezvousOrbits } from "./ascentTargeting";
import { FLIGHT_PLAN } from "./flightPlan";
import { coastTo, relativeToMoon, type TrajectoryState } from "./propagation";
import { lunarVelocity, massAfterSpsBurn, referenceMission } from "./referenceMission";
import { targetEntryCorridor, type EntryPrediction } from "./targeting";

const TLI_LEAD_SEC = 10;
const LOI_LEAD_SEC = 300;
const TEI_LEAD_SEC = 330;
const MCC5_LEAD_SEC = 330;
const SM_JETTISON_LEAD_SEC = 900;

const spsPropAt = (massKg: number, stackDryKg: number): number => Math.max(0, massKg - stackDryKg);

function cislunar(
  s: TrajectoryState,
  forward: Vec3,
  rest: Omit<
    CislunarInitialCondition,
    | "missionTimeSec"
    | "getSec"
    | "positionEciM"
    | "velocityEciMps"
    | "attitude"
    | "angularVelocityBodyRadPerSec"
  > & { readonly angularVelocityBodyRadPerSec?: Vec3 }
): CislunarInitialCondition {
  return {
    angularVelocityBodyRadPerSec: ZERO_VEC3,
    ...rest,
    missionTimeSec: s.tSec,
    getSec: s.tSec,
    positionEciM: s.posEciM,
    velocityEciMps: s.velEciMps,
    attitude: buildCislunarAttitude(forward),
  };
}

const INJECTED_STACK = {
  stackConfig: "SIVB_STACK",
  s4bPropellantKg: SIVB_TLI_SPEC.initialPropellantKg,
  spsPropellantKg: CSM_SPEC.spsPropellantLoadedKg,
  smRcsPropellantKg: CSM_SPEC.smRcsPropellantInitialKg,
  slaPanelsDeployed: false,
  lmDocked: false,
  ptcRollActive: false,
} as const;

const DOCKED_STACK = {
  stackConfig: "CSM_LM_DOCKED",
  engineIgnited: false,
  s4bPropellantKg: 0,
  slaPanelsDeployed: true,
  lmDocked: true,
} as const;

/** Start of a cislunar checkpoint. */
export function cislunarCheckpoint(preset: CislunarScenarioPreset): CislunarInitialCondition {
  const plan = referenceMission();
  switch (preset) {
    case "TLI_FULL":
    case "TLI_BURN": {
      const burning = preset === "TLI_BURN";
      const s = coastTo(plan.parkingOrbit, plan.tli.tIgnSec - (burning ? 0 : TLI_LEAD_SEC));
      return cislunar(s, s.velEciMps, {
        ...INJECTED_STACK,
        activeEngine: burning ? "J2_TLI" : "NONE",
        engineIgnited: burning,
      });
    }

    case "TDE_DOCKING": {
      // Columbia 22 m ahead of the S-IVB, turned round to face the LM.
      const s = coastTo(plan.tli.cutoff, plan.tli.cutoff.tSec + 1_510);
      const ahead = vecNormalize(s.velEciMps);
      const companion = (
        id: string,
        label: string,
        vehicleModel: "SATURN_V" | "LM_EAGLE_DESCENT",
        behindM: number
      ) => ({
        id,
        label,
        vehicleModel,
        positionEciM: vecAddScaled(s.posEciM, ahead, -behindM),
        velocityEciMps: s.velEciMps,
        attitude: buildCislunarAttitude(ahead),
        omegaBody: ZERO_VEC3,
      });
      return cislunar(s, vecScale(ahead, -1), {
        stackConfig: "CSM_FREE_TDE",
        activeEngine: "NONE",
        engineIgnited: false,
        s4bPropellantKg: 0,
        spsPropellantKg: CSM_SPEC.spsPropellantLoadedKg,
        smRcsPropellantKg: CSM_SPEC.smRcsPropellantInitialKg - 15,
        slaPanelsDeployed: true,
        lmDocked: false,
        ptcRollActive: false,
        companions: [
          companion("s4b-spent", "S-IVB Third Stage", "SATURN_V", 22),
          companion("lm-eagle-stowed", "LM-5 Eagle (SLA Stowed)", "LM_EAGLE_DESCENT", 16),
        ],
      });
    }

    case "TRANSLUNAR_COAST": {
      const s = coastTo(plan.mcc2.cutoff, 36 * 3600);
      return cislunar(s, s.velEciMps, {
        ...DOCKED_STACK,
        activeEngine: "NONE",
        spsPropellantKg: spsPropAt(plan.afterMcc2Kg, plan.stackDryKg),
        smRcsPropellantKg: CSM_SPEC.smRcsPropellantInitialKg - 40,
        ptcRollActive: true,
        angularVelocityBodyRadPerSec: [0, 0, DEFAULT_PTC_ROLL_RATE_RAD_S],
      });
    }

    case "LOI_BURN": {
      const s = coastTo(plan.mcc2.cutoff, plan.loi1.tIgnSec - LOI_LEAD_SEC);
      return cislunar(s, vecScale(lunarVelocity(s), -1), {
        ...DOCKED_STACK,
        activeEngine: "SPS",
        spsPropellantKg: spsPropAt(plan.afterMcc2Kg, plan.stackDryKg),
        smRcsPropellantKg: CSM_SPEC.smRcsPropellantInitialKg - 55,
        ptcRollActive: false,
      });
    }
  }
}

/** Docked in lunar orbit, shortly before undocking and descent orbit insertion. */
export function lunarOrbitCheckpoint(): CislunarInitialCondition {
  const plan = referenceMission();
  const s = coastTo(plan.loi2.cutoff, plan.doi.tIgnSec - FLIGHT_PLAN.undockBeforeDoiSec);
  return cislunar(s, lunarVelocity(s), {
    ...DOCKED_STACK,
    activeEngine: "NONE",
    spsPropellantKg: spsPropAt(plan.inOrbitKg, plan.stackDryKg),
    smRcsPropellantKg: 520,
    ptcRollActive: false,
  });
}

/** Columbia in its lunar orbit at a mission time. */
export function columbiaAt(tSec: number) {
  const s = coastTo(referenceMission().loi2.cutoff, tSec);
  return { tSec, ...relativeToMoon(s) };
}

/** SPS propellant aboard Columbia, alone in lunar orbit (kg). */
export function columbiaSpsPropellantKg(): number {
  const plan = referenceMission();
  return spsPropAt(plan.csmKg, plan.csmDryKg);
}

/** Start of a lunar ascent or rendezvous checkpoint: where both ships are and what Eagle was told. */
export interface AscentCheckpoint {
  readonly preset: AscentScenarioPreset;
  readonly missionTimeSec: number;
  readonly columbia: Pick<AscentFlightState, "positionEciM" | "velocityEciMps">;
  /** Eagle in orbit, or `null` while she stands at Tranquility Base. */
  readonly eagle: AscentFlightState | null;
  readonly apsPropellantKg: number;
  readonly rcsPropellantKg: number;
  readonly pad: AscentPad;
  readonly uplink: ColumbiaUplink;
}

export interface AscentFlightState {
  readonly positionEciM: Vec3;
  readonly velocityEciMps: Vec3;
  readonly attitude: Quat;
}

/** What a whole mission's ascent leaves in the ascent engine's tanks (kg). */
const APS_AFTER_INSERTION_KG = 93;
const ASCENT_FULL_LEAD_SEC = 1_000;
const ASCENT_LIFTOFF_LEAD_SEC = 30;
/** Rendezvous checkpoints start this long before the burn they are named for (s). */
const RENDEZVOUS_BURN_LEAD_SEC = 660;
const DOCKING_CHECKPOINT_AFTER_TPI_SEC = 2_600;

export function ascentCheckpoint(preset: AscentScenarioPreset): AscentCheckpoint {
  const orbit = (tSec: number): TrajectoryState => coastTo(referenceMission().loi2.cutoff, tSec);
  const plan = planAscent(orbit(FLIGHT_PLAN.lunarLiftoffSec - 3_600), FLIGHT_PLAN.lunarLiftoffSec);
  if (!plan) throw new Error("The planned mission has no lunar liftoff window.");
  const { liftoffSec, csiSec, tpiSec } = plan;

  const at = (tSec: number, apsPropellantKg: number, rcsPropellantKg: number) => {
    const columbia = orbit(tSec);
    return {
      preset,
      missionTimeSec: tSec,
      columbia: { positionEciM: columbia.posEciM, velocityEciMps: columbia.velEciMps },
      apsPropellantKg,
      rcsPropellantKg,
      pad: ascentPad(plan),
      uplink: columbiaUplink(columbia),
    };
  };
  const flying = (eagle: TrajectoryState, rcsPropellantKg: number): AscentCheckpoint => ({
    ...at(eagle.tSec, APS_AFTER_INSERTION_KG, rcsPropellantKg),
    eagle: {
      positionEciM: eagle.posEciM,
      velocityEciMps: eagle.velEciMps,
      attitude: facing(vecSub(orbit(eagle.tSec).posEciM, eagle.posEciM)),
    },
  });

  switch (preset) {
    case "ASCENT_FULL":
    case "ASCENT_LIFTOFF": {
      const lead = preset === "ASCENT_FULL" ? ASCENT_FULL_LEAD_SEC : ASCENT_LIFTOFF_LEAD_SEC;
      const aboard = at(liftoffSec - lead, LM_ASCENT_SPEC.apsPropellantLoadedKg, 245);
      return { ...aboard, eagle: null };
    }
    case "CSI_BURN": {
      const { insertion } = rendezvousOrbits(orbit(liftoffSec), liftoffSec);
      return flying(coastTo(insertion, csiSec - RENDEZVOUS_BURN_LEAD_SEC), 180);
    }
    case "TPI_RENDEZVOUS": {
      const { coelliptic } = rendezvousOrbits(orbit(liftoffSec), liftoffSec);
      return flying(coastTo(coelliptic, tpiSec - RENDEZVOUS_BURN_LEAD_SEC), 142);
    }
    case "LUNAR_DOCKING": {
      // Eagle 120 m behind and below Columbia, closing at 0.9 m/s
      const csm = orbit(tpiSec + DOCKING_CHECKPOINT_AFTER_TPI_SEC);
      const { posMciM, velMciMps } = relativeToMoon(csm);
      const up = vecNormalize(posMciM);
      const ahead = vecNormalize(vecCross(vecCross(posMciM, velMciMps), up));
      const offset = vecAdd(vecScale(ahead, 110), vecScale(up, 45));
      return flying(
        {
          tSec: csm.tSec,
          posEciM: vecSub(csm.posEciM, offset),
          velEciMps: vecAddScaled(csm.velEciMps, vecNormalize(offset), 0.9),
        },
        118
      );
    }
  }
}

/** Attitude with the forward windows on `target`, the way P20 holds it. */
function facing(target: Vec3): Quat {
  const platform = landingSitePlatform(FLIGHT_PLAN.landingSec);
  const forward = vecNormalize(target);
  const up = vecNormalize(vecCross(forward, [platform[3], platform[4], platform[5]]));
  return quatFromBasisEnu(forward, vecCross(up, forward), up);
}

/** Start of a return checkpoint. */
export interface ReturnCheckpoint {
  readonly frameId: "EARTH_INERTIAL" | "EARTH_RECOVERY_ENU";
  readonly phase: ReentryPhase;
  readonly missionTimeSec: number;
  readonly positionM: Vec3;
  readonly velocityMps: Vec3;
  readonly attitude: Quat;
  readonly spsPropellantKg: number;
  readonly smRcsPropellantKg: number;
  readonly cmRcsPropellantKg: number;
  readonly lmJettisoned: boolean;
  readonly smJettisoned: boolean;
}

let cachedReturn: { cutoff: TrajectoryState; entry: EntryPrediction; massKg: number } | null = null;

/** The planned return after its midcourse correction. */
function correctedReturn() {
  if (!cachedReturn) {
    const plan = referenceMission();
    const massKg = massAfterSpsBurn(plan.csmKg, plan.tei.deltaVMps);
    const mcc5 = targetEntryCorridor(plan.tei.cutoff, FLIGHT_PLAN.mcc5Sec, massKg);
    if (!mcc5) throw new Error("Reference mission has no return midcourse solution");
    cachedReturn = {
      cutoff: mcc5.cutoff,
      entry: mcc5.entry,
      massKg: massAfterSpsBurn(massKg, mcc5.deltaVMps),
    };
  }
  return cachedReturn;
}

/** Heat shield first at the trim angle, lift up, on the axes of the supplied vectors. */
function entryAttitude(velocity: Vec3, up: Vec3): Quat {
  const alpha = CM_REENTRY_SPEC.trimAngleOfAttackDeg * DEG_TO_RAD;
  const v = vecNormalize(velocity);
  const lift = vecNormalize(vecCross(vecCross(v, up), v));
  const zBody = vecAdd(vecScale(v, -Math.cos(alpha)), vecScale(lift, Math.sin(alpha)));
  const xBody = vecAdd(vecScale(v, Math.sin(alpha)), vecScale(lift, Math.cos(alpha)));
  return quatFromBasisEnu(xBody, vecNormalize(vecCross(zBody, xBody)), zBody);
}

export function returnCheckpoint(preset: ReentryScenarioPreset): ReturnCheckpoint {
  const plan = referenceMission();
  const cmRcsPropellantKg = CM_REENTRY_SPEC.cmRcsPropellantKg;

  if (preset === "TEI_FULL") {
    const s = coastTo(plan.loi2.cutoff, plan.tei.tIgnSec - TEI_LEAD_SEC);
    return {
      frameId: "EARTH_INERTIAL",
      phase: "LM_JETTISON",
      missionTimeSec: s.tSec,
      positionM: s.posEciM,
      velocityMps: s.velEciMps,
      attitude: buildCislunarAttitude(lunarVelocity(s), s.posEciM),
      spsPropellantKg: columbiaSpsPropellantKg(),
      smRcsPropellantKg: 480,
      cmRcsPropellantKg,
      lmJettisoned: false,
      smJettisoned: false,
    };
  }

  if (preset === "TRANSEARTH_COAST" || preset === "SM_JETTISON") {
    const separating = preset === "SM_JETTISON";
    const back = correctedReturn();
    const s = separating
      ? coastTo(back.cutoff, back.entry.entry.tSec - SM_JETTISON_LEAD_SEC)
      : coastTo(plan.tei.cutoff, FLIGHT_PLAN.mcc5Sec - MCC5_LEAD_SEC);
    const massKg = separating ? back.massKg : massAfterSpsBurn(plan.csmKg, plan.tei.deltaVMps);
    return {
      frameId: "EARTH_INERTIAL",
      phase: preset,
      missionTimeSec: s.tSec,
      positionM: s.posEciM,
      velocityMps: s.velEciMps,
      attitude: buildCislunarAttitude(vecScale(s.velEciMps, separating ? -1 : 1), s.posEciM),
      spsPropellantKg: spsPropAt(massKg, plan.csmDryKg),
      smRcsPropellantKg: separating ? 458 : 468,
      cmRcsPropellantKg,
      lmJettisoned: true,
      smJettisoned: false,
    };
  }

  const inCapsule = {
    frameId: "EARTH_RECOVERY_ENU",
    spsPropellantKg: 0,
    smRcsPropellantKg: 0,
    lmJettisoned: true,
    smJettisoned: true,
  } as const;

  const { entry } = correctedReturn().entry;
  if (preset === "ENTRY_INTERFACE") {
    const enu = eciToRecoveryEnu(entry.posEciM, entry.velEciMps, [1, 0, 0, 0], entry.tSec);
    const p = enu.positionEnuM;
    const up = vecNormalize([p[0], p[1], p[2] + EARTH_RADIUS]);
    return {
      ...inCapsule,
      phase: "ENTRY_INTERFACE",
      missionTimeSec: entry.tSec,
      positionM: p,
      velocityMps: enu.velocityEnuMps,
      attitude: entryAttitude(enu.velocityEnuMps, up),
      cmRcsPropellantKg,
    };
  }

  // Falling below the speed of sound, just above drogue deployment.
  return {
    ...inCapsule,
    phase: "ENTRY_PLASMA",
    missionTimeSec: entry.tSec + 460,
    positionM: [-1_800, 120, 8_500],
    velocityMps: [12, -1, -94],
    attitude: [1, 0, 0, 0],
    cmRcsPropellantKg: 88,
  };
}
