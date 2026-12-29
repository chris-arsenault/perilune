/**
 * The mission as planned before launch, flown through the real Earth–Moon geometry.
 *
 * Jump-in checkpoints are cut from this one trajectory, so a checkpoint at any point has the
 * Moon, the landing site and the recovery ship where they are at that time.
 */

import {
  APOLLO11_PARKING_ORBIT_ALT_M,
  CSM_SPEC,
  EARTH_MU,
  EARTH_OMEGA,
  EARTH_RADIUS,
  LM_STACK_MASS_KG,
  SIVB_TLI_SPEC,
  STANDARD_G0,
  type Vec3,
} from "../contracts";
import {
  DPS_ISP_MAX_SEC,
  DPS_MAX_THRUST_N,
  getKscEnuBasisEci,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecNormalize,
  vecScale,
} from "../physics";
import { FLIGHT_PLAN } from "./flightPlan";
import { coastTo, relativeToMoon, type BurnEngine, type TrajectoryState } from "./propagation";
import {
  targetCircularization,
  targetDescentOrbit,
  targetLunarArrival,
  targetLunarOrbitInsertion,
  targetTranslunarInjection,
  targetTransearthInjection,
} from "./targeting";

/** Flight azimuth of the 13:32 UT launch (rad east of north). */
const LAUNCH_AZIMUTH_RAD = (72.058 * Math.PI) / 180;
/** Orbit insertion: time after liftoff and angle travelled from the pad. */
const INSERTION_TIME_SEC = 709;
const INSERTION_ARC_RAD = (25.7 * Math.PI) / 180;

/** Descent engine at the throttle setting used for descent orbit insertion. */
export const DOI_ENGINE: BurnEngine = {
  thrustN: 0.4 * DPS_MAX_THRUST_N,
  ispSec: DPS_ISP_MAX_SEC,
};

/** Mass left after `deltaVMps` with the service propulsion system. */
export function massAfterSpsBurn(massKg: number, deltaVMps: number): number {
  return massKg * Math.exp(-deltaVMps / (CSM_SPEC.spsIspVacSec * STANDARD_G0));
}

/** Parking orbit reached by an ascent from Pad 39A on this flight azimuth. */
export function plannedParkingOrbit(flightAzimuthRad = LAUNCH_AZIMUTH_RAD): TrajectoryState {
  const pad = getKscEnuBasisEci(0);
  const heading = vecAdd(
    vecScale(pad.eastEci, Math.sin(flightAzimuthRad)),
    vecScale(pad.northEci, Math.cos(flightAzimuthRad))
  );
  const radius = EARTH_RADIUS + APOLLO11_PARKING_ORBIT_ALT_M;
  const speed = Math.sqrt(EARTH_MU / radius);
  // The Earth's rotation adds to the velocity gained along the flight azimuth.
  const spin = vecCross([0, 0, EARTH_OMEGA], pad.originEciM);
  const normal = vecNormalize(vecCross(pad.upEci, vecAddScaled(spin, heading, 7_400)));
  const along = vecCross(normal, pad.upEci);
  const c = Math.cos(INSERTION_ARC_RAD);
  const s = Math.sin(INSERTION_ARC_RAD);
  const at = (a: number, b: number): Vec3 => vecAdd(vecScale(pad.upEci, a), vecScale(along, b));
  return {
    tSec: INSERTION_TIME_SEC,
    posEciM: vecScale(at(c, s), radius),
    velEciMps: vecScale(at(-s, c), speed),
  };
}

function required<T>(plan: T | null, name: string): T {
  if (!plan) throw new Error(`Reference mission has no solution for ${name}`);
  return plan;
}

function planReferenceMission() {
  const stackKg = CSM_SPEC.dryMassKg + CSM_SPEC.spsPropellantLoadedKg + LM_STACK_MASS_KG;
  const stackDryKg = CSM_SPEC.dryMassKg + LM_STACK_MASS_KG;
  const csmDryKg = CSM_SPEC.dryMassKg;
  const parkingOrbit = plannedParkingOrbit();
  const tli = required(
    targetTranslunarInjection(
      parkingOrbit,
      stackKg + SIVB_TLI_SPEC.dryMassKg + SIVB_TLI_SPEC.initialPropellantKg,
      FLIGHT_PLAN.translunarInjectionSec - 3_000
    ),
    "translunar injection"
  );
  const mcc2 = required(
    targetLunarArrival(tli.cutoff, FLIGHT_PLAN.mcc2Sec, stackKg),
    "midcourse correction 2"
  );
  const afterMcc2Kg = massAfterSpsBurn(stackKg, mcc2.deltaVMps);
  const loi1 = required(targetLunarOrbitInsertion(mcc2.cutoff, afterMcc2Kg), "LOI-1");
  const afterLoi1Kg = massAfterSpsBurn(afterMcc2Kg, loi1.deltaVMps);
  const loi2 = required(targetCircularization(loi1.cutoff, afterLoi1Kg), "LOI-2");
  const inOrbitKg = massAfterSpsBurn(afterLoi1Kg, loi2.deltaVMps);
  const doi = required(targetDescentOrbit(loi2.cutoff, DOI_ENGINE, LM_STACK_MASS_KG), "DOI");
  const csmKg = inOrbitKg - LM_STACK_MASS_KG;
  const beforeTei = coastTo(loi2.cutoff, FLIGHT_PLAN.transEarthInjectionSec - 2 * 3600);
  const tei = required(targetTransearthInjection(beforeTei, csmKg), "TEI");
  return {
    stackDryKg,
    csmDryKg,
    parkingOrbit,
    tli,
    mcc2,
    afterMcc2Kg,
    loi1,
    loi2,
    inOrbitKg,
    doi,
    csmKg,
    tei,
  };
}

export type ReferenceMission = ReturnType<typeof planReferenceMission>;

let cached: ReferenceMission | null = null;

/** The planned mission, solved once on first use. */
export function referenceMission(): ReferenceMission {
  cached ??= planReferenceMission();
  return cached;
}

/** Velocity relative to the Moon. */
export function lunarVelocity(s: TrajectoryState): Vec3 {
  return relativeToMoon(s).velMciMps;
}
