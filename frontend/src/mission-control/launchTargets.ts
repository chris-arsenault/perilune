/**
 * The launch-day targets loaded into the Saturn's guidance computer before liftoff.
 *
 * The pad turns with the Earth, so the parking orbit that lines up with the Moon needs a flight
 * azimuth that depends on the launch time. Mission Control finds the azimuth whose planned
 * parking orbit lets a translunar injection along the velocity vector arrive on the approach that
 * passes over the landing site.
 */

import {
  APOLLO11_PARKING_ORBIT_ALT_M,
  CSM_SPEC,
  DEG_TO_RAD,
  EARTH_RADIUS,
  KSC_LC39A_FRAME,
  LM_STACK_MASS_KG,
  SIVB_TLI_SPEC,
  type LaunchTargets,
} from "../contracts";
import { getKscEnuBasisEci, vecCross, vecNormalize } from "../physics";
import { FLIGHT_PLAN } from "./flightPlan";
import { plannedParkingOrbit } from "./referenceMission";
import { targetTranslunarInjection } from "./targeting";

const INJECTION_MASS_KG =
  CSM_SPEC.dryMassKg +
  CSM_SPEC.spsPropellantLoadedKg +
  LM_STACK_MASS_KG +
  SIVB_TLI_SPEC.dryMassKg +
  SIVB_TLI_SPEC.initialPropellantKg;

/** How far across the approach path the arrival is, for an ascent on this azimuth (m). */
function arrivalAcrossM(flightAzimuthRad: number): number {
  const injection = targetTranslunarInjection(
    plannedParkingOrbit(flightAzimuthRad),
    INJECTION_MASS_KG,
    FLIGHT_PLAN.translunarInjectionSec - 3_000
  );
  if (!injection) throw new Error("No translunar injection from the planned parking orbit");
  return injection.acrossM;
}

function solveLaunchTargets(): LaunchTargets {
  let az0 = 72 * DEG_TO_RAD;
  let az1 = 73 * DEG_TO_RAD;
  let miss0 = arrivalAcrossM(az0);
  let miss1 = arrivalAcrossM(az1);
  for (let i = 0; i < 6 && Math.abs(miss1) > 1_000; i++) {
    const next = az1 - (miss1 * (az1 - az0)) / (miss1 - miss0);
    [az0, miss0] = [az1, miss1];
    az1 = next;
    miss1 = arrivalAcrossM(az1);
  }
  const orbit = plannedParkingOrbit(az1);
  const normal = vecNormalize(vecCross(orbit.posEciM, orbit.velEciMps));
  const pad = getKscEnuBasisEci(0).upEci;
  return {
    flightAzimuthRad: az1,
    inclinationRad: Math.acos(normal[2]),
    ascendingNodeRad: Math.atan2(normal[0], -normal[1]),
    orbitRadiusM: EARTH_RADIUS + APOLLO11_PARKING_ORBIT_ALT_M,
    padLatitudeRad: KSC_LC39A_FRAME.latDeg * DEG_TO_RAD,
    padRightAscensionRad: Math.atan2(pad[1], pad[0]),
  };
}

let cached: LaunchTargets | null = null;

/** The targets for the 13:32 UT launch, solved once on first use. */
export function launchTargets(): LaunchTargets {
  cached ??= solveLaunchTargets();
  return cached;
}
