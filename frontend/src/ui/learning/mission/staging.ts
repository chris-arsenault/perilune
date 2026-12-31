import {
  APOLLO_STACK_PAYLOAD_MASS_KG,
  EARTH_MU,
  EARTH_RADIUS,
  SATURN_V_STAGES,
  STANDARD_G0,
} from "../../../contracts";

const [, second, third] = SATURN_V_STAGES;
const upperStackKg =
  second.dryMassKg +
  second.propellantMassKg +
  third.dryMassKg +
  third.propellantMassKg +
  APOLLO_STACK_PAYLOAD_MASS_KG;
export const stageTwoFlowKgPerSec = second.thrustVacN / (second.ispVacSec * STANDARD_G0);

// A vertical thought experiment, separate from the live trajectory. Both rockets
// start at the same point with full upper tanks. Unburned propellant stays aboard.
export function peakAltitudeM(retainedKg: number, burnedKg: number) {
  let radius = EARTH_RADIUS + 60_000;
  let speed = 1_500;
  const initialMass = upperStackKg + retainedKg;
  const duration = burnedKg / stageTwoFlowKgPerSec;
  // Midpoint integration of thrust / mass and inverse-square gravity during
  // powered flight. Use a partial final step to stop at the requested fuel use.
  for (let t = 0; t < duration; t++) {
    const dt = Math.min(1, duration - t);
    const midMass = initialMass - stageTwoFlowKgPerSec * (t + dt / 2);
    const midRadius = radius + (speed * dt) / 2;
    const acceleration = second.thrustVacN / midMass - EARTH_MU / midRadius ** 2;
    radius += (speed + (acceleration * dt) / 2) * dt;
    speed += acceleration * dt;
  }
  // During the coast, energy is conserved and vertical speed falls to zero.
  return 1 / (1 / radius - speed ** 2 / (2 * EARTH_MU)) - EARTH_RADIUS;
}

export function compareStaging(emptyStageKg: number, burnedKg: number) {
  const attachedM = peakAltitudeM(emptyStageKg, burnedKg);
  const droppedM = peakAltitudeM(0, burnedKg);
  // The lighter rocket can cut off early. Find that cutoff using the same
  // loaded rocket, including the mass of the propellant it saves.
  let low = 0;
  let high = burnedKg;
  if (droppedM > attachedM) {
    while (high - low > 0.1) {
      const mid = (low + high) / 2;
      if (peakAltitudeM(0, mid) < attachedM) low = mid;
      else high = mid;
    }
  }
  return { attachedM, droppedM, matchedBurnKg: high };
}
