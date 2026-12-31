import { createExperimentState } from "volvelle";
import { APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG } from "../../../contracts";

export function createParameters() {
  return createExperimentState<Record<Parameter, number>>({
    position: { kind: "follow", fallback: 0 },
    launch: { kind: "follow", fallback: 0 },
    dock: { kind: "follow", fallback: 5.45 },
    lunar: { kind: "follow", fallback: 9 },
    homeward: { kind: "follow", fallback: 14.3 },
    payload: { kind: "local", initial: APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG / 1000 },
    isp: { kind: "local", initial: 340 },
    delay: { kind: "local", initial: 0 },
    loops: { kind: "local", initial: 1.5 },
    lead: { kind: "local", initial: 0 },
  });
}

export type Parameter = keyof typeof controls;

function range(label: string, min: number, max: number, step: number, unit = "") {
  return { label, min, max, step, unit };
}

export const controls = {
  position: range("Trace the trip · 0 launch to 15 splashdown", 0, 15, 0.01),
  launch: range("Launch · stage one to parking orbit", 0, 3.99, 0.01),
  dock: range("Departure · turn, dock and extract", 4, 6.99, 0.01),
  lunar: range("Lunar flight · orbit, land and rejoin", 7, 10.99, 0.01),
  homeward: range("Return · departure to splashdown", 11, 15, 0.01),
  payload: range("Payload on both rockets", 10, 100, 0.01, "t"),
  isp: range("Single engine · specific impulse", 250, 480, 1, "s"),
  delay: range("Launch delay", -12, 12, 0.1, "h"),
  loops: range("Wait in parking orbit", 0.5, 4, 0.1, "orbits"),
  lead: range("Aim ahead of today’s Moon", -15, 75, 0.1, "°"),
};
