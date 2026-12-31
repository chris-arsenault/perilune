import { createExperimentState } from "volvelle";
import { SATURN_V_STAGES } from "../../../contracts";

const stageFuelT = SATURN_V_STAGES[1].propellantMassKg / 1000;

export function createParameters() {
  return createExperimentState<Record<Parameter, number>>({
    position: { kind: "follow", fallback: 0 },
    launch: { kind: "follow", fallback: 0 },
    dock: { kind: "follow", fallback: 5.45 },
    lunar: { kind: "follow", fallback: 9 },
    homeward: { kind: "follow", fallback: 14.3 },
    emptyStage: { kind: "local", initial: SATURN_V_STAGES[0].dryMassKg / 1000 },
    burned: { kind: "local", initial: stageFuelT },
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
  position: range("Trace the trip", 0, 15, 0.01),
  launch: range("Launch · stage one to parking orbit", 0, 3.99, 0.01),
  dock: range("Departure · turn, dock and extract", 4, 6.99, 0.01),
  lunar: range("Lunar flight · orbit, land and rejoin", 7, 10.99, 0.01),
  homeward: range("Return · departure to splashdown", 11, 15, 0.01),
  emptyStage: range("Empty stage mass", 0, 200, 1, "t"),
  burned: range("Stage 2 burn", 0, stageFuelT, 0.1, "t"),
  delay: range("Launch delay", -12, 12, 0.1, "h"),
  loops: range("Wait in orbit", 0.5, 4, 0.1, "orbits"),
  lead: range("Aim ahead of the Moon", -15, 75, 0.1, "°"),
};
