/**
 * Mission Control: watches the flight, works out each burn, and sends it up.
 *
 * It may know the spacecraft's exact state for now. What it may not do is act: nothing here
 * returns a result to the caller, so the only way out is the transmitter it was built with.
 */

import {
  RAD_TO_DEG,
  type BurnId,
  type GroundMessage,
  type ManeuverPad,
  type Vec3,
} from "../contracts";
import {
  buildCislunarAttitude,
  computeCislunarCmcGimbalAngles,
  LUNAR_EQUATOR_FRAME,
  vecNorm,
} from "../physics";
import { FLIGHT_PLAN } from "./flightPlan";
import { coastTo, lunarAltitudeM, type TrajectoryState } from "./propagation";
import { DOI_ENGINE, referenceMission } from "./referenceMission";
import {
  targetCircularization,
  targetDescentOrbit,
  targetEntryCorridor,
  targetLunarArrival,
  targetTransearthInjection,
  targetTranslunarInjection,
  type TargetedManeuver,
} from "./targeting";

/** Where the flight stands, as Mission Control follows it on telemetry. */
export type TrackedPhase =
  | "PARKING_ORBIT"
  | "TRANSLUNAR_COAST"
  | "LUNAR_CAPTURE_ORBIT"
  | "LUNAR_PARKING_ORBIT"
  | "RENDEZVOUS_COMPLETE"
  | "TRANSEARTH_COAST";

/** How long before a scheduled midcourse correction its PAD is worked out (s). */
const MIDCOURSE_PAD_LEAD_SEC = 1_800;
/** Earliest translunar injection, ahead of the flight-plan time (s). */
const TLI_SEARCH_LEAD_SEC = 3_000;

/** Gimbal angles that point the engine along `directionEci`: roll, pitch, yaw. */
function gimbalAnglesDeg(directionEci: Vec3): ManeuverPad["gimbalDeg"] {
  const attitude = buildCislunarAttitude(directionEci, LUNAR_EQUATOR_FRAME.basisZ);
  const [yaw, pitch, roll] = computeCislunarCmcGimbalAngles(attitude).gimbalAnglesRad;
  const degrees = (rad: number) => (((rad * RAD_TO_DEG) % 360) + 360) % 360;
  return [degrees(roll), degrees(pitch), degrees(yaw)];
}

type Solution = TargetedManeuver & { readonly perilune?: TrajectoryState };

function writePad(burn: BurnId, plan: Solution): ManeuverPad {
  const { tIgnSec, deltaVMps, directionEci, burnSec, onTarget, perilune } = plan;
  return {
    kind: "MANEUVER_PAD",
    burn,
    tIgnSec,
    deltaVMps,
    directionEci,
    burnSec,
    gimbalDeg: gimbalAnglesDeg(directionEci),
    onTarget,
    ...(burn === "DOI" &&
      perilune && { perilune: { tSec: perilune.tSec, altitudeM: lunarAltitudeM(perilune) } }),
  };
}

/** A burn as printed in the flight plan the crew carried aboard before launch. */
export function flightPlanPad(burn: "TLI" | "LOI1" | "DOI" | "TEI"): ManeuverPad {
  const { tli, loi1, doi, tei } = referenceMission();
  return writePad(burn, { TLI: tli, LOI1: loi1, DOI: doi, TEI: tei }[burn]);
}

export class MissionControl {
  readonly #transmit: (message: GroundMessage, sentSec: number) => void;
  readonly #answered = new Set<BurnId>();
  #injectionTarget: TrajectoryState | null = null;

  constructor(transmit: (message: GroundMessage, sentSec: number) => void) {
    this.#transmit = transmit;
  }

  /** Follow the flight. `massKg` is the mass of the vehicle that makes the next burn. */
  public track(phase: TrackedPhase, state: TrajectoryState, massKg: number): void {
    const now = state.tSec;
    switch (phase) {
      case "PARKING_ORBIT":
        return this.#send("TLI", now, () => {
          const earliest = Math.max(
            now + 600,
            FLIGHT_PLAN.translunarInjectionSec - TLI_SEARCH_LEAD_SEC
          );
          const plan = targetTranslunarInjection(state, massKg, earliest);
          this.#injectionTarget = plan?.cutoff ?? null;
          return plan;
        });
      case "TRANSLUNAR_COAST":
        return this.#sendMidcourse("MCC2", now, FLIGHT_PLAN.mcc2Sec, () =>
          targetLunarArrival(state, FLIGHT_PLAN.mcc2Sec, massKg)
        );
      case "LUNAR_CAPTURE_ORBIT":
        return this.#send("LOI2", now, () => targetCircularization(state, massKg));
      case "LUNAR_PARKING_ORBIT":
        return this.#send("DOI", now, () => targetDescentOrbit(state, DOI_ENGINE, massKg));
      case "RENDEZVOUS_COMPLETE":
        return this.#send("TEI", now, () => targetTransearthInjection(state, massKg));
      case "TRANSEARTH_COAST":
        return this.#sendMidcourse("MCC5", now, FLIGHT_PLAN.mcc5Sec, () =>
          targetEntryCorridor(state, FLIGHT_PLAN.mcc5Sec, massKg)
        );
    }
  }

  /** The S-IVB has shut down: compare the injection with the one asked for. */
  public trackInjection(state: TrajectoryState): void {
    const target = this.#injectionTarget ?? referenceMission().tli.cutoff;
    const at = Math.max(state.tSec, target.tSec);
    const speedAt = (s: TrajectoryState) => vecNorm(coastTo(s, at).velEciMps);
    this.#transmit(
      { kind: "INJECTION_REPORT", speedErrorMps: speedAt(state) - speedAt(target) },
      state.tSec
    );
  }

  #sendMidcourse(burn: BurnId, now: number, tIgnSec: number, solve: () => Solution | null): void {
    if (now >= tIgnSec - MIDCOURSE_PAD_LEAD_SEC && now < tIgnSec) this.#send(burn, now, solve);
  }

  #send(burn: BurnId, now: number, solve: () => Solution | null): void {
    if (this.#answered.has(burn)) return;
    this.#answered.add(burn);
    const plan = solve();
    this.#transmit(plan ? writePad(burn, plan) : { kind: "NO_BURN", burn }, now);
  }
}
