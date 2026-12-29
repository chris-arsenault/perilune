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
  type Mat3,
  type Vec3,
} from "../contracts";
import {
  buildCislunarAttitude,
  CISLUNAR_CMC_REFSMMAT,
  computeCislunarCmcGimbalAngles,
  getMoonStateEci,
  isOccultedByMoon,
  landingSitePlatform,
  lmBurnAttitude,
  lmGimbalAngles,
  platformAxes,
  torquePlatform,
  torqueToYAxis,
  vecCross,
  vecNorm,
  vecNormalize,
} from "../physics";
import { ascentPad, columbiaUplink, planAscent } from "./ascentTargeting";
import { descentPad, lgcUplink } from "./descentTargeting";
import { FLIGHT_PLAN } from "./flightPlan";
import { coastTo, lunarAltitudeM, type TrajectoryState } from "./propagation";
import { DOI_ENGINE, referenceMission } from "./referenceMission";
import {
  targetCircularization,
  targetDescentOrbit,
  targetEntryCorridor,
  targetLunarArrival,
  targetLunarOrbitInsertion,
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
  | "DESCENT_ORBIT"
  /** Eagle stands on the Moon; the state tracked is Columbia's. */
  | "LUNAR_SURFACE"
  | "RENDEZVOUS_COMPLETE"
  | "TRANSEARTH_COAST";

/** How long before a scheduled midcourse correction its PAD is worked out (s). */
const MIDCOURSE_PAD_LEAD_SEC = 1_800;
/** Earliest translunar injection, ahead of the flight-plan time (s). */
const TLI_SEARCH_LEAD_SEC = 3_000;

/** How long before arrival at the Moon the LOI-1 PAD is worked out, and when it is too late (s). */
const LOI1_PAD_LEAD_SEC = 3 * 3600;
const LOI1_PAD_CUTOFF_SEC = 3600;
/** How long before the planned lunar liftoff its PAD goes up, and the shortest notice (s). */
const ASCENT_PAD_LEAD_SEC = 3_600;
const ASCENT_NOTICE_SEC = 900;
/** Middle gimbal angle beyond which the platform is turned before a burn (deg). */
const MIDDLE_GIMBAL_LIMIT_DEG = 45;

const degrees = (rad: number) => (((rad * RAD_TO_DEG) % 360) + 360) % 360;

/** Gimbal angles that point the engine along `directionEci`: roll, pitch, yaw. */
function gimbalAnglesDeg(directionEci: Vec3, platform: Mat3): ManeuverPad["gimbalDeg"] {
  const attitude = buildCislunarAttitude(directionEci, platformAxes(platform)[1]);
  const [yaw, pitch, roll] = computeCislunarCmcGimbalAngles(attitude, platform).gimbalAnglesRad;
  return [degrees(roll), degrees(pitch), degrees(yaw)];
}

/** The same for the lunar module, whose platform is aligned with the landing site. */
function lmGimbalAnglesDeg(directionEci: Vec3): ManeuverPad["gimbalDeg"] {
  const platform = landingSitePlatform(FLIGHT_PLAN.landingSec);
  const [roll, pitch, yaw] = lmGimbalAngles(lmBurnAttitude(directionEci, platform), platform);
  return [degrees(roll), degrees(pitch), degrees(yaw)];
}

/**
 * Torquing angles that keep a burn clear of gimbal lock, or `null` if it already is. The new
 * platform also suits a burn along `nextEci`, so one alignment serves both.
 */
function platformTorque(directionEci: Vec3, nextEci: Vec3, platform: Mat3): Vec3 | null {
  const yaw = gimbalAnglesDeg(directionEci, platform)[2];
  if (Math.min(yaw, 360 - yaw) <= MIDDLE_GIMBAL_LIMIT_DEG) return null;
  const across = vecCross(directionEci, nextEci);
  const axis = vecNorm(across) > 0.05 ? across : vecCross(directionEci, platformAxes(platform)[0]);
  const [x, y, z] = torqueToYAxis(platform, vecNormalize(axis));
  const keyed = (deg: number) => Math.round(deg * 1_000) / 1_000;
  return [keyed(x), keyed(y), keyed(z)];
}

type Solution = TargetedManeuver & { readonly perilune?: TrajectoryState };

function writePad(burn: BurnId, plan: Solution, platform: Mat3): ManeuverPad {
  const { tIgnSec, deltaVMps, directionEci, burnSec, onTarget, perilune } = plan;
  // The Saturn flies TLI and the lunar module flies DOI, so neither uses the CMC's platform.
  const keyed = burn !== "TLI" && burn !== "DOI";
  const outbound = burn === "MCC2" || burn === "LOI1";
  const next = outbound ? referenceMission().loi1.directionEci : directionEci;
  const torque = keyed ? platformTorque(directionEci, next, platform) : null;
  const atBurn = torque ? torquePlatform(platform, torque) : platform;
  return {
    kind: "MANEUVER_PAD",
    burn,
    tIgnSec,
    deltaVMps,
    directionEci,
    burnSec,
    ...(torque && { gyroTorqueDeg: torque }),
    gimbalDeg:
      burn === "DOI" ? lmGimbalAnglesDeg(directionEci) : gimbalAnglesDeg(directionEci, atBurn),
    onTarget,
    ...(burn === "DOI" &&
      perilune && { perilune: { tSec: perilune.tSec, altitudeM: lunarAltitudeM(perilune) } }),
  };
}

/** A burn as printed in the flight plan the crew carried aboard before launch. */
export function flightPlanPad(burn: "TLI" | "LOI1" | "LOI2" | "DOI" | "TEI"): ManeuverPad {
  const { tli, loi1, loi2, doi, tei } = referenceMission();
  const plan = { TLI: tli, LOI1: loi1, LOI2: loi2, DOI: doi, TEI: tei }[burn];
  return writePad(burn, plan, CISLUNAR_CMC_REFSMMAT);
}

export class MissionControl {
  readonly #transmit: (message: GroundMessage, sentSec: number) => void;
  readonly #answered = new Set<BurnId>();
  #descentAnswered = false;
  #ascentAnswered = false;
  #injectionTarget: TrajectoryState | null = null;
  #platform: Mat3 = CISLUNAR_CMC_REFSMMAT;

  constructor(transmit: (message: GroundMessage, sentSec: number) => void) {
    this.#transmit = transmit;
  }

  /**
   * Follow the flight. `massKg` is the mass of the vehicle that makes the next burn, and
   * `platform` the alignment its computer reports.
   */
  public track(
    phase: TrackedPhase,
    state: TrajectoryState,
    massKg: number,
    platform: Mat3 = CISLUNAR_CMC_REFSMMAT
  ): void {
    const now = state.tSec;
    this.#platform = platform;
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
        this.#sendMidcourse("MCC2", now, FLIGHT_PLAN.mcc2Sec, () =>
          targetLunarArrival(state, FLIGHT_PLAN.mcc2Sec, massKg)
        );
        // LOI-1 is made behind the Moon, so its PAD goes up well before.
        if (
          now >= FLIGHT_PLAN.lunarArrivalSec - LOI1_PAD_LEAD_SEC &&
          now < FLIGHT_PLAN.lunarArrivalSec - LOI1_PAD_CUTOFF_SEC
        ) {
          this.#send("LOI1", now, () => targetLunarOrbitInsertion(state, massKg));
        }
        return;
      case "LUNAR_CAPTURE_ORBIT":
        return this.#send("LOI2", now, () => targetCircularization(state, massKg));
      case "LUNAR_PARKING_ORBIT":
        return this.#send("DOI", now, () => targetDescentOrbit(state, DOI_ENGINE, massKg));
      case "DESCENT_ORBIT":
        return this.#sendDescentData(state, massKg);
      case "LUNAR_SURFACE":
        return this.#sendAscentData(state);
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

  /** Once Eagle comes round the Moon on the descent orbit: a fresh state vector and the PAD. */
  #sendDescentData(state: TrajectoryState, lmMassKg: number): void {
    if (this.#descentAnswered) return;
    if (isOccultedByMoon(state.posEciM, getMoonStateEci(state.tSec).positionEciM)) return;
    this.#descentAnswered = true;
    const pad = descentPad(state);
    if (!pad) return this.#transmit({ kind: "NO_DESCENT" }, state.tSec);
    this.#transmit(lgcUplink(state, lmMassKg), state.tSec);
    this.#transmit(pad, state.tSec);
  }

  /** Before liftoff: Columbia's state vector for the LGC, and the PAD. */
  #sendAscentData(columbia: TrajectoryState): void {
    if (this.#ascentAnswered || columbia.tSec < FLIGHT_PLAN.lunarLiftoffSec - ASCENT_PAD_LEAD_SEC) {
      return;
    }
    if (isOccultedByMoon(columbia.posEciM, getMoonStateEci(columbia.tSec).positionEciM)) return;
    this.#ascentAnswered = true;
    const earliest = Math.max(columbia.tSec + ASCENT_NOTICE_SEC, FLIGHT_PLAN.lunarLiftoffSec);
    const plan = planAscent(columbia, earliest);
    if (!plan) return this.#transmit({ kind: "NO_ASCENT" }, columbia.tSec);
    this.#transmit(columbiaUplink(columbia), columbia.tSec);
    this.#transmit(ascentPad(plan), columbia.tSec);
  }

  #sendMidcourse(burn: BurnId, now: number, tIgnSec: number, solve: () => Solution | null): void {
    if (now >= tIgnSec - MIDCOURSE_PAD_LEAD_SEC && now < tIgnSec) this.#send(burn, now, solve);
  }

  #send(burn: BurnId, now: number, solve: () => Solution | null): void {
    if (this.#answered.has(burn)) return;
    this.#answered.add(burn);
    const plan = solve();
    this.#transmit(plan ? writePad(burn, plan, this.#platform) : { kind: "NO_BURN", burn }, now);
  }
}
