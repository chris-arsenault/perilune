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
  type LgcLoadStatus,
  type ManeuverPad,
  type Mat3,
  type Vec3,
} from "../contracts";
import {
  buildCislunarAttitude,
  CISLUNAR_CMC_REFSMMAT,
  computeCislunarCmcGimbalAngles,
  computeLmMassProperties,
  getMoonStateEci,
  isOccultedByMoon,
  landingSitePlatform,
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_RCS_PROP_INITIAL_KG,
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
import { DESCENT_NOTICE_SEC, descentPad, lgcUplink } from "./descentTargeting";
import { planEntry } from "./entryPlan";
import { FLIGHT_PLAN } from "./flightPlan";
import { coastTo, lunarAltitudeM, type TrajectoryState } from "./propagation";
import { DOI_ENGINE, referenceMission } from "./referenceMission";
import {
  entersWithinLeeway,
  SPS_ENGINE,
  targetCircularization,
  targetDescentOrbit,
  targetEntryCorridor,
  targetLunarArrival,
  targetLunarOrbitInsertion,
  targetTransearthInjection,
  targetTranslunarInjection,
  predictEntry,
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
/** How long after the time for MCC-5 the way to entry is worked out, flown or not (s). */
const AFTER_MIDCOURSE_SEC = 1_800;
/** How often the predicted entry time is worked out again from tracking (s). */
const ENTRY_LOOK_INTERVAL_SEC = 3_600;
/** How long before entry the entry PAD and state vector go up (s). */
const ENTRY_PAD_LEAD_SEC = 2.5 * 3600;
/** Earliest translunar injection, ahead of the flight-plan time (s). */
const TLI_SEARCH_LEAD_SEC = 3_000;

/** How long before arrival at the Moon the LOI-1 PAD is worked out, and when it is too late (s). */
const LOI1_PAD_LEAD_SEC = 3 * 3600;
const LOI1_PAD_CUTOFF_SEC = 3600;
/**
 * How long after sending Eagle's data its telemetry must show them (s): twice the light time,
 * 16 s of key codes, and a pass of the LGC's navigation.
 */
const UPLINK_CHECK_SEC = 25;
/** How long before the planned lunar liftoff its PAD goes up, and the shortest notice (s). */
const ASCENT_PAD_LEAD_SEC = 3_600;
const ASCENT_NOTICE_SEC = 900;
/** Middle gimbal angle beyond which the platform is turned before a burn (deg). */
const MIDDLE_GIMBAL_LIMIT_DEG = 45;

/** Shortest burn the CMC can time with the SPS: one pass of P40 (s). */
const SHORTEST_SPS_BURN_SEC = 0.1;

const degrees = (rad: number) => (((rad * RAD_TO_DEG) % 360) + 360) % 360;

/** Gimbal angles that point the engine along `directionEci`: roll, pitch, yaw. */
function gimbalAnglesDeg(directionEci: Vec3, platform: Mat3): ManeuverPad["gimbalDeg"] {
  const attitude = buildCislunarAttitude(directionEci, platformAxes(platform)[1]);
  const [yaw, pitch, roll] = computeCislunarCmcGimbalAngles(attitude, platform).gimbalAnglesRad;
  return [degrees(roll), degrees(pitch), degrees(yaw)];
}

/** The same for the lunar module with full tanks. Its platform is aligned with the landing site. */
function lmGimbalAnglesDeg(directionEci: Vec3): ManeuverPad["gimbalDeg"] {
  const platform = landingSitePlatform(FLIGHT_PLAN.landingSec);
  const { cgBodyM } = computeLmMassProperties(
    LM5_DPS_FUEL_INITIAL_KG,
    LM5_DPS_OXIDIZER_INITIAL_KG,
    LM5_RCS_PROP_INITIAL_KG
  );
  const attitude = lmBurnAttitude(directionEci, platform, cgBodyM);
  const [roll, pitch, yaw] = lmGimbalAngles(attitude, platform);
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

/** Under half the least the SPS can give, a burn misses by more than leaving it out does. */
const isTooSmallForSps = (plan: Solution, massKg: number) =>
  plan.onTarget && plan.deltaVMps < (0.5 * SHORTEST_SPS_BURN_SEC * SPS_ENGINE.thrustN) / massKg;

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
  /** Ignition as last told to Eagle, and when its data went up, until telemetry shows them. */
  #descentIgnitionSec = 0;
  #uplinkSec: number | null = null;
  /** When the PAD goes up again, with a state vector: Eagle has been behind the Moon. */
  #awaitingReturn = false;
  #lgcLoad: LgcLoadStatus | null = null;
  #ascentAnswered = false;
  #injectionTarget: TrajectoryState | null = null;
  #platform: Mat3 = CISLUNAR_CMC_REFSMMAT;
  /** Entry as last predicted from tracking, when that was, and whether the PAD has gone up. */
  #entrySec: number | null = null;
  #entryLookSec = -Infinity;
  #entrySent = false;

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
        this.#sendMidcourse(
          "MCC2",
          now,
          FLIGHT_PLAN.mcc2Sec,
          () => targetLunarArrival(state, FLIGHT_PLAN.mcc2Sec, massKg),
          (plan) => isTooSmallForSps(plan, massKg)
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
        return this.#send(
          "LOI2",
          now,
          () => targetCircularization(state, massKg),
          (plan) => isTooSmallForSps(plan, massKg)
        );
      case "LUNAR_PARKING_ORBIT":
        return this.#send("DOI", now, () => targetDescentOrbit(state, DOI_ENGINE, massKg));
      case "DESCENT_ORBIT":
        return this.#sendDescentData(state, massKg);
      case "LUNAR_SURFACE":
        return this.#sendAscentData(state);
      case "RENDEZVOUS_COMPLETE":
        return this.#send("TEI", now, () => targetTransearthInjection(state, massKg));
      case "TRANSEARTH_COAST":
        this.#sendMidcourse(
          "MCC5",
          now,
          FLIGHT_PLAN.mcc5Sec,
          () => targetEntryCorridor(state, FLIGHT_PLAN.mcc5Sec, massKg),
          // Judged by where the entry comes out: a small velocity error grows large on the way home
          (plan) => isTooSmallForSps(plan, massKg) && entersWithinLeeway(state)
        );
        if (now >= FLIGHT_PLAN.mcc5Sec + AFTER_MIDCOURSE_SEC) this.#sendEntry(state);
        return;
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

  /** Eagle has burned again, so what was sent for powered descent is out of date. */
  public trackDescentOrbitChange(): void {
    this.#descentAnswered = false;
  }

  /** What Eagle's computer said of its data, as last heard on the ground. */
  public trackLgcLoad(status: LgcLoadStatus | null): void {
    this.#lgcLoad = status;
  }

  /**
   * The PAD for powered descent, once Eagle can hear it. The state vector goes with it only on the
   * last pass before ignition, because the LGC's own navigation drifts on the way round.
   */
  #sendDescentData(state: TrajectoryState, lmMassKg: number): void {
    if (this.#descentAnswered && !this.#awaitingReturn && this.#uplinkSec === null) return;
    if (isOccultedByMoon(state.posEciM, getMoonStateEci(state.tSec).positionEciM)) {
      if (this.#awaitingReturn) this.#descentAnswered = this.#awaitingReturn = false;
      return;
    }
    if (this.#descentAnswered) return this.#checkUplink(state, lmMassKg);
    this.#descentAnswered = true;
    this.#awaitingReturn = false;
    this.#uplinkSec = null;
    const pad = descentPad(state);
    if (pad.kind === "DESCENT_PAD") {
      this.#descentIgnitionSec = pad.tIgnSec;
      this.#awaitingReturn = pad.stateVectorLater;
      if (!pad.stateVectorLater) this.#uplinkDescentState(state, lmMassKg);
    }
    this.#transmit(pad, state.tSec);
  }

  #uplinkDescentState(state: TrajectoryState, lmMassKg: number): void {
    this.#uplinkSec = state.tSec;
    this.#transmit(lgcUplink(state, lmMassKg), state.tSec);
  }

  /** Watch the downlink for the data sent, and send them again if the LGC did not take them. */
  #checkUplink(state: TrajectoryState, lmMassKg: number): void {
    if (this.#uplinkSec === null || state.tSec < this.#uplinkSec + UPLINK_CHECK_SEC) return;
    const late = state.tSec > this.#descentIgnitionSec - DESCENT_NOTICE_SEC;
    if (this.#lgcLoad?.loaded || late) this.#uplinkSec = null;
    else if (this.#lgcLoad?.canTakeUplink) this.#uplinkDescentState(state, lmMassKg);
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

  /** Entry PAD for the crew and state vector for the CMC, from one tracking solution. */
  #sendEntry(state: TrajectoryState): void {
    if (this.#entrySent) return;
    const now = state.tSec;
    if (now >= this.#entryLookSec + ENTRY_LOOK_INTERVAL_SEC) {
      this.#entryLookSec = now;
      this.#entrySec = predictEntry(state)?.entry.tSec ?? null;
    }
    if (this.#entrySec === null || now < this.#entrySec - ENTRY_PAD_LEAD_SEC) return;
    const plan = planEntry(state, this.#platform);
    if (!plan) return;
    this.#entrySent = true;
    this.#transmit(plan.pad, state.tSec);
    this.#transmit(plan.uplink, state.tSec);
  }

  #sendMidcourse(
    burn: BurnId,
    now: number,
    tIgnSec: number,
    solve: () => Solution | null,
    isNotNeeded: (plan: Solution) => boolean
  ): void {
    if (now >= tIgnSec - MIDCOURSE_PAD_LEAD_SEC && now < tIgnSec) {
      this.#send(burn, now, solve, isNotNeeded);
    }
  }

  #send(
    burn: BurnId,
    now: number,
    solve: () => Solution | null,
    isNotNeeded: (plan: Solution) => boolean = () => false
  ): void {
    if (this.#answered.has(burn)) return;
    this.#answered.add(burn);
    const plan = solve();
    if (plan && isNotNeeded(plan)) {
      this.#transmit({ kind: "BURN_NOT_NEEDED", burn, deltaVMps: plan.deltaVMps }, now);
      return;
    }
    if (plan && burn === "TLI") {
      const { tIgnSec, deltaVMps } = plan;
      this.#transmit({ kind: "LVDC_INJECTION_COMMAND", tIgnSec, deltaVMps }, now);
    }
    this.#transmit(plan ? writePad(burn, plan, this.#platform) : { kind: "NO_BURN", burn }, now);
  }
}
