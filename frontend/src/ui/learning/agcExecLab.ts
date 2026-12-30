/**
 * Pure computational engine for Perilune's Module 02 Interactive Mini-Lab:
 * 1. Block II AGC Executive & 1202/1201 Overload / BAILOUT Restart Simulator
 * 2. Digital Autopilot (DAP) 2D Phase-Plane Switching-Curve Evaluator
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import type { ObservatorySnapshot } from "../../contracts";
import { safeFinite } from "../format";

// ---------------------------------------------------------------------------
// Constants & Presets
// ---------------------------------------------------------------------------

/** Luminary 099 operational Executive Core Set capacity before Alarm 1202 overflow. */
export const AGC_CORE_SETS_MAX = 8;

/** Luminary 099 Vector Accumulator (VAC) area capacity before Alarm 1201 overflow. */
export const AGC_VAC_SLOTS_MAX = 5;

/** Slider bounds for the Executive Overload Simulator. */
export const AGC_EXEC_SLIDER_BOUNDS = {
  rrSlewStealPct: { min: 0, max: 25, step: 1 },
  guidanceRadarPct: { min: 15, max: 80, step: 1 },
  backgroundDisplayPct: { min: 0, max: 40, step: 1 },
} as const;

/** Slider bounds for the Interactive DAP Phase-Plane Mini-Plot. */
export const DAP_PHASE_SLIDER_BOUNDS = {
  angleErrorDeg: { min: -10, max: 10, step: 0.1 },
  rateErrorDegPerSec: { min: -4, max: 4, step: 0.1 },
} as const;

/** Tight powered-flight DAP deadband half-width (deg). */
export const DAP_TIGHT_DEADBAND_DEG = 0.3;

/** Wide coast-flight DAP deadband half-width (deg). */
export const DAP_WIDE_DEADBAND_DEG = 5.0;

/** Default Luminary DAP switching curve linear coefficient `k1` (s). */
export const DAP_DEFAULT_K1_SEC = 0.5;

/** Default Luminary DAP switching curve quadratic coefficient `k2` (s^2 / deg). */
export const DAP_DEFAULT_K2_SEC2_PER_DEG = 0.05;

/** Input parameters for the Executive & 1202 Overload Simulator. */
export interface AgcExecSimInput {
  /** Rendezvous Radar cycle-stealing CPU load (`0..25%`; Apollo 11 SLEW ≈ 13%). */
  readonly rrSlewStealPct: number;
  /** Core guidance, SERVICER, Landing Radar, and DAP CPU load (`15..80%`). */
  readonly guidanceRadarPct: number;
  /** Background DSKY monitor & telemetry downlink CPU load (`0..40%`). */
  readonly backgroundDisplayPct: number;
}

/** Apollo 11 historical P63/P64 1202 overload scenario (Rendezvous Radar left in SLEW). */
export const AGC_EXEC_PRESET_1202: AgcExecSimInput = {
  rrSlewStealPct: 13,
  guidanceRadarPct: 72,
  backgroundDisplayPct: 20,
};

/** Nominal P63 lunar braking descent (Rendezvous Radar powered off / standby). */
export const AGC_EXEC_PRESET_NOMINAL_P63: AgcExecSimInput = {
  rrSlewStealPct: 0,
  guidanceRadarPct: 58,
  backgroundDisplayPct: 14,
};

/** Active Luminary Executive alarm classification. */
export type AgcExecAlarmCode = "NONE" | "1201" | "1202";

/** Survival outcome of an individual flight-software task during a BAILOUT restart. */
export type AgcJobSurvivalStatus = "RUNNING" | "SURVIVES RESTART" | "SHED TO RECOVER";

/** Single row in the Executive job-survival table. */
export interface AgcJobSurvivalEntry {
  readonly id: string;
  readonly name: string;
  readonly priorityLabel: string;
  readonly critical: boolean;
  readonly role: string;
  readonly status: AgcJobSurvivalStatus;
}

/** Complete deterministic output of the Executive & 1202 Overload Simulator. */
export interface AgcExecSimResult {
  readonly totalLoadPct: number;
  readonly coreSetsUsed: number;
  readonly coreSetsMax: number;
  readonly vacUsed: number;
  readonly vacMax: number;
  readonly alarmCode: AgcExecAlarmCode;
  readonly alarmLabel: string;
  readonly warningHighLoad: boolean;
  readonly bailoutTriggered: boolean;
  readonly postRestartLoadPct: number;
  readonly jobs: readonly AgcJobSurvivalEntry[];
  readonly verdictTitle: string;
  readonly verdictDetail: string;
}

// ---------------------------------------------------------------------------
// DAP Phase-Plane Types
// ---------------------------------------------------------------------------

/** Input parameters for the 2D DAP Phase-Plane Mini-Plot. */
export interface DapPhaseLabInput {
  /** Attitude error `e` (deg). */
  readonly angleErrorDeg: number;
  /** Angular rate `e_dot` (deg / s). */
  readonly rateErrorDegPerSec: number;
  /** True for wide `5.0°` coast deadband; false for tight `0.3°` powered deadband. */
  readonly wideDeadband: boolean;
  /** Linear switching slope `k1` (s). Defaults to `0.5`. */
  readonly switchLinearSec?: number;
  /** Quadratic switching parabola coefficient `k2` (s^2/deg). Defaults to `0.05`. */
  readonly switchQuadSec2PerDeg?: number;
}

/** Single `(e, e_dot)` point along a switching curve. */
export interface DapCurvePoint {
  readonly angleErrorDeg: number;
  readonly rateErrorDegPerSec: number;
}

/** Jet firing verdict on the DAP phase plane. */
export type DapJetVerdict = "+JET" | "COAST DEADBAND" | "-JET";

/** Complete evaluation of a spacecraft state on the DAP phase plane. */
export interface DapPhaseLabResult {
  readonly angleErrorDeg: number;
  readonly rateErrorDegPerSec: number;
  readonly deadbandDeg: number;
  readonly switchLinearSec: number;
  readonly switchQuadSec2PerDeg: number;
  readonly upperSwitchAtRateDeg: number;
  readonly lowerSwitchAtRateDeg: number;
  readonly firing: -1 | 0 | 1;
  readonly verdict: DapJetVerdict;
  readonly upperCurve: readonly DapCurvePoint[];
  readonly lowerCurve: readonly DapCurvePoint[];
}

/** Clamped live parameters extracted from an `ObservatorySnapshot` for the AGC Mini-Lab. */
export interface LiveAgcLabParams {
  readonly exec: AgcExecSimInput;
  readonly dap: {
    readonly angleErrorDeg: number;
    readonly rateErrorDegPerSec: number;
    readonly wideDeadband: boolean;
    readonly switchLinearSec: number;
    readonly switchQuadSec2PerDeg: number;
  };
  readonly sourceLabel: string;
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

function clamp(value: number, min: number, max: number): number {
  const safe = safeFinite(value, min);
  return Math.min(max, Math.max(min, safe));
}

// ---------------------------------------------------------------------------
// 1. Executive & 1202 Overload Simulator
// ---------------------------------------------------------------------------

/**
 * Simulate Luminary 099's Executive resource pools (8 Core Sets + 5 VAC areas)
 * and BAILOUT priority-restart job survival under arbitrary CPU load mixes.
 */
export function evaluateAgcExecLoad(input: AgcExecSimInput): AgcExecSimResult {
  const rr = clamp(
    input.rrSlewStealPct,
    AGC_EXEC_SLIDER_BOUNDS.rrSlewStealPct.min,
    AGC_EXEC_SLIDER_BOUNDS.rrSlewStealPct.max
  );
  const guidance = clamp(
    input.guidanceRadarPct,
    AGC_EXEC_SLIDER_BOUNDS.guidanceRadarPct.min,
    AGC_EXEC_SLIDER_BOUNDS.guidanceRadarPct.max
  );
  const bg = clamp(
    input.backgroundDisplayPct,
    AGC_EXEC_SLIDER_BOUNDS.backgroundDisplayPct.min,
    AGC_EXEC_SLIDER_BOUNDS.backgroundDisplayPct.max
  );

  const totalLoadPct = Math.round(rr + guidance + bg);

  // Core Set demand increases with guidance jobs, background displays, and RR cycle-steal stalls
  const rawCoreDemand = guidance / 14 + bg / 13 + rr / 6.5;
  let coreSetsUsed = Math.max(1, Math.min(AGC_CORE_SETS_MAX + 1, Math.ceil(rawCoreDemand)));

  // Vector Accumulator (VAC) demand is driven primarily by heavy guidance/radar vector math
  const rawVacDemand = Math.max(1, Math.ceil((guidance - 10) / 13.5 + (rr >= 18 ? 0.5 : 0)));
  const vacOverflow = rawVacDemand > AGC_VAC_SLOTS_MAX;
  const vacUsed = Math.min(AGC_VAC_SLOTS_MAX, rawVacDemand);

  let alarmCode: AgcExecAlarmCode = "NONE";
  if (coreSetsUsed > AGC_CORE_SETS_MAX || totalLoadPct >= 100) {
    coreSetsUsed = AGC_CORE_SETS_MAX + 1;
    alarmCode = "1202";
  } else if (vacOverflow) {
    alarmCode = "1201";
  }

  const bailoutTriggered = alarmCode !== "NONE";
  const warningHighLoad =
    !bailoutTriggered && (totalLoadPct >= 85 || coreSetsUsed >= AGC_CORE_SETS_MAX - 1);
  const postRestartLoadPct = Math.round(guidance + rr);

  const alarmLabel =
    alarmCode === "1202"
      ? "1202 EXEC OVERFLOW"
      : alarmCode === "1201"
        ? "1201 VAC OVERFLOW"
        : "NONE · NOMINAL";

  const criticalStatus: AgcJobSurvivalStatus = bailoutTriggered ? "SURVIVES RESTART" : "RUNNING";
  const lowPriorityStatus: AgcJobSurvivalStatus = bailoutTriggered ? "SHED TO RECOVER" : "RUNNING";

  const jobs: AgcJobSurvivalEntry[] = [
    {
      id: "job_dap",
      name: "T5RUPT Digital Autopilot",
      priorityLabel: "HW INT · 100 ms",
      critical: true,
      role: "Attitude phase-plane & RCS jet control",
      status: criticalStatus,
    },
    {
      id: "job_servicer",
      name: "SERVICER Nav Integrator",
      priorityLabel: "PRIO 20",
      critical: true,
      role: "PIPA velocity & CDU gimbal state vector",
      status: criticalStatus,
    },
    {
      id: "job_klumpp",
      name: "P63/P64 Klumpp Guidance",
      priorityLabel: "PRIO 18",
      critical: true,
      role: "DPS throttle & Tranquility Base targeting",
      status: criticalStatus,
    },
    {
      id: "job_radar",
      name: "Landing Radar Readout",
      priorityLabel: "PRIO 15",
      critical: true,
      role: "Slant-range & Doppler altitude updates",
      status: criticalStatus,
    },
    {
      id: "job_dsky",
      name: "DSKY V16N68 Monitor",
      priorityLabel: "PRIO 05",
      critical: false,
      role: "Electroluminescent display refresh",
      status: lowPriorityStatus,
    },
    {
      id: "job_tlm",
      name: "Downlink Telemetry Format",
      priorityLabel: "PRIO 03",
      critical: false,
      role: "Background ground monitor formatting",
      status: lowPriorityStatus,
    },
  ];

  let verdictTitle: string;
  let verdictDetail: string;
  if (alarmCode === "1202") {
    if (postRestartLoadPct >= 100) {
      verdictTitle = `ALARM 1202 · CONTINUOUS OVERLOAD (ABORT RISK · ${postRestartLoadPct}% POST-SHED)`;
      verdictDetail = `Even after BAILOUT sheds low-priority DSKY/telemetry jobs (${bg}%), critical guidance (${guidance}%) plus RR SLEW cycle-stealing (${rr}%) still exceeds 100% CPU (${postRestartLoadPct}%). Continuous non-recovering 1202 alarms trigger Mission Control's ABORT call.`;
    } else {
      verdictTitle = `ALARM 1202 · BAILOUT RESTART — GO TO LAND (${postRestartLoadPct}% POST-SHED)`;
      verdictDetail = `All ${AGC_CORE_SETS_MAX} Executive Core Sets saturated at ${totalLoadPct}% CPU (${rr}% stolen by RR SLEW pulses). Luminary triggers a ~10 ms BAILOUT restart, shedding low-priority DSKY/telemetry jobs (${bg}%) so P63/P64 guidance, SERVICER, and the 100 ms DAP survive intact.`;
    }
  } else if (alarmCode === "1201") {
    if (postRestartLoadPct >= 100) {
      verdictTitle = `ALARM 1201 · CONTINUOUS OVERLOAD (ABORT RISK · ${postRestartLoadPct}% POST-SHED)`;
      verdictDetail = `Even after shedding background displays (${bg}%), vector guidance and cycle-stealing demand stays at ${postRestartLoadPct}% CPU, risking continuous BAILOUT restarts.`;
    } else {
      verdictTitle = `ALARM 1201 · VAC OVERFLOW — BAILOUT RECOVERY (${postRestartLoadPct}% POST-SHED)`;
      verdictDetail = `All ${AGC_VAC_SLOTS_MAX} Vector Accumulator (VAC) areas saturated under ${guidance}% guidance vector math. BAILOUT flushes low-priority jobs and resumes critical guidance & DAP control.`;
    }
  } else if (warningHighLoad) {
    verdictTitle = `HIGH EXECUTIVE LOAD (${totalLoadPct}%) · LOW MARGIN`;
    verdictDetail = `Executive is holding at ${coreSetsUsed}/${AGC_CORE_SETS_MAX} Core Sets and ${vacUsed}/${AGC_VAC_SLOTS_MAX} VACs with no BAILOUT yet, but any extra counter pulse burst (such as RR in SLEW) will trip Alarm 1202.`;
  } else {
    verdictTitle = `NOMINAL EXECUTIVE MARGIN (${totalLoadPct}% CPU)`;
    verdictDetail = `All priority flight guidance, DAP, and DSKY display monitors fit comfortably inside ${coreSetsUsed}/${AGC_CORE_SETS_MAX} Core Sets and ${vacUsed}/${AGC_VAC_SLOTS_MAX} VAC areas.`;
  }

  return {
    totalLoadPct,
    coreSetsUsed,
    coreSetsMax: AGC_CORE_SETS_MAX,
    vacUsed,
    vacMax: AGC_VAC_SLOTS_MAX,
    alarmCode,
    alarmLabel,
    warningHighLoad,
    bailoutTriggered,
    postRestartLoadPct,
    jobs,
    verdictTitle,
    verdictDetail,
  };
}

// ---------------------------------------------------------------------------
// 2. Digital Autopilot (DAP) Phase-Plane Evaluator
// ---------------------------------------------------------------------------

/**
 * Evaluate the Luminary Digital Autopilot switching parabola:
 * `e(e_dot) = sign * d + k1 * e_dot + k2 * e_dot * |e_dot|`
 */
export function computeDapSwitchBoundaryDeg(
  rateErrorDegPerSec: number,
  deadbandDeg: number,
  sign: 1 | -1,
  k1Sec = DAP_DEFAULT_K1_SEC,
  k2Sec2PerDeg = DAP_DEFAULT_K2_SEC2_PER_DEG
): number {
  const edot = safeFinite(rateErrorDegPerSec, 0);
  const d = Math.max(0.05, safeFinite(deadbandDeg, DAP_TIGHT_DEADBAND_DEG));
  const k1 = safeFinite(k1Sec, DAP_DEFAULT_K1_SEC);
  const k2 = safeFinite(k2Sec2PerDeg, DAP_DEFAULT_K2_SEC2_PER_DEG);
  return sign * d + k1 * edot + k2 * edot * Math.abs(edot);
}

/**
 * Evaluate spacecraft attitude error `(e, e_dot)` against the DAP phase-plane
 * switching parabolas and generate curve samples for 2D SVG plotting.
 */
export function evaluateDapPhasePlane(input: DapPhaseLabInput): DapPhaseLabResult {
  const angleErrorDeg = clamp(
    input.angleErrorDeg,
    DAP_PHASE_SLIDER_BOUNDS.angleErrorDeg.min,
    DAP_PHASE_SLIDER_BOUNDS.angleErrorDeg.max
  );
  const rateErrorDegPerSec = clamp(
    input.rateErrorDegPerSec,
    DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec.min,
    DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec.max
  );
  const deadbandDeg = input.wideDeadband ? DAP_WIDE_DEADBAND_DEG : DAP_TIGHT_DEADBAND_DEG;
  const k1 = safeFinite(input.switchLinearSec ?? DAP_DEFAULT_K1_SEC, DAP_DEFAULT_K1_SEC);
  const k2 = safeFinite(
    input.switchQuadSec2PerDeg ?? DAP_DEFAULT_K2_SEC2_PER_DEG,
    DAP_DEFAULT_K2_SEC2_PER_DEG
  );

  const upperSwitchAtRateDeg = computeDapSwitchBoundaryDeg(
    rateErrorDegPerSec,
    deadbandDeg,
    1,
    k1,
    k2
  );
  const lowerSwitchAtRateDeg = computeDapSwitchBoundaryDeg(
    rateErrorDegPerSec,
    deadbandDeg,
    -1,
    k1,
    k2
  );

  let firing: -1 | 0 | 1 = 0;
  let verdict: DapJetVerdict = "COAST DEADBAND";
  if (angleErrorDeg > upperSwitchAtRateDeg) {
    firing = 1;
    verdict = "+JET";
  } else if (angleErrorDeg < lowerSwitchAtRateDeg) {
    firing = -1;
    verdict = "-JET";
  }

  const steps = 28;
  const rateMin = DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec.min;
  const rateMax = DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec.max;
  const upperCurve: DapCurvePoint[] = [];
  const lowerCurve: DapCurvePoint[] = [];

  for (let i = 0; i <= steps; i++) {
    const rate = rateMin + (i / steps) * (rateMax - rateMin);
    upperCurve.push({
      angleErrorDeg: computeDapSwitchBoundaryDeg(rate, deadbandDeg, 1, k1, k2),
      rateErrorDegPerSec: rate,
    });
    lowerCurve.push({
      angleErrorDeg: computeDapSwitchBoundaryDeg(rate, deadbandDeg, -1, k1, k2),
      rateErrorDegPerSec: rate,
    });
  }

  return {
    angleErrorDeg,
    rateErrorDegPerSec,
    deadbandDeg,
    switchLinearSec: k1,
    switchQuadSec2PerDeg: k2,
    upperSwitchAtRateDeg,
    lowerSwitchAtRateDeg,
    firing,
    verdict,
    upperCurve,
    lowerCurve,
  };
}

// ---------------------------------------------------------------------------
// 3. Live Telemetry Extraction (Clamped to Slider Ranges)
// ---------------------------------------------------------------------------

/** Extract clamped Executive & DAP parameters from a live `ObservatorySnapshot`. */
export function extractLiveAgcLabParams(snapshot: ObservatorySnapshot | null): LiveAgcLabParams {
  if (!snapshot) {
    return {
      exec: AGC_EXEC_PRESET_NOMINAL_P63,
      dap: {
        angleErrorDeg: 0,
        rateErrorDegPerSec: 0,
        wideDeadband: false,
        switchLinearSec: DAP_DEFAULT_K1_SEC,
        switchQuadSec2PerDeg: DAP_DEFAULT_K2_SEC2_PER_DEG,
      },
      sourceLabel: "PRE-LAUNCH BASELINE · NOMINAL P63",
    };
  }

  const totalExec = Math.max(0, safeFinite(snapshot.agc.execLoadPct, 50));
  const rrActive =
    (snapshot.perturbations.rrSlewAlarm1202 && totalExec >= 85) ||
    snapshot.agc.dsky.alarmCode === 0o1202 ||
    snapshot.agc.lastAlarmCode === 0o1202;

  const rrSlewStealPct = clamp(
    rrActive ? 13 : 0,
    AGC_EXEC_SLIDER_BOUNDS.rrSlewStealPct.min,
    AGC_EXEC_SLIDER_BOUNDS.rrSlewStealPct.max
  );
  const residualLoad = Math.max(15, totalExec - rrSlewStealPct);
  const backgroundDisplayPct = clamp(
    Math.round(residualLoad * 0.22),
    AGC_EXEC_SLIDER_BOUNDS.backgroundDisplayPct.min,
    AGC_EXEC_SLIDER_BOUNDS.backgroundDisplayPct.max
  );
  const guidanceRadarPct = clamp(
    Math.round(residualLoad - backgroundDisplayPct),
    AGC_EXEC_SLIDER_BOUNDS.guidanceRadarPct.min,
    AGC_EXEC_SLIDER_BOUNDS.guidanceRadarPct.max
  );

  const pitch = snapshot.dap.pitch;
  const angleErrorDeg = clamp(
    pitch.current.angleErrorDeg,
    DAP_PHASE_SLIDER_BOUNDS.angleErrorDeg.min,
    DAP_PHASE_SLIDER_BOUNDS.angleErrorDeg.max
  );
  const rateErrorDegPerSec = clamp(
    pitch.current.rateErrorDegPerSec,
    DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec.min,
    DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec.max
  );

  const prog = snapshot.agc.dsky.prog.trim() || String(snapshot.klumpp.program);
  const routine = snapshot.agc.currentRoutine.trim() || "SERVICER";

  return {
    exec: {
      rrSlewStealPct,
      guidanceRadarPct,
      backgroundDisplayPct,
    },
    dap: {
      angleErrorDeg,
      rateErrorDegPerSec,
      wideDeadband: Boolean(snapshot.dap.wideDeadband),
      switchLinearSec: safeFinite(pitch.switchLinearSec, DAP_DEFAULT_K1_SEC),
      switchQuadSec2PerDeg: safeFinite(pitch.switchQuadSec2PerDeg, DAP_DEFAULT_K2_SEC2_PER_DEG),
    },
    sourceLabel: `P${prog} · ${routine} · ${Math.round(totalExec)}% CPU`,
  };
}
