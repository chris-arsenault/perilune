/**
 * Pure Tsiolkovsky Rocket Equation & Multi-Stage Comparison math engine
 * for Perilune's interactive Rocket Equation & Staging Lab.
 *
 * Authentic Apollo 11 SA-506 constants are sourced directly from `contracts/`.
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG,
  CM_REENTRY_SPEC,
  CSM_SPEC,
  LM_ASCENT_SPEC,
  SATURN_V_INTERSTAGE_MASS_KG,
  SATURN_V_LES_MASS_KG,
  SATURN_V_LIFTOFF_MASS_KG,
  SATURN_V_STAGES,
  STANDARD_G0,
  type ObservatorySnapshot,
} from "../../contracts";
import { safeFinite } from "../format";
import { computeOrbitalFlightStats } from "../orbitalStats";

/** Nominal Apollo 11 Earth-orbit insertion (with gravity/drag losses) + TLI delta-V budget (m / s). */
export const APOLLO_EOI_TLI_BUDGET_MPS = 12_500;

/** Nominal total Apollo 11 round-trip delta-V budget from LC-39A to TEI (m / s). */
export const APOLLO_FULL_MISSION_BUDGET_MPS = 15_400;

/** Input parameters for a single-stage rocket calculation. */
export interface SingleStageInput {
  /** Payload mass delivered at burnout (kg). */
  readonly payloadKg: number;
  /** Structural mass fraction `m_struct / (m_struct + m_prop)` in `(0, 0.95)`. */
  readonly structuralFraction: number;
  /** Usable propellant mass loaded in the stage (kg). */
  readonly propellantKg: number;
  /** Engine specific impulse `Isp` (s). */
  readonly ispSec: number;
  /** Target delta-V to evaluate single-stage feasibility against (m / s; default 12,500 m/s). */
  readonly targetDeltaVMps?: number;
}

/** Computed performance and feasibility metrics for a single-stage rocket. */
export interface SingleStageMetrics {
  readonly payloadKg: number;
  readonly structuralFraction: number;
  readonly propellantKg: number;
  readonly stageDryMassKg: number;
  readonly burnoutMassKg: number;
  readonly totalMassKg: number;
  readonly propellantMassFraction: number;
  readonly payloadFraction: number;
  readonly massRatio: number;
  readonly exhaustVelocityMps: number;
  readonly deltaVMps: number;
  readonly budgetPct: number;
  readonly targetDeltaVMps: number;
  /** Asymptotic zero-payload ceiling `Isp * g0 * ln(1 / structuralFraction)` (m / s). */
  readonly maxTheoreticalDeltaVMps: number;
  /** Required mass ratio `exp(targetDeltaV / (Isp * g0))` to meet `targetDeltaVMps`. */
  readonly requiredMassRatio: number;
  /** True when `structuralFraction * requiredMassRatio < 1` (single stage is physically solvable). */
  readonly singleStagePossible: boolean;
  /** Required total liftoff mass to achieve `targetDeltaVMps` in one stage (kg), or `Infinity` if impossible. */
  readonly requiredSingleStageMassKg: number;
  readonly explanation: string;
}

/** Input specification for one stage in a multi-stage vehicle stack. */
export interface RocketStageSpec {
  readonly id: string;
  readonly name: string;
  readonly dryMassKg: number;
  readonly propellantKg: number;
  readonly ispSec: number;
  /** Optional extra jettisoned hardware mass (e.g., interstage or LES) carried during this stage (kg). */
  readonly jettisonedHardwareKg?: number;
}

/** Computed per-stage breakdown inside a multi-stage stack. */
export interface ComputedStageMetrics {
  readonly id: string;
  readonly name: string;
  readonly wetMassKg: number;
  readonly burnoutMassKg: number;
  readonly stageDryMassKg: number;
  readonly stagePropellantKg: number;
  readonly structuralFraction: number;
  readonly massRatio: number;
  readonly deltaVMps: number;
  readonly cumulativeDeltaVMps: number;
  readonly ispSec: number;
}

/** Aggregate metrics for a multi-stage rocket stack. */
export interface MultiStageMetrics {
  readonly payloadKg: number;
  readonly liftoffMassKg: number;
  readonly totalPropellantKg: number;
  readonly totalDryStructureKg: number;
  readonly totalDeltaVMps: number;
  readonly budgetPct: number;
  readonly payloadFractionPct: number;
  readonly stages: readonly ComputedStageMetrics[];
}

/** Side-by-side comparison between 1 giant tank and a multi-stage vehicle (e.g., Saturn V). */
export interface StagingComparisonResult {
  readonly singleStage: SingleStageMetrics;
  readonly multiStage: MultiStageMetrics;
  readonly targetDeltaVMps: number;
  readonly summary: string;
}

/** Live active-stage parameters extracted from an `ObservatorySnapshot` for the lab sync button. */
export interface LiveRocketSyncParams {
  readonly stageLabel: string;
  readonly engineLabel: string;
  readonly payloadKg: number;
  readonly propellantKg: number;
  readonly structuralFraction: number;
  readonly ispSec: number;
  readonly remainingDeltaVMps: number;
  readonly totalMassKg: number;
  readonly burnoutMassKg: number;
}

function clamp(value: number, min: number, max: number): number {
  return value < min ? min : value > max ? max : value;
}

/**
 * Authentic Apollo 11 SA-506 3-stage Saturn V stack for Earth Orbit + TLI.
 * Sum of stage wet masses + `APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG` (45,530 kg) equals
 * `SATURN_V_LIFTOFF_MASS_KG` (2,948,300 kg) when LES (4,170 kg) is included on S-IC/S-II.
 */
export const APOLLO_SATURN_V_STAGES: readonly RocketStageSpec[] = [
  {
    id: "s1c",
    name: "Stage 1 · S-IC (5×F-1)",
    dryMassKg: SATURN_V_STAGES[0].dryMassKg,
    propellantKg: SATURN_V_STAGES[0].propellantMassKg,
    ispSec: SATURN_V_STAGES[0].ispVacSec,
    jettisonedHardwareKg: SATURN_V_INTERSTAGE_MASS_KG,
  },
  {
    id: "s2",
    name: "Stage 2 · S-II (5×J-2)",
    dryMassKg: SATURN_V_STAGES[1].dryMassKg,
    propellantKg: SATURN_V_STAGES[1].propellantMassKg,
    ispSec: SATURN_V_STAGES[1].ispVacSec,
    jettisonedHardwareKg: SATURN_V_LES_MASS_KG,
  },
  {
    id: "s4b",
    name: "Stage 3 · S-IVB (1×J-2)",
    dryMassKg: SATURN_V_STAGES[2].dryMassKg,
    propellantKg: SATURN_V_STAGES[2].propellantMassKg,
    ispSec: SATURN_V_STAGES[2].ispVacSec,
  },
] as const;

/** Authentic Apollo 11 upper-spacecraft propulsion stages (CSM SPS + LM Ascent). */
export const APOLLO_SPACECRAFT_STAGES: readonly RocketStageSpec[] = [
  {
    id: "csm_sps",
    name: "CSM-107 SPS (LOI + MCC + TEI)",
    dryMassKg: CSM_SPEC.smDryMassKg,
    propellantKg: CSM_SPEC.spsPropellantLoadedKg,
    ispSec: CSM_SPEC.spsIspVacSec,
  },
  {
    id: "lm_aps",
    name: "LM-5 Ascent Stage (RS-18 APS)",
    dryMassKg: LM_ASCENT_SPEC.dryMassKg,
    propellantKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
    ispSec: LM_ASCENT_SPEC.apsIspVacSec,
  },
] as const;

/** Compute Tsiolkovsky performance and structural-limit feasibility for a single-stage rocket. */
export function computeSingleStageMetrics(input: SingleStageInput): SingleStageMetrics {
  const payloadKg = Math.max(1, safeFinite(input.payloadKg, APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG));
  const structuralFraction = clamp(safeFinite(input.structuralFraction, 0.08), 0.01, 0.95);
  const propellantKg = Math.max(0, safeFinite(input.propellantKg, 0));
  const ispSec = clamp(safeFinite(input.ispSec, 350), 50, 2000);
  const targetDeltaVMps = Math.max(
    100,
    safeFinite(input.targetDeltaVMps ?? APOLLO_EOI_TLI_BUDGET_MPS, APOLLO_EOI_TLI_BUDGET_MPS)
  );

  // stageDry / (stageDry + propellant) = structuralFraction
  const stageDryMassKg =
    propellantKg > 0 ? propellantKg * (structuralFraction / (1 - structuralFraction)) : 0;
  const burnoutMassKg = payloadKg + stageDryMassKg;
  const totalMassKg = burnoutMassKg + propellantKg;
  const massRatio = burnoutMassKg > 0 ? totalMassKg / burnoutMassKg : 1;
  const exhaustVelocityMps = ispSec * STANDARD_G0;
  const deltaVMps = massRatio > 1 ? exhaustVelocityMps * Math.log(massRatio) : 0;
  const budgetPct = (deltaVMps / targetDeltaVMps) * 100;

  const maxTheoreticalDeltaVMps = exhaustVelocityMps * Math.log(1 / structuralFraction);
  const exponent = targetDeltaVMps / exhaustVelocityMps;
  const requiredMassRatio = exponent > 700 ? Number.POSITIVE_INFINITY : Math.exp(exponent);
  const denominator = 1 - structuralFraction * requiredMassRatio;
  const singleStagePossible = Number.isFinite(requiredMassRatio) && denominator > 1e-9;
  const requiredSingleStageMassKg = singleStagePossible
    ? (payloadKg * (1 - structuralFraction) * requiredMassRatio) / denominator
    : Number.POSITIVE_INFINITY;

  const explanation = singleStagePossible
    ? `Single stage is physically solvable, requiring ${Math.round(requiredSingleStageMassKg / 1000).toLocaleString("en-US")} t liftoff mass (${(requiredSingleStageMassKg / payloadKg).toFixed(1)}× payload) to reach ${Math.round(targetDeltaVMps)} m/s.`
    : `IMPOSSIBLE in a single stage: reaching ${Math.round(targetDeltaVMps)} m/s at Isp ${Math.round(ispSec)} s needs mass ratio ${Number.isFinite(requiredMassRatio) ? requiredMassRatio.toFixed(1) : "∞"}, exceeding the ${(1 / structuralFraction).toFixed(1)} structural ceiling (${(structuralFraction * 100).toFixed(1)}% tank mass). Required mass explodes to ∞!`;

  return {
    payloadKg,
    structuralFraction,
    propellantKg,
    stageDryMassKg,
    burnoutMassKg,
    totalMassKg,
    propellantMassFraction: totalMassKg > 0 ? propellantKg / totalMassKg : 0,
    payloadFraction: totalMassKg > 0 ? payloadKg / totalMassKg : 0,
    massRatio,
    exhaustVelocityMps,
    deltaVMps,
    budgetPct,
    targetDeltaVMps,
    maxTheoreticalDeltaVMps,
    requiredMassRatio,
    singleStagePossible,
    requiredSingleStageMassKg,
    explanation,
  };
}

/**
 * Compute per-stage and cumulative Tsiolkovsky delta-V for a stacked multi-stage vehicle.
 * `stages[0]` is the bottom booster (fires first); `stages[stages.length - 1]` is the upper stage.
 */
export function computeMultiStageMetrics(
  stages: readonly RocketStageSpec[],
  payloadKg: number = APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG,
  targetDeltaVMps: number = APOLLO_EOI_TLI_BUDGET_MPS
): MultiStageMetrics {
  const safePayload = Math.max(1, safeFinite(payloadKg, APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG));
  const safeTarget = Math.max(100, safeFinite(targetDeltaVMps, APOLLO_EOI_TLI_BUDGET_MPS));

  // Build cumulative mass above each stage from top to bottom
  const computedReversed: ComputedStageMetrics[] = [];
  let upperMassKg = safePayload;
  let totalPropellantKg = 0;
  let totalDryStructureKg = 0;

  for (let i = stages.length - 1; i >= 0; i -= 1) {
    const stage = stages[i];
    const dry = Math.max(0, safeFinite(stage.dryMassKg, 0));
    const extra = Math.max(0, safeFinite(stage.jettisonedHardwareKg ?? 0, 0));
    const prop = Math.max(0, safeFinite(stage.propellantKg, 0));
    const isp = clamp(safeFinite(stage.ispSec, 300), 50, 2000);

    const stageDryTotal = dry + extra;
    const burnoutMassKg = upperMassKg + stageDryTotal;
    const wetMassKg = burnoutMassKg + prop;
    const massRatio = burnoutMassKg > 0 ? wetMassKg / burnoutMassKg : 1;
    const deltaVMps = massRatio > 1 ? isp * STANDARD_G0 * Math.log(massRatio) : 0;
    const structuralFraction =
      stageDryTotal + prop > 0 ? stageDryTotal / (stageDryTotal + prop) : 0;

    totalPropellantKg += prop;
    totalDryStructureKg += stageDryTotal;

    computedReversed.push({
      id: stage.id,
      name: stage.name,
      wetMassKg,
      burnoutMassKg,
      stageDryMassKg: stageDryTotal,
      stagePropellantKg: prop,
      structuralFraction,
      massRatio,
      deltaVMps,
      cumulativeDeltaVMps: 0, // filled in forward firing order below
      ispSec: isp,
    });

    upperMassKg = wetMassKg;
  }

  // Reverse back to firing order (Stage 1 -> Stage N) and accumulate Δv
  const ordered: ComputedStageMetrics[] = [];
  let cumulative = 0;
  for (let i = computedReversed.length - 1; i >= 0; i -= 1) {
    const item = computedReversed[i];
    cumulative += item.deltaVMps;
    ordered.push({ ...item, cumulativeDeltaVMps: cumulative });
  }

  const liftoffMassKg = upperMassKg;
  return {
    payloadKg: safePayload,
    liftoffMassKg,
    totalPropellantKg,
    totalDryStructureKg,
    totalDeltaVMps: cumulative,
    budgetPct: (cumulative / safeTarget) * 100,
    payloadFractionPct: liftoffMassKg > 0 ? (safePayload / liftoffMassKg) * 100 : 0,
    stages: ordered,
  };
}

/**
 * Compare a 1-tank single-stage rocket against the authentic 3-stage Apollo 11 Saturn V
 * using the same payload mass and total propellant load.
 */
export function compareSingleTankVsSaturnV(
  overrides?: Partial<SingleStageInput>
): StagingComparisonResult {
  const multiStage = computeMultiStageMetrics(
    APOLLO_SATURN_V_STAGES,
    overrides?.payloadKg ?? APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG,
    overrides?.targetDeltaVMps ?? APOLLO_EOI_TLI_BUDGET_MPS
  );

  // Same total propellant (~2,713.7 t) & Saturn V average structural fraction (~6.6%) in one giant tank
  const defaultStructuralFraction =
    multiStage.totalDryStructureKg /
    (multiStage.totalDryStructureKg + multiStage.totalPropellantKg);

  const singleStage = computeSingleStageMetrics({
    payloadKg: overrides?.payloadKg ?? APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG,
    structuralFraction: overrides?.structuralFraction ?? defaultStructuralFraction,
    propellantKg: overrides?.propellantKg ?? multiStage.totalPropellantKg,
    ispSec: overrides?.ispSec ?? 340,
    targetDeltaVMps: overrides?.targetDeltaVMps ?? APOLLO_EOI_TLI_BUDGET_MPS,
  });

  const deltaAdvantageMps = multiStage.totalDeltaVMps - singleStage.deltaVMps;
  const summary = singleStage.singleStagePossible
    ? `3-stage Saturn V gains +${Math.round(deltaAdvantageMps)} m/s over a single tank with identical fuel and saves ${Math.round((singleStage.requiredSingleStageMassKg - multiStage.liftoffMassKg) / 1000).toLocaleString("en-US")} t.`
    : `Dropping empty stages turns an impossible ∞-mass single tank into a real ${Math.round(multiStage.liftoffMassKg / 1000).toLocaleString("en-US")} t Saturn V delivering ${Math.round(multiStage.totalDeltaVMps)} m/s!`;

  return {
    singleStage,
    multiStage,
    targetDeltaVMps: singleStage.targetDeltaVMps,
    summary,
  };
}

/**
 * Extract the live active propulsion stage's mass, propellant, Isp, and remaining Δv
 * from an `ObservatorySnapshot` to populate the lab's "Sync from Live Sim" action.
 */
export function extractLiveRocketParams(
  snapshot: ObservatorySnapshot | null
): LiveRocketSyncParams {
  if (!snapshot) {
    const s1c = SATURN_V_STAGES[0];
    const burnoutMassKg = SATURN_V_LIFTOFF_MASS_KG - s1c.propellantMassKg;
    const remDv = s1c.ispVacSec * STANDARD_G0 * Math.log(SATURN_V_LIFTOFF_MASS_KG / burnoutMassKg);
    return {
      stageLabel: "S-IC Stage 1 (Pad 39A)",
      engineLabel: "S-IC · 5×F-1",
      payloadKg: burnoutMassKg - s1c.dryMassKg,
      propellantKg: s1c.propellantMassKg,
      structuralFraction: s1c.dryMassKg / (s1c.dryMassKg + s1c.propellantMassKg),
      ispSec: s1c.ispVacSec,
      remainingDeltaVMps: remDv,
      totalMassKg: SATURN_V_LIFTOFF_MASS_KG,
      burnoutMassKg,
    };
  }

  const stats = computeOrbitalFlightStats(
    snapshot.vehicle,
    snapshot.klumpp.targetPosEnuM,
    snapshot.stage.frame,
    snapshot.launch ?? null,
    snapshot.cislunar ?? null,
    snapshot.phase,
    snapshot.ascent ?? null,
    snapshot.reentry ?? null
  );

  const totalMassKg = Math.max(
    1,
    safeFinite(snapshot.vehicle.mass.totalMassKg, CM_REENTRY_SPEC.cmEntryTotalMassKg)
  );
  const propKg = Math.max(0, safeFinite(stats.propulsion.propellantKg, 0));
  const burnoutMassKg = Math.max(1, totalMassKg - propKg);
  const ispSec = Math.max(50, safeFinite(stats.propulsion.ispSec, 311));

  // Match `orbitalStats.ts` active-stage precedence (reentry -> ascent -> cislunar -> launch)
  let stageDryMassKg = Math.max(100, burnoutMassKg * 0.25);
  if (snapshot.reentry) {
    stageDryMassKg = snapshot.reentry.smJettisoned
      ? CM_REENTRY_SPEC.cmEntryDryMassKg * 0.2
      : CSM_SPEC.smDryMassKg;
  } else if (snapshot.ascent) {
    stageDryMassKg = LM_ASCENT_SPEC.dryMassKg * 0.5;
  } else if (snapshot.cislunar) {
    stageDryMassKg =
      snapshot.cislunar.stackConfig === "SIVB_STACK"
        ? SATURN_V_STAGES[2].dryMassKg
        : CSM_SPEC.smDryMassKg;
  } else if (snapshot.launch) {
    const idx = Math.min(2, Math.max(0, snapshot.launch.activeStage - 1));
    stageDryMassKg = SATURN_V_STAGES[idx].dryMassKg;
  }

  const payloadKg = Math.max(100, burnoutMassKg - stageDryMassKg);
  const initialPropKg = Math.max(propKg, safeFinite(stats.propulsion.propellantInitialKg, 1));
  const structuralFraction = clamp(stageDryMassKg / (stageDryMassKg + initialPropKg), 0.03, 0.5);

  return {
    stageLabel: snapshot.stage.label,
    engineLabel: stats.propulsion.engineLabel,
    payloadKg,
    propellantKg: propKg,
    structuralFraction,
    ispSec,
    remainingDeltaVMps: Math.max(0, safeFinite(stats.propulsion.remainingDeltaVMps, 0)),
    totalMassKg,
    burnoutMassKg,
  };
}
