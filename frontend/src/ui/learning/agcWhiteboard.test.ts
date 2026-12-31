import { describe, expect, it } from "vitest";
import { createStageController } from "../../sim/stageDirector";
import { DEFAULT_PERTURBATIONS } from "../../contracts";
import {
  AGC_CORE_SETS_MAX,
  AGC_EXEC_PRESET_1202,
  AGC_EXEC_PRESET_NOMINAL_P63,
  AGC_EXEC_SLIDER_BOUNDS,
  AGC_VAC_SLOTS_MAX,
  DAP_PHASE_SLIDER_BOUNDS,
  DAP_TIGHT_DEADBAND_DEG,
  DAP_WIDE_DEADBAND_DEG,
  computeDapSwitchBoundaryDeg,
  evaluateAgcExecLoad,
  evaluateDapPhasePlane,
  extractLiveAgcLabParams,
} from "./agcExecLab";
describe("Module 02 AGC Executive & DAP Phase-Plane Mini-Lab Engine", () => {
  it("keeps Nominal P63 below alarm thresholds with all jobs running and uses 8 Core Sets max", () => {
    expect(AGC_CORE_SETS_MAX).toBe(8);
    const res = evaluateAgcExecLoad(AGC_EXEC_PRESET_NOMINAL_P63);
    expect(res.alarmCode).toBe("NONE");
    expect(res.bailoutTriggered).toBe(false);
    expect(res.coreSetsUsed).toBeLessThanOrEqual(AGC_CORE_SETS_MAX);
    expect(res.vacUsed).toBeLessThanOrEqual(AGC_VAC_SLOTS_MAX);
    expect(res.jobs.every((job) => job.status === "RUNNING")).toBe(true);
  });

  it("triggers Alarm 1202 on Apollo 11 RR SLEW preset while preserving priority guidance & DAP jobs", () => {
    const res = evaluateAgcExecLoad(AGC_EXEC_PRESET_1202);
    expect(res.totalLoadPct).toBe(105);
    expect(res.alarmCode).toBe("1202");
    expect(res.alarmLabel).toBe("1202 EXEC OVERFLOW");
    expect(res.coreSetsUsed).toBeGreaterThan(AGC_CORE_SETS_MAX);
    expect(res.bailoutTriggered).toBe(true);
    expect(res.postRestartLoadPct).toBe(85);

    const criticalJobs = res.jobs.filter((job) => job.critical);
    const lowPrioJobs = res.jobs.filter((job) => !job.critical);
    expect(criticalJobs.length).toBeGreaterThanOrEqual(3);
    expect(lowPrioJobs.length).toBeGreaterThanOrEqual(2);
    expect(criticalJobs.every((job) => job.status === "SURVIVES RESTART")).toBe(true);
    expect(lowPrioJobs.every((job) => job.status === "SHED TO RECOVER")).toBe(true);
  });

  it("triggers Alarm 1201 VAC OVERFLOW when heavy guidance saturates 5 VACs before Core Sets overflow", () => {
    const res = evaluateAgcExecLoad({
      rrSlewStealPct: 0,
      guidanceRadarPct: 80,
      backgroundDisplayPct: 5,
    });
    expect(res.alarmCode).toBe("1201");
    expect(res.alarmLabel).toBe("1201 VAC OVERFLOW");
    expect(res.vacUsed).toBe(AGC_VAC_SLOTS_MAX);
    expect(res.coreSetsUsed).toBeLessThanOrEqual(AGC_CORE_SETS_MAX);
    expect(res.bailoutTriggered).toBe(true);
  });

  it("reports CONTINUOUS OVERLOAD (ABORT RISK) when post-BAILOUT load stays >= 100%", () => {
    const res = evaluateAgcExecLoad({
      rrSlewStealPct: 25,
      guidanceRadarPct: 80,
      backgroundDisplayPct: 10,
    });
    expect(res.alarmCode).toBe("1202");
    expect(res.postRestartLoadPct).toBe(105);
    expect(res.verdictTitle).toContain("CONTINUOUS OVERLOAD (ABORT RISK");
    expect(res.verdictTitle).not.toContain("GO TO LAND");
  });

  it("evaluates DAP phase-plane switching curves accurately for tight vs wide deadbands", () => {
    // At rate = 0, upper = +d, lower = -d
    expect(computeDapSwitchBoundaryDeg(0, DAP_TIGHT_DEADBAND_DEG, 1)).toBeCloseTo(0.3, 6);
    expect(computeDapSwitchBoundaryDeg(0, DAP_TIGHT_DEADBAND_DEG, -1)).toBeCloseTo(-0.3, 6);
    expect(computeDapSwitchBoundaryDeg(2, 0.3, 1, 0.5, 0.05)).toBeCloseTo(1.5, 6);

    // e = +2.0°, rate = 0: fires +JET in tight (0.3°), coasts in wide (5.0°)
    const tightRes = evaluateDapPhasePlane({
      angleErrorDeg: 2.0,
      rateErrorDegPerSec: 0,
      wideDeadband: false,
    });
    expect(tightRes.deadbandDeg).toBe(DAP_TIGHT_DEADBAND_DEG);
    expect(tightRes.firing).toBe(1);
    expect(tightRes.verdict).toBe("+JET");

    const wideRes = evaluateDapPhasePlane({
      angleErrorDeg: 2.0,
      rateErrorDegPerSec: 0,
      wideDeadband: true,
    });
    expect(wideRes.deadbandDeg).toBe(DAP_WIDE_DEADBAND_DEG);
    expect(wideRes.firing).toBe(0);
    expect(wideRes.verdict).toBe("COAST DEADBAND");

    // Negative excursion below lower curve fires -JET
    const negRes = evaluateDapPhasePlane({
      angleErrorDeg: -6.5,
      rateErrorDegPerSec: 0,
      wideDeadband: true,
    });
    expect(negRes.firing).toBe(-1);
    expect(negRes.verdict).toBe("-JET");
    expect(negRes.upperCurve.length).toBeGreaterThan(10);
    expect(negRes.lowerCurve.length).toBeGreaterThan(10);
  });

  it("clamps extractLiveAgcLabParams safely to slider bounds on extreme or null snapshots", () => {
    const nullParams = extractLiveAgcLabParams(null);
    expect(nullParams.exec.rrSlewStealPct).toBe(0);
    expect(nullParams.dap.angleErrorDeg).toBe(0);

    const snapshot = createStageController("POWERED_DESCENT").getSnapshot();
    const extremeSnap: typeof snapshot = {
      ...snapshot,
      perturbations: { ...DEFAULT_PERTURBATIONS, rrSlewAlarm1202: true },
      agc: { ...snapshot.agc, execLoadPct: 999 },
      dap: {
        ...snapshot.dap,
        wideDeadband: true,
        pitch: {
          ...snapshot.dap.pitch,
          current: { angleErrorDeg: 85, rateErrorDegPerSec: -42, firing: 1 },
        },
      },
    };
    const clamped = extractLiveAgcLabParams(extremeSnap);
    expect(clamped.exec.rrSlewStealPct).toBeGreaterThanOrEqual(
      AGC_EXEC_SLIDER_BOUNDS.rrSlewStealPct.min
    );
    expect(clamped.exec.rrSlewStealPct).toBeLessThanOrEqual(
      AGC_EXEC_SLIDER_BOUNDS.rrSlewStealPct.max
    );
    expect(clamped.exec.guidanceRadarPct).toBeLessThanOrEqual(
      AGC_EXEC_SLIDER_BOUNDS.guidanceRadarPct.max
    );
    expect(clamped.exec.backgroundDisplayPct).toBeLessThanOrEqual(
      AGC_EXEC_SLIDER_BOUNDS.backgroundDisplayPct.max
    );
    expect(clamped.dap.angleErrorDeg).toBe(DAP_PHASE_SLIDER_BOUNDS.angleErrorDeg.max);
    expect(clamped.dap.rateErrorDegPerSec).toBe(DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec.min);
    expect(clamped.dap.wideDeadband).toBe(true);
  });
});
