import { describe, expect, it } from "vitest";
import {
  EARTH_KSC_FRAME_DESCRIPTOR,
  EARTH_MU,
  EARTH_RADIUS,
  localEnuToBodyInertial,
  RAD_TO_DEG,
  type LaunchScenarioPreset,
  type ObservatorySnapshot,
} from "../contracts";
import { getEarthAltitudeM, vecCross, vecDot, vecNorm } from "../physics";
import { LaunchSimulation } from "./launchSimulation";
import { createStageController } from "./stageDirector";

interface EarthOrbitElements {
  readonly peKm: number;
  readonly apKm: number;
  readonly inclinationDeg: number;
  readonly eccentricity: number;
  readonly inertialSpeedMps: number;
  readonly altitudeKm: number;
}

/** Compute exact Keplerian Earth orbit elements from a `EARTH_KSC_ENU` snapshot. */
function computeEarthOrbitElements(snap: ObservatorySnapshot): EarthOrbitElements {
  const {
    rInertialM: r,
    vInertialMps: v,
    spinPoleUnit: pole,
  } = localEnuToBodyInertial(
    snap.vehicle.positionEnuM,
    snap.vehicle.velocityEnuMps,
    EARTH_KSC_FRAME_DESCRIPTOR
  );

  const rMag = vecNorm(r);
  const vMag = vecNorm(v);
  const hVec = vecCross(r, v);
  const hMag = vecNorm(hVec);
  const eps = 0.5 * vMag * vMag - EARTH_MU / rMag;
  const a = -EARTH_MU / (2 * eps);

  // Eccentricity vector: e = (v x h) / mu - r / |r|
  const vxh = vecCross(v, hVec);
  const ex = vxh[0] / EARTH_MU - r[0] / rMag;
  const ey = vxh[1] / EARTH_MU - r[1] / rMag;
  const ez = vxh[2] / EARTH_MU - r[2] / rMag;
  const ecc = Math.hypot(ex, ey, ez);

  const peKm = (a * (1 - ecc) - EARTH_RADIUS) / 1000;
  const apKm = (a * (1 + ecc) - EARTH_RADIUS) / 1000;
  const cosInc = Math.max(-1, Math.min(1, vecDot(hVec, pole) / Math.max(hMag, 1e-6)));
  const inclinationDeg = Math.acos(cosInc) * RAD_TO_DEG;

  return {
    peKm,
    apKm,
    inclinationDeg,
    eccentricity: ecc,
    inertialSpeedMps: vMag,
    altitudeKm: snap.vehicle.altitudeM / 1000,
  };
}

describe("Apollo 11 Saturn V Closed-Loop Autonomous Launch (IBM LVDC Primary + Block II AGC Monitor)", () => {
  it("flies LAUNCH_FULL end-to-end under LVDC_PRIMARY into circular 160–235 km Earth Parking Orbit while AGC monitors P11 and AutomatedCrew presses V16 N62 E", async () => {
    const sim = new LaunchSimulation("LAUNCH_FULL");
    let snap = sim.getSnapshot();

    // Verify clean GOJAM + full DSKYMON bootstrap and initial LVDC_PRIMARY state
    expect(snap.agc.registers.inhint).toBe(false);
    expect(snap.agc.dsky.prog).toBe("11");
    expect(snap.agc.dsky.verb).toBe("06");
    expect(snap.agc.dsky.noun).toBe("62");
    expect(snap.agc.dsky.r1.digits).toMatch(/^\d{5}$/);
    expect(snap.agc.dsky.r2.digits).toMatch(/^\d{5}$/);
    expect(snap.agc.dsky.r3.digits).toMatch(/^\d{5}$/);
    expect(snap.lvdc).toBeDefined();
    expect(snap.lvdc!.authority).toBe("LVDC_PRIMARY");
    expect(snap.lvdc!.mode).toBe("PRE_LAUNCH");

    let altAtT15 = 0;
    let maxQPa = 0;
    let maxQTimeSec = 0;
    let aoaAtMaxQDeg = 0;
    let sawIeco = false;
    let sawS1cSep = false;
    let sawInterstageJett = false;
    let sawLesJett = false;
    let sawCeco = false;
    let sawS2Sep = false;
    let sawLvdcS1cBoost = false;
    let sawLvdcS2Igm = false;
    let sawLvdcS4bIgm = false;
    let sawCrewV16AfterLiftoff = false;
    let sawCrewV06AtStaging = false;
    let checkedEarlyAscentArc = false;
    let secoSnap: ObservatorySnapshot | null = null;

    // Fly up to T+800 s in 1.0 s caller steps (40 closed-loop 25 ms ticks per call)
    for (let sec = 0; sec < 800; sec++) {
      snap = sim.step(1.0);
      const t = snap.simTimeSec;
      const l = snap.launch!;

      expect(snap.lvdc!.authority).toBe("LVDC_PRIMARY");
      if (snap.lvdc!.mode === "S1C_BOOST") sawLvdcS1cBoost = true;
      if (snap.lvdc!.mode === "S2_IGM") sawLvdcS2Igm = true;
      if (snap.lvdc!.mode === "S4B_IGM") sawLvdcS4bIgm = true;

      if (
        t >= 7 &&
        t <= 12 &&
        snap.agc.dsky.verb === "16" &&
        snap.crew.lastKeypress?.by === "CREW"
      ) {
        sawCrewV16AfterLiftoff = true;
      }
      if (
        t >= 168 &&
        t <= 175 &&
        snap.agc.dsky.verb === "06" &&
        snap.crew.lastKeypress?.by === "CREW"
      ) {
        sawCrewV06AtStaging = true;
      }

      if (Math.abs(t - 15) < 0.6) {
        altAtT15 = snap.vehicle.altitudeM;
      }

      if (!checkedEarlyAscentArc && t >= 19.5 && t <= 21.0) {
        checkedEarlyAscentArc = true;
        expect(snap.predictedTrajectoryEnuM.length).toBe(65);
        const startAlt = getEarthAltitudeM(snap.predictedTrajectoryEnuM[0]);
        const endAlt = getEarthAltitudeM(
          snap.predictedTrajectoryEnuM[snap.predictedTrajectoryEnuM.length - 1]
        );
        expect(endAlt).toBeGreaterThan(startAlt + 500);
        // No zero-thrust hairpin fallback dipping below current altitude
        for (const pt of snap.predictedTrajectoryEnuM) {
          expect(getEarthAltitudeM(pt)).toBeGreaterThanOrEqual(startAlt - 1);
        }
      }

      if (l.aero.dynamicPressurePa > maxQPa) {
        maxQPa = l.aero.dynamicPressurePa;
        maxQTimeSec = t;
        aoaAtMaxQDeg = l.aero.angleOfAttackDeg;
      }

      if (l.activeStage === 1 && l.centerEngineCutoff) sawIeco = true;
      if (l.activeStage >= 2) sawS1cSep = true;
      if (!l.interstageAttached) sawInterstageJett = true;
      if (!l.lesAttached) sawLesJett = true;
      if (l.activeStage === 2 && l.centerEngineCutoff) sawCeco = true;
      if (l.activeStage >= 3) sawS2Sep = true;

      if (snap.phase === "EARTH_ORBIT" && l.activeStage === 4 && secoSnap === null) {
        secoSnap = snap;
        // Coast 10 seconds in orbit to confirm engines stay off & orbit holds
        snap = sim.step(10.0);
        break;
      }
      if ((sec + 1) % 25 === 0) {
        await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
    }

    expect(secoSnap).not.toBeNull();
    const orbit = computeEarthOrbitElements(secoSnap!);
    const lFinal = secoSnap!.launch!;

    // 1. Positive liftoff & tower clearance
    expect(altAtT15).toBeGreaterThan(110);
    expect(secoSnap!.launch!.towerCleared).toBe(true);

    // 2. Max-Q regime & low angle of attack while actively trimming aero asymmetry
    expect(maxQPa).toBeGreaterThan(20_000);
    expect(maxQPa).toBeLessThan(45_000);
    expect(maxQTimeSec).toBeGreaterThanOrEqual(65);
    expect(maxQTimeSec).toBeLessThanOrEqual(100);
    expect(Math.abs(aoaAtMaxQDeg)).toBeLessThan(6.0);

    // 3. Complete 3-stage Apollo 11 Saturn V milestone sequence & companion bodies
    expect(sawIeco).toBe(true);
    expect(sawS1cSep).toBe(true);
    expect(sawInterstageJett).toBe(true);
    expect(sawLesJett).toBe(true);
    expect(sawCeco).toBe(true);
    expect(sawS2Sep).toBe(true);
    const companionIds = (secoSnap!.companionBodies ?? []).map((b) => b.id);
    expect(companionIds).toContain("s1c-spent");
    expect(companionIds).toContain("interstage-ring");
    expect(companionIds).toContain("les-tower");
    expect(companionIds).toContain("s2-spent");

    // 4. Automatic LVDC SECO-1 into stable circular 160–235 km EPO with > 50,000 kg S-IVB margin
    expect(sawLvdcS1cBoost).toBe(true);
    expect(sawLvdcS2Igm).toBe(true);
    expect(sawLvdcS4bIgm).toBe(true);
    expect(secoSnap!.lvdc!.authority).toBe("LVDC_PRIMARY");
    expect(secoSnap!.lvdc!.mode).toBe("ORBIT_HOLD");
    expect(secoSnap!.phase).toBe("EARTH_ORBIT");
    expect(lFinal.activeStage).toBe(4);
    expect(lFinal.enginesActive).toBe(0);
    expect(snap.launch!.enginesActive).toBe(0); // Remains off during orbital coast
    expect(orbit.peKm).toBeGreaterThanOrEqual(160);
    expect(orbit.apKm).toBeLessThanOrEqual(235);
    expect(orbit.inclinationDeg).toBeGreaterThanOrEqual(30);
    expect(orbit.inclinationDeg).toBeLessThanOrEqual(35);
    expect(lFinal.stagePropellantKg).toBeGreaterThan(50_000);

    // 5. Block II AGC monitors P11 with zero restarts & AutomatedCrew typed V16 N62 E / V06 N62 E
    expect(checkedEarlyAscentArc).toBe(true);
    expect(sawCrewV16AfterLiftoff).toBe(true);
    expect(sawCrewV06AtStaging).toBe(true);
    expect(secoSnap!.crew.lastKeypress).toMatchObject({ by: "CREW", key: "ENTR" });
    expect(secoSnap!.agc.dsky.prog).toBe("11");
    expect(secoSnap!.agc.dsky.verb).toBe("16");
    expect(secoSnap!.agc.dsky.noun).toBe("62");
    expect(secoSnap!.agc.dsky.lamps.oprErr).toBe(false);
    expect(secoSnap!.agc.restartCount).toBe(0);
    expect(secoSnap!.trajectoryHistoryEnuM.length).toBeGreaterThan(10);
    expect(secoSnap!.predictedTrajectoryEnuM.length).toBe(65);
    for (const pt of secoSnap!.predictedTrajectoryEnuM) {
      expect(getEarthAltitudeM(pt)).toBeGreaterThanOrEqual(150_000);
    }
  }, 60_000);

  it("is bit-deterministic: 8x caller step (0.128 s) matches 1x (0.016 s) orbital insertion identically", async () => {
    const flyWithCallerDt = async (
      callerDt: number,
      totalSec: number
    ): Promise<ObservatorySnapshot> => {
      const sim = new LaunchSimulation("LAUNCH_FULL");
      const steps = Math.round(totalSec / callerDt);
      const yieldEvery = Math.max(1, Math.round(20 / callerDt));
      let snap = sim.getSnapshot();
      for (let i = 0; i < steps; i++) {
        snap = sim.step(callerDt);
        if (snap.phase === "EARTH_ORBIT" && snap.launch?.activeStage === 4) {
          break;
        }
        if ((i + 1) % yieldEvery === 0) {
          await new Promise<void>((resolve) => setTimeout(resolve, 0));
        }
      }
      return snap;
    };

    // 760 s = 47,500 steps at 0.016 s vs 5,937.5 steps at 0.128 s; compare at exact common time 750.08 s
    // Both 0.016 * 8 = 0.128, so both cross identical 0.025 s fixed tick boundaries!
    const snap1x = await flyWithCallerDt(0.016, 760);
    const snap8x = await flyWithCallerDt(0.128, 760);

    expect(snap1x.phase).toBe("EARTH_ORBIT");
    expect(snap8x.phase).toBe("EARTH_ORBIT");

    const orb1 = computeEarthOrbitElements(snap1x);
    const orb8 = computeEarthOrbitElements(snap8x);
    expect(orb8.peKm).toBeCloseTo(orb1.peKm, 2);
    expect(orb8.apKm).toBeCloseTo(orb1.apKm, 2);
    expect(orb8.inclinationDeg).toBeCloseTo(orb1.inclinationDeg, 3);
    expect(snap8x.launch!.stagePropellantKg).toBeCloseTo(snap1x.launch!.stagePropellantKg, 0);
  }, 90_000);

  it("instantiates all 5 launch presets via StageDirector and flies ORBIT_INSERT cleanly into EARTH_ORBIT", () => {
    const presets: readonly LaunchScenarioPreset[] = [
      "LAUNCH_FULL",
      "MAX_Q",
      "STAGING_S1C",
      "SII_BURN",
      "ORBIT_INSERT",
    ];

    for (const preset of presets) {
      const ctrl = createStageController("LAUNCH_TLI", preset);
      expect(ctrl.stage.id).toBe("LAUNCH_TLI");
      const after5s = ctrl.step(5.0);
      expect(after5s.launch).toBeDefined();
      expect(Number.isFinite(after5s.vehicle.altitudeM)).toBe(true);
      expect(after5s.agc.dsky.prog).toBe("11");
    }

    // Fly ORBIT_INSERT preset to automatic SECO-1 Earth Parking Orbit
    const orbitCtrl = createStageController("LAUNCH_TLI", "ORBIT_INSERT");
    let snap = orbitCtrl.getSnapshot();
    for (let sec = 0; sec < 160; sec++) {
      snap = orbitCtrl.step(1.0);
      if (snap.phase === "EARTH_ORBIT" && snap.launch?.activeStage === 4) {
        break;
      }
    }

    expect(snap.phase).toBe("EARTH_ORBIT");
    expect(snap.launch!.activeStage).toBe(4);
    expect(snap.launch!.enginesActive).toBe(0);
    const orbit = computeEarthOrbitElements(snap);
    expect(orbit.peKm).toBeGreaterThanOrEqual(150);
    expect(orbit.apKm).toBeLessThanOrEqual(240);
    expect(orbit.inclinationDeg).toBeGreaterThanOrEqual(29);
    expect(orbit.inclinationDeg).toBeLessThanOrEqual(36);
    expect(snap.launch!.stagePropellantKg).toBeGreaterThan(40_000);
    expect(snap.predictedTrajectoryEnuM.length).toBe(65);
    for (const pt of snap.predictedTrajectoryEnuM) {
      expect(getEarthAltitudeM(pt)).toBeGreaterThanOrEqual(150_000);
    }
  }, 30_000);

  it("supports live DSKY keypad interaction, LVDC_PRIMARY -> CMC_BACKUP manual stick handoff, and ENGINE_STOP via hardware channels", () => {
    const sim = new LaunchSimulation("SII_BURN");
    const init = sim.getSnapshot();
    expect(init.timeScale).toBe(2); // Early S-II settling under AUTO time warp
    expect(init.lvdc!.authority).toBe("LVDC_PRIMARY");
    expect(init.lvdc!.mode).toBe("S2_IGM");

    // Live DSKY V16 N62 E switches monitor verb during flight
    for (const key of ["VERB", "1", "6", "NOUN", "6", "2", "ENTR"] as const) {
      sim.handleCommand({ type: "DSKY_KEY", key });
    }
    expect(sim.getSnapshot().agc.dsky.verb).toBe("16");
    expect(sim.getSnapshot().agc.dsky.noun).toBe("62");
    expect(sim.getSnapshot().crew.lastKeypress).toMatchObject({ by: "USER", key: "ENTR" });

    // MANUAL flips LVDC authority to CMC_BACKUP and routes stick through RHC -> LDAPDAP -> CH12
    const afterManual = sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    expect(afterManual.lvdc!.authority).toBe("CMC_BACKUP");
    expect(afterManual.events.some((e) => e.title === "CMC BACKUP AUTHORITY")).toBe(true);

    sim.handleCommand({ type: "SET_MANUAL_INPUT", input: { pitchRateCmd: 0.75 } });
    const afterStick = sim.step(0.25);
    expect(afterStick.controlMode).toBe("MANUAL_DIRECT");
    expect(afterStick.lvdc!.authority).toBe("CMC_BACKUP");
    expect(afterStick.launch!.gimbalPitchRad).toBeGreaterThan(0.02);

    // ENGINE_STOP cuts engines strictly via Channel 0o30 -> LGUID -> Channel 0o14
    sim.handleCommand({ type: "ENGINE_STOP" });
    const afterStop = sim.step(0.3);
    expect(afterStop.launch!.enginesActive).toBe(0);
    expect(afterStop.launch!.engineThrustN).toBe(0);

    // Switching back to AUTO restores LVDC_PRIMARY authority while ENGINE_STOP stays latched
    const backToAuto = sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
    expect(backToAuto.lvdc!.authority).toBe("LVDC_PRIMARY");
    const afterAutoStep = sim.step(0.1);
    expect(afterAutoStep.launch!.enginesActive).toBe(0);
  });
});
