import { describe, expect, it } from "vitest";
import { ApolloCrew } from "./apolloCrew";
import { ALARM_REACTION_SEC, LANDING_CONFIRM_SEC } from "./automatedCrew";
import { APOLLO11_PROCEDURES, LAUNCH_PROCEDURES } from "./procedures";

describe("ApolloCrew", () => {
  it("resets shared crew state and callouts in resetAll", () => {
    const nowSec = 1_000;
    const crew = new ApolloCrew(() => nowSec);

    crew.dockingPilot.takeOver(nowSec, "LOOSE");
    expect(crew.dockingPilot.flying).toBe(true);
    crew.flight.markInjectionKeyed();
    crew.flight.resetEntryPrep("P62");
    crew.triggerContinuousCallout("TLI_GO", 100, 100);
    crew.triggerReturnCallout("ENTRY_INTERFACE", 200, 200);
    crew.cislunar.scheduleProcedure({ id: "future", missionTimeSec: 5_000, keys: ["VERB"] });
    crew.return.scheduleProcedure({ id: "ret-future", missionTimeSec: 5_000, keys: ["NOUN"] });

    crew.resetAll();

    expect(crew.dockingPilot.flying).toBe(false);
    expect(crew.flight.isInjectionKeyed).toBe(false);
    expect(crew.flight.entryStep).toBe("PLATFORM");
    expect(crew.activeContinuousCallout).toBeNull();
    expect(crew.returnActiveCallout).toBeNull();

    // Passing missionTimeSec also clears dynamically scheduled procedures
    crew.resetAll(2_000);
    expect(crew.stepCislunar({ missionTimeSec: 5_001, progLampLit: false })).toEqual([]);
    expect(crew.stepReturn({ missionTimeSec: 5_001, progLampLit: false })).toEqual([]);
  });

  it("resets individual legs cleanly via resetFor*", () => {
    const crew = new ApolloCrew();
    crew.triggerContinuousCallout("DOI_IGNITION", 500, 500);

    crew.resetForLaunch(10);
    crew.resetForCislunar(200);
    crew.cislunar.scheduleProcedure({ id: "cis-key", missionTimeSec: 205, keys: ["ENTR"] });
    expect(crew.isCislunarTyping(201)).toBe(true);

    crew.resetForDescent(0);
    expect(crew.activeContinuousCallout).toBeNull();

    crew.resetForReturn(400);
    crew.return.scheduleProcedure({ id: "ret-key", missionTimeSec: 405, keys: ["PRO"] });
    expect(crew.isReturnTyping(401)).toBe(true);
    crew.resetForReturn(410);
    expect(crew.isReturnTyping(410)).toBe(false);
  });

  it("resumes AUTO per leg with takeOver for Launch/Descent and resumeDynamic for Cislunar/Return", () => {
    const crew = new ApolloCrew();

    // LAUNCH: takeOver drops procedures earlier than resume time and keeps upcoming ones
    const firstLaunch = LAUNCH_PROCEDURES[0];
    const secondLaunch = LAUNCH_PROCEDURES[1];
    crew.resumeAuto("LAUNCH", firstLaunch.missionTimeSec + 10);
    expect(
      crew.stepLaunch({ missionTimeSec: firstLaunch.missionTimeSec + 10, progLampLit: false })
    ).toEqual([]);
    expect(
      crew.stepLaunch({ missionTimeSec: secondLaunch.missionTimeSec, progLampLit: false })
    ).toEqual([{ type: "DSKY_KEY", key: secondLaunch.keys[0] }]);

    // DESCENT: takeOver keeps upcoming static procedures and drops past ones
    const descentProc = APOLLO11_PROCEDURES[0];
    crew.resumeAuto("DESCENT", descentProc.missionTimeSec - 1);
    expect(
      crew.stepDescent({ missionTimeSec: descentProc.missionTimeSec, progLampLit: false })
    ).toEqual([{ type: "DSKY_KEY", key: descentProc.keys[0] }]);
    crew.resumeAuto("DESCENT", descentProc.missionTimeSec + 1);
    expect(
      crew.stepDescent({ missionTimeSec: descentProc.missionTimeSec + 2, progLampLit: false })
    ).toEqual([]);

    // CISLUNAR: resumeDynamic preserves upcoming dynamic procedures and discards past ones
    crew.resetForCislunar(0);
    crew.cislunar.scheduleProcedure({ id: "past", missionTimeSec: 100, keys: ["1"] });
    crew.cislunar.scheduleProcedure({ id: "future", missionTimeSec: 300, keys: ["2"] });
    crew.resumeAuto("CISLUNAR", 200);
    expect(crew.stepCislunar({ missionTimeSec: 250, progLampLit: false })).toEqual([]);
    expect(crew.stepCislunar({ missionTimeSec: 300, progLampLit: false })).toEqual([
      { type: "DSKY_KEY", key: "2" },
    ]);

    // RETURN: resumeDynamic preserves upcoming dynamic procedures and discards past ones
    crew.resetForReturn(0);
    crew.return.scheduleProcedure({ id: "ret-past", missionTimeSec: 100, keys: ["3"] });
    crew.return.scheduleProcedure({ id: "ret-future", missionTimeSec: 300, keys: ["4"] });
    crew.resumeAuto("RETURN", 200);
    expect(crew.stepReturn({ missionTimeSec: 250, progLampLit: false })).toEqual([]);
    expect(crew.stepReturn({ missionTimeSec: 300, progLampLit: false })).toEqual([
      { type: "DSKY_KEY", key: "4" },
    ]);

    // ASCENT: handled by AscentLeg, so resumeAuto is a safe no-op
    expect(() => crew.resumeAuto("ASCENT", 500)).not.toThrow();
  });

  describe("checkAutoResumeAlignment", () => {
    const crew = new ApolloCrew();

    it("returns null when aligned on program and attitude rate", () => {
      expect(crew.checkAutoResumeAlignment([30, 40], 40, 2.5)).toBeNull();
      expect(crew.checkAutoResumeAlignment([0, 15], 0, 10.0)).toBeNull();
      expect(crew.checkAutoResumeAlignment(null, 99, 9.9)).toBeNull();
    });

    it("reports program mismatch with the exact event detail", () => {
      expect(crew.checkAutoResumeAlignment([30, 40], 0, 1.2)).toEqual({
        outOfAlignment: true,
        detail:
          "Resumed AUTO from MANUAL with computer shows P00 (expected P30/P40). Continuing forward script from current mission time.",
      });
    });

    it("reports excessive attitude rate with the exact event detail", () => {
      expect(crew.checkAutoResumeAlignment([63, 64], 63, 12.54)).toEqual({
        outOfAlignment: true,
        detail:
          "Resumed AUTO from MANUAL with attitude rate 12.5 deg/s. Continuing forward script from current mission time.",
      });
    });

    it("reports both program mismatch and excessive attitude rate together", () => {
      expect(crew.checkAutoResumeAlignment([11], 0, 18.3)).toEqual({
        outOfAlignment: true,
        detail:
          "Resumed AUTO from MANUAL with computer shows P00 (expected P11) and attitude rate 18.3 deg/s. Continuing forward script from current mission time.",
      });
    });
  });

  it("emits actions from stepLaunch, stepCislunar, stepDescent, stepReturn, and stepDocking", () => {
    let cislunarNowSec = 10_000;
    const crew = new ApolloCrew(() => cislunarNowSec);

    // Launch alarm reaction via PROG lamp
    crew.resetForLaunch(100);
    expect(crew.stepLaunch({ missionTimeSec: 100, progLampLit: true })).toEqual([]);
    expect(
      crew.stepLaunch({ missionTimeSec: 100 + ALARM_REACTION_SEC + 0.01, progLampLit: true })
    ).toEqual([{ type: "DSKY_KEY", key: "KEY_REL" }]);

    // Descent landing confirmation selects P68 after LANDING_CONFIRM_SEC
    crew.resetForDescent(1_000);
    expect(
      crew.stepDescent({ missionTimeSec: 1_000, progLampLit: false, onSurface: true })
    ).toEqual([]);
    expect(
      crew.stepDescent({
        missionTimeSec: 1_000 + LANDING_CONFIRM_SEC,
        progLampLit: false,
        onSurface: true,
      })
    ).toEqual([{ type: "DSKY_KEY", key: "VERB" }]);

    // Return scheduled action emission (SEPARATE_SM)
    crew.resetForReturn(500_000);
    crew.return.scheduleProcedure({
      id: "sep",
      missionTimeSec: 500_010,
      keys: [],
      action: "SEPARATE_SM",
    });
    expect(crew.stepReturn({ missionTimeSec: 500_010, progLampLit: false })).toEqual([
      { type: "SEPARATE_SM" },
    ]);

    // DockingPilot uses getCislunarTimeSec to schedule P20 onto cislunar keyboard and fires sep switch
    crew.resetForCislunar(cislunarNowSec);
    crew.dockingPilot.takeOver(cislunarNowSec, "ON_SATURN");
    cislunarNowSec = 10_015;
    expect(
      crew.stepDocking({ missionTimeSec: cislunarNowSec, sight: null, captured: false })
    ).toEqual([]);
    expect(crew.isCislunarTyping(cislunarNowSec)).toBe(true);
    expect(crew.stepCislunar({ missionTimeSec: cislunarNowSec, progLampLit: false })).toEqual([
      { type: "DSKY_KEY", key: "VERB" },
    ]);

    cislunarNowSec = 10_030;
    expect(
      crew.stepDocking({ missionTimeSec: cislunarNowSec, sight: null, captured: false })
    ).toEqual([]);
    cislunarNowSec = 10_031;
    expect(
      crew.stepDocking({ missionTimeSec: cislunarNowSec, sight: null, captured: false })
    ).toEqual([{ type: "OPERATE_SWITCH", switch: "CSM_LV_SEP" }]);
  });

  it("triggers and clears continuous and return crew callouts", () => {
    const crew = new ApolloCrew();

    const cont = crew.triggerContinuousCallout("LM_UNDOCKING", 360_000, 360_000);
    expect(cont.id).toBe("cont-lm_undocking");
    expect(cont.getLabel).toBe("100:00:00");
    expect(crew.activeContinuousCallout).toBe(cont);

    const ret = crew.triggerReturnCallout("SPLASHDOWN", 703_115, 703_115);
    expect(ret.id).toBe("reentry-splashdown");
    expect(ret.getLabel).toBe("195:18:35");
    expect(crew.returnActiveCallout).toBe(ret);

    crew.clearReturnCallout();
    expect(crew.returnActiveCallout).toBeNull();
  });
});
