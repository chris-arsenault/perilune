import { describe, expect, it, vi } from "vitest";
import type {
  AscentPad,
  DescentPad,
  DskyKey,
  EntryPad,
  GroundMessage,
  ManeuverPad,
} from "../contracts";
import { AutomatedCrew } from "./automatedCrew";
import {
  AFTER_UPLINK_SEC,
  ASCENT_PAD_LEAD_SEC,
  ASCENT_PAD_LATEST_SEC,
  crewTasks,
  DESCENT_PAD_ENTRY_SEC,
  P61_LEAD_SEC,
  P62_LEAD_SEC,
  PAD_ENTRY_LEAD_SEC,
  PLATFORM_TORQUE_MARGIN_SEC,
  platformTurnSec,
  TLI_PAD_ENTRY_LEAD_SEC,
} from "./crewTimetable";
import { FlightCrew } from "./flightCrew";
import {
  ascentPadKeys,
  entryPadKeys,
  ignitionTimeKeys,
  injectionPadKeys,
  maneuverPadKeys,
  platformTorqueKeys,
  REENTRY_MILESTONE_KEYS,
  SELECT_P00_KEYS,
  SELECT_P62_KEYS,
  SELECT_P63_KEYS,
  START_PTC_KEYS,
  type CrewProcedure,
} from "./procedures";

function spyKeyboard(startSec = 0): {
  keyboard: AutomatedCrew;
  scheduled: CrewProcedure[];
} {
  const keyboard = new AutomatedCrew([]);
  keyboard.resetDynamic(startSec);
  const scheduled: CrewProcedure[] = [];
  const orig = keyboard.scheduleProcedure.bind(keyboard);
  vi.spyOn(keyboard, "scheduleProcedure").mockImplementation((proc) => {
    scheduled.push(proc);
    orig(proc);
  });
  return { keyboard, scheduled };
}

function makeManeuverPad(overrides: Partial<ManeuverPad> = {}): ManeuverPad {
  return {
    kind: "MANEUVER_PAD",
    burn: "LOI1",
    tIgnSec: 270_000,
    deltaVMps: 889.4,
    burnSec: 357.5,
    directionEci: [1, 0, 0],
    gimbalDeg: [12.34, 245.67, 89.01],
    onTarget: true,
    ...overrides,
  };
}

function makeDescentPad(overrides: Partial<DescentPad> = {}): DescentPad {
  return {
    kind: "DESCENT_PAD",
    selectP63Sec: 368_000,
    tIgnSec: 369_000,
    altitudeM: 15_240,
    stateVectorLater: false,
    ...overrides,
  };
}

function makeEntryPad(overrides: Partial<EntryPad> = {}): EntryPad {
  return {
    kind: "ENTRY_PAD",
    tSeparationSec: 701_285,
    gyroTorqueDeg: [10, -20, 5],
    alignment: [1, 0, 0, 0, 1, 0, 0, 0, 1],
    gimbalDeg: [0, 263.3, 315],
    tEntryInterfaceSec: 702_185,
    speedMps: 11_036,
    flightPathDeg: -6.48,
    rangeToGoM: 2_778_000,
    ...overrides,
  };
}

describe("FlightCrew", () => {
  describe("parking orbit TLI P15 keying", () => {
    it("computes lead time and keys TLI P15 exactly once", () => {
      const crew = new FlightCrew();
      const pad = makeManeuverPad({ burn: "TLI", tIgnSec: 10_000 });
      const { keyboard, scheduled } = spyKeyboard(9_000);

      expect(crew.nextParkingOrbitKeySec(9_500, null)).toBeNull();
      expect(crew.nextParkingOrbitKeySec(9_500, pad)).toBe(10_000 - TLI_PAD_ENTRY_LEAD_SEC);
      expect(crew.nextParkingOrbitKeySec(10_000, pad)).toBeNull();

      // Too early
      expect(crew.stepParkingOrbit(10_000 - TLI_PAD_ENTRY_LEAD_SEC - 1, pad, keyboard)).toBe(false);
      expect(scheduled).toHaveLength(0);

      // At lead time
      const tKey = 10_000 - TLI_PAD_ENTRY_LEAD_SEC;
      expect(crew.stepParkingOrbit(tKey, pad, keyboard)).toBe(true);
      expect(crew.isInjectionKeyed).toBe(true);
      expect(scheduled).toEqual([
        { id: "epo-p15", missionTimeSec: tKey, keys: injectionPadKeys(pad) },
      ]);

      // Idempotent afterwards
      expect(crew.nextParkingOrbitKeySec(tKey + 5, pad)).toBeNull();
      expect(crew.stepParkingOrbit(tKey + 5, pad, keyboard)).toBe(false);
      expect(scheduled).toHaveLength(1);
    });

    it("does not key TLI if already at or past ignition or pre-marked keyed", () => {
      const crew = new FlightCrew();
      const pad = makeManeuverPad({ burn: "TLI", tIgnSec: 10_000 });
      const { keyboard, scheduled } = spyKeyboard(9_000);

      expect(crew.stepParkingOrbit(10_000, pad, keyboard)).toBe(false);
      crew.markInjectionKeyed();
      expect(crew.stepParkingOrbit(9_900, pad, keyboard)).toBe(false);
      expect(scheduled).toHaveLength(0);
    });
  });

  describe("coast burns, platform torquing, and post-burn coast monitors", () => {
    it("runs V42 platform turn before burn PAD keying when gyroTorqueDeg is present", () => {
      const crew = new FlightCrew();
      const torque: readonly [number, number, number] = [30, -15, 0];
      const pad = makeManeuverPad({ burn: "LOI1", tIgnSec: 270_000, gyroTorqueDeg: torque });
      const { keyboard, scheduled } = spyKeyboard(269_000);

      const turnSec = platformTurnSec(torque);
      const expectedStart = 270_000 - PAD_ENTRY_LEAD_SEC - turnSec - PLATFORM_TORQUE_MARGIN_SEC;
      expect(crew.nextCoastBurnKeySec("LOI1", pad, pad.tIgnSec)).toBeCloseTo(expectedStart, 6);
      expect(crew.isPlatformTurnedFor("LOI1")).toBe(false);

      // Too early
      expect(
        crew.stepCoastBurn({
          missionTimeSec: expectedStart - 1,
          burn: "LOI1",
          pad,
          burnTimeSec: pad.tIgnSec,
          keyboard,
        })
      ).toBeNull();

      // Platform turn fires first
      expect(
        crew.stepCoastBurn({
          missionTimeSec: expectedStart,
          burn: "LOI1",
          pad,
          burnTimeSec: pad.tIgnSec,
          keyboard,
        })
      ).toBe("PLATFORM_TURN");
      expect(crew.isPlatformTurnedFor("LOI1")).toBe(true);
      expect(crew.isPlatformTurnedFor("LOI2")).toBe(false);
      expect(scheduled).toEqual([
        {
          id: "cont-LOI1-platform",
          missionTimeSec: expectedStart,
          keys: platformTorqueKeys(torque),
        },
      ]);

      // Next start time is now the burn PAD lead time (without torque lead)
      expect(crew.nextCoastBurnKeySec("LOI1", pad, pad.tIgnSec)).toBe(270_000 - PAD_ENTRY_LEAD_SEC);
      expect(
        crew.stepCoastBurn({
          missionTimeSec: 270_000 - PAD_ENTRY_LEAD_SEC - 1,
          burn: "LOI1",
          pad,
          burnTimeSec: pad.tIgnSec,
          keyboard,
        })
      ).toBeNull();

      // Burn PAD keys in at PAD_ENTRY_LEAD_SEC before ignition
      const tPad = 270_000 - PAD_ENTRY_LEAD_SEC;
      expect(
        crew.stepCoastBurn({
          missionTimeSec: tPad,
          burn: "LOI1",
          pad,
          burnTimeSec: pad.tIgnSec,
          keyboard,
        })
      ).toBe("KEYED_BURN");
      expect(scheduled[1]).toEqual({
        id: "cont-LOI1-pad",
        missionTimeSec: tPad,
        keys: maneuverPadKeys(pad),
      });
    });

    it("returns NO_PAD when burn lead time arrives without a PAD", () => {
      const crew = new FlightCrew();
      const { keyboard, scheduled } = spyKeyboard(100_000);

      expect(
        crew.stepCoastBurn({
          missionTimeSec: 100_000 - PAD_ENTRY_LEAD_SEC,
          burn: "MCC2",
          pad: null,
          burnTimeSec: 100_000,
          keyboard,
        })
      ).toBe("NO_PAD");
      expect(scheduled).toHaveLength(0);
    });

    it("schedules post-burn coast / PTC procedures with expected IDs and keys", () => {
      const crew = new FlightCrew();
      const { keyboard, scheduled } = spyKeyboard(0);

      crew.schedulePostBurnCoast("MCC2", 1_000, keyboard);
      crew.schedulePostBurnCoast("TEI_COAST", 2_000, keyboard);
      crew.schedulePostBurnCoast("TEI_STUCK", 3_000, keyboard);
      crew.schedulePostBurnCoast("MCC5", 4_000, keyboard);

      expect(scheduled).toEqual([
        { id: "ptc", missionTimeSec: 1_000, keys: START_PTC_KEYS },
        {
          id: "return-post-tei-p00-n62",
          missionTimeSec: 2_001,
          keys: REENTRY_MILESTONE_KEYS.P00_COAST_PTC,
        },
        {
          id: "return-post-tei-p00-n62",
          missionTimeSec: 3_001,
          keys: REENTRY_MILESTONE_KEYS.P00_COAST_MONITOR,
        },
        {
          id: "return-post-mcc-p00-n62",
          missionTimeSec: 4_001,
          keys: REENTRY_MILESTONE_KEYS.P00_COAST_PTC,
        },
      ]);
    });
  });

  describe("pre-undock P40 clear", () => {
    it("clears P40 strictly from DSKY program '40' in AUTO within the clear window", () => {
      const crew = new FlightCrew();
      const { keyboard, scheduled } = spyKeyboard(360_000);

      // Not P40 -> does not hold
      expect(
        crew.stepClearP40BeforeUndock({
          missionTimeSec: 360_000,
          dskyProg: "00",
          tToUndockSec: 0,
          clearWindowSec: 15,
          isAuto: true,
          keyboard,
        })
      ).toEqual({ holding: false, justScheduled: false });

      // MANUAL mode -> does not hold
      expect(
        crew.stepClearP40BeforeUndock({
          missionTimeSec: 360_000,
          dskyProg: "40",
          tToUndockSec: 0,
          clearWindowSec: 15,
          isAuto: false,
          keyboard,
        })
      ).toEqual({ holding: false, justScheduled: false });

      // Past clear window -> stops holding
      expect(
        crew.stepClearP40BeforeUndock({
          missionTimeSec: 360_020,
          dskyProg: "40",
          tToUndockSec: -16,
          clearWindowSec: 15,
          isAuto: true,
          keyboard,
        })
      ).toEqual({ holding: false, justScheduled: false });

      // AUTO with DSKY showing P40 -> schedules V37E00E once and holds while P40 remains
      expect(
        crew.stepClearP40BeforeUndock({
          missionTimeSec: 360_000,
          dskyProg: "40",
          tToUndockSec: 0,
          clearWindowSec: 15,
          isAuto: true,
          keyboard,
        })
      ).toEqual({ holding: true, justScheduled: true });
      expect(scheduled).toEqual([
        { id: "cont-undock-p00", missionTimeSec: 360_000, keys: SELECT_P00_KEYS },
      ]);

      // Subsequent ticks still hold without re-scheduling
      expect(
        crew.stepClearP40BeforeUndock({
          missionTimeSec: 360_002,
          dskyProg: "40",
          tToUndockSec: -2,
          clearWindowSec: 15,
          isAuto: true,
          keyboard,
        })
      ).toEqual({ holding: true, justScheduled: false });
      expect(scheduled).toHaveLength(1);

      // Once DSKY returns to P00, undocking proceeds
      expect(
        crew.stepClearP40BeforeUndock({
          missionTimeSec: 360_004,
          dskyProg: "00",
          tToUndockSec: -4,
          clearWindowSec: 15,
          isAuto: true,
          keyboard,
        })
      ).toEqual({ holding: false, justScheduled: false });
    });
  });

  describe("DOI PAD keying", () => {
    it("schedules cont-DOI-pad at PAD_ENTRY_LEAD_SEC before ignition", () => {
      const crew = new FlightCrew();
      const pad = makeManeuverPad({ burn: "DOI", tIgnSec: 364_000 });
      const { keyboard, scheduled } = spyKeyboard(363_000);

      expect(crew.stepDoiPrep(364_000, null, keyboard)).toBe(false);
      expect(crew.stepDoiPrep(364_000 - PAD_ENTRY_LEAD_SEC - 1, pad, keyboard)).toBe(false);

      const tDue = 364_000 - PAD_ENTRY_LEAD_SEC;
      expect(crew.stepDoiPrep(tDue, pad, keyboard)).toBe(true);
      expect(scheduled).toEqual([
        { id: "cont-DOI-pad", missionTimeSec: tDue, keys: maneuverPadKeys(pad) },
      ]);
    });
  });

  describe("descent PDI prep via uplinkBusy transition", () => {
    it("does NOT key PDI if uplinkBusy never went true (lost uplink)", () => {
      const crew = new FlightCrew();
      const pad = makeDescentPad();
      const { keyboard, scheduled } = spyKeyboard(367_000);

      expect(
        crew.stepDescentPrep({
          missionTimeSec: 367_500,
          pad,
          uplinkBusy: false,
          keyboard,
        })
      ).toBe(false);
      expect(crew.isKeyingDescentPad(367_505)).toBe(false);
      expect(scheduled).toHaveLength(0);
    });

    it("waits for uplinkBusy true -> false and final PAD, then schedules cont-PDI-tig and cont-PDI-p63 once", () => {
      const crew = new FlightCrew();
      const prelimPad = makeDescentPad({ stateVectorLater: true });
      const finalPad = makeDescentPad({ selectP63Sec: 368_000, tIgnSec: 369_000 });
      const { keyboard, scheduled } = spyKeyboard(367_000);

      // Uplink starts clocking in while preliminary PAD is aboard
      expect(
        crew.stepDescentPrep({
          missionTimeSec: 367_500,
          pad: prelimPad,
          uplinkBusy: true,
          keyboard,
        })
      ).toBe(false);

      // Uplink finishes, but PAD still says stateVectorLater
      expect(
        crew.stepDescentPrep({
          missionTimeSec: 367_510,
          pad: prelimPad,
          uplinkBusy: false,
          keyboard,
        })
      ).toBe(false);

      // Final PAD arrives -> crew keys ignition time and schedules P63
      const tDone = 367_512;
      expect(
        crew.stepDescentPrep({
          missionTimeSec: tDone,
          pad: finalPad,
          uplinkBusy: false,
          keyboard,
        })
      ).toBe(true);

      const expectedKeyedEnd = tDone + AFTER_UPLINK_SEC + DESCENT_PAD_ENTRY_SEC;
      expect(crew.isKeyingDescentPad(expectedKeyedEnd - 0.1)).toBe(true);
      expect(crew.isKeyingDescentPad(expectedKeyedEnd)).toBe(false);
      expect(scheduled).toEqual([
        {
          id: "cont-PDI-tig",
          missionTimeSec: tDone + AFTER_UPLINK_SEC,
          keys: ignitionTimeKeys(finalPad.tIgnSec),
        },
        {
          id: "cont-PDI-p63",
          missionTimeSec: Math.max(finalPad.selectP63Sec, expectedKeyedEnd),
          keys: SELECT_P63_KEYS,
        },
      ]);

      // Idempotent on subsequent calls
      expect(
        crew.stepDescentPrep({
          missionTimeSec: tDone + 1,
          pad: finalPad,
          uplinkBusy: false,
          keyboard,
        })
      ).toBe(false);
      expect(scheduled).toHaveLength(2);

      // resetDescentPrep clears state cleanly
      crew.resetDescentPrep();
      expect(crew.isKeyingDescentPad(tDone)).toBe(false);
      expect(
        crew.stepDescentPrep({
          missionTimeSec: tDone + 2,
          pad: finalPad,
          uplinkBusy: false,
          keyboard,
        })
      ).toBe(false);
    });

    it("delays cont-PDI-p63 until after keying finishes when selectP63Sec is already passed", () => {
      const crew = new FlightCrew();
      const pad = makeDescentPad({ selectP63Sec: 367_000, tIgnSec: 369_000 });
      const { keyboard, scheduled } = spyKeyboard(367_000);

      crew.stepDescentPrep({ missionTimeSec: 367_500, pad, uplinkBusy: true, keyboard });
      crew.stepDescentPrep({ missionTimeSec: 367_510, pad, uplinkBusy: false, keyboard });

      const expectedKeyedEnd = 367_510 + AFTER_UPLINK_SEC + DESCENT_PAD_ENTRY_SEC;
      expect(scheduled[1].missionTimeSec).toBe(expectedKeyedEnd);
    });
  });

  describe("entry preparation (PLATFORM -> P61 -> P62 -> SEPARATE -> DONE)", () => {
    it("steps through all entry milestones with an EntryPad", () => {
      const crew = new FlightCrew();
      const pad = makeEntryPad();
      const plannedSepSec = 700_000;
      const { keyboard, scheduled } = spyKeyboard(700_000);

      // Before MCC completion -> null
      expect(crew.nextEntryStepSec(false, pad, plannedSepSec)).toBeNull();
      expect(
        crew.stepEntryPrep({
          missionTimeSec: pad.tSeparationSec,
          mccCompleted: false,
          pad,
          plannedSeparationSec: plannedSepSec,
          keyboard,
        })
      ).toBeNull();

      // 1. PLATFORM
      const turnSec = platformTurnSec(pad.gyroTorqueDeg);
      const tPlatform = pad.tSeparationSec - P61_LEAD_SEC - turnSec - PLATFORM_TORQUE_MARGIN_SEC;
      expect(crew.nextEntryStepSec(true, pad, plannedSepSec)).toBeCloseTo(tPlatform, 6);
      expect(
        crew.stepEntryPrep({
          missionTimeSec: tPlatform,
          mccCompleted: true,
          pad,
          plannedSeparationSec: plannedSepSec,
          keyboard,
        })
      ).toBe("PLATFORM_TURN");
      expect(crew.entryStep).toBe("P61");

      // 2. P61
      const tP61 = pad.tSeparationSec - P61_LEAD_SEC;
      expect(crew.nextEntryStepSec(true, pad, plannedSepSec)).toBe(tP61);
      expect(
        crew.stepEntryPrep({
          missionTimeSec: tP61,
          mccCompleted: true,
          pad,
          plannedSeparationSec: plannedSepSec,
          keyboard,
        })
      ).toBe("P61");
      expect(crew.entryStep).toBe("P62");

      // 3. P62
      const tP62 = pad.tSeparationSec - P62_LEAD_SEC;
      expect(crew.nextEntryStepSec(true, pad, plannedSepSec)).toBe(tP62);
      expect(
        crew.stepEntryPrep({
          missionTimeSec: tP62,
          mccCompleted: true,
          pad,
          plannedSeparationSec: plannedSepSec,
          keyboard,
        })
      ).toBe("P62");
      expect(crew.entryStep).toBe("SEPARATE");

      // 4. SEPARATE
      expect(crew.nextEntryStepSec(true, pad, plannedSepSec)).toBe(pad.tSeparationSec);
      expect(
        crew.stepEntryPrep({
          missionTimeSec: pad.tSeparationSec,
          mccCompleted: true,
          pad,
          plannedSeparationSec: plannedSepSec,
          keyboard,
        })
      ).toBe("SEPARATE");
      expect(crew.entryStep).toBe("DONE");
      expect(crew.nextEntryStepSec(true, pad, plannedSepSec)).toBeNull();

      expect(scheduled).toEqual([
        {
          id: "return-entry-platform",
          missionTimeSec: tPlatform,
          keys: platformTorqueKeys(pad.gyroTorqueDeg),
          action: undefined,
        },
        {
          id: "return-p61-prep",
          missionTimeSec: tP61,
          keys: entryPadKeys(pad),
          action: undefined,
        },
        {
          id: "return-p62-smsep",
          missionTimeSec: tP62,
          keys: REENTRY_MILESTONE_KEYS.P62_SM_SEP,
          action: undefined,
        },
        {
          id: "return-cm-sm-sep",
          missionTimeSec: pad.tSeparationSec,
          keys: [],
          action: "SEPARATE_SM",
        },
      ]);
    });

    it("falls back to plannedSeparationSec without an EntryPad (zero ground-oracle dependency)", () => {
      const crew = new FlightCrew();
      const plannedSepSec = 701_285;
      const { keyboard, scheduled } = spyKeyboard(700_000);

      const tPlatform = plannedSepSec - P61_LEAD_SEC - PLATFORM_TORQUE_MARGIN_SEC;
      expect(crew.nextEntryStepSec(true, null, plannedSepSec)).toBe(tPlatform);

      // PLATFORM step reports NO_PAD and advances to P61 without scheduling torque keys
      expect(
        crew.stepEntryPrep({
          missionTimeSec: tPlatform,
          mccCompleted: true,
          pad: null,
          plannedSeparationSec: plannedSepSec,
          keyboard,
        })
      ).toBe("NO_PAD");
      expect(crew.entryStep).toBe("P61");
      expect(scheduled).toHaveLength(0);

      // P61 uses fallback P61_ENTRY_PREP keys
      const tP61 = plannedSepSec - P61_LEAD_SEC;
      expect(
        crew.stepEntryPrep({
          missionTimeSec: tP61,
          mccCompleted: true,
          pad: null,
          plannedSeparationSec: plannedSepSec,
          keyboard,
        })
      ).toBe("P61");
      expect(scheduled[0]).toEqual({
        id: "return-p61-prep",
        missionTimeSec: tP61,
        keys: REENTRY_MILESTONE_KEYS.P61_ENTRY_PREP,
        action: undefined,
      });

      // P62 and SEPARATE proceed on flight-plan schedule
      expect(
        crew.stepEntryPrep({
          missionTimeSec: plannedSepSec - P62_LEAD_SEC,
          mccCompleted: true,
          pad: null,
          plannedSeparationSec: plannedSepSec,
          keyboard,
        })
      ).toBe("P62");
      expect(
        crew.stepEntryPrep({
          missionTimeSec: plannedSepSec,
          mccCompleted: true,
          pad: null,
          plannedSeparationSec: plannedSepSec,
          keyboard,
        })
      ).toBe("SEPARATE");
      expect(crew.entryStep).toBe("DONE");
    });

    it("schedules N64 and N67 entry DSKY monitors and supports resetEntryPrep / markEntryDone", () => {
      const crew = new FlightCrew();
      const { keyboard, scheduled } = spyKeyboard(700_000);

      crew.scheduleEntryMonitor("N64", 701_300, keyboard);
      crew.scheduleEntryMonitor("N67", 702_500, keyboard);

      expect(scheduled).toEqual([
        {
          id: "return-n64",
          missionTimeSec: 701_301,
          keys: REENTRY_MILESTONE_KEYS.ENTRY_N64_MONITOR,
        },
        {
          id: "return-n67",
          missionTimeSec: 702_501,
          keys: REENTRY_MILESTONE_KEYS.FINAL_N67_MONITOR,
        },
      ]);

      crew.resetEntryPrep("P62");
      expect(crew.entryStep).toBe("P62");
      crew.markEntryDone();
      expect(crew.entryStep).toBe("DONE");
      crew.resetAll();
      expect(crew.entryStep).toBe("PLATFORM");
      expect(crew.isInjectionKeyed).toBe(false);
    });
  });
});

describe("crewTasks (crewTimetable)", () => {
  it("builds TLI task and clamps dueSec to nowSec when received late", () => {
    const pad = makeManeuverPad({ burn: "TLI", tIgnSec: 10_000 });
    const early = crewTasks(pad, 9_000);
    expect(early).toHaveLength(1);
    expect(early[0]).toMatchObject({
      id: "KEY_INJECTION",
      dueSec: 10_000 - TLI_PAD_ENTRY_LEAD_SEC,
      bySec: 10_000,
      keys: injectionPadKeys(pad),
      done: false,
    });

    const late = crewTasks(pad, 9_950);
    expect(late[0].dueSec).toBe(9_950);
  });

  it("builds TURN_PLATFORM + KEY_BURN tasks when a maneuver PAD includes gyroTorqueDeg", () => {
    const torque: readonly [number, number, number] = [20, 10, -5];
    const pad = makeManeuverPad({ burn: "LOI1", tIgnSec: 270_000, gyroTorqueDeg: torque });
    const tasks = crewTasks(pad, 260_000);
    const turnSec = platformTurnSec(torque);
    expect(tasks.map((t) => t.id)).toEqual(["TURN_PLATFORM", "KEY_BURN"]);
    expect(tasks[0].dueSec).toBeCloseTo(
      270_000 - PAD_ENTRY_LEAD_SEC - turnSec - PLATFORM_TORQUE_MARGIN_SEC,
      6
    );
    expect(tasks[0].keys).toEqual(platformTorqueKeys(torque));
    expect(tasks[1].dueSec).toBe(270_000 - PAD_ENTRY_LEAD_SEC);
    expect(tasks[1].keys).toEqual(maneuverPadKeys(pad));
  });

  it("builds KEY_IGNITION_TIME and SELECT_P63 tasks for DESCENT_PAD", () => {
    const pad = makeDescentPad({ selectP63Sec: 368_000, tIgnSec: 369_000 });
    const tasks = crewTasks(pad, 367_500);
    expect(tasks.map((t) => t.id)).toEqual(["KEY_IGNITION_TIME", "SELECT_P63"]);
    expect(tasks[0].dueSec).toBe(367_500);
    expect(tasks[0].keys).toEqual(ignitionTimeKeys(pad.tIgnSec));
    expect(tasks[1].dueSec).toBe(368_000);
    expect(tasks[1].keys).toEqual(SELECT_P63_KEYS);
  });

  it("builds KEY_ASCENT task for ASCENT_PAD", () => {
    const pad: AscentPad = {
      kind: "ASCENT_PAD",
      liftoffSec: 447_000,
      horizontalMps: 1680,
      radialMps: 9.5,
      csiSec: 451_000,
      tpiSec: 457_000,
    };
    const tasks = crewTasks(pad, 440_000);
    expect(tasks).toHaveLength(1);
    expect(tasks[0]).toMatchObject({
      id: "KEY_ASCENT",
      dueSec: pad.liftoffSec - ASCENT_PAD_LEAD_SEC,
      bySec: pad.liftoffSec - ASCENT_PAD_LATEST_SEC,
      keys: ascentPadKeys(pad),
    });
  });

  it("builds 4 ordered tasks for ENTRY_PAD and empty list for non-actionable messages", () => {
    const pad = makeEntryPad();
    const tasks = crewTasks(pad, 690_000);
    expect(tasks.map((t) => t.id)).toEqual([
      "TURN_PLATFORM",
      "KEY_ENTRY",
      "SELECT_P62",
      "SEPARATE",
    ]);
    expect(tasks[1].keys).toEqual(entryPadKeys(pad));
    expect(tasks[2].keys).toEqual(SELECT_P62_KEYS);
    expect(tasks[3].keys).toEqual([] as readonly DskyKey[]);

    const noBurn: GroundMessage = { kind: "NO_BURN", burn: "MCC5" };
    expect(crewTasks(noBurn, 600_000)).toEqual([]);
  });
});
