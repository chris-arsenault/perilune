import { describe, expect, it } from "vitest";
import { formatAlarmCode, programAlarmMeaning } from "./alarms";

describe("program alarm meanings", () => {
  it("speaks of a restart only for the alarms that restart the computer", () => {
    for (const code of [0o1201, 0o1202]) {
      expect(programAlarmMeaning(code).detail).toMatch(/It restarted/);
    }
    for (const code of [0o1302, 0o1410, 0o1703]) {
      const { name, detail } = programAlarmMeaning(code);
      expect(name).not.toMatch(/overflow/i);
      expect(detail).toMatch(/did not restart/);
    }
  });

  it("does not guess about a code no program raises", () => {
    expect(programAlarmMeaning(0o1234).name).toBe("Unknown alarm");
    expect(formatAlarmCode(0o1410)).toBe("1410");
  });
});
