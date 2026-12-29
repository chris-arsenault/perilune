import { describe, expect, it } from "vitest";
import { ENTRY_BANKS, ENTRY_ERASABLE } from "./entrySource";
import { ENTRY_COS_BANK, ENTRY_REFERENCE_ROWS } from "./entryReferenceTable";
import { encodeStateUplink, UPLINK_STATE_WORDS } from "./stateUplink";
import { buildColossusCislunarRom, CISLUNAR_ERASABLE } from "./colossusCislunarSource";
import { returnCheckpoint } from "../mission-control";
import { buildEntryReference } from "../physics";

describe("Colossus entry programs", () => {
  it("carries the reference trajectory that the capsule model gives", () => {
    const { positionM, velocityMps } = returnCheckpoint("ENTRY_INTERFACE");
    const { cosBank, nodes } = buildEntryReference({ positionM, velocityMps });
    expect(ENTRY_COS_BANK).toBeCloseTo(cosBank, 3);
    expect(ENTRY_REFERENCE_ROWS).toHaveLength(nodes.length);
    nodes.forEach((node, i) => {
      const row = Object.values(node);
      ENTRY_REFERENCE_ROWS[i].forEach((stored, column) => {
        const closeness = Math.abs(stored - row[column]) / Math.max(1, Math.abs(row[column]));
        expect(closeness, `row ${i}, column ${column}`).toBeLessThan(0.02);
      });
    });
  });

  it("keeps to its own erasable memory and fixed banks", () => {
    const taken = new Set<number>(Object.values(CISLUNAR_ERASABLE));
    for (const [name, address] of Object.entries(ENTRY_ERASABLE)) {
      expect(taken.has(address), name).toBe(false);
      expect(address).toBeGreaterThanOrEqual(0o1000);
      expect(address).toBeLessThan(0o1400);
    }
    const { byLabel } = buildColossusCislunarRom().sourceMap;
    for (const [label, bank] of Object.entries(ENTRY_BANKS)) {
      expect(byLabel[label] >>> 10, label).toBe(bank);
    }
  });

  it("keeps its shared routines in the free end of bank 02", () => {
    // Launch programs have bank 03 from 0o6200 and banks 0o20 to 0o23.
    const { sourceMap } = buildColossusCislunarRom();
    for (const label of ["ENTRYJOB_ENTRY", "ISR_UP", "EQ_MUL", "EQ_SQR", "EQ_PWR"]) {
      expect(sourceMap.byLabel[label], label).toBeGreaterThanOrEqual(0o5000);
      expect(sourceMap.byLabel[label], label).toBeLessThan(0o6000);
    }
  });

  it("sends a state vector as triply coded characters", () => {
    const unit = [0, 0, 1] as const;
    const words = encodeStateUplink({
      kind: "CMC_STATE_UPLINK",
      timeSec: 700_000,
      positionM: [6_500_000, -1, 0],
      velocityMps: [-11_000, 0, 5],
      landingPointUnit: unit,
      poleUnit: unit,
    });
    expect(words).toHaveLength(4 + UPLINK_STATE_WORDS * 6 + 4);
    for (const word of words) {
      const code = word & 0o37;
      expect(word >>> 10).toBe(code);
      expect((word >>> 5) & 0o37).toBe(~code & 0o37);
    }
  });
});
