import { afterEach, beforeEach, describe, expect, it } from "vitest";
import { AgcAddr, AgcCpu } from "../agc";
import { AgcChannelIds } from "../contracts";
import { buildColossusCislunarRom, ENTRY_ERASABLE } from "../fsw";
import { guardCmcMemory, type CmcMemoryGuard } from "./cmcMemoryGuard.test-helper";

const CELL = ENTRY_ERASABLE.EN_COSB;

describe("CMC memory guard", () => {
  let guard: CmcMemoryGuard;
  let cpu: AgcCpu;
  beforeEach(() => {
    guard = guardCmcMemory();
    cpu = new AgcCpu();
    cpu.loadRom(buildColossusCislunarRom());
    cpu.advanceMcts(2_000);
  });
  afterEach(() => guard.remove());

  it("says nothing while the program runs on hardware inputs", () => {
    cpu.pulseInputCounter(AgcAddr.PIPAX, 3);
    cpu.setInputCounter(AgcAddr.CDUX, 100);
    cpu.advanceMcts(20_000);
    expect([...guard.outsideWrites]).toEqual([]);
    expect(guard.powerUps).toBe(1);
  });

  it("sees a write between runs", () => {
    cpu.memory.erasable[CELL] ^= 1;
    cpu.advanceMcts(10);
    expect([...guard.outsideWrites]).toEqual([CELL.toString(8)]);
  });

  it("sees a write made by a listener while the program runs", () => {
    cpu.onChannelWrite(({ channel }) => {
      if (channel === AgcChannelIds.CHAN_DSKY_OUT) cpu.memory.erasable[CELL] ^= 1;
    });
    cpu.advanceMcts(40_000);
    expect([...guard.outsideWrites]).toContain(CELL.toString(8));
  });

  it("sees a counter used as a way in, and a direct write that a sensor input would hide", () => {
    cpu.setInputCounter(AgcAddr.TIME5, 5);
    cpu.setInputCounter(AgcAddr.PIPAX, 5);
    cpu.memory.erasable[AgcAddr.CDUY] ^= 1;
    cpu.setInputCounter(AgcAddr.CDUY, 7);
    expect([...guard.outsideWrites].sort()).toEqual(
      [AgcAddr.TIME5, AgcAddr.PIPAX, AgcAddr.CDUY].map((a) => a.toString(8)).sort()
    );
  });

  it("counts the simulator's display feeds, and starts over", () => {
    cpu.setInputCounter(AgcAddr.RNRAD, 5);
    expect([...guard.displayFeeds]).toEqual([AgcAddr.RNRAD.toString(8)]);
    cpu.memory.erasable[CELL] ^= 1;
    guard.startOver();
    cpu.advanceMcts(10);
    expect(guard.outsideWrites.size + guard.displayFeeds.size + guard.powerUps).toBe(0);
  });
});
