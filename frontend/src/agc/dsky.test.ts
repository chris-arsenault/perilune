import { describe, expect, it } from "vitest";
import { AgcChannelIds } from "../contracts";
import { AgcCpu } from "./cpu";
import {
  DSALMOUT_BITS,
  DSKY_KEYCODES,
  DSKY_PROCEED_BIT,
  DSKY_RELAY12_BITS,
  DskyHardware,
  encodeDskyRelayWord,
} from "./dsky";

describe("Block II DSKY hardware decoder & keypad encoder", () => {
  it("decodes Channel 0o10 relay words into PROG, VERB, NOUN, R1, R2, R3 with signs", () => {
    const dsky = new DskyHardware();

    // PROG = "64", VERB = "06", NOUN = "68"
    dsky.handleChannelWrite(AgcChannelIds.CHAN_DSKY_OUT, encodeDskyRelayWord(11, false, "6", "4"));
    dsky.handleChannelWrite(AgcChannelIds.CHAN_DSKY_OUT, encodeDskyRelayWord(10, false, "0", "6"));
    dsky.handleChannelWrite(AgcChannelIds.CHAN_DSKY_OUT, encodeDskyRelayWord(9, false, "6", "8"));

    // R1 = "+01234"
    dsky.handleChannelWrite(AgcChannelIds.CHAN_DSKY_OUT, encodeDskyRelayWord(8, false, " ", "0"));
    dsky.handleChannelWrite(AgcChannelIds.CHAN_DSKY_OUT, encodeDskyRelayWord(7, true, "1", "2"));
    dsky.handleChannelWrite(AgcChannelIds.CHAN_DSKY_OUT, encodeDskyRelayWord(6, false, "3", "4"));

    // R2 = "-56789" & R3 = "+00420" (note relay 3 carries R2 digit 5 and R3 digit 1 + R3 plus sign)
    dsky.handleChannelWrite(AgcChannelIds.CHAN_DSKY_OUT, encodeDskyRelayWord(5, false, "5", "6"));
    dsky.handleChannelWrite(AgcChannelIds.CHAN_DSKY_OUT, encodeDskyRelayWord(4, true, "7", "8"));
    dsky.handleChannelWrite(AgcChannelIds.CHAN_DSKY_OUT, encodeDskyRelayWord(3, true, "9", "0"));
    dsky.handleChannelWrite(AgcChannelIds.CHAN_DSKY_OUT, encodeDskyRelayWord(2, false, "0", "4"));
    dsky.handleChannelWrite(AgcChannelIds.CHAN_DSKY_OUT, encodeDskyRelayWord(1, false, "2", "0"));

    const state = dsky.getState();
    expect(state.prog).toBe("64");
    expect(state.verb).toBe("06");
    expect(state.noun).toBe("68");
    expect(state.r1).toEqual({ sign: "+", digits: "01234" });
    expect(state.r2).toEqual({ sign: "-", digits: "56789" });
    expect(state.r3).toEqual({ sign: "+", digits: "00420" });
  });

  it("decodes Channel 0o11 (DSALMOUT) and Channel 0o10 Relay 12 lamps independently without clobbering", () => {
    const dsky = new DskyHardware();

    // Illuminate Relay 12 caution lamps (ALT, VEL, TRACKER, NO_ATT, GIMBAL_LOCK) + latch PROG alarm
    const relay12Word =
      (12 << 11) |
      DSKY_RELAY12_BITS.ALT |
      DSKY_RELAY12_BITS.VEL |
      DSKY_RELAY12_BITS.TRACKER |
      DSKY_RELAY12_BITS.NO_ATT;
    dsky.handleChannelWrite(AgcChannelIds.CHAN_DSKY_OUT, relay12Word);
    dsky.latchAlarm(0o1202);
    dsky.setRestartLamp(true);

    // Now update Channel 0o11 (DSALMOUT) status/flash lamps — must NOT wipe Relay 12 lamps, PROG alarm, or RESTART!
    const dsalmoutWord = DSALMOUT_BITS.COMP_ACTY | DSALMOUT_BITS.VN_FLASH | DSALMOUT_BITS.KEY_REL;
    dsky.handleChannelWrite(AgcChannelIds.CHAN_DSALMOUT, dsalmoutWord);

    const state = dsky.getState();
    expect(state.verbNounFlash).toBe(true);
    expect(state.lamps.compActy).toBe(true);
    expect(state.lamps.keyRel).toBe(true);
    expect(state.lamps.oprErr).toBe(false);
    // Relay 12 + hardware-latched indicators remain intact!
    expect(state.lamps.alt).toBe(true);
    expect(state.lamps.vel).toBe(true);
    expect(state.lamps.tracker).toBe(true);
    expect(state.lamps.noAtt).toBe(true);
    expect(state.lamps.prog).toBe(true);
    expect(state.lamps.restart).toBe(true);
    expect(state.lamps.gimbalLock).toBe(false);
    expect(state.alarmCode).toBe(0o1202);
  });

  it("encodes keypad presses onto Channel 0o15 + KEYRUPT1, and PRO active-low on Channel 0o32 bit 14", () => {
    const cpu = new AgcCpu();

    // Channel 0o32 starts inactive-high (bit 14 = 1)
    expect((cpu.getChannel(AgcChannelIds.CHAN_PROCEED) & DSKY_PROCEED_BIT) !== 0).toBe(true);

    // Press VERB -> Channel 0o15 = 0o21 + KEYRUPT1 latched
    cpu.pressDskyKey("VERB");
    expect(cpu.getChannel(AgcChannelIds.CHAN_DSKY_IN)).toBe(DSKY_KEYCODES.VERB);
    expect(cpu.getPendingInterrupts()).toContain("KEYRUPT1");

    cpu.clearInterrupt("KEYRUPT1");

    // Press ENTR -> Channel 0o15 = 0o34 + KEYRUPT1 latched
    cpu.pressDskyKey("ENTR");
    expect(cpu.getChannel(AgcChannelIds.CHAN_DSKY_IN)).toBe(DSKY_KEYCODES.ENTR);
    expect(cpu.getPendingInterrupts()).toContain("KEYRUPT1");

    cpu.clearInterrupt("KEYRUPT1");

    // Press PRO -> asserts Channel 0o32 bit 14 active-low (0), does NOT assert KEYRUPT1
    cpu.pressDskyKey("PRO");
    expect((cpu.getChannel(AgcChannelIds.CHAN_PROCEED) & DSKY_PROCEED_BIT) === 0).toBe(true);
    expect(cpu.getPendingInterrupts()).not.toContain("KEYRUPT1");

    // Release PRO -> restores bit 14 to high (1)
    cpu.releaseDskyProceed();
    expect((cpu.getChannel(AgcChannelIds.CHAN_PROCEED) & DSKY_PROCEED_BIT) !== 0).toBe(true);
  });
});
