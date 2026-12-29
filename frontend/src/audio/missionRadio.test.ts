import { describe, expect, it, vi } from "vitest";
import { UnifiedMissionSimulation } from "../sim/unifiedMissionSimulation";
import { MissionRadio, radioCue } from "./missionRadio";
import { radioClips } from "./radioClips";

describe("Apollo 11 event-driven radio", () => {
  it("holds on the pad, then waits for physical release and tower clearance", () => {
    const sim = new UnifiedMissionSimulation("FULL_MISSION");
    const pad = sim.getSnapshot();
    const radio = new MissionRadio();
    expect(pad.phase).toBe("PRE_LAUNCH");
    expect(pad.simTimeSec).toBe(-16);
    expect(radio.update(null, pad, 0, null)?.text).toContain("T-minus 15");
    const ten = sim.step(6);
    expect(ten.vehicle.getSec).toBeCloseTo(-10);
    expect(ten.vehicle.positionEnuM).toEqual(pad.vehicle.positionEnuM);
    expect(ten.launch?.enginesActive).toBe(0);
    expect(ten.mission?.propellants).toEqual(pad.mission?.propellants);
    expect(radio.update(pad, ten, 6, null)?.text).toBe("10…");
    const zero = sim.step(10);
    expect(zero.simTimeSec).toBeCloseTo(0);
    expect(zero.launch?.holdDownReleased).toBe(false);
    expect(radio.update(ten, zero, 16, null)?.text).toBe("Zero.");
    const late = { ...pad, simTimeSec: 162, vehicle: { ...pad.vehicle, getSec: 162 } };
    expect(radioCue(pad, late)).toBeNull();
    let release = zero;
    for (let i = 0; i < 30 && !release.launch?.holdDownReleased; i++) release = sim.step(0.25);
    expect(radioCue(zero, release)).toBe("liftoff");
    expect(radio.update(zero, release, 18, null)?.text).toBe("All engines running.");
    expect(radio.update(release, release, 20, null)?.text).toContain("We have a liftoff");
    expect(radio.update(release, release, 26.3, null)?.text).toBe("Roger. Clock.");
    let clear = release;
    for (let i = 0; i < 40 && !clear.launch?.towerCleared; i++) clear = sim.step(0.5);
    expect(radioCue(release, clear)).toBe("tower");
  });

  it("never announces liftoff on a stopped pad and restarts the count only on full reset", () => {
    const sim = new UnifiedMissionSimulation("FULL_MISSION");
    const radio = new MissionRadio();
    const start = sim.getSnapshot();
    radio.update(null, start, 0, null);
    sim.handleCommand({ type: "ENGINE_STOP" });
    const stopped = sim.step(21);
    expect(stopped.launch?.holdDownReleased).toBe(false);
    expect(radio.update(start, stopped, 21, null)).toBeNull();
    expect(radio.update(null, sim.loadPreset("LAUNCH_FULL"), 22, null)).toBeNull();
    expect(radio.update(null, sim.loadPreset("FULL_MISSION"), 23, null)?.speaker).toBe("PAO");
  });

  it("speaks only for a real alarm, even when the old tape says 1202", () => {
    const sim = new UnifiedMissionSimulation("ALARM_1202");
    const start = sim.getSnapshot();
    expect(start.activeCrewCallout).toBeNull();
    const quiet = { ...start, simTimeSec: 321 };
    expect(radioCue(start, quiet)).toBeNull();
    const alarm = sim.step(3.5);
    expect(radioCue(start, alarm)).toBe("alarm1202");
    expect(radioCue(alarm, alarm)).toBeNull();
  });

  it("separates probe contact from a successful landing, including crash and reset", () => {
    const radio = new MissionRadio();
    const s = new UnifiedMissionSimulation("FINAL_HOVER").getSnapshot();
    const contact = {
      ...s,
      vehicle: { ...s.vehicle, contactLight: true, touchdownStatus: "CONTACT_LIGHT" as const },
    };
    const crash = {
      ...contact,
      vehicle: { ...contact.vehicle, touchdownStatus: "CRASHED" as const },
    };
    const landed = {
      ...contact,
      vehicle: { ...contact.vehicle, touchdownStatus: "LANDED_NOMINAL" as const },
    };
    expect(radio.update(null, s, 0, null)).toBeNull();
    expect(radio.update(s, contact, 1, null)?.text).toBe("Contact light.");
    expect(radio.update(contact, contact, 5, null)).toBeNull();
    expect(radio.update(contact, crash, 6, null)).toBeNull();
    expect(radio.update(null, landed, 7, null)).toBeNull();
    expect(radio.update(null, s, 8, null)).toBeNull();
    expect(radio.update(s, landed, 9, null)?.text).toContain("copy you down");
    expect(radio.update(landed, landed, 16.6, null)?.text).toContain("Eagle has landed");
    expect(radio.update(null, s, 17, null)).toBeNull();
  });

  it("lets contact finish at high warp and then plays the confirmed touchdown", () => {
    const radio = new MissionRadio();
    const s = new UnifiedMissionSimulation("FINAL_HOVER").getSnapshot();
    const contact = {
      ...s,
      vehicle: { ...s.vehicle, contactLight: true, touchdownStatus: "CONTACT_LIGHT" as const },
    };
    const down = {
      ...contact,
      vehicle: { ...contact.vehicle, touchdownStatus: "LANDED_NOMINAL" as const },
    };
    expect(radio.update(s, contact, 1, null)?.text).toBe("Contact light.");
    expect(radio.update(contact, down, 1.1, null)?.text).toBe("Contact light.");
    expect(radio.update(down, down, 2.5, null)?.text).toContain("copy you down");
  });

  it("suppresses calls behind the Moon without replaying old events at reacquisition", () => {
    const radio = new MissionRadio();
    const s = new UnifiedMissionSimulation("TLI_FULL").getSnapshot();
    const lost = {
      ...s,
      cislunar: { ...s.cislunar!, losBehindMoon: true },
      mission: { ...s.mission!, propellants: { ...s.mission!.propellants, lmUndocked: true } },
    };
    expect(radioCue(s, lost)).toBe("undock");
    expect(radio.update(s, lost, 1, null)).toBeNull();
    expect(
      radio.update(lost, { ...lost, cislunar: { ...lost.cislunar, losBehindMoon: false } }, 2, null)
    ).toBeNull();
  });

  async function loadRadio() {
    const radio = new MissionRadio();
    const source = { start: vi.fn(), stop: vi.fn(), connect: vi.fn(), disconnect: vi.fn() };
    const ctx = {
      createBufferSource: () => source,
      decodeAudioData: async () => ({}),
    } as unknown as AudioContext;
    const gain = { context: ctx } as unknown as GainNode;
    vi.stubGlobal("fetch", async () => new Response(new Uint8Array()));
    try {
      await radio.load(ctx);
    } finally {
      vi.unstubAllGlobals();
    }
    return { radio, source, gain };
  }

  it("follows the pad during warp and seeks to the spoken count on return to 1×", async () => {
    const { radio, source, gain } = await loadRadio();
    const sim = new UnifiedMissionSimulation("FULL_MISSION");
    const pad = sim.getSnapshot();
    radio.update(null, pad, 0, gain);
    expect(source.start).not.toHaveBeenCalled();
    radio.update(pad, pad, 0, gain);
    expect(source.start).toHaveBeenCalledOnce();
    const fast = { ...sim.step(6), timeScale: 8 };
    expect(radio.update(pad, fast, 0.75, gain)?.text).toBe("10…");
    expect(source.stop).toHaveBeenCalledOnce();
    const normal = sim.step(1);
    expect(radio.update(fast, normal, 0.875, gain)?.text).toBe("9…");
    expect(source.start.mock.lastCall?.[1]).toBeCloseTo(radioClips.countdown.start + 7);
    expect(source.start.mock.lastCall?.[2]).toBeCloseTo(radioClips.countdown.duration - 7);
  });

  it("does not replay spoken numbers if the pad clock stalls", async () => {
    const { radio, source, gain } = await loadRadio();
    const sim = new UnifiedMissionSimulation();
    const pad = sim.getSnapshot();
    radio.update(null, pad, 0, gain);
    radio.update(pad, pad, 0, gain);
    const stalled = sim.step(5);
    radio.update(pad, stalled, 6, gain);
    expect(source.stop).toHaveBeenCalledOnce();
    expect(source.start).toHaveBeenCalledOnce();
    radio.update(stalled, sim.step(1.1), 7.1, gain);
    expect(source.start.mock.lastCall?.[1]).toBeCloseTo(radioClips.countdown.start + 6.1);
  });

  it("uses one playhead for audio and text through pause, warp and the surface handoff", async () => {
    const { radio, source, gain } = await loadRadio();
    const s = new UnifiedMissionSimulation("FINAL_HOVER").getSnapshot();
    const landed = {
      ...s,
      vehicle: { ...s.vehicle, touchdownStatus: "LANDED_NOMINAL" as const, getSec: 400000 },
    };
    const paused = { ...landed, paused: true };
    const surface = new UnifiedMissionSimulation("ASCENT_FULL").getSnapshot();
    expect(radio.update(s, landed, 1, gain)?.getLabel).toBe("111:06:40");
    expect(radio.update(landed, paused, 4, gain)?.speaker).toBe("FLIGHT");
    expect(source.stop).toHaveBeenCalledOnce();
    expect(radio.update(paused, landed, 54, gain)?.speaker).toBe("FLIGHT");
    expect(source.start).toHaveBeenLastCalledWith(
      0,
      radioClips.landed.start + 3,
      radioClips.landed.duration - 3
    );
    expect(radio.update(landed, { ...surface, timeScale: 256 }, 59, gain)?.text).toContain(
      "Eagle has landed"
    );
    expect(radio.update(surface, surface, 68, gain)).toBeNull();
    expect(source.start).toHaveBeenCalledTimes(2);
  });

  it("keeps every subtitle within its recording and in playback order", () => {
    let end = 0;
    for (const clip of Object.values(radioClips)) {
      expect(clip.start).toBeGreaterThanOrEqual(end);
      end = clip.start + clip.duration;
      let prev = -1;
      for (const [at] of clip.lines) {
        expect(at).toBeGreaterThan(prev);
        expect(at).toBeLessThan(clip.duration);
        prev = at;
      }
    }
  });
});
