import { describe, expect, it, vi } from "vitest";
import { UnifiedMissionSimulation } from "../sim/unifiedMissionSimulation";
import { MissionRadio, radioCue } from "./missionRadio";
import { radioClips } from "./radioClips";

describe("Apollo 11 event-driven radio", () => {
  it("waits for physical tower clearance, including with a displaced clock", () => {
    const sim = new UnifiedMissionSimulation("FULL_MISSION");
    const pad = sim.getSnapshot();
    const late = { ...pad, simTimeSec: 162, vehicle: { ...pad.vehicle, getSec: 162 } };
    expect(radioCue(pad, late)).toBeNull();
    let release = pad;
    for (let i = 0; i < 30 && !release.launch?.holdDownReleased; i++) release = sim.step(0.25);
    expect(radioCue(pad, release)).toBe("clock");
    let clear = release;
    for (let i = 0; i < 40 && !clear.launch?.towerCleared; i++) clear = sim.step(0.5);
    expect(radioCue(release, clear)).toBe("tower");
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

  it("uses one playhead for audio and text through pause, warp and the surface handoff", async () => {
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
