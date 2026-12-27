import { describe, expect, it } from "vitest";
import { PeriluneSoundEngine, SOUNDTRACK_TRACKS, phaseToSoundtrackStage } from "./soundEngine";

describe("PeriluneSoundEngine & Voltaflora stage soundtrack mapping", () => {
  it("maps every Powered Descent phase to an appropriate Voltaflora soundtrack stage", () => {
    expect(phaseToSoundtrackStage("PRE_PDI")).toBe("p63-braking");
    expect(phaseToSoundtrackStage("P63_BRAKING")).toBe("p63-braking");
    expect(phaseToSoundtrackStage("P64_APPROACH")).toBe("p64-approach");
    expect(phaseToSoundtrackStage("P65_AUTO_LAND")).toBe("p65-terminal");
    expect(phaseToSoundtrackStage("P66_TERMINAL")).toBe("p65-terminal");
    expect(phaseToSoundtrackStage("P68_LANDED")).toBe("p68-tranquility");

    for (const track of Object.values(SOUNDTRACK_TRACKS)) {
      expect(track.url.startsWith("./audio/")).toBe(true);
      expect(track.url.endsWith(".mp3")).toBe(true);
    }
  });

  it("handles mute, music, sfx toggles and dispose cleanly in headless Node", () => {
    const engine = new PeriluneSoundEngine();
    const seen: boolean[] = [];
    const unsub = engine.subscribe((st) => seen.push(st.muted));

    expect(engine.getState().muted).toBe(false);
    expect(engine.getState().musicEnabled).toBe(true);
    expect(engine.getState().sfxEnabled).toBe(true);

    engine.toggleMuted();
    expect(engine.getState().muted).toBe(true);
    engine.setMusicEnabled(false);
    expect(engine.getState().musicEnabled).toBe(false);
    engine.setSfxEnabled(false);
    expect(engine.getState().sfxEnabled).toBe(false);

    // Safe no-ops without browser Web Audio
    engine.playDskyKey("PRO");
    engine.playAlarm(0o1202);
    engine.playContactLight();
    engine.playRadarLock();
    engine.playPhaseTransition("P64_APPROACH");

    unsub();
    engine.dispose();
    expect(seen).toContain(true);
  });

  it("maps Saturn V launch phases and handles playStageSeparation cleanly in headless Node", () => {
    expect(phaseToSoundtrackStage("PRE_LAUNCH")).toBe("p63-braking");
    expect(phaseToSoundtrackStage("S1C_BOOST")).toBe("p63-braking");
    expect(phaseToSoundtrackStage("S2_BOOST")).toBe("p64-approach");
    expect(phaseToSoundtrackStage("S4B_BOOST")).toBe("p65-terminal");
    expect(phaseToSoundtrackStage("EARTH_ORBIT")).toBe("p68-tranquility");

    const engine = new PeriluneSoundEngine();
    engine.playStageSeparation(2);
    engine.playStageSeparation(3);
    engine.playStageSeparation(4);
    engine.dispose();
  });
});
