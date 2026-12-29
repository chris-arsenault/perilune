import { LAUNCH_COUNTDOWN_SEC, type CrewTapeEvent, type ObservatorySnapshot } from "../contracts";
import { formatGet } from "../contracts/crew";
import { radioClips, type RadioCue } from "./radioClips";

function landed(s: ObservatorySnapshot): boolean {
  return (
    s.vehicle.touchdownStatus === "LANDED_NOMINAL" || s.vehicle.touchdownStatus === "LANDED_HARD"
  );
}

/** Only transitions in the observed flight can open the loop. A checkpoint is a baseline. */
export function radioCue(prev: ObservatorySnapshot, s: ObservatorySnapshot): RadioCue | null {
  const a = prev.launch,
    b = s.launch;
  if (a && b) {
    if (s.phase === "EARTH_ORBIT" && prev.phase !== s.phase) return "orbit";
    if (a.lesAttached && !b.lesAttached) return "escapeTower";
    if (a.interstageAttached && !b.interstageAttached) return "skirt";
    if (a.activeStage === 1 && b.activeStage === 2) return "staging";
    if (!a.centerEngineCutoff && b.centerEngineCutoff) {
      if (b.activeStage === 1) return "inboard";
      if (b.activeStage === 2) return "secondInboard";
    }
    if (!a.towerCleared && b.towerCleared) return "tower";
    if (!a.holdDownReleased && b.holdDownReleased) return "liftoff";
  }
  if (s.activeCrewCallout?.id !== prev.activeCrewCallout?.id) {
    if (s.activeCrewCallout?.id === "cont-tli_go") return "tli";
    if (s.activeCrewCallout?.id === "ascent-ascent_insertion") return "insertion";
  }
  if (prev.mission && !prev.mission.propellants.lmUndocked && s.mission?.propellants.lmUndocked)
    return "undock";
  if (s.stage?.id === "POWERED_DESCENT") {
    if (landed(s) && !landed(prev)) return "landed";
    if (landed(s)) return null;
    if (s.vehicle.contactLight && !prev.vehicle.contactLight) return "contact";
    const alarm = s.agc.dsky;
    if (alarm.alarmCount > prev.agc.dsky.alarmCount) {
      if (alarm.alarmCode === 0o1202) return "alarm1202";
      if (alarm.alarmCode === 0o1201) return "alarm1201";
    }
    if (s.phase === "P64_APPROACH" && prev.phase !== s.phase) return "approach";
    if (
      prev.phase === "P64_APPROACH" &&
      (s.phase === "P65_AUTO_LAND" || s.phase === "P66_TERMINAL") &&
      s.vehicle.radar.dataGood
    )
      return "go";
    if (s.vehicle.radar.dataGood && !prev.vehicle.radar.dataGood) return "radar";
    if (s.vehicle.dps.ignited && !prev.vehicle.dps.ignited && s.phase === "P63_BRAKING")
      return "ignition";
  }
  if (s.ascent?.apsIgnited && !prev.ascent?.apsIgnited) return "ascent";
  if (s.reentry?.splashedDown && !prev.reentry?.splashedDown) return "splash";
  if (s.reentry?.mainChutesDeployed && !prev.reentry?.mainChutesDeployed) return "mains";
  return null;
}

/** One voice at natural speed, with subtitles on the same pausable audio clock.
 * A new event supersedes old traffic even if time warp compressed the interval.
 */
export class MissionRadio {
  private buffer: AudioBuffer | null = null;
  private source: AudioBufferSourceNode | null = null;
  private sourceEpoch = 0;
  private countdownResumeAt = 0;
  private active: RadioCue | null = null;
  private elapsed = 0;
  private lastTime = 0;
  private caption: CrewTapeEvent | null = null;
  private readonly heard = new Set<RadioCue>();

  // Decode during the introduction, before the first user gesture. An offline
  // context needs no speakers or autoplay permission. Fall back to the live
  // context at unlock on browsers without an offline decoder.
  private loading = false;

  public constructor(private readonly onPlaybackChange?: (playing: boolean) => void) {}

  public async load(ctx?: AudioContext): Promise<void> {
    if (this.buffer || this.loading || (!ctx && typeof OfflineAudioContext === "undefined")) return;
    this.loading = true;
    try {
      const response = await fetch(new URL("./apollo11.mp3", import.meta.url));
      if (!response.ok) throw new Error(String(response.status));
      const decoder = ctx ?? new OfflineAudioContext(1, 1, 16000);
      this.buffer = await decoder.decodeAudioData(await response.arrayBuffer());
    } catch (error) {
      console.warn("Apollo 11 radio unavailable. Continuing with captions.", error);
    } finally {
      this.loading = false;
    }
  }

  private stop(): void {
    if (!this.source) return;
    this.source.onended = null;
    this.source.stop();
    this.source.disconnect();
    this.source = null;
    this.onPlaybackChange?.(false);
  }

  public reset(): void {
    this.stop();
    this.heard.clear();
    this.countdownResumeAt = 0;
    this.active = null;
    this.caption = null;
  }

  public update(
    prev: ObservatorySnapshot | null,
    s: ObservatorySnapshot,
    now: number,
    output: GainNode | null
  ): CrewTapeEvent | null {
    if (!prev) this.reset();
    const blocked =
      s.phase === "ABORT" ||
      s.vehicle.touchdownStatus === "CRASHED" ||
      s.vehicle.touchdownStatus === "ABORTED" ||
      s.reentry?.commBlackout ||
      s.cislunar?.losBehindMoon;
    if (blocked) {
      this.stop();
      this.active = null;
      this.caption = null;
      return null;
    }
    if (prev && !prev.paused) this.elapsed += Math.max(0, now - this.lastTime);
    this.lastTime = now;
    // At high warp, the feet can settle before Aldrin finishes "Contact light".
    // Let him finish, then check that the vehicle really did land.
    const finishingContact = this.active === "contact" && (landed(s) || s.phase === "SURFACE_STAY");
    let cue = finishingContact
      ? this.elapsed >= radioClips.contact.duration
        ? "landed"
        : null
      : prev && radioCue(prev, s);
    if (s.phase === "PRE_LAUNCH" && s.launch && s.vehicle.missionTimeSec < 0) {
      cue = "countdown";
    }
    // King's call and Armstrong's clock acknowledgement overlap on separate
    // tapes. Keep both intelligible unless tower clearance has already won.
    if (
      !cue &&
      this.active === "liftoff" &&
      this.elapsed >= radioClips.liftoff.duration &&
      s.launch?.holdDownReleased &&
      !s.launch.towerCleared
    ) {
      cue = "clock";
    }
    if (cue && !this.heard.has(cue)) {
      this.stop();
      this.heard.add(cue);
      this.active = cue;
      this.elapsed = 0;
      this.caption = null;
    }
    // Unlike a normal transmission, a spoken countdown has to agree with
    // the pad clock. Seek on resume or drift and use captions alone in warp.
    const counting = this.active === "countdown";
    if (counting) {
      const offset = Math.max(0, LAUNCH_COUNTDOWN_SEC + s.vehicle.missionTimeSec);
      const played = now - this.sourceEpoch;
      // Busy browsers can report audio time in bursts. Keep the continuous
      // recording through transient jitter up to half a countdown beat.
      if (this.source && Math.abs(offset - played) > 0.5) {
        // A stalled worker can leave the voice ahead. Wait for the pad to
        // catch up instead of rewinding into an already spoken number.
        this.countdownResumeAt = played;
        this.stop();
      }
      this.elapsed = offset;
    }
    // The initial worker snapshot can arrive just before the intro pauses it.
    const audible =
      !s.paused &&
      (!counting || (prev !== null && s.timeScale === 1 && this.elapsed >= this.countdownResumeAt));
    if (!audible) this.stop();
    if (this.active) {
      const clip = radioClips[this.active];
      if (this.elapsed < clip.duration) {
        if (!this.source && audible && this.buffer && output) {
          const source = output.context.createBufferSource();
          source.buffer = this.buffer;
          source.connect(output);
          source.start(0, clip.start + this.elapsed, clip.duration - this.elapsed);
          this.sourceEpoch = now - this.elapsed;
          this.source = source;
          // Release even if the worker stops sending snapshots. Keep the
          // playhead until the next update so the last syllable can't restart.
          source.onended = () => {
            if (this.source === source) this.onPlaybackChange?.(false);
          };
          this.onPlaybackChange?.(true);
        }
        const line = clip.lines.findLast(([at]) => at <= this.elapsed);
        if (!line) return null;
        const [at, speaker, text] = line;
        const id = `radio-${this.active}-${at}`;
        if (this.caption?.id !== id) {
          this.caption = {
            id,
            speaker,
            text,
            highlight: true,
            missionTimeSec: s.simTimeSec,
            getLabel: formatGet(s.vehicle.getSec),
          };
        }
        return this.caption;
      }
      this.stop();
      this.active = null;
      this.caption = null;
    }
    // Other simulated milestones have text only. Never re-show a displaced
    // line after a transmission, or announce ascent on arrival at the surface.
    const line = s.activeCrewCallout;
    if (!line || line.id === "ascent-surface_stay") return null;
    if (line.id !== prev?.activeCrewCallout?.id) this.caption = line;
    return this.caption?.id === line.id ? this.caption : null;
  }
}
