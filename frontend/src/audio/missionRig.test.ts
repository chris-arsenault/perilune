import { readFileSync } from "node:fs";
import type { Events } from "../../node_modules/voltaflora/src/engine/events";
import type { Session } from "../../node_modules/voltaflora/src/engine/model";
import { createRig } from "voltaflora/rig";
import { expect, it, vi } from "vitest";
import { APOLLO11_MISSION_RIG_DOCUMENT } from "./trackDocuments";

// Run the installed processor and compiled DSP in-process. Only the browser
// message ports and audio clock are simulated. A rig snapshot alone can report
// a successful state change even after the render thread has gone silent.
it("renders through staging and keeps each live arrangement within the voice budget", async () => {
  const sampleRate = 24000;
  let Processor!: new (options: AudioWorkletNodeOptions) => AudioWorkletProcessor;
  let processor!: AudioWorkletProcessor;
  const context = {
    state: "running",
    sampleRate,
    audioWorklet: {
      addModule: () => import("../../node_modules/voltaflora/src/audio/processor.ts"),
    },
  } as unknown as AudioContext;
  const wasm = readFileSync("node_modules/voltaflora/src/audio/wasm/dsp_kernel.wasm");
  vi.stubGlobal(
    "fetch",
    async () => new Response(wasm, { headers: { "Content-Type": "application/wasm" } })
  );
  vi.stubGlobal("sampleRate", sampleRate);
  vi.stubGlobal(
    "AudioWorkletProcessor",
    class {
      port = { postMessage: vi.fn() };
    }
  );
  vi.stubGlobal("registerProcessor", (_name: string, ctor: typeof Processor) => {
    Processor = ctor;
  });
  vi.stubGlobal(
    "AudioWorkletNode",
    class extends EventTarget {
      context = context;
      connect = vi.fn();
      disconnect = vi.fn();
      port = {
        postMessage: (data: unknown) =>
          processor.port.onmessage?.(new MessageEvent("message", { data: structuredClone(data) })),
      };
      constructor(_ctx: AudioContext, _name: string, options: AudioWorkletNodeOptions) {
        super();
        processor = new Processor(options);
      }
    }
  );

  const rig = createRig({ document: APOLLO11_MISSION_RIG_DOCUMENT, context });
  const left = new Float32Array(128);
  const outputs = [[left, new Float32Array(128)]];
  function render(seconds: number) {
    let energy = 0;
    for (let i = 0; i < sampleRate * seconds; i += left.length) {
      processor.process([], outputs);
      for (const x of left) energy += x * x;
    }
    return Math.sqrt(energy / (sampleRate * seconds));
  }
  try {
    await rig.play("launch-ascent");
    const { engine } = processor as AudioWorkletProcessor & {
      engine: { g: Session; parts: { events: Events }[] };
    };
    // Read the score through the worklet's active mapping, including after swaps.
    function pitches(part: number, ...notes: number[]) {
      return notes.map((note) => engine.parts[part - 1].events.effectivePitch(note, "score"));
    }
    function firstBarRhythm() {
      return engine.g.layers.map((voice) =>
        voice.notes[0].filter(([start]) => start < 16).map(([start]) => start)
      );
    }
    rig.layer("high_thrust", true);
    expect(rig.snapshot().loop).toEqual([1, 16]);
    expect(render(1)).toBeGreaterThan(0.001);
    expect(pitches(1, 55, 66)).toEqual([55, 65]); // G Mixolydian
    const eighths = [0, 2, 4, 6, 8, 10, 12, 14];
    expect(firstBarRhythm()).toEqual([eighths, eighths, [0, 4, 8, 12]]);
    rig.state("launch-climb", { keepLayers: true });
    expect(pitches(1, 66)).toEqual([65]); // Remain in the old mode until the bar.
    render(2); // Pass the quantized instrument and drum swap at 112 BPM.
    expect(render(1)).toBeGreaterThan(0.001);
    for (const part of [1, 2, 3, 4]) {
      expect(pitches(part, 48, 66)).toEqual([50, 68]); // C Lydian to D Lydian
    }
    expect(firstBarRhythm()).toEqual([
      [0, 8, 14],
      [0, 3, 6, 8, 12],
      [0, 6, 11],
    ]);
    // A missing melodic pattern bank leaves the old score playing.
    expect(engine.g.patterns.order).toEqual(rig.snapshot().slots.inst[1]?.pattern);
    expect(engine.g.drumPatterns.order).toEqual(rig.snapshot().slots.drums.pattern);
    rig.state("launch-orbit", { quantize: "immediate", fade: 0, steps: [] });
    expect(render(0.5)).toBeGreaterThan(0.001);
    expect(pitches(1, 55, 66)).toEqual([55, 66]); // Clear the climb's shift.
    expect(firstBarRhythm()).toEqual([[0], [4, 12], [0, 9]]);

    // Inspect the loaded graph, not the entire patch library. Count the console
    // and sends too. Limit oscillator copies separately from note polyphony.
    const sources = new Set<string>();
    for (const state of rig.list().states) {
      rig.state(state, { quantize: "immediate", fade: 0, steps: [] });
      expect(render(0.25), state).toBeGreaterThan(0.001);
      const parts = [engine.g, ...engine.g.layers];
      if (state === "descent-terminal") {
        expect(pitches(3, 62, 64, 65)).toEqual([62, 63, 65]); // D Phrygian
      } else if (state === "descent-tranquility") {
        expect(pitches(3, 62, 64, 66)).toEqual([62, 64, 66]); // D major
      } else if (state === "return-reentry") {
        expect(pitches(1, 59)).toEqual([59]);
        rig.layer("comm_blackout", true);
        render(2.5);
        expect(pitches(1, 59)).toEqual([58]); // B falls to Bb during blackout.
        rig.layer("comm_blackout", false);
        render(2.5);
        expect(pitches(1, 59)).toEqual([59]);
      } else if (state === "return-splashdown") {
        expect(pitches(3, 67, 71, 74)).toEqual([69, 73, 76]); // G major to A major
      }
      if (parts[3].nodes.some((node) => node.t === "kick")) {
        expect(engine.parts[3].events.keyMap, state).toBeNull();
      }
      expect(
        parts.map((part) => part.settings.voices),
        state
      ).toEqual([4, 1, 2, 1]);
      const nodes = parts.flatMap((part) => part.nodes);
      expect(nodes.length, state).toBeLessThanOrEqual(32);
      for (const node of nodes) {
        expect(node.local?.count ?? 1, state).toBeLessThanOrEqual(2);
        sources.add(node.t);
      }
      expect(
        parts.every((part) => part.notes[0].length > 0),
        state
      ).toBe(true);
    }
    for (const type of ["string", "complex", "formant", "kick", "fold"]) {
      expect(sources.has(type), type).toBe(true);
    }
  } finally {
    rig.dispose();
    vi.unstubAllGlobals();
  }
}, 45000);
