import { readFileSync } from "node:fs";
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
    const { engine } = processor as AudioWorkletProcessor & { engine: { g: Session } };
    function firstBarRhythm() {
      return engine.g.layers.map((voice) =>
        voice.notes[0].filter(([start]) => start < 16).map(([start]) => start)
      );
    }
    rig.layer("high_thrust", true);
    expect(rig.snapshot().loop).toEqual([1, 16]);
    expect(render(1)).toBeGreaterThan(0.001);
    const eighths = [0, 2, 4, 6, 8, 10, 12, 14];
    expect(firstBarRhythm()).toEqual([eighths, eighths, [0, 4, 8, 12]]);
    rig.state("launch-climb", { keepLayers: true });
    render(2); // Pass the quantized instrument and drum swap at 112 BPM.
    expect(render(1)).toBeGreaterThan(0.001);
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
    expect(firstBarRhythm()).toEqual([[0], [4, 12], [0, 9]]);

    // Inspect the loaded graph, not the entire patch library. Count the console
    // and sends too. Limit oscillator copies separately from note polyphony.
    const sources = new Set<string>();
    for (const state of rig.list().states) {
      rig.state(state, { quantize: "immediate", fade: 0, steps: [] });
      expect(render(0.25), state).toBeGreaterThan(0.001);
      const parts = [engine.g, ...engine.g.layers];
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
