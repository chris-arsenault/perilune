import { readFileSync } from "node:fs";
import { createRig } from "voltaflora/rig";
import { expect, it, vi } from "vitest";
import { APOLLO11_MISSION_RIG_DOCUMENT } from "./trackDocuments";

// Run the installed processor and compiled DSP in-process. Only the browser
// message ports and audio clock are simulated. A rig snapshot alone can report
// a successful state change even after the render thread has gone silent.
it("renders through the Cape Ignition to Upper Atmosphere swap", async () => {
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
    rig.layer("high_thrust", true);
    expect(rig.snapshot().loop).toEqual([1, 16]);
    expect(render(1)).toBeGreaterThan(0.001);
    rig.state("launch-climb", { keepLayers: true });
    render(2); // Pass the quantized instrument and drum swap at 2.5 s.
    expect(render(1)).toBeGreaterThan(0.001);
    // A missing melodic pattern bank leaves the old score playing.
    const { engine } = processor as AudioWorkletProcessor & {
      engine: { g: { patterns: { order: number[] }; drumPatterns: { order: number[] } } };
    };
    expect(engine.g.patterns.order).toEqual(rig.snapshot().slots.inst[1]?.pattern);
    expect(engine.g.drumPatterns.order).toEqual(rig.snapshot().slots.drums.pattern);
  } finally {
    rig.dispose();
    vi.unstubAllGlobals();
  }
}, 20000);
