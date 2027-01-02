/**
 * Pure-TS unit tests for the standalone `perilune/vector` HD 2D/3D engine:
 *   - `types.ts`: `hexToRgba`, `withAlpha`
 *   - `math.ts`: `mat4Ortho`, `mat4OrthoViewport`, `createOrtho2DViewport`
 *   - `lineBuffer.ts`: 2D `LineSegmentBatch` wrappers & `FillBatch`
 *   - `primitives.ts`: generic 3D wireframe & solid mesh primitives
 *   - `bloomPipeline.ts`: 2D/3D option defaults, `anamorphicEnabled`, AgX uniforms
 *   - `linePipeline.ts`: `VectorLinePipeline` & `VectorFillPipeline` (`depthTest: false`)
 *   - `vectorCanvas.ts`: unsupported WebGL2 fallback, frame lifecycle, context lost/restored
 */

import { describe, expect, it } from "vitest";
import {
  BloomPipeline,
  DEFAULT_2D_HDR_COMPOSITE_OPTIONS,
  DEFAULT_3D_HDR_COMPOSITE_OPTIONS,
  FILL_VERTEX_STRIDE_FLOATS,
  FLAT_FILL_FS,
  FLAT_FILL_VS,
  FillBatch,
  HDR_FILMIC_COMPOSITE_FS,
  LINE_INSTANCE_STRIDE_FLOATS,
  LineSegmentBatch,
  SolidMeshBuilder,
  VectorFillPipeline,
  VectorLinePipeline,
  addSolidBox,
  addSolidFrustum,
  createHdrCompositeOptions,
  createOrtho2DViewport,
  createVectorCanvas,
  hexToRgba,
  mat4Ortho,
  mat4OrthoViewport,
  mat4TransformPoint4,
  pushWireBox,
  pushWireFrustumZ,
  withAlpha,
  type Rgba,
  type Vec2,
} from "./index";

interface MockGlTracker {
  gl: WebGL2RenderingContext;
  createdPrograms: number;
  deletedPrograms: number;
  createdVaos: number;
  deletedVaos: number;
  createdBuffers: number;
  deletedBuffers: number;
  createdFbos: number;
  deletedFbos: number;
  createdTextures: number;
  deletedTextures: number;
  createdRenderbuffers: number;
  deletedRenderbuffers: number;
  drawArraysCalls: number;
  drawArraysInstancedCalls: number;
  uniform1fHistory: Map<string, number[]>;
  disabledCaps: number[];
  enabledCaps: number[];
  depthMaskHistory: boolean[];
  boundFramebuffers: Array<WebGLFramebuffer | null>;
  setContextLost(lost: boolean): void;
}

function makeMockWebGL2Context(
  opts: { colorBufferFloat?: boolean; failAllFbos?: boolean } = {}
): MockGlTracker {
  const colorBufferFloat = opts.colorBufferFloat ?? true;
  const failAllFbos = opts.failAllFbos ?? false;

  let contextLost = false;
  let nextId = 1;
  const uniformNames = new Map<object, string>();
  const uniform1fHistory = new Map<string, number[]>();
  const disabledCaps: number[] = [];
  const enabledCaps: number[] = [];
  const depthMaskHistory: boolean[] = [];
  const boundFramebuffers: Array<WebGLFramebuffer | null> = [];

  const tracker: MockGlTracker = {
    gl: null as unknown as WebGL2RenderingContext,
    createdPrograms: 0,
    deletedPrograms: 0,
    createdVaos: 0,
    deletedVaos: 0,
    createdBuffers: 0,
    deletedBuffers: 0,
    createdFbos: 0,
    deletedFbos: 0,
    createdTextures: 0,
    deletedTextures: 0,
    createdRenderbuffers: 0,
    deletedRenderbuffers: 0,
    drawArraysCalls: 0,
    drawArraysInstancedCalls: 0,
    uniform1fHistory,
    disabledCaps,
    enabledCaps,
    depthMaskHistory,
    boundFramebuffers,
    setContextLost(lost: boolean) {
      contextLost = lost;
    },
  };

  const mock = {
    VERTEX_SHADER: 0x8b31,
    FRAGMENT_SHADER: 0x8b30,
    COMPILE_STATUS: 0x8b81,
    LINK_STATUS: 0x8b82,
    ARRAY_BUFFER: 0x8892,
    ELEMENT_ARRAY_BUFFER: 0x8893,
    STATIC_DRAW: 0x88e4,
    DYNAMIC_DRAW: 0x88e8,
    FLOAT: 0x1406,
    UNSIGNED_BYTE: 0x1401,
    HALF_FLOAT: 0x140b,
    TRIANGLES: 0x0004,
    TEXTURE_2D: 0x0de1,
    TEXTURE0: 0x84c0,
    TEXTURE_MIN_FILTER: 0x2801,
    TEXTURE_MAG_FILTER: 0x2800,
    TEXTURE_WRAP_S: 0x2802,
    TEXTURE_WRAP_T: 0x2803,
    LINEAR: 0x2601,
    CLAMP_TO_EDGE: 0x812f,
    RGBA: 0x1908,
    RGBA8: 0x8058,
    RGBA16F: 0x881a,
    FRAMEBUFFER: 0x8d40,
    RENDERBUFFER: 0x8d41,
    COLOR_ATTACHMENT0: 0x8ce0,
    DEPTH_ATTACHMENT: 0x8d00,
    DEPTH_COMPONENT24: 0x81a6,
    FRAMEBUFFER_COMPLETE: 0x8cd5,
    FRAMEBUFFER_INCOMPLETE_ATTACHMENT: 0x8cd6,
    COLOR_BUFFER_BIT: 0x4000,
    DEPTH_BUFFER_BIT: 0x0100,
    DEPTH_TEST: 0x0b71,
    CULL_FACE: 0x0b44,
    BLEND: 0x0be2,
    ONE: 1,
    SRC_ALPHA: 0x0302,
    ONE_MINUS_SRC_ALPHA: 0x0303,

    isContextLost: () => contextLost,
    getExtension: (name: string) => {
      if (name === "EXT_color_buffer_float") {
        return colorBufferFloat ? {} : null;
      }
      return {};
    },
    createShader: () => ({ id: nextId++ }),
    shaderSource: () => {},
    compileShader: () => {},
    getShaderParameter: () => true,
    getShaderInfoLog: () => "",
    deleteShader: () => {},
    createProgram: () => {
      tracker.createdPrograms += 1;
      return { id: nextId++ };
    },
    attachShader: () => {},
    linkProgram: () => {},
    getProgramParameter: () => true,
    getProgramInfoLog: () => "",
    deleteProgram: () => {
      tracker.deletedPrograms += 1;
    },
    useProgram: () => {},
    getUniformLocation: (_prog: unknown, name: string) => {
      const loc = { id: nextId++, name };
      uniformNames.set(loc, name);
      return loc;
    },
    uniform1i: () => {},
    uniform1f: (loc: object | null, val: number) => {
      if (!loc) return;
      const name = uniformNames.get(loc);
      if (!name) return;
      const list = uniform1fHistory.get(name) ?? [];
      list.push(val);
      uniform1fHistory.set(name, list);
    },
    uniform2f: () => {},
    uniform3f: () => {},
    uniformMatrix4fv: () => {},
    createVertexArray: () => {
      tracker.createdVaos += 1;
      return { id: nextId++ };
    },
    deleteVertexArray: () => {
      tracker.deletedVaos += 1;
    },
    bindVertexArray: () => {},
    createBuffer: () => {
      tracker.createdBuffers += 1;
      return { id: nextId++ };
    },
    deleteBuffer: () => {
      tracker.deletedBuffers += 1;
    },
    bindBuffer: () => {},
    bufferData: () => {},
    bufferSubData: () => {},
    enableVertexAttribArray: () => {},
    vertexAttribPointer: () => {},
    vertexAttribDivisor: () => {},
    createTexture: () => {
      tracker.createdTextures += 1;
      return { id: nextId++ };
    },
    deleteTexture: () => {
      tracker.deletedTextures += 1;
    },
    activeTexture: () => {},
    bindTexture: () => {},
    texImage2D: () => {},
    texParameteri: () => {},
    createFramebuffer: () => {
      tracker.createdFbos += 1;
      return { id: nextId++ };
    },
    deleteFramebuffer: () => {
      tracker.deletedFbos += 1;
    },
    bindFramebuffer: (_target: number, fb: WebGLFramebuffer | null) => {
      boundFramebuffers.push(fb);
    },
    framebufferTexture2D: () => {},
    createRenderbuffer: () => {
      tracker.createdRenderbuffers += 1;
      return { id: nextId++ };
    },
    deleteRenderbuffer: () => {
      tracker.deletedRenderbuffers += 1;
    },
    bindRenderbuffer: () => {},
    renderbufferStorage: () => {},
    framebufferRenderbuffer: () => {},
    checkFramebufferStatus: () => (failAllFbos ? 0x8cd6 : 0x8cd5),
    viewport: () => {},
    clearColor: () => {},
    clearDepth: () => {},
    clear: () => {},
    colorMask: () => {},
    depthMask: (flag: boolean) => {
      depthMaskHistory.push(flag);
    },
    enable: (cap: number) => {
      enabledCaps.push(cap);
    },
    disable: (cap: number) => {
      disabledCaps.push(cap);
    },
    blendFunc: () => {},
    drawArrays: () => {
      tracker.drawArraysCalls += 1;
    },
    drawArraysInstanced: () => {
      tracker.drawArraysInstancedCalls += 1;
    },
  };

  tracker.gl = mock as unknown as WebGL2RenderingContext;
  return tracker;
}

interface StubCanvasHandle {
  canvas: HTMLCanvasElement;
  listenerCount(type: string): number;
  dispatch(type: string): { defaultPrevented: boolean };
}

function makeStubCanvas(
  gl: WebGL2RenderingContext | null,
  width = 800,
  height = 600
): StubCanvasHandle {
  const listeners = new Map<string, Set<(event: Event) => void>>();
  const canvas = {
    width,
    height,
    clientWidth: width,
    clientHeight: height,
    getContext: (contextId: string) => (contextId === "webgl2" ? gl : null),
    addEventListener: (type: string, fn: (event: Event) => void) => {
      const set = listeners.get(type) ?? new Set<(event: Event) => void>();
      set.add(fn);
      listeners.set(type, set);
    },
    removeEventListener: (type: string, fn: (event: Event) => void) => {
      listeners.get(type)?.delete(fn);
    },
  } as unknown as HTMLCanvasElement;

  return {
    canvas,
    listenerCount(type: string): number {
      return listeners.get(type)?.size ?? 0;
    },
    dispatch(type: string): { defaultPrevented: boolean } {
      let defaultPrevented = false;
      const evt = {
        preventDefault() {
          defaultPrevented = true;
        },
      } as unknown as Event;
      for (const fn of listeners.get(type) ?? []) {
        fn(evt);
      }
      return { defaultPrevented };
    },
  };
}

describe("vector-engine types", () => {
  it("parses 6-digit and 3-digit hex colors and updates alpha cleanly", () => {
    const cyan = hexToRgba("#38e8ff", 0.75);
    expect(cyan[0]).toBeCloseTo(0x38 / 255, 6);
    expect(cyan[1]).toBeCloseTo(0xe8 / 255, 6);
    expect(cyan[2]).toBeCloseTo(1.0, 6);
    expect(cyan[3]).toBe(0.75);

    const shortRed = hexToRgba("f08");
    expect(shortRed).toEqual([1, 0, 0x88 / 255, 1]);

    const faded = withAlpha(cyan, 0.25);
    expect(faded).toEqual([cyan[0], cyan[1], cyan[2], 0.25]);
  });
});

describe("vector-engine mat4Ortho & 2D orthographic viewport helpers", () => {
  it("maps top-left CSS pixel coordinates and Cartesian coordinates accurately to WebGL2 NDC", () => {
    // Top-left CSS pixel space (0..800, 0..600 with +Y down)
    const cssOrtho = mat4Ortho(0, 800, 600, 0, -1, 1);
    const tl = mat4TransformPoint4(cssOrtho, [0, 0, 0]);
    const br = mat4TransformPoint4(cssOrtho, [800, 600, 0]);
    const mid = mat4TransformPoint4(cssOrtho, [400, 300, 0]);
    expect(tl[0]).toBeCloseTo(-1, 5);
    expect(tl[1]).toBeCloseTo(1, 5);
    expect(tl[2]).toBeCloseTo(0, 5);
    expect(tl[3]).toBeCloseTo(1, 5);
    expect(br[0]).toBeCloseTo(1, 5);
    expect(br[1]).toBeCloseTo(-1, 5);
    expect(mid[0]).toBeCloseTo(0, 5);
    expect(mid[1]).toBeCloseTo(0, 5);

    // Near/far Z mapping: z = -near -> -1, z = -far -> +1
    const zOrtho = mat4Ortho(-10, 10, -10, 10, 2, 10);
    expect(mat4TransformPoint4(zOrtho, [0, 0, -2])[2]).toBeCloseTo(-1, 5);
    expect(mat4TransformPoint4(zOrtho, [0, 0, -10])[2]).toBeCloseTo(1, 5);

    // Degenerate zero-span bounds fall back cleanly to identity without NaN
    const degen = mat4Ortho(5, 5, 0, 100);
    for (let i = 0; i < 16; i++) {
      expect(Number.isFinite(degen[i])).toBe(true);
    }
    expect(degen[0]).toBe(1);
    expect(degen[15]).toBe(1);
  });

  it("round-trips worldToScreen and screenToWorld across top-left, bottom-left, and center modes", () => {
    const modes = ["top-left", "bottom-left", "center"] as const;
    for (const origin of modes) {
      const vp = createOrtho2DViewport({
        width: 1000,
        height: 500,
        center: [25, -40],
        zoom: 2.5,
        origin,
      });

      const direct = mat4OrthoViewport({
        width: 1000,
        height: 500,
        center: [25, -40],
        zoom: 2.5,
        origin,
      });
      expect(Array.from(vp.matrix)).toEqual(Array.from(direct));

      const sampleWorld: Vec2 = [42.5, -18.25];
      const screen = vp.worldToScreen(sampleWorld);
      const back = vp.screenToWorld(screen);
      expect(back[0]).toBeCloseTo(sampleWorld[0], 5);
      expect(back[1]).toBeCloseTo(sampleWorld[1], 5);

      // Verify NDC consistency with screen pixel coordinates
      const ndc = mat4TransformPoint4(vp.matrix, [sampleWorld[0], sampleWorld[1], 0]);
      const screenFromNdcX = (ndc[0] * 0.5 + 0.5) * 1000;
      const screenFromNdcY = (0.5 - ndc[1] * 0.5) * 500;
      expect(screen[0]).toBeCloseTo(screenFromNdcX, 4);
      expect(screen[1]).toBeCloseTo(screenFromNdcY, 4);
    }

    // Center mode maps `center` directly to viewport center (500, 250)
    const centered = createOrtho2DViewport({
      width: 1000,
      height: 500,
      center: [12, 34],
      zoom: 4,
      origin: "center",
    });
    expect(centered.worldToScreen([12, 34])).toEqual([500, 250]);
  });
});

describe("vector-engine 2D LineSegmentBatch wrappers & FillBatch", () => {
  const cyan: Rgba = hexToRgba("#38e8ff", 0.9);
  const amber: Rgba = hexToRgba("#ff9e2c", 0.8);

  it("emits crisp finite 2D segments across all 2D LineSegmentBatch convenience wrappers", () => {
    const batch = new LineSegmentBatch(16);

    batch.pushSegment2D([0, 0], [10, 20], cyan, 2.0, 0.5, 0.25);
    expect(batch.segmentCount).toBe(1);
    const v0 = batch.getDataView();
    expect(v0[0]).toBe(0);
    expect(v0[1]).toBe(0);
    expect(v0[2]).toBe(0.25);
    expect(v0[3]).toBe(10);
    expect(v0[4]).toBe(20);
    expect(v0[5]).toBe(0.25);
    expect(v0[10]).toBe(2.0);
    expect(v0[11]).toBe(0.5);

    // Open vs closed polyline2D
    batch.reset();
    const tri: Vec2[] = [
      [0, 0],
      [10, 0],
      [5, 8],
    ];
    batch.pushPolyline2D(tri, cyan, 1.5, 0, false);
    expect(batch.segmentCount).toBe(2);
    batch.pushPolygon2D(tri, amber, 1.5, 0.3);
    expect(batch.segmentCount).toBe(5);

    // Dashed polyline2D: length 100 with dash=10, gap=10 -> 5 dashes
    batch.reset();
    batch.pushDashedPolyline2D(
      [
        [0, 0],
        [100, 0],
      ],
      cyan,
      1.6,
      0.4,
      10,
      10
    );
    expect(batch.segmentCount).toBe(5);

    // Rect2D -> 4 edges
    batch.reset();
    batch.pushRect2D(10, 20, 40, 30, cyan, 1.8, 0.2, -0.1);
    expect(batch.segmentCount).toBe(4);
    expect(batch.getDataView().length).toBe(4 * LINE_INSTANCE_STRIDE_FLOATS);

    // Circle2D -> exact segment count
    batch.reset();
    batch.pushCircle2D([50, 50], 25, 32, cyan, 1.4, 0.6);
    expect(batch.segmentCount).toBe(32);

    // Arc2D -> exact segment count, endpoints on arc radius
    batch.reset();
    batch.pushArc2D([0, 0], 10, 0, Math.PI * 0.5, 8, amber, 1.5, 0.4, 0.1);
    expect(batch.segmentCount).toBe(8);
    const arcData = batch.getDataView();
    expect(arcData[0]).toBeCloseTo(10, 5);
    expect(arcData[1]).toBeCloseTo(0, 5);
    const lastOffset = 7 * LINE_INSTANCE_STRIDE_FLOATS;
    expect(arcData[lastOffset + 3]).toBeCloseTo(0, 5);
    expect(arcData[lastOffset + 4]).toBeCloseTo(10, 5);

    for (let i = 0; i < arcData.length; i++) {
      expect(Number.isFinite(arcData[i])).toBe(true);
    }
  });

  it("packs per-vertex colored 2D/3D triangles with glowWeight in FillBatch and auto-grows cleanly", () => {
    const fills = new FillBatch(24);

    fills.pushTriangle([0, 0, 0], [1, 0, 0], [0, 1, 0], cyan, 0.75);
    expect(fills.vertexCount).toBe(3);
    expect(fills.triangleCount).toBe(1);

    const view = fills.getDataView();
    expect(view.length).toBe(3 * FILL_VERTEX_STRIDE_FLOATS);
    expect(view[7]).toBeCloseTo(0.75, 5);

    fills.pushTriangleColors([0, 0, 0], cyan, [1, 0, 0], amber, [0, 1, 0], cyan, 0.1, 0.9, 0.2);
    expect(fills.triangleCount).toBe(2);
    expect(fills.getDataView()[3 * FILL_VERTEX_STRIDE_FLOATS + 7]).toBeCloseTo(0.1, 5);
    expect(fills.getDataView()[4 * FILL_VERTEX_STRIDE_FLOATS + 7]).toBeCloseTo(0.9, 5);

    fills.reset();
    expect(fills.vertexCount).toBe(0);

    fills.pushTriangle2D([0, 0], [5, 0], [0, 5], cyan, 0.2);
    fills.pushQuad2D([0, 0], [10, 0], [10, 10], [0, 10], amber, 0.4);
    fills.pushRect2D(20, 30, 15, 25, cyan, 0.5);
    fills.pushCircle2D([0, 0], 12, 16, amber, 0.8);
    fills.pushPolygon2D(
      [
        [0, 0],
        [4, 0],
        [6, 3],
        [2, 5],
        [-1, 2],
      ],
      cyan,
      0.3
    );
    // 1 + 2 + 2 + 16 + 3 = 24 triangles = 72 vertices (triggers auto-grow past initial 24)
    expect(fills.triangleCount).toBe(24);
    expect(fills.vertexCount).toBe(72);

    const allData = fills.getDataView();
    for (let i = 0; i < allData.length; i++) {
      expect(Number.isFinite(allData[i])).toBe(true);
    }
  });

  it("builds generic 3D wireframe and solid mesh primitives cleanly", () => {
    const batch = new LineSegmentBatch();
    pushWireBox(batch, -1, 1, -2, 2, -3, 3, cyan, 1.5);
    expect(batch.segmentCount).toBe(12);

    pushWireFrustumZ(batch, {
      zBottom: 0,
      zTop: 4,
      rBottom: 2,
      rTop: 1,
      ringSegments: 16,
      ribCount: 4,
      ringColor: cyan,
      ringWidthPx: 1.4,
    });
    expect(batch.segmentCount).toBe(12 + 16 * 2 + 4);

    const builder = new SolidMeshBuilder();
    addSolidBox(builder, -1, 1, -1, 1, -1, 1);
    addSolidFrustum(builder, 0, 2, 1, 0.5, 12);
    const mesh = builder.build();
    expect(mesh.positions.length).toBeGreaterThan(0);
    expect(mesh.indices.length % 3).toBe(0);
  });
});

describe("vector-engine BloomPipeline options & VectorLinePipeline/VectorFillPipeline", () => {
  it("defaults 2D presets to anamorphicEnabled: false while preserving 3D defaults and configurable AgX uniforms", () => {
    expect(DEFAULT_2D_HDR_COMPOSITE_OPTIONS.anamorphicEnabled).toBe(false);
    expect(DEFAULT_3D_HDR_COMPOSITE_OPTIONS.anamorphicEnabled).toBe(true);
    expect(DEFAULT_3D_HDR_COMPOSITE_OPTIONS.agxDesaturation).toBe(1.0);
    expect(DEFAULT_3D_HDR_COMPOSITE_OPTIONS.agxShoulderKnee).toBe(0.82);

    const default2d = createHdrCompositeOptions();
    expect(default2d.anamorphicEnabled).toBe(false);
    const default3d = createHdrCompositeOptions(undefined, "3d");
    expect(default3d.anamorphicEnabled).toBe(true);

    // GLSL shader invariants
    expect(FLAT_FILL_VS.startsWith("#version 300 es")).toBe(true);
    expect(FLAT_FILL_FS.startsWith("#version 300 es")).toBe(true);
    expect(HDR_FILMIC_COMPOSITE_FS).toContain("uAgxDesaturation");
    expect(HDR_FILMIC_COMPOSITE_FS).toContain("uAgxShoulderKnee");
    expect(HDR_FILMIC_COMPOSITE_FS).not.toContain("pow(");
    expect(HDR_FILMIC_COMPOSITE_FS).not.toContain("normalize(");

    const mock = makeMockWebGL2Context({ colorBufferFloat: true });
    const bloom = new BloomPipeline(mock.gl);
    bloom.resize(800, 600);
    expect(bloom.beginSceneHdr()).toBe(true);
    expect(bloom.beginExtraction()).toBe(true);

    // Even if anamorphicIntensity > 0, anamorphicEnabled: false skips the streak pass (8 draws)
    const drawsBefore = mock.drawArraysCalls;
    mock.uniform1fHistory.clear();
    bloom.composeHdrFilmic(800, 600, {
      ...DEFAULT_2D_HDR_COMPOSITE_OPTIONS,
      bloomEnabled: true,
      bloomIntensity: 0.8,
      anamorphicEnabled: false,
      anamorphicIntensity: 0.9,
      agxDesaturation: 0.25,
      agxShoulderKnee: 0.9,
    });
    expect(mock.drawArraysCalls - drawsBefore).toBe(8);
    expect(mock.uniform1fHistory.get("uAnamorphicIntensity")).toEqual([0.0]);
    expect(mock.uniform1fHistory.get("uAgxDesaturation")).toEqual([0.25]);
    expect(mock.uniform1fHistory.get("uAgxShoulderKnee")).toEqual([0.9]);

    bloom.dispose();
    expect(mock.deletedPrograms).toBe(mock.createdPrograms);
    expect(mock.deletedFbos).toBe(mock.createdFbos);
    expect(mock.deletedTextures).toBe(mock.createdTextures);
    expect(mock.deletedRenderbuffers).toBe(mock.createdRenderbuffers);
    expect(mock.deletedVaos).toBe(mock.createdVaos);
  });

  it("supports depthTest: false on VectorLinePipeline and VectorFillPipeline with zero GPU leaks", () => {
    const mock = makeMockWebGL2Context();
    const lines = new VectorLinePipeline(mock.gl);
    const fills = new VectorFillPipeline(mock.gl);
    const lineBuf = lines.createLineBuffer();
    const fillBuf = fills.createFillBuffer();

    const lineBatch = new LineSegmentBatch();
    lineBatch.pushSegment2D([0, 0], [100, 100], hexToRgba("#38e8ff"), 2.0, 0.5);
    lineBuf.upload(lineBatch);

    const fillBatch = new FillBatch();
    fillBatch.pushRect2D(10, 10, 50, 50, hexToRgba("#ff9e2c", 0.5), 0.4);
    fillBuf.upload(fillBatch);

    const ortho = mat4Ortho(0, 800, 600, 0);
    mock.disabledCaps.length = 0;
    mock.depthMaskHistory.length = 0;

    fills.drawFills(fillBuf, {
      mvp: ortho,
      depthTest: false,
      blendMode: "alpha",
      bloomOnly: false,
    });
    lines.drawLines(lineBuf, {
      mvp: ortho,
      widthPxRes: 800,
      heightPxRes: 600,
      dpr: 1,
      depthTest: false,
      blendMode: "additive",
      bloomOnly: true,
    });

    expect(mock.disabledCaps.filter((c) => c === mock.gl.DEPTH_TEST).length).toBe(2);
    expect(mock.depthMaskHistory).toEqual([false, false]);
    expect(mock.drawArraysCalls).toBe(1);
    expect(mock.drawArraysInstancedCalls).toBe(1);

    lineBuf.dispose();
    fillBuf.dispose();
    lines.dispose();
    fills.dispose();

    expect(mock.deletedPrograms).toBe(mock.createdPrograms);
    expect(mock.deletedVaos).toBe(mock.createdVaos);
    expect(mock.deletedBuffers).toBe(mock.createdBuffers);
  });
});

describe("vector-engine VectorCanvas facade & lifecycle safety", () => {
  it("degrades safely to a no-op when WebGL2 is unavailable", () => {
    const stub = makeStubCanvas(null, 640, 480);
    const vc = createVectorCanvas(stub.canvas);

    expect(vc.isSupported).toBe(false);
    expect(vc.gl).toBeNull();
    expect(vc.linePipeline).toBeNull();
    expect(vc.fillPipeline).toBeNull();
    expect(vc.bloomPipeline).toBeNull();
    expect(vc.getCompositeOptions().anamorphicEnabled).toBe(false);

    expect(() => vc.resize(1024, 768, 2)).not.toThrow();
    expect(vc.fbWidth).toBe(2048);
    expect(vc.fbHeight).toBe(1536);
    expect(vc.beginScene()).toBe(false);
    expect(vc.beginBloom()).toBe(false);
    expect(() => vc.endFrame()).not.toThrow();
    expect(() => vc.dispose()).not.toThrow();
    expect(vc.isDisposed).toBe(true);
    expect(stub.listenerCount("webglcontextlost")).toBe(0);
    expect(stub.listenerCount("webglcontextrestored")).toBe(0);
  });

  it("manages DPR resize, HDR bloom frame lifecycle, context loss/restoration, and clean dispose", () => {
    const mock = makeMockWebGL2Context({ colorBufferFloat: true });
    const stub = makeStubCanvas(mock.gl, 640, 360);

    let lostCount = 0;
    let restoredCount = 0;
    const vc = createVectorCanvas(stub.canvas, {
      onContextLost: () => {
        lostCount += 1;
      },
      onContextRestored: () => {
        restoredCount += 1;
      },
    });

    expect(vc.isSupported).toBe(true);
    expect(vc.isContextLost).toBe(false);
    expect(vc.linePipeline).not.toBeNull();
    expect(vc.fillPipeline).not.toBeNull();
    expect(vc.bloomPipeline).not.toBeNull();
    expect(stub.listenerCount("webglcontextlost")).toBe(1);
    expect(stub.listenerCount("webglcontextrestored")).toBe(1);

    vc.resize(800, 500, 2);
    expect(vc.cssWidth).toBe(800);
    expect(vc.cssHeight).toBe(500);
    expect(vc.dpr).toBe(2);
    expect(vc.fbWidth).toBe(1600);
    expect(vc.fbHeight).toBe(1000);
    expect(stub.canvas.width).toBe(1600);
    expect(stub.canvas.height).toBe(1000);

    // Full HDR + bloom frame ends on default framebuffer null
    mock.boundFramebuffers.length = 0;
    expect(vc.beginScene()).toBe(true);
    expect(vc.beginBloom()).toBe(true);
    vc.endFrame();
    expect(mock.boundFramebuffers[mock.boundFramebuffers.length - 1]).toBeNull();

    // Context lost: prevents default, marks lost, invokes callback, suppresses rendering
    mock.setContextLost(true);
    const lostEvt = stub.dispatch("webglcontextlost");
    expect(lostEvt.defaultPrevented).toBe(true);
    expect(lostCount).toBe(1);
    expect(vc.isContextLost).toBe(true);
    expect(vc.linePipeline).toBeNull();
    expect(vc.beginScene()).toBe(false);
    expect(vc.beginBloom()).toBe(false);

    // Context restored: rebuilds internal pipelines, invokes callback, resumes rendering
    mock.setContextLost(false);
    stub.dispatch("webglcontextrestored");
    expect(restoredCount).toBe(1);
    expect(vc.isContextLost).toBe(false);
    expect(vc.linePipeline).not.toBeNull();
    expect(vc.fillPipeline).not.toBeNull();
    expect(vc.bloomPipeline).not.toBeNull();
    expect(vc.beginScene()).toBe(true);
    vc.endFrame();

    // Dispose detaches listeners and cleans up active pipelines (idempotent)
    vc.dispose();
    vc.dispose();
    expect(vc.isDisposed).toBe(true);
    expect(vc.beginScene()).toBe(false);
    expect(stub.listenerCount("webglcontextlost")).toBe(0);
    expect(stub.listenerCount("webglcontextrestored")).toBe(0);
  });
});
