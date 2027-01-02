/**
 * Standalone WebGL2 rendering pipelines for `perilune/vector`:
 *   - `createShaderProgram`: GLSL ES 3.00 compile & link helper
 *   - `GpuLineBuffer` & `VectorLinePipeline`: instanced screen-space analytical
 *     capsule-SDF antialiased thick lines (never uses `gl.LINES`)
 *   - `GpuFillBuffer` & `VectorFillPipeline`: per-vertex RGBA + bloom-weight
 *     triangle fills supporting `depthTest: false` for crisp 2D layered passes
 *     with zero z-fighting
 */

import {
  FILL_VERTEX_STRIDE_BYTES,
  LINE_INSTANCE_STRIDE_BYTES,
  type FillBatch,
  type LineSegmentBatch,
} from "./lineBuffer";
import { FLAT_FILL_FS, FLAT_FILL_VS, LINE_FS, LINE_VS } from "./shaders";
import type { Mat4, Rgb } from "./types";

const ZERO_RGB: Rgb = [0, 0, 0];

/** Optional GL blend state shortcut applied before a pipeline draw call. */
export type VectorBlendMode = "alpha" | "additive" | "none";

function applyOptionalRenderState(
  gl: WebGL2RenderingContext,
  depthTest: boolean | undefined,
  blendMode: VectorBlendMode | undefined
): void {
  if (depthTest === false) {
    gl.disable(gl.DEPTH_TEST);
    gl.depthMask(false);
  } else if (depthTest === true) {
    gl.enable(gl.DEPTH_TEST);
  }

  if (blendMode === "alpha") {
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  } else if (blendMode === "additive") {
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE);
  } else if (blendMode === "none") {
    gl.disable(gl.BLEND);
  }
}

/** Compile a GLSL ES 3.00 vertex + fragment shader pair into a linked WebGLProgram. */
export function createShaderProgram(
  gl: WebGL2RenderingContext,
  vsSource: string,
  fsSource: string
): WebGLProgram {
  const vs = gl.createShader(gl.VERTEX_SHADER);
  const fs = gl.createShader(gl.FRAGMENT_SHADER);
  if (!vs || !fs) {
    throw new Error("WebGL2 failed to allocate shader handles.");
  }

  gl.shaderSource(vs, vsSource);
  gl.compileShader(vs);
  if (!gl.getShaderParameter(vs, gl.COMPILE_STATUS)) {
    const log = gl.getShaderInfoLog(vs) ?? "unknown vertex shader compile error";
    gl.deleteShader(vs);
    gl.deleteShader(fs);
    throw new Error(`Vertex shader compile error: ${log}`);
  }

  gl.shaderSource(fs, fsSource);
  gl.compileShader(fs);
  if (!gl.getShaderParameter(fs, gl.COMPILE_STATUS)) {
    const log = gl.getShaderInfoLog(fs) ?? "unknown fragment shader compile error";
    gl.deleteShader(vs);
    gl.deleteShader(fs);
    throw new Error(`Fragment shader compile error: ${log}`);
  }

  const program = gl.createProgram();
  if (!program) {
    gl.deleteShader(vs);
    gl.deleteShader(fs);
    throw new Error("WebGL2 failed to allocate program handle.");
  }

  gl.attachShader(program, vs);
  gl.attachShader(program, fs);
  gl.linkProgram(program);

  // Shaders can be flagged for deletion immediately after linking
  gl.deleteShader(vs);
  gl.deleteShader(fs);

  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
    const log = gl.getProgramInfoLog(program) ?? "unknown link error";
    gl.deleteProgram(program);
    throw new Error(`Shader link error: ${log}`);
  }

  return program;
}

/** GPU-resident instanced line-segment buffer paired with a preconfigured VAO. */
export class GpuLineBuffer {
  readonly vao: WebGLVertexArrayObject;
  readonly instanceVbo: WebGLBuffer;
  private readonly gl: WebGL2RenderingContext;
  private count = 0;
  private byteCapacity = 0;

  constructor(gl: WebGL2RenderingContext, sharedQuadVbo: WebGLBuffer) {
    this.gl = gl;
    const vao = gl.createVertexArray();
    const vbo = gl.createBuffer();
    if (!vao || !vbo) {
      if (vao) gl.deleteVertexArray(vao);
      if (vbo) gl.deleteBuffer(vbo);
      throw new Error("WebGL2 failed to create GpuLineBuffer VAO/VBO.");
    }
    this.vao = vao;
    this.instanceVbo = vbo;

    gl.bindVertexArray(vao);

    // Location 0: per-vertex quad coordinates (u in {0, 1}, v in {-1, +1})
    gl.bindBuffer(gl.ARRAY_BUFFER, sharedQuadVbo);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 8, 0);
    gl.vertexAttribDivisor(0, 0);

    // Locations 1..5: per-instance packed line segment attributes (48-byte stride)
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    // aP0 (vec3) @ offset 0
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 3, gl.FLOAT, false, LINE_INSTANCE_STRIDE_BYTES, 0);
    gl.vertexAttribDivisor(1, 1);

    // aP1 (vec3) @ offset 12
    gl.enableVertexAttribArray(2);
    gl.vertexAttribPointer(2, 3, gl.FLOAT, false, LINE_INSTANCE_STRIDE_BYTES, 12);
    gl.vertexAttribDivisor(2, 1);

    // aColor (vec4) @ offset 24
    gl.enableVertexAttribArray(3);
    gl.vertexAttribPointer(3, 4, gl.FLOAT, false, LINE_INSTANCE_STRIDE_BYTES, 24);
    gl.vertexAttribDivisor(3, 1);

    // aWidthPx (float) @ offset 40
    gl.enableVertexAttribArray(4);
    gl.vertexAttribPointer(4, 1, gl.FLOAT, false, LINE_INSTANCE_STRIDE_BYTES, 40);
    gl.vertexAttribDivisor(4, 1);

    // aGlowWeight (float) @ offset 44
    gl.enableVertexAttribArray(5);
    gl.vertexAttribPointer(5, 1, gl.FLOAT, false, LINE_INSTANCE_STRIDE_BYTES, 44);
    gl.vertexAttribDivisor(5, 1);

    gl.bindVertexArray(null);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
  }

  get segmentCount(): number {
    return this.count;
  }

  /** Upload packed segment data from a `LineSegmentBatch`. */
  upload(batch: LineSegmentBatch, usage: number = this.gl.DYNAMIC_DRAW): void {
    const view = batch.getDataView();
    this.count = batch.segmentCount;
    if (this.count === 0) {
      return;
    }
    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.instanceVbo);
    if (view.byteLength > this.byteCapacity) {
      this.byteCapacity = Math.max(view.byteLength, this.byteCapacity * 2);
      gl.bufferData(gl.ARRAY_BUFFER, this.byteCapacity, usage);
    }
    gl.bufferSubData(gl.ARRAY_BUFFER, 0, view);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
  }

  dispose(): void {
    this.gl.deleteVertexArray(this.vao);
    this.gl.deleteBuffer(this.instanceVbo);
    this.count = 0;
    this.byteCapacity = 0;
  }
}

/** GPU-resident per-vertex colored triangle buffer paired with a preconfigured VAO. */
export class GpuFillBuffer {
  readonly vao: WebGLVertexArrayObject;
  readonly vbo: WebGLBuffer;
  private readonly gl: WebGL2RenderingContext;
  private count = 0;
  private byteCapacity = 0;

  constructor(gl: WebGL2RenderingContext) {
    this.gl = gl;
    const vao = gl.createVertexArray();
    const vbo = gl.createBuffer();
    if (!vao || !vbo) {
      if (vao) gl.deleteVertexArray(vao);
      if (vbo) gl.deleteBuffer(vbo);
      throw new Error("WebGL2 failed to create GpuFillBuffer VAO/VBO.");
    }
    this.vao = vao;
    this.vbo = vbo;

    gl.bindVertexArray(vao);
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);

    // Location 0: aPosition (vec3) @ offset 0
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, FILL_VERTEX_STRIDE_BYTES, 0);

    // Location 1: aColor (vec4) @ offset 12
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 4, gl.FLOAT, false, FILL_VERTEX_STRIDE_BYTES, 12);

    // Location 2: aGlowWeight (float) @ offset 28
    gl.enableVertexAttribArray(2);
    gl.vertexAttribPointer(2, 1, gl.FLOAT, false, FILL_VERTEX_STRIDE_BYTES, 28);

    gl.bindVertexArray(null);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
  }

  get vertexCount(): number {
    return this.count;
  }

  /** Upload interleaved vertex data from a `FillBatch`. */
  upload(batch: FillBatch, usage: number = this.gl.DYNAMIC_DRAW): void {
    const view = batch.getDataView();
    this.count = batch.vertexCount;
    if (this.count === 0) {
      return;
    }
    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.vbo);
    if (view.byteLength > this.byteCapacity) {
      this.byteCapacity = Math.max(view.byteLength, this.byteCapacity * 2);
      gl.bufferData(gl.ARRAY_BUFFER, this.byteCapacity, usage);
    }
    gl.bufferSubData(gl.ARRAY_BUFFER, 0, view);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
  }

  dispose(): void {
    this.gl.deleteVertexArray(this.vao);
    this.gl.deleteBuffer(this.vbo);
    this.count = 0;
    this.byteCapacity = 0;
  }
}

/** Parameters controlling a single instanced thick-line draw call. */
export interface LineDrawOptions {
  mvp: Mat4;
  widthPxRes: number;
  heightPxRes: number;
  dpr: number;
  widthScale?: number;
  distanceTaper?: number;
  alphaScale?: number;
  colorOverride?: Rgb;
  colorOverrideMix?: number;
  bloomOnly?: boolean;
  /**
   * Optional depth-test toggle: pass `false` for crisp 2D layered passes with
   * zero z-fighting, or omit (`undefined`) to preserve the caller's GL depth state.
   */
  depthTest?: boolean;
  /**
   * Optional blend mode shortcut (`"alpha"`, `"additive"`, or `"none"`).
   * Omit (`undefined`) to preserve the caller's GL blend state.
   */
  blendMode?: VectorBlendMode;
}

/** Parameters controlling a single per-vertex colored triangle fill draw call. */
export interface FillDrawOptions {
  mvp: Mat4;
  alphaScale?: number;
  bloomOnly?: boolean;
  /**
   * Optional depth-test toggle: pass `false` for crisp 2D layered passes with
   * zero z-fighting, or omit (`undefined`) to preserve the caller's GL depth state.
   */
  depthTest?: boolean;
  /**
   * Optional blend mode shortcut (`"alpha"`, `"additive"`, or `"none"`).
   * Omit (`undefined`) to preserve the caller's GL blend state.
   */
  blendMode?: VectorBlendMode;
}

/**
 * Clean WebGL2 instanced analytical capsule-SDF thick-line pipeline.
 * Owns only the line shader program and shared unit quad VBO — zero domain
 * occluders, starfields, or scene assumptions.
 */
export class VectorLinePipeline {
  private readonly gl: WebGL2RenderingContext;
  private readonly lineProg: WebGLProgram;
  private readonly lineMvpLoc: WebGLUniformLocation | null;
  private readonly lineResLoc: WebGLUniformLocation | null;
  private readonly lineDprLoc: WebGLUniformLocation | null;
  private readonly lineWidthScaleLoc: WebGLUniformLocation | null;
  private readonly lineDistTaperLoc: WebGLUniformLocation | null;
  private readonly lineAlphaScaleLoc: WebGLUniformLocation | null;
  private readonly lineColorOverrideLoc: WebGLUniformLocation | null;
  private readonly lineColorOverrideMixLoc: WebGLUniformLocation | null;
  private readonly lineBloomOnlyLoc: WebGLUniformLocation | null;

  readonly sharedQuadVbo: WebGLBuffer;

  constructor(gl: WebGL2RenderingContext) {
    this.gl = gl;

    this.lineProg = createShaderProgram(gl, LINE_VS, LINE_FS);
    this.lineMvpLoc = gl.getUniformLocation(this.lineProg, "uModelViewProj");
    this.lineResLoc = gl.getUniformLocation(this.lineProg, "uResolution");
    this.lineDprLoc = gl.getUniformLocation(this.lineProg, "uDpr");
    this.lineWidthScaleLoc = gl.getUniformLocation(this.lineProg, "uWidthScale");
    this.lineDistTaperLoc = gl.getUniformLocation(this.lineProg, "uDistanceTaper");
    this.lineAlphaScaleLoc = gl.getUniformLocation(this.lineProg, "uAlphaScale");
    this.lineColorOverrideLoc = gl.getUniformLocation(this.lineProg, "uColorOverride");
    this.lineColorOverrideMixLoc = gl.getUniformLocation(this.lineProg, "uColorOverrideMix");
    this.lineBloomOnlyLoc = gl.getUniformLocation(this.lineProg, "uBloomOnly");

    // Shared 2-triangle quad VBO (6 vertices: u in {0, 1}, v in {-1, +1})
    const quadVbo = gl.createBuffer();
    if (!quadVbo) {
      gl.deleteProgram(this.lineProg);
      throw new Error("WebGL2 failed to create shared line quad VBO.");
    }
    this.sharedQuadVbo = quadVbo;
    const quadVerts = new Float32Array([0, -1, 1, -1, 1, 1, 0, -1, 1, 1, 0, 1]);
    gl.bindBuffer(gl.ARRAY_BUFFER, quadVbo);
    gl.bufferData(gl.ARRAY_BUFFER, quadVerts, gl.STATIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
  }

  /** Create a new GPU line buffer compatible with this pipeline. */
  createLineBuffer(): GpuLineBuffer {
    return new GpuLineBuffer(this.gl, this.sharedQuadVbo);
  }

  /** Render an instanced screen-space analytical SDF thick-line buffer. */
  drawLines(buffer: GpuLineBuffer, opts: LineDrawOptions): void {
    if (buffer.segmentCount === 0) {
      return;
    }
    const gl = this.gl;
    applyOptionalRenderState(gl, opts.depthTest, opts.blendMode);

    gl.useProgram(this.lineProg);
    gl.uniformMatrix4fv(this.lineMvpLoc, false, opts.mvp);
    gl.uniform2f(this.lineResLoc, opts.widthPxRes, opts.heightPxRes);
    gl.uniform1f(this.lineDprLoc, opts.dpr);
    gl.uniform1f(this.lineWidthScaleLoc, opts.widthScale ?? 1.0);
    gl.uniform1f(this.lineDistTaperLoc, opts.distanceTaper ?? 0.00018);
    gl.uniform1f(this.lineAlphaScaleLoc, opts.alphaScale ?? 1.0);

    const ov = opts.colorOverride ?? ZERO_RGB;
    gl.uniform3f(this.lineColorOverrideLoc, ov[0], ov[1], ov[2]);
    gl.uniform1f(this.lineColorOverrideMixLoc, opts.colorOverrideMix ?? 0.0);
    gl.uniform1f(this.lineBloomOnlyLoc, opts.bloomOnly ? 1.0 : 0.0);

    gl.bindVertexArray(buffer.vao);
    gl.drawArraysInstanced(gl.TRIANGLES, 0, 6, buffer.segmentCount);
    gl.bindVertexArray(null);
  }

  dispose(): void {
    const gl = this.gl;
    gl.deleteProgram(this.lineProg);
    gl.deleteBuffer(this.sharedQuadVbo);
  }
}

/**
 * Clean WebGL2 per-vertex colored triangle fill pipeline with bloom extraction
 * support and optional `depthTest: false` for crisp 2D layered passes.
 */
export class VectorFillPipeline {
  private readonly gl: WebGL2RenderingContext;
  private readonly fillProg: WebGLProgram;
  private readonly fillMvpLoc: WebGLUniformLocation | null;
  private readonly fillAlphaScaleLoc: WebGLUniformLocation | null;
  private readonly fillBloomOnlyLoc: WebGLUniformLocation | null;

  constructor(gl: WebGL2RenderingContext) {
    this.gl = gl;
    this.fillProg = createShaderProgram(gl, FLAT_FILL_VS, FLAT_FILL_FS);
    this.fillMvpLoc = gl.getUniformLocation(this.fillProg, "uModelViewProj");
    this.fillAlphaScaleLoc = gl.getUniformLocation(this.fillProg, "uAlphaScale");
    this.fillBloomOnlyLoc = gl.getUniformLocation(this.fillProg, "uBloomOnly");
  }

  /** Create a new GPU fill buffer compatible with this pipeline. */
  createFillBuffer(): GpuFillBuffer {
    return new GpuFillBuffer(this.gl);
  }

  /** Render a per-vertex colored triangle buffer. */
  drawFills(buffer: GpuFillBuffer, opts: FillDrawOptions): void {
    if (buffer.vertexCount === 0) {
      return;
    }
    const gl = this.gl;
    applyOptionalRenderState(gl, opts.depthTest, opts.blendMode);

    gl.useProgram(this.fillProg);
    gl.uniformMatrix4fv(this.fillMvpLoc, false, opts.mvp);
    gl.uniform1f(this.fillAlphaScaleLoc, opts.alphaScale ?? 1.0);
    gl.uniform1f(this.fillBloomOnlyLoc, opts.bloomOnly ? 1.0 : 0.0);

    gl.bindVertexArray(buffer.vao);
    gl.drawArrays(gl.TRIANGLES, 0, buffer.vertexCount);
    gl.bindVertexArray(null);
  }

  dispose(): void {
    this.gl.deleteProgram(this.fillProg);
  }
}
