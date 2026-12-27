/**
 * WebGL2 instanced screen-space analytical SDF thick-line pipeline, matte-void
 * solid depth-occluder pipeline, and celestial starfield pipeline.
 *
 * Never uses `gl.LINES`: every wireframe segment is expanded into a screen-space
 * quad with exact analytical capsule-SDF antialiasing and rounded caps.
 */

import {
  LINE_INSTANCE_STRIDE_BYTES,
  type LineSegmentBatch,
  type SolidMeshData,
} from "./lineBuffer";
import type { Mat4 } from "./math";
import type { Rgb, Rgba } from "./palette";
import { LINE_FS, LINE_VS, OCCLUDER_FS, OCCLUDER_VS, STAR_FS, STAR_VS } from "./shaders";
import { STAR_STRIDE_BYTES, generateStarfieldData } from "./starfield";

const ZERO_RGB: Rgb = [0, 0, 0];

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
  private gl: WebGL2RenderingContext;
  private count = 0;
  private byteCapacity = 0;

  constructor(gl: WebGL2RenderingContext, sharedQuadVbo: WebGLBuffer) {
    this.gl = gl;
    const vao = gl.createVertexArray();
    const vbo = gl.createBuffer();
    if (!vao || !vbo) {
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
  upload(batch: LineSegmentBatch, usage: number): void {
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
  }
}

/** GPU-resident solid depth-occluder mesh (Pass 1 matte-void hidden-line mask). */
export class GpuSolidMesh {
  readonly vao: WebGLVertexArrayObject;
  readonly vbo: WebGLBuffer;
  readonly ebo: WebGLBuffer;
  private count = 0;
  private gl: WebGL2RenderingContext;

  constructor(gl: WebGL2RenderingContext, data: SolidMeshData, usage: number = gl.STATIC_DRAW) {
    this.gl = gl;
    const vao = gl.createVertexArray();
    const vbo = gl.createBuffer();
    const ebo = gl.createBuffer();
    if (!vao || !vbo || !ebo) {
      throw new Error("WebGL2 failed to create GpuSolidMesh buffers.");
    }
    this.vao = vao;
    this.vbo = vbo;
    this.ebo = ebo;

    gl.bindVertexArray(vao);
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 12, 0);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ebo);
    gl.bindVertexArray(null);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, null);

    this.upload(data, usage);
  }

  get indexCount(): number {
    return this.count;
  }

  /** Upload or replace vertex & triangle index buffers in-place without VAO churn. */
  upload(data: SolidMeshData, usage: number = this.gl.STATIC_DRAW): void {
    const gl = this.gl;
    this.count = data.indices.length;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.vbo);
    gl.bufferData(gl.ARRAY_BUFFER, data.positions, usage);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);

    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, this.ebo);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, data.indices, usage);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, null);
  }

  dispose(): void {
    this.gl.deleteVertexArray(this.vao);
    this.gl.deleteBuffer(this.vbo);
    this.gl.deleteBuffer(this.ebo);
    this.count = 0;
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
  colorOverride?: readonly [number, number, number];
  colorOverrideMix?: number;
  bloomOnly?: boolean;
}

/**
 * Core WebGL2 rendering pipeline for solid depth occluders, analytical SDF
 * antialiased thick wireframe lines, and inertial deep-space starfield.
 */
export class LinePipeline {
  private readonly gl: WebGL2RenderingContext;

  private readonly occluderProg: WebGLProgram;
  private readonly occMvpLoc: WebGLUniformLocation | null;
  private readonly occColorLoc: WebGLUniformLocation | null;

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

  private readonly starProg: WebGLProgram;
  private readonly starRotVpLoc: WebGLUniformLocation | null;
  private readonly starDprLoc: WebGLUniformLocation | null;
  private readonly starVao: WebGLVertexArrayObject;
  private readonly starVbo: WebGLBuffer;
  private readonly starCount: number;

  readonly sharedQuadVbo: WebGLBuffer;

  constructor(gl: WebGL2RenderingContext) {
    this.gl = gl;

    // 1. Solid matte-void occluder program
    this.occluderProg = createShaderProgram(gl, OCCLUDER_VS, OCCLUDER_FS);
    this.occMvpLoc = gl.getUniformLocation(this.occluderProg, "uModelViewProj");
    this.occColorLoc = gl.getUniformLocation(this.occluderProg, "uColor");

    // 2. Analytical SDF thick-line program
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
      throw new Error("WebGL2 failed to create shared line quad VBO.");
    }
    this.sharedQuadVbo = quadVbo;
    const quadVerts = new Float32Array([0, -1, 1, -1, 1, 1, 0, -1, 1, 1, 0, 1]);
    gl.bindBuffer(gl.ARRAY_BUFFER, quadVbo);
    gl.bufferData(gl.ARRAY_BUFFER, quadVerts, gl.STATIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);

    // 3. Inertial celestial starfield program & VAO
    this.starProg = createShaderProgram(gl, STAR_VS, STAR_FS);
    this.starRotVpLoc = gl.getUniformLocation(this.starProg, "uRotViewProj");
    this.starDprLoc = gl.getUniformLocation(this.starProg, "uDpr");

    const starVao = gl.createVertexArray();
    const starVbo = gl.createBuffer();
    if (!starVao || !starVbo) {
      throw new Error("WebGL2 failed to create starfield VAO/VBO.");
    }
    this.starVao = starVao;
    this.starVbo = starVbo;
    const starData = generateStarfieldData(1400);
    this.starCount = starData.length / 7;

    gl.bindVertexArray(starVao);
    gl.bindBuffer(gl.ARRAY_BUFFER, starVbo);
    gl.bufferData(gl.ARRAY_BUFFER, starData, gl.STATIC_DRAW);

    // aDir (vec3) @ 0
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, STAR_STRIDE_BYTES, 0);
    // aColor (vec3) @ 12
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 3, gl.FLOAT, false, STAR_STRIDE_BYTES, 12);
    // aSizePx (float) @ 24
    gl.enableVertexAttribArray(2);
    gl.vertexAttribPointer(2, 1, gl.FLOAT, false, STAR_STRIDE_BYTES, 24);

    gl.bindVertexArray(null);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
  }

  /** Create a new GPU line buffer compatible with this pipeline. */
  createLineBuffer(): GpuLineBuffer {
    return new GpuLineBuffer(this.gl, this.sharedQuadVbo);
  }

  /** Create a new GPU solid occluder mesh. */
  createSolidMesh(data: SolidMeshData): GpuSolidMesh {
    return new GpuSolidMesh(this.gl, data);
  }

  /** Render a solid matte-void occluder mesh into depth (+ optional color) buffer. */
  drawSolidOccluder(mesh: GpuSolidMesh, mvp: Mat4, color: Rgba): void {
    if (mesh.indexCount === 0) {
      return;
    }
    const gl = this.gl;
    gl.useProgram(this.occluderProg);
    gl.uniformMatrix4fv(this.occMvpLoc, false, mvp);
    gl.uniform4f(this.occColorLoc, color[0], color[1], color[2], color[3]);
    gl.bindVertexArray(mesh.vao);
    gl.drawElements(gl.TRIANGLES, mesh.indexCount, gl.UNSIGNED_INT, 0);
    gl.bindVertexArray(null);
  }

  /** Render an instanced screen-space analytical SDF thick-line buffer. */
  drawLines(buffer: GpuLineBuffer, opts: LineDrawOptions): void {
    if (buffer.segmentCount === 0) {
      return;
    }
    const gl = this.gl;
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

  /** Render celestial starfield behind all geometry using rotation-only viewProj. */
  drawStarfield(rotViewProj: Mat4, dpr: number): void {
    const gl = this.gl;
    gl.useProgram(this.starProg);
    gl.uniformMatrix4fv(this.starRotVpLoc, false, rotViewProj);
    gl.uniform1f(this.starDprLoc, dpr);
    gl.bindVertexArray(this.starVao);
    gl.drawArrays(gl.POINTS, 0, this.starCount);
    gl.bindVertexArray(null);
  }

  dispose(): void {
    const gl = this.gl;
    gl.deleteProgram(this.occluderProg);
    gl.deleteProgram(this.lineProg);
    gl.deleteProgram(this.starProg);
    gl.deleteBuffer(this.sharedQuadVbo);
    gl.deleteVertexArray(this.starVao);
    gl.deleteBuffer(this.starVbo);
  }
}
