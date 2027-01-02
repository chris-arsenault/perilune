/**
 * Apollo/Perilune WebGL2 rendering pipeline composing `VectorLinePipeline`
 * from `../vector-engine` for analytical capsule-SDF antialiased thick lines,
 * and adding Apollo-specific lit dark technical surface / matte-void depth
 * occluders, dynamic GPU view-dependent silhouette contours, and inertial
 * celestial starfield rendering.
 */

import type { GraphicsSettings, Vec3 } from "../contracts";
import {
  GpuLineBuffer,
  SILHOUETTE_INSTANCE_STRIDE_BYTES,
  SILHOUETTE_INSTANCE_STRIDE_FLOATS,
  VectorLinePipeline,
  computeSolidMeshNormals,
  createShaderProgram,
  extractSilhouetteEdges,
  type LineDrawOptions,
  type Mat4,
  type Rgb,
  type Rgba,
  type SolidMeshData,
} from "../vector-engine";
import type { SceneLightingState, SurfaceMaterialKind } from "./scenes/types";
import {
  OCCLUDER_FS,
  OCCLUDER_VS,
  SILHOUETTE_FS,
  SILHOUETTE_VS,
  STAR_FS,
  STAR_VS,
} from "./shaders";
import { STAR_STRIDE_BYTES, generateStarfieldData } from "./starfield";

export { GpuLineBuffer, createShaderProgram, type LineDrawOptions };

const IDENTITY_MAT4: Mat4 = new Float32Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);

/**
 * GPU-resident solid mesh with automatic smooth vertex normals (Pass 1 lit
 * dark technical surfaces & hidden-line mask) and optional instanced
 * silhouette-edge topology (Pass 3 dynamic GPU silhouette contours).
 */
export class GpuSolidMesh {
  readonly vao: WebGLVertexArrayObject;
  readonly vbo: WebGLBuffer;
  readonly normalVbo: WebGLBuffer;
  readonly ebo: WebGLBuffer;
  readonly silhouetteVao: WebGLVertexArrayObject | null;
  readonly silhouetteVbo: WebGLBuffer | null;
  private readonly extractSilhouettes: boolean;
  private count = 0;
  private silEdgeCount = 0;
  private gl: WebGL2RenderingContext;

  constructor(
    gl: WebGL2RenderingContext,
    data: SolidMeshData,
    usage: number = gl.STATIC_DRAW,
    sharedQuadVbo: WebGLBuffer | null = null,
    extractSilhouettes = false
  ) {
    this.gl = gl;
    this.extractSilhouettes = Boolean(extractSilhouettes && sharedQuadVbo);

    const vao = gl.createVertexArray();
    const vbo = gl.createBuffer();
    const normalVbo = gl.createBuffer();
    const ebo = gl.createBuffer();
    if (!vao || !vbo || !normalVbo || !ebo) {
      throw new Error("WebGL2 failed to create GpuSolidMesh buffers.");
    }
    this.vao = vao;
    this.vbo = vbo;
    this.normalVbo = normalVbo;
    this.ebo = ebo;

    gl.bindVertexArray(vao);
    // Location 0: aPosition (vec3)
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 12, 0);
    // Location 1: aNormal (vec3)
    gl.bindBuffer(gl.ARRAY_BUFFER, normalVbo);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 12, 0);

    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ebo);
    gl.bindVertexArray(null);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, null);

    if (this.extractSilhouettes && sharedQuadVbo) {
      const silVao = gl.createVertexArray();
      const silVbo = gl.createBuffer();
      if (!silVao || !silVbo) {
        throw new Error("WebGL2 failed to create GpuSolidMesh silhouette buffers.");
      }
      this.silhouetteVao = silVao;
      this.silhouetteVbo = silVbo;

      gl.bindVertexArray(silVao);
      // Location 0: shared quad vertices (u in {0, 1}, v in {-1, +1})
      gl.bindBuffer(gl.ARRAY_BUFFER, sharedQuadVbo);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 8, 0);
      gl.vertexAttribDivisor(0, 0);

      // Locations 1..4: packed per-edge [p0, p1, nA, nB] (48 bytes)
      gl.bindBuffer(gl.ARRAY_BUFFER, silVbo);
      gl.enableVertexAttribArray(1);
      gl.vertexAttribPointer(1, 3, gl.FLOAT, false, SILHOUETTE_INSTANCE_STRIDE_BYTES, 0);
      gl.vertexAttribDivisor(1, 1);

      gl.enableVertexAttribArray(2);
      gl.vertexAttribPointer(2, 3, gl.FLOAT, false, SILHOUETTE_INSTANCE_STRIDE_BYTES, 12);
      gl.vertexAttribDivisor(2, 1);

      gl.enableVertexAttribArray(3);
      gl.vertexAttribPointer(3, 3, gl.FLOAT, false, SILHOUETTE_INSTANCE_STRIDE_BYTES, 24);
      gl.vertexAttribDivisor(3, 1);

      gl.enableVertexAttribArray(4);
      gl.vertexAttribPointer(4, 3, gl.FLOAT, false, SILHOUETTE_INSTANCE_STRIDE_BYTES, 36);
      gl.vertexAttribDivisor(4, 1);

      gl.bindVertexArray(null);
      gl.bindBuffer(gl.ARRAY_BUFFER, null);
    } else {
      this.silhouetteVao = null;
      this.silhouetteVbo = null;
    }

    this.upload(data, usage);
  }

  get indexCount(): number {
    return this.count;
  }

  get silhouetteEdgeCount(): number {
    return this.silEdgeCount;
  }

  /** Upload or replace vertex, normal, index & silhouette-edge buffers in-place without VAO churn. */
  upload(data: SolidMeshData, usage: number = this.gl.STATIC_DRAW): void {
    const gl = this.gl;
    this.count = data.indices.length;

    const normals =
      data.normals && data.normals.length === data.positions.length
        ? data.normals
        : computeSolidMeshNormals(data);

    gl.bindBuffer(gl.ARRAY_BUFFER, this.vbo);
    gl.bufferData(gl.ARRAY_BUFFER, data.positions, usage);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.normalVbo);
    gl.bufferData(gl.ARRAY_BUFFER, normals, usage);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);

    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, this.ebo);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, data.indices, usage);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, null);

    if (this.extractSilhouettes && this.silhouetteVbo) {
      const silEdges = extractSilhouetteEdges(data);
      this.silEdgeCount = Math.floor(silEdges.length / SILHOUETTE_INSTANCE_STRIDE_FLOATS);
      if (this.silEdgeCount > 0) {
        gl.bindBuffer(gl.ARRAY_BUFFER, this.silhouetteVbo);
        gl.bufferData(gl.ARRAY_BUFFER, silEdges, usage);
        gl.bindBuffer(gl.ARRAY_BUFFER, null);
      }
    } else {
      this.silEdgeCount = 0;
    }
  }

  dispose(): void {
    this.gl.deleteVertexArray(this.vao);
    this.gl.deleteBuffer(this.vbo);
    this.gl.deleteBuffer(this.normalVbo);
    this.gl.deleteBuffer(this.ebo);
    if (this.silhouetteVao) {
      this.gl.deleteVertexArray(this.silhouetteVao);
    }
    if (this.silhouetteVbo) {
      this.gl.deleteBuffer(this.silhouetteVbo);
    }
    this.count = 0;
    this.silEdgeCount = 0;
  }
}

/** Parameters controlling a Pass 1 lit dark technical surface / occluder draw call. */
export interface SolidSurfaceDrawOptions {
  mvp: Mat4;
  modelMat: Mat4;
  baseColor: Rgba;
  surfaceKind: SurfaceMaterialKind;
  rimColor: Rgb;
  rimIntensity: number;
  lighting: SceneLightingState;
  graphics: Readonly<GraphicsSettings>;
  terrainOriginEnu?: Vec3;
}

/** Parameters controlling a Pass 3 dynamic GPU silhouette contour draw call. */
export interface SilhouetteDrawOptions {
  mvp: Mat4;
  modelMat: Mat4;
  widthPxRes: number;
  heightPxRes: number;
  dpr: number;
  color: Rgba;
  widthPx: number;
  distanceTaper?: number;
}

/**
 * Perilune WebGL2 rendering pipeline composing `VectorLinePipeline` with
 * Apollo-specific lit dark technical solid occluders, dynamic GPU silhouette
 * contours, and inertial deep-space starfield.
 */
export class LinePipeline {
  private readonly gl: WebGL2RenderingContext;
  private readonly vectorLinePipeline: VectorLinePipeline;

  private readonly occluderProg: WebGLProgram;
  private readonly occMvpLoc: WebGLUniformLocation | null;
  private readonly occModelLoc: WebGLUniformLocation | null;
  private readonly occColorLoc: WebGLUniformLocation | null;
  private readonly occLitSurfacesLoc: WebGLUniformLocation | null;
  private readonly occDynamicLightingLoc: WebGLUniformLocation | null;
  private readonly occRayTracedShadowsLoc: WebGLUniformLocation | null;
  private readonly occProceduralSurfaceFxLoc: WebGLUniformLocation | null;
  private readonly occSurfaceKindLoc: WebGLUniformLocation | null;
  private readonly occSunDirLoc: WebGLUniformLocation | null;
  private readonly occSunVisLoc: WebGLUniformLocation | null;
  private readonly occPlumePosLoc: WebGLUniformLocation | null;
  private readonly occPlumeColorLoc: WebGLUniformLocation | null;
  private readonly occPlumeIntensityLoc: WebGLUniformLocation | null;
  private readonly occPlumeRadiusLoc: WebGLUniformLocation | null;
  private readonly occAmbientColorLoc: WebGLUniformLocation | null;
  private readonly occAmbientIntensityLoc: WebGLUniformLocation | null;
  private readonly occRimColorLoc: WebGLUniformLocation | null;
  private readonly occRimIntensityLoc: WebGLUniformLocation | null;
  private readonly occReentryHeatLoc: WebGLUniformLocation | null;
  private readonly occTimeSecLoc: WebGLUniformLocation | null;
  private readonly occTerrainOriginLoc: WebGLUniformLocation | null;
  private readonly occCraterDataLoc: WebGLUniformLocation | null;
  private readonly occCraterCountLoc: WebGLUniformLocation | null;
  private readonly occSplashdownCenterLoc: WebGLUniformLocation | null;

  private readonly silhouetteProg: WebGLProgram;
  private readonly silMvpLoc: WebGLUniformLocation | null;
  private readonly silModelLoc: WebGLUniformLocation | null;
  private readonly silResLoc: WebGLUniformLocation | null;
  private readonly silDprLoc: WebGLUniformLocation | null;
  private readonly silColorLoc: WebGLUniformLocation | null;
  private readonly silWidthLoc: WebGLUniformLocation | null;
  private readonly silDistTaperLoc: WebGLUniformLocation | null;

  private readonly starProg: WebGLProgram;
  private readonly starRotVpLoc: WebGLUniformLocation | null;
  private readonly starDprLoc: WebGLUniformLocation | null;
  private readonly starVao: WebGLVertexArrayObject;
  private readonly starVbo: WebGLBuffer;
  private readonly starCount: number;

  readonly sharedQuadVbo: WebGLBuffer;

  constructor(gl: WebGL2RenderingContext) {
    this.gl = gl;

    // 1. Compose canonical analytical SDF thick-line pipeline from vector-engine
    this.vectorLinePipeline = new VectorLinePipeline(gl);
    this.sharedQuadVbo = this.vectorLinePipeline.sharedQuadVbo;

    // 2. Solid lit dark technical surface / matte-void occluder program
    this.occluderProg = createShaderProgram(gl, OCCLUDER_VS, OCCLUDER_FS);
    this.occMvpLoc = gl.getUniformLocation(this.occluderProg, "uModelViewProj");
    this.occModelLoc = gl.getUniformLocation(this.occluderProg, "uModelMat");
    this.occColorLoc = gl.getUniformLocation(this.occluderProg, "uColor");
    this.occLitSurfacesLoc = gl.getUniformLocation(this.occluderProg, "uLitSurfaces");
    this.occDynamicLightingLoc = gl.getUniformLocation(this.occluderProg, "uDynamicLighting");
    this.occRayTracedShadowsLoc = gl.getUniformLocation(this.occluderProg, "uRayTracedShadows");
    this.occProceduralSurfaceFxLoc = gl.getUniformLocation(
      this.occluderProg,
      "uProceduralSurfaceFx"
    );
    this.occSurfaceKindLoc = gl.getUniformLocation(this.occluderProg, "uSurfaceKind");
    this.occSunDirLoc = gl.getUniformLocation(this.occluderProg, "uSunDir");
    this.occSunVisLoc = gl.getUniformLocation(this.occluderProg, "uSunVisibility");
    this.occPlumePosLoc = gl.getUniformLocation(this.occluderProg, "uPlumeLightPos");
    this.occPlumeColorLoc = gl.getUniformLocation(this.occluderProg, "uPlumeLightColor");
    this.occPlumeIntensityLoc = gl.getUniformLocation(this.occluderProg, "uPlumeLightIntensity");
    this.occPlumeRadiusLoc = gl.getUniformLocation(this.occluderProg, "uPlumeLightRadius");
    this.occAmbientColorLoc = gl.getUniformLocation(this.occluderProg, "uAmbientBounceColor");
    this.occAmbientIntensityLoc = gl.getUniformLocation(
      this.occluderProg,
      "uAmbientBounceIntensity"
    );
    this.occRimColorLoc = gl.getUniformLocation(this.occluderProg, "uRimColor");
    this.occRimIntensityLoc = gl.getUniformLocation(this.occluderProg, "uRimIntensity");
    this.occReentryHeatLoc = gl.getUniformLocation(this.occluderProg, "uReentryHeat");
    this.occTimeSecLoc = gl.getUniformLocation(this.occluderProg, "uTimeSec");
    this.occTerrainOriginLoc = gl.getUniformLocation(this.occluderProg, "uTerrainOrigin");
    this.occCraterDataLoc = gl.getUniformLocation(this.occluderProg, "uCraterData");
    this.occCraterCountLoc = gl.getUniformLocation(this.occluderProg, "uCraterCount");
    this.occSplashdownCenterLoc = gl.getUniformLocation(this.occluderProg, "uSplashdownCenter");

    // 3. Dynamic GPU view-dependent silhouette contour program
    this.silhouetteProg = createShaderProgram(gl, SILHOUETTE_VS, SILHOUETTE_FS);
    this.silMvpLoc = gl.getUniformLocation(this.silhouetteProg, "uModelViewProj");
    this.silModelLoc = gl.getUniformLocation(this.silhouetteProg, "uModelMat");
    this.silResLoc = gl.getUniformLocation(this.silhouetteProg, "uResolution");
    this.silDprLoc = gl.getUniformLocation(this.silhouetteProg, "uDpr");
    this.silColorLoc = gl.getUniformLocation(this.silhouetteProg, "uColor");
    this.silWidthLoc = gl.getUniformLocation(this.silhouetteProg, "uWidthPx");
    this.silDistTaperLoc = gl.getUniformLocation(this.silhouetteProg, "uDistanceTaper");

    // 4. Inertial celestial starfield program & VAO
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
    return this.vectorLinePipeline.createLineBuffer();
  }

  /**
   * Create a new GPU solid occluder mesh with automatic smooth vertex normals
   * and optional silhouette-edge extraction (`true` by default for spacecraft & globes;
   * pass `false` for huge terrain patches).
   */
  createSolidMesh(data: SolidMeshData, extractSilhouettes = true): GpuSolidMesh {
    return new GpuSolidMesh(
      this.gl,
      data,
      this.gl.STATIC_DRAW,
      this.sharedQuadVbo,
      extractSilhouettes
    );
  }

  /** Render a solid matte-void occluder mesh (flat depth-only or classic mode). */
  drawSolidOccluder(mesh: GpuSolidMesh, mvp: Mat4, color: Rgba): void {
    if (mesh.indexCount === 0) {
      return;
    }
    const gl = this.gl;
    gl.useProgram(this.occluderProg);
    gl.uniformMatrix4fv(this.occMvpLoc, false, mvp);
    gl.uniformMatrix4fv(this.occModelLoc, false, IDENTITY_MAT4);
    gl.uniform4f(this.occColorLoc, color[0], color[1], color[2], color[3]);
    gl.uniform1f(this.occLitSurfacesLoc, 0.0);
    gl.uniform1i(this.occSurfaceKindLoc, 0);
    gl.bindVertexArray(mesh.vao);
    gl.drawElements(gl.TRIANGLES, mesh.indexCount, gl.UNSIGNED_INT, 0);
    gl.bindVertexArray(null);
  }

  /** Render a Pass 1 lit dark technical surface (or bit-for-bit classic void when `litSurfaces` is false). */
  drawSolidSurface(mesh: GpuSolidMesh, opts: SolidSurfaceDrawOptions): void {
    if (mesh.indexCount === 0) {
      return;
    }
    const gl = this.gl;
    const lit = opts.graphics.litSurfaces && opts.surfaceKind !== 0;

    gl.useProgram(this.occluderProg);
    gl.uniformMatrix4fv(this.occMvpLoc, false, opts.mvp);
    gl.uniformMatrix4fv(this.occModelLoc, false, opts.modelMat);
    gl.uniform4f(
      this.occColorLoc,
      opts.baseColor[0],
      opts.baseColor[1],
      opts.baseColor[2],
      opts.baseColor[3]
    );
    gl.uniform1f(this.occLitSurfacesLoc, lit ? 1.0 : 0.0);
    gl.uniform1i(this.occSurfaceKindLoc, lit ? opts.surfaceKind : 0);

    if (lit) {
      const l = opts.lighting;
      const tOrig = opts.terrainOriginEnu;
      gl.uniform1f(this.occDynamicLightingLoc, opts.graphics.dynamicLighting ? 1.0 : 0.0);
      gl.uniform1f(this.occRayTracedShadowsLoc, opts.graphics.rayTracedShadows ? 1.0 : 0.0);
      gl.uniform1f(this.occProceduralSurfaceFxLoc, opts.graphics.proceduralSurfaceFx ? 1.0 : 0.0);
      gl.uniform3f(this.occSunDirLoc, l.sunDirWorld[0], l.sunDirWorld[1], l.sunDirWorld[2]);
      gl.uniform1f(this.occSunVisLoc, l.sunVisibility);
      gl.uniform3f(
        this.occPlumePosLoc,
        l.plumeLightPosCamRel[0],
        l.plumeLightPosCamRel[1],
        l.plumeLightPosCamRel[2]
      );
      gl.uniform3f(
        this.occPlumeColorLoc,
        l.plumeLightColor[0],
        l.plumeLightColor[1],
        l.plumeLightColor[2]
      );
      gl.uniform1f(this.occPlumeIntensityLoc, l.plumeLightIntensity);
      gl.uniform1f(this.occPlumeRadiusLoc, l.plumeLightRadiusM);
      gl.uniform3f(
        this.occAmbientColorLoc,
        l.ambientBounceColor[0],
        l.ambientBounceColor[1],
        l.ambientBounceColor[2]
      );
      gl.uniform1f(this.occAmbientIntensityLoc, l.ambientBounceIntensity);
      gl.uniform3f(this.occRimColorLoc, opts.rimColor[0], opts.rimColor[1], opts.rimColor[2]);
      gl.uniform1f(this.occRimIntensityLoc, opts.rimIntensity);
      gl.uniform1f(this.occReentryHeatLoc, l.reentryHeatFactor);
      gl.uniform1f(this.occTimeSecLoc, l.timeSec);
      gl.uniform3f(
        this.occTerrainOriginLoc,
        tOrig ? tOrig[0] : 0,
        tOrig ? tOrig[1] : 0,
        tOrig ? tOrig[2] : 0
      );
      gl.uniform1i(this.occCraterCountLoc, l.craterCount);
      if (l.craterCount > 0) {
        gl.uniform4fv(this.occCraterDataLoc, l.craterData);
      }
      gl.uniform3f(
        this.occSplashdownCenterLoc,
        l.splashdownCenter[0],
        l.splashdownCenter[1],
        l.splashdownCenter[2]
      );
    }

    gl.bindVertexArray(mesh.vao);
    gl.drawElements(gl.TRIANGLES, mesh.indexCount, gl.UNSIGNED_INT, 0);
    gl.bindVertexArray(null);
  }

  /** Render instanced view-dependent GPU silhouette contours for a `GpuSolidMesh`. */
  drawSilhouettes(mesh: GpuSolidMesh, opts: SilhouetteDrawOptions): void {
    if (!mesh.silhouetteVao || mesh.silhouetteEdgeCount === 0) {
      return;
    }
    const gl = this.gl;
    gl.useProgram(this.silhouetteProg);
    gl.uniformMatrix4fv(this.silMvpLoc, false, opts.mvp);
    gl.uniformMatrix4fv(this.silModelLoc, false, opts.modelMat);
    gl.uniform2f(this.silResLoc, opts.widthPxRes, opts.heightPxRes);
    gl.uniform1f(this.silDprLoc, opts.dpr);
    gl.uniform4f(this.silColorLoc, opts.color[0], opts.color[1], opts.color[2], opts.color[3]);
    gl.uniform1f(this.silWidthLoc, opts.widthPx);
    gl.uniform1f(this.silDistTaperLoc, opts.distanceTaper ?? 0.00004);

    gl.bindVertexArray(mesh.silhouetteVao);
    gl.drawArraysInstanced(gl.TRIANGLES, 0, 6, mesh.silhouetteEdgeCount);
    gl.bindVertexArray(null);
  }

  /** Render an instanced screen-space analytical SDF thick-line buffer. */
  drawLines(buffer: GpuLineBuffer, opts: LineDrawOptions): void {
    this.vectorLinePipeline.drawLines(buffer, opts);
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
    this.vectorLinePipeline.dispose();
    gl.deleteProgram(this.occluderProg);
    gl.deleteProgram(this.silhouetteProg);
    gl.deleteProgram(this.starProg);
    gl.deleteVertexArray(this.starVao);
    gl.deleteBuffer(this.starVbo);
  }
}
