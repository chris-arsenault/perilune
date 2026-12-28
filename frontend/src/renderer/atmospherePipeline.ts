/**
 * Analytical GPU Ray-Marched Celestial Atmosphere Pipeline for WebGL2.
 *
 * Renders physically inspired Rayleigh/Mie Earth atmospheres (with electric
 * cyan-blue sunlit limb, warm golden-amber solar terminator sunset band,
 * forward Mie limb halo, and obsidian night fade) and crisp silver-white /
 * deep-blue Earthshine lunar limb halos.
 *
 * Geometry & Depth Safety:
 *   - Outside a bounded celestial atmosphere (`camDist > outerRadius * 1.005` and
 *     fully within `farPlaneM`): renders front faces of a subdivision-3 unit
 *     icosphere scaled to `outerRadiusM * 1.004` (inradius > 1.0008) with
 *     `DEPTH_TEST = LEQUAL`, `depthMask(false)`, and additive blending
 *     (`SRC_ALPHA, ONE`). Pass 1 spacecraft and nearer-body occluders mask the
 *     atmosphere automatically, keeping 185 km LEO cleanly on the depth-tested
 *     icosphere path.
 *   - Inside or skimming a real-scale planetary atmosphere (`SaturnLaunchScene`,
 *     `CmReentryScene` Recovery ENU, `122 km` pre-EI approach): renders a
 *     sky-depth fullscreen triangle (`z = 0.9999999`) with exact orthonormal
 *     view-ray reconstruction so the curved atmospheric limb glows cleanly
 *     above the solid Earth occluder and behind vehicles with zero clipping.
 *
 * All sphere coordinates are normalized by `outerRadiusM` in float64 on CPU
 * before uploading to WebGL2 to eliminate float32 catastrophic cancellation.
 * ZERO per-frame heap allocations.
 */

import { createShaderProgram } from "./linePipeline";
import { mat4Multiply, type Mat4 } from "./math";
import type { AtmosphereDrawSlot } from "./scenes/types";

export const ATMOSPHERE_SPHERE_VS = `#version 300 es
precision highp float;

layout(location = 0) in vec3 aPosition;

uniform mat4 uModelViewProj;
uniform mat4 uModelMat;

out vec3 vRayVec;

void main() {
  vec4 worldPos = uModelMat * vec4(aPosition, 1.0);
  // Camera eye is strictly at [0, 0, 0] in camera-relative world space
  vRayVec = worldPos.xyz;
  gl_Position = uModelViewProj * vec4(aPosition, 1.0);
}
`;

export const ATMOSPHERE_SKY_VS = `#version 300 es
precision highp float;

uniform vec3 uCamRight;
uniform vec3 uCamUp;
uniform vec3 uCamForward;
uniform float uTanHalfFovX;
uniform float uTanHalfFovY;

out vec3 vRayVec;

void main() {
  // Fullscreen triangle from gl_VertexID (0, 1, 2) positioned at far sky depth
  float x = float((gl_VertexID & 1) << 2) - 1.0;
  float y = float((gl_VertexID & 2) << 1) - 1.0;
  vRayVec = uCamForward + uCamRight * (x * uTanHalfFovX) + uCamUp * (y * uTanHalfFovY);
  gl_Position = vec4(x, y, 0.9999999, 1.0);
}
`;

export const ATMOSPHERE_FS = `#version 300 es
precision highp float;

in vec3 vRayVec;

// Planet center & inner radius normalized by outerRadiusM on CPU in float64
uniform vec3 uCenterNorm;
uniform float uInnerRadiusNorm;
uniform vec3 uSunDir;
uniform int uKind;
uniform float uIntensity;
uniform float uDepthBiasNorm;

out vec4 fragColor;

// Cancellation-free ray-sphere intersection (ray origin = 0, unit dir rd, sphere (c, r))
bool intersectSphere(vec3 rd, vec3 c, float r, out float tNear, out float tFar) {
  float b = dot(c, rd);
  vec3 perp = c - rd * b;
  float d2 = dot(perp, perp);
  float disc = r * r - d2;
  if (disc <= 0.0) {
    tNear = 0.0;
    tFar = 0.0;
    return false;
  }
  float h = sqrt(max(disc, 0.0));
  tNear = b - h;
  tFar = b + h;
  return tFar > 0.0;
}

void main() {
  if (uIntensity <= 0.001) {
    discard;
  }

  float rLen = length(vRayVec);
  if (rLen <= 1e-5) {
    discard;
  }
  vec3 rd = vRayVec / rLen;

  float sLen = length(uSunDir);
  vec3 L = sLen > 1e-5 ? (uSunDir / sLen) : vec3(0.0, 0.0, 1.0);

  float tOuterNear;
  float tOuterFar;
  if (!intersectSphere(rd, uCenterNorm, 1.0, tOuterNear, tOuterFar)) {
    discard;
  }

  float rIn = clamp(uInnerRadiusNorm, 0.5, 0.998);
  float tInnerNear;
  float tInnerFar;
  bool hitInner = intersectSphere(rd, uCenterNorm, rIn, tInnerNear, tInnerFar) && tInnerNear > 0.0;

  float tNear = max(tOuterNear, 0.0);
  float tFar = hitInner ? min(tOuterFar, tInnerNear) : tOuterFar;
  float marchLen = tFar - tNear;
  if (marchLen <= 1e-5) {
    discard;
  }

  float atmoThick = max(1.0 - rIn, 1e-4);
  // Scale-invariant grazing chord normalization (~2*sqrt(2*h))
  float chordRef = max(sqrt(2.0 * atmoThick), 0.04);

  vec3 accum = vec3(0.0);

  if (uKind == 0) {
    // EARTH_RAYLEIGH_MIE: 8-step analytical Rayleigh + sunset terminator + forward Mie glow
    float dt = marchLen / 8.0;
    float normStep = (dt / chordRef) * (1.0 + clamp(uDepthBiasNorm, -0.5, 1.5));
    float opticalDepth = 0.0;

    for (int i = 0; i < 8; i++) {
      float t = tNear + (float(i) + 0.5) * dt;
      vec3 sampleVec = rd * t - uCenterNorm;
      float sDist = length(sampleVec);
      vec3 upDir = sDist > 1e-5 ? (sampleVec / sDist) : vec3(0.0, 0.0, 1.0);
      float altNorm = clamp((sDist - rIn) / atmoThick, 0.0, 1.0);

      float rho = exp(-altNorm * 5.2);
      float sunDot = clamp(dot(upDir, L), -1.0, 1.0);

      // Electric cyan-blue Rayleigh scattering on sunlit limb (#29a8ff -> #52d6ff)
      float dayFactor = smoothstep(-0.14, 0.24, sunDot);
      vec3 rayleighCol = mix(
        vec3(0.161, 0.659, 1.0),
        vec3(0.322, 0.839, 1.0),
        clamp(1.0 - altNorm * 0.85, 0.0, 1.0)
      );

      // Warm golden-amber sunset band (#ff8c3a) along the -0.12..+0.15 solar terminator
      float termX = (sunDot - 0.015) / 0.135;
      float sunsetBand = exp(-(termX * termX));
      vec3 sunsetCol = vec3(1.0, 0.549, 0.227);

      float weight = rho * normStep;
      opticalDepth += weight * dayFactor;
      accum += (rayleighCol * (dayFactor * 0.92) + sunsetCol * (sunsetBand * (0.48 + 0.52 * (1.0 - altNorm)))) * weight;
    }

    // Crisp forward Mie limb glow when looking toward the Sun (analytic denominator, no exponentiation)
    float cosTheta = clamp(dot(rd, L), -1.0, 1.0);
    float g = 0.74;
    float denom = max(1.0 + g * g - 2.0 * g * cosTheta, 0.09);
    float miePhase = (1.0 - g * g) / (denom * sqrt(denom));
    float mieStrength = clamp(miePhase * 0.055, 0.0, 0.95) * opticalDepth;
    accum += vec3(0.76, 0.90, 1.0) * mieStrength;

    // Keep planet interior wireframe legible while letting the off-limb halo shine cleanly
    float limbGate = hitInner ? 0.36 : 1.0;
    accum *= limbGate * uIntensity * 1.45;
  } else {
    // MOON_EARTHSHINE_LIMB: crisp silver-white sunlit grazing edge + deep-blue Earthshine unlit limb
    float dt = marchLen / 6.0;
    float normStep = dt / chordRef;

    for (int i = 0; i < 6; i++) {
      float t = tNear + (float(i) + 0.5) * dt;
      vec3 sampleVec = rd * t - uCenterNorm;
      float sDist = length(sampleVec);
      vec3 upDir = sDist > 1e-5 ? (sampleVec / sDist) : vec3(0.0, 0.0, 1.0);
      float altNorm = clamp((sDist - rIn) / atmoThick, 0.0, 1.0);

      float rho = exp(-altNorm * 7.2);
      float sunDot = clamp(dot(upDir, L), -1.0, 1.0);
      float dayFactor = smoothstep(-0.08, 0.16, sunDot);

      vec3 sunlitLimb = vec3(0.84, 0.91, 1.0) * (dayFactor * 0.95);
      vec3 earthshineLimb = vec3(0.14, 0.32, 0.64) * ((1.0 - dayFactor) * 0.36);

      accum += (sunlitLimb + earthshineLimb) * (rho * normStep);
    }

    float limbGate = hitInner ? 0.16 : 1.0;
    accum *= limbGate * uIntensity * 1.15;
  }

  // Soft HDR knee so limb halos never clip harshly to flat white
  vec3 mapped = accum / (vec3(1.0) + accum * 0.48);
  float peak = max(mapped.r, max(mapped.g, mapped.b));
  if (peak <= 0.002) {
    discard;
  }

  // Alpha = 1.0 so additive blend (SRC_ALPHA, ONE) adds exact radiance
  fragColor = vec4(mapped, 1.0);
}
`;

interface UnitIcosphereData {
  readonly positions: Float32Array;
  readonly indices: Uint32Array;
}

/** Build a subdivision-2 unit icosphere with strictly outward CCW winding. */
function buildUnitIcosphere(subdivisions = 2): UnitIcosphereData {
  const phi = (1 + Math.sqrt(5)) * 0.5;
  const verts: number[] = [
    -1,
    phi,
    0,
    1,
    phi,
    0,
    -1,
    -phi,
    0,
    1,
    -phi,
    0,
    0,
    -1,
    phi,
    0,
    1,
    phi,
    0,
    -1,
    -phi,
    0,
    1,
    -phi,
    phi,
    0,
    -1,
    phi,
    0,
    1,
    -phi,
    0,
    -1,
    -phi,
    0,
    1,
  ];
  for (let i = 0; i < verts.length; i += 3) {
    const len = Math.hypot(verts[i], verts[i + 1], verts[i + 2]);
    verts[i] /= len;
    verts[i + 1] /= len;
    verts[i + 2] /= len;
  }

  let tris: number[] = [
    0, 11, 5, 0, 5, 1, 0, 1, 7, 0, 7, 10, 0, 10, 11, 1, 5, 9, 5, 11, 4, 11, 10, 2, 10, 7, 6, 7, 1,
    8, 3, 9, 4, 3, 4, 2, 3, 2, 6, 3, 6, 8, 3, 8, 9, 4, 9, 5, 2, 4, 11, 6, 2, 10, 8, 6, 7, 9, 8, 1,
  ];

  const midpointCache = new Map<string, number>();
  const getMidpoint = (i0: number, i1: number): number => {
    const key = i0 < i1 ? `${i0}_${i1}` : `${i1}_${i0}`;
    const existing = midpointCache.get(key);
    if (existing !== undefined) {
      return existing;
    }
    const mx = 0.5 * (verts[i0 * 3] + verts[i1 * 3]);
    const my = 0.5 * (verts[i0 * 3 + 1] + verts[i1 * 3 + 1]);
    const mz = 0.5 * (verts[i0 * 3 + 2] + verts[i1 * 3 + 2]);
    const len = Math.hypot(mx, my, mz);
    const idx = verts.length / 3;
    verts.push(mx / len, my / len, mz / len);
    midpointCache.set(key, idx);
    return idx;
  };

  for (let s = 0; s < subdivisions; s++) {
    const next: number[] = [];
    for (let i = 0; i < tris.length; i += 3) {
      const a = tris[i];
      const b = tris[i + 1];
      const c = tris[i + 2];
      const ab = getMidpoint(a, b);
      const bc = getMidpoint(b, c);
      const ca = getMidpoint(c, a);
      next.push(a, ab, ca, b, bc, ab, c, ca, bc, ab, bc, ca);
    }
    tris = next;
  }

  // Verify outward CCW winding for every triangle
  for (let i = 0; i < tris.length; i += 3) {
    const a = tris[i] * 3;
    const b = tris[i + 1] * 3;
    const c = tris[i + 2] * 3;
    const e1x = verts[b] - verts[a];
    const e1y = verts[b + 1] - verts[a + 1];
    const e1z = verts[b + 2] - verts[a + 2];
    const e2x = verts[c] - verts[a];
    const e2y = verts[c + 1] - verts[a + 1];
    const e2z = verts[c + 2] - verts[a + 2];
    const nx = e1y * e2z - e1z * e2y;
    const ny = e1z * e2x - e1x * e2z;
    const nz = e1x * e2y - e1y * e2x;
    const cx = verts[a] + verts[b] + verts[c];
    const cy = verts[a + 1] + verts[b + 1] + verts[c + 1];
    const cz = verts[a + 2] + verts[b + 2] + verts[c + 2];
    if (nx * cx + ny * cy + nz * cz < 0) {
      const tmp = tris[i + 1];
      tris[i + 1] = tris[i + 2];
      tris[i + 2] = tmp;
    }
  }

  return {
    positions: new Float32Array(verts),
    indices: new Uint32Array(tris),
  };
}

interface AtmoCommonUniforms {
  readonly centerNormLoc: WebGLUniformLocation | null;
  readonly innerRadiusNormLoc: WebGLUniformLocation | null;
  readonly sunDirLoc: WebGLUniformLocation | null;
  readonly kindLoc: WebGLUniformLocation | null;
  readonly intensityLoc: WebGLUniformLocation | null;
  readonly depthBiasNormLoc: WebGLUniformLocation | null;
}

/**
 * Zero-allocation WebGL2 pipeline for analytical ray-marched Earth & Moon
 * celestial atmospheres.
 */
export class AtmospherePipeline {
  private readonly gl: WebGL2RenderingContext;

  private readonly sphereProg: WebGLProgram;
  private readonly sphereMvpLoc: WebGLUniformLocation | null;
  private readonly sphereModelLoc: WebGLUniformLocation | null;
  private readonly sphereCommon: AtmoCommonUniforms;

  private readonly skyProg: WebGLProgram;
  private readonly skyRightLoc: WebGLUniformLocation | null;
  private readonly skyUpLoc: WebGLUniformLocation | null;
  private readonly skyForwardLoc: WebGLUniformLocation | null;
  private readonly skyTanXLoc: WebGLUniformLocation | null;
  private readonly skyTanYLoc: WebGLUniformLocation | null;
  private readonly skyCommon: AtmoCommonUniforms;

  private readonly sphereVao: WebGLVertexArrayObject;
  private readonly sphereVbo: WebGLBuffer;
  private readonly sphereEbo: WebGLBuffer;
  private readonly sphereIndexCount: number;
  private readonly emptyVao: WebGLVertexArrayObject;

  // Pre-allocated scratch matrices (zero per-frame heap allocations)
  private readonly modelMat = new Float32Array(16);
  private readonly mvpMat = new Float32Array(16);

  constructor(gl: WebGL2RenderingContext) {
    this.gl = gl;

    this.sphereProg = createShaderProgram(gl, ATMOSPHERE_SPHERE_VS, ATMOSPHERE_FS);
    this.sphereMvpLoc = gl.getUniformLocation(this.sphereProg, "uModelViewProj");
    this.sphereModelLoc = gl.getUniformLocation(this.sphereProg, "uModelMat");
    this.sphereCommon = this.queryCommonUniforms(this.sphereProg);

    this.skyProg = createShaderProgram(gl, ATMOSPHERE_SKY_VS, ATMOSPHERE_FS);
    this.skyRightLoc = gl.getUniformLocation(this.skyProg, "uCamRight");
    this.skyUpLoc = gl.getUniformLocation(this.skyProg, "uCamUp");
    this.skyForwardLoc = gl.getUniformLocation(this.skyProg, "uCamForward");
    this.skyTanXLoc = gl.getUniformLocation(this.skyProg, "uTanHalfFovX");
    this.skyTanYLoc = gl.getUniformLocation(this.skyProg, "uTanHalfFovY");
    this.skyCommon = this.queryCommonUniforms(this.skyProg);

    const sphere = buildUnitIcosphere(3);
    this.sphereIndexCount = sphere.indices.length;

    const vao = gl.createVertexArray();
    const vbo = gl.createBuffer();
    const ebo = gl.createBuffer();
    const emptyVao = gl.createVertexArray();
    if (!vao || !vbo || !ebo || !emptyVao) {
      throw new Error("WebGL2 failed to create AtmospherePipeline buffers.");
    }
    this.sphereVao = vao;
    this.sphereVbo = vbo;
    this.sphereEbo = ebo;
    this.emptyVao = emptyVao;

    gl.bindVertexArray(vao);
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.bufferData(gl.ARRAY_BUFFER, sphere.positions, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 12, 0);

    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ebo);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, sphere.indices, gl.STATIC_DRAW);

    gl.bindVertexArray(null);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, null);
  }

  private queryCommonUniforms(program: WebGLProgram): AtmoCommonUniforms {
    const gl = this.gl;
    return {
      centerNormLoc: gl.getUniformLocation(program, "uCenterNorm"),
      innerRadiusNormLoc: gl.getUniformLocation(program, "uInnerRadiusNorm"),
      sunDirLoc: gl.getUniformLocation(program, "uSunDir"),
      kindLoc: gl.getUniformLocation(program, "uKind"),
      intensityLoc: gl.getUniformLocation(program, "uIntensity"),
      depthBiasNormLoc: gl.getUniformLocation(program, "uDepthBiasNorm"),
    };
  }

  /** No-op resize hook for symmetric pipeline lifecycle management. */
  resize(_widthPx: number, _heightPx: number): void {
    // Analytical pipeline has no resolution-dependent FBOs
  }

  /**
   * Render a single analytical ray-marched celestial atmosphere slot.
   * Caller must bind target FBO, enable `DEPTH_TEST = LEQUAL`, `depthMask(false)`,
   * and additive blending (`SRC_ALPHA, ONE`).
   */
  draw(
    slot: AtmosphereDrawSlot,
    viewProjMat: Mat4,
    viewMat: Mat4,
    projMat: Mat4,
    farPlaneM: number
  ): void {
    const outerR = slot.outerRadiusM;
    if (
      !Number.isFinite(outerR) ||
      outerR <= 0 ||
      !Number.isFinite(slot.intensity) ||
      slot.intensity <= 0.001
    ) {
      return;
    }

    const cx = slot.centerCamRel[0];
    const cy = slot.centerCamRel[1];
    const cz = slot.centerCamRel[2];
    if (!Number.isFinite(cx) || !Number.isFinite(cy) || !Number.isFinite(cz)) {
      return;
    }

    const gl = this.gl;
    const invOuter = 1 / outerR;
    const cNormX = cx * invOuter;
    const cNormY = cy * invOuter;
    const cNormZ = cz * invOuter;
    const innerNorm = Math.min(0.998, Math.max(0.5, slot.innerRadiusM * invOuter));
    const depthBiasNorm = slot.depthBiasM * invOuter;

    const camDist = Math.hypot(cx, cy, cz);
    const useSkyTriangle =
      camDist <= outerR * 1.005 || (farPlaneM > 0 && camDist + outerR * 1.005 > farPlaneM * 0.94);

    if (useSkyTriangle) {
      // Sky-depth fullscreen triangle with exact orthonormal view-ray reconstruction
      const p0 = Math.abs(projMat[0]) > 1e-6 ? projMat[0] : 1;
      const p5 = Math.abs(projMat[5]) > 1e-6 ? projMat[5] : 1;
      gl.disable(gl.CULL_FACE);
      gl.useProgram(this.skyProg);
      // Rows of column-major viewMat are camera right (s), camera up (u), and -forward (-f)
      gl.uniform3f(this.skyRightLoc, viewMat[0], viewMat[4], viewMat[8]);
      gl.uniform3f(this.skyUpLoc, viewMat[1], viewMat[5], viewMat[9]);
      gl.uniform3f(this.skyForwardLoc, -viewMat[2], -viewMat[6], -viewMat[10]);
      gl.uniform1f(this.skyTanXLoc, 1 / p0);
      gl.uniform1f(this.skyTanYLoc, 1 / p5);
      this.uploadCommonUniforms(
        this.skyCommon,
        cNormX,
        cNormY,
        cNormZ,
        innerNorm,
        depthBiasNorm,
        slot
      );

      gl.bindVertexArray(this.emptyVao);
      gl.drawArrays(gl.TRIANGLES, 0, 3);
      gl.bindVertexArray(null);
      return;
    }

    // Bounded 3D subdivision-3 icosphere front-face pass (min face inradius ~0.9968 * 1.004 > 1.0)
    // for exact Pass 1 depth occlusion behind spacecraft & nearer bodies (including 185 km LEO!)
    const meshScale = outerR * 1.004;
    const m = this.modelMat;
    m[0] = meshScale;
    m[1] = 0;
    m[2] = 0;
    m[3] = 0;
    m[4] = 0;
    m[5] = meshScale;
    m[6] = 0;
    m[7] = 0;
    m[8] = 0;
    m[9] = 0;
    m[10] = meshScale;
    m[11] = 0;
    m[12] = Math.fround(cx);
    m[13] = Math.fround(cy);
    m[14] = Math.fround(cz);
    m[15] = 1;
    mat4Multiply(viewProjMat, m, this.mvpMat);

    gl.enable(gl.CULL_FACE);
    gl.cullFace(gl.BACK);
    gl.useProgram(this.sphereProg);
    gl.uniformMatrix4fv(this.sphereMvpLoc, false, this.mvpMat);
    gl.uniformMatrix4fv(this.sphereModelLoc, false, m);
    this.uploadCommonUniforms(
      this.sphereCommon,
      cNormX,
      cNormY,
      cNormZ,
      innerNorm,
      depthBiasNorm,
      slot
    );

    gl.bindVertexArray(this.sphereVao);
    gl.drawElements(gl.TRIANGLES, this.sphereIndexCount, gl.UNSIGNED_INT, 0);
    gl.bindVertexArray(null);
    gl.disable(gl.CULL_FACE);
  }

  private uploadCommonUniforms(
    u: AtmoCommonUniforms,
    cNormX: number,
    cNormY: number,
    cNormZ: number,
    innerNorm: number,
    depthBiasNorm: number,
    slot: AtmosphereDrawSlot
  ): void {
    const gl = this.gl;
    gl.uniform3f(u.centerNormLoc, cNormX, cNormY, cNormZ);
    gl.uniform1f(u.innerRadiusNormLoc, innerNorm);
    gl.uniform3f(u.sunDirLoc, slot.sunDirWorld[0], slot.sunDirWorld[1], slot.sunDirWorld[2]);
    gl.uniform1i(u.kindLoc, slot.kind);
    gl.uniform1f(u.intensityLoc, slot.intensity);
    gl.uniform1f(u.depthBiasNormLoc, depthBiasNorm);
  }

  dispose(): void {
    const gl = this.gl;
    gl.deleteProgram(this.sphereProg);
    gl.deleteProgram(this.skyProg);
    gl.deleteVertexArray(this.sphereVao);
    gl.deleteBuffer(this.sphereVbo);
    gl.deleteBuffer(this.sphereEbo);
    gl.deleteVertexArray(this.emptyVao);
  }
}
