/**
 * Analytical GPU Ray-Marched Volumetric Plumes & Hypersonic Reentry Plasma
 * Pipeline for WebGL2.
 *
 * Renders pooled `VolumetricDrawSlot` entries in exact local bounding-volume
 * coordinates (`[-1, 1]^3`) with ZERO per-frame heap allocations:
 *   - Mode 0 (`ROCKET_PLUME_ATMO`): 10-step Saturn V F-1 atmospheric exhaust
 *     plume with bright white-gold standing Mach shock diamonds, incandescent
 *     amber-orange core, animated turbulent shear edge, and smooth transition
 *     into vacuum expansion as `atmoDensity: 1 -> 0`.
 *   - Mode 1 (`ROCKET_PLUME_VACUUM`): 10-step expanding bell-shaped vacuum
 *     ionization plume for J-2 (cyan-violet), DPS/SPS/APS (warm amber-rose).
 *   - Mode 2 (`REENTRY_BOW_SHOCK`): 12-step detached paraboloid hypersonic
 *     bow-shock plasma sheath & swirling ionized violet-magenta wake ahead of
 *     CM-107 Columbia's AVCOAT heat shield during Stage 5 atmospheric entry.
 *
 * Depth Safety:
 *   - Automatically switches between front-face (`CULL_FACE = BACK`, outside
 *     box -> exact Pass 1 depth occlusion behind spacecraft hulls) and
 *     back-face (`CULL_FACE = FRONT`, camera inside box -> never vanishes on
 *     close-up zoom) per slot with zero allocations.
 *   - Also renders cleanly into Pass 4 half-resolution HDR bloom extraction.
 */

import { createShaderProgram } from "./linePipeline";
import { mat4Multiply, type Mat4 } from "./math";
import type { VolumetricDrawSlot } from "./scenes/types";

export const VOLUMETRIC_VS = `#version 300 es
precision highp float;

layout(location = 0) in vec3 aPosition;

uniform mat4 uModelViewProj;

out vec3 vLocalPos;

void main() {
  vLocalPos = aPosition;
  gl_Position = uModelViewProj * vec4(aPosition, 1.0);
}
`;

export const VOLUMETRIC_FS = `#version 300 es
precision highp float;

in vec3 vLocalPos;

uniform mat4 uInvModelMat;
uniform int uKind;
uniform float uIntensity;
uniform float uAtmoDensity;
uniform vec3 uCoreColor;
uniform vec3 uOuterColor;
uniform float uNozzleRadiusFrac;
uniform float uTimeSec;
uniform float uBloomScale;

out vec4 fragColor;

// Exact ray vs unit AABB [-1, 1]^3 intersection
bool intersectUnitBox(vec3 ro, vec3 rd, out float tNear, out float tFar) {
  vec3 safeRd = vec3(
    abs(rd.x) > 1e-6 ? rd.x : (rd.x < 0.0 ? -1e-6 : 1e-6),
    abs(rd.y) > 1e-6 ? rd.y : (rd.y < 0.0 ? -1e-6 : 1e-6),
    abs(rd.z) > 1e-6 ? rd.z : (rd.z < 0.0 ? -1e-6 : 1e-6)
  );
  vec3 invRd = 1.0 / safeRd;
  vec3 t0 = (-vec3(1.0) - ro) * invRd;
  vec3 t1 = (vec3(1.0) - ro) * invRd;
  vec3 tMin = min(t0, t1);
  vec3 tMax = max(t0, t1);
  tNear = max(max(tMin.x, tMin.y), tMin.z);
  tFar = min(min(tMax.x, tMax.y), tMax.z);
  return tFar > max(tNear, 0.0);
}

void main() {
  if (uIntensity <= 0.002) {
    discard;
  }

  // Camera eye is [0, 0, 0] in camera-relative space -> roLocal = uInvModelMat[3].xyz
  vec3 ro = uInvModelMat[3].xyz;
  vec3 rayVec = vLocalPos - ro;
  float rLen = length(rayVec);
  if (rLen <= 1e-5) {
    discard;
  }
  vec3 rd = rayVec / rLen;

  float tNearBox;
  float tFarBox;
  if (!intersectUnitBox(ro, rd, tNearBox, tFarBox)) {
    discard;
  }

  float tStart = max(tNearBox, 0.0);
  float tEnd = tFarBox;
  float marchLen = tEnd - tStart;
  if (marchLen <= 1e-4) {
    discard;
  }

  vec3 accum = vec3(0.0);
  float r0 = clamp(uNozzleRadiusFrac, 0.08, 0.92);

  if (uKind == 0) {
    // MODE 0: ROCKET_PLUME_ATMO (Saturn V F-1 Mach shock diamonds + turbulent shear + vacuum transition)
    float atmo = clamp(uAtmoDensity, 0.0, 1.0);
    float dt = marchLen / 10.0;

    for (int i = 0; i < 10; i++) {
      float t = tStart + (float(i) + 0.5) * dt;
      vec3 p = ro + rd * t;
      // Axial exhaust coordinate s in [0, 1] (0 = nozzle exit at z=-1, 1 = tail at z=+1)
      float s = clamp((p.z + 1.0) * 0.5, 0.0, 1.0);
      float r = length(p.xy);

      // Standing Mach shock cell wave along exhaust axis
      float cellFreq = 4.8 + 3.2 * atmo;
      float cellAngle = s * cellFreq * 6.2831853 - uTimeSec * (3.0 + 4.5 * (1.0 - atmo));
      float cosCell = cos(cellAngle);
      float diamondWave = 0.5 + 0.5 * cosCell;
      float d2 = diamondWave * diamondWave;
      float diamondPeak = d2 * d2;

      // Plume radius widens smoothly as atmospheric pressure drops to vacuum
      float endR = mix(0.94, min(0.82, r0 * 1.95), atmo);
      float parabolicS = s * (1.42 - 0.42 * s);
      float scallop = 1.0 + 0.085 * atmo * cosCell * (1.0 - s * 0.6);
      float envR = max(mix(r0, endR, parabolicS) * scallop, 0.05);
      float rNorm = r / envR;

      // Fast deterministic animated shear turbulence
      float turb =
        0.5 +
        0.5 *
          sin(p.z * 13.0 - uTimeSec * 29.0 + sin(p.x * 8.5 + p.y * 7.2) * 1.6) *
          cos(p.y * 10.5 - p.x * 7.8 + uTimeSec * 21.0);

      float edgeMask = 1.0 - smoothstep(0.18, 1.0, rNorm + (turb - 0.5) * 0.16 * (0.25 + s));
      float axialMask = smoothstep(0.0, 0.055, s) * (1.0 - smoothstep(0.32, 1.0, s));
      float coreMask = exp(-(rNorm * rNorm) * (3.6 + 1.8 * atmo));
      float machNode = diamondPeak * atmo * coreMask * (1.0 - smoothstep(0.06, 0.88, s));

      float dens = edgeMask * axialMask * (0.42 + 0.58 * coreMask);
      vec3 sampleCol = mix(uOuterColor, uCoreColor, clamp(coreMask * 0.72 + machNode * 0.9, 0.0, 1.0));
      // Unmistakable white-gold Mach compression diamonds
      sampleCol += vec3(1.0, 0.96, 0.80) * (machNode * 1.65);

      accum += sampleCol * (dens * dt * 0.82);
    }

    accum *= uIntensity;
  } else if (uKind == 1) {
    // MODE 1: ROCKET_PLUME_VACUUM (J-2 / DPS / SPS / APS expanding vacuum ionization bell)
    float dt = marchLen / 10.0;

    for (int i = 0; i < 10; i++) {
      float t = tStart + (float(i) + 0.5) * dt;
      vec3 p = ro + rd * t;
      float s = clamp((p.z + 1.0) * 0.5, 0.0, 1.0);
      float r = length(p.xy);

      // Wide vacuum bell expansion
      float expand = sqrt(max(s, 0.002));
      float envR = max(mix(r0, 0.96, expand * 0.86 + s * 0.14), 0.05);
      float rNorm = r / envR;

      float shimmer =
        0.86 + 0.14 * sin(s * 18.0 - uTimeSec * 24.0 + r * 6.0) * cos(p.x * 5.0 - p.y * 5.0);

      float edgeMask = 1.0 - smoothstep(0.12, 1.0, rNorm);
      float axialMask = smoothstep(0.0, 0.05, s) * (1.0 - smoothstep(0.18, 1.0, s));
      float nozzleCore = exp(-s * 4.2) * exp(-(rNorm * rNorm) * 4.0);
      float outerHalo = edgeMask * axialMask * (0.28 + 0.52 * exp(-(rNorm * rNorm) * 1.6));

      vec3 sampleCol = mix(uOuterColor, uCoreColor, clamp(nozzleCore * 1.35 + (1.0 - rNorm) * 0.35, 0.0, 1.0));
      float dens = (outerHalo * 0.58 + nozzleCore * 0.95) * shimmer;

      accum += sampleCol * (dens * dt * 0.72);
    }

    accum *= uIntensity;
  } else {
    // MODE 2: REENTRY_BOW_SHOCK (12-step detached paraboloid bow-shock plasma sheath & wake)
    float dt = marchLen / 12.0;

    for (int i = 0; i < 12; i++) {
      float t = tStart + (float(i) + 0.5) * dt;
      vec3 p = ro + rd * t;
      float r = length(p.xy);
      float r2 = r * r;

      // Smooth box-wall fade so bounding box seams are strictly invisible
      float boxFade =
        (1.0 - smoothstep(0.76, 1.0, max(abs(p.x), abs(p.y)))) *
        (1.0 - smoothstep(0.78, 1.0, abs(p.z)));

      // Detached paraboloid shock front standing off ahead of heat shield (apex at z = -0.76)
      float zShock = -0.76 + 0.68 * r2;
      float dz = p.z - zShock;

      if (dz > -0.06 && boxFade > 0.002) {
        // 1. White-hot stagnation peak right at the heat-shield nose (#fff6e0)
        float stagPeak =
          smoothstep(-0.05, 0.025, dz) *
          exp(-max(dz, 0.0) * 8.5) *
          exp(-r2 * 4.2);

        // 2. Glowing amber-crimson detached shock compression layer (#ff5a2a)
        float shockLayer =
          smoothstep(-0.05, 0.03, dz) *
          exp(-max(dz, 0.0) * 5.2) *
          (1.0 - smoothstep(0.45, 0.98, r));

        // 3. Swirling ionized violet-magenta plasma wake streaming aft (#b85cff)
        float wakeRad = 0.34 + 0.44 * clamp(dz, 0.0, 1.5);
        float wNorm = r / max(wakeRad, 0.1);
        float angle = (abs(p.x) + abs(p.y)) > 1e-4 ? atan(p.y, p.x) : 0.0;
        float swirl =
          0.55 +
          0.45 *
            sin(angle * 3.0 + p.z * 8.5 - uTimeSec * 16.0) *
            cos(p.z * 11.5 - uTimeSec * 23.0 + r * 5.5);
        float wakeLayer =
          smoothstep(0.03, 0.28, dz) *
          (1.0 - smoothstep(0.42, 1.65, dz)) *
          exp(-(wNorm * wNorm) * 1.55) *
          swirl;

        vec3 stagCol = vec3(1.0, 0.965, 0.878);
        vec3 shockCol = mix(
          vec3(1.0, 0.353, 0.165),
          vec3(1.0, 0.64, 0.24),
          clamp(1.0 - r * 1.15, 0.0, 1.0)
        );
        vec3 wakeCol = vec3(0.722, 0.361, 1.0);

        vec3 sampleCol =
          stagCol * (stagPeak * 1.55) +
          shockCol * (shockLayer * 0.95) +
          wakeCol * (wakeLayer * 0.68);

        accum += sampleCol * (boxFade * dt * 0.88);
      }
    }

    accum *= uIntensity;
  }

  // Soft HDR knee so plume & plasma cores stay luminous without flat clipping
  vec3 mapped = (accum * uBloomScale) / (vec3(1.0) + accum * 0.36);
  float peak = max(mapped.r, max(mapped.g, mapped.b));
  if (peak <= 0.002) {
    discard;
  }

  fragColor = vec4(mapped, 1.0);
}
`;

// Unit cube [-1, 1]^3 with strictly outward CCW triangle winding
const UNIT_CUBE_POSITIONS = new Float32Array([
  -1, -1, -1, 1, -1, -1, 1, 1, -1, -1, 1, -1, -1, -1, 1, 1, -1, 1, 1, 1, 1, -1, 1, 1,
]);

const UNIT_CUBE_INDICES = new Uint32Array([
  // +X (1, 2, 6, 5)
  1, 2, 6, 1, 6, 5,
  // -X (4, 7, 3, 0)
  4, 7, 3, 4, 3, 0,
  // +Y (3, 7, 6, 2)
  3, 7, 6, 3, 6, 2,
  // -Y (4, 0, 1, 5)
  4, 0, 1, 4, 1, 5,
  // +Z (4, 5, 6, 7)
  4, 5, 6, 4, 6, 7,
  // -Z (3, 2, 1, 0)
  3, 2, 1, 3, 1, 0,
]);

/**
 * Build an oriented bounding-box transform `modelMat` (from unit local cube
 * `[-1, 1]^3` -> camera-relative world space), its exact analytical inverse
 * `invModelMat`, and `mvp = viewProjMat * modelMat` in-place with ZERO heap
 * allocations.
 *
 * The box starts at `startCamRel` (`zLocal = -1`) and extends along unit vector
 * `(axisZ_x, axisZ_y, axisZ_z)` for `lengthM` (`zLocal = +1`), with lateral
 * half-width `halfRadiusM` in `xLocal, yLocal`.
 */
export function buildOrientedPlumeBoxTransform(
  startCamRelX: number,
  startCamRelY: number,
  startCamRelZ: number,
  axisZx: number,
  axisZy: number,
  axisZz: number,
  lengthM: number,
  halfRadiusM: number,
  viewProjMat: Mat4,
  outModel: Float32Array,
  outInvModel: Float32Array,
  outMvp: Float32Array
): boolean {
  const zLen = Math.hypot(axisZx, axisZy, axisZz);
  if (
    !Number.isFinite(zLen) ||
    zLen <= 1e-6 ||
    !Number.isFinite(lengthM) ||
    lengthM <= 1e-3 ||
    !Number.isFinite(halfRadiusM) ||
    halfRadiusM <= 1e-3
  ) {
    return false;
  }

  const wz = axisZz / zLen;
  const wx = axisZx / zLen;
  const wy = axisZy / zLen;

  // Orthonormal right-handed basis {u, v, w}: u = normalize(w x ref), v = w x u => u x v = +w
  const refX = Math.abs(wz) < 0.88 ? 0 : 1;
  const refY = 0;
  const refZ = Math.abs(wz) < 0.88 ? 1 : 0;

  let ux = wy * refZ - wz * refY;
  let uy = wz * refX - wx * refZ;
  let uz = wx * refY - wy * refX;
  const uLen = Math.hypot(ux, uy, uz);
  if (uLen <= 1e-6) {
    return false;
  }
  ux /= uLen;
  uy /= uLen;
  uz /= uLen;

  const vx = wy * uz - wz * uy;
  const vy = wz * ux - wx * uz;
  const vz = wx * uy - wy * ux;

  const halfZ = lengthM * 0.5;
  const halfR = halfRadiusM;

  // Box center in camera-relative world space
  const tx = startCamRelX + wx * halfZ;
  const ty = startCamRelY + wy * halfZ;
  const tz = startCamRelZ + wz * halfZ;

  // Forward model matrix: [u*halfR, v*halfR, w*halfZ, t]
  outModel[0] = ux * halfR;
  outModel[1] = uy * halfR;
  outModel[2] = uz * halfR;
  outModel[3] = 0;

  outModel[4] = vx * halfR;
  outModel[5] = vy * halfR;
  outModel[6] = vz * halfR;
  outModel[7] = 0;

  outModel[8] = wx * halfZ;
  outModel[9] = wy * halfZ;
  outModel[10] = wz * halfZ;
  outModel[11] = 0;

  outModel[12] = Math.fround(tx);
  outModel[13] = Math.fround(ty);
  outModel[14] = Math.fround(tz);
  outModel[15] = 1;

  // Exact analytical inverse: rows are u/halfR, v/halfR, w/halfZ with negated dot translations
  const invR = 1 / halfR;
  const invZ = 1 / halfZ;

  outInvModel[0] = ux * invR;
  outInvModel[1] = vx * invR;
  outInvModel[2] = wx * invZ;
  outInvModel[3] = 0;

  outInvModel[4] = uy * invR;
  outInvModel[5] = vy * invR;
  outInvModel[6] = wy * invZ;
  outInvModel[7] = 0;

  outInvModel[8] = uz * invR;
  outInvModel[9] = vz * invR;
  outInvModel[10] = wz * invZ;
  outInvModel[11] = 0;

  outInvModel[12] = -(ux * tx + uy * ty + uz * tz) * invR;
  outInvModel[13] = -(vx * tx + vy * ty + vz * tz) * invR;
  outInvModel[14] = -(wx * tx + wy * ty + wz * tz) * invZ;
  outInvModel[15] = 1;

  mat4Multiply(viewProjMat, outModel, outMvp);
  return true;
}

/**
 * Zero-allocation WebGL2 pipeline for analytical ray-marched rocket plumes
 * and hypersonic reentry plasma bow shocks.
 */
export class VolumetricPipeline {
  private readonly gl: WebGL2RenderingContext;

  private readonly prog: WebGLProgram;
  private readonly mvpLoc: WebGLUniformLocation | null;
  private readonly invModelLoc: WebGLUniformLocation | null;
  private readonly kindLoc: WebGLUniformLocation | null;
  private readonly intensityLoc: WebGLUniformLocation | null;
  private readonly atmoDensityLoc: WebGLUniformLocation | null;
  private readonly coreColorLoc: WebGLUniformLocation | null;
  private readonly outerColorLoc: WebGLUniformLocation | null;
  private readonly nozzleRadiusFracLoc: WebGLUniformLocation | null;
  private readonly timeSecLoc: WebGLUniformLocation | null;
  private readonly bloomScaleLoc: WebGLUniformLocation | null;

  private readonly cubeVao: WebGLVertexArrayObject;
  private readonly cubeVbo: WebGLBuffer;
  private readonly cubeEbo: WebGLBuffer;

  constructor(gl: WebGL2RenderingContext) {
    this.gl = gl;

    this.prog = createShaderProgram(gl, VOLUMETRIC_VS, VOLUMETRIC_FS);
    this.mvpLoc = gl.getUniformLocation(this.prog, "uModelViewProj");
    this.invModelLoc = gl.getUniformLocation(this.prog, "uInvModelMat");
    this.kindLoc = gl.getUniformLocation(this.prog, "uKind");
    this.intensityLoc = gl.getUniformLocation(this.prog, "uIntensity");
    this.atmoDensityLoc = gl.getUniformLocation(this.prog, "uAtmoDensity");
    this.coreColorLoc = gl.getUniformLocation(this.prog, "uCoreColor");
    this.outerColorLoc = gl.getUniformLocation(this.prog, "uOuterColor");
    this.nozzleRadiusFracLoc = gl.getUniformLocation(this.prog, "uNozzleRadiusFrac");
    this.timeSecLoc = gl.getUniformLocation(this.prog, "uTimeSec");
    this.bloomScaleLoc = gl.getUniformLocation(this.prog, "uBloomScale");

    const vao = gl.createVertexArray();
    const vbo = gl.createBuffer();
    const ebo = gl.createBuffer();
    if (!vao || !vbo || !ebo) {
      throw new Error("WebGL2 failed to create VolumetricPipeline cube buffers.");
    }
    this.cubeVao = vao;
    this.cubeVbo = vbo;
    this.cubeEbo = ebo;

    gl.bindVertexArray(vao);
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.bufferData(gl.ARRAY_BUFFER, UNIT_CUBE_POSITIONS, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 12, 0);

    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ebo);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, UNIT_CUBE_INDICES, gl.STATIC_DRAW);

    gl.bindVertexArray(null);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, null);
  }

  /** No-op resize hook for symmetric pipeline lifecycle management. */
  resize(_widthPx: number, _heightPx: number): void {
    // Analytical pipeline has no resolution-dependent FBOs
  }

  /**
   * Render a single pooled `VolumetricDrawSlot`.
   * Caller must configure `DEPTH_TEST = LEQUAL`, `depthMask(false)`, and
   * additive blending (`SRC_ALPHA, ONE` in Pass 3 or `ONE, ONE` in Pass 4).
   */
  draw(slot: VolumetricDrawSlot, bloomExtract = false): void {
    if (!Number.isFinite(slot.intensity) || slot.intensity <= 0.002) {
      return;
    }

    const gl = this.gl;
    // Camera eye in local box space is invModelMat[12..14]; cull front faces if camera is inside box
    const camInsideBox =
      Math.abs(slot.invModelMat[12]) < 1.03 &&
      Math.abs(slot.invModelMat[13]) < 1.03 &&
      Math.abs(slot.invModelMat[14]) < 1.03;

    gl.enable(gl.CULL_FACE);
    gl.cullFace(camInsideBox ? gl.FRONT : gl.BACK);

    gl.useProgram(this.prog);
    gl.uniformMatrix4fv(this.mvpLoc, false, slot.mvp);
    gl.uniformMatrix4fv(this.invModelLoc, false, slot.invModelMat);
    gl.uniform1i(this.kindLoc, slot.kind);
    gl.uniform1f(this.intensityLoc, slot.intensity);
    gl.uniform1f(this.atmoDensityLoc, slot.atmoDensity);
    gl.uniform3f(this.coreColorLoc, slot.coreColor[0], slot.coreColor[1], slot.coreColor[2]);
    gl.uniform3f(this.outerColorLoc, slot.outerColor[0], slot.outerColor[1], slot.outerColor[2]);
    gl.uniform1f(this.nozzleRadiusFracLoc, slot.nozzleRadiusFrac);
    gl.uniform1f(this.timeSecLoc, slot.timeSec);
    gl.uniform1f(this.bloomScaleLoc, bloomExtract ? 0.68 : 1.0);

    gl.bindVertexArray(this.cubeVao);
    gl.drawElements(gl.TRIANGLES, UNIT_CUBE_INDICES.length, gl.UNSIGNED_INT, 0);
    gl.bindVertexArray(null);
    gl.disable(gl.CULL_FACE);
  }

  dispose(): void {
    const gl = this.gl;
    gl.deleteProgram(this.prog);
    gl.deleteVertexArray(this.cubeVao);
    gl.deleteBuffer(this.cubeVbo);
    gl.deleteBuffer(this.cubeEbo);
  }
}
