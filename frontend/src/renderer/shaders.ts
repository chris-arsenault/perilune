/**
 * GLSL ES 3.00 (WebGL2) shaders for the Perilune "Chimera" super-HD vector
 * wireframe renderer:
 *   1. Pass 1 lit dark technical surface & matte-void depth occluder pass
 *      (vertex normals, Fresnel silhouette rims, grazing-sun relief & CAD
 *      blueprint cross-hatching, dynamic plume/plasma spill light, analytical
 *      eclipse shadow attenuation, and bit-for-bit classic void fallback)
 *   2. Instanced screen-space analytical capsule-SDF antialiased thick-line shader
 *      with clip-space near-plane clipping, rounded caps, distance taper, X-ray
 *      back-edge tint mode, and emissive bloom extraction mode (Pass 2, Pass 3, Bloom)
 *   3. Instanced view-dependent GPU silhouette contour shader (Pass 3)
 *   4. Celestial starfield point-SDF shader
 *   5. Half-res separable 9-tap Gaussian blur & classic additive bloom composite shaders
 *   6. 4-level Dual-Kawase optical bloom pyramid, subtle horizontal anamorphic
 *      optical streak, and AgX-inspired filmic HDR tone-mapping composite shaders
 */

export const OCCLUDER_VS = `#version 300 es
precision highp float;

layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;

uniform mat4 uModelViewProj;
uniform mat4 uModelMat;

out vec3 vWorldPos;
out vec3 vWorldNormal;
out vec3 vLocalPos;

void main() {
  vec4 worldPos = uModelMat * vec4(aPosition, 1.0);
  vWorldPos = worldPos.xyz;

  // Scale-safe cofactor normal matrix handles rigid, uniform-scaled & non-uniform-scaled meshes
  mat3 m3 = mat3(uModelMat);
  float maxCol = max(max(length(m3[0]), length(m3[1])), max(length(m3[2]), 1e-8));
  mat3 sm3 = m3 / maxCol;
  mat3 adj = mat3(
    cross(sm3[1], sm3[2]),
    cross(sm3[2], sm3[0]),
    cross(sm3[0], sm3[1])
  );
  vec3 nWorld = adj * aNormal;
  float nLen = length(nWorld);
  vWorldNormal = nLen > 1e-6 ? (nWorld / nLen) : vec3(0.0, 0.0, 1.0);
  vLocalPos = aPosition;

  gl_Position = uModelViewProj * vec4(aPosition, 1.0);
}
`;

export const OCCLUDER_FS = `#version 300 es
precision highp float;

in vec3 vWorldPos;
in vec3 vWorldNormal;
in vec3 vLocalPos;

uniform vec4 uColor;
uniform float uLitSurfaces;
uniform float uDynamicLighting;
uniform float uRayTracedShadows;
uniform float uProceduralSurfaceFx;
uniform int uSurfaceKind;

uniform vec3 uSunDir;
uniform float uSunVisibility;
uniform vec3 uPlumeLightPos;
uniform vec3 uPlumeLightColor;
uniform float uPlumeLightIntensity;
uniform float uPlumeLightRadius;
uniform vec3 uAmbientBounceColor;
uniform float uAmbientBounceIntensity;
uniform vec3 uRimColor;
uniform float uRimIntensity;
uniform float uReentryHeat;
uniform float uTimeSec;
uniform vec3 uTerrainOrigin;
uniform vec4 uCraterData[8];
uniform int uCraterCount;
uniform vec3 uSplashdownCenter;

out vec4 fragColor;

// Analytical multi-crater rim & bowl heightfield matching contracts/terrainMath.ts
float evalCraterHeight(vec2 xy) {
  float h = 0.0;
  for (int i = 0; i < 8; i++) {
    if (i >= uCraterCount) {
      break;
    }
    vec4 c = uCraterData[i];
    vec2 d = xy - c.xy;
    float r = max(c.z, 1.0);
    float maxInf = r * 2.5;
    float distSq = dot(d, d);
    if (distSq < maxInf * maxInf) {
      float u = sqrt(max(distSq, 0.0)) / r;
      if (u < 1.0) {
        float t = 1.0 - u * u;
        h -= c.w * (t * t);
      }
      float rimDelta = (u - 1.02) / 0.34;
      float fade = u > 1.8 ? clamp((2.5 - u) / 0.7, 0.0, 1.0) : 1.0;
      float smoothFade = fade * fade * (3.0 - 2.0 * fade);
      float rimH = c.w * 0.175;
      h += rimH * exp(-(rimDelta * rimDelta)) * smoothFade;
    }
  }
  return h;
}

void main() {
  // Bit-for-bit classic matte-void fallback when lit surfaces are disabled
  if (uLitSurfaces < 0.5 || uSurfaceKind == 0) {
    fragColor = uColor;
    return;
  }

  float vnLen = length(vWorldNormal);
  vec3 N = vnLen > 1e-5 ? (vWorldNormal / vnLen) : vec3(0.0, 0.0, 1.0);
  if (!gl_FrontFacing) {
    N = -N;
  }
  float vLen = length(vWorldPos);
  vec3 V = vLen > 1e-5 ? (-vWorldPos / vLen) : vec3(0.0, 0.0, 1.0);
  float sLen = length(uSunDir);
  vec3 L = sLen > 1e-5 ? (uSunDir / sLen) : vec3(0.0, 0.0, 1.0);

  float sunVis = uRayTracedShadows > 0.5 ? clamp(uSunVisibility, 0.0, 1.0) : 1.0;
  float ndl = dot(N, L);
  float ndv = clamp(dot(N, V), 0.0, 1.0);
  float oneMinusNdv = clamp(1.0 - ndv, 0.0, 1.0);
  float fresnel = pow(oneMinusNdv, 3.2);

  // Safe Blinn-Phong solar half-vector gated strictly by positive solar incidence
  vec3 hSum = L + V;
  float hLen = length(hSum);
  float ndh = (ndl > 0.0 && hLen > 1e-5) ? clamp(dot(N, hSum / hLen), 0.0, 1.0) : 0.0;

  // Preserve deep Chimera matte-obsidian base (#05070b) so crisp wireframes dominate
  vec3 col = uColor.rgb;
  vec3 ambientFill = uAmbientBounceColor * (uAmbientBounceIntensity * 0.04);

  if (uSurfaceKind == 1 || uSurfaceKind == 6 || uSurfaceKind == 7) {
    // VEHICLE_HULL (1), KSC_PAD (6), HEATSHIELD (7)
    float diff = max(ndl, 0.0) * sunVis;
    float specPower = uSurfaceKind == 6 ? 18.0 : 36.0;
    float spec = pow(ndh, specPower) * sunVis;

    vec3 sunlitTone = uSurfaceKind == 6
      ? vec3(0.048, 0.064, 0.094)
      : vec3(0.056, 0.090, 0.148);
    vec3 specTone = uSurfaceKind == 6
      ? vec3(0.075, 0.095, 0.125)
      : vec3(0.155, 0.235, 0.355);

    col += ambientFill * (0.45 + 0.55 * oneMinusNdv);
    col += sunlitTone * diff + specTone * spec;

    // Subtle CAD micro-panel grazing sheen on spacecraft hulls
    if (uSurfaceKind == 1 || uSurfaceKind == 7) {
      float rimGate = 0.28 + 0.72 * (0.25 + 0.75 * diff);
      col += uRimColor * (fresnel * uRimIntensity * rimGate * 0.58);
    } else {
      col += uRimColor * (fresnel * uRimIntensity * 0.36);
    }

    // Incandescent AVCOAT aft heat shield thermal glow during hypersonic reentry
    if (uSurfaceKind == 7 && uReentryHeat > 0.01) {
      float aftMask = 1.0 - smoothstep(-1.18, -0.35, vLocalPos.z);
      float stagMask = 1.0 - smoothstep(-1.45, -0.95, vLocalPos.z);
      vec3 glowCol = mix(
        vec3(0.45, 0.11, 0.03),
        vec3(0.95, 0.48, 0.14),
        clamp(uReentryHeat * (0.55 + 0.45 * stagMask), 0.0, 1.0)
      );
      col += glowCol * (aftMask * uReentryHeat * 0.62);
    }
  } else if (uSurfaceKind == 2) {
    // LUNAR_TERRAIN: Apollo 11 grazing sun (13.8 deg E) relief + heightfield crater shadows + infinite-res contours
    vec3 enuPos = vLocalPos + uTerrainOrigin;
    float craterShadow = 1.0;
    if (uRayTracedShadows > 0.5 && uCraterCount > 0 && dot(enuPos.xy, enuPos.xy) < 12250000.0) {
      float baseH = evalCraterHeight(enuPos.xy);
      vec2 sunXY = L.xy;
      float sunZ = max(L.z, 0.05);
      for (int s = 1; s <= 8; s++) {
        float fs = float(s) / 8.0;
        float stepDist = 4.0 + 150.0 * (fs * fs);
        vec2 sampleXY = enuPos.xy + sunXY * stepDist;
        float rayH = baseH + sunZ * stepDist;
        float surfH = evalCraterHeight(sampleXY);
        float occ = surfH - rayH;
        if (occ > 0.0) {
          float penumbra = clamp(1.0 - occ / (0.045 * stepDist + 0.85), 0.08, 1.0);
          craterShadow = min(craterShadow, penumbra);
        }
      }
    }

    float relief = smoothstep(0.0, 0.58, ndl) * sunVis * craterShadow;
    col += vec3(0.044, 0.072, 0.118) * relief;

    // Subtle technical blueprint cross-hatch modulation strictly in sunlit midtones
    float hA = step(0.87, fract((gl_FragCoord.x + gl_FragCoord.y) * 0.125));
    float hB = step(0.87, fract((gl_FragCoord.x - gl_FragCoord.y) * 0.125));
    float midMask = smoothstep(0.05, 0.24, relief) * (1.0 - smoothstep(0.52, 0.90, relief));
    col += vec3(0.016, 0.030, 0.052) * (hA + hB * 0.45) * midMask;

    // Infinite-resolution fwidth()-antialiased elevation iso-contours (5 m minor / 25 m major)
    if (uProceduralSurfaceFx > 0.5) {
      float elevRel = enuPos.z + dot(enuPos.xy, enuPos.xy) / 3474800.0;
      float minorCoord = elevRel * 0.2;
      float minorFw = max(fwidth(minorCoord), 1e-4);
      float minorDist = abs(fract(minorCoord + 0.5) - 0.5) / minorFw;
      float minorLine =
        (1.0 - smoothstep(0.45, 1.35, minorDist)) * (1.0 - smoothstep(0.18, 0.65, minorFw));

      float majorCoord = elevRel * 0.04;
      float majorFw = max(fwidth(majorCoord), 1e-4);
      float majorDist = abs(fract(majorCoord + 0.5) - 0.5) / majorFw;
      float majorLine =
        (1.0 - smoothstep(0.55, 1.55, majorDist)) * (1.0 - smoothstep(0.22, 0.72, majorFw));

      float distFade = 1.0 - smoothstep(4500.0, 28000.0, vLen);
      float contourLit = 0.26 + 0.74 * relief;
      col += vec3(0.055, 0.145, 0.245) * (minorLine * 0.52 * distFade * contourLit);
      col += vec3(0.105, 0.265, 0.425) * (majorLine * 0.85 * distFade * contourLit);
    }

    // Soft grazing horizon rim
    float rimPow = oneMinusNdv * oneMinusNdv;
    col += uRimColor * ((rimPow * rimPow) * uRimIntensity * (0.22 + 0.78 * sunVis * craterShadow) * 0.42);
  } else if (uSurfaceKind == 3) {
    // EARTH_GLOBE: deep-ocean navy day side, twilight terminator band, azure Fresnel limb
    float dayMask = smoothstep(-0.10, 0.18, ndl);
    float termX = (ndl + 0.02) / 0.095;
    float termBand = exp(-(termX * termX));
    float oceanSpec = pow(ndh, 42.0) * smoothstep(0.0, 0.12, ndl);

    col += vec3(0.030, 0.088, 0.175) * (0.24 + 0.76 * max(ndl, 0.0)) * dayMask;
    col += vec3(0.11, 0.22, 0.36) * oceanSpec;
    col += vec3(0.14, 0.068, 0.038) * termBand * (0.35 + 0.65 * fresnel);
    col += uRimColor * (pow(oneMinusNdv, 2.75) * uRimIntensity * (0.14 + 0.86 * dayMask) * 0.72);
  } else if (uSurfaceKind == 4) {
    // MOON_GLOBE: cool lunar regolith slate, soft Earthshine night fill, silver limb
    float dayMask = smoothstep(-0.04, 0.09, ndl);
    float lunarDiff = pow(max(ndl, 0.0), 0.78) * dayMask;
    col += vec3(0.068, 0.085, 0.114) * lunarDiff;
    // Subtle cool-blue Earthshine fill on lunar night side
    col += vec3(0.012, 0.024, 0.046) * (1.0 - dayMask) * (0.35 + 0.65 * fresnel);
    col += uRimColor * (pow(oneMinusNdv, 3.4) * uRimIntensity * (0.16 + 0.84 * dayMask) * 0.56);
  } else if (uSurfaceKind == 5) {
    // OCEAN: deep Pacific midnight blue + dawn sun glint + animated procedural swells & splashdown ripples
    float diff = max(ndl, 0.0) * sunVis;
    float glint = pow(ndh, 48.0) * smoothstep(0.0, 0.12, ndl) * sunVis;
    col += vec3(0.020, 0.058, 0.112) * (0.32 + 0.68 * diff);
    col += vec3(0.16, 0.26, 0.34) * glint;

    if (uProceduralSurfaceFx > 0.5) {
      vec2 pOcean = vLocalPos.xy + uTerrainOrigin.xy;
      float oceanFade = 1.0 - smoothstep(2500.0, 18000.0, vLen);
      if (oceanFade > 0.005) {
        float w1 = sin(dot(pOcean, vec2(0.095, 0.042)) - uTimeSec * 1.45);
        float w2 = sin(dot(pOcean, vec2(-0.055, 0.115)) - uTimeSec * 1.12);
        float waveH = 0.58 * w1 + 0.42 * w2;
        float waveFw = max(fwidth(waveH), 1e-4);
        float crestLine =
          (1.0 - smoothstep(0.45, 1.45, abs(waveH - 0.62) / waveFw)) *
          (1.0 - smoothstep(0.15, 0.58, waveFw));
        float troughLine =
          (1.0 - smoothstep(0.45, 1.45, abs(waveH + 0.15) / waveFw)) *
          (1.0 - smoothstep(0.15, 0.58, waveFw));
        col += vec3(0.055, 0.21, 0.35) * (troughLine * 0.42 * oceanFade);
        col += vec3(0.14, 0.42, 0.58) * (crestLine * 0.72 * oceanFade);

        if (uSplashdownCenter.z > 0.01) {
          float rSplash = length(pOcean - uSplashdownCenter.xy);
          float ringFade = exp(-rSplash * 0.022) * smoothstep(0.5, 2.2, rSplash);
          float phase = rSplash * 0.34 - uTimeSec * 2.2;
          float pFw = max(fwidth(phase), 1e-4);
          float ringLine =
            (1.0 - smoothstep(0.45, 1.45, abs(fract(phase + 0.5) - 0.5) / pFw)) *
            (1.0 - smoothstep(0.18, 0.62, pFw));
          col += vec3(0.24, 0.74, 0.90) * (ringLine * ringFade * clamp(uSplashdownCenter.z, 0.0, 1.0) * 0.95);
        }
      }
    }

    col += uRimColor * (pow(oneMinusNdv, 3.8) * uRimIntensity * 0.45);
  }

  // Dynamic plume / reentry plasma local point-light spill on nearby hulls, pad & terrain
  if (
    uDynamicLighting > 0.5 &&
    uPlumeLightIntensity > 0.001 &&
    uSurfaceKind != 3 &&
    uSurfaceKind != 4
  ) {
    vec3 toLight = uPlumeLightPos - vWorldPos;
    float dist = length(toLight);
    vec3 Lp = dist > 1e-4 ? (toLight / dist) : vec3(0.0, 0.0, -1.0);
    float rNorm = dist / max(uPlumeLightRadius, 1.0);
    float atten = 1.0 / (1.0 + 1.8 * rNorm * rNorm);
    float fade = clamp(1.0 - rNorm * 0.22, 0.0, 1.0);
    float ndlp = dot(N, Lp);
    float wrapDiff = clamp((ndlp + 0.35) / 1.35, 0.0, 1.0);
    vec3 hpSum = Lp + V;
    float hpLen = length(hpSum);
    float ndhp = (ndlp > 0.0 && hpLen > 1e-5) ? clamp(dot(N, hpSum / hpLen), 0.0, 1.0) : 0.0;
    float pSpec = pow(ndhp, 18.0);
    col += uPlumeLightColor * (uPlumeLightIntensity * atten * fade * (wrapDiff * 0.40 + pSpec * 0.22));
  }

  fragColor = vec4(clamp(col, 0.0, 1.0), uColor.a);
}
`;

export const SILHOUETTE_VS = `#version 300 es
precision highp float;

// Per-vertex quad attributes: u in {0, 1} along edge, v in {-1, +1} across width
layout(location = 0) in vec2 aQuadPos;

// Per-instance packed silhouette-candidate edge attributes (divisor = 1, stride 48 bytes)
layout(location = 1) in vec3 aP0;
layout(location = 2) in vec3 aP1;
layout(location = 3) in vec3 aNormalA;
layout(location = 4) in vec3 aNormalB;

uniform mat4 uModelViewProj;
uniform mat4 uModelMat;
uniform vec2 uResolution;
uniform float uDpr;
uniform float uWidthPx;
uniform float uDistanceTaper;

out vec2 vLocalPos;
out float vSegLen;
out float vSdfRadius;
out float vCoverageScale;

void main() {
  // View-dependent silhouette test in camera-relative world space (camera eye at origin)
  vec3 midLocal = 0.5 * (aP0 + aP1);
  vec3 midWorld = (uModelMat * vec4(midLocal, 1.0)).xyz;
  float vLen = length(midWorld);
  vec3 V = vLen > 1e-5 ? (-midWorld / vLen) : vec3(0.0, 0.0, 1.0);

  mat3 m3 = mat3(uModelMat);
  float maxCol = max(max(length(m3[0]), length(m3[1])), max(length(m3[2]), 1e-8));
  mat3 sm3 = m3 / maxCol;
  mat3 adj = mat3(
    cross(sm3[1], sm3[2]),
    cross(sm3[2], sm3[0]),
    cross(sm3[0], sm3[1])
  );
  vec3 nA = adj * aNormalA;
  vec3 nB = adj * aNormalB;
  float lenA = length(nA);
  float lenB = length(nB);
  if (lenA <= 1e-6 || lenB <= 1e-6) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    return;
  }
  nA /= lenA;
  nB /= lenB;

  float dA = dot(nA, V);
  float dB = dot(nB, V);
  // Cull interior edges where both adjacent triangles face the same side of the camera
  if (dA * dB > 0.0 || (abs(dA) + abs(dB)) < 1e-5) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    return;
  }

  vec4 c0 = uModelViewProj * vec4(aP0, 1.0);
  vec4 c1 = uModelViewProj * vec4(aP1, 1.0);

  // Exact clip-space near-plane clipping
  float z0 = c0.z + c0.w;
  float z1 = c1.z + c1.w;
  if (z0 < 0.0 && z1 < 0.0) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    return;
  }
  if (z0 < 0.0) {
    float t = z0 / (z0 - z1);
    c0 = mix(c0, c1, t);
  } else if (z1 < 0.0) {
    float t = z1 / (z1 - z0);
    c1 = mix(c1, c0, t);
  }

  float w0 = max(c0.w, 1e-5);
  float w1 = max(c1.w, 1e-5);
  vec3 ndc0 = c0.xyz / w0;
  vec3 ndc1 = c1.xyz / w1;

  vec2 s0 = (ndc0.xy * 0.5 + 0.5) * uResolution;
  vec2 s1 = (ndc1.xy * 0.5 + 0.5) * uResolution;

  vec2 delta = s1 - s0;
  float segLen = length(delta);
  vec2 dir = segLen > 1e-4 ? (delta / segLen) : vec2(1.0, 0.0);
  vec2 perp = vec2(-dir.y, dir.x);

  float midW = 0.5 * (w0 + w1);
  float distTaper = clamp(1.0 / (1.0 + midW * uDistanceTaper), 0.65, 1.0);
  float halfWidth = 0.5 * uWidthPx * uDpr * distTaper;

  float coverageScale = clamp(halfWidth / 0.55, 0.18, 1.0);
  float sdfRadius = max(halfWidth, 0.55);
  float pad = sdfRadius + 1.25;

  float alongPx = mix(-pad, segLen + pad, aQuadPos.x);
  float acrossPx = aQuadPos.y * pad;
  vec2 screenPos = s0 + dir * alongPx + perp * acrossPx;

  float tScreen = segLen > 1e-4 ? clamp(alongPx / segLen, 0.0, 1.0) : 0.5;
  float ndcZ = mix(ndc0.z, ndc1.z, tScreen);
  float tieBreaker = 2.0e-5 * max(1.0 - ndcZ, 1e-6);
  ndcZ = clamp(ndcZ - tieBreaker, -1.0, 1.0);

  vec2 outNdc = (screenPos / uResolution) * 2.0 - 1.0;
  gl_Position = vec4(outNdc, ndcZ, 1.0);

  vLocalPos = vec2(alongPx, acrossPx);
  vSegLen = segLen;
  vSdfRadius = sdfRadius;
  vCoverageScale = coverageScale;
}
`;

export const SILHOUETTE_FS = `#version 300 es
precision highp float;

in vec2 vLocalPos;
in float vSegLen;
in float vSdfRadius;
in float vCoverageScale;

uniform vec4 uColor;

out vec4 fragColor;

void main() {
  float clampedX = clamp(vLocalPos.x, 0.0, vSegLen);
  float distPx = length(vLocalPos - vec2(clampedX, 0.0));
  float aaEdge = 0.72;
  float sdfAlpha = 1.0 - smoothstep(vSdfRadius - aaEdge, vSdfRadius + aaEdge, distPx);

  if (sdfAlpha <= 0.002) {
    discard;
  }

  float alpha = uColor.a * sdfAlpha * vCoverageScale;
  fragColor = vec4(uColor.rgb, alpha);
}
`;

export const LINE_VS = `#version 300 es
precision highp float;

// Per-vertex quad attributes: u in {0, 1} along segment, v in {-1, +1} across width
layout(location = 0) in vec2 aQuadPos;

// Per-instance packed segment attributes (divisor = 1)
layout(location = 1) in vec3 aP0;
layout(location = 2) in vec3 aP1;
layout(location = 3) in vec4 aColor;
layout(location = 4) in float aWidthPx;
layout(location = 5) in float aGlowWeight;

uniform mat4 uModelViewProj;
uniform vec2 uResolution;
uniform float uDpr;
uniform float uWidthScale;
uniform float uDistanceTaper;
uniform float uBloomOnly;

out vec2 vLocalPos;
out float vSegLen;
out float vSdfRadius;
out float vCoverageScale;
out vec4 vColor;
out float vGlowWeight;

void main() {
  // Fast vertex-stage cull of non-emissive segments during bloom extraction
  if (uBloomOnly > 0.5 && aGlowWeight <= 0.01) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    return;
  }

  vec4 c0 = uModelViewProj * vec4(aP0, 1.0);
  vec4 c1 = uModelViewProj * vec4(aP1, 1.0);

  // Exact clip-space near-plane clipping (z + w >= 0 in WebGL2 NDC [-1, 1])
  float d0 = c0.z + c0.w;
  float d1 = c1.z + c1.w;
  if (d0 < 0.0 && d1 < 0.0) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    return;
  }
  if (d0 < 0.0) {
    float t = d0 / (d0 - d1);
    c0 = mix(c0, c1, t);
  } else if (d1 < 0.0) {
    float t = d1 / (d1 - d0);
    c1 = mix(c1, c0, t);
  }

  // Guard against degenerate near-zero w
  float w0 = max(c0.w, 1e-5);
  float w1 = max(c1.w, 1e-5);
  vec3 ndc0 = c0.xyz / w0;
  vec3 ndc1 = c1.xyz / w1;

  vec2 s0 = (ndc0.xy * 0.5 + 0.5) * uResolution;
  vec2 s1 = (ndc1.xy * 0.5 + 0.5) * uResolution;

  vec2 delta = s1 - s0;
  float segLen = length(delta);
  vec2 dir = segLen > 1e-4 ? (delta / segLen) : vec2(1.0, 0.0);
  vec2 perp = vec2(-dir.y, dir.x);

  // Subtle distance-based weight taper so distant geometry stays crisp and uncluttered
  float midW = 0.5 * (w0 + w1);
  float distTaper = clamp(1.0 / (1.0 + midW * uDistanceTaper), 0.62, 1.0);
  float bloomBoost = uBloomOnly > 0.5 ? 1.45 : 1.0;
  float halfWidth = 0.5 * aWidthPx * uDpr * uWidthScale * distTaper * bloomBoost;

  // Sub-pixel hairline compensation: attenuate alpha instead of aliasing
  float coverageScale = clamp(halfWidth / 0.55, 0.16, 1.0);
  float sdfRadius = max(halfWidth, 0.55);
  float aaPad = 1.25;
  float pad = sdfRadius + aaPad;

  float alongPx = mix(-pad, segLen + pad, aQuadPos.x);
  float acrossPx = aQuadPos.y * pad;
  vec2 screenPos = s0 + dir * alongPx + perp * acrossPx;

  // Screen-space linear NDC depth matches projective depth exactly.
  // Rely on Pass 1 polygonOffset + geometric insets (only a tiny depth-scaled tie-breaker
  // that shrinks toward 0 at far distances so distant occluded lines never bleed through).
  float tScreen = segLen > 1e-4 ? clamp(alongPx / segLen, 0.0, 1.0) : 0.5;
  float ndcZ = mix(ndc0.z, ndc1.z, tScreen);
  float tieBreaker = 1e-6 * max(1.0 - ndcZ, 1e-6);
  ndcZ = clamp(ndcZ - tieBreaker, -1.0, 1.0);

  vec2 outNdc = (screenPos / uResolution) * 2.0 - 1.0;
  gl_Position = vec4(outNdc, ndcZ, 1.0);

  vLocalPos = vec2(alongPx, acrossPx);
  vSegLen = segLen;
  vSdfRadius = sdfRadius;
  vCoverageScale = coverageScale;
  vColor = aColor;
  vGlowWeight = aGlowWeight;
}
`;

export const LINE_FS = `#version 300 es
precision highp float;

in vec2 vLocalPos;
in float vSegLen;
in float vSdfRadius;
in float vCoverageScale;
in vec4 vColor;
in float vGlowWeight;

uniform float uAlphaScale;
uniform vec3 uColorOverride;
uniform float uColorOverrideMix;
uniform float uBloomOnly;

out vec4 fragColor;

void main() {
  // Analytical capsule (rounded-cap line segment) Signed Distance Function
  float clampedX = clamp(vLocalPos.x, 0.0, vSegLen);
  float distPx = length(vLocalPos - vec2(clampedX, 0.0));
  float aaEdge = 0.72;
  float sdfAlpha = 1.0 - smoothstep(vSdfRadius - aaEdge, vSdfRadius + aaEdge, distPx);

  if (sdfAlpha <= 0.002) {
    discard;
  }

  vec3 baseRgb = mix(vColor.rgb, uColorOverride, uColorOverrideMix);
  float alpha = vColor.a * sdfAlpha * vCoverageScale * uAlphaScale;

  if (uBloomOnly > 0.5) {
    // Emissive bloom extraction weighted by glowWeight
    float energy = vGlowWeight * alpha;
    fragColor = vec4(baseRgb * energy * 1.35, 1.0);
    return;
  }

  fragColor = vec4(baseRgb, alpha);
}
`;

export const STAR_VS = `#version 300 es
precision highp float;

layout(location = 0) in vec3 aDir;
layout(location = 1) in vec3 aColor;
layout(location = 2) in float aSizePx;

uniform mat4 uRotViewProj;
uniform float uDpr;

out vec3 vColor;

void main() {
  vec4 clip = uRotViewProj * vec4(aDir, 1.0);
  if (clip.w <= 1e-4) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    gl_PointSize = 0.0;
    vColor = vec3(0.0);
    return;
  }
  // Drawn as deep-space backdrop before Pass 1 with DEPTH_TEST disabled,
  // so opaque Pass 1 terrain & LM occluders mask stars cleanly at all distances.
  gl_Position = vec4(clip.xy, 0.0, clip.w);
  gl_PointSize = clamp(aSizePx * uDpr, 1.0, 5.5);
  vColor = aColor;
}
`;

export const STAR_FS = `#version 300 es
precision highp float;

in vec3 vColor;
out vec4 fragColor;

void main() {
  vec2 d = gl_PointCoord * 2.0 - 1.0;
  float r = length(d);
  if (r > 1.0) {
    discard;
  }
  // Crisp sub-pixel luminous pinpoint core with soft halo
  float core = 1.0 - smoothstep(0.0, 0.95, r);
  float intensity = pow(core, 1.65);
  fragColor = vec4(vColor * intensity, intensity);
}
`;

export const FULLSCREEN_QUAD_VS = `#version 300 es
precision highp float;

out vec2 vUv;

void main() {
  // Fullscreen triangle from gl_VertexID (0, 1, 2)
  float x = float((gl_VertexID & 1) << 2) - 1.0;
  float y = float((gl_VertexID & 2) << 1) - 1.0;
  vUv = vec2(x, y) * 0.5 + 0.5;
  gl_Position = vec4(x, y, 0.0, 1.0);
}
`;

export const BLOOM_BLUR_FS = `#version 300 es
precision highp float;

in vec2 vUv;

uniform sampler2D uTexture;
uniform vec2 uTexelStep;

out vec4 fragColor;

void main() {
  // Separable 9-tap Gaussian kernel (sigma ~ 2.4)
  vec3 sum = texture(uTexture, vUv).rgb * 0.227027;
  sum += texture(uTexture, vUv + uTexelStep * 1.0).rgb * 0.1945946;
  sum += texture(uTexture, vUv - uTexelStep * 1.0).rgb * 0.1945946;
  sum += texture(uTexture, vUv + uTexelStep * 2.0).rgb * 0.1216216;
  sum += texture(uTexture, vUv - uTexelStep * 2.0).rgb * 0.1216216;
  sum += texture(uTexture, vUv + uTexelStep * 3.0).rgb * 0.054054;
  sum += texture(uTexture, vUv - uTexelStep * 3.0).rgb * 0.054054;
  sum += texture(uTexture, vUv + uTexelStep * 4.0).rgb * 0.016216;
  sum += texture(uTexture, vUv - uTexelStep * 4.0).rgb * 0.016216;
  fragColor = vec4(sum, 1.0);
}
`;

export const BLOOM_COMPOSITE_FS = `#version 300 es
precision highp float;

in vec2 vUv;

uniform sampler2D uBloomTex;
uniform float uIntensity;

out vec4 fragColor;

void main() {
  vec3 hdr = texture(uBloomTex, vUv).rgb * uIntensity;
  // Soft HDR knee so hot DPS plumes stay luminous without flat clipping
  vec3 mapped = hdr / (vec3(1.0) + hdr * 0.38);
  fragColor = vec4(mapped, 1.0);
}
`;

export const KAWASE_DOWN_FS = `#version 300 es
precision highp float;

in vec2 vUv;

uniform sampler2D uTexture;
uniform vec2 uHalfPixel;
uniform float uOffset;

out vec4 fragColor;

vec3 safeTap(vec3 raw) {
  bvec3 bad = bvec3(
    isnan(raw.r) || isinf(raw.r),
    isnan(raw.g) || isinf(raw.g),
    isnan(raw.b) || isinf(raw.b)
  );
  vec3 c = vec3(bad.x ? 0.0 : raw.r, bad.y ? 0.0 : raw.g, bad.z ? 0.0 : raw.b);
  return clamp(c, vec3(0.0), vec3(64.0));
}

void main() {
  // 5-tap Dual-Kawase downsample (center * 4 + 4 diagonal half-texel taps) / 8
  vec2 d = uHalfPixel * uOffset;
  vec3 c = safeTap(texture(uTexture, vUv).rgb) * 4.0;
  c += safeTap(texture(uTexture, vUv - d).rgb);
  c += safeTap(texture(uTexture, vUv + d).rgb);
  c += safeTap(texture(uTexture, vUv + vec2(d.x, -d.y)).rgb);
  c += safeTap(texture(uTexture, vUv - vec2(d.x, -d.y)).rgb);
  fragColor = vec4(clamp(c * 0.125, vec3(0.0), vec3(64.0)), 1.0);
}
`;

export const KAWASE_UP_FS = `#version 300 es
precision highp float;

in vec2 vUv;

uniform sampler2D uTexture;
uniform vec2 uHalfPixel;
uniform float uOffset;
uniform float uWeight;

out vec4 fragColor;

vec3 safeTap(vec3 raw) {
  bvec3 bad = bvec3(
    isnan(raw.r) || isinf(raw.r),
    isnan(raw.g) || isinf(raw.g),
    isnan(raw.b) || isinf(raw.b)
  );
  vec3 c = vec3(bad.x ? 0.0 : raw.r, bad.y ? 0.0 : raw.g, bad.z ? 0.0 : raw.b);
  return clamp(c, vec3(0.0), vec3(64.0));
}

void main() {
  // 8-tap Dual-Kawase upsample (4 cardinal * 1 + 4 diagonal * 2) / 12
  vec2 hp = uHalfPixel * uOffset;
  vec3 sum = vec3(0.0);
  sum += safeTap(texture(uTexture, vUv + vec2(-hp.x * 2.0, 0.0)).rgb);
  sum += safeTap(texture(uTexture, vUv + vec2(hp.x * 2.0, 0.0)).rgb);
  sum += safeTap(texture(uTexture, vUv + vec2(0.0, hp.y * 2.0)).rgb);
  sum += safeTap(texture(uTexture, vUv + vec2(0.0, -hp.y * 2.0)).rgb);
  sum += safeTap(texture(uTexture, vUv + vec2(-hp.x, hp.y)).rgb) * 2.0;
  sum += safeTap(texture(uTexture, vUv + vec2(hp.x, hp.y)).rgb) * 2.0;
  sum += safeTap(texture(uTexture, vUv + vec2(hp.x, -hp.y)).rgb) * 2.0;
  sum += safeTap(texture(uTexture, vUv + vec2(-hp.x, -hp.y)).rgb) * 2.0;
  vec3 res = (sum / 12.0) * max(uWeight, 0.0);
  fragColor = vec4(clamp(res, vec3(0.0), vec3(64.0)), 1.0);
}
`;

export const ANAMORPHIC_STREAK_FS = `#version 300 es
precision highp float;

in vec2 vUv;

uniform sampler2D uTexture;
uniform vec2 uTexelStep;

out vec4 fragColor;

vec3 extractAnamorphicCore(vec3 raw) {
  bvec3 bad = bvec3(
    isnan(raw.r) || isinf(raw.r),
    isnan(raw.g) || isinf(raw.g),
    isnan(raw.b) || isinf(raw.b)
  );
  vec3 c = clamp(
    vec3(bad.x ? 0.0 : raw.r, bad.y ? 0.0 : raw.g, bad.z ? 0.0 : raw.b),
    vec3(0.0),
    vec3(64.0)
  );
  float lum = dot(c, vec3(0.2126, 0.7152, 0.0722));
  float excess = max(lum - 0.55, 0.0);
  float scale = excess / (max(lum, 1e-4) * (1.0 + excess * 0.45));
  return c * scale;
}

void main() {
  // 9-tap wide horizontal Gaussian-like streak filter gated strictly to intense HDR cores
  vec3 sum = extractAnamorphicCore(texture(uTexture, vUv).rgb) * 0.22;
  sum += extractAnamorphicCore(texture(uTexture, vUv + uTexelStep * 1.2).rgb) * 0.165;
  sum += extractAnamorphicCore(texture(uTexture, vUv - uTexelStep * 1.2).rgb) * 0.165;
  sum += extractAnamorphicCore(texture(uTexture, vUv + uTexelStep * 2.6).rgb) * 0.115;
  sum += extractAnamorphicCore(texture(uTexture, vUv - uTexelStep * 2.6).rgb) * 0.115;
  sum += extractAnamorphicCore(texture(uTexture, vUv + uTexelStep * 4.2).rgb) * 0.07;
  sum += extractAnamorphicCore(texture(uTexture, vUv - uTexelStep * 4.2).rgb) * 0.07;
  sum += extractAnamorphicCore(texture(uTexture, vUv + uTexelStep * 6.0).rgb) * 0.04;
  sum += extractAnamorphicCore(texture(uTexture, vUv - uTexelStep * 6.0).rgb) * 0.04;
  fragColor = vec4(clamp(sum, vec3(0.0), vec3(64.0)), 1.0);
}
`;

export const HDR_FILMIC_COMPOSITE_FS = `#version 300 es
precision highp float;

in vec2 vUv;

uniform sampler2D uSceneTex;
uniform sampler2D uBloomTex;
uniform sampler2D uAnamorphicTex;
uniform float uBloomEnabled;
uniform float uBloomIntensity;
uniform float uAnamorphicIntensity;
uniform float uAerialHaze;
uniform vec3 uAerialColor;

out vec4 fragColor;

vec3 sanitizeHdr(vec3 raw) {
  bvec3 bad = bvec3(
    isnan(raw.r) || isinf(raw.r),
    isnan(raw.g) || isinf(raw.g),
    isnan(raw.b) || isinf(raw.b)
  );
  vec3 c = vec3(bad.x ? 0.0 : raw.r, bad.y ? 0.0 : raw.g, bad.z ? 0.0 : raw.b);
  return clamp(c, vec3(0.0), vec3(64.0));
}

// AgX-inspired C1-continuous filmic tone mapping:
//   - Preserves exact #05070b void black (zero black lift) and crisp Chimera midtones
//   - Smoothly rolls intense >1.0 HDR plumes & plasma cores toward luminous white-gold
vec3 agxFilmicToneMap(vec3 x) {
  vec3 c = max(x, vec3(0.0));
  float peak = max(c.r, max(c.g, c.b));
  if (peak <= 1e-5) {
    return vec3(0.0);
  }

  float hdrExcess = max(peak - 0.85, 0.0);
  float insetMix = clamp(hdrExcess / (hdrExcess + 1.35), 0.0, 0.72);
  const mat3 AGX_INSET = mat3(
    0.84247906, 0.04232824, 0.04237565,
    0.07843360, 0.87846864, 0.07843360,
    0.07922375, 0.07916613, 0.87914297
  );
  vec3 insetCol = AGX_INSET * c;
  float lum = dot(insetCol, vec3(0.2126, 0.7152, 0.0722));
  vec3 incandCore = vec3(lum * 1.03, lum * 0.99, lum * 0.91);
  float coreExcess = max(peak - 1.6, 0.0);
  float coreMix = clamp(coreExcess / (coreExcess + 3.2), 0.0, 0.52);
  vec3 work = mix(c, mix(insetCol, incandCore, coreMix), insetMix);

  // C1 identity below knee (0.82) + smooth asymptotic rational shoulder above knee
  const float KNEE = 0.82;
  const float SPAN = 1.0 - KNEE;
  vec3 over = max(work - vec3(KNEE), vec3(0.0));
  vec3 compressed = vec3(KNEE) + (over * SPAN) / (over + vec3(SPAN));
  vec3 mapped = mix(work, compressed, step(vec3(KNEE), work));

  return clamp(mapped, vec3(0.0), vec3(1.0));
}

void main() {
  vec3 hdr = sanitizeHdr(texture(uSceneTex, vUv).rgb);

  if (uBloomEnabled > 0.5) {
    vec3 bloom = sanitizeHdr(texture(uBloomTex, vUv).rgb);
    hdr += bloom * max(uBloomIntensity, 0.0);

    if (uAnamorphicIntensity > 0.001) {
      vec3 streak = sanitizeHdr(texture(uAnamorphicTex, vUv).rgb);
      vec3 tintedStreak = mix(streak, streak * vec3(1.04, 0.96, 1.02), 0.35);
      hdr += tintedStreak * (clamp(uAnamorphicIntensity, 0.0, 1.0) * 0.28);
    }
  }

  // Subtle low-altitude Earth atmospheric aerial perspective wash (zero in vacuum)
  if (uAerialHaze > 0.001) {
    float horizonGrad = 1.0 - smoothstep(0.0, 0.58, vUv.y);
    float horizonCurve = horizonGrad * horizonGrad;
    vec2 edgeOffset = vUv - vec2(0.5, 0.35);
    float radialSoft = smoothstep(0.35, 0.95, length(edgeOffset));
    float hazeMask = (horizonCurve * 0.82 + radialSoft * 0.18 * horizonGrad) * clamp(uAerialHaze, 0.0, 1.0);
    hdr += max(uAerialColor, vec3(0.0)) * (hazeMask * 0.22);
  }

  vec3 ldr = agxFilmicToneMap(hdr);
  fragColor = vec4(ldr, 1.0);
}
`;
