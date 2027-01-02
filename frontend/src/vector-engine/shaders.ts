/**
 * Core GLSL ES 3.00 (WebGL2) shaders for the `perilune/vector` HD 2D/3D
 * vector engine:
 *   1. Instanced screen-space analytical capsule-SDF antialiased thick-line shader
 *      (`LINE_VS`, `LINE_FS`) with clip-space near-plane clipping, rounded caps,
 *      distance taper, color-override tinting, and emissive bloom extraction
 *   2. Per-vertex RGBA + bloom-extraction flat fill triangle shader
 *      (`FLAT_FILL_VS`, `FLAT_FILL_FS`) for 2D cells, harmonic fields, and fills
 *   3. Fullscreen triangle vertex shader (`FULLSCREEN_QUAD_VS`)
 *   4. Classic separable 9-tap Gaussian blur & additive bloom composite
 *      (`BLOOM_BLUR_FS`, `BLOOM_COMPOSITE_FS`)
 *   5. 4-level Dual-Kawase optical bloom pyramid (`KAWASE_DOWN_FS`, `KAWASE_UP_FS`),
 *      horizontal anamorphic optical streak (`ANAMORPHIC_STREAK_FS`), and
 *      configurable AgX-inspired filmic HDR composite (`HDR_FILMIC_COMPOSITE_FS`)
 */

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
  // Tiny depth-scaled tie-breaker shrinks toward 0 at far distances so occluded lines never bleed.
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

export const FLAT_FILL_VS = `#version 300 es
precision highp float;

layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec4 aColor;
layout(location = 2) in float aGlowWeight;

uniform mat4 uModelViewProj;

out vec4 vColor;
out float vGlowWeight;

void main() {
  vColor = aColor;
  vGlowWeight = aGlowWeight;
  gl_Position = uModelViewProj * vec4(aPosition, 1.0);
}
`;

export const FLAT_FILL_FS = `#version 300 es
precision highp float;

in vec4 vColor;
in float vGlowWeight;

uniform float uAlphaScale;
uniform float uBloomOnly;

out vec4 fragColor;

void main() {
  float alpha = vColor.a * uAlphaScale;
  if (alpha <= 0.002) {
    discard;
  }

  if (uBloomOnly > 0.5) {
    if (vGlowWeight <= 0.01) {
      discard;
    }
    float energy = vGlowWeight * alpha;
    fragColor = vec4(vColor.rgb * energy * 1.35, 1.0);
    return;
  }

  fragColor = vec4(vColor.rgb, alpha);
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
  // Soft HDR knee so emissive cores stay luminous without flat clipping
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
uniform float uAgxDesaturation;
uniform float uAgxShoulderKnee;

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
//   - Preserves exact void black (zero black lift) and crisp midtones
//   - Smoothly rolls intense >1.0 HDR peaks toward luminous white-gold
//   - Configurable desaturation (1.0 = classic 3D filmic, lower = vivid 2D hues)
//     and rational shoulder knee (default 0.82)
vec3 agxFilmicToneMap(vec3 x, float desat, float shoulderKnee) {
  vec3 c = max(x, vec3(0.0));
  float peak = max(c.r, max(c.g, c.b));
  if (peak <= 1e-5) {
    return vec3(0.0);
  }

  float hdrExcess = max(peak - 0.85, 0.0);
  float insetMix = clamp(hdrExcess / (hdrExcess + 1.35), 0.0, 0.72) * clamp(desat, 0.0, 1.0);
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

  // C1 identity below knee (default 0.82) + smooth asymptotic rational shoulder above knee
  float knee = clamp(shoulderKnee, 0.5, 0.99);
  float span = 1.0 - knee;
  vec3 over = max(work - vec3(knee), vec3(0.0));
  vec3 compressed = vec3(knee) + (over * span) / (over + vec3(span));
  vec3 mapped = mix(work, compressed, step(vec3(knee), work));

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

  // Subtle low-altitude atmospheric aerial perspective wash (zero when uAerialHaze == 0)
  if (uAerialHaze > 0.001) {
    float horizonGrad = 1.0 - smoothstep(0.0, 0.58, vUv.y);
    float horizonCurve = horizonGrad * horizonGrad;
    vec2 edgeOffset = vUv - vec2(0.5, 0.35);
    float radialSoft = smoothstep(0.35, 0.95, length(edgeOffset));
    float hazeMask = (horizonCurve * 0.82 + radialSoft * 0.18 * horizonGrad) * clamp(uAerialHaze, 0.0, 1.0);
    hdr += max(uAerialColor, vec3(0.0)) * (hazeMask * 0.22);
  }

  vec3 ldr = agxFilmicToneMap(hdr, uAgxDesaturation, uAgxShoulderKnee);
  fragColor = vec4(ldr, 1.0);
}
`;
