/**
 * GLSL ES 3.00 (WebGL2) shaders for the Perilune "Chimera" super-HD vector
 * wireframe renderer:
 *   1. Solid matte-void depth occluder pass (Pass 1)
 *   2. Instanced screen-space analytical capsule-SDF antialiased thick-line shader
 *      with clip-space near-plane clipping, rounded caps, distance taper, X-ray
 *      back-edge tint mode, and emissive bloom extraction mode (Pass 2, Pass 3, Bloom)
 *   3. Celestial starfield point-SDF shader
 *   4. Half-res separable 9-tap Gaussian blur & additive HDR bloom composite shaders
 */

export const OCCLUDER_VS = `#version 300 es
precision highp float;

layout(location = 0) in vec3 aPosition;

uniform mat4 uModelViewProj;

void main() {
  gl_Position = uModelViewProj * vec4(aPosition, 1.0);
}
`;

export const OCCLUDER_FS = `#version 300 es
precision highp float;

uniform vec4 uColor;
out vec4 fragColor;

void main() {
  fragColor = uColor;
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
