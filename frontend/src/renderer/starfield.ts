/**
 * Deterministic procedural inertial celestial starfield on the unit sky sphere.
 * Pure TypeScript (zero WebGL / DOM dependencies).
 *
 * Each star packs 7 float32 values:
 *   [0..2] unit direction vector `(x, y, z)` on celestial sphere
 *   [3..5] subtle spectral tint `(r, g, b)` (O/B blue-white, A/F alabaster, G/K warm pale gold)
 *   [6]    point size in CSS pixels (1.0 .. 2.8)
 */

export const STAR_STRIDE_FLOATS = 7;
export const STAR_STRIDE_BYTES = STAR_STRIDE_FLOATS * 4;

/** Deterministic xorshift32 PRNG for reproducible Apollo 11 sky backdrop. */
function makeRng(seed: number): () => number {
  let state = seed >>> 0;
  return () => {
    state ^= state << 13;
    state ^= state >>> 17;
    state ^= state << 5;
    return (state >>> 0) / 0x1_0000_0000;
  };
}

/** Generate `starCount` uniformly distributed celestial stars on the unit sphere. */
export function generateStarfieldData(starCount = 1400, seed = 0x19690720): Float32Array {
  const rand = makeRng(seed);
  const data = new Float32Array(starCount * STAR_STRIDE_FLOATS);

  for (let i = 0; i < starCount; i++) {
    // Uniform spherical distribution
    const u = rand() * 2 - 1;
    const phi = rand() * Math.PI * 2;
    const r = Math.sqrt(Math.max(0, 1 - u * u));
    const x = r * Math.cos(phi);
    const y = r * Math.sin(phi);
    const z = u;

    // Power-law visual magnitude distribution (mostly crisp faint stars, few bright nav stars)
    const magRoll = rand();
    const brightness = 0.25 + 0.75 * Math.pow(magRoll, 2.4);
    const sizePx = 1.05 + 1.85 * Math.pow(magRoll, 3.2);

    // Subtle realistic stellar spectral tint
    const spec = rand();
    let cr = 0.86;
    let cg = 0.92;
    let cb = 1.0;
    if (spec < 0.22) {
      // Blue-white B/A star
      cr = 0.76;
      cg = 0.88;
      cb = 1.0;
    } else if (spec > 0.82) {
      // Pale warm G/K star
      cr = 1.0;
      cg = 0.93;
      cb = 0.8;
    }

    const o = i * STAR_STRIDE_FLOATS;
    data[o] = x;
    data[o + 1] = y;
    data[o + 2] = z;
    data[o + 3] = cr * brightness;
    data[o + 4] = cg * brightness;
    data[o + 5] = cb * brightness;
    data[o + 6] = sizePx;
  }

  return data;
}
