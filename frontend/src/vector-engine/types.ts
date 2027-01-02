/**
 * Core geometric & color primitive types for the `perilune/vector` HD 2D/3D
 * WebGL2 vector engine. Pure TypeScript with zero DOM, WebGL, or React dependencies.
 */

/** Immutable 2-vector in float64 precision. */
export type Vec2 = readonly [number, number];

/** Mutable 2-vector in float64 precision. */
export type Vec2Mut = [number, number];

/** Immutable 3-vector in float64 precision. */
export type Vec3 = readonly [number, number, number];

/** Mutable 3-vector in float64 precision. */
export type Vec3Mut = [number, number, number];

/** Immutable Hamilton quaternion `[w, x, y, z]`. */
export type Quat = readonly [number, number, number, number];

/** Normalized linear/sRGB 3-tuple `[r, g, b]` in `[0, 1]`. */
export type Rgb = readonly [number, number, number];

/** Normalized RGBA 4-tuple `[r, g, b, a]` in `[0, 1]`. */
export type Rgba = readonly [number, number, number, number];

/** 4x4 column-major matrix stored in a 16-element Float32Array for WebGL2. */
export type Mat4 = Float32Array;

/**
 * Parse a 3-digit or 6-digit hex color string (with or without leading `#`)
 * into a normalized `[r, g, b, alpha]` tuple.
 */
export function hexToRgba(hex: string, alpha = 1): Rgba {
  const raw = hex.startsWith("#") ? hex.slice(1) : hex;
  const clean =
    raw.length === 3
      ? `${raw[0] ?? "0"}${raw[0] ?? "0"}${raw[1] ?? "0"}${raw[1] ?? "0"}${raw[2] ?? "0"}${raw[2] ?? "0"}`
      : raw;
  const value = Number.parseInt(clean, 16);
  if (!Number.isFinite(value)) {
    return [0, 0, 0, alpha];
  }
  const r = ((value >> 16) & 0xff) / 255;
  const g = ((value >> 8) & 0xff) / 255;
  const b = (value & 0xff) / 255;
  return [r, g, b, alpha];
}

/** Return a copy of `color` with its alpha component replaced by `alpha`. */
export function withAlpha(color: Rgba, alpha: number): Rgba {
  return [color[0], color[1], color[2], alpha];
}
