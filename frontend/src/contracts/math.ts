/**
 * Core mathematical types and SI physical constants for Perilune.
 *
 * All simulation quantities use strict SI units:
 * - Length: meters (m)
 * - Mass: kilograms (kg)
 * - Time: seconds (s)
 * - Angle: radians (rad) unless explicitly suffixed `Deg`
 * - Force: Newtons (N)
 * - Torque: Newton-meters (N·m)
 */

/** Immutable 3-component Cartesian vector `[x, y, z]`. */
export type Vec3 = readonly [number, number, number];

/** Mutable 3-component Cartesian vector `[x, y, z]` for low-allocation math kernels. */
export type MutableVec3 = [number, number, number];

/**
 * Unit Hamilton quaternion `[w, x, y, z]` where `w` is the scalar component
 * and `(x, y, z)` is the imaginary vector component (`w^2 + x^2 + y^2 + z^2 = 1`).
 *
 * Convention in Perilune:
 * A vehicle attitude quaternion `q` rotates vectors from the right-handed LM Body frame
 * (`+X` Forward/Window, `+Y` Left/Port, `+Z` Up/DPS Thrust Axis; `X × Y = Z`) into the
 * right-handed Local Landing Site ENU frame (`+X` East, `+Y` North, `+Z` Up):
 *   `v_enu = q * [0, v_body] * conj(q)`
 */
export type Quat = readonly [number, number, number, number];

/** Mutable unit quaternion `[w, x, y, z]`. */
export type MutableQuat = [number, number, number, number];

/**
 * 3x3 matrix stored as a 9-element row-major tuple:
 * `[m00, m01, m02, m10, m11, m12, m20, m21, m22]`.
 */
export type Mat3 = readonly [
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
];

/** Lunar standard gravitational parameter GM (m^3 / s^2). */
export const MOON_MU = 4.902800066e12;

/** Mean lunar volumetric radius (m). */
export const MOON_RADIUS = 1_737_400;

/** Lunar zonal harmonic oblateness coefficient J2 (dimensionless). */
export const MOON_J2 = 2.0326e-4;

/** Lunar sidereal rotation rate omega (rad / s). */
export const MOON_OMEGA = 2.6616995e-6;

/** Standard Earth gravity g0 used for rocket specific impulse conversion (m / s^2). */
export const STANDARD_G0 = 9.80665;

/**
 * Block II AGC Memory Cycle Time (MCT) frequency (Hz).
 * Derived from the 2.048 MHz crystal oscillator divided by 2 -> 1.024 MHz clock,
 * with 12 clock pulses per Memory Cycle Time (~85,333.333 Hz).
 */
export const AGC_MCT_HZ = 1_024_000 / 12;

/** Duration of a single Block II AGC Memory Cycle Time (s, exactly 11.71875 us). */
export const AGC_MCT_SEC = 12 / 1_024_000;

/**
 * Velocity increment quantized by a single Block II LM PIPA
 * (Pulsed Integrating Pendulous Accelerometer) pulse (m / s, ~5.85 cm/s).
 */
export const AGC_PIPA_PULSE_MPS = 0.0585;

/** Apollo 11 Statio Tranquillitatis selenographic latitude (degrees North). */
export const TRANQUILITY_LAT_DEG = 0.67408;

/** Apollo 11 Statio Tranquillitatis selenographic longitude (degrees East). */
export const TRANQUILITY_LON_DEG = 23.47297;

/** Lunar north pole unit vector in the Tranquility Base ENU frame. */
export const MOON_POLE_UNIT_ENU: Vec3 = [
  0,
  Math.cos((TRANQUILITY_LAT_DEG * Math.PI) / 180),
  Math.sin((TRANQUILITY_LAT_DEG * Math.PI) / 180),
];

/** Lunar rotation vector in the Tranquility Base ENU frame (rad / s). */
export const MOON_OMEGA_VEC_ENU: Vec3 = [
  0,
  MOON_OMEGA * MOON_POLE_UNIT_ENU[1],
  MOON_OMEGA * MOON_POLE_UNIT_ENU[2],
];

/** Conversion factor from degrees to radians. */
export const DEG_TO_RAD = Math.PI / 180;

/** Conversion factor from radians to degrees. */
export const RAD_TO_DEG = 180 / Math.PI;

/** Two pi (radians per full revolution). */
export const TWO_PI = Math.PI * 2;

/** Zero 3D vector `[0, 0, 0]`. */
export const ZERO_VEC3: Vec3 = [0, 0, 0];

/** Identity unit quaternion `[w=1, x=0, y=0, z=0]`. */
export const IDENTITY_QUAT: Quat = [1, 0, 0, 0];

/** 3x3 identity matrix in row-major order. */
export const IDENTITY_MAT3: Mat3 = [1, 0, 0, 0, 1, 0, 0, 0, 1];
