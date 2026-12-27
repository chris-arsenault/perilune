/**
 * LM-5 reference dimensions in the LM body frame (m, rad), shared by the physics
 * that uses them, the renderer that draws them and the gauges that scale to them.
 */

import { DEG_TO_RAD, type Vec3 } from "./math";

/** DPS gimbal pivot, where thrust acts on the vehicle (m). */
export const DPS_NOZZLE_PIVOT_BODY_M: Vec3 = [0, 0, -0.82];

/** Nozzle exit distance below the gimbal pivot (m; exit at Z = -2.00, clear of the footpads). */
export const DPS_NOZZLE_LENGTH_M = 1.18;

/** Maximum trim gimbal deflection in pitch and roll (+-6 deg, rad). */
export const DPS_GIMBAL_MAX_RAD = 6 * DEG_TO_RAD;

/** Landing Radar antenna mount under the aft descent stage (m). */
export const RADAR_MOUNT_BODY_M: Vec3 = [-1.18, 0, -1.36];

/** Radial distance from the LM centerline to each deployed footpad center (m). */
export const FOOTPAD_RADIUS_M = 4.7;

/** Footpad bottom Z at zero strut compression (m). */
export const FOOTPAD_Z_BODY_M = -2.35;

/** Length of the lunar surface contact probe below each footpad (m). */
export const CONTACT_PROBE_LENGTH_M = 1.7;

/** Maximum primary honeycomb strut compression stroke (m; ~32 in). */
export const MAX_STRUT_COMPRESSION_M = 0.81;

/** Propellant slosh pendulum baffle/wall limit (~20 deg, rad). */
export const SLOSH_MAX_ANGLE_RAD = 0.35;
