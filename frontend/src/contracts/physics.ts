/**
 * 6-DOF Apollo Lunar Module (LM-5 Eagle) rigid-body dynamics, propulsion,
 * sensor, terrain, and manual control contracts.
 *
 * Coordinate Frame Conventions (strict SI units):
 *
 * 1. Local Landing Site ENU Frame (`enu`):
 *    - Origin: Nominal Statio Tranquillitatis surface point
 *      (`TRANQUILITY_LAT_DEG = 0.67408 deg N`, `TRANQUILITY_LON_DEG = 23.47297 deg E`,
 *       radius `MOON_RADIUS = 1,737,400 m`).
 *    - `+X`: Local East (m)
 *    - `+Y`: Local North (m)
 *    - `+Z`: Local Up, radially outward from Moon center along Tranquility Base zenith (m)
 *
 * 2. Right-Handed LM Body Frame (`body`):
 *    - Origin: LM structural reference point (instantaneous center of mass offset tracked in
 *      `MassProperties.cgBodyM`).
 *    - `+X`: Forward (out the Commander / LMP triangular windows and LPD reticle)
 *    - `+Y`: Left / Port (toward Commander station; right-handed `Forward × Left = Up`)
 *    - `+Z`: Up / Thrust Axis (aligned with the Descent Propulsion System thrust vector
 *      pointing upward through the Ascent Stage roof)
 *
 * Attitude `Quat` (`[w, x, y, z]`) maps vectors from `body` -> `enu`.
 */

import type { Quat, Vec3 } from "./math";

/** Configurable physical and mission perturbation switches for comparative runs. */
export interface PerturbationConfig {
  /** Include lunar J2 oblateness harmonic in gravitational acceleration. */
  j2Gravity: boolean;
  /** Include rotating-Moon Coriolis and centrifugal acceleration terms. */
  coriolisAndCentrifugal: boolean;
  /** Include DPS propellant slosh pendulum disturbance torque. */
  sloshDamping: boolean;
  /** Update CG offset and principal inertia tensor dynamically with propellant burn. */
  cgShiftWithBurn: boolean;
  /** Add realistic Landing Radar range/Doppler noise and off-angle dropout. */
  radarNoise: boolean;
  /** Inject authentic Apollo 11 Rendezvous Radar SLEW cycle-stealing (1202/1201 alarms). */
  rrSlewAlarm1202: boolean;
  /** Enable authentic West Crater & Tranquility Base boulder field hazard at touchdown. */
  boulderFieldAtLanding: boolean;
}

/** Default high-fidelity perturbation configuration (all physical effects enabled). */
export const DEFAULT_PERTURBATIONS: PerturbationConfig = {
  j2Gravity: true,
  coriolisAndCentrifugal: true,
  sloshDamping: true,
  cgShiftWithBurn: true,
  radarNoise: true,
  rrSlewAlarm1202: true,
  boulderFieldAtLanding: true,
};

/** Descent Propulsion System (DPS) and Reaction Control System (RCS) propellant state. */
export interface PropellantTankState {
  /** Remaining DPS Aerozine 50 fuel (kg). */
  dpsFuelKg: number;
  /** Remaining DPS N2O4 oxidizer (kg). */
  dpsOxidizerKg: number;
  /** Total usable DPS propellant remaining (kg). */
  dpsPropellantTotalKg: number;
  /** Initial usable DPS propellant loaded at PDI (kg). */
  dpsPropellantInitialKg: number;
  /** Usable DPS propellant percentage remaining (0..100). */
  dpsPropellantPct: number;
  /** Estimated hover seconds remaining until depletion at current throttle (s). */
  hoverSecondsRemaining: number;
  /** Total usable RCS propellant remaining across Systems A & B (kg). */
  rcsPropellantKg: number;
  /** Initial usable RCS propellant at PDI (kg). */
  rcsPropellantInitialKg: number;
  /** Propellant slosh pendulum deflection `[thetaX, thetaY]` in body frame (rad). */
  sloshAngleRad: readonly [number, number];
  /** True when the Propellant Quantity Low sensor has tripped (~60s / 30s callout). */
  lowLevelLight: boolean;
}

/** Instantaneous mass, center-of-mass, and inertia tensor of the LM stack. */
export interface MassProperties {
  /** Dry mass + ascent stage wet mass remaining constant during descent (kg). */
  dryMassKg: number;
  /** Current total vehicle mass including remaining DPS & RCS propellants (kg). */
  totalMassKg: number;
  /** Center of mass position in LM structural body frame (m). */
  cgBodyM: Vec3;
  /** Principal moments of inertia `[Ixx, Iyy, Izz]` about current CG in body frame (kg*m^2). */
  inertiaDiagKgM2: Vec3;
  /** Products of inertia `[Ixy, Ixz, Iyz]` in body frame (kg*m^2). */
  inertiaProductsKgM2: Vec3;
}

/** RCS thruster quad index (1..4 arranged at 45 deg diagonals around the Ascent Stage). */
export type RcsQuadId = 1 | 2 | 3 | 4;

/** State of one of the 16 LM Reaction Control System thrusters (~445 N / 100 lbf each). */
export interface RcsJetState {
  /** Jet designator (e.g., `"Q1-U"`, `"Q1-D"`, `"Q1-F"`, `"Q1-R"`). */
  id: string;
  quad: RcsQuadId;
  /** Nozzle mount location in LM body frame (m). */
  positionBodyM: Vec3;
  /** Unit force direction exerted ON the spacecraft in LM body frame. */
  forceDirBody: Vec3;
  /** Current thrust magnitude (N; ~445 N when firing, 0 when off). */
  thrustN: number;
  /** True while the solenoid valve is open. */
  firing: boolean;
  /** Smoothed duty cycle in `[0, 1]` for telemetry and plume intensity. */
  dutyCycle: number;
  /** Cumulative number of pulses fired. */
  pulseCount: number;
  /** Block II AGC output channel controlling this jet (`0o5` P/Y or `0o6` Roll). */
  channel: number;
  /** Single-bit mask within `channel`. */
  bitMask: number;
}

/**
 * Landing gear leg index (right-handed CCW around `+Z` thrust axis):
 * 1 = Forward (`+X`), 2 = Port / Left (`+Y`), 3 = Aft (`-X`), 4 = Starboard / Right (`-Y`).
 */
export type LandingLegId = 1 | 2 | 3 | 4;

/** State of one of the 4 LM landing gear legs, 1.7 m lunar contact probe, and honeycomb strut. */
export interface LandingLegState {
  id: LandingLegId;
  label: "FWD" | "STBD" | "AFT" | "PORT";
  /** Footpad center position in LM body frame at zero compression (m). */
  footpadBodyM: Vec3;
  /** True when the 1.7 m contact probe beneath the footpad touches regolith. */
  probeContact: boolean;
  /** True when the footpad dish is in contact with the lunar surface. */
  footpadContact: boolean;
  /** Primary honeycomb crushable strut stroke compression (m, 0..~0.81 m). */
  strutCompressionM: number;
  /** Ground reaction normal force on this footpad (N). */
  normalForceN: number;
  /** Vertical clearance from footpad bottom to local terrain elevation (m). */
  groundClearanceM: number;
}

/** Descent Propulsion System (TRW LMDE) engine state. */
export interface DpsState {
  /** True when engine arm discrete is enabled. */
  armed: boolean;
  /** True when main combustion chamber is lit and producing thrust. */
  ignited: boolean;
  /** Commanded throttle fraction in `[0, 1]` (10%..60% deep-throttleable + 100% FTP). */
  throttleCmd: number;
  /** Actual thrust fraction in `[0, 1]` after actuator & chamber lag. */
  throttleActual: number;
  /** Instantaneous thrust magnitude along gimbaled nozzle vector (N; max ~45,040 N). */
  thrustN: number;
  /** Propellant mass flow rate (kg / s). */
  massFlowKgPerSec: number;
  /** Effective vacuum specific impulse at current throttle (s; ~305..311 s). */
  ispSec: number;
  /** Slow trim gimbal pitch deflection about body `+Y` (Port) axis (rad, range +-6 deg). */
  gimbalPitchRad: number;
  /** Slow trim gimbal roll deflection about body `+X` (Forward) axis (rad, range +-6 deg). */
  gimbalRollRad: number;
  /** Commanded trim gimbal pitch angle about body `+Y` axis (rad). */
  gimbalPitchCmdRad: number;
  /** Commanded trim gimbal roll angle about body `+X` axis (rad). */
  gimbalRollCmdRad: number;
  /** Nozzle / combustion chamber temperature estimate for visual thermal glow (K). */
  chamberTempK: number;
  /** Normalized exhaust plume intensity in `[0, 1]`. */
  exhaustPlumeFactor: number;
}

/** Inertial Measurement Unit (IMU), CDU gimbal angles, and PIPA accelerometer state. */
export interface ImuState {
  /** CDU gimbal angles `[outerX, innerY, middleZ]` (rad). */
  gimbalAnglesRad: Vec3;
  /** True when middle gimbal angle exceeds 70 deg (approaching gimbal lock). */
  gimbalLockWarning: boolean;
  /** Non-gravitational specific force sensed by PIPAs in LM body frame (m / s^2). */
  sensedAccelBodyMps2: Vec3;
  /** Unquantized residual delta-V accumulator awaiting next PIPA pulse (m / s). */
  pipaVelocityAccumMps: Vec3;
  /** Cumulative signed PIPA velocity pulse counts `[x, y, z]`. */
  pipaPulsesTotal: Vec3;
  /** Gyro-sensed body angular rates `[p, q, r]` (rad / s). */
  bodyRatesRadPerSec: Vec3;
}

/** Single beam of the 4-beam LM Landing Radar (1 range beam + 3 velocity Doppler beams). */
export interface LandingRadarBeam {
  /** Beam index: `0` = range beam, `1..3` = velocity Doppler beams. */
  id: number;
  kind: "range" | "velocity";
  /** Unit ray direction vector in Local ENU frame. */
  directionEnu: Vec3;
  /** Terrain intersection point in ENU frame (m), or `null` if no lock. */
  hitPointEnu: Vec3 | null;
  /** Slant range along this beam (m), or `null` if unlocked. */
  slantRangeM: number | null;
  /** Line-of-sight Doppler velocity along this beam (m / s), or `null` if unlocked. */
  dopplerVelMps: number | null;
  /** True if terrain return is within range, angle, and signal threshold. */
  locked: boolean;
}

/** Complete LM Landing Radar sensor state. */
export interface LandingRadarState {
  powered: boolean;
  /** Two-position antenna tilt: `1` = braking/high-altitude, `2` = approach/landing. */
  antennaPosition: 1 | 2;
  rangeLock: boolean;
  velocityLock: boolean;
  /** Radar-derived altitude above terrain (m), or `null` when unlocked. */
  altitudeM: number | null;
  /** Primary slant range measurement (m), or `null` when unlocked. */
  slantRangeM: number | null;
  /** Radar-derived velocity in LM body frame (m / s), or `null` when unlocked. */
  velocityBodyMps: Vec3 | null;
  /** Individual raycast states for the 4 radar beams. */
  beams: readonly LandingRadarBeam[];
  /** True when both range and velocity validity discretes pass AGC checks. */
  dataGood: boolean;
  /** Normalized return signal strength in `[0, 1]`. */
  signalStrength: number;
}

/** High-level flight / touchdown outcome classification. */
export type TouchdownStatus =
  "IN_FLIGHT" | "CONTACT_LIGHT" | "LANDED_NOMINAL" | "LANDED_HARD" | "CRASHED" | "ABORTED";

/** Complete 6-DOF vehicle state in Local Tranquility Base ENU and LM Body frames. */
export interface VehicleState6Dof {
  /** Mission time elapsed since Powered Descent Initiation (PDI = 0 s). */
  missionTimeSec: number;
  /** Apollo 11 Ground Elapsed Time (s; PDI occurs at ~369,185 s = 102:33:05 GET). */
  getSec: number;
  /** Vehicle center-of-mass position in Local ENU frame (m). */
  positionEnuM: Vec3;
  /** Vehicle velocity in Local ENU frame (m / s). */
  velocityEnuMps: Vec3;
  /** Total linear acceleration in Local ENU frame (m / s^2). */
  accelerationEnuMps2: Vec3;
  /** Unit quaternion `[w, x, y, z]` mapping LM Body frame -> Local ENU frame. */
  attitude: Quat;
  /** Body-frame angular velocity `[p, q, r]` (rad / s). */
  angularVelocityBodyRadPerSec: Vec3;
  /**
   * Convenience Tait-Bryan Euler angles `[roll, pitch, yaw]` (rad) extracted from `attitude`
   * (Body -> ENU) using intrinsic `Z-Y-X` (`yaw` about `+Z`, then `pitch` about body `+Y`,
   * then `roll` about body `+X`) relative to the Local ENU frame.
   */
  eulerAnglesRad: Vec3;
  /** Vertical clearance of LM reference above local terrain elevation directly below (m). */
  altitudeM: number;
  /** Local lunar terrain elevation Z at vehicle `(x, y)` in ENU frame (m). */
  terrainElevationM: number;
  /** Vertical speed `velocityEnuMps[2]` (m / s; negative = descending). */
  verticalSpeedMps: number;
  /** Horizontal ground speed `hypot(vx, vy)` (m / s). */
  horizontalSpeedMps: number;
  /** 3D slant distance from vehicle to active landing target (m). */
  slantRangeToTargetM: number;
  /** Horizontal downrange distance to target along approach corridor (m). */
  downrangeToTargetM: number;
  /** Horizontal crossrange offset from approach corridor (m). */
  crossrangeToTargetM: number;
  mass: MassProperties;
  propellant: PropellantTankState;
  dps: DpsState;
  rcsJets: readonly RcsJetState[];
  legs: readonly LandingLegState[];
  imu: ImuState;
  radar: LandingRadarState;
  /** True when at least one 1.7 m lunar contact probe has triggered the blue CONTACT LIGHT. */
  contactLight: boolean;
  touchdownStatus: TouchdownStatus;
  /** Recorded vertical speed at initial footpad contact (m / s), or `null` while airborne. */
  touchdownVerticalSpeedMps: number | null;
  /** Recorded horizontal speed at initial footpad contact (m / s), or `null` while airborne. */
  touchdownHorizontalSpeedMps: number | null;
  /** Recorded tilt angle from local vertical at rest/contact (deg), or `null` while airborne. */
  touchdownTiltDeg: number | null;
}

/** Definition of a named lunar crater in the Tranquility Base terrain patch. */
export interface CraterDef {
  id: string;
  name: string;
  /** Crater center `[xEast, yNorth]` in Local ENU frame (m). */
  centerEnuM: readonly [number, number];
  /** Rim-to-center radius (m). */
  radiusM: number;
  /** Bowl floor depth below surrounding datum (m). */
  depthM: number;
  /** Raised ejecta rim height above surrounding datum (m). */
  rimHeightM: number;
  /** Normalized boulder density around rim/floor in `[0, 1]`. */
  boulderDensity: number;
}

/** Metadata describing the procedural Tranquility Base terrain patch. */
export interface TerrainPatchMeta {
  originLatDeg: number;
  originLonDeg: number;
  /** Southwest corner `[minEast, minNorth]` of detailed terrain patch (m). */
  boundsMinEnuM: readonly [number, number];
  /** Northeast corner `[maxEast, maxNorth]` of detailed terrain patch (m). */
  boundsMaxEnuM: readonly [number, number];
  craters: readonly CraterDef[];
  /** Nominal pre-redesignation target site in ENU (m). */
  nominalLandingSiteEnuM: Vec3;
  /** Historical Statio Tranquillitatis touchdown point past West Crater in ENU (m). */
  actualTranquilityBaseEnuM: Vec3;
}

/** Crew manual flight control inputs (ACA rotational stick, ROD switch, LPD, ENG STOP). */
export interface ManualControlInput {
  /** Attitude Controller Assembly pitch deflection in `[-1, 1]`. */
  pitchRateCmd: number;
  /** Attitude Controller Assembly roll deflection in `[-1, 1]`. */
  rollRateCmd: number;
  /** Attitude Controller Assembly yaw deflection in `[-1, 1]`. */
  yawRateCmd: number;
  /** Direct throttle override in `[0, 1]` when in `MANUAL_DIRECT`, or `null`. */
  throttleOverride: number | null;
  /** Engine Stop pushbutton discrete. */
  engineStop: boolean;
}

/** Translation hand controller, pushed (`1`), pulled (`-1`) or centred along body X, Y and Z. */
export type TranslationInput = readonly [x: -1 | 0 | 1, y: -1 | 0 | 1, z: -1 | 0 | 1];

/**
 * Guarded switches. Columbia: `CSM_LV_SEP` cuts the spacecraft loose from its adapter,
 * `SIVB_LM_SEP` cuts the docked lunar module loose from the S-IVB. Eagle: `LM_ABORT_STAGE_SEP`
 * cuts the ascent stage loose from the descent stage, `LM_ENGINE_ARM_ASCENT` lets the computer
 * light the ascent engine, `LM_RENDEZVOUS_RADAR` turns the rendezvous radar on or off.
 */
export type CrewSwitchId =
  | "CSM_LV_SEP"
  | "SIVB_LM_SEP"
  | "LM_ABORT_STAGE_SEP"
  | "LM_ENGINE_ARM_ASCENT"
  | "LM_RENDEZVOUS_RADAR";

/** Historical Apollo 11 air-to-ground / flight-loop voice callout synchronized to mission time. */
export interface CrewTapeEvent {
  id: string;
  /** Mission time relative to PDI (s). */
  missionTimeSec: number;
  /** Formatted Ground Elapsed Time string (e.g., `"102:38:22"`). */
  getLabel: string;
  speaker: "PAO" | "CAPCOM" | "CDR" | "CMP" | "LMP" | "GUIDO" | "FLIGHT" | "RECOVERY";
  text: string;
  /** True for landmark historical callouts (1202 alarm, Contact Light, Eagle Has Landed). */
  highlight: boolean;
}
