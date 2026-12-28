/**
 * Hardware I/O wiring between the Block II AGC (`COLOSSUS-249-CISLUNAR`) and the
 * 6-DOF Apollo 11 Earth–Moon 3-body vehicle (`CislunarPhysicsEngine`).
 *
 * Strict Hardware Boundary:
 * Nothing here reads or writes AGC erasable software memory (`cpu.memory.erasable`).
 * All sensors enter strictly via hardware counters (`PIPAX/Y/Z`, `CDUX/Y/Z`,
 * `P/Q/R_RHC`, `OPTX`, `OPTY`, `RNRAD`, `RADARVEL`, `INLINK`, `ALTM`) and input
 * channels (`0o15`, `0o30`, `0o32`, `0o33`).
 * Every actuator command decodes strictly from AGC output channels (`0o05`, `0o06`,
 * `0o12`, `0o13`, `0o14`).
 */

import { AgcAddr, toAgc15 } from "../agc";
import {
  AgcChannelIds,
  CSM_SPEC,
  SIVB_TLI_SPEC,
  type CislunarEngineId,
  type CislunarStackConfig,
  type CislunarTelemetry,
  type Mat3,
  type Quat,
  type ReentryTelemetry,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  CISLUNAR_CH12_BITS,
  CISLUNAR_CH13_BITS,
  CISLUNAR_CH14_BITS,
  CISLUNAR_MODE_BITS,
  CISLUNAR_SCALES,
  CISLUNAR_STATUS_BITS,
  radToCduWord,
} from "../fsw";
import {
  clamp,
  computeLunarOrbitElements,
  EQUATORIAL_MOON_PLANE,
  NOMINAL_LOI_BURN_SEC,
  quatRotateVec,
  vecDot,
  vecNormalize,
  vecSub,
  type CislunarActuatorCommand,
  type MoonOrbitPlane,
} from "../physics";
import { BaseAgcHardwareInterface, decodeSigned7 } from "./agcInterfaceBase";

/**
 * Apollo 11 P52 Orbital-Plane CMC REFSMMAT (REF -> ECI) where `Y_ref = +Z_eci` (orbital normal),
 * `X_ref = +X_eci`, and `Z_ref = -Y_eci` (TLI initial prograde vector).
 * Ensures 360-degree planar pitch freedom in `CDUY` with zero gimbal lock across TLI, TD&E, and LOI.
 */
export const CISLUNAR_CMC_REFSMMAT: Mat3 = [1, 0, 0, 0, 0, -1, 0, 1, 0];

/**
 * Construct the P52 Orbital-Plane CMC REFSMMAT (`REF -> ECI`) for an arbitrary 3D
 * `MoonOrbitPlane` (`X_ref = basisX`, `Y_ref = basisZ`, `Z_ref = -basisY`).
 * Reduces bit-for-bit to `CISLUNAR_CMC_REFSMMAT` on `EQUATORIAL_MOON_PLANE`.
 */
export function buildCislunarCmcRefsmmat(plane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE): Mat3 {
  if (plane === EQUATORIAL_MOON_PLANE) {
    return CISLUNAR_CMC_REFSMMAT;
  }
  const [bx0, bx1, bx2] = plane.basisX;
  const [by0, by1, by2] = plane.basisY;
  const [bz0, bz1, bz2] = plane.basisZ;
  return [bx0, bz0, -by0, bx1, bz1, -by1, bx2, bz2, -by2];
}

/** SM RCS physical torque/translation maxima matching `CislunarPhysicsEngine`. */
const SM_RCS_QUAD_RADIUS_M = 1.98;
const SM_RCS_MAX_TORQUE_XY_NM = 2 * CSM_SPEC.smRcsJetThrustN * SM_RCS_QUAD_RADIUS_M;
const SM_RCS_MAX_TORQUE_Z_NM = 4 * CSM_SPEC.smRcsJetThrustN * SM_RCS_QUAD_RADIUS_M;
const SM_RCS_MAX_TRANS_Z_N = 4 * CSM_SPEC.smRcsJetThrustN;

/** Pre-LOI slew approach lead time before LOI-1 TIG (s). */
export const CISLUNAR_LOI_APPROACH_LEAD_SEC = 180;

/**
 * Extract orbital-plane CMC IMU gimbal angles `[yawX, pitchY, rollZ]` (rad) from body->ECI
 * quaternion without gimbal-lock singularity across 360-degree pitch flips AND 360-degree PTC roll.
 *
 * Sign convention matches `CislunarPhysicsEngine` body rates:
 * - `+omega_x` (body yaw) -> increases `yawX` (`CDUX`)
 * - `+omega_y` (body pitch) -> increases `pitchY` (`CDUY`)
 * - `+omega_z` (body roll) -> increases `rollZ` (`CDUZ`)
 */
export function computeCislunarCmcGimbalAngles(
  attitude: Quat,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE
): {
  readonly gimbalAnglesRad: Vec3;
  readonly gimbalLockWarning: boolean;
} {
  const bX = quatRotateVec(attitude, [1, 0, 0]);
  const bY = quatRotateVec(attitude, [0, 1, 0]);
  const bZ = quatRotateVec(attitude, [0, 0, 1]);

  if (moonPlane === EQUATORIAL_MOON_PLANE) {
    // In-plane heading of thrust axis +Z (0 at [0, -1, 0], increases CCW in ECI XY plane)
    const pitchY = Math.atan2(bZ[0], -bZ[1]);
    // Out-of-plane elevation of +Z (negated so +omega_x increases yawX)
    const elev = Math.asin(clamp(bZ[2], -1, 1));
    const yawX = -elev;

    // Roll about +Z relative to orbital north normal +Z_eci projected perpendicular to bZ
    const refYRaw: Vec3 = [-bZ[2] * bZ[0], -bZ[2] * bZ[1], 1 - bZ[2] * bZ[2]];
    const refY = vecNormalize(refYRaw, [0, 0, 1]);
    const rollZ = Math.atan2(vecDot(bX, refY), vecDot(bY, refY));

    return {
      gimbalAnglesRad: [yawX, pitchY, rollZ],
      gimbalLockWarning: Math.abs(elev) > (70 * Math.PI) / 180,
    };
  }

  const zPx = vecDot(bZ, moonPlane.basisX);
  const zPy = vecDot(bZ, moonPlane.basisY);
  const zPz = vecDot(bZ, moonPlane.basisZ);

  const pitchY = Math.atan2(zPx, -zPy);
  const elev = Math.asin(clamp(zPz, -1, 1));
  const yawX = -elev;

  const refYRaw: Vec3 = [
    moonPlane.basisZ[0] - zPz * bZ[0],
    moonPlane.basisZ[1] - zPz * bZ[1],
    moonPlane.basisZ[2] - zPz * bZ[2],
  ];
  const refY = vecNormalize(refYRaw, moonPlane.basisZ);
  const rollZ = Math.atan2(vecDot(bX, refY), vecDot(bY, refY));

  return {
    gimbalAnglesRad: [yawX, pitchY, rollZ],
    gimbalLockWarning: Math.abs(elev) > (70 * Math.PI) / 180,
  };
}

/**
 * Compute target velocity-vector pitch bearing in CMC orbital-plane CDU angle (rad):
 * - Earth-dominant: instantaneous prograde ECI velocity direction.
 * - Moon-dominant: instantaneous Moon-relative retrograde direction (`-vRelMoon`).
 */
export function computeCislunarTargetPitchRad(
  vehicle: VehicleState6Dof,
  cislunar: CislunarTelemetry,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE
): number {
  const dir: Vec3 =
    cislunar.dominantBody === "MOON"
      ? (() => {
          const vRel = vecSub(vehicle.velocityEnuMps, cislunar.moonVelocityEciMps);
          return [-vRel[0], -vRel[1], -vRel[2]] as Vec3;
        })()
      : vehicle.velocityEnuMps;

  if (moonPlane === EQUATORIAL_MOON_PLANE) {
    return Math.atan2(dir[0], -dir[1]);
  }
  return Math.atan2(vecDot(dir, moonPlane.basisX), -vecDot(dir, moonPlane.basisY));
}

/** Compute remaining time until LOI-1 ignition (`timeToPeriluneSec - 0.5 * NOMINAL_LOI_BURN_SEC`), or `null`. */
export function computeTimeToLoiIgnitionSec(cislunar: CislunarTelemetry): number | null {
  if (cislunar.timeToPeriluneSec === null) return null;
  return cislunar.timeToPeriluneSec - 0.5 * NOMINAL_LOI_BURN_SEC;
}

export class CislunarVehicleInterface extends BaseAgcHardwareInterface {
  private lastCislunar: CislunarTelemetry | null = null;
  private lastStackConfig: CislunarStackConfig = "SIVB_STACK";
  private lastGimbalLockWarning = false;
  private lvdcSeco2Discrete = false;
  private epoCoastHoldDiscrete = false;
  private moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE;

  /** Configure the active 3D lunar orbital plane used by the CMC P52 REFSMMAT & hardware discretes. */
  public setMoonPlane(plane: MoonOrbitPlane): void {
    this.moonPlane = plane;
  }

  /** Get the active 3D lunar orbital plane. */
  public getMoonPlane(): MoonOrbitPlane {
    return this.moonPlane;
  }

  /**
   * Decode Cislunar 6-DOF actuator & pyro commands strictly from AGC output channels
   * `0o05`, `0o06`, `0o12`, `0o13`, and `0o14`.
   */
  public readActuators(): CislunarActuatorCommand {
    const ch5 = this.cpu.getChannel(AgcChannelIds.CHAN_PYJETS);
    const ch6 = this.cpu.getChannel(AgcChannelIds.CHAN_ROLLJETS);
    const ch12 = this.cpu.getChannel(AgcChannelIds.CHAN_GIMBAL_CMD);
    const ch13 = this.cpu.getChannel(AgcChannelIds.CHAN_RADAR_CTRL);
    const ch14 = this.cpu.getChannel(AgcChannelIds.CHAN_DPS_THROTTLE);

    // 1. Engine select, ignition, throttle/tail-off, and PTC flag from CH12 & CH13
    const engCode = (ch12 & CISLUNAR_CH12_BITS.ENG_SEL_MASK) >>> CISLUNAR_CH12_BITS.ENG_SEL_SHIFT;
    const engineId: CislunarEngineId = engCode === 1 ? "J2_TLI" : engCode === 2 ? "SPS" : "NONE";
    let ignited = (ch12 & CISLUNAR_CH12_BITS.ENG_IGN_BIT) !== 0 && engineId !== "NONE";
    const throtInt = (ch13 & CISLUNAR_CH13_BITS.THROT_MASK) >>> CISLUNAR_CH13_BITS.THROT_SHIFT;
    let throttleCmd = ignited ? clamp(throtInt / CISLUNAR_SCALES.THROT_MAX_INT, 0, 1) : 0;
    const ptcRollActive =
      (ch12 & CISLUNAR_CH12_BITS.PTC_ACTIVE_BIT) !== 0 ||
      (ch14 & CISLUNAR_CH14_BITS.PTC_ROLL_BIT) !== 0;

    if (
      this.switches.controlMode === "MANUAL_DIRECT" &&
      this.switches.input.throttleOverride !== null
    ) {
      throttleCmd = clamp(this.switches.input.throttleOverride, 0, 1);
      ignited = !this.switches.input.engineStop && engineId !== "NONE" && throttleCmd > 0.01;
    }

    // 2. 2-axis TVC gimbal pitch (CH12 bits 6..0) & yaw (CH13 bits 6..0)
    const gimbalMaxRad =
      engineId === "J2_TLI"
        ? SIVB_TLI_SPEC.gimbalMaxRad
        : engineId === "SPS"
          ? CSM_SPEC.spsGimbalMaxRad
          : 0;
    const gPitch7 = decodeSigned7(ch12 & CISLUNAR_CH12_BITS.GIMB_PITCH_MASK);
    const gYaw7 = decodeSigned7(ch13 & CISLUNAR_CH13_BITS.GIMB_YAW_MASK);
    const gimbalPitchRad = clamp(
      (gPitch7 / CISLUNAR_SCALES.GIMBAL_MAX_INT) * gimbalMaxRad,
      -gimbalMaxRad,
      gimbalMaxRad
    );
    const gimbalYawRad = clamp(
      (gYaw7 / CISLUNAR_SCALES.GIMBAL_MAX_INT) * gimbalMaxRad,
      -gimbalMaxRad,
      gimbalMaxRad
    );

    // 3. 16-jet SM RCS torque (CH05 pitch/yaw, CH06 roll) & axial +Z/-Z translation (CH06 upper)
    const rcsPitch7 = decodeSigned7(ch5 & 0x7f);
    const rcsYaw7 = decodeSigned7((ch5 >>> 7) & 0x7f);
    const rcsRoll7 = decodeSigned7(ch6 & 0x7f);
    const transZ7 = decodeSigned7((ch6 >>> 7) & 0x7f);

    const rcsScale = this.lastStackConfig === "SIVB_STACK" ? 6.0 : 1.0;
    const txNm = (rcsYaw7 / CISLUNAR_SCALES.RCS_MAX_INT) * SM_RCS_MAX_TORQUE_XY_NM * rcsScale;
    const tyNm = (rcsPitch7 / CISLUNAR_SCALES.RCS_MAX_INT) * SM_RCS_MAX_TORQUE_XY_NM * rcsScale;
    const tzNm = (rcsRoll7 / CISLUNAR_SCALES.RCS_MAX_INT) * SM_RCS_MAX_TORQUE_Z_NM * rcsScale;
    const fzN = (transZ7 / CISLUNAR_SCALES.RCS_MAX_INT) * SM_RCS_MAX_TRANS_Z_N;

    // 4. SLA deploy / S-IVB separation / LM docking pyro discretes from CH14
    const deploySla = (ch14 & CISLUNAR_CH14_BITS.DEPLOY_SLA_BIT) !== 0;
    const separateS4b = (ch14 & CISLUNAR_CH14_BITS.SEPARATE_S4B_BIT) !== 0;
    const dockLm = (ch14 & CISLUNAR_CH14_BITS.DOCK_LM_BIT) !== 0;

    return {
      engineId,
      ignited,
      throttleCmd,
      gimbalPitchRad,
      gimbalYawRad,
      rcsTorqueCmdBodyNm: [txNm, tyNm, tzNm],
      rcsTranslationCmdBodyN: [0, 0, fzN],
      deploySla,
      separateS4b,
      dockLm,
      ptcRollActive,
    };
  }

  /**
   * Push PIPA pulses, CMC orbital-plane CDU angles, optical/range/countdown counters,
   * and discrete input channels (`0o30`, `0o33`) strictly to AGC hardware registers.
   */
  public pushSensors(
    vehicle: VehicleState6Dof,
    pipaDeltaPulses: Vec3,
    cislunar?: CislunarTelemetry,
    lvdcSeco2Discrete = false,
    epoCoastHoldDiscrete = false,
    countdownOverrideSec: number | null = null
  ): void {
    const cmcCdu = computeCislunarCmcGimbalAngles(vehicle.attitude, this.moonPlane);
    this.lastGimbalLockWarning = cmcCdu.gimbalLockWarning;
    this.lvdcSeco2Discrete = lvdcSeco2Discrete;
    this.epoCoastHoldDiscrete = epoCoastHoldDiscrete;

    // 1. Cycle-stealing PIPA pulses & CMC orbital-plane CDU counters
    this.pushImuCounters(
      {
        ...vehicle.imu,
        gimbalAnglesRad: cmcCdu.gimbalAnglesRad,
        gimbalLockWarning: cmcCdu.gimbalLockWarning,
      },
      pipaDeltaPulses
    );

    if (cislunar) {
      this.lastCislunar = cislunar;
      this.lastStackConfig = cislunar.stackConfig;

      // 2. Optical/navigation hardware input counters (OPTX, OPTY, RNRAD, RADARVEL, INLINK, ALTM)
      const targetPitchRad = computeCislunarTargetPitchRad(vehicle, cislunar, this.moonPlane);
      this.cpu.setInputCounter(AgcAddr.OPTX, radToCduWord(targetPitchRad));

      const dockRangeDeciM = Math.round(
        clamp(cislunar.dockingRangeM / CISLUNAR_SCALES.DOCK_RANGE_LSB_M, 0, 16_383)
      );
      this.cpu.setInputCounter(AgcAddr.OPTY, toAgc15(dockRangeDeciM));

      const domAltKm = Math.round(clamp(vehicle.altitudeM / CISLUNAR_SCALES.ALT_LSB_M, 0, 16_383));
      this.cpu.setInputCounter(AgcAddr.RNRAD, toAgc15(domAltKm));

      const domVelMps = Math.round(
        clamp(
          cislunar.dominantBody === "MOON" ? cislunar.moonRelativeSpeedMps : cislunar.earthSpeedMps,
          0,
          16_383
        )
      );
      this.cpu.setInputCounter(AgcAddr.RADARVEL, toAgc15(domVelMps));

      const moonRange100Km = Math.round(
        clamp(cislunar.moonDistanceM / CISLUNAR_SCALES.MOON_RANGE_LSB_M, 0, 16_383)
      );
      this.cpu.setInputCounter(AgcAddr.INLINK, toAgc15(moonRange100Km));

      const tCountdownSec =
        countdownOverrideSec !== null
          ? countdownOverrideSec
          : computeTimeToLoiIgnitionSec(cislunar);
      const tLoiWord =
        tCountdownSec !== null ? Math.round(clamp(tCountdownSec, 0, 16_383)) : 16_383;
      this.cpu.setInputCounter(AgcAddr.ALTM, toAgc15(tLoiWord));
    }

    // 3. Discrete input channels (CH30, CH33) & RHC counters
    this.pushDiscretes(vehicle);
  }

  /** Push active-low discrete flags (`CH30`, `CH33`) and RHC counters (`P/Q/R_RHC`). */
  public pushDiscretes(vehicle: VehicleState6Dof): void {
    let ch30 = 0o77777; // active-low defaults (all unasserted = 1)
    let ch33 = 0o77777;

    if (this.switches.input.engineStop) {
      ch30 &= ~CISLUNAR_MODE_BITS.ENG_STOP;
    }
    if (this.lastGimbalLockWarning) {
      ch30 &= ~CISLUNAR_MODE_BITS.GIMBAL_LOCK;
    }

    const c = this.lastCislunar;
    if (c) {
      const tLoiSec = computeTimeToLoiIgnitionSec(c);
      const lunarOrbit =
        c.dominantBody === "MOON"
          ? computeLunarOrbitElements(
              vehicle.positionEnuM,
              vehicle.velocityEnuMps,
              vehicle.missionTimeSec,
              this.moonPlane
            )
          : null;
      const isCaptured = lunarOrbit !== null && lunarOrbit.isClosedOrbit;

      if (c.dominantBody === "MOON") {
        ch30 &= ~CISLUNAR_MODE_BITS.MOON_DOMINANT;
      }
      if (
        c.dominantBody === "MOON" &&
        !isCaptured &&
        tLoiSec !== null &&
        tLoiSec <= CISLUNAR_LOI_APPROACH_LEAD_SEC
      ) {
        ch30 &= ~CISLUNAR_MODE_BITS.LOI_APPROACH;
      }
      if (c.dominantBody === "MOON" && !isCaptured && tLoiSec !== null && tLoiSec <= 0.25) {
        ch30 &= ~CISLUNAR_MODE_BITS.LOI_IGN_WIN;
      }
      if (c.losBehindMoon) {
        ch30 &= ~CISLUNAR_MODE_BITS.LOS_BEHIND_MOON;
      }
      if (c.lmDocked) {
        ch30 &= ~CISLUNAR_MODE_BITS.LM_DOCKED;
      }
      if (c.stackConfig === "CSM_FREE_TDE") {
        ch30 &= ~CISLUNAR_MODE_BITS.CSM_FREE_TDE;
      }
      if (c.stackConfig === "CSM_FREE_TDE" && c.dockingRangeM > 0 && c.dockingRangeM <= 4.5) {
        ch30 &= ~CISLUNAR_MODE_BITS.DOCK_CAPTURE;
      }

      if (c.engineIgnited && c.engineThrustN > 1_000) {
        ch33 &= ~CISLUNAR_STATUS_BITS.ENG_BURNING;
      }
      if (c.s4bPropellantKg < 30) {
        ch33 &= ~CISLUNAR_STATUS_BITS.S4B_PROP_LOW;
      }
      if (c.spsPropellantKg < 500) {
        ch33 &= ~CISLUNAR_STATUS_BITS.SPS_PROP_LOW;
      }
      if (isCaptured) {
        ch33 &= ~CISLUNAR_STATUS_BITS.ORBIT_CAPTURED;
      }
      if (this.lvdcSeco2Discrete) {
        ch33 &= ~CISLUNAR_STATUS_BITS.LVDC_SECO2;
      }
      if (this.epoCoastHoldDiscrete) {
        ch33 &= ~CISLUNAR_STATUS_BITS.EPO_COAST_HOLD;
      }
    }

    const modeCode = this.encodeControlModeBits();
    ch30 = (ch30 & ~CISLUNAR_MODE_BITS.MODE_MASK) | (modeCode << CISLUNAR_MODE_BITS.MODE_SHIFT);

    this.cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, ch30);
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_DATA, ch33);
    this.pushRhcCounters();
  }

  /**
   * Push Stage 5 Return & Atmospheric Entry sensor values strictly through Block II AGC
   * hardware counters (`PIPAX/Y/Z`, `CDUX/Y/Z`, `OPTX`, `OPTY`, `RNRAD`, `RADARVEL`,
   * `INLINK`, `ALTM`) and discrete input channels (`0o30`, `0o33`). ZERO erasable writes!
   *
   * Hardware counter mapping for `V16 N64` / `V16 N67`:
   * - `OPTY`     -> `G-Load x 10` (`N64 R1`)
   * - `RNRAD`    -> `Alt in 0.1 km` during atmospheric entry (`N67 R2`), or `Alt in km` during ECI return (`N62 R2`)
   * - `RADARVEL` -> `Earth Speed m/s` (`N64 R2`, `N67 R3`, `N62 R1`)
   * - `INLINK`   -> `Range-to-Hornet km` (`N64 R3`, `N67 R1`)
   * - `ALTM`     -> `Countdown / TGO s` (`N40 R1`)
   */
  public pushReentrySensors(
    vehicle: VehicleState6Dof,
    pipaDeltaPulses: Vec3,
    reentry: ReentryTelemetry,
    options?: {
      readonly cislunar?: CislunarTelemetry;
      readonly countdownSec?: number | null;
      readonly isAtmosphericEntry?: boolean;
      readonly spsIgnWin?: boolean;
    }
  ): void {
    const isEntry = options?.isAtmosphericEntry === true;

    // 1. Cycle-stealing PIPA pulses & IMU CDU gimbal counters
    if (isEntry) {
      this.lastGimbalLockWarning = vehicle.imu.gimbalLockWarning;
      this.pushImuCounters(vehicle.imu, pipaDeltaPulses);
    } else {
      const cmcCdu = computeCislunarCmcGimbalAngles(vehicle.attitude, this.moonPlane);
      this.lastGimbalLockWarning = cmcCdu.gimbalLockWarning;
      this.pushImuCounters(
        {
          ...vehicle.imu,
          gimbalAnglesRad: cmcCdu.gimbalAnglesRad,
          gimbalLockWarning: cmcCdu.gimbalLockWarning,
        },
        pipaDeltaPulses
      );
    }

    // 2. Hardware input counters (strictly hardware counter interface, zero erasable writes)
    const targetPitchRad = options?.cislunar
      ? computeCislunarTargetPitchRad(vehicle, options.cislunar, this.moonPlane)
      : 0;
    this.cpu.setInputCounter(AgcAddr.OPTX, radToCduWord(targetPitchRad));

    const gLoadTenths = Math.round(clamp(reentry.gLoad * 10, 0, 16_383));
    this.cpu.setInputCounter(AgcAddr.OPTY, toAgc15(gLoadTenths));

    const altWord = isEntry
      ? Math.round(clamp(Math.max(0, reentry.earthAltitudeM) / 100, 0, 16_383))
      : Math.round(clamp(Math.max(0, reentry.earthAltitudeM) / 1_000, 0, 16_383));
    this.cpu.setInputCounter(AgcAddr.RNRAD, toAgc15(altWord));

    const speedWord = Math.round(clamp(Math.max(0, reentry.earthSpeedMps), 0, 16_383));
    this.cpu.setInputCounter(AgcAddr.RADARVEL, toAgc15(speedWord));

    const rangeKmWord = Math.round(clamp(Math.max(0, reentry.rangeToHornetM) / 1_000, 0, 16_383));
    this.cpu.setInputCounter(AgcAddr.INLINK, toAgc15(rangeKmWord));

    const countdownWord = Math.round(clamp(options?.countdownSec ?? 0, 0, 16_383));
    this.cpu.setInputCounter(AgcAddr.ALTM, toAgc15(countdownWord));

    // 3. Discrete input channels CH30, CH33 & RHC counters
    let ch30 = 0o77777;
    let ch33 = 0o77777;

    if (this.switches.input.engineStop) {
      ch30 &= ~CISLUNAR_MODE_BITS.ENG_STOP;
    }
    if (this.lastGimbalLockWarning) {
      ch30 &= ~CISLUNAR_MODE_BITS.GIMBAL_LOCK;
    }
    if (options?.spsIgnWin) {
      ch30 &= ~CISLUNAR_MODE_BITS.LOI_IGN_WIN;
    }
    if (options?.cislunar?.losBehindMoon) {
      ch30 &= ~CISLUNAR_MODE_BITS.LOS_BEHIND_MOON;
    }
    if (reentry.spsIgnited && reentry.spsThrustN > 1_000) {
      ch33 &= ~CISLUNAR_STATUS_BITS.ENG_BURNING;
    }
    if (reentry.spsPropellantKg < 10) {
      ch33 &= ~CISLUNAR_STATUS_BITS.SPS_PROP_LOW;
    }

    const modeCode = this.encodeControlModeBits();
    ch30 = (ch30 & ~CISLUNAR_MODE_BITS.MODE_MASK) | (modeCode << CISLUNAR_MODE_BITS.MODE_SHIFT);

    this.cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, ch30);
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_DATA, ch33);
    this.pushRhcCounters();
  }
}
