/**
 * Public exports for Perilune's pure-TypeScript IBM Saturn V Launch Vehicle
 * Digital Computer (LVDC) & ST-124M inertial platform module.
 */

export {
  LVDC_CLOCK_CYCLES_PER_SEC,
  LVDC_ROLL_TORQUE_FULL_SCALE_NM,
  SaturnVLvdc,
  type LvdcCheckpoint,
  type LvdcInjectionTarget,
  type LvdcLaunchCommand,
  type LvdcLaunchSensors,
  type LvdcOrbitCommand,
  type LvdcOrbitSensors,
} from "./saturnVLvdc";
