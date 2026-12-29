/**
 * Checkpoints only: sets up the LGC's memory for a preset that starts in the middle of powered
 * descent or ascent, where there was no flight in which the computer could have found out for
 * itself. A flight that reaches descent from orbit never comes through here.
 */

import { toAgc15, type AgcCpu } from "../agc";
import {
  AgcChannelIds,
  type SimScenarioPreset,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  FSW_ERASABLE,
  FSW_SCALES,
  metersToAgcPosDP,
  mpsToAgcVelDP,
  RADAR_CTRL_BITS,
  radToCduWord,
} from "../fsw";
import { clamp, getLocalUpUnitEnu, vecDot } from "../physics";

/** Write the vehicle's state and the running program into erasable memory. */
export function writeCheckpointMemory(
  cpu: AgcCpu,
  preset: SimScenarioPreset,
  vehicle: VehicleState6Dof
): void {
  const e = cpu.memory.erasable;

  const writeDP = (addr: number, pair: [number, number]): void => {
    e[addr] = pair[0];
    e[addr + 1] = pair[1];
  };

  writeDP(FSW_ERASABLE.NAV_RX, metersToAgcPosDP(vehicle.positionEnuM[0]));
  writeDP(FSW_ERASABLE.NAV_RY, metersToAgcPosDP(vehicle.positionEnuM[1]));
  writeDP(FSW_ERASABLE.NAV_RZ, metersToAgcPosDP(vehicle.positionEnuM[2]));
  writeDP(FSW_ERASABLE.NAV_DOWNR, metersToAgcPosDP(vehicle.positionEnuM[0]));

  writeDP(FSW_ERASABLE.NAV_VX, mpsToAgcVelDP(vehicle.velocityEnuMps[0]));
  writeDP(FSW_ERASABLE.NAV_VY, mpsToAgcVelDP(vehicle.velocityEnuMps[1]));
  writeDP(FSW_ERASABLE.NAV_VZ, mpsToAgcVelDP(vehicle.velocityEnuMps[2]));

  e[FSW_ERASABLE.NAV_ALT] = toAgc15(Math.round(clamp(vehicle.altitudeM, 0, 16_383)));
  e[FSW_ERASABLE.NAV_ALT_FIN] = toAgc15(
    Math.round(clamp(vehicle.altitudeM * FSW_SCALES.ALT_FINE_LSB_PER_M, 0, 16_000))
  );

  const localUp = getLocalUpUnitEnu(vehicle.positionEnuM);
  const localEast: Vec3 = [localUp[2], 0, -localUp[0]];
  const vr = vecDot(vehicle.velocityEnuMps, localUp);
  const vs = vecDot(vehicle.velocityEnuMps, localEast);
  e[FSW_ERASABLE.NAV_VR] = toAgc15(Math.round(vr * FSW_SCALES.VEL_FINE_LSB_PER_MPS));
  e[FSW_ERASABLE.NAV_VS] = toAgc15(Math.round(vs * FSW_SCALES.VEL_COARSE_LSB_PER_MPS));
  e[FSW_ERASABLE.NAV_VY_SP] = toAgc15(
    Math.round(vehicle.velocityEnuMps[1] * FSW_SCALES.VEL_FINE_LSB_PER_MPS)
  );
  e[FSW_ERASABLE.MASS_EST] = toAgc15(Math.round(clamp(vehicle.mass.totalMassKg, 2_000, 16_000)));

  // Choose initial Luminary program & DSKY monitor noun for each scenario preset.
  // Unknown / other-stage presets fall back to P63, matching LmPhysicsEngine's PDI_FULL fallback.
  const progId =
    preset === "ASCENT_FULL" || preset === "ASCENT_LIFTOFF"
      ? 12
      : preset === "CSI_BURN"
        ? 32
        : preset === "TPI_RENDEZVOUS"
          ? 34
          : preset === "LUNAR_DOCKING"
            ? 35
            : preset === "HIGH_GATE_P64"
              ? 64
              : preset === "LOW_GATE_P66"
                ? 66
                : preset === "FINAL_HOVER"
                  ? 65
                  : 63;
  const isStage4 = progId < 63;
  const dispVerb = isStage4 || progId >= 65 ? 16 : 6;
  const dispNoun = progId === 12 ? 76 : isStage4 ? 81 : progId === 64 ? 64 : 68;
  const radarPosBits = isStage4 || progId === 63 ? 0 : RADAR_CTRL_BITS.POS2;

  e[FSW_ERASABLE.PROG_ID] = toAgc15(progId);
  e[FSW_ERASABLE.DISP_VERB] = toAgc15(dispVerb);
  e[FSW_ERASABLE.DISP_NOUN] = toAgc15(dispNoun);
  e[FSW_ERASABLE.DSKY_VERB] = toAgc15(dispVerb);
  e[FSW_ERASABLE.DSKY_NOUN] = toAgc15(dispNoun);
  e[FSW_ERASABLE.RADAR_POS_C] = toAgc15(radarPosBits);
  e[FSW_ERASABLE.ROD_VR_CMD] = toAgc15(Math.round(-1.5 * FSW_SCALES.VEL_FINE_LSB_PER_MPS));

  // Align initial DAP attitude commands to initial vehicle attitude (zero initial transient!)
  const [ox, iy, mz] = vehicle.imu.gimbalAnglesRad;
  const cx = radToCduWord(ox);
  const cy = radToCduWord(iy);
  const cz = radToCduWord(mz);
  e[FSW_ERASABLE.CDUX_CMD] = cx;
  e[FSW_ERASABLE.CDUY_CMD] = cy;
  e[FSW_ERASABLE.CDUZ_CMD] = cz;
  e[FSW_ERASABLE.CDUX_PREV] = cx;
  e[FSW_ERASABLE.CDUY_PREV] = cy;
  e[FSW_ERASABLE.CDUZ_PREV] = cz;
  e[FSW_ERASABLE.DAP_INIT_OK] = toAgc15(1);

  // Pre-seed DPS throttle channel to match preset ignition state (strictly OFF during Stage 4)
  const dpsOn = !isStage4 && vehicle.dps.ignited;
  const throtWord = dpsOn
    ? Math.round(clamp(vehicle.dps.throttleCmd, 0, 1) * FSW_SCALES.THROT_MAX_WORD)
    : 0;
  e[FSW_ERASABLE.THROT_CMD] = toAgc15(throtWord);
  e[FSW_ERASABLE.DPS_IGN_FLG] = toAgc15(dpsOn ? 1 : 0);
  const ch14 = isStage4
    ? 0
    : dpsOn
      ? throtWord | FSW_SCALES.THROT_IGN_BIT | FSW_SCALES.THROT_ARM_BIT
      : FSW_SCALES.THROT_ARM_BIT;
  cpu.setExternalChannel(AgcChannelIds.CHAN_DPS_THROTTLE, ch14);
}
