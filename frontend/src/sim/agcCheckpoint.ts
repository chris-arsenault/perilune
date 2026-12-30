/**
 * Checkpoints only: sets up the LGC's memory for a preset that starts in the middle of powered
 * descent, ascent or rendezvous, where there was no flight in which the computer could have found
 * out for itself. A flight that gets there on its own never comes through here.
 */

import { toAgc15, toAgcDP, type AgcCpu } from "../agc";
import {
  AgcChannelIds,
  DEG_TO_RAD,
  TRANQUILITY_LAT_DEG,
  type AscentPad,
  type ColumbiaUplink,
  type SimScenarioPreset,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  ASCENT_ERASABLE,
  encodeFloat,
  encodeLandingSite,
  encodeStateVector,
  FSW_ERASABLE,
  FSW_SCALES,
  metersToAgcPosDP,
  mpsToAgcVelDP,
  RADAR_CTRL_BITS,
  ORBIT_NAV_ERASABLE,
  radToCduWord,
  RENDEZVOUS_ERASABLE,
} from "../fsw";
import { FLIGHT_PLAN } from "../mission-control";
import {
  clamp,
  getLocalUpUnitEnu,
  getTranquilityBasisMci,
  landingSitePlatform,
  mat3MulVec,
  vecDot,
} from "../physics";

/** Write the vehicle's state and the running program into erasable memory. */
export function writeCheckpointMemory(
  cpu: AgcCpu,
  preset: SimScenarioPreset,
  vehicle: VehicleState6Dof
): void {
  const e = cpu.memory.erasable;

  writeLandingSite(cpu, vehicle.mass.totalMassKg);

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
    preset === "HIGH_GATE_P64"
      ? 64
      : preset === "LOW_GATE_P66"
        ? 66
        : preset === "FINAL_HOVER"
          ? 65
          : 63;
  const dispVerb = progId >= 65 ? 16 : 6;
  const dispNoun = progId === 64 ? 64 : 68;
  const radarPosBits = progId === 63 ? 0 : RADAR_CTRL_BITS.POS2;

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

  // Pre-seed DPS throttle channel to match preset ignition state
  const dpsOn = vehicle.dps.ignited;
  const throtWord = dpsOn
    ? Math.round(clamp(vehicle.dps.throttleCmd, 0, 1) * FSW_SCALES.THROT_MAX_WORD)
    : 0;
  e[FSW_ERASABLE.THROT_CMD] = toAgc15(throtWord);
  e[FSW_ERASABLE.DPS_IGN_FLG] = toAgc15(dpsOn ? 1 : 0);
  const ch14 = dpsOn
    ? throtWord | FSW_SCALES.THROT_IGN_BIT | FSW_SCALES.THROT_ARM_BIT
    : FSW_SCALES.THROT_ARM_BIT;
  cpu.setExternalChannel(AgcChannelIds.CHAN_DPS_THROTTLE, ch14);
}

/**
 * The landing-site block that Mission Control sends up before powered descent. `HAVE_LS` stays off:
 * it would have the descent programs allow for the site's turn since the platform was aligned, and
 * a descent checkpoint's platform turns with the site.
 */
function writeLandingSite(cpu: AgcCpu, lmMassKg: number): void {
  const alignSec = FLIGHT_PLAN.landingSec;
  const siteM = mat3MulVec(
    landingSitePlatform(alignSec),
    getTranquilityBasisMci(alignSec).originMciM
  );
  encodeLandingSite(alignSec, siteM, lmMassKg).forEach((word, i) => {
    cpu.memory.erasable[ORBIT_NAV_ERASABLE.LS_T + i] = word;
  });
}

/** What the LGC would know by the start of an ascent checkpoint. */
export interface AscentCheckpointMemory {
  readonly missionTimeSec: number;
  readonly program: 0 | 12 | 20;
  readonly pad: AscentPad;
  readonly uplink: ColumbiaUplink;
  /** Where the LGC has Eagle standing on the Moon, as it would since touchdown (m). */
  readonly standingEnuM: Vec3;
  /** Eagle's own state vector on platform axes once she flies, and her mass. */
  readonly eagle: { readonly posM: Vec3; readonly velMps: Vec3; readonly massKg: number } | null;
}

/** One-sigma position (m) and velocity (m/s) errors the radar navigation starts with. */
const CHECKPOINT_NAV_SIGMA = [300, 0.3] as const;

/** Write what the crew has keyed, the ground has sent up and P20 has worked out so far. */
export function writeAscentCheckpointMemory(cpu: AgcCpu, c: AscentCheckpointMemory): void {
  const e = cpu.memory.erasable;
  const words = (addr: number, values: readonly number[]): void =>
    values.forEach((word, i) => {
      e[addr + i] = word;
    });
  const floats = (cell: { readonly addr: number }, values: readonly number[]): void =>
    words(cell.addr, values.flatMap(encodeFloat));
  const cs = (sec: number): [number, number] => toAgcDP(Math.round(sec * 100));
  const A = ASCENT_ERASABLE;
  const R = RENDEZVOUS_ERASABLE;
  const { pad, uplink, eagle } = c;

  writeLandingSite(cpu, 0);
  ([FSW_ERASABLE.NAV_RX, FSW_ERASABLE.NAV_RY, FSW_ERASABLE.NAV_RZ] as const).forEach((addr, i) =>
    words(addr, metersToAgcPosDP(c.standingEnuM[i]))
  );
  e[FSW_ERASABLE.PROG_ID] = c.program;
  e[ORBIT_NAV_ERASABLE.LANDED_OK] = eagle ? 0 : 1;
  if (c.program === 0) return;

  const noun = c.program === 12 ? 74 : 54;
  e[FSW_ERASABLE.DISP_VERB] = e[FSW_ERASABLE.DSKY_VERB] = 16;
  e[FSW_ERASABLE.DISP_NOUN] = e[FSW_ERASABLE.DSKY_NOUN] = noun;
  e[A.ASC_ON] = 1;
  const { tSec, posM, velMps } = uplink.stateVector;
  words(A.CM_BUF, encodeStateVector(tSec, posM, velMps));
  words(A.T_OFF, [...cs(pad.liftoffSec), 1]);
  words(A.T_CSI, [...cs(pad.csiSec), 1]);
  words(A.T_TPI, [...cs(pad.tpiSec), 1]);
  e[A.CM_NEW] = 1;
  // N76 keeps the first three and the last two digits of each register
  const keyed = [pad.horizontalMps, pad.radialMps].map((mps) => Math.round(mps * 10));
  words(
    A.N76_1H,
    keyed.flatMap((tenths) => [Math.floor(tenths / 100), tenths % 100])
  );
  e[A.HAVE_76] = 1;
  if (!eagle) return;

  e[A.DAPON] = 1;
  floats(R.LR, eagle.posM);
  floats(R.LV, eagle.velMps);
  floats(R.LT, [c.missionTimeSec]);
  floats(R.MASSA, [eagle.massKg]);
  const lat = TRANQUILITY_LAT_DEG * DEG_TO_RAD;
  floats(R.POLE, [0, -Math.cos(lat), Math.sin(lat)]);
  // The first three columns of the error matrix are position errors, the others velocity errors
  R.ERRORS.forEach(([position, velocity], column) => {
    const unit = [0, 1, 2].map((axis) => (axis === column % 3 ? 1 : 0));
    floats(
      position,
      unit.map((x) => (column < 3 ? x * CHECKPOINT_NAV_SIGMA[0] : 0))
    );
    floats(
      velocity,
      unit.map((x) => (column < 3 ? 0 : x * CHECKPOINT_NAV_SIGMA[1]))
    );
  });
}
