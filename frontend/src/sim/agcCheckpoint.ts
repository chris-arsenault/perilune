/**
 * Checkpoints only: sets up LGC (`LUMINARY-099`) and CMC (`COLOSSUS-249`) erasable memory for
 * jump-in presets that start mid-flight, where there was no prior flight in which the computer
 * could have found out for itself. A continuous flight from the pad never comes through here
 * (except the CMC's one-time pad load before liftoff).
 */

import { AgcAddr, toAgc15, toAgcDP, type AgcCpu } from "../agc";
import {
  AgcChannelIds,
  DEG_TO_RAD,
  TRANQUILITY_LAT_DEG,
  ZERO_VEC3,
  type AscentPad,
  type CislunarScenarioPreset,
  type ColumbiaUplink,
  type EntryPad,
  type LaunchVehicleTelemetry,
  type ManeuverPad,
  type Mat3,
  type SimScenarioPreset,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  ASCENT_ERASABLE,
  CISLUNAR_CH12_BITS,
  CISLUNAR_CH13_BITS,
  CISLUNAR_CH14_BITS,
  CISLUNAR_ERASABLE,
  CISLUNAR_SCALES,
  CISLUNAR_SUBPHASE,
  cislunarMpsToPipaPulsesDP,
  encodeFloat,
  encodeLandingSite,
  encodeStateVector,
  ENTRY_ERASABLE,
  FSW_ERASABLE,
  FSW_SCALES,
  LAUNCH_ENGINE_BITS,
  LAUNCH_ERASABLE,
  LAUNCH_SCALES,
  launchMetersToAgcPosDP,
  launchMpsToAgcVelDP,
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
  computeCislunarCmcGimbalAngles,
  getLocalUpUnitEnu,
  getTranquilityBasisMci,
  kscEnuToEci,
  landingSitePlatform,
  mat3MulVec,
  platformAxes,
  vecDot,
  vecSub,
} from "../physics";
import { launchPlatform, launchStateEci } from "./instrumentUnit";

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

// ---------------------------------------------------------------------------
// CMC (`COLOSSUS-249`) Pad Load, Launch Ascent, Cislunar & Return Checkpoints
// ---------------------------------------------------------------------------

/** Where the pad is, and how fast it moves, on inertial axes at liftoff. */
const padEci = () => kscEnuToEci(ZERO_VEC3, ZERO_VEC3, [1, 0, 0, 0], 0);

/** A velocity or offset on inertial axes, put on the launch platform's axes. */
function onLaunchAxes(v: Vec3): Vec3 {
  const [x, y, z] = platformAxes(launchPlatform());
  return [vecDot(v, x), vecDot(v, y), vecDot(v, z)];
}

function writeLaunchVelocity(e: AgcCpu["memory"]["erasable"], v: Vec3): void {
  [LAUNCH_ERASABLE.NAV_VX, LAUNCH_ERASABLE.NAV_VY, LAUNCH_ERASABLE.NAV_VZ].forEach((addr, i) => {
    [e[addr], e[addr + 1]] = launchMpsToAgcVelDP(v[i]);
  });
}

/** Pad load: where the pad is, how fast it turns with the Earth, and `P11` selected. */
function loadLaunchPadData(cpu: AgcCpu): void {
  const e = cpu.memory.erasable;
  const [vx, vy, vz] = onLaunchAxes(padEci().velocityEciMps);
  writeLaunchVelocity(e, [vx, vy, vz]);
  e[LAUNCH_ERASABLE.PAD_VX] = toAgc15(Math.round(vx));
  e[LAUNCH_ERASABLE.PAD_VY] = toAgc15(Math.round(vy));
  e[LAUNCH_ERASABLE.PROG_ID] = toAgc15(11);
  e[LAUNCH_ERASABLE.ACTIVE_STAGE] = toAgc15(1);
  e[LAUNCH_ERASABLE.SUBPHASE] = toAgc15(CISLUNAR_SUBPHASE.COAST); // Where P11 is left for
  for (const [verb, noun] of [
    [LAUNCH_ERASABLE.DISP_VERB, LAUNCH_ERASABLE.DISP_NOUN],
    [LAUNCH_ERASABLE.DSKY_VERB, LAUNCH_ERASABLE.DSKY_NOUN],
  ]) {
    e[verb] = toAgc15(6);
    e[noun] = toAgc15(62);
  }
}

/** Switched on at the pad: launch data loaded and `TIME1` counting up to zero at liftoff. */
export function writeLaunchPadMemory(cpu: AgcCpu, missionTimeSec: number): void {
  loadLaunchPadData(cpu);
  cpu.memory.erasable[AgcAddr.TIME1] = toAgc15(Math.round(missionTimeSec * 100));
}

/** `P11` part-way up: navigation and sequencer set from the ascent checkpoint's own state. */
export function writeLaunchAscentCheckpointMemory(
  cpu: AgcCpu,
  vehicle: VehicleState6Dof,
  launch: LaunchVehicleTelemetry
): void {
  loadLaunchPadData(cpu);
  const e = cpu.memory.erasable;
  const state = launchStateEci(vehicle);
  const position = onLaunchAxes(vecSub(state.positionEciM, padEci().positionEciM));
  [LAUNCH_ERASABLE.NAV_RX, LAUNCH_ERASABLE.NAV_RY, LAUNCH_ERASABLE.NAV_RZ].forEach((addr, i) => {
    [e[addr], e[addr + 1]] = launchMetersToAgcPosDP(position[i]);
  });
  writeLaunchVelocity(e, onLaunchAxes(state.velocityEciMps));

  const { activeStage } = launch;
  const { missionTimeSec } = vehicle;
  const ticks = (sec: number) =>
    toAgc15(Math.round(clamp(sec * LAUNCH_SCALES.MET_TICKS_PER_SEC, 0, 16_000)));
  const flag = (on: boolean) => toAgc15(on ? 1 : 0);
  e[LAUNCH_ERASABLE.LIFTOFF] = flag(launch.holdDownReleased);
  e[LAUNCH_ERASABLE.ACTIVE_STAGE] = toAgc15(activeStage);
  e[LAUNCH_ERASABLE.MET_TICKS] = ticks(missionTimeSec);
  e[LAUNCH_ERASABLE.STAGE_TICKS] = ticks(missionTimeSec - [0, 162, 548, 700][activeStage - 1]);
  e[LAUNCH_ERASABLE.CECO_FLG] = flag(launch.centerEngineCutoff);
  e[LAUNCH_ERASABLE.JETT_INT_FLG] = flag(!launch.interstageAttached);
  e[LAUNCH_ERASABLE.JETT_LES_FLG] = flag(!launch.lesAttached);
  e[LAUNCH_ERASABLE.ROLL_DONE] = flag(missionTimeSec >= 20);

  // The booster is already running, on stage and ignition discretes the P11 would have set.
  let ch14 = ((activeStage - 1) << LAUNCH_ENGINE_BITS.STAGE_SHIFT) & LAUNCH_ENGINE_BITS.STAGE_MASK;
  if (activeStage <= 3) ch14 |= LAUNCH_ENGINE_BITS.IGN_BIT | LAUNCH_SCALES.THROT_MAX_WORD;
  if (launch.centerEngineCutoff) ch14 |= LAUNCH_ENGINE_BITS.CENTER_CUTOFF_BIT;
  if (!launch.interstageAttached) ch14 |= LAUNCH_ENGINE_BITS.JETT_INTERSTAGE_BIT;
  if (!launch.lesAttached) ch14 |= LAUNCH_ENGINE_BITS.JETT_LES_BIT;
  cpu.setExternalChannel(AgcChannelIds.CHAN_DPS_THROTTLE, ch14);
}

/** What a cislunar checkpoint finds in the CMC besides the program. */
export interface CislunarCheckpointOptions {
  /** The injection PAD, already keyed in. */
  readonly tliPad?: ManeuverPad;
  /** Idling in lunar orbit, whatever the preset. */
  readonly inLunarOrbit?: boolean;
}

/** Key a PAD's ignition time, attitude and velocity into the CMC cells `V25` would fill. */
function enterCmcPad(cpu: AgcCpu, pad: ManeuverPad): void {
  const e = cpu.memory.erasable;
  const cs = Math.round(pad.tIgnSec * 100);
  const [vgHi, vgLo] = cislunarMpsToPipaPulsesDP(pad.deltaVMps);
  const [roll, pitch, yaw] = pad.gimbalDeg.map((deg) => radToCduWord(deg * DEG_TO_RAD));
  e[CISLUNAR_ERASABLE.EXT_TIG_HI] = toAgc15(Math.floor(cs / 16_384));
  e[CISLUNAR_ERASABLE.EXT_TIG_LO] = toAgc15(cs % 16_384);
  e[CISLUNAR_ERASABLE.EXT_CDUX] = yaw;
  e[CISLUNAR_ERASABLE.EXT_CDUY] = pitch;
  e[CISLUNAR_ERASABLE.EXT_CDUZ] = roll;
  e[CISLUNAR_ERASABLE.EXT_VG_HI] = vgHi;
  e[CISLUNAR_ERASABLE.EXT_VG_LO] = vgLo;
  e[CISLUNAR_ERASABLE.HAVE_TIG] = toAgc15(1);
  e[CISLUNAR_ERASABLE.HAVE_ATT] = toAgc15(1);
  e[CISLUNAR_ERASABLE.HAVE_VG] = toAgc15(1);
}

const CISLUNAR_CHECKPOINT_PROGRAMS: Readonly<
  Record<CislunarScenarioPreset, readonly [prog: number, subphase: number, noun: number]>
> = {
  TLI_FULL: [15, CISLUNAR_SUBPHASE.TLI_PRE, 40],
  TLI_BURN: [15, CISLUNAR_SUBPHASE.TLI_BURN, 40],
  TDE_DOCKING: [20, CISLUNAR_SUBPHASE.TDE, 65],
  TRANSLUNAR_COAST: [0, CISLUNAR_SUBPHASE.COAST, 65],
  LOI_BURN: [0, CISLUNAR_SUBPHASE.COAST, 65],
};

/** Put the program, keyed data and attitude hold of a cislunar checkpoint into the CMC. */
export function writeCislunarCheckpointMemory(
  cpu: AgcCpu,
  preset: CislunarScenarioPreset,
  vehicle: VehicleState6Dof,
  platform: Mat3,
  { tliPad, inLunarOrbit }: CislunarCheckpointOptions
): void {
  const e = cpu.memory.erasable;
  const [progId, subphase, noun] = CISLUNAR_CHECKPOINT_PROGRAMS[preset];
  const burning = preset === "TLI_BURN";
  const ptc = preset === "TRANSLUNAR_COAST" && !inLunarOrbit;
  e[CISLUNAR_ERASABLE.PROG_ID] = toAgc15(inLunarOrbit ? 0 : progId);
  e[CISLUNAR_ERASABLE.SUBPHASE] = toAgc15(inLunarOrbit ? CISLUNAR_SUBPHASE.LUNAR_ORBIT : subphase);
  if (tliPad && progId === 15) {
    enterCmcPad(cpu, tliPad);
    e[CISLUNAR_ERASABLE.VG_HI] = e[CISLUNAR_ERASABLE.EXT_VG_HI];
    e[CISLUNAR_ERASABLE.VG_LO] = e[CISLUNAR_ERASABLE.EXT_VG_LO];
  }
  if (burning) {
    e[CISLUNAR_ERASABLE.ENG_ID] = toAgc15(1); // J-2
    e[CISLUNAR_ERASABLE.ENG_IGN_FLG] = toAgc15(1);
    e[CISLUNAR_ERASABLE.ENG_THROT] = toAgc15(CISLUNAR_SCALES.THROT_MAX_INT);
  }
  e[CISLUNAR_ERASABLE.PTC_FLG] = toAgc15(ptc ? 1 : 0);
  e[CISLUNAR_ERASABLE.PYRO_CH14] = ptc ? CISLUNAR_CH14_BITS.PTC_ROLL_BIT : 0;

  // Holding the attitude it has
  const [cx, cy, cz] = computeCislunarCmcGimbalAngles(
    vehicle.attitude,
    platform
  ).gimbalAnglesRad.map(radToCduWord);
  e[CISLUNAR_ERASABLE.CDUX_CMD] = cx;
  e[CISLUNAR_ERASABLE.CDUY_CMD] = cy;
  e[CISLUNAR_ERASABLE.CDUZ_CMD] = cz;
  e[CISLUNAR_ERASABLE.CDUX_PREV] = cx;
  e[CISLUNAR_ERASABLE.CDUY_PREV] = cy;
  e[CISLUNAR_ERASABLE.CDUZ_PREV] = cz;
  e[CISLUNAR_ERASABLE.DAP_INIT_OK] = toAgc15(1);

  e[CISLUNAR_ERASABLE.DISP_VERB] = toAgc15(16);
  e[CISLUNAR_ERASABLE.DISP_NOUN] = toAgc15(noun);
  e[CISLUNAR_ERASABLE.DSKY_VERB] = toAgc15(16);
  e[CISLUNAR_ERASABLE.DSKY_NOUN] = toAgc15(noun);

  let ch12 = burning ? (1 << CISLUNAR_CH12_BITS.ENG_SEL_SHIFT) | CISLUNAR_CH12_BITS.ENG_IGN_BIT : 0;
  if (ptc) ch12 |= CISLUNAR_CH12_BITS.PTC_ACTIVE_BIT;
  const ch13 = burning ? CISLUNAR_SCALES.THROT_MAX_INT << CISLUNAR_CH13_BITS.THROT_SHIFT : 0;
  cpu.setExternalChannel(AgcChannelIds.CHAN_GIMBAL_CMD, ch12);
  cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_CTRL, ch13);
  cpu.setExternalChannel(AgcChannelIds.CHAN_DPS_THROTTLE, e[CISLUNAR_ERASABLE.PYRO_CH14]);
}

/** Write CMC erasable state for starting in lunar orbit or on the return leg after undocking. */
export function writeCmcReturnUplinkMemory(
  cpu: AgcCpu,
  vehicle: VehicleState6Dof,
  platform: Mat3,
  subphase: number,
  progId = 0
): void {
  const e = cpu.memory.erasable;
  e[CISLUNAR_ERASABLE.PROG_ID] = toAgc15(progId);
  e[CISLUNAR_ERASABLE.SUBPHASE] = toAgc15(subphase);

  const cdu = computeCislunarCmcGimbalAngles(vehicle.attitude, platform);
  const [cx, cy, cz] = cdu.gimbalAnglesRad.map(radToCduWord);
  e[CISLUNAR_ERASABLE.CDUX_CMD] = cx;
  e[CISLUNAR_ERASABLE.CDUY_CMD] = cy;
  e[CISLUNAR_ERASABLE.CDUZ_CMD] = cz;
  e[CISLUNAR_ERASABLE.CDUX_PREV] = cx;
  e[CISLUNAR_ERASABLE.CDUY_PREV] = cy;
  e[CISLUNAR_ERASABLE.CDUZ_PREV] = cz;
  e[CISLUNAR_ERASABLE.DAP_INIT_OK] = toAgc15(1);

  for (const [verb, noun] of [
    [CISLUNAR_ERASABLE.DISP_VERB, CISLUNAR_ERASABLE.DISP_NOUN],
    [CISLUNAR_ERASABLE.DSKY_VERB, CISLUNAR_ERASABLE.DSKY_NOUN],
  ]) {
    e[verb] = toAgc15(16);
    e[noun] = toAgc15(62);
  }

  cpu.setExternalChannel(AgcChannelIds.CHAN_GIMBAL_CMD, 0);
  cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_CTRL, 0);
  cpu.setExternalChannel(AgcChannelIds.CHAN_DPS_THROTTLE, 0);
}

/** Write post-boot entry checkpoint cells (`SM_JETTISON`, `ENTRY_INTERFACE`, `CHUTES_SPLASHDOWN`). */
export function writeCmcReturnCheckpointExtras(
  cpu: AgcCpu,
  progId: 61 | 63 | 67,
  keyedGimbalDeg?: EntryPad["gimbalDeg"]
): void {
  const e = cpu.memory.erasable;
  if (keyedGimbalDeg) {
    const [roll, pitch, yaw] = keyedGimbalDeg.map((deg) => radToCduWord(deg * DEG_TO_RAD));
    e[CISLUNAR_ERASABLE.EXT_CDUX] = yaw;
    e[CISLUNAR_ERASABLE.EXT_CDUY] = pitch;
    e[CISLUNAR_ERASABLE.EXT_CDUZ] = roll;
    e[CISLUNAR_ERASABLE.HAVE_ATT] = toAgc15(1);
  } else {
    const noun = toAgc15(progId === 67 ? 67 : 64);
    e[CISLUNAR_ERASABLE.DISP_NOUN] = noun;
    e[CISLUNAR_ERASABLE.DSKY_NOUN] = noun;
    e[ENTRY_ERASABLE.EN_SEP] = toAgc15(1);
  }
}
