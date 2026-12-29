/** Turns to the DOI attitude by the LGC autopilot, flying a real ship from many attitudes. */

import { AgcAddr, AgcCpu, fromAgc15, toAgc15 } from "../agc";
import { AgcChannelIds, DEFAULT_PERTURBATIONS, type Quat, type Vec3 } from "../contracts";
import { buildLuminaryRom, FSW_ERASABLE, MODE_FLAG_BITS, radToCduWord } from "../fsw";
import {
  cduAnglesToQuat,
  landingSitePlatform,
  type LmActuatorCommand,
  LmOrbitPhysicsEngine,
  mat3Transpose,
  quatConj,
  quatMul,
  quatNormalize,
} from "../physics";

const DEG = Math.PI / 180;
/** The attitude from which Eagle once tumbled at more than 1 rad/s and never lit its engine. */
export const ONCE_TUMBLED: Quat = [-0.101786, 0.216299, 0.51239, 0.824809];
const DOI_GIMBALS: Vec3 = [356.52 * DEG, 71.92 * DEG, 0];
const START_SEC = 365_000;
/** The crew turns Eagle about ten minutes before ignition. */
const AVAILABLE_SEC = 600;

/** Another, from which 10 in 12 starts close by failed, at up to 300 deg/s. */
export const ALSO_TUMBLED: Quat = [-0.213787, 0.210187, 0.519123, 0.800393];

/** Attitudes a few degrees around this one, itself first. */
export function attitudesAround(q: Quat, count: number, seed: number): Quat[] {
  let s = seed;
  const spread = () => 0.03 * (((s = (s * 16_807) % 2_147_483_647) / 2_147_483_647) * 2 - 1);
  return Array.from({ length: count }, (_, i) =>
    i === 0
      ? q
      : quatNormalize([q[0] + spread(), q[1] + spread(), q[2] + spread(), q[3] + spread()])
  );
}

/** Attitudes spread evenly over all there are; each seed gives its own. */
export function randomAttitudes(count: number, seed: number): Quat[] {
  let s = seed;
  const uniform = () => (s = (s * 16_807) % 2_147_483_647) / 2_147_483_647;
  const normal = () => Math.sqrt(-2 * Math.log(uniform())) * Math.cos(2 * Math.PI * uniform());
  return Array.from({ length: count }, () => {
    const q = [normal(), normal(), normal(), normal()];
    const n = Math.hypot(...q);
    return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
  });
}

const rom = buildLuminaryRom();
const cpu = new AgcCpu();
cpu.loadRom(rom);
const entry = rom.sourceMap.byLabel["DAPEXEC_ENTRY"];
const platform = landingSitePlatform(START_SEC + 9_000);
const goal = cduAnglesToQuat(DOI_GIMBALS, mat3Transpose(platform));

/** Only the autopilot runs, once every 0.1 s, with the real jets, mass and gimbals. */
export function turnToDoi(attitude: Quat) {
  const ship = new LmOrbitPhysicsEngine(
    {
      missionTimeSec: START_SEC,
      positionEciM: [3.844e8, 0, 0],
      velocityEciMps: [0, 0, 0],
      attitude,
      dpsFuelKg: 3_100,
      dpsOxidizerKg: 5_000,
      rcsPropellantKg: 280,
      platform,
    },
    DEFAULT_PERTURBATIONS
  );
  cpu.reset(0o4000);
  cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, 0o77777 & ~MODE_FLAG_BITS.MODE_MASK);
  const e = cpu.memory.erasable;
  e[FSW_ERASABLE.PROG_ID] = toAgc15(40);
  e[FSW_ERASABLE.DAP_INIT_OK] = toAgc15(1);
  const start = ship.state.imu.gimbalAnglesRad;
  for (let i = 0; i < 3; i++) {
    e[FSW_ERASABLE.CDUX_PREV + i] = radToCduWord(start[i]);
    e[FSW_ERASABLE.CDUX_CMD + i] = radToCduWord(DOI_GIMBALS[i]);
  }
  const jets = (on: boolean): LmActuatorCommand => ({
    dpsArmed: false,
    dpsIgnited: false,
    dpsThrottleCmd: 0,
    radarPowered: false,
    radarAntennaPos: 1,
    gimbalPitchCmdRad: 0,
    gimbalRollCmdRad: 0,
    rcsChannel5: on ? cpu.getChannel(AgcChannelIds.CHAN_PYJETS) : 0,
    rcsChannel6: on ? cpu.getChannel(AgcChannelIds.CHAN_ROLLJETS) : 0,
  });

  let peakRate = 0;
  let peakMiddle = 0;
  let steadySince = 0;
  let t = 0;
  for (; t < AVAILABLE_SEC && t - steadySince < 2; t += 0.1) {
    const { gimbalAnglesRad } = ship.state.imu;
    for (let i = 0; i < 3; i++) e[AgcAddr.CDUX + i] = radToCduWord(gimbalAnglesRad[i]);
    cpu.memory.fb = (entry >>> 10) << 10;
    cpu.memory.z = 0o2000 | (entry & 0o1777);
    cpu.memory.q = 0o7770;
    for (let i = 0; i < 3_000 && cpu.memory.z !== 0o7770; i++) cpu.stepInstruction();
    // TIME6 ends a fine pulse after 25 ms
    const fine = fromAgc15(e[FSW_ERASABLE.DAP_MIN_IMP]) !== 0;
    ship.step(fine ? 0.025 : 0.1, jets(true), DEFAULT_PERTURBATIONS);
    if (fine) ship.step(0.075, jets(false), DEFAULT_PERTURBATIONS);

    const rate = Math.hypot(...ship.state.angularVelocityBodyRadPerSec) / DEG;
    peakRate = Math.max(peakRate, rate);
    peakMiddle = Math.max(peakMiddle, Math.abs(ship.state.imu.gimbalAnglesRad[2]) / DEG);
    const [w] = quatMul(quatConj(ship.state.attitude), goal);
    const errorDeg = (2 * Math.acos(Math.min(1, Math.abs(w)))) / DEG;
    if (errorDeg > 2 || rate > 0.5) steadySince = t;
  }
  return { peakRate, peakMiddle, startMiddle: Math.abs(start[2]) / DEG, settledSec: steadySince };
}

export interface TurnSummary {
  settledSec: number;
  peakRate: number;
  /** How much further the middle gimbal went than where it started (deg). */
  middleGrowth: number;
}

/** The worst of each over all the turns. */
export function worstTurn(attitudes: readonly Quat[]): TurnSummary {
  const runs = attitudes.map(turnToDoi);
  return {
    settledSec: Math.max(...runs.map((r) => r.settledSec)),
    peakRate: Math.max(...runs.map((r) => r.peakRate)),
    middleGrowth: Math.max(...runs.map((r) => r.peakMiddle - r.startMiddle)),
  };
}
