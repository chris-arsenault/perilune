import { expect, it } from "vitest";
import { AgcAddr, AgcCpu, toAgc15 } from "../agc";
import { AgcChannelIds, type Quat, type Vec3 } from "../contracts";
import {
  buildColossusCislunarRom,
  CISLUNAR_ERASABLE,
  CISLUNAR_SUBPHASE,
  MODE_FLAG_BITS,
  radToCduWord,
} from "../fsw";
import { cislunarCheckpoint } from "../mission-control";
import {
  CISLUNAR_CMC_REFSMMAT,
  CislunarPhysicsEngine,
  cmcGimbalAnglesToAttitude,
  computeCislunarCmcGimbalAngles,
  quatConj,
  quatMul,
} from "../physics";
import { CislunarVehicleInterface } from "./cislunarInterface";

const DEG = Math.PI / 180;
/** The crew keys a PAD in about five minutes before ignition. */
const AVAILABLE_SEC = 240;

const rom = buildColossusCislunarRom();
const cpu = new AgcCpu();
cpu.loadRom(rom);
const io = new CislunarVehicleInterface(cpu);
const gimbalsOf = (q: Quat): Vec3 =>
  computeCislunarCmcGimbalAngles(q, CISLUNAR_CMC_REFSMMAT).gimbalAnglesRad;

function runRoutine(label: string): void {
  const entry = rom.sourceMap.byLabel[label];
  cpu.memory.fb = (entry >>> 10) << 10;
  cpu.memory.z = 0o2000 | (entry & 0o1777);
  cpu.memory.q = 0o7770;
  for (let i = 0; i < 4_000 && cpu.memory.z !== 0o7770; i++) cpu.stepInstruction();
}

/** Only the autopilot runs, once every 0.1 s, with the real jets, mass and gimbals. */
function turn(attitude: Quat, goal: Vec3, docked: boolean, spsPropellantKg: number) {
  const ship = new CislunarPhysicsEngine({
    ...cislunarCheckpoint("LOI_BURN"),
    attitude,
    angularVelocityBodyRadPerSec: [0, 0, 0],
    spsPropellantKg,
    ...(docked ? {} : { stackConfig: "CSM_FREE_TDE" as const }),
  });
  let step = ship.getSnapshot();
  cpu.reset(0o4000);
  cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, 0o77777 & ~MODE_FLAG_BITS.MODE_MASK);
  const e = cpu.memory.erasable;
  e[CISLUNAR_ERASABLE.PROG_ID] = toAgc15(40);
  e[CISLUNAR_ERASABLE.SUBPHASE] = toAgc15(CISLUNAR_SUBPHASE.EXT_SLEW);
  e[CISLUNAR_ERASABLE.DAP_INIT_OK] = toAgc15(1);
  const start = gimbalsOf(attitude);
  for (let i = 0; i < 3; i++) {
    e[CISLUNAR_ERASABLE.CDUX_PREV + i] = radToCduWord(start[i]);
    e[CISLUNAR_ERASABLE.CDUX_CMD + i] = radToCduWord(goal[i]);
  }
  const wanted = cmcGimbalAnglesToAttitude(goal, CISLUNAR_CMC_REFSMMAT);

  let peakRate = 0;
  let peakMiddle = 0;
  let settledSec = 0;
  for (let t = 0; t < 2 * AVAILABLE_SEC && t - settledSec < 5; t += 0.1) {
    const now = gimbalsOf(step.state.attitude);
    for (let i = 0; i < 3; i++) e[AgcAddr.CDUX + i] = radToCduWord(now[i]);
    runRoutine("BODYAXES");
    runRoutine("CDAP_ENTRY");
    const command = io.readActuators();
    for (let i = 0; i < 4; i++) step = ship.step(0.025, command);
    const rate = Math.hypot(...step.state.angularVelocityBodyRadPerSec) / DEG;
    peakRate = Math.max(peakRate, rate);
    peakMiddle = Math.max(peakMiddle, Math.abs(now[0]) / DEG);
    const [w] = quatMul(quatConj(step.state.attitude), wanted);
    const errorDeg = (2 * Math.acos(Math.min(1, Math.abs(w)))) / DEG;
    // One roll jet pulse gives the light ship 0.57 deg/s
    if (errorDeg > 2 || rate > 0.7) settledSec = t;
  }
  const middleGrowth = peakMiddle - Math.max(Math.abs(start[0]), Math.abs(goal[0])) / DEG;
  return { settledSec, peakRate, middleGrowth };
}

it.each([
  { docked: true, spsKg: 18_000, seed: 11 },
  { docked: false, spsKg: 1_500, seed: 13 },
])(
  "the CMC turns Columbia to a burn attitude from anywhere, docked: $docked",
  ({ docked, spsKg, seed }) => {
    let s = seed;
    const uniform = () => (s = (s * 16_807) % 2_147_483_647) / 2_147_483_647;
    const normal = () => Math.sqrt(-2 * Math.log(uniform())) * Math.cos(2 * Math.PI * uniform());
    for (let n = 0; n < 30; n++) {
      const q = [normal(), normal(), normal(), normal()];
      const size = Math.hypot(...q);
      const goal: Vec3 = [
        (uniform() * 2 - 1) * 30 * DEG,
        (uniform() * 2 - 1) * Math.PI,
        n % 2 ? 0 : (uniform() * 2 - 1) * Math.PI,
      ];
      const from: Quat = [q[0] / size, q[1] / size, q[2] / size, q[3] / size];
      const result = turn(from, goal, docked, spsKg);
      expect(result.settledSec, `turn ${n}`).toBeLessThan(AVAILABLE_SEC);
      expect(result.peakRate, `turn ${n}`).toBeLessThan(4);
      // Never closer to gimbal lock than where it starts or ends
      expect(result.middleGrowth, `turn ${n}`).toBeLessThan(2);
    }
  },
  120_000
);
