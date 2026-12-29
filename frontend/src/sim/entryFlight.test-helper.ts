/** Flies the entry programs in a real CMC against the capsule, with nothing else around them. */

import { AgcCpu } from "../agc";
import {
  CM_REENTRY_SPEC,
  DEFAULT_PERTURBATIONS,
  EARTH_RADIUS,
  ZERO_VEC3,
  type AgcWord,
  type CmcStateUplink,
  type Vec3,
} from "../contracts";
import {
  buildColossusCislunarRom,
  CISLUNAR_ERASABLE,
  CISLUNAR_SUBPHASE,
  encodeStateUplink,
} from "../fsw";
import { stateUplink } from "../mission-control";
import {
  buildCmEntryAttitudeEnu,
  CISLUNAR_CMC_REFSMMAT,
  CmReentryPhysicsEngine,
  eciToRecoveryEnu,
  getRecoveryEnuBasisEci,
  mat3MulVec,
  RECOVERY_GRAVITY_FRAME,
  torquePlatform,
  torqueToYAxis,
  vecAdd,
  vecCross,
  vecNormalize,
  vecScale,
  type EntryDispersion,
} from "../physics";
import { CislunarVehicleInterface } from "./cislunarInterface";

const MCT_SEC = 12 / 1_024_000;
const T_ENTRY_SEC = CM_REENTRY_SPEC.apollo11EiGetOffsetSec;
const rom = buildColossusCislunarRom();

export interface EntryState {
  readonly posEciM: Vec3;
  readonly velEciMps: Vec3;
}

/** 400,000 ft, west of the ship, coming straight for it but for an offset to the side. */
export function entryAt(flightPathDeg: number, rangeM: number, sideM = 0): EntryState {
  const gamma = (flightPathDeg * Math.PI) / 180;
  const arc = rangeM / EARTH_RADIUS;
  const r = EARTH_RADIUS + CM_REENTRY_SPEC.entryInterfaceAltM;
  const { originEciM, rotMatEnuToEci } = getRecoveryEnuBasisEci(T_ENTRY_SEC);
  const up: Vec3 = [-Math.sin(arc), 0, Math.cos(arc)];
  const ahead: Vec3 = [Math.cos(arc), 0, Math.sin(arc)];
  const enu: Vec3 = [r * up[0], sideM, r * up[2] - EARTH_RADIUS];
  const velocity = vecAdd(
    vecScale(ahead, 11_030 * Math.cos(gamma)),
    vecScale(up, 11_030 * Math.sin(gamma))
  );
  return {
    posEciM: vecAdd(originEciM, mat3MulVec(rotMatEnuToEci, enu)),
    velEciMps: mat3MulVec(rotMatEnuToEci, velocity),
  };
}

export interface EntryFlightOptions {
  readonly dtSec?: number;
  /** Change the state vector on its way up, or withhold it with `null`. */
  readonly uplink?: (state: CmcStateUplink) => CmcStateUplink | null;
  /** Change the characters that arrive. */
  readonly characters?: (words: AgcWord[]) => AgcWord[];
  /** Cut the wires from the CMC to the jets. */
  readonly jetsBlocked?: boolean;
  /** Air and capsule that differ from the ones planned with. */
  readonly dispersion?: EntryDispersion;
  /** Stop here even if the capsule is still up. */
  readonly maxSec?: number;
}

export function flyEntry(entry: EntryState, options: EntryFlightOptions = {}) {
  const { dtSec = 0.025, jetsBlocked = false, maxSec = 3_000 } = options;
  const cpu = new AgcCpu();
  const io = new CislunarVehicleInterface(cpu);
  cpu.loadRom(rom);
  const { erasable } = cpu.memory;
  erasable[CISLUNAR_ERASABLE.PROG_ID] = 63;
  erasable[CISLUNAR_ERASABLE.SUBPHASE] = CISLUNAR_SUBPHASE.ENTRY_INIT;
  const across = vecNormalize(vecCross(entry.posEciM, entry.velEciMps));
  io.resetPlatform(
    torquePlatform(CISLUNAR_CMC_REFSMMAT, torqueToYAxis(CISLUNAR_CMC_REFSMMAT, across))
  );
  io.setModulesSeparated(true);

  const cm = new CmReentryPhysicsEngine(undefined, DEFAULT_PERTURBATIONS, options.dispersion);
  const { positionEnuM, velocityEnuMps } = eciToRecoveryEnu(
    entry.posEciM,
    entry.velEciMps,
    [1, 0, 0, 0],
    T_ENTRY_SEC
  );
  cm.reset(
    {
      missionTimeSec: T_ENTRY_SEC,
      getSec: T_ENTRY_SEC,
      positionEnuM,
      velocityEnuMps,
      attitude: buildCmEntryAttitudeEnu(
        positionEnuM,
        velocityEnuMps,
        0,
        (CM_REENTRY_SPEC.trimAngleOfAttackDeg * Math.PI) / 180,
        RECOVERY_GRAVITY_FRAME
      ),
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      cmRcsPropellantKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
      spsPropellantKg: 0,
    },
    DEFAULT_PERTURBATIONS
  );

  cpu.runClockOnly(T_ENTRY_SEC);
  let owedMcts = -cpu.advanceMcts(2_000).mctsAdvanced;
  const sent = stateUplink({ tSec: T_ENTRY_SEC, ...entry }, io.readPlatform());
  const uplink = options.uplink ? options.uplink(sent) : sent;
  if (uplink) {
    const words = encodeStateUplink(uplink);
    owedMcts -= io.uplink(options.characters ? options.characters(words) : words);
  }

  const programs: number[] = [];
  let alarm = 0;
  let jetTicks = 0;
  let highestAfterDiveM = 0;
  let reversals = 0;
  let lastBankDeg = 0;
  let result = cm.step(0, io.readEntryJets());
  for (let i = 0; i * dtSec < maxSec && !result.reentry.splashedDown; i++) {
    io.pushEntrySensors(result.state.imu, result.pipaDeltaPulses);
    owedMcts += dtSec / MCT_SEC;
    owedMcts -= cpu.advanceMcts(Math.max(0, Math.floor(owedMcts))).mctsAdvanced;
    const { rollJets, pitchYawJets, platform } = io.readEntryJets();
    result = cm.step(dtSec, jetsBlocked ? { platform } : { rollJets, pitchYawJets, platform });

    const { reentry } = result;
    if (result.state.rcsJets.some((jet) => jet.firing)) jetTicks++;
    if (programs.at(-1) !== erasable[CISLUNAR_ERASABLE.PROG_ID]) {
      programs.push(erasable[CISLUNAR_ERASABLE.PROG_ID]);
    }
    alarm = Math.max(alarm, erasable[CISLUNAR_ERASABLE.LAST_ALARM]);
    if (reentry.peakGLoad > 1.5) {
      highestAfterDiveM = Math.max(highestAfterDiveM, reentry.earthAltitudeM);
    }
    if (Math.abs(reentry.bankAngleDeg) > 30 && !reentry.drogueDeployed) {
      if (lastBankDeg * reentry.bankAngleDeg < 0) reversals++;
      lastBankDeg = reentry.bankAngleDeg;
    }
  }
  const { reentry, state } = result;
  return {
    missM: reentry.rangeToHornetM,
    /** Splashdown east and north of the ship (m). */
    splashEnuM: state.positionEnuM,
    splashedDown: reentry.splashedDown,
    peakG: reentry.peakGLoad,
    splashSpeedMps: reentry.splashdownSpeedMps ?? 0,
    propellantKg: CM_REENTRY_SPEC.cmRcsPropellantKg - reentry.cmRcsPropellantKg,
    programs,
    alarm,
    jetTicks,
    highestAfterDiveM,
    reversals,
  };
}
