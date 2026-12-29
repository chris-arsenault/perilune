/**
 * The Command Module Computer (`COLOSSUS-249`) from parking orbit on: `P15`, `P20`, `P00`, the
 * keyed burns and the entry programs.
 *
 * It is the computer that flew the launch. A flight from the pad carries it across with
 * `takeOver`, which writes nothing. `loadCheckpoint` starts it part-way for jump-in presets, and
 * `resetWithReturnUplink` for the return leg. Everything else here only reads its memory.
 */

import { fromAgc15, toAgc15, type AgcCpu } from "../agc";
import {
  AgcChannelIds,
  DEG_TO_RAD,
  ZERO_VEC3,
  type AgcWaitlistEntry,
  type CislunarScenarioPreset,
  type CislunarTelemetry,
  type FlightComputerId,
  type GuidancePhase,
  type KlumppState,
  type ManeuverPad,
  type Mat3,
  type ReentryTelemetry,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  buildColossusCislunarRom,
  cduWordToRad,
  CISLUNAR_CH12_BITS,
  CISLUNAR_CH13_BITS,
  CISLUNAR_CH14_BITS,
  CISLUNAR_DAP_LAW,
  CISLUNAR_ERASABLE,
  CISLUNAR_EXEC_LIMITS,
  CISLUNAR_IDLE_LOOP_MCT,
  CISLUNAR_SCALES,
  CISLUNAR_SUBPHASE,
  cislunarMpsToPipaPulsesDP,
  cislunarPipaPulsesDPToMps,
  radToCduWord,
} from "../fsw";
import {
  clamp,
  cmcGimbalAnglesToAttitude,
  computeCislunarCmcGimbalAngles,
  quatRotateVec,
  vecScale,
  type CislunarActuatorCommand,
} from "../physics";
import {
  AgcDapRecorder,
  AgcExecutiveMonitor,
  readAgcWaitlist,
  type AgcWaitlistTimerSpec,
} from "./agcDownlinkBase";
import type { CockpitSwitches } from "./agcInterfaceBase";
import { CislunarVehicleInterface } from "./cislunarInterface";
import { BaseAgcHarness, type ComputerProgramState } from "./computerHarness";

const CISLUNAR_WAITLIST_TIMERS: readonly AgcWaitlistTimerSpec[] = [
  {
    counter: "time5",
    id: "cdap-t5",
    routine: "CDAP",
    label: "CDAP_ENTRY",
    fallbackAddress: 0o4010,
    priority: 30,
  },
  {
    counter: "time3",
    id: "cservicer-t3",
    routine: "CNAVINT",
    label: "CNAVINT_ENTRY",
    fallbackAddress: 0o4014,
    priority: 20,
  },
  {
    counter: "time4",
    id: "dsky-t4",
    routine: "DSKYMON",
    label: "DSKYMON_ENTRY",
    fallbackAddress: 0o4020,
    priority: 10,
  },
];

/** Map onboard `COLOSSUS-249` subphase code to universal `GuidancePhase`. */
export function cislunarSubphaseToPhase(subphase: number): GuidancePhase {
  switch (subphase) {
    case CISLUNAR_SUBPHASE.TLI_PRE:
    case CISLUNAR_SUBPHASE.TLI_BURN:
    case CISLUNAR_SUBPHASE.TLI_DONE:
      return "TLI_BURN";
    case CISLUNAR_SUBPHASE.TDE:
      return "TDE_DOCKING";
    case CISLUNAR_SUBPHASE.COAST:
      return "TRANSLUNAR_COAST";
    case CISLUNAR_SUBPHASE.LUNAR_ORBIT:
      return "LUNAR_ORBIT";
    case CISLUNAR_SUBPHASE.ENTRY_PREP:
      return "TRANSEARTH_COAST";
    case CISLUNAR_SUBPHASE.SM_SEP:
      return "SM_JETTISON";
    case CISLUNAR_SUBPHASE.ENTRY_INIT:
      return "ENTRY_INTERFACE";
    case CISLUNAR_SUBPHASE.ENTRY_POST05G:
      return "ENTRY_PLASMA";
    case CISLUNAR_SUBPHASE.ENTRY_FINAL:
      return "MAIN_CHUTES";
    case CISLUNAR_SUBPHASE.EXT_DV:
    case CISLUNAR_SUBPHASE.EXT_SLEW:
    case CISLUNAR_SUBPHASE.EXT_BURN:
      return "MCC_BURN";
    default:
      return "TRANSLUNAR_COAST";
  }
}

/** One-time boot/handoff uplink options for Stage 5 Return & Reentry (`COLOSSUS-249`). */
export interface ReturnUplinkOptions {
  readonly progId?: number;
  readonly subphase?: number;
  readonly dispVerb?: number;
  readonly dispNoun?: number;
  readonly countdownSec?: number;
  readonly isAtmosphericEntry?: boolean;
  readonly cislunar?: CislunarTelemetry;
}

/** What a checkpoint finds in the computer besides the program. */
export interface CislunarCheckpointOptions {
  /** The injection PAD, already keyed in. */
  readonly tliPad?: ManeuverPad;
  /** Idling in lunar orbit, whatever the preset. */
  readonly inLunarOrbit?: boolean;
}

/** Key a PAD's ignition time, attitude and velocity into the cells `V25` would fill. */
function enterPad(cpu: AgcCpu, pad: ManeuverPad): void {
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

const CHECKPOINT_PROGRAMS: Readonly<
  Record<CislunarScenarioPreset, readonly [prog: number, subphase: number, noun: number]>
> = {
  TLI_FULL: [15, CISLUNAR_SUBPHASE.TLI_PRE, 40],
  TLI_BURN: [15, CISLUNAR_SUBPHASE.TLI_BURN, 40],
  TDE_DOCKING: [20, CISLUNAR_SUBPHASE.TDE, 65],
  TRANSLUNAR_COAST: [0, CISLUNAR_SUBPHASE.COAST, 65],
  LOI_BURN: [0, CISLUNAR_SUBPHASE.COAST, 65],
};

/** Put the program, keyed data and attitude hold of a checkpoint into the computer. */
function enterCheckpoint(
  cpu: AgcCpu,
  preset: CislunarScenarioPreset,
  vehicle: VehicleState6Dof,
  platform: Mat3,
  { tliPad, inLunarOrbit }: CislunarCheckpointOptions
): void {
  const e = cpu.memory.erasable;
  const [progId, subphase, noun] = CHECKPOINT_PROGRAMS[preset];
  const burning = preset === "TLI_BURN";
  const ptc = preset === "TRANSLUNAR_COAST" && !inLunarOrbit;
  e[CISLUNAR_ERASABLE.PROG_ID] = toAgc15(inLunarOrbit ? 0 : progId);
  e[CISLUNAR_ERASABLE.SUBPHASE] = toAgc15(inLunarOrbit ? CISLUNAR_SUBPHASE.LUNAR_ORBIT : subphase);
  if (tliPad && progId === 15) {
    enterPad(cpu, tliPad);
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

/** The Command Module Computer from parking orbit on. */
export class CislunarComputerHarness extends BaseAgcHarness<
  VehicleState6Dof,
  CislunarActuatorCommand,
  KlumppState,
  CislunarVehicleInterface,
  CislunarTelemetry,
  CislunarTelemetry
> {
  public readonly computerId: FlightComputerId = "CMC_COLOSSUS";

  constructor() {
    super(
      buildColossusCislunarRom(),
      (cpu) => new CislunarVehicleInterface(cpu),
      new AgcDapRecorder({
        axes: {
          pitch: {
            errAddr: CISLUNAR_ERASABLE.DAP_ERR_Y,
            rateAddr: CISLUNAR_ERASABLE.DAP_RATE_Y,
            fireAddr: CISLUNAR_ERASABLE.DAP_FIRE_Y,
          },
          yaw: {
            errAddr: CISLUNAR_ERASABLE.DAP_ERR_X,
            rateAddr: CISLUNAR_ERASABLE.DAP_RATE_X,
            fireAddr: CISLUNAR_ERASABLE.DAP_FIRE_X,
          },
          roll: {
            errAddr: CISLUNAR_ERASABLE.DAP_ERR_Z,
            rateAddr: CISLUNAR_ERASABLE.DAP_RATE_Z,
            fireAddr: CISLUNAR_ERASABLE.DAP_FIRE_Z,
          },
        },
        cduLsbPerDeg: CISLUNAR_SCALES.CDU_LSB_PER_DEG,
        rateLsbPerDps: CISLUNAR_SCALES.CDU_RATE_TICK_LSB_PER_DPS,
        firingThreshold: 2,
        switchLinearSec: CISLUNAR_DAP_LAW.SWITCH_LINEAR_SEC,
        switchQuadSec2PerDeg: CISLUNAR_DAP_LAW.SWITCH_QUAD_SEC2_PER_DEG,
        limits: {
          kind: "static",
          deadbandDeg: CISLUNAR_DAP_LAW.DEADBAND_DEG,
          rateLimitDegPerSec: CISLUNAR_DAP_LAW.RATE_LIMIT_DPS,
        },
      }),
      new AgcExecutiveMonitor({
        idleCntAddr: CISLUNAR_ERASABLE.IDLE_CNT,
        coreSetsAddr: CISLUNAR_ERASABLE.CORE_SETS,
        vacUsedAddr: CISLUNAR_ERASABLE.VAC_USED,
        idleLoopMct: CISLUNAR_IDLE_LOOP_MCT,
        limits: CISLUNAR_EXEC_LIMITS,
      })
    );
  }

  /** Jump-in checkpoint from parking orbit on. A flight from the pad never calls this. */
  public loadCheckpoint(
    preset: CislunarScenarioPreset,
    vehicle: VehicleState6Dof,
    cislunar: CislunarTelemetry,
    options: CislunarCheckpointOptions = {}
  ): ComputerProgramState {
    this.latchedRestartCount = 0;
    this.cpu.loadRom(this.rom);
    enterCheckpoint(this.cpu, preset, vehicle, this.io.readPlatform(), options);
    this.cpu.runClockOnly(vehicle.missionTimeSec); // Set the mission clock
    this.io.pushSensors(vehicle, ZERO_VEC3, cislunar);
    this.cpu.advanceMcts(2_000); // Execute GOJAM + full initial DSKYMON + RELINT into EXEC_START
    this.resetTelemetryMonitors();
    return this.readProgramState();
  }

  /** Carry on with the computer, and the cockpit, that flew the launch. */
  public takeOver(switches: CockpitSwitches): void {
    this.switches = switches;
    this.latchedRestartCount = this.readProgramState().restartCount;
    this.resetTelemetryMonitors();
  }

  /** Set how the platform is aligned, before a new flight. */
  public resetPlatform(platform: Mat3): void {
    this.io.resetPlatform(platform);
  }

  /** The CMC is rolling the ship for thermal control. */
  public isRollingForPtc(): boolean {
    return this.cpu.memory.erasable[CISLUNAR_ERASABLE.PTC_FLG] !== 0;
  }

  /** Alignment of the CMC's platform (REF -> ECI), as downlinked telemetry. */
  public readPlatform(): Mat3 {
    return this.io.readPlatform();
  }

  /** The CMC is torquing its platform to a new alignment. */
  public isTorquingPlatform(): boolean {
    const e = this.cpu.memory.erasable;
    return e[CISLUNAR_ERASABLE.GY_REQ] !== 0 || e[CISLUNAR_ERASABLE.GY_STEP] !== 0;
  }

  /** Velocity change the CMC has counted in the current or latest burn (m/s). */
  public readAccumulatedDeltaVMps(): number {
    const e = this.cpu.memory.erasable;
    return cislunarPipaPulsesDPToMps(
      fromAgc15(e[CISLUNAR_ERASABLE.DV_HI]),
      fromAgc15(e[CISLUNAR_ERASABLE.DV_LO])
    );
  }

  /** Keep the mission clock counting through a coast too long to run instructions for. */
  public runClockOnly(seconds: number): void {
    this.cpu.runClockOnly(seconds);
  }

  public readActuators(): CislunarActuatorCommand {
    const cmd = this.io.readActuators();
    const e = this.cpu.memory.erasable;
    const vgoMps = cislunarPipaPulsesDPToMps(
      fromAgc15(e[CISLUNAR_ERASABLE.VG_HI]),
      fromAgc15(e[CISLUNAR_ERASABLE.VG_LO])
    );
    return { ...cmd, vgoMps };
  }

  public pushSensors(
    vehicle: VehicleState6Dof,
    pipaDeltaPulses: Vec3,
    cislunar: CislunarTelemetry
  ): void {
    this.io.pushSensors(vehicle, pipaDeltaPulses, cislunar);
  }

  public pushDiscretes(): void {
    this.io.pushDiscretes();
  }

  public readProgramState(): ComputerProgramState {
    const e = this.cpu.memory.erasable;
    const progId = fromAgc15(e[CISLUNAR_ERASABLE.PROG_ID]);
    const subphase = clamp(fromAgc15(e[CISLUNAR_ERASABLE.SUBPHASE]), 0, CISLUNAR_SUBPHASE.EXT_BURN);
    const alarm = e[CISLUNAR_ERASABLE.LAST_ALARM] & 0o77777;
    return {
      progId,
      phase: progId === 11 ? "EARTH_ORBIT" : cislunarSubphaseToPhase(subphase),
      alarmCode: alarm !== 0 ? alarm : null,
      restartCount: Math.max(0, fromAgc15(e[CISLUNAR_ERASABLE.RESTART_CNT])),
    };
  }

  /**
   * One-time CMC boot/handoff uplink for Stage 5 TEI, Transearth Coast & Atmospheric Entry.
   * Never called mid-flight; all subsequent updates occur strictly over hardware counters & channels.
   */
  public resetWithReturnUplink(
    vehicle: VehicleState6Dof,
    initialDeltaPulses: Vec3,
    reentry: ReentryTelemetry,
    options?: ReturnUplinkOptions
  ): ComputerProgramState {
    const isEntry = options?.isAtmosphericEntry === true;
    const progId = options?.progId ?? 0;
    const subphase = options?.subphase ?? CISLUNAR_SUBPHASE.LUNAR_ORBIT;
    const dispVerb = options?.dispVerb ?? 16;
    const dispNoun = options?.dispNoun ?? (isEntry ? 64 : 40);
    const countdownSec = Math.round(clamp(options?.countdownSec ?? 0, 0, 16_383));

    this.latchedRestartCount = 0;
    this.cpu.loadRom(this.rom);

    const e = this.cpu.memory.erasable;
    e[CISLUNAR_ERASABLE.VG_HI] = 0;
    e[CISLUNAR_ERASABLE.VG_LO] = 0;
    e[CISLUNAR_ERASABLE.DV_HI] = toAgc15(0);
    e[CISLUNAR_ERASABLE.DV_LO] = toAgc15(0);
    e[CISLUNAR_ERASABLE.VG_MPS] = 0;
    e[CISLUNAR_ERASABLE.DV_MPS] = toAgc15(0);

    e[CISLUNAR_ERASABLE.PROG_ID] = toAgc15(progId);
    e[CISLUNAR_ERASABLE.SUBPHASE] = toAgc15(subphase);
    e[CISLUNAR_ERASABLE.PHASE_TICKS] = toAgc15(0);
    e[CISLUNAR_ERASABLE.TGO_SEC] = toAgc15(countdownSec);
    e[CISLUNAR_ERASABLE.ENG_ID] = toAgc15(0);
    e[CISLUNAR_ERASABLE.ENG_IGN_FLG] = toAgc15(0);
    e[CISLUNAR_ERASABLE.ENG_THROT] = toAgc15(0);
    e[CISLUNAR_ERASABLE.PTC_FLG] = toAgc15(0);
    e[CISLUNAR_ERASABLE.PYRO_CH14] = 0;
    e[CISLUNAR_ERASABLE.TRANS_CMD] = toAgc15(0);

    const cduAngles = isEntry
      ? vehicle.imu.gimbalAnglesRad
      : computeCislunarCmcGimbalAngles(vehicle.attitude, this.io.readPlatform()).gimbalAnglesRad;
    const cx = radToCduWord(cduAngles[0]);
    const cy = radToCduWord(cduAngles[1]);
    const cz = radToCduWord(cduAngles[2]);
    e[CISLUNAR_ERASABLE.CDUX_CMD] = cx;
    e[CISLUNAR_ERASABLE.CDUY_CMD] = cy;
    e[CISLUNAR_ERASABLE.CDUZ_CMD] = cz;
    e[CISLUNAR_ERASABLE.CDUX_PREV] = cx;
    e[CISLUNAR_ERASABLE.CDUY_PREV] = cy;
    e[CISLUNAR_ERASABLE.CDUZ_PREV] = cz;
    e[CISLUNAR_ERASABLE.DAP_INIT_OK] = toAgc15(1);

    const gTenths = Math.round(clamp(reentry.gLoad * 10, 0, 16_383));
    const speedWord = Math.round(clamp(Math.max(0, reentry.earthSpeedMps), 0, 16_383));
    const rangeKm = Math.round(clamp(Math.max(0, reentry.rangeToHornetM) / 1_000, 0, 16_383));
    const altWord = isEntry
      ? Math.round(clamp(Math.max(0, reentry.earthAltitudeM) / 100, 0, 16_383))
      : Math.round(clamp(Math.max(0, reentry.earthAltitudeM) / 1_000, 0, 16_383));

    e[CISLUNAR_ERASABLE.SENS_OPTY] = toAgc15(gTenths);
    e[CISLUNAR_ERASABLE.SENS_ALT_KM] = toAgc15(altWord);
    e[CISLUNAR_ERASABLE.SENS_VEL_MPS] = toAgc15(speedWord);
    e[CISLUNAR_ERASABLE.SENS_MOON_100K] = toAgc15(rangeKm);
    e[CISLUNAR_ERASABLE.SENS_TLOI_SEC] = toAgc15(countdownSec);

    e[CISLUNAR_ERASABLE.DISP_VERB] = toAgc15(dispVerb);
    e[CISLUNAR_ERASABLE.DISP_NOUN] = toAgc15(dispNoun);
    e[CISLUNAR_ERASABLE.DSKY_VERB] = toAgc15(dispVerb);
    e[CISLUNAR_ERASABLE.DSKY_NOUN] = toAgc15(dispNoun);
    if (dispNoun === 64) {
      e[CISLUNAR_ERASABLE.DSKY_R1] = toAgc15(gTenths);
      e[CISLUNAR_ERASABLE.DSKY_R2] = toAgc15(speedWord);
      e[CISLUNAR_ERASABLE.DSKY_R3] = toAgc15(rangeKm);
    } else if (dispNoun === 67) {
      e[CISLUNAR_ERASABLE.DSKY_R1] = toAgc15(rangeKm);
      e[CISLUNAR_ERASABLE.DSKY_R2] = toAgc15(altWord);
      e[CISLUNAR_ERASABLE.DSKY_R3] = toAgc15(speedWord);
    } else if (dispNoun === 62) {
      e[CISLUNAR_ERASABLE.DSKY_R1] = toAgc15(speedWord);
      e[CISLUNAR_ERASABLE.DSKY_R2] = toAgc15(altWord);
      e[CISLUNAR_ERASABLE.DSKY_R3] = toAgc15(rangeKm);
    } else {
      e[CISLUNAR_ERASABLE.DSKY_R1] = toAgc15(countdownSec);
      e[CISLUNAR_ERASABLE.DSKY_R2] = 0;
      e[CISLUNAR_ERASABLE.DSKY_R3] = toAgc15(0);
    }

    this.cpu.setExternalChannel(AgcChannelIds.CHAN_GIMBAL_CMD, 0);
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_CTRL, 0);
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_DPS_THROTTLE, 0);

    this.cpu.runClockOnly(vehicle.missionTimeSec); // Set the mission clock
    this.io.pushReentrySensors(vehicle, initialDeltaPulses, reentry, {
      cislunar: options?.cislunar,
      countdownSec,
      isAtmosphericEntry: isEntry,
    });
    this.cpu.advanceMcts(2_000);
    this.resetTelemetryMonitors();
    return this.readProgramState();
  }

  public pushReentrySensors(
    vehicle: VehicleState6Dof,
    pipaDeltaPulses: Vec3,
    reentry: ReentryTelemetry,
    options?: {
      readonly cislunar?: CislunarTelemetry;
      readonly countdownSec?: number | null;
      readonly isAtmosphericEntry?: boolean;
    }
  ): void {
    this.io.pushReentrySensors(vehicle, pipaDeltaPulses, reentry, options);
  }

  public readReturnGuidance(
    vehicle: VehicleState6Dof,
    reentry: ReentryTelemetry,
    cislunar?: CislunarTelemetry
  ): KlumppState {
    if (cislunar) {
      return this.readGuidance(vehicle, cislunar);
    }
    const e = this.cpu.memory.erasable;
    const program = fromAgc15(e[CISLUNAR_ERASABLE.PROG_ID]);
    const tgoSec = Math.max(0, fromAgc15(e[CISLUNAR_ERASABLE.TGO_SEC]));
    const rawBankErrDeg = reentry.commandedBankAngleDeg - reentry.bankAngleDeg;
    const bankErrDeg = ((((rawBankErrDeg + 180) % 360) + 360) % 360) - 180;
    return {
      program,
      tgoSec,
      targetPosEnuM: ZERO_VEC3,
      targetVelEnuMps: ZERO_VEC3,
      commandedAccelEnuMps2: ZERO_VEC3,
      commandedThrustEnuN: ZERO_VEC3,
      commandedAttitude: vehicle.attitude,
      commandedThrottle: 0,
      lpdAngleDeg: 0,
      lpdTargetEnuM: ZERO_VEC3,
      redesignationOffsetEnuM: [0, 0],
      attitudeErrorDeg: [bankErrDeg, 0, 0],
    };
  }

  public readGuidance(vehicle: VehicleState6Dof, cislunar: CislunarTelemetry): KlumppState {
    const e = this.cpu.memory.erasable;
    const program = fromAgc15(e[CISLUNAR_ERASABLE.PROG_ID]);
    const tgoSec = Math.max(0, fromAgc15(e[CISLUNAR_ERASABLE.TGO_SEC]));

    const cmdOx = cduWordToRad(e[CISLUNAR_ERASABLE.CDUX_CMD]);
    const cmdIy = cduWordToRad(e[CISLUNAR_ERASABLE.CDUY_CMD]);
    const cmdMz = cduWordToRad(e[CISLUNAR_ERASABLE.CDUZ_CMD]);
    const commandedAttitude = cmcGimbalAnglesToAttitude(
      [cmdOx, cmdIy, cmdMz],
      this.io.readPlatform()
    );

    // The SPS has no thrust setting: it is on or off
    const spsLit =
      e[CISLUNAR_ERASABLE.ENG_ID] === 2 && fromAgc15(e[CISLUNAR_ERASABLE.ENG_IGN_FLG]) !== 0;
    const commandedThrottle = spsLit
      ? 1
      : clamp(fromAgc15(e[CISLUNAR_ERASABLE.ENG_THROT]) / CISLUNAR_SCALES.THROT_MAX_INT, 0, 1);
    const thrustDirEci = quatRotateVec(commandedAttitude, [0, 0, 1]);
    const commandedThrustEnuN = vecScale(thrustDirEci, cislunar.engineThrustN);
    const invMass = 1 / Math.max(vehicle.mass.totalMassKg, 1);
    const commandedAccelEnuMps2 = vecScale(commandedThrustEnuN, invMass);

    const rollErrDeg = fromAgc15(e[CISLUNAR_ERASABLE.DAP_ERR_Z]) / CISLUNAR_SCALES.CDU_LSB_PER_DEG;
    const pitchErrDeg = fromAgc15(e[CISLUNAR_ERASABLE.DAP_ERR_Y]) / CISLUNAR_SCALES.CDU_LSB_PER_DEG;
    const yawErrDeg = fromAgc15(e[CISLUNAR_ERASABLE.DAP_ERR_X]) / CISLUNAR_SCALES.CDU_LSB_PER_DEG;

    return {
      program,
      tgoSec,
      targetPosEnuM: cislunar.moonPositionEciM,
      targetVelEnuMps: cislunar.moonVelocityEciMps,
      commandedAccelEnuMps2,
      commandedThrustEnuN,
      commandedAttitude,
      commandedThrottle,
      lpdAngleDeg: 0,
      lpdTargetEnuM: cislunar.moonPositionEciM,
      redesignationOffsetEnuM: [0, 0],
      attitudeErrorDeg: [rollErrDeg, pitchErrDeg, yawErrDeg],
    };
  }

  public readWaitlist(): AgcWaitlistEntry[] {
    return readAgcWaitlist(this.cpu, this.rom, CISLUNAR_WAITLIST_TIMERS);
  }

  /** Whether P15 has an ignition time and a velocity to gain. */
  public hasInjectionLoaded(): boolean {
    const e = this.cpu.memory.erasable;
    return e[CISLUNAR_ERASABLE.HAVE_TIG] !== 0 && e[CISLUNAR_ERASABLE.HAVE_VG] !== 0;
  }

  /** Read-only diagnostic view of the AGC's onboard cislunar burn & sequencer state. */
  public readCislunarGuidanceDebug(): {
    readonly progId: number;
    readonly subphase: number;
    readonly vgoMps: number;
    readonly dvAccumMps: number;
    readonly tgoSec: number;
    readonly engineId: number;
    readonly engineIgnited: boolean;
  } {
    const e = this.cpu.memory.erasable;
    return {
      progId: fromAgc15(e[CISLUNAR_ERASABLE.PROG_ID]),
      subphase: fromAgc15(e[CISLUNAR_ERASABLE.SUBPHASE]),
      vgoMps: cislunarPipaPulsesDPToMps(
        fromAgc15(e[CISLUNAR_ERASABLE.VG_HI]),
        fromAgc15(e[CISLUNAR_ERASABLE.VG_LO])
      ),
      dvAccumMps: cislunarPipaPulsesDPToMps(
        fromAgc15(e[CISLUNAR_ERASABLE.DV_HI]),
        fromAgc15(e[CISLUNAR_ERASABLE.DV_LO])
      ),
      tgoSec: fromAgc15(e[CISLUNAR_ERASABLE.TGO_SEC]),
      engineId: fromAgc15(e[CISLUNAR_ERASABLE.ENG_ID]),
      engineIgnited: fromAgc15(e[CISLUNAR_ERASABLE.ENG_IGN_FLG]) !== 0,
    };
  }
}
