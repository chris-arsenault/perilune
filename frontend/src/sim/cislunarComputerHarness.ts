/**
 * Block II Command Module Computer (CMC) harness for the Apollo 11 Cislunar & LOI stage
 * (`COLOSSUS-249-CISLUNAR`: Programs `P15` TLI, `P20` TD&E Docking, `P00` Translunar Coast
 * & PTC Roll Monitor, and `P40` SPS LOI-1 Retrograde Capture).
 *
 * Strict Hardware Boundary:
 * - Pre-flight ground uplink writes initial erasable state ONCE inside `resetWithUplink(...)`.
 * - Mid-flight, ZERO writes to `cpu.memory.erasable` ever occur.
 * - All downlink readers are strictly read-only telemetry decoders.
 */

import { fromAgc15, toAgc15, type AgcCpu } from "../agc";
import {
  AGC_MCT_SEC,
  AgcChannelIds,
  DEG_TO_RAD,
  RAD_TO_DEG,
  ZERO_VEC3,
  type AgcWaitlistEntry,
  type CislunarScenarioPreset,
  type CislunarTelemetry,
  type CmcStateUplink,
  type EntryPad,
  type FlightComputerId,
  type GuidancePhase,
  type ImuState,
  type KlumppState,
  type Mat3,
  type ReentryTelemetry,
  type SimScenarioPreset,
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
  encodeStateUplink,
  ENTRY_ERASABLE,
  radToCduWord,
} from "../fsw";
import {
  cduAnglesToQuat,
  clamp,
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
import { CislunarVehicleInterface, computeCislunarTargetPitchRad } from "./cislunarInterface";
import { BaseAgcHarness, type ComputerProgramState } from "./computerHarness";

/**
 * Calibrated closed-loop TLI finite-burn PIPA VG budget (m/s) accounting for authentic
 * 6-DOF J-2 vernier tail-off and TVC steering gravity losses so autonomous `TLI_FULL`
 * arrives at ~115 km far-side lunar perilune (historical Apollo 11 ~3,159 m/s TLI budget).
 */
export const UPLINK_TLI_VG_MPS = 3_159.56;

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

/** Map onboard `COLOSSUS-249-CISLUNAR` subphase code to universal `GuidancePhase`. */
export function cislunarSubphaseToPhase(subphase: number): GuidancePhase {
  switch (subphase) {
    case CISLUNAR_SUBPHASE.TLI_PRE:
    case CISLUNAR_SUBPHASE.TLI_BURN:
      return "TLI_BURN";
    case CISLUNAR_SUBPHASE.TDE_SEP:
    case CISLUNAR_SUBPHASE.TDE_FLIP:
    case CISLUNAR_SUBPHASE.TDE_CLOSE:
    case CISLUNAR_SUBPHASE.TDE_EXTRACT:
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
    case CISLUNAR_SUBPHASE.ENTRY_LOFT:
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

/** Instructions run to start the program up, within the mission time it is started at. */
const RETURN_BOOT_MCTS = 2_000;

/** Optional uplink overrides when powering up CMC Cislunar FSW from a dynamic EPO handoff. */
export interface CislunarUplinkOptions {
  readonly tliVgMps?: number;
  readonly epoCoastHold?: boolean;
  readonly countdownOverrideSec?: number | null;
  readonly initialSubphaseOverride?: number;
}

/**
 * Initialize `COLOSSUS-249-CISLUNAR` erasable PAD / burn VG / program state ONCE at preset
 * load (authentic pre-flight ground uplink; never called mid-flight).
 */
export function uplinkCislunarInitialState(
  cpu: AgcCpu,
  preset: CislunarScenarioPreset,
  vehicle: VehicleState6Dof,
  cislunar: CislunarTelemetry,
  options?: CislunarUplinkOptions
): void {
  const e = cpu.memory.erasable;
  const tliVgMps = options?.tliVgMps ?? UPLINK_TLI_VG_MPS;

  // Uplink calibrated TLI burn VG budget in canonical DP PIPA pulse counts
  const [tliHi, tliLo] = cislunarMpsToPipaPulsesDP(tliVgMps);
  e[CISLUNAR_ERASABLE.TLI_VG_HI] = tliHi;
  e[CISLUNAR_ERASABLE.TLI_VG_LO] = tliLo;

  let progId = 15;
  let subphase: number = CISLUNAR_SUBPHASE.TLI_PRE;
  let engId = 0;
  let engIgn = 0;
  let engThrot = 0;
  let ptcFlg = 0;
  let ch14 = 0;
  let vgHi = tliHi;
  let vgLo = tliLo;
  let dispNoun = 40;
  let tgoSec = 10;

  switch (preset) {
    case "TLI_FULL":
      progId = 15;
      subphase = CISLUNAR_SUBPHASE.TLI_PRE;
      vgHi = tliHi;
      vgLo = tliLo;
      dispNoun = 40;
      tgoSec = 10;
      break;

    case "TLI_BURN":
      progId = 15;
      subphase = CISLUNAR_SUBPHASE.TLI_BURN;
      engId = 1; // J2_TLI
      engIgn = 1;
      engThrot = CISLUNAR_SCALES.THROT_MAX_INT;
      vgHi = tliHi;
      vgLo = tliLo;
      dispNoun = 40;
      tgoSec = 281;
      break;

    case "TDE_DOCKING":
      progId = 20;
      subphase = CISLUNAR_SUBPHASE.TDE_CLOSE;
      ch14 = CISLUNAR_CH14_BITS.DEPLOY_SLA_BIT;
      vgHi = 0;
      vgLo = 0;
      dispNoun = 81;
      tgoSec = 30;
      break;

    case "TRANSLUNAR_COAST":
      progId = 0;
      subphase = CISLUNAR_SUBPHASE.COAST;
      ptcFlg = 1;
      ch14 =
        CISLUNAR_CH14_BITS.DEPLOY_SLA_BIT |
        CISLUNAR_CH14_BITS.DOCK_LM_BIT |
        CISLUNAR_CH14_BITS.PTC_ROLL_BIT;
      vgHi = 0;
      vgLo = 0;
      dispNoun = 62;
      tgoSec = 16_383;
      break;

    case "LOI_BURN":
      progId = 0;
      subphase = CISLUNAR_SUBPHASE.COAST;
      ch14 = CISLUNAR_CH14_BITS.DEPLOY_SLA_BIT | CISLUNAR_CH14_BITS.DOCK_LM_BIT;
      vgHi = 0;
      vgLo = 0;
      dispNoun = 62;
      tgoSec = 16_383;
      break;
  }

  if (options?.initialSubphaseOverride !== undefined) {
    subphase = options.initialSubphaseOverride;
    if (subphase === CISLUNAR_SUBPHASE.LUNAR_ORBIT) {
      progId = 0;
      engId = 0;
      engIgn = 0;
      engThrot = 0;
      ptcFlg = 0;
      ch14 = CISLUNAR_CH14_BITS.DEPLOY_SLA_BIT | CISLUNAR_CH14_BITS.DOCK_LM_BIT;
      vgHi = 0;
      vgLo = 0;
      dispNoun = 62;
      tgoSec = 0;
    }
  }
  if (options?.countdownOverrideSec !== undefined && options.countdownOverrideSec !== null) {
    tgoSec = Math.round(clamp(options.countdownOverrideSec, 0, 16_383));
  }

  e[CISLUNAR_ERASABLE.PROG_ID] = toAgc15(progId);
  e[CISLUNAR_ERASABLE.SUBPHASE] = toAgc15(subphase);
  e[CISLUNAR_ERASABLE.PHASE_TICKS] = toAgc15(0);
  e[CISLUNAR_ERASABLE.TGO_SEC] = toAgc15(tgoSec);
  e[CISLUNAR_ERASABLE.ENG_ID] = toAgc15(engId);
  e[CISLUNAR_ERASABLE.ENG_IGN_FLG] = toAgc15(engIgn);
  e[CISLUNAR_ERASABLE.ENG_THROT] = toAgc15(engThrot);
  e[CISLUNAR_ERASABLE.PTC_FLG] = toAgc15(ptcFlg);
  e[CISLUNAR_ERASABLE.PYRO_CH14] = ch14 & 0o77777;
  e[CISLUNAR_ERASABLE.TRANS_CMD] = toAgc15(0);

  e[CISLUNAR_ERASABLE.VG_HI] = vgHi;
  e[CISLUNAR_ERASABLE.VG_LO] = vgLo;
  e[CISLUNAR_ERASABLE.DV_HI] = toAgc15(0);
  e[CISLUNAR_ERASABLE.DV_LO] = toAgc15(0);
  const vgMps = Math.round(cislunarPipaPulsesDPToMps(fromAgc15(vgHi), fromAgc15(vgLo)));
  e[CISLUNAR_ERASABLE.VG_MPS] = toAgc15(clamp(vgMps, 0, 16_383));
  e[CISLUNAR_ERASABLE.DV_MPS] = toAgc15(0);

  // Align initial DAP attitude commands to initial vehicle attitude (zero initial transient)
  const { gimbalAnglesRad } = computeCislunarCmcGimbalAngles(vehicle.attitude);
  const cx = radToCduWord(gimbalAnglesRad[0]);
  const cy = radToCduWord(gimbalAnglesRad[1]);
  const cz = radToCduWord(gimbalAnglesRad[2]);
  e[CISLUNAR_ERASABLE.CDUX_CMD] = cx;
  e[CISLUNAR_ERASABLE.CDUY_CMD] = cy;
  e[CISLUNAR_ERASABLE.CDUZ_CMD] = cz;
  e[CISLUNAR_ERASABLE.CDUX_PREV] = cx;
  e[CISLUNAR_ERASABLE.CDUY_PREV] = cy;
  e[CISLUNAR_ERASABLE.CDUZ_PREV] = cz;
  e[CISLUNAR_ERASABLE.TDE_REF_PITCH] = cy;
  e[CISLUNAR_ERASABLE.DAP_INIT_OK] = toAgc15(1);

  // Pre-seed optical/sensor mirrors for initial DSKY display before first T3RUPT
  const targetPitch = computeCislunarTargetPitchRad(vehicle, cislunar);
  e[CISLUNAR_ERASABLE.SENS_OPTX] = radToCduWord(targetPitch);
  e[CISLUNAR_ERASABLE.SENS_OPTY] = toAgc15(
    Math.round(clamp(cislunar.dockingRangeM / CISLUNAR_SCALES.DOCK_RANGE_LSB_M, 0, 16_383))
  );
  e[CISLUNAR_ERASABLE.SENS_ALT_KM] = toAgc15(
    Math.round(clamp(vehicle.altitudeM / CISLUNAR_SCALES.ALT_LSB_M, 0, 16_383))
  );
  const domVel = Math.round(
    clamp(
      cislunar.dominantBody === "MOON" ? cislunar.moonRelativeSpeedMps : cislunar.earthSpeedMps,
      0,
      16_383
    )
  );
  e[CISLUNAR_ERASABLE.SENS_VEL_MPS] = toAgc15(domVel);
  const moonRange100k = Math.round(
    clamp(cislunar.moonDistanceM / CISLUNAR_SCALES.MOON_RANGE_LSB_M, 0, 16_383)
  );
  e[CISLUNAR_ERASABLE.SENS_MOON_100K] = toAgc15(moonRange100k);
  e[CISLUNAR_ERASABLE.SENS_TLOI_SEC] = toAgc15(tgoSec);

  // DSKY defaults: VERB 06, NOUN 40/62/81
  e[CISLUNAR_ERASABLE.DISP_VERB] = toAgc15(6);
  e[CISLUNAR_ERASABLE.DISP_NOUN] = toAgc15(dispNoun);
  e[CISLUNAR_ERASABLE.DSKY_VERB] = toAgc15(6);
  e[CISLUNAR_ERASABLE.DSKY_NOUN] = toAgc15(dispNoun);
  if (dispNoun === 62) {
    e[CISLUNAR_ERASABLE.DSKY_R1] = toAgc15(domVel);
    e[CISLUNAR_ERASABLE.DSKY_R2] = e[CISLUNAR_ERASABLE.SENS_ALT_KM];
    e[CISLUNAR_ERASABLE.DSKY_R3] = toAgc15(moonRange100k);
  } else if (dispNoun === 81) {
    e[CISLUNAR_ERASABLE.DSKY_R1] = toAgc15(clamp(vgMps, 0, 16_383));
    e[CISLUNAR_ERASABLE.DSKY_R2] = toAgc15(0);
    e[CISLUNAR_ERASABLE.DSKY_R3] = e[CISLUNAR_ERASABLE.SENS_OPTY];
  } else {
    e[CISLUNAR_ERASABLE.DSKY_R1] = toAgc15(tgoSec);
    e[CISLUNAR_ERASABLE.DSKY_R2] = toAgc15(clamp(vgMps, 0, 16_383));
    e[CISLUNAR_ERASABLE.DSKY_R3] = toAgc15(0);
  }

  // Pre-seed output channels to match initial uplinked vehicle state
  let ch12 = (engId << CISLUNAR_CH12_BITS.ENG_SEL_SHIFT) & CISLUNAR_CH12_BITS.ENG_SEL_MASK;
  if (engIgn) ch12 |= CISLUNAR_CH12_BITS.ENG_IGN_BIT;
  if (ptcFlg) ch12 |= CISLUNAR_CH12_BITS.PTC_ACTIVE_BIT;
  const ch13 = (engThrot << CISLUNAR_CH13_BITS.THROT_SHIFT) & CISLUNAR_CH13_BITS.THROT_MASK;
  cpu.setExternalChannel(AgcChannelIds.CHAN_GIMBAL_CMD, ch12);
  cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_CTRL, ch13);
  cpu.setExternalChannel(AgcChannelIds.CHAN_DPS_THROTTLE, ch14);
}

/**
 * Block II Command Module Computer (CMC) harness executing clean-room
 * `COLOSSUS-249-CISLUNAR` for Apollo 11 TLI, TD&E, Translunar Coast & LOI-1.
 */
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

  public resetWithUplink(
    preset: SimScenarioPreset,
    vehicle: VehicleState6Dof,
    initialDeltaPulses: Vec3,
    cislunar: CislunarTelemetry,
    options?: CislunarUplinkOptions
  ): ComputerProgramState {
    this.latchedRestartCount = 0;
    this.cpu.loadRom(this.rom);
    uplinkCislunarInitialState(
      this.cpu,
      preset as CislunarScenarioPreset,
      vehicle,
      cislunar,
      options
    );
    this.cpu.runClockOnly(vehicle.missionTimeSec); // Set the mission clock
    this.io.pushSensors(
      vehicle,
      initialDeltaPulses,
      cislunar,
      false,
      options?.epoCoastHold ?? false,
      options?.countdownOverrideSec ?? null
    );
    this.cpu.advanceMcts(2_000); // Execute GOJAM + full initial DSKYMON + RELINT into EXEC_START
    this.resetTelemetryMonitors();
    return this.readProgramState();
  }

  /** Set the platform to its launch alignment, before a new flight. */
  public resetPlatform(): void {
    this.io.resetPlatform();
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

  /**
   * A burn somebody is working on, as downlinked: its PAD going into P30, or P40 flying it.
   * `tIgnSec` is the ignition time P40 has. P40 leaves by itself if it cannot light.
   */
  public readPendingBurn(): { readonly tIgnSec: number | null } | null {
    const e = this.cpu.memory.erasable;
    const subphase = e[CISLUNAR_ERASABLE.SUBPHASE];
    if (subphase === CISLUNAR_SUBPHASE.EXT_DV) return { tIgnSec: null };
    if (subphase !== CISLUNAR_SUBPHASE.EXT_SLEW && subphase !== CISLUNAR_SUBPHASE.EXT_BURN) {
      return null;
    }
    const hi = fromAgc15(e[CISLUNAR_ERASABLE.EXT_TIG_HI]);
    const lo = fromAgc15(e[CISLUNAR_ERASABLE.EXT_TIG_LO]);
    return { tIgnSec: (hi * 16_384 + lo) / 100 };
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
    cislunar: CislunarTelemetry,
    lvdcSeco2Discrete = false,
    epoCoastHoldDiscrete = false,
    countdownOverrideSec: number | null = null
  ): void {
    this.io.pushSensors(
      vehicle,
      pipaDeltaPulses,
      cislunar,
      lvdcSeco2Discrete,
      epoCoastHoldDiscrete,
      countdownOverrideSec
    );
  }

  public pushDiscretes(): void {
    this.io.pushDiscretes();
  }

  public readProgramState(): ComputerProgramState {
    const e = this.cpu.memory.erasable;
    const progId = fromAgc15(e[CISLUNAR_ERASABLE.PROG_ID]);
    const subphase = clamp(
      fromAgc15(e[CISLUNAR_ERASABLE.SUBPHASE]),
      0,
      CISLUNAR_SUBPHASE.ENTRY_LOFT
    );
    const alarm = e[CISLUNAR_ERASABLE.LAST_ALARM] & 0o77777;
    return {
      progId,
      phase: cislunarSubphaseToPhase(subphase),
      alarmCode: alarm !== 0 ? alarm : null,
      restartCount: Math.max(0, fromAgc15(e[CISLUNAR_ERASABLE.RESTART_CNT])),
    };
  }

  /**
   * Start the CMC in lunar orbit or on the way home. Used by presets and when Columbia is taken
   * up again after the rendezvous; from there on the same program runs to splashdown.
   */
  public resetWithReturnUplink(
    vehicle: VehicleState6Dof,
    cislunar: CislunarTelemetry,
    subphase: number,
    progId = 0
  ): ComputerProgramState {
    this.latchedRestartCount = 0;
    this.cpu.loadRom(this.rom);

    const e = this.cpu.memory.erasable;
    e[CISLUNAR_ERASABLE.PROG_ID] = toAgc15(progId);
    e[CISLUNAR_ERASABLE.SUBPHASE] = toAgc15(subphase);

    const cdu = computeCislunarCmcGimbalAngles(vehicle.attitude, this.io.readPlatform());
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

    this.cpu.setExternalChannel(AgcChannelIds.CHAN_GIMBAL_CMD, 0);
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_CTRL, 0);
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_DPS_THROTTLE, 0);

    this.cpu.runClockOnly(vehicle.missionTimeSec - RETURN_BOOT_MCTS * AGC_MCT_SEC);
    this.io.pushSensors(vehicle, ZERO_VEC3, cislunar);
    this.cpu.advanceMcts(RETURN_BOOT_MCTS);
    this.resetTelemetryMonitors();
    return this.readProgramState();
  }

  /**
   * Checkpoint presets only (`SM_JETTISON`, `ENTRY_INTERFACE`, `CHUTES_SPLASHDOWN`): write the
   * erasable memory the CMC would have by now had it flown here. The full mission never comes this
   * way. Navigation is not written: that arrives by `uplinkState`, as in flight.
   */
  public loadCheckpoint(checkpoint: {
    readonly vehicle: VehicleState6Dof;
    readonly cislunar: CislunarTelemetry;
    readonly platform: Mat3;
    readonly progId: 61 | 63 | 67;
    /** Separation gimbal angles, as keyed in from the PAD. */
    readonly keyedGimbalDeg?: EntryPad["gimbalDeg"];
  }): void {
    const { vehicle, cislunar, platform, progId, keyedGimbalDeg } = checkpoint;
    this.io.resetPlatform(platform);
    this.io.setModulesSeparated(progId !== 61);
    const subphase = {
      61: CISLUNAR_SUBPHASE.ENTRY_PREP,
      63: CISLUNAR_SUBPHASE.ENTRY_INIT,
      67: CISLUNAR_SUBPHASE.ENTRY_FINAL,
    }[progId];
    this.resetWithReturnUplink(vehicle, cislunar, subphase, progId);
    const e = this.cpu.memory.erasable;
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

  /** Mission Control's state vector goes into the uplink receiver. Returns the MCTs it took. */
  public uplinkState(uplink: CmcStateUplink): number {
    return this.io.uplink(encodeStateUplink(uplink));
  }

  public setModulesSeparated(separated: boolean): void {
    this.io.setModulesSeparated(separated);
  }

  public pushEntrySensors(imu: ImuState, pipaDeltaPulses: Vec3): void {
    this.io.pushEntrySensors(imu, pipaDeltaPulses);
  }

  public readEntryJets(): ReturnType<CislunarVehicleInterface["readEntryJets"]> {
    return this.io.readEntryJets();
  }

  /** The CMC has a state vector to steer the entry by, as downlinked telemetry. */
  public hasEntryState(): boolean {
    const e = this.cpu.memory.erasable;
    return e[ENTRY_ERASABLE.EN_STATE] !== 0 || e[ENTRY_ERASABLE.UL_READY] !== 0;
  }

  /** Bank angle the CMC is flying to (deg, right positive), as downlinked telemetry. */
  public readCommandedBankDeg(): number {
    const e = this.cpu.memory.erasable;
    if (e[ENTRY_ERASABLE.EN_AIM] === 0) return 0;
    const cosine = fromAgc15(e[ENTRY_ERASABLE.EN_COSB]) / 2 ** 13;
    const side = fromAgc15(e[ENTRY_ERASABLE.EN_SIDE]) < 0 ? -1 : 1;
    return side * Math.acos(clamp(cosine, -1, 1)) * RAD_TO_DEG;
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
    const commandedAttitude = cduAnglesToQuat([cmdOx, cmdIy, cmdMz], this.io.readPlatform());

    const commandedThrottle = clamp(
      fromAgc15(e[CISLUNAR_ERASABLE.ENG_THROT]) / CISLUNAR_SCALES.THROT_MAX_INT,
      0,
      1
    );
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
