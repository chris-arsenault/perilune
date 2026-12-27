/**
 * Closed-loop Apollo 11 Powered Descent simulation orchestrator (`MissionSimulation`).
 *
 * Strictly enforces the hardware boundary between the opcode-level Block II `AgcCpu`
 * executing `LUMINARY-099-PERILUNE` (`.agc` assembly) and the 6-DOF `LmPhysicsEngine`:
 * - Sensors -> AGC: PIPA velocity pulses (`PINC`/`MINC`), 15-bit CDU gimbal angles,
 *   4-beam Landing Radar (`RNRAD`, `CHAN_RADAR_DATA`, multiplexed `RADARVEL` via
 *   `CHAN_RADAR_CTRL` read strobe), discrete mode flags (`CHAN_MODE_FLAGS`), and ACA
 *   hand controller (`P_RHC`, `Q_RHC`, `R_RHC`).
 * - AGC -> Actuators: RCS jet channels (`CHAN_PYJETS 0o5`, `CHAN_ROLLJETS 0o6`),
 *   DPS throttle & ignition (`CHAN_DPS_THROTTLE 0o14`), DPS slow trim gimbal
 *   (`CHAN_GIMBAL_CMD 0o12`), and Landing Radar power/antenna (`CHAN_RADAR_CTRL 0o13`).
 *
 * Pure TypeScript with zero React or DOM dependencies — runs identically in Web Workers
 * and headless Vitest flight tests.
 */

import { AgcAddr, AgcCpu, fromAgc15, fromAgcDP, toAgc15 } from "../agc";
import {
  AGC_MCT_SEC,
  AgcChannelIds,
  DEG_TO_RAD,
  MOON_RADIUS,
  RAD_TO_DEG,
  type AgcRomImage,
  type AgcWaitlistEntry,
  type ControlMode,
  type DapAxisPhasePlane,
  type DapPhasePlaneState,
  type DapPhasePoint,
  type DskyKey,
  type GuidancePhase,
  type KlumppState,
  type LandingRadarState,
  type ManualControlInput,
  type MissionEvent,
  type ObservatorySnapshot,
  type PerturbationConfig,
  type Quat,
  type SimCommand,
  type SimPerfStats,
  type SimScenarioPreset,
  type TerrainPatchMeta,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  buildLuminaryRom,
  cduWordToRad,
  FSW_ERASABLE,
  FSW_SCALES,
  getActiveCrewCallout,
  HAND_CTRL_BITS,
  metersToAgcPosDP,
  MODE_FLAG_BITS,
  mpsToAgcVelDP,
  RADAR_CTRL_BITS,
  RADAR_DATA_BITS,
  radToCduWord,
} from "../fsw";
import {
  clamp,
  DEFAULT_PERTURBATIONS,
  DPS_GIMBAL_MAX_RAD,
  getLocalUpUnitEnu,
  getSurfaceEnuZ,
  getTerrainMeta,
  LmPhysicsEngine,
  quatFromBasisEnu,
  vecDistance,
  vecDot,
  type LmActuatorCommand,
} from "../physics";

export const FIXED_TICK_SEC = 0.025; // 40 Hz deterministic closed-loop tick (1/4 of 100 ms T5RUPT, 1x of 25 ms TIME6)

const MAX_PHASE_TRAIL = 60;
const MAX_HISTORY_POINTS = 400;
const MAX_MISSION_EVENTS = 80;
const PREDICTED_SAMPLES = 24;
const ROD_STEP_MPS = 0.3048; // ~1.0 ft/s per P66 ROD click (5 LSB in AGC 16 LSB/m/s = 0.3125 m/s)

const DEFAULT_MANUAL_INPUT: ManualControlInput = {
  pitchRateCmd: 0,
  rollRateCmd: 0,
  yawRateCmd: 0,
  rodDeltaMps: 0,
  lpdRedesignateDownrangeClicks: 0,
  lpdRedesignateCrossrangeClicks: 0,
  throttleOverride: null,
  engineStop: false,
};

/** Map AGC `PROG_ID` integer to `GuidancePhase` enum. */
function programToPhase(progId: number): GuidancePhase {
  switch (progId) {
    case 63:
      return "P63_BRAKING";
    case 64:
      return "P64_APPROACH";
    case 65:
      return "P65_AUTO_LAND";
    case 66:
      return "P66_TERMINAL";
    case 68:
      return "P68_LANDED";
    case 70:
    case 71:
      return "ABORT";
    default:
      return "P63_BRAKING";
  }
}

/** Map AGC `PROG_ID` integer to valid `KlumppState["program"]` union. */
function clampProgramId(progId: number): KlumppState["program"] {
  if (
    progId === 63 ||
    progId === 64 ||
    progId === 65 ||
    progId === 66 ||
    progId === 68 ||
    progId === 70 ||
    progId === 71
  ) {
    return progId;
  }
  return 63;
}

/** Convert REFSMMAT CDU gimbal angles `[outerX, innerY, middleZ]` (rad) to Body->ENU quaternion. */
function cduAnglesToQuatEnu(outerX: number, innerY: number, middleZ: number): Quat {
  const sx = Math.sin(outerX);
  const cx = Math.cos(outerX);
  const sy = Math.sin(innerY);
  const cy = Math.cos(innerY);
  const sz = Math.sin(middleZ);
  const cz = Math.cos(middleZ);

  // R_body_to_enu = diag(-1, -1, +1) * R_y(innerY) * R_z(middleZ) * R_x(outerX)
  const bx: Vec3 = [-cy * cz, -sz, -sy * cz];
  const by: Vec3 = [cy * sz * cx - sy * sx, -cz * cx, sy * sz * cx + cy * sx];
  const bz: Vec3 = [-cy * sz * sx - sy * cx, cz * sx, -sy * sz * sx + cy * cx];
  return quatFromBasisEnu(bx, by, bz);
}

/** Decode a 7-bit signed two's-complement integer (`0..127` -> `-64..+63`). */
function decodeSigned7(bits7: number): number {
  const v = bits7 & 0x7f;
  return v >= 64 ? v - 128 : v;
}

/**
 * Closed-loop Apollo 11 Powered Descent simulation engine combining the Block II
 * opcode-level `AgcCpu` (`LUMINARY-099-PERILUNE`) and 6-DOF `LmPhysicsEngine`.
 */
export class MissionSimulation {
  public readonly rom: AgcRomImage;
  public readonly cpu: AgcCpu;
  public readonly physics: LmPhysicsEngine;
  public readonly terrainMeta: TerrainPatchMeta;

  private preset: SimScenarioPreset = "PDI_FULL";
  private paused = false;
  private timeScale = 1;
  private autoTimeScale = true;
  private controlMode: ControlMode = "PGNS_AUTO";
  private manualInput: ManualControlInput = { ...DEFAULT_MANUAL_INPUT };

  private latestVehicle!: VehicleState6Dof;
  private latestRadar!: LandingRadarState;

  // Exact fixed-timestep and fractional MCT accumulators to keep CPU & physics deterministic
  private tickResidualSec = 0;
  private mctResidual = 0;

  // RR SLEW 1202 / 1201 cycle-steal injection state
  private alarmWindowRemainingSec = 0;
  private alarmWindowCode: 0o1201 | 0o1202 = 0o1202;
  private triggeredHistorical1202 = false;
  private triggeredHistorical1201 = false;

  // Telemetry trackers & event edge detectors
  private prevPhase: GuidancePhase = "P63_BRAKING";
  private prevRadarDataGood = false;
  private prevLowFuel = false;
  private prevContactLight = false;
  private prevTouchdownStatus: VehicleState6Dof["touchdownStatus"] = "IN_FLIGHT";
  private prevAgcAlarmCode = 0;
  private prevRestartCount = 0;
  private eventSeq = 0;

  private events: MissionEvent[] = [];
  private trajectoryHistoryEnuM: Vec3[] = [];
  private pitchTrail: DapPhasePoint[] = [];
  private rollTrail: DapPhasePoint[] = [];
  private yawTrail: DapPhasePoint[] = [];

  private perf: SimPerfStats = {
    stepMs: 0,
    agcCyclesPerStep: 0,
    fpsTarget: 60,
  };

  constructor(
    preset: SimScenarioPreset = "PDI_FULL",
    perturbations: Partial<PerturbationConfig> = {}
  ) {
    this.rom = buildLuminaryRom();
    this.cpu = new AgcCpu({ traceCapacity: 128, channelWriteCapacity: 64 });
    this.physics = new LmPhysicsEngine(preset, { ...DEFAULT_PERTURBATIONS, ...perturbations });
    this.terrainMeta = getTerrainMeta();

    // Wire authentic Block II Channel 0o13 Landing Radar Doppler read-strobe multiplexer
    this.cpu.onChannelWrite((evt) => {
      if (evt.channel === AgcChannelIds.CHAN_RADAR_CTRL) {
        this.serviceRadarReadStrobe(evt.value);
      }
    });

    this.loadPreset(preset);
  }

  /** Reset physics, AGC CPU, erasable uplink state vector, and telemetry to a scenario preset. */
  public loadPreset(preset: SimScenarioPreset): ObservatorySnapshot {
    this.preset = preset;
    this.controlMode = "PGNS_AUTO";
    this.manualInput = { ...DEFAULT_MANUAL_INPUT };
    this.tickResidualSec = 0;
    this.mctResidual = 0;

    this.alarmWindowRemainingSec = 0;
    this.alarmWindowCode = 0o1202;
    this.triggeredHistorical1202 = false;
    this.triggeredHistorical1201 = false;

    this.events = [];
    this.trajectoryHistoryEnuM = [];
    this.pitchTrail = [];
    this.rollTrail = [];
    this.yawTrail = [];
    this.eventSeq = 0;

    // 1. Reset 6-DOF physics to preset initial condition
    const vehicle = this.physics.loadPreset(preset);
    this.latestVehicle = vehicle;
    this.latestRadar = vehicle.radar;

    // 2. Load ROM & reset Block II AGC CPU
    this.cpu.loadRom(this.rom);

    // 3. Uplink initial state vector & active Luminary program into AGC erasable core
    this.uplinkInitialStateToAgc(preset, vehicle);

    // 4. Push initial hardware sensors & execute GOJAM startup (~250 MCTs)
    this.pushSensorsToAgc(vehicle, [0, 0, 0]);
    this.cpu.advanceMcts(250);

    // 5. Seed edge-detector state and initial trajectory point
    const progId = fromAgc15(this.cpu.memory.erasable[FSW_ERASABLE.PROG_ID]);
    this.prevPhase = programToPhase(progId);
    this.prevRadarDataGood = vehicle.radar.dataGood;
    this.prevLowFuel = vehicle.propellant.lowLevelLight;
    this.prevContactLight = vehicle.contactLight;
    this.prevTouchdownStatus = vehicle.touchdownStatus;
    this.prevAgcAlarmCode = 0;
    this.prevRestartCount = 0;
    this.trajectoryHistoryEnuM.push(vehicle.positionEnuM);

    this.logEvent(
      "PHASE",
      "info",
      `Preset Loaded: ${preset}`,
      `AGC ${this.rom.name} initialized in P${progId} at alt ${Math.round(vehicle.altitudeM)} m.`
    );

    this.refreshAutoTimeScale();
    return this.getSnapshot();
  }

  /** Dispatch any UI/test `SimCommand` and return the updated `ObservatorySnapshot`. */
  public handleCommand(cmd: SimCommand): ObservatorySnapshot {
    switch (cmd.type) {
      case "INIT":
        this.autoTimeScale = true;
        if (cmd.perturbations) {
          this.physics.setPerturbations(cmd.perturbations);
        }
        return this.loadPreset(cmd.preset ?? this.preset);

      case "SET_PAUSED":
        this.paused = cmd.paused;
        return this.getSnapshot();

      case "SET_TIME_SCALE":
        this.autoTimeScale = false;
        this.timeScale = clamp(cmd.timeScale, 0.1, 16);
        return this.getSnapshot();

      case "SET_AUTO_TIME_SCALE":
        this.autoTimeScale = cmd.enabled;
        if (this.autoTimeScale) {
          this.refreshAutoTimeScale();
        }
        return this.getSnapshot();

      case "LOAD_PRESET":
        return this.loadPreset(cmd.preset);

      case "STEP_SINGLE_CYCLE":
        return this.stepSingleInstruction();

      case "STEP_FRAME":
        return this.step(cmd.dtSec > 0 ? Math.max(cmd.dtSec, FIXED_TICK_SEC) : 0);

      case "DSKY_KEY":
        this.pressDskyKey(cmd.key);
        this.refreshAutoTimeScale();
        return this.getSnapshot();

      case "SET_CONTROL_MODE":
        this.setControlMode(cmd.mode);
        return this.getSnapshot();

      case "SET_MANUAL_INPUT":
        this.manualInput = { ...this.manualInput, ...cmd.input };
        this.pushDiscreteInputsToAgc(this.latestVehicle);
        return this.getSnapshot();

      case "SET_PERTURBATIONS":
        this.physics.setPerturbations(cmd.perturbations);
        return this.getSnapshot();

      case "INJECT_ALARM":
        this.injectAlarm(cmd.code);
        this.refreshAutoTimeScale();
        return this.getSnapshot();

      case "REDESIGNATE_LPD":
        this.redesignateLpd(cmd.downrangeClicks, cmd.crossrangeClicks);
        return this.getSnapshot();

      case "ROD_CLICK":
        this.applyRodClick(cmd.deltaClicks);
        return this.getSnapshot();

      case "ENGAGE_P66":
        this.engageP66();
        return this.getSnapshot();

      case "ENGINE_STOP":
        this.manualInput = { ...this.manualInput, engineStop: true };
        this.pushDiscreteInputsToAgc(this.latestVehicle);
        this.logEvent("PROP", "warn", "ENGINE STOP", "Crew asserted DPS Engine Stop discrete.");
        return this.getSnapshot();
    }
  }

  /** Advance the Block II AGC CPU by exactly 1 instruction (for Cycle Inspector debugging). */
  public stepSingleInstruction(): ObservatorySnapshot {
    const t0 = performance.now();
    const entry = this.cpu.stepInstruction();
    this.syncAlarmAndEvents();
    this.perf = {
      stepMs: performance.now() - t0,
      agcCyclesPerStep: entry.mctCost,
      fpsTarget: 60,
    };
    return this.getSnapshot();
  }

  /**
   * Advance the closed-loop AGC + 6-DOF physics simulation by `dtSec` seconds using a
   * strict deterministic `FIXED_TICK_SEC = 0.025 s` (40 Hz) fixed-timestep accumulator.
   * This guarantees bit-identical AGC + physics trajectories across 0.25x, 1x, 4x, 8x,
   * 16x, AUTO warp, and headless Vitest runs regardless of caller frame cadence.
   */
  public step(dtSec: number): ObservatorySnapshot {
    const t0 = performance.now();
    if (dtSec <= 0) {
      this.refreshAutoTimeScale();
      return this.getSnapshot();
    }

    this.tickResidualSec += dtSec;
    let totalMcts = 0;

    while (this.tickResidualSec >= FIXED_TICK_SEC - 1e-12) {
      this.tickResidualSec = Math.max(0, this.tickResidualSec - FIXED_TICK_SEC);
      totalMcts += this.stepClosedLoopTick(FIXED_TICK_SEC);
    }

    this.refreshAutoTimeScale();
    this.perf = {
      stepMs: performance.now() - t0,
      agcCyclesPerStep: totalMcts,
      fpsTarget: 60,
    };
    return this.getSnapshot();
  }

  /** Inject a DSKY keypad press and advance AGC just enough to service `KEYRUPT1` (or `PRO` on Channel `0o32`). */
  public pressDskyKey(key: DskyKey): void {
    this.cpu.pressDskyKey(key);
    if (key === "PRO") {
      // Hold PRO asserted on Channel 0o32 bit 14 long enough for EXEC_LOOP to sample & refresh lamps
      for (let i = 0; i < 400; i++) {
        this.cpu.stepInstruction();
      }
      this.cpu.releaseDskyProceed();
    } else {
      // Advance CPU up to 500 instructions so KEYRUPT1 executes and updates DSKY relays cleanly
      for (let i = 0; i < 500; i++) {
        this.cpu.stepInstruction();
        const pending = this.cpu.getPendingInterrupts();
        const regs = this.cpu.getRegisters();
        if (!pending.includes("KEYRUPT1") && !regs.inrupt) {
          break;
        }
      }
    }
    this.syncAlarmAndEvents();
    this.logEvent("DSKY", "info", `DSKY Key: ${key}`, `Crew pressed ${key} on DSKY keypad.`);
  }

  /** Trigger an authentic RR SLEW cycle-steal burst producing a real AGC `1202` or `1201` alarm. */
  public injectAlarm(code: 0o1201 | 0o1202): void {
    // If a prior RR SLEW window is still active, briefly release RR_SLEW so EXEC_LOOP
    // naturally detects a clean new RR SLEW edge with zero erasable memory pokes!
    if (this.alarmWindowRemainingSec > 0) {
      this.alarmWindowRemainingSec = 0;
      this.pushDiscreteInputsToAgc(this.latestVehicle);
      for (let i = 0; i < 60; i++) {
        this.cpu.stepInstruction();
      }
    }
    this.alarmWindowCode = code;
    this.alarmWindowRemainingSec = 1.0;
    this.cpu.injectCycleSteal(3_200);
    this.pushDiscreteInputsToAgc(this.latestVehicle);
  }

  /** Switch active flight control authority mode (`PGNS_AUTO`, `PGNS_ATT_HOLD`, `P66_ROD`, `MANUAL_DIRECT`). */
  public setControlMode(mode: ControlMode): void {
    this.controlMode = mode;
    // Pass mode strictly through hardware Channel 0o30 (CHAN_MODE_FLAGS);
    // AGC KLUMPP detects P66_ROD entry and seeds ROD_VR_CMD from onboard NAV_VR!
    this.pushDiscreteInputsToAgc(this.latestVehicle);
    this.logEvent(
      "PHASE",
      "info",
      `Control Mode: ${mode}`,
      `Switched control authority to ${mode}.`
    );
  }

  /** Engage Apollo 11 P66 Manual Rate-of-Descent mode (`V37E 66E` + `P66_ROD`). */
  public engageP66(): void {
    this.setControlMode("P66_ROD");
    // Send authentic V37E 66E DSKY sequence to switch PROG 66 and update DSKY immediately
    const seq: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "6", "6", "ENTR"];
    for (const k of seq) {
      this.cpu.pressDskyKey(k);
      for (let i = 0; i < 500; i++) {
        this.cpu.stepInstruction();
        if (
          !this.cpu.getPendingInterrupts().includes("KEYRUPT1") &&
          !this.cpu.getRegisters().inrupt
        ) {
          break;
        }
      }
    }
    this.syncAlarmAndEvents();
  }

  /** Pulse a single active-low bit on `CHAN_HAND_CTRL (0o31)` and assert `HANDRUPT (0o4050)`. */
  private pulseHandCtrlBit(bitMask: number): void {
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_HAND_CTRL, 0o77777 & ~bitMask);
    this.cpu.requestInterrupt("HANDRUPT");
    for (let i = 0; i < 300; i++) {
      this.cpu.stepInstruction();
      const pending = this.cpu.getPendingInterrupts();
      const regs = this.cpu.getRegisters();
      if (!pending.includes("HANDRUPT") && !regs.inrupt) {
        break;
      }
    }
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_HAND_CTRL, 0o77777);
  }

  /** Apply P64 LPD downrange/crossrange redesignation clicks via `CHAN_HAND_CTRL` + `HANDRUPT`. */
  public redesignateLpd(downrangeClicks: number, crossrangeClicks: number): void {
    const drCount = Math.min(60, Math.abs(Math.trunc(downrangeClicks)));
    const drBit = downrangeClicks >= 0 ? HAND_CTRL_BITS.LPD_DR_POS : HAND_CTRL_BITS.LPD_DR_NEG;
    for (let i = 0; i < drCount; i++) {
      this.pulseHandCtrlBit(drBit);
    }

    const crCount = Math.min(50, Math.abs(Math.trunc(crossrangeClicks)));
    const crBit = crossrangeClicks >= 0 ? HAND_CTRL_BITS.LPD_CR_POS : HAND_CTRL_BITS.LPD_CR_NEG;
    for (let i = 0; i < crCount; i++) {
      this.pulseHandCtrlBit(crBit);
    }

    const east = fromAgc15(this.cpu.memory.erasable[FSW_ERASABLE.LPD_EAST]);
    const north = fromAgc15(this.cpu.memory.erasable[FSW_ERASABLE.LPD_NORTH]);
    this.logEvent(
      "PHASE",
      "info",
      "LPD Redesignation",
      `Landing target shifted to E ${east} m, N ${north} m via HANDRUPT.`
    );
  }

  /** Apply P66 Rate-of-Descent switch clicks (`±1 ft/s`) via `CHAN_HAND_CTRL` + `HANDRUPT`. */
  public applyRodClick(deltaClicks: number): void {
    const count = Math.min(32, Math.abs(Math.trunc(deltaClicks)));
    const bit = deltaClicks >= 0 ? HAND_CTRL_BITS.ROD_PLUS : HAND_CTRL_BITS.ROD_MINUS;
    for (let i = 0; i < count; i++) {
      this.pulseHandCtrlBit(bit);
    }

    const curRaw = fromAgc15(this.cpu.memory.erasable[FSW_ERASABLE.ROD_VR_CMD]);
    const curMps = curRaw / FSW_SCALES.VEL_FINE_LSB_PER_MPS;
    this.logEvent(
      "PHASE",
      "info",
      "P66 ROD Click",
      `Vertical descent rate target set to ${curMps.toFixed(2)} m/s (${ROD_STEP_MPS.toFixed(2)} m/s step) via HANDRUPT.`
    );
  }

  /** Check whether simulation is paused. */
  public isPaused(): boolean {
    return this.paused;
  }

  /** Current simulation time multiplier. */
  public getTimeScale(): number {
    return this.timeScale;
  }

  /** Whether adaptive AUTO time warp is currently enabled. */
  public isAutoTimeScale(): boolean {
    return this.autoTimeScale;
  }

  /**
   * Compute adaptive AUTO time multiplier:
   * - Cruises at 8x during quiet P63 Braking intervals.
   * - Slows to 3x approaching Radar Acquisition and High Gate, 2x during Radar lock & P64 high approach.
   * - Slows to 1.5x for High Gate Pitchover (495..535 s).
   * - Drops to 1x during active alarms / 1202 / 1201 windows, below 1,000 m altitude, and through
   *   P65/P66 terminal descent, Contact Light, and P68 touchdown.
   */
  public computeAutoTimeScale(
    vehicle: VehicleState6Dof,
    phase: GuidancePhase,
    alarmCode: number | null
  ): number {
    const t = vehicle.missionTimeSec;
    const alt = vehicle.altitudeM;

    if (
      alarmCode !== null ||
      this.alarmWindowRemainingSec > 0 ||
      vehicle.contactLight ||
      vehicle.touchdownStatus !== "IN_FLIGHT" ||
      phase === "P65_AUTO_LAND" ||
      phase === "P66_TERMINAL" ||
      phase === "P68_LANDED" ||
      phase === "ABORT" ||
      alt <= 1_000
    ) {
      return 1;
    }

    if ((t >= 310 && t <= 338) || (t >= 544 && t <= 566)) {
      return 1;
    }

    if (alt <= 1_200) {
      return Math.round((1 + (alt - 1_000) / 200) * 10) / 10;
    }

    if (t >= 495 && t <= 535) {
      return 1.5;
    }

    if (phase === "P64_APPROACH") {
      return 2;
    }

    if ((t >= 240 && t < 275) || (t >= 475 && t < 495) || (t > 338 && t <= 340)) {
      return 3;
    }

    if (t >= 275 && t < 310) {
      return 2;
    }

    if (t < 240 || (t > 340 && t < 475)) {
      return 8;
    }

    return 2;
  }

  private refreshAutoTimeScale(): void {
    if (!this.autoTimeScale) {
      return;
    }
    const e = this.cpu.memory.erasable;
    const progId = fromAgc15(e[FSW_ERASABLE.PROG_ID]);
    const phase = programToPhase(progId);
    const rawAlarm = e[FSW_ERASABLE.LAST_ALARM] & 0o77777;
    const alarmCode = rawAlarm !== 0 ? rawAlarm : null;
    this.timeScale = this.computeAutoTimeScale(this.latestVehicle, phase, alarmCode);
  }

  /** Build the complete immutable `ObservatorySnapshot` for UI and renderer. */
  public getSnapshot(): ObservatorySnapshot {
    const vehicle = this.latestVehicle;
    const erasable = this.cpu.memory.erasable;
    const progId = fromAgc15(erasable[FSW_ERASABLE.PROG_ID]);
    const phase = programToPhase(progId);

    const klumpp = this.buildKlumppState(vehicle);
    const dap = this.buildDapState();
    const waitlist = this.buildWaitlist();

    const coreSetsUsed = clamp(fromAgc15(erasable[FSW_ERASABLE.CORE_SETS]), 0, 8);
    const vacUsed = clamp(fromAgc15(erasable[FSW_ERASABLE.VAC_USED]), 0, 5);
    const execLoadPct = Math.max(0, fromAgc15(erasable[FSW_ERASABLE.EXEC_LOAD]));
    const restartCount = Math.max(0, fromAgc15(erasable[FSW_ERASABLE.RESTART_CNT]));
    const rawAlarm = erasable[FSW_ERASABLE.LAST_ALARM] & 0o77777;
    const lastAlarmCode = rawAlarm !== 0 ? rawAlarm : null;

    const agcSnapshot = this.cpu.snapshot({
      waitlist,
      execLoadPct,
      coreSetsUsed,
      coreSetsMax: 8,
      vacUsed,
      vacMax: 5,
      restartCount,
      lastAlarmCode,
      erasableSampleCount: 256,
    });

    const predictedTrajectoryEnuM = this.computePredictedTrajectory(vehicle, klumpp);
    const activeCrewCallout = getActiveCrewCallout(vehicle.missionTimeSec);

    return {
      simTimeSec: vehicle.missionTimeSec,
      paused: this.paused,
      timeScale: this.timeScale,
      autoTimeScale: this.autoTimeScale,
      phase,
      controlMode: this.controlMode,
      perturbations: this.physics.getPerturbations(),
      vehicle,
      klumpp,
      dap,
      agc: agcSnapshot,
      events: [...this.events],
      activeCrewCallout,
      trajectoryHistoryEnuM: [...this.trajectoryHistoryEnuM],
      predictedTrajectoryEnuM,
      perf: { ...this.perf },
    };
  }

  // ---------------------------------------------------------------------------
  // Closed-loop hardware tick
  // ---------------------------------------------------------------------------

  private stepClosedLoopTick(dtSec: number): number {
    // 1. Check historical Apollo 11 RR SLEW 1202 & 1201 alarm windows
    const perts = this.physics.getPerturbations();
    const tNow = this.latestVehicle.missionTimeSec;
    if (perts.rrSlewAlarm1202) {
      if (!this.triggeredHistorical1202 && tNow >= 320.0 && tNow <= 326.0) {
        this.triggeredHistorical1202 = true;
        this.alarmWindowCode = 0o1202;
        this.alarmWindowRemainingSec = 1.4;
      } else if (!this.triggeredHistorical1201 && tNow >= 552.0 && tNow <= 558.0) {
        this.triggeredHistorical1201 = true;
        this.alarmWindowCode = 0o1201;
        this.alarmWindowRemainingSec = 1.4;
      }
    }

    if (this.alarmWindowRemainingSec > 0) {
      this.alarmWindowRemainingSec = Math.max(0, this.alarmWindowRemainingSec - dtSec);
      // Authentic Rendezvous Radar SLEW ~15% CPU cycle-stealing burst (~12,800 MCT/s)
      this.cpu.injectCycleSteal(Math.round(12_800 * dtSec));
    }

    // 2. Read actuator commands STRICTLY from AGC output channels!
    const actuatorCmd = this.readActuatorsFromAgcChannels();

    // 3. Advance 6-DOF rigid-body physics, propulsion, slosh, gear, IMU, and 4-beam radar
    const physRes = this.physics.step(dtSec, actuatorCmd);
    this.latestVehicle = physRes.state;
    this.latestRadar = physRes.radar;

    // 4. Push sensor outputs STRICTLY into AGC hardware counters & input channels!
    this.pushSensorsToAgc(physRes.state, physRes.pipaDeltaPulses);

    // 5. Advance Block II AGC CPU by exact synchronized Memory Cycle Times,
    //    carrying over any per-instruction MCT overshoot so AGC TIME3 stays
    //    phase-locked to physics time across the full 700 s descent.
    this.mctResidual += dtSec / AGC_MCT_SEC;
    const mctsBudget = Math.floor(this.mctResidual);
    const adv = this.cpu.advanceMcts(mctsBudget);
    this.mctResidual -= adv.mctsAdvanced;

    // 6. Sync DSKY alarm state, DAP phase-plane trails, history, and mission events
    this.syncAlarmAndEvents();
    this.recordDapTrails();
    this.recordTrajectoryHistory(physRes.state);

    return adv.mctsAdvanced;
  }

  /** Decode actuator commands strictly from Block II AGC output channels `0o5`, `0o6`, `0o12`, `0o13`, `0o14`. */
  private readActuatorsFromAgcChannels(): LmActuatorCommand {
    const ch5 = this.cpu.getChannel(AgcChannelIds.CHAN_PYJETS) & 0o377;
    const ch6 = this.cpu.getChannel(AgcChannelIds.CHAN_ROLLJETS) & 0o377;
    const ch12 = this.cpu.getChannel(AgcChannelIds.CHAN_GIMBAL_CMD);
    const ch13 = this.cpu.getChannel(AgcChannelIds.CHAN_RADAR_CTRL);
    const ch14 = this.cpu.getChannel(AgcChannelIds.CHAN_DPS_THROTTLE);

    let dpsArmed =
      (ch14 & FSW_SCALES.THROT_ARM_BIT) !== 0 || (ch14 & FSW_SCALES.THROT_IGN_BIT) !== 0;
    let dpsIgnited = (ch14 & FSW_SCALES.THROT_IGN_BIT) !== 0;
    let dpsThrottleCmd = (ch14 & FSW_SCALES.THROT_MAX_WORD) / FSW_SCALES.THROT_MAX_WORD;

    if (this.controlMode === "MANUAL_DIRECT" && this.manualInput.throttleOverride !== null) {
      dpsArmed = !this.manualInput.engineStop;
      dpsThrottleCmd = clamp(this.manualInput.throttleOverride, 0, 1);
      dpsIgnited = dpsArmed && dpsThrottleCmd > 0.01 && !this.latestVehicle.contactLight;
    }

    const pitchTrim7 = decodeSigned7(ch12 & 0x7f);
    const rollTrim7 = decodeSigned7((ch12 >>> 7) & 0x7f);
    const gimbalPitchCmdRad = (pitchTrim7 / FSW_SCALES.GIMBAL_MAX_INT) * DPS_GIMBAL_MAX_RAD;
    const gimbalRollCmdRad = (rollTrim7 / FSW_SCALES.GIMBAL_MAX_INT) * DPS_GIMBAL_MAX_RAD;

    const radarPowered = (ch13 & RADAR_CTRL_BITS.POWER) !== 0;
    const radarAntennaPos: 1 | 2 = (ch13 & RADAR_CTRL_BITS.POS2) !== 0 ? 2 : 1;

    const lpdEast = fromAgc15(this.cpu.memory.erasable[FSW_ERASABLE.LPD_EAST]);
    const lpdNorth = fromAgc15(this.cpu.memory.erasable[FSW_ERASABLE.LPD_NORTH]);
    const targetPosEnuM: Vec3 = [
      lpdEast,
      lpdNorth,
      getSurfaceEnuZ(lpdEast, lpdNorth, this.physics.getPerturbations().boulderFieldAtLanding),
    ];

    return {
      dpsArmed,
      dpsIgnited,
      dpsThrottleCmd,
      gimbalPitchCmdRad,
      gimbalRollCmdRad,
      rcsChannel5: ch5,
      rcsChannel6: ch6,
      radarPowered,
      radarAntennaPos,
      targetPosEnuM,
    };
  }

  /** Push IMU PIPA pulses, CDU gimbal angles, 4-beam Landing Radar, and discrete switches to AGC hardware. */
  private pushSensorsToAgc(vehicle: VehicleState6Dof, pipaDeltaPulses: Vec3): void {
    // 1. Cycle-stealing PIPA pulse increments (0.0585 m/s per pulse)
    this.applyPipaPulses(AgcAddr.PIPAX, pipaDeltaPulses[0]);
    this.applyPipaPulses(AgcAddr.PIPAY, pipaDeltaPulses[1]);
    this.applyPipaPulses(AgcAddr.PIPAZ, pipaDeltaPulses[2]);

    // 2. Quantized 15-bit two's-complement IMU CDU gimbal angles
    const [outerX, innerY, middleZ] = vehicle.imu.gimbalAnglesRad;
    this.cpu.memory.erasable[AgcAddr.CDUX] = radToCduWord(outerX);
    this.cpu.memory.erasable[AgcAddr.CDUY] = radToCduWord(innerY);
    this.cpu.memory.erasable[AgcAddr.CDUZ] = radToCduWord(middleZ);

    // 3. 4-Beam Landing Radar altimeter & validity discretes
    const radar = vehicle.radar;
    let radarDataWord = 0o77777; // active-low defaults (all unasserted = 1)
    if (radar.rangeLock && radar.altitudeM !== null) {
      radarDataWord &= ~RADAR_DATA_BITS.RANGE_GOOD;
      if (radar.altitudeM < 1_000) {
        radarDataWord &= ~RADAR_DATA_BITS.LOW_SCALE;
        this.cpu.memory.erasable[AgcAddr.RNRAD] = toAgc15(
          Math.round(clamp(radar.altitudeM * FSW_SCALES.RADAR_ALT_LOW_LSB_PER_M, 0, 16_383))
        );
      } else {
        this.cpu.memory.erasable[AgcAddr.RNRAD] = toAgc15(
          Math.round(clamp(radar.altitudeM, 0, 16_383))
        );
      }
      this.cpu.memory.erasable[AgcAddr.ALTM] = this.cpu.memory.erasable[AgcAddr.RNRAD];
    }
    if (radar.velocityLock && radar.velocityBodyMps !== null) {
      radarDataWord &= ~RADAR_DATA_BITS.VEL_GOOD;
      // Default RADARVEL to body Vz (also updated live on Channel 0o13 read strobe!)
      this.cpu.memory.erasable[AgcAddr.RADARVEL] = toAgc15(
        Math.round(
          clamp(radar.velocityBodyMps[2] * FSW_SCALES.RADAR_VEL_LSB_PER_MPS, -16_383, 16_383)
        )
      );
    }
    if (radar.antennaPosition === 2) {
      radarDataWord &= ~RADAR_DATA_BITS.POS2_IND;
    }
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_DATA, radarDataWord);

    // 4. Discrete mode flags & ACA hand controller counters
    this.pushDiscreteInputsToAgc(vehicle);
  }

  /** Push active-low discrete flags (`CHAN_MODE_FLAGS`) and ACA counters (`P/Q/R_RHC`). */
  private pushDiscreteInputsToAgc(vehicle: VehicleState6Dof): void {
    let modeWord = 0o77777; // active-low flags default to 1 (unasserted)

    if (vehicle.contactLight) {
      modeWord &= ~MODE_FLAG_BITS.CONTACT_LIGHT;
    }
    if (this.manualInput.engineStop) {
      modeWord &= ~MODE_FLAG_BITS.ENG_STOP;
    }
    if (vehicle.imu.gimbalLockWarning) {
      modeWord &= ~MODE_FLAG_BITS.GIMBAL_LOCK;
    }
    if (this.alarmWindowRemainingSec > 0) {
      modeWord &= ~MODE_FLAG_BITS.RR_SLEW;
      if (this.alarmWindowCode === 0o1201) {
        modeWord &= ~MODE_FLAG_BITS.ALARM_1201;
      }
    }
    if (
      vehicle.touchdownStatus === "LANDED_NOMINAL" ||
      vehicle.touchdownStatus === "LANDED_HARD" ||
      vehicle.touchdownStatus === "CRASHED"
    ) {
      modeWord &= ~MODE_FLAG_BITS.LANDED;
    }

    // Encode 2-bit ControlMode in bits 3..2 (00=PGNS_AUTO, 01=ATT_HOLD, 10=P66_ROD, 11=MANUAL_DIRECT)
    const modeCode =
      this.controlMode === "PGNS_AUTO"
        ? 0
        : this.controlMode === "PGNS_ATT_HOLD"
          ? 1
          : this.controlMode === "P66_ROD"
            ? 2
            : 3;
    modeWord = (modeWord & ~MODE_FLAG_BITS.MODE_MASK) | (modeCode << MODE_FLAG_BITS.MODE_SHIFT);

    this.cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, modeWord);

    // Rotational Hand Controller (ACA) signed deflections in [-1024..+1024]
    this.cpu.memory.erasable[AgcAddr.P_RHC] = toAgc15(
      Math.round(clamp(this.manualInput.rollRateCmd, -1, 1) * 1024)
    );
    this.cpu.memory.erasable[AgcAddr.Q_RHC] = toAgc15(
      Math.round(clamp(this.manualInput.pitchRateCmd, -1, 1) * 1024)
    );
    this.cpu.memory.erasable[AgcAddr.R_RHC] = toAgc15(
      Math.round(clamp(this.manualInput.yawRateCmd, -1, 1) * 1024)
    );
  }

  /** Hardware callback invoked when `.agc` writes `CHAN_RADAR_CTRL` to strobe 3-axis Doppler velocity. */
  private serviceRadarReadStrobe(ch13Word: number): void {
    const radar = this.latestRadar;
    if (!radar || !radar.velocityLock || !radar.velocityBodyMps) {
      return;
    }
    const mux = ch13Word & RADAR_CTRL_BITS.MUX_MASK;
    const axisIdx = mux === RADAR_CTRL_BITS.MUX_VX ? 0 : mux === RADAR_CTRL_BITS.MUX_VY ? 1 : 2;
    const velMps = radar.velocityBodyMps[axisIdx];
    this.cpu.memory.erasable[AgcAddr.RADARVEL] = toAgc15(
      Math.round(clamp(velMps * FSW_SCALES.RADAR_VEL_LSB_PER_MPS, -16_383, 16_383))
    );
  }

  /** Apply signed integer PIPA pulses via authentic `PINC` / `MINC` counter operations. */
  private applyPipaPulses(counterAddr: number, pulses: number): void {
    if (pulses > 0) {
      for (let i = 0; i < pulses; i++) {
        this.cpu.memory.pinc(counterAddr);
      }
    } else if (pulses < 0) {
      for (let i = 0; i < -pulses; i++) {
        this.cpu.memory.minc(counterAddr);
      }
    }
  }

  /** Initialize AGC erasable state vector & major mode once at preset load (authentic ground uplink). */
  private uplinkInitialStateToAgc(preset: SimScenarioPreset, vehicle: VehicleState6Dof): void {
    const e = this.cpu.memory.erasable;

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
    e[FSW_ERASABLE.MASS_EST] = toAgc15(Math.round(clamp(vehicle.mass.totalMassKg, 6_850, 16_000)));

    // Choose initial Luminary program & DSKY monitor noun for each scenario preset
    const progId =
      preset === "PDI_FULL" || preset === "ALARM_1202"
        ? 63
        : preset === "HIGH_GATE_P64"
          ? 64
          : preset === "LOW_GATE_P66"
            ? 66
            : 65;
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
    const throtWord = Math.round(clamp(vehicle.dps.throttleCmd, 0, 1) * FSW_SCALES.THROT_MAX_WORD);
    e[FSW_ERASABLE.THROT_CMD] = toAgc15(throtWord);
    e[FSW_ERASABLE.DPS_IGN_FLG] = toAgc15(vehicle.dps.ignited ? 1 : 0);
    const ch14 = vehicle.dps.ignited
      ? throtWord | FSW_SCALES.THROT_IGN_BIT | FSW_SCALES.THROT_ARM_BIT
      : FSW_SCALES.THROT_ARM_BIT;
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_DPS_THROTTLE, ch14);

    // Schedule an immediate first SERVICER job on startup
    e[FSW_ERASABLE.SERV_PEND] = toAgc15(1);
  }

  // ---------------------------------------------------------------------------
  // Telemetry builders & event edge detectors
  // ---------------------------------------------------------------------------

  private syncAlarmAndEvents(): void {
    const e = this.cpu.memory.erasable;
    const rawAlarm = e[FSW_ERASABLE.LAST_ALARM] & 0o77777;
    const restarts = fromAgc15(e[FSW_ERASABLE.RESTART_CNT]);

    if (
      rawAlarm !== 0 &&
      (rawAlarm !== this.prevAgcAlarmCode || restarts > this.prevRestartCount)
    ) {
      this.cpu.dsky.latchAlarm(rawAlarm);
      const oct = rawAlarm.toString(8).padStart(4, "0");
      this.logEvent(
        "ALARM",
        "critical",
        `PROGRAM ALARM ${oct}`,
        rawAlarm === 0o1202
          ? "Executive Overflow (No Core Sets) — BAILOUT restart preserved state vector."
          : "Executive Overflow (No VAC Areas) — BAILOUT restart preserved state vector."
      );
    } else if (rawAlarm === 0 && this.prevAgcAlarmCode !== 0) {
      this.cpu.dsky.clearAlarm();
      this.cpu.dsky.setRestartLamp(false);
    }
    this.prevAgcAlarmCode = rawAlarm;
    this.prevRestartCount = restarts;

    const progId = fromAgc15(e[FSW_ERASABLE.PROG_ID]);
    const phase = programToPhase(progId);
    if (phase !== this.prevPhase) {
      this.logEvent(
        "PHASE",
        phase === "P68_LANDED" ? "success" : "info",
        `Guidance Phase: ${phase}`,
        `LUMINARY-099 transitioned from ${this.prevPhase} to ${phase} (P${progId}).`
      );
      this.prevPhase = phase;
    }

    const v = this.latestVehicle;
    if (v.radar.dataGood && !this.prevRadarDataGood) {
      this.logEvent(
        "RADAR",
        "success",
        "Landing Radar Lock",
        `4-beam LR converged at alt ${Math.round(v.altitudeM)} m (Pos ${v.radar.antennaPosition}).`
      );
    }
    this.prevRadarDataGood = v.radar.dataGood;

    if (v.propellant.lowLevelLight && !this.prevLowFuel) {
      this.logEvent(
        "PROP",
        "warn",
        "Propellant Quantity Low",
        `${Math.round(v.propellant.dpsPropellantTotalKg)} kg DPS propellant (~${Math.round(v.propellant.hoverSecondsRemaining)} s hover).`
      );
    }
    this.prevLowFuel = v.propellant.lowLevelLight;

    if (v.contactLight && !this.prevContactLight) {
      this.logEvent(
        "CONTACT",
        "success",
        "CONTACT LIGHT",
        `Lunar surface probe contact at alt ${v.altitudeM.toFixed(2)} m; AGC cutting DPS.`
      );
    }
    this.prevContactLight = v.contactLight;

    if (v.touchdownStatus !== this.prevTouchdownStatus) {
      if (v.touchdownStatus === "LANDED_NOMINAL") {
        this.logEvent(
          "CONTACT",
          "success",
          "EAGLE HAS LANDED (NOMINAL)",
          `Touchdown: Vz=${(v.touchdownVerticalSpeedMps ?? 0).toFixed(2)} m/s, Vh=${(v.touchdownHorizontalSpeedMps ?? 0).toFixed(2)} m/s, Tilt=${(v.touchdownTiltDeg ?? 0).toFixed(1)} deg.`
        );
      } else if (v.touchdownStatus === "LANDED_HARD") {
        this.logEvent(
          "CONTACT",
          "warn",
          "LANDED HARD",
          `Hard touchdown: Vz=${(v.touchdownVerticalSpeedMps ?? 0).toFixed(2)} m/s, Tilt=${(v.touchdownTiltDeg ?? 0).toFixed(1)} deg.`
        );
      } else if (v.touchdownStatus === "CRASHED") {
        this.logEvent(
          "CONTACT",
          "critical",
          "LOSS OF VEHICLE",
          `Excessive impact velocity or tip-over during touchdown.`
        );
      }
      this.prevTouchdownStatus = v.touchdownStatus;
    }
  }

  private buildKlumppState(vehicle: VehicleState6Dof): KlumppState {
    const e = this.cpu.memory.erasable;
    const progId = clampProgramId(fromAgc15(e[FSW_ERASABLE.PROG_ID]));
    const tgoSec = Math.max(0, fromAgc15(e[FSW_ERASABLE.TGO_WORD]) / FSW_SCALES.TGO_LSB_PER_SEC);

    const tgtS = fromAgc15(e[FSW_ERASABLE.TGT_S]);
    const tgtY = fromAgc15(e[FSW_ERASABLE.TGT_Y]);
    const tgtH = fromAgc15(e[FSW_ERASABLE.TGT_H]);
    const tgtZEnu = getSurfaceEnuZ(tgtS, tgtY, false) + tgtH;
    const targetPosEnuM: Vec3 = [tgtS, tgtY, tgtZEnu];

    const tgtVs = fromAgc15(e[FSW_ERASABLE.TGT_VS]) / FSW_SCALES.VEL_COARSE_LSB_PER_MPS;
    const tgtVr = fromAgc15(e[FSW_ERASABLE.TGT_VR]) / FSW_SCALES.VEL_FINE_LSB_PER_MPS;
    const targetVelEnuMps: Vec3 = [tgtVs, 0, tgtVr];

    const aS = fromAgc15(e[FSW_ERASABLE.ACMD_S]) / FSW_SCALES.ACCEL_LSB_PER_MPS2;
    const aY = fromAgc15(e[FSW_ERASABLE.ACMD_Y]) / FSW_SCALES.ACCEL_LSB_PER_MPS2;
    const aR = fromAgc15(e[FSW_ERASABLE.ACMD_R]) / FSW_SCALES.ACCEL_LSB_PER_MPS2;

    const localUp = getLocalUpUnitEnu(vehicle.positionEnuM);
    const localEast: Vec3 = [localUp[2], 0, -localUp[0]];
    const commandedAccelEnuMps2: Vec3 = [
      aS * localEast[0] + aR * localUp[0],
      aY,
      aS * localEast[2] + aR * localUp[2],
    ];
    const m = vehicle.mass.totalMassKg;
    const commandedThrustEnuN: Vec3 = [
      commandedAccelEnuMps2[0] * m,
      commandedAccelEnuMps2[1] * m,
      commandedAccelEnuMps2[2] * m,
    ];

    const cmdOx = cduWordToRad(e[FSW_ERASABLE.CDUX_CMD]);
    const cmdIy = cduWordToRad(e[FSW_ERASABLE.CDUY_CMD]);
    const cmdMz = cduWordToRad(e[FSW_ERASABLE.CDUZ_CMD]);
    const commandedAttitude = cduAnglesToQuatEnu(cmdOx, cmdIy, cmdMz);

    const commandedThrottle = clamp(
      fromAgc15(e[FSW_ERASABLE.THROT_CMD]) / FSW_SCALES.THROT_MAX_WORD,
      0,
      1
    );

    const lpdEast = fromAgc15(e[FSW_ERASABLE.LPD_EAST]);
    const lpdNorth = fromAgc15(e[FSW_ERASABLE.LPD_NORTH]);
    const lpdTargetEnuM: Vec3 = [
      lpdEast,
      lpdNorth,
      getSurfaceEnuZ(lpdEast, lpdNorth, this.physics.getPerturbations().boulderFieldAtLanding),
    ];
    const lpdAngleDeg = clamp(fromAgc15(e[FSW_ERASABLE.LPD_ANG]) / 16, 0, 90);

    const rollErrDeg = fromAgc15(e[FSW_ERASABLE.DAP_ERR_X]) / FSW_SCALES.CDU_LSB_PER_DEG;
    const pitchErrDeg = fromAgc15(e[FSW_ERASABLE.DAP_ERR_Y]) / FSW_SCALES.CDU_LSB_PER_DEG;
    const yawErrDeg = fromAgc15(e[FSW_ERASABLE.DAP_ERR_Z]) / FSW_SCALES.CDU_LSB_PER_DEG;

    return {
      program: progId,
      tgoSec,
      targetPosEnuM,
      targetVelEnuMps,
      targetAccelEnuMps2: [0, 0, 0],
      commandedAccelEnuMps2,
      commandedThrustEnuN,
      commandedAttitude,
      commandedThrottle,
      lpdAngleDeg,
      lpdTargetEnuM,
      redesignationOffsetEnuM: [lpdEast, lpdNorth],
      attitudeErrorDeg: [rollErrDeg, pitchErrDeg, yawErrDeg],
    };
  }

  private recordDapTrails(): void {
    const e = this.cpu.memory.erasable;
    const pushPoint = (
      trail: DapPhasePoint[],
      errAddr: number,
      rateAddr: number,
      fireAddr: number
    ): void => {
      const errDeg = fromAgc15(e[errAddr]) / FSW_SCALES.CDU_LSB_PER_DEG;
      const rateDps = fromAgc15(e[rateAddr]) / FSW_SCALES.CDU_RATE_TICK_LSB_PER_DPS;
      const fireRaw = fromAgc15(e[fireAddr]);
      const firing: -1 | 0 | 1 = fireRaw > 0 ? 1 : fireRaw < 0 ? -1 : 0;
      trail.push({ angleErrorDeg: errDeg, rateErrorDegPerSec: rateDps, firing });
      if (trail.length > MAX_PHASE_TRAIL) {
        trail.shift();
      }
    };

    pushPoint(
      this.rollTrail,
      FSW_ERASABLE.DAP_ERR_X,
      FSW_ERASABLE.DAP_RATE_X,
      FSW_ERASABLE.DAP_FIRE_X
    );
    pushPoint(
      this.pitchTrail,
      FSW_ERASABLE.DAP_ERR_Y,
      FSW_ERASABLE.DAP_RATE_Y,
      FSW_ERASABLE.DAP_FIRE_Y
    );
    pushPoint(
      this.yawTrail,
      FSW_ERASABLE.DAP_ERR_Z,
      FSW_ERASABLE.DAP_RATE_Z,
      FSW_ERASABLE.DAP_FIRE_Z
    );
  }

  private buildDapState(): DapPhasePlaneState {
    const e = this.cpu.memory.erasable;
    const wideDeadband = fromAgc15(e[FSW_ERASABLE.DAP_DB_WIDE]) !== 0;
    const minImpulseMode = fromAgc15(e[FSW_ERASABLE.DAP_MIN_IMP]) !== 0;
    const progId = fromAgc15(e[FSW_ERASABLE.PROG_ID]);
    const deadbandDeg = wideDeadband ? 5.0 : 0.4;
    const rateLimitDegPerSec = progId >= 65 ? 4.0 : 8.0;

    const buildAxis = (
      axis: "PITCH" | "ROLL" | "YAW",
      trail: readonly DapPhasePoint[]
    ): DapAxisPhasePlane => {
      const current = trail[trail.length - 1] ?? {
        angleErrorDeg: 0,
        rateErrorDegPerSec: 0,
        firing: 0 as const,
      };
      return {
        axis,
        current,
        trail: [...trail],
        deadbandDeg,
        rateLimitDegPerSec,
        switchParabolaAccelDegPerSec2: axis === "YAW" ? 2.5 : 3.2,
      };
    };

    return {
      pitch: buildAxis("PITCH", this.pitchTrail),
      roll: buildAxis("ROLL", this.rollTrail),
      yaw: buildAxis("YAW", this.yawTrail),
      wideDeadband,
      minImpulseMode,
    };
  }

  private buildWaitlist(): AgcWaitlistEntry[] {
    const counters = this.cpu.memory.getHardwareCounters();
    const t3Rem = Math.max(0, 0o37777 - (counters.time3 & 0o37777));
    const t4Rem = Math.max(0, 0o37777 - (counters.time4 & 0o37777));
    const t5Rem = Math.max(0, 0o37777 - (counters.time5 & 0o37777));
    const t6Armed =
      (this.cpu.getChannel(AgcChannelIds.CHAN_RADAR_CTRL) & RADAR_CTRL_BITS.TIME6_EN) !== 0;
    const byLabel = this.rom.sourceMap.byLabel;

    const entries: AgcWaitlistEntry[] = [
      {
        id: "dap-t5",
        routine: "DAPEXEC",
        address: byLabel["DAPEXEC_ENTRY"] ?? 0o4010,
        ticksRemaining: t5Rem,
        priority: 30,
        active: true,
      },
      {
        id: "servicer-t3",
        routine: "SERVICER",
        address: byLabel["NAVINT_ENTRY"] ?? 0o4014,
        ticksRemaining: t3Rem,
        priority: 20,
        active: true,
      },
      {
        id: "dsky-t4",
        routine: "DSKYMON",
        address: byLabel["DSKYMON_ENTRY"] ?? 0o4020,
        ticksRemaining: t4Rem,
        priority: 10,
        active: true,
      },
    ];

    if (t6Armed) {
      entries.unshift({
        id: "rcs-t6",
        routine: "T6RUPT",
        address: byLabel["ISR_T6"] ?? 0o4004,
        ticksRemaining: Math.max(1, Math.round((counters.time6 & 0o37777) / 16)),
        priority: 40,
        active: true,
      });
    }
    return entries;
  }

  private recordTrajectoryHistory(vehicle: VehicleState6Dof): void {
    const last = this.trajectoryHistoryEnuM[this.trajectoryHistoryEnuM.length - 1];
    const minSpacingM = vehicle.altitudeM < 500 ? 4 : vehicle.altitudeM < 3_000 ? 40 : 400;
    if (!last || vecDistance(last, vehicle.positionEnuM) >= minSpacingM) {
      this.trajectoryHistoryEnuM.push(vehicle.positionEnuM);
      if (this.trajectoryHistoryEnuM.length > MAX_HISTORY_POINTS) {
        // Uniform decimation keeping first and recent points
        const compacted: Vec3[] = [];
        for (let i = 0; i < this.trajectoryHistoryEnuM.length; i += 2) {
          compacted.push(this.trajectoryHistoryEnuM[i]);
        }
        compacted.push(vehicle.positionEnuM);
        this.trajectoryHistoryEnuM = compacted;
      }
    }
  }

  /** Project forward cubic Klumpp trajectory curve from current vehicle state to active target. */
  private computePredictedTrajectory(vehicle: VehicleState6Dof, klumpp: KlumppState): Vec3[] {
    if (klumpp.program === 68 || klumpp.tgoSec <= 0.5) {
      return [vehicle.positionEnuM];
    }

    const T = Math.max(2, klumpp.tgoSec);
    const p0 = vehicle.positionEnuM;
    const v0 = vehicle.velocityEnuMps;
    const pT = klumpp.targetPosEnuM;
    const vT = klumpp.targetVelEnuMps;

    // Enforce Fritsch-Carlson monotonicity bound on downrange tangent scaling during
    // P63/P64 approach so the predicted Klumpp curve always flows smoothly forward.
    let tx = T;
    const dx = p0[0] - pT[0];
    if ((klumpp.program === 63 || klumpp.program === 64) && dx > 1 && v0[0] < -0.5) {
      const maxTx0 = (2.8 * dx) / Math.max(0.5, -v0[0]);
      const maxTxT = vT[0] < -0.5 ? (2.8 * dx) / Math.max(0.5, -vT[0]) : T;
      tx = Math.max(2, Math.min(T, maxTx0, maxTxT));
    }

    const points: Vec3[] = new Array<Vec3>(PREDICTED_SAMPLES + 1);
    for (let i = 0; i <= PREDICTED_SAMPLES; i++) {
      const s = i / PREDICTED_SAMPLES;
      const s2 = s * s;
      const s3 = s2 * s;
      // Exact cubic Hermite interpolation matching (p0, v0) at s=0 and (pT, vT) at s=1
      const h00 = 2 * s3 - 3 * s2 + 1;
      const h10 = (s3 - 2 * s2 + s) * T;
      const h10x = (s3 - 2 * s2 + s) * tx;
      const h01 = -2 * s3 + 3 * s2;
      const h11 = (s3 - s2) * T;
      const h11x = (s3 - s2) * tx;

      const x = h00 * p0[0] + h10x * v0[0] + h01 * pT[0] + h11x * vT[0];
      const y = h00 * p0[1] + h10 * v0[1] + h01 * pT[1] + h11 * vT[1];
      let z = h00 * p0[2] + h10 * v0[2] + h01 * pT[2] + h11 * vT[2];

      // Keep curved-Moon altitude smoothly above spherical lunar surface
      const surfZ = Math.sqrt(Math.max(1, MOON_RADIUS * MOON_RADIUS - x * x - y * y)) - MOON_RADIUS;
      if (z < surfZ) {
        z = surfZ;
      }
      points[i] = [x, y, z];
    }
    return points;
  }

  private logEvent(
    kind: MissionEvent["kind"],
    severity: MissionEvent["severity"],
    title: string,
    detail: string
  ): void {
    this.eventSeq += 1;
    this.events.push({
      id: `evt-${this.eventSeq}`,
      missionTimeSec: this.latestVehicle?.missionTimeSec ?? 0,
      kind,
      severity,
      title,
      detail,
    });
    if (this.events.length > MAX_MISSION_EVENTS) {
      this.events.shift();
    }
  }

  /** Helper diagnostic for unit tests inspecting AGC internal navigation state vs physics truth. */
  public getAgcNavStateDebug(): {
    posEnuM: Vec3;
    velEnuMps: Vec3;
    altitudeM: number;
    program: number;
    tgoSec: number;
    restartCount: number;
    pitchDeg: number;
    pitchCmdDeg: number;
  } {
    const e = this.cpu.memory.erasable;
    const rx =
      fromAgcDP(e[FSW_ERASABLE.NAV_RX], e[FSW_ERASABLE.NAV_RX + 1]) / FSW_SCALES.POS_LO_PER_M;
    const ry =
      fromAgcDP(e[FSW_ERASABLE.NAV_RY], e[FSW_ERASABLE.NAV_RY + 1]) / FSW_SCALES.POS_LO_PER_M;
    const rz =
      fromAgcDP(e[FSW_ERASABLE.NAV_RZ], e[FSW_ERASABLE.NAV_RZ + 1]) / FSW_SCALES.POS_LO_PER_M;
    const vx =
      fromAgcDP(e[FSW_ERASABLE.NAV_VX], e[FSW_ERASABLE.NAV_VX + 1]) / FSW_SCALES.VEL_LO_PER_MPS;
    const vy =
      fromAgcDP(e[FSW_ERASABLE.NAV_VY], e[FSW_ERASABLE.NAV_VY + 1]) / FSW_SCALES.VEL_LO_PER_MPS;
    const vz =
      fromAgcDP(e[FSW_ERASABLE.NAV_VZ], e[FSW_ERASABLE.NAV_VZ + 1]) / FSW_SCALES.VEL_LO_PER_MPS;
    return {
      posEnuM: [rx, ry, rz],
      velEnuMps: [vx, vy, vz],
      altitudeM: fromAgc15(e[FSW_ERASABLE.NAV_ALT]),
      program: fromAgc15(e[FSW_ERASABLE.PROG_ID]),
      tgoSec: fromAgc15(e[FSW_ERASABLE.TGO_WORD]) / FSW_SCALES.TGO_LSB_PER_SEC,
      restartCount: this.prevRestartCount,
      pitchDeg: cduWordToRad(e[AgcAddr.CDUY]) * RAD_TO_DEG,
      pitchCmdDeg: cduWordToRad(e[FSW_ERASABLE.CDUY_CMD]) * RAD_TO_DEG,
    };
  }
}

export { DEG_TO_RAD };
