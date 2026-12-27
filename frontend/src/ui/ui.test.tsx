// @vitest-environment happy-dom

import { act } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { App } from "../App";
import {
  AgcChannelIds,
  IDENTITY_QUAT,
  type AgcSnapshot,
  type CameraState,
  type DapPhasePlaneState,
  type DskyState,
  type KlumppState,
  type ObservatorySnapshot,
  type SimCommand,
  type TerrainPatchMeta,
  type VectorRendererHandle,
  type VehicleState6Dof,
  type WorkerToUiMessage,
} from "../contracts";
import { AgcInspector } from "./AgcInspector";
import { DskyPanel } from "./DskyPanel";
import { GuidanceInspector } from "./GuidanceInspector";
import {
  agc15ToSigned,
  decodeAgc16,
  formatDistance,
  formatGet,
  formatMet,
  formatOctal,
} from "./format";
import type { SimClient, SimClientListener } from "./simClient";

// Enable React 19 act environment flag for happy-dom tests
(globalThis as unknown as { IS_REACT_ACT_ENVIRONMENT: boolean }).IS_REACT_ACT_ENVIRONMENT = true;

function makeMockDsky(overrides?: Partial<DskyState>): DskyState {
  return {
    prog: "64",
    verb: "06",
    noun: "64",
    r1: { sign: "+", digits: "01524" },
    r2: { sign: "-", digits: "00032" },
    r3: { sign: "+", digits: "00410" },
    verbNounFlash: true,
    lamps: {
      compActy: true,
      uplinkActy: false,
      noAtt: false,
      stby: false,
      keyRel: true,
      oprErr: false,
      temp: false,
      gimbalLock: false,
      prog: true,
      restart: true,
      tracker: false,
      alt: false,
      vel: false,
    },
    alarmCode: 0o1202,
    alarmCount: 2,
    ...overrides,
  };
}

function makeMockAgc(): AgcSnapshot {
  return {
    registers: {
      a: 0o001234,
      l: 0o77770,
      q: 0o004012,
      z: 0o4015,
      eb: 0o00400,
      fb: 0o34000,
      bb: 0o34001,
      superbank: 0o00100,
      arupt: 0,
      lrupt: 0,
      qrupt: 0,
      zrupt: 0,
      bbrupt: 0,
      brupt: 0,
      extr: true,
      inhint: false,
      inrupt: true,
      indexVal: 0,
      cycles: 482910,
    },
    counters: {
      time1: 0o01234,
      time2: 0o00042,
      time3: 0o37770,
      time4: 0o37760,
      time5: 0o37774,
      time6: 0o00010,
      pipax: 0o00101,
      pipay: 0o00012,
      pipaz: 0o77700,
      cdux: 0o01000,
      cduy: 0o02000,
      cduz: 0o00400,
      radarRng: 0o03456,
      radarVel: 0o00221,
    },
    dsky: makeMockDsky(),
    channels: {
      values: {
        [AgcChannelIds.CHAN_PYJETS]: 0o00125,
        [AgcChannelIds.CHAN_ROLLJETS]: 0o00004,
        [AgcChannelIds.CHAN_DSKY_OUT]: 0o12345,
        [AgcChannelIds.CHAN_DSALMOUT]: 0o00310,
        [AgcChannelIds.CHAN_GIMBAL_CMD]: 0o00012,
        [AgcChannelIds.CHAN_RADAR_CTRL]: 0o00003,
        [AgcChannelIds.CHAN_DPS_THROTTLE]: 0o01040,
        [AgcChannelIds.CHAN_MODE_FLAGS]: 0o00021,
        [AgcChannelIds.CHAN_HAND_CTRL]: 0o00000,
        [AgcChannelIds.CHAN_PROCEED]: 0o20000,
        [AgcChannelIds.CHAN_RADAR_DATA]: 0o00014,
      },
      recentWrites: [
        {
          cycle: 482908,
          channel: AgcChannelIds.CHAN_PYJETS,
          prevValue: 0o00000,
          value: 0o00125,
        },
      ],
    },
    trace: [
      {
        cycle: 482906,
        address: 0o4012,
        word: 0o30037,
        extended: false,
        mnemonic: "CA",
        operand: "PIPAX",
        routine: "SERVICER",
        aAfter: 0o00101,
        lAfter: 0o77770,
        zAfter: 0o4013,
        mctCost: 2,
      },
      {
        cycle: 482908,
        address: 0o4013,
        word: 0o00006,
        extended: true,
        mnemonic: "WRITE",
        operand: "CHAN05",
        routine: "DAPEXEC",
        aAfter: 0o00125,
        lAfter: 0o77770,
        zAfter: 0o4014,
        mctCost: 2,
      },
    ],
    waitlist: [
      {
        id: "wl-1",
        routine: "SERVICER",
        address: 0o4210,
        ticksRemaining: 12,
        priority: 1,
        active: true,
      },
    ],
    currentRoutine: "DAPEXEC",
    currentLocation: {
      address: 0o4015,
      bank: 0o02,
      offset: 0o0015,
      cpuAddress: 0o4015,
      label: "DAPJET",
      routine: "DAPEXEC",
      mnemonic: "WRITE",
      operand: "CHAN05",
      comment: "Fire pitch/yaw RCS jets from phase-plane law",
    },
    execLoadPct: 78.4,
    coreSetsUsed: 6,
    coreSetsMax: 7,
    vacUsed: 3,
    vacMax: 5,
    restartCount: 1,
    lastAlarmCode: 0o1202,
    erasableSample: [0o00001, 0o00002, 0o12345, 0o77770, 0o00400, 0o00000, 0o05050, 0o00077],
  };
}

function makeMockDap(): DapPhasePlaneState {
  return {
    pitch: {
      axis: "PITCH",
      current: { angleErrorDeg: 0.45, rateErrorDegPerSec: -0.82, firing: 1 },
      trail: [
        { angleErrorDeg: 0.1, rateErrorDegPerSec: -0.3, firing: 0 },
        { angleErrorDeg: 0.3, rateErrorDegPerSec: -0.6, firing: 1 },
        { angleErrorDeg: 0.45, rateErrorDegPerSec: -0.82, firing: 1 },
      ],
      deadbandDeg: 0.3,
      rateLimitDegPerSec: 5.0,
      switchParabolaAccelDegPerSec2: 4.5,
    },
    roll: {
      axis: "ROLL",
      current: { angleErrorDeg: -0.12, rateErrorDegPerSec: 0.15, firing: 0 },
      trail: [{ angleErrorDeg: -0.2, rateErrorDegPerSec: 0.2, firing: 0 }],
      deadbandDeg: 0.3,
      rateLimitDegPerSec: 5.0,
      switchParabolaAccelDegPerSec2: 6.2,
    },
    yaw: {
      axis: "YAW",
      current: { angleErrorDeg: -0.78, rateErrorDegPerSec: 1.4, firing: -1 },
      trail: [
        { angleErrorDeg: -0.4, rateErrorDegPerSec: 0.9, firing: -1 },
        { angleErrorDeg: -0.78, rateErrorDegPerSec: 1.4, firing: -1 },
      ],
      deadbandDeg: 0.3,
      rateLimitDegPerSec: 5.0,
      switchParabolaAccelDegPerSec2: 4.1,
    },
    wideDeadband: false,
    minImpulseMode: false,
  };
}

function makeMockKlumpp(): KlumppState {
  return {
    program: 64,
    tgoSec: 112.4,
    targetPosEnuM: [0, 0, 0],
    targetVelEnuMps: [0, 0, -0.9],
    targetAccelEnuMps2: [0, 0, 1.62],
    commandedAccelEnuMps2: [0.42, -0.15, 2.35],
    commandedThrustEnuN: [3500, -1200, 19500],
    commandedAttitude: IDENTITY_QUAT,
    commandedThrottle: 0.45,
    lpdAngleDeg: 32.5,
    lpdTargetEnuM: [-40, 12, 0],
    redesignationOffsetEnuM: [-40, 12],
    attitudeErrorDeg: [0.2, -0.4, 0.7],
  };
}

function makeMockVehicle(): VehicleState6Dof {
  return {
    missionTimeSec: 542.3,
    getSec: 369727.3,
    positionEnuM: [2400, -120, 1524],
    velocityEnuMps: [-48.2, 2.1, -18.5],
    accelerationEnuMps2: [0.4, -0.1, 0.75],
    attitude: IDENTITY_QUAT,
    angularVelocityBodyRadPerSec: [0.01, -0.02, 0.005],
    eulerAnglesRad: [0.02, -0.35, 0.05],
    altitudeM: 1524,
    terrainElevationM: 0,
    verticalSpeedMps: -18.5,
    horizontalSpeedMps: 48.25,
    slantRangeToTargetM: 2845,
    downrangeToTargetM: 2400,
    crossrangeToTargetM: -120,
    mass: {
      dryMassKg: 6890,
      totalMassKg: 8210,
      cgBodyM: [0.012, -0.004, 1.82],
      inertiaDiagKgM2: [14200, 14800, 11900],
      inertiaProductsKgM2: [12, -45, 8],
    },
    propellant: {
      dpsFuelKg: 510,
      dpsOxidizerKg: 810,
      dpsPropellantTotalKg: 1320,
      dpsPropellantInitialKg: 8200,
      dpsPropellantPct: 16.1,
      hoverSecondsRemaining: 142,
      rcsPropellantKg: 215,
      rcsPropellantInitialKg: 287,
      sloshAngleRad: [0.05, -0.03],
      lowLevelLight: false,
    },
    dps: {
      armed: true,
      ignited: true,
      throttleCmd: 0.45,
      throttleActual: 0.44,
      thrustN: 19820,
      massFlowKgPerSec: 6.45,
      ispSec: 309.4,
      gimbalPitchRad: 0.012,
      gimbalRollRad: -0.008,
      gimbalPitchCmdRad: 0.015,
      gimbalRollCmdRad: -0.005,
      chamberTempK: 2840,
      exhaustPlumeFactor: 0.44,
    },
    rcsJets: [
      {
        id: "Q1-U",
        quad: 1,
        positionBodyM: [1.5, 1.5, 2.2],
        forceDirBody: [0, 0, 1],
        thrustN: 445,
        firing: true,
        dutyCycle: 0.3,
        pulseCount: 14,
        channel: 0o5,
        bitMask: 1,
      },
      {
        id: "Q2-D",
        quad: 2,
        positionBodyM: [-1.5, 1.5, 2.2],
        forceDirBody: [0, 0, -1],
        thrustN: 0,
        firing: false,
        dutyCycle: 0,
        pulseCount: 9,
        channel: 0o5,
        bitMask: 2,
      },
    ],
    legs: [
      {
        id: 1,
        label: "FWD",
        footpadBodyM: [4.5, 0, -1.5],
        probeContact: false,
        footpadContact: false,
        strutCompressionM: 0,
        normalForceN: 0,
        groundClearanceM: 1522.5,
      },
      {
        id: 2,
        label: "PORT",
        footpadBodyM: [0, 4.5, -1.5],
        probeContact: false,
        footpadContact: false,
        strutCompressionM: 0,
        normalForceN: 0,
        groundClearanceM: 1522.5,
      },
      {
        id: 3,
        label: "AFT",
        footpadBodyM: [-4.5, 0, -1.5],
        probeContact: false,
        footpadContact: false,
        strutCompressionM: 0,
        normalForceN: 0,
        groundClearanceM: 1522.5,
      },
      {
        id: 4,
        label: "STBD",
        footpadBodyM: [0, -4.5, -1.5],
        probeContact: false,
        footpadContact: false,
        strutCompressionM: 0,
        normalForceN: 0,
        groundClearanceM: 1522.5,
      },
    ],
    imu: {
      gimbalAnglesRad: [0.1, -0.3, 0.08],
      gimbalLockWarning: false,
      sensedAccelBodyMps2: [0.1, 0.0, 2.4],
      pipaVelocityAccumMps: [0.02, 0.01, 0.04],
      pipaPulsesTotal: [1420, -85, 8920],
      bodyRatesRadPerSec: [0.01, -0.02, 0.005],
    },
    radar: {
      powered: true,
      antennaPosition: 2,
      rangeLock: true,
      velocityLock: true,
      altitudeM: 1523.4,
      slantRangeM: 1680.2,
      velocityBodyMps: [-48.1, 2.0, -18.4],
      beams: [
        {
          id: 0,
          kind: "range",
          directionEnu: [0, 0, -1],
          hitPointEnu: [2400, -120, 0],
          slantRangeM: 1680.2,
          dopplerVelMps: null,
          locked: true,
        },
        {
          id: 1,
          kind: "velocity",
          directionEnu: [0.1, 0.1, -0.99],
          hitPointEnu: [2450, -100, 0],
          slantRangeM: 1710,
          dopplerVelMps: -22.4,
          locked: true,
        },
      ],
      dataGood: true,
      signalStrength: 0.88,
    },
    contactLight: false,
    touchdownStatus: "IN_FLIGHT",
    touchdownVerticalSpeedMps: null,
    touchdownHorizontalSpeedMps: null,
    touchdownTiltDeg: null,
  };
}

function makeMockSnapshot(overrides?: Partial<ObservatorySnapshot>): ObservatorySnapshot {
  return {
    simTimeSec: 542.3,
    paused: false,
    timeScale: 1,
    phase: "P64_APPROACH",
    controlMode: "PGNS_AUTO",
    perturbations: {
      j2Gravity: true,
      coriolisAndCentrifugal: true,
      sloshDamping: true,
      cgShiftWithBurn: true,
      radarNoise: true,
      rrSlewAlarm1202: true,
      boulderFieldAtLanding: true,
    },
    vehicle: makeMockVehicle(),
    klumpp: makeMockKlumpp(),
    dap: makeMockDap(),
    agc: makeMockAgc(),
    events: [
      {
        id: "ev-1",
        missionTimeSec: 515,
        kind: "PHASE",
        severity: "info",
        title: "P64 Approach Phase",
        detail: "High Gate pitchover initiated; LPD active",
      },
    ],
    activeCrewCallout: {
      id: "crew-1",
      missionTimeSec: 540,
      getLabel: "102:42:05",
      speaker: "CDR",
      text: "Program Alarm. It's a 1202.",
      highlight: true,
    },
    trajectoryHistoryEnuM: [[3000, -120, 2000]],
    predictedTrajectoryEnuM: [[0, 0, 0]],
    perf: {
      stepMs: 2.4,
      agcCyclesPerStep: 1422,
      fpsTarget: 60,
    },
    ...overrides,
  };
}

function makeMockTerrainMeta(): TerrainPatchMeta {
  return {
    originLatDeg: 0.67408,
    originLonDeg: 23.47297,
    boundsMinEnuM: [-4000, -4000],
    boundsMaxEnuM: [4000, 4000],
    craters: [],
    nominalLandingSiteEnuM: [0, 0, 0],
    actualTranquilityBaseEnuM: [-400, 50, 0],
  };
}

function createMockRenderer(): VectorRendererHandle {
  const camState: CameraState = {
    mode: "CHASE_ORBIT",
    azimuthRad: 0,
    elevationRad: 0.3,
    distanceM: 35,
    fovDeg: 48,
    targetEnuM: [0, 0, 0],
    positionEnuM: [35, 0, 10],
  };
  return {
    resize: vi.fn(),
    updateSnapshot: vi.fn(),
    setTerrainMeta: vi.fn(),
    setCameraMode: vi.fn(),
    orbitCamera: vi.fn(),
    zoomCamera: vi.fn(),
    setOverlays: vi.fn(),
    getCameraState: () => camState,
    render: vi.fn(),
    dispose: vi.fn(),
  };
}

function createMockSimClient(): {
  client: SimClient;
  sent: SimCommand[];
  emit: (msg: WorkerToUiMessage) => void;
} {
  const sent: SimCommand[] = [];
  const listeners = new Set<SimClientListener>();

  const client: SimClient = {
    send(command: SimCommand) {
      sent.push(command);
    },
    subscribe(listener: SimClientListener) {
      listeners.add(listener);
      return () => {
        listeners.delete(listener);
      };
    },
    dispose: vi.fn(),
  };

  return {
    client,
    sent,
    emit(msg: WorkerToUiMessage) {
      for (const listener of listeners) {
        listener(msg);
      }
    },
  };
}

describe("format.ts helpers", () => {
  it("formats octal words with zero padding and masking", () => {
    expect(formatOctal(0o1202, 4)).toBe("1202");
    expect(formatOctal(0o77777, 5)).toBe("77777");
    expect(formatOctal(0o42, 5)).toBe("00042");
    expect(formatOctal(0o100001, 6)).toBe("100001");
  });

  it("decodes 15-bit ones'-complement and 16-bit AGC registers", () => {
    expect(agc15ToSigned(0o00000)).toBe(0);
    expect(agc15ToSigned(0o77777)).toBe(0);
    expect(agc15ToSigned(0o00100)).toBe(64);
    expect(agc15ToSigned(0o77776)).toBe(-1);

    expect(decodeAgc16(0o040000).overflow).toBe(1);
    expect(decodeAgc16(0o137777).overflow).toBe(-1);
    expect(decodeAgc16(0o000010)).toEqual({ signed: 8, overflow: 0 });
  });

  it("formats Apollo 11 GET, MET, and SI distances cleanly", () => {
    expect(formatGet(369185)).toBe("102:33:05");
    expect(formatGet(-5)).toBe("---:--:--");
    expect(formatMet(125.4)).toBe("T+02:05.4");
    expect(formatMet(-12.5)).toBe("T-00:12.5");
    expect(formatDistance(15240)).toBe("15.24 km");
    expect(formatDistance(1524)).toBe("1.524 km");
    expect(formatDistance(42.5)).toBe("42.50 m");
  });
});

describe("Perilune Observatory UI Components", () => {
  let container: HTMLDivElement;
  let root: Root;

  beforeEach(() => {
    container = document.createElement("div");
    document.body.appendChild(container);
    root = createRoot(container);
  });

  afterEach(() => {
    act(() => {
      root.unmount();
    });
    container.remove();
  });

  it("DskyPanel renders PROG/VERB/NOUN/R1/R2/R3, alarm badge, lamps, and dispatches DSKY_KEY commands", () => {
    const onCommand = vi.fn();
    const dsky = makeMockDsky();

    act(() => {
      root.render(<DskyPanel dsky={dsky} onCommand={onCommand} />);
    });

    expect(container.querySelector('[data-testid="dsky-prog"]')?.textContent).toBe("64");
    expect(container.querySelector('[data-testid="dsky-verb"]')?.textContent).toBe("06");
    expect(container.querySelector('[data-testid="dsky-noun"]')?.textContent).toBe("64");
    expect(container.querySelector('[data-testid="dsky-r1"]')?.textContent).toBe("01524");
    expect(container.querySelector('[data-testid="dsky-r1-sign"]')?.textContent).toBe("+");
    expect(container.querySelector('[data-testid="dsky-r2"]')?.textContent).toBe("00032");
    expect(container.querySelector('[data-testid="dsky-r2-sign"]')?.textContent).toBe("-");
    expect(container.querySelector('[data-testid="dsky-r3"]')?.textContent).toBe("00410");
    expect(container.querySelector('[data-testid="dsky-alarm-badge"]')?.textContent).toContain(
      "1202"
    );
    expect(
      container.querySelector('[data-testid="dsky-lamp-compActy"]')?.getAttribute("data-lit")
    ).toBe("true");
    expect(
      container.querySelector('[data-testid="dsky-lamp-restart"]')?.getAttribute("data-lit")
    ).toBe("true");
    expect(
      container.querySelector('[data-testid="dsky-lamp-gimbalLock"]')?.getAttribute("data-lit")
    ).toBe("false");

    const verbBtn = container.querySelector('[data-testid="dsky-key-VERB"]') as HTMLButtonElement;
    const entrBtn = container.querySelector('[data-testid="dsky-key-ENTR"]') as HTMLButtonElement;
    const macro1202 = container.querySelector(
      '[data-testid="dsky-macro-1202"]'
    ) as HTMLButtonElement;

    act(() => {
      verbBtn.click();
      entrBtn.click();
      macro1202.click();
    });

    expect(onCommand).toHaveBeenNthCalledWith(1, { type: "DSKY_KEY", key: "VERB" });
    expect(onCommand).toHaveBeenNthCalledWith(2, { type: "DSKY_KEY", key: "ENTR" });
    expect(onCommand).toHaveBeenNthCalledWith(3, { type: "INJECT_ALARM", code: 0o1202 });
  });

  it("AgcInspector renders registers, source-mapped trace rows, PC comment, and channel bits", () => {
    const agc = makeMockAgc();

    act(() => {
      root.render(<AgcInspector agc={agc} agcCyclesPerStep={1422} />);
    });

    expect(container.querySelector('[data-testid="agc-reg-A"]')?.textContent).toContain("001234");
    expect(container.querySelector('[data-testid="agc-reg-Z"]')?.textContent).toContain("4015");
    expect(container.querySelector('[data-testid="agc-current-comment"]')?.textContent).toContain(
      "Fire pitch/yaw RCS jets"
    );

    const traceRows = container.querySelectorAll('[data-testid="agc-trace-row"]');
    expect(traceRows.length).toBe(2);
    expect(traceRows[0].textContent).toContain("SERVICER");
    expect(traceRows[0].textContent).toContain("PIPAX");
    expect(traceRows[1].textContent).toContain("WRITE");

    // CH05 = 0o00125 = binary 000000001010101 (bits 1, 3, 5, 7 set -> 4 high bits)
    const ch05 = container.querySelector('[data-testid="agc-chan-CH05"]');
    expect(ch05).not.toBeNull();
    const highBits = ch05?.querySelectorAll('[data-high="true"]');
    expect(highBits?.length).toBe(4);
  });

  it("GuidanceInspector renders all 3 DAP phase-plane SVGs without NaN values", () => {
    const dap = makeMockDap();
    // Inject a pathological NaN/zero case on roll to verify resilience
    dap.roll.switchParabolaAccelDegPerSec2 = 0;
    const klumpp = makeMockKlumpp();
    const vehicle = makeMockVehicle();

    act(() => {
      root.render(<GuidanceInspector dap={dap} klumpp={klumpp} vehicle={vehicle} />);
    });

    for (const axis of ["pitch", "roll", "yaw"]) {
      const card = container.querySelector(`[data-testid="dap-phase-${axis}"]`);
      expect(card).not.toBeNull();
      const svg = card?.querySelector("svg");
      expect(svg).not.toBeNull();
      expect(svg?.innerHTML).not.toContain("NaN");
      expect(svg?.innerHTML).not.toContain("Infinity");
    }
  });

  it("App mounts cleanly with mock SimClient, updates on READY + SNAPSHOT, and forwards commands", () => {
    const mock = createMockSimClient();
    const mockRenderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => mockRenderer} />);
    });

    // Initial INIT command sent on mount
    expect(mock.sent[0]).toEqual({ type: "INIT", preset: "PDI_FULL" });

    // Emit READY + SNAPSHOT from mock worker
    const snapshot = makeMockSnapshot();
    act(() => {
      mock.emit({
        type: "READY",
        romName: "LUMINARY-099-PERILUNE",
        romVersion: "0.99",
        terrainMeta: makeMockTerrainMeta(),
      });
      mock.emit({ type: "SNAPSHOT", snapshot });
    });

    expect(container.textContent).toContain("LUMINARY-099-PERILUNE");
    expect(container.querySelector('[data-testid="phase-pill"]')?.textContent).toBe("P64 APPROACH");
    expect(container.querySelector('[data-testid="clock-get"]')?.textContent).toBe("102:42:07");
    expect(container.textContent).toContain("Program Alarm. It's a 1202.");

    // Verify transport, preset, perturbation, and DSKY commands are forwarded cleanly
    const pauseBtn = container.querySelector('[data-testid="btn-play-pause"]') as HTMLButtonElement;
    const stepCycleBtn = container.querySelector(
      '[data-testid="btn-step-cycle"]'
    ) as HTMLButtonElement;
    const perturbJ2Btn = container.querySelector(
      '[data-testid="perturb-j2Gravity"]'
    ) as HTMLButtonElement;
    const dskyProBtn = container.querySelector('[data-testid="dsky-key-PRO"]') as HTMLButtonElement;
    const presetHoverBtn = Array.from(container.querySelectorAll("button")).find(
      (b) => b.textContent === "HOVER"
    ) as HTMLButtonElement;

    act(() => {
      pauseBtn.click();
      stepCycleBtn.click();
      presetHoverBtn.click();
      perturbJ2Btn.click();
      dskyProBtn.click();
    });

    expect(mock.sent).toContainEqual({ type: "SET_PAUSED", paused: true });
    expect(mock.sent).toContainEqual({ type: "STEP_SINGLE_CYCLE" });
    expect(mock.sent).toContainEqual({ type: "LOAD_PRESET", preset: "FINAL_HOVER" });
    expect(mock.sent).toContainEqual({
      type: "SET_PERTURBATIONS",
      perturbations: { j2Gravity: false },
    });
    expect(mock.sent).toContainEqual({ type: "DSKY_KEY", key: "PRO" });

    // Verify inspector tab switching works cleanly
    const guidanceTab = container.querySelector(
      '[data-testid="tab-guidance"]'
    ) as HTMLButtonElement;
    const vehicleTab = container.querySelector('[data-testid="tab-vehicle"]') as HTMLButtonElement;

    act(() => {
      guidanceTab.click();
    });
    expect(container.querySelector('[data-testid="guidance-inspector"]')).not.toBeNull();

    act(() => {
      vehicleTab.click();
    });
    expect(container.querySelector('[data-testid="vehicle-inspector"]')).not.toBeNull();

    // Verify FDAI 8-Ball SVG rendered cleanly with zero NaN attributes
    const fdaiSvg = container.querySelector(".obs-fdai-svg");
    expect(fdaiSvg).not.toBeNull();
    expect(fdaiSvg?.innerHTML).not.toContain("NaN");

    // Verify flight actions (ENGAGE_P66, ROD_CLICK, ENGINE_STOP) and keyboard shortcuts
    const engageP66Btn = container.querySelector(
      '[data-testid="btn-engage-p66"]'
    ) as HTMLButtonElement;
    const rodPlusBtn = container.querySelector('[data-testid="btn-rod-plus"]') as HTMLButtonElement;
    const engStopBtn = container.querySelector(
      '[data-testid="btn-engine-stop"]'
    ) as HTMLButtonElement;

    const countBeforeExtra = mock.sent.length;
    act(() => {
      engageP66Btn.click();
      rodPlusBtn.click();
      engStopBtn.click();
      window.dispatchEvent(new KeyboardEvent("keydown", { code: "Space", key: " " }));
      window.dispatchEvent(new KeyboardEvent("keydown", { code: "Period", key: "." }));
    });
    const extraCmds = mock.sent.slice(countBeforeExtra);
    expect(extraCmds).toContainEqual({ type: "ENGAGE_P66" });
    expect(extraCmds).toContainEqual({ type: "ROD_CLICK", deltaClicks: 1 });
    expect(extraCmds).toContainEqual({ type: "ENGINE_STOP" });
    expect(extraCmds).toContainEqual({ type: "SET_PAUSED", paused: true });
    expect(extraCmds).toContainEqual({ type: "STEP_SINGLE_CYCLE" });
  });
});
