// @vitest-environment happy-dom

import { DEFAULT_PERTURBATIONS } from "../contracts";
import { StrictMode, act } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { App } from "../App";
import {
  AgcChannelIds,
  CISLUNAR_LOI_STAGE,
  CLASSIC_GRAPHICS_SETTINGS,
  CM_REENTRY_SPEC,
  CSM_SPEC,
  DEFAULT_GRAPHICS_SETTINGS,
  EARTH_BODY,
  EARTH_INERTIAL_FRAME_DESCRIPTOR,
  EARTH_KSC_FRAME_DESCRIPTOR,
  EARTH_RECOVERY_FRAME_DESCRIPTOR,
  IDENTITY_QUAT,
  KSC_LC39A_FRAME,
  LAUNCH_TLI_STAGE,
  LM_ASCENT_SPEC,
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  MOON_BODY,
  MOON_INERTIAL_FRAME_DESCRIPTOR,
  MOON_MU,
  MOON_OMEGA,
  MOON_RADIUS,
  POWERED_DESCENT_STAGE,
  SIVB_TLI_SPEC,
  STANDARD_G0,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  TRANQUILITY_LAT_DEG,
  type AgcSnapshot,
  type AscentRendezvousTelemetry,
  type CameraMode,
  type CameraState,
  type CislunarTelemetry,
  type DapPhasePlaneState,
  type DskyState,
  type GraphicsSettings,
  type KlumppState,
  type LaunchVehicleTelemetry,
  type LvdcSnapshot,
  type MissionContinuityTelemetry,
  type ObservatorySnapshot,
  type ReentryTelemetry,
  type SimCommand,
  type TerrainPatchMeta,
  type VectorRendererHandle,
  type VehicleState6Dof,
  type WorkerToUiMessage,
} from "../contracts";
import { createDefaultOverlayFlags } from "../renderer";
import { AgcInspector } from "./AgcInspector";
import { ControlPanel } from "./ControlPanel";
import { CrewBanner } from "./CrewBanner";
import { DskyPanel } from "./DskyPanel";
import { FdaiBall } from "./FdaiBall";
import { FlightStatsBar } from "./FlightStatsBar";
import { GuidanceInspector } from "./GuidanceInspector";
import { PHONE_TOUR } from "./guidedTour";
import { ObservatoryPopupProvider } from "./ObservatoryPopup";
import { PhoneShell } from "./PhoneShell";
import { ScaleBar } from "./ScaleBar";
import { SCALE_STEPS_M, computeScaleBar, formatScaleReferencePlane } from "./scaleBarMath";
import { TopBar } from "./TopBar";
import { VehicleInspector } from "./VehicleInspector";
import { ViewportCanvas } from "./ViewportCanvas";
import {
  GRAPHICS_SETTING_ITEMS,
  GRAPHICS_STORAGE_KEY,
  countEnabledGraphicsSettings,
  getGraphicsPresetMode,
  loadGraphicsSettings,
  saveGraphicsSettings,
} from "./graphicsSettings";
import { HELP_SECTIONS } from "./helpContent";
import {
  agc15ToSigned,
  decodeAgc16,
  formatDistance,
  formatGet,
  formatMass,
  formatMet,
  formatOctal,
  formatThrust,
} from "./format";
import { hideIntroPermanently } from "./introPreference";
import {
  HIGH_WARP_TIME_SCALES,
  MAP_FOCUS_TARGETS,
  MEDIUM_WARP_TIME_SCALES,
  MISSION_STAGES,
  camerasForStage,
  computeRecommendedCameraForMissionState,
  isEciMapAvailable,
  overlaysForStage,
  presetsForStage,
  timeScalesForStage,
} from "./missionControls";
import {
  buildAcaStickPopup,
  buildDskyDisplayPopup,
  buildDskyKeyPopup,
  buildFdaiMetricsPopup,
  buildFdaiSpherePopup,
  buildManualActionPopup,
  buildPerturbationPopup,
} from "./popupContentFlightDeck";
import { buildCsmRcsJetPopup, buildKlumppPopup } from "./popupContentInspectors";
import {
  buildAudioPopup,
  buildCrewBannerPopup,
  buildDockTogglePopup,
  buildFlightStatPopup,
  buildGraphicsButtonPopup,
  buildGraphicsItemPopup,
  buildGraphicsPresetPopup,
  buildMapFocusPopup,
  buildMapReturnChasePopup,
  buildOperationModePopup,
  buildPhasePopup,
  buildReentryCommBadgePopup,
  buildRomBadgePopup,
} from "./popupContentTopBar";
import {
  computeOrbitalFlightStats,
  formatApsisLabel,
  resolveActivePropulsion,
} from "./orbitalStats";
import type { SimClient, SimClientListener } from "./simClient";
import { STAGE_UI_META } from "./stageRegistry";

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
      switchLinearSec: 0.5,
      switchQuadSec2PerDeg: 0.3,
    },
    roll: {
      axis: "ROLL",
      current: { angleErrorDeg: -0.12, rateErrorDegPerSec: 0.15, firing: 0 },
      trail: [{ angleErrorDeg: -0.2, rateErrorDegPerSec: 0.2, firing: 0 }],
      deadbandDeg: 0.3,
      rateLimitDegPerSec: 5.0,
      switchLinearSec: 0.5,
      switchQuadSec2PerDeg: 0.3,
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
      switchLinearSec: 0.5,
      switchQuadSec2PerDeg: 0.3,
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
    stage: POWERED_DESCENT_STAGE,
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
    crew: { operationMode: "AUTO", stick: { pitch: 0, roll: 0, yaw: 0 }, lastKeypress: null },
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
    setMapFocus: vi.fn(),
    getMapFocus: vi.fn(() => "SYSTEM" as const),
    orbitCamera: vi.fn(),
    zoomCamera: vi.fn(),
    setOverlays: vi.fn(),
    setGraphicsSettings: vi.fn(),
    getGraphicsSettings: () => ({
      litSurfaces: true,
      dynamicLighting: true,
      rayMarchedAtmosphere: true,
      rayTracedShadows: true,
      volumetricPlumes: true,
      silhouetteContours: true,
      proceduralSurfaceFx: true,
      hdrFilmicBloom: true,
    }),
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

beforeEach(hideIntroPermanently);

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
    expect(formatGet(-5)).toBe("-000:00:05");
    expect(formatGet(-0.1)).toBe("-000:00:01");
    expect(formatGet(NaN)).toBe("---:--:--");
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
      '[data-testid="dsky-macro-rr-overload"]'
    ) as HTMLButtonElement;

    act(() => {
      verbBtn.click();
      entrBtn.click();
      macro1202.click();
    });

    expect(onCommand).toHaveBeenNthCalledWith(1, { type: "DSKY_KEY", key: "VERB" });
    expect(onCommand).toHaveBeenNthCalledWith(2, { type: "DSKY_KEY", key: "ENTR" });
    expect(onCommand).toHaveBeenNthCalledWith(3, { type: "INJECT_RR_OVERLOAD" });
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
    dap.roll.switchLinearSec = 0;
    dap.roll.switchQuadSec2PerDeg = 0;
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

    // Initial INIT command sent on mount defaults to Saturn V Full Mission
    expect(mock.sent[0]).toEqual({
      type: "INIT",
      stageId: "LAUNCH_TLI",
      preset: "FULL_MISSION",
    });

    // Emit READY + SNAPSHOT from mock worker (switching to Powered Descent stage)
    const snapshot = makeMockSnapshot();
    act(() => {
      mock.emit({
        type: "READY",
        romName: "LUMINARY-099-PERILUNE",
        romVersion: "0.99",
        terrainMeta: makeMockTerrainMeta(),
        stage: POWERED_DESCENT_STAGE,
      });
      mock.emit({ type: "SNAPSHOT", snapshot });
    });

    expect(container.textContent).toContain("LUMINARY-099-PERILUNE");
    expect(container.querySelector('[data-testid="phase-pill"]')?.textContent).toBe("P64 APPROACH");
    expect(container.querySelector('[data-testid="clock-get"]')?.textContent).toBe("102:42:07");
    expect(container.textContent).toContain("Program Alarm. It's a 1202.");

    // Verify transport, preset, perturbation (inside collapsible Physics Lab), and DSKY commands
    const pauseBtn = container.querySelector('[data-testid="btn-play-pause"]') as HTMLButtonElement;
    const stepCycleBtn = container.querySelector(
      '[data-testid="btn-step-cycle"]'
    ) as HTMLButtonElement;
    const labToggleBtn = container.querySelector(
      '[data-testid="btn-toggle-physics-lab"]'
    ) as HTMLButtonElement;
    const dskyProBtn = container.querySelector('[data-testid="dsky-key-PRO"]') as HTMLButtonElement;
    const presetHoverBtn = Array.from(container.querySelectorAll("button")).find(
      (b) => b.textContent === "HOVER"
    ) as HTMLButtonElement;

    act(() => {
      labToggleBtn.click();
    });
    const perturbJ2Btn = container.querySelector(
      '[data-testid="perturb-j2Gravity"]'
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

    // Starts in AUTO mode (AGC live mirror, no manual button strip)
    expect(container.querySelector('[data-testid="ctrl-authority-badge"]')?.textContent).toBe(
      "AUTO MIRROR"
    );
    expect(container.querySelector('[data-testid="manual-controls-strip"]')).toBeNull();
    expect(container.querySelector('[data-testid="vector-aca-stick"]')).not.toBeNull();

    // Switch to MANUAL mode to unlock pilot controls (P66, ROD, ENG STOP)
    const manualToggleBtn = container.querySelector(
      '[data-testid="mode-toggle-manual"]'
    ) as HTMLButtonElement;
    act(() => {
      manualToggleBtn.click();
    });
    expect(mock.sent).toContainEqual({ type: "SET_OPERATION_MODE", mode: "MANUAL" });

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

  it("ViewportCanvas invokes rendererFactory once across repeated snapshots and disposes on unmount", () => {
    const renderer = createMockRenderer();
    const factory = vi.fn(() => renderer);
    const overlays = createDefaultOverlayFlags();
    const snap1 = makeMockSnapshot({ simTimeSec: 10 });
    const snap2 = makeMockSnapshot({ simTimeSec: 11 });

    act(() => {
      root.render(
        <ViewportCanvas
          snapshot={snap1}
          terrainMeta={makeMockTerrainMeta()}
          cameraMode="CHASE_ORBIT"
          overlays={overlays}
          rendererFactory={factory}
        />
      );
    });

    act(() => {
      root.render(
        <ViewportCanvas
          snapshot={snap2}
          terrainMeta={makeMockTerrainMeta()}
          cameraMode="SURFACE_TRACK"
          overlays={{ ...overlays, bloomGlow: false }}
          rendererFactory={factory}
        />
      );
    });

    expect(factory).toHaveBeenCalledTimes(1);
    expect(renderer.updateSnapshot).toHaveBeenCalledWith(snap1);
    expect(renderer.updateSnapshot).toHaveBeenCalledWith(snap2);
    expect(renderer.setCameraMode).toHaveBeenCalledWith("SURFACE_TRACK");

    act(() => {
      root.unmount();
    });
    expect(renderer.dispose).toHaveBeenCalledTimes(1);
    // Re-create root so afterEach unmount stays clean
    root = createRoot(container);
  });

  it("StrictMode double-mount disposes cleanly and leaves active subscription intact", () => {
    const mock = createMockSimClient();
    const renderers: VectorRendererHandle[] = [];
    const factory = vi.fn(() => {
      const r = createMockRenderer();
      renderers.push(r);
      return r;
    });

    act(() => {
      root.render(
        <StrictMode>
          <App simClient={mock.client} rendererFactory={factory} />
        </StrictMode>
      );
    });

    // StrictMode runs setup -> cleanup -> setup in dev/test
    expect(factory.mock.calls.length).toBeGreaterThanOrEqual(2);
    expect(renderers[0].dispose).toHaveBeenCalledTimes(1);

    // Live subscription still receives READY + SNAPSHOT
    act(() => {
      mock.emit({
        type: "READY",
        romName: "LUMINARY-STRICT",
        romVersion: "0.99",
        terrainMeta: makeMockTerrainMeta(),
        stage: POWERED_DESCENT_STAGE,
      });
    });
    expect(container.textContent).toContain("LUMINARY-STRICT");

    act(() => {
      root.unmount();
    });
    expect(renderers[renderers.length - 1].dispose).toHaveBeenCalledTimes(1);
    root = createRoot(container);
  });

  it("manual W/S/A/D/Q/E keys are ignored in AUTO, active in MANUAL, reset on keyup/blur, and do not hijack <input>", () => {
    const mock = createMockSimClient();
    const mockRenderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => mockRenderer} />);
    });

    // In default AUTO mode, flight stick keys do not disturb the AGC
    const beforeAuto = mock.sent.length;
    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "w" }));
    });
    expect(mock.sent.slice(beforeAuto)).toEqual([]);

    // Switch to MANUAL mode
    const manualBtn = container.querySelector(
      '[data-testid="mode-toggle-manual"]'
    ) as HTMLButtonElement;
    act(() => {
      manualBtn.click();
    });

    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "w" }));
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "d" }));
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "q" }));
    });
    expect(mock.sent).toContainEqual({
      type: "SET_MANUAL_INPUT",
      input: { pitchRateCmd: 1, rollRateCmd: 1, yawRateCmd: -1 },
    });

    act(() => {
      window.dispatchEvent(new KeyboardEvent("keyup", { key: "w" }));
    });
    expect(mock.sent[mock.sent.length - 1]).toEqual({
      type: "SET_MANUAL_INPUT",
      input: { pitchRateCmd: 0, rollRateCmd: 1, yawRateCmd: -1 },
    });

    // Window blur resets all held manual axes back to 0
    act(() => {
      window.dispatchEvent(new Event("blur"));
    });
    expect(mock.sent[mock.sent.length - 1]).toEqual({
      type: "SET_MANUAL_INPUT",
      input: { pitchRateCmd: 0, rollRateCmd: 0, yawRateCmd: 0 },
    });

    // Focused <input> must not trigger global shortcuts
    const input = document.createElement("input");
    container.appendChild(input);
    const beforeInputKeys = mock.sent.length;
    act(() => {
      input.dispatchEvent(new KeyboardEvent("keydown", { key: "w", bubbles: true }));
      input.dispatchEvent(new KeyboardEvent("keydown", { code: "Space", key: " ", bubbles: true }));
      input.dispatchEvent(new KeyboardEvent("keydown", { key: ".", bubbles: true }));
    });
    expect(mock.sent.length).toBe(beforeInputKeys);
  });

  it("DskyPanel paces V37E 66E macro keys, cancels on re-click, and clears timers on unmount", () => {
    vi.useFakeTimers();
    try {
      const onCommand = vi.fn();
      act(() => {
        root.render(<DskyPanel dsky={makeMockDsky()} onCommand={onCommand} />);
      });

      const macroBtn = container.querySelector(
        '[data-testid="dsky-macro-v37e66e"]'
      ) as HTMLButtonElement;

      act(() => {
        macroBtn.click();
      });

      // Only the 0 ms key fires immediately after 0 ms tick; keys are NOT all fired synchronously
      expect(onCommand).not.toHaveBeenCalled();

      act(() => {
        vi.advanceTimersByTime(0);
      });
      expect(onCommand).toHaveBeenCalledTimes(1);
      expect(onCommand).toHaveBeenLastCalledWith({ type: "DSKY_KEY", key: "VERB" });

      act(() => {
        vi.advanceTimersByTime(140);
      });
      expect(onCommand).toHaveBeenCalledTimes(3);
      expect(onCommand).toHaveBeenNthCalledWith(2, { type: "DSKY_KEY", key: "3" });
      expect(onCommand).toHaveBeenNthCalledWith(3, { type: "DSKY_KEY", key: "7" });

      // Re-clicking restarts and cancels remaining prior timers
      onCommand.mockClear();
      act(() => {
        macroBtn.click();
        vi.advanceTimersByTime(500);
      });
      expect(onCommand.mock.calls.map((c) => c[0])).toEqual([
        { type: "DSKY_KEY", key: "VERB" },
        { type: "DSKY_KEY", key: "3" },
        { type: "DSKY_KEY", key: "7" },
        { type: "DSKY_KEY", key: "ENTR" },
        { type: "DSKY_KEY", key: "6" },
        { type: "DSKY_KEY", key: "6" },
        { type: "DSKY_KEY", key: "ENTR" },
      ]);

      // Unmounting mid-sequence cancels all pending timers cleanly
      onCommand.mockClear();
      act(() => {
        macroBtn.click();
        vi.advanceTimersByTime(70);
      });
      expect(onCommand).toHaveBeenCalledTimes(2);

      act(() => {
        root.unmount();
        vi.advanceTimersByTime(1000);
      });
      expect(onCommand).toHaveBeenCalledTimes(2);
      root = createRoot(container);
    } finally {
      vi.useRealTimers();
    }
  });

  it("AgcInspector highlights changed erasable words, orders 15-bit LEDs MSB->LSB, and formats 6-octal A", () => {
    const agc1 = makeMockAgc();
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <AgcInspector agc={agc1} agcCyclesPerStep={1422} />
        </ObservatoryPopupProvider>
      );
    });

    // Verify 6-digit A register formatting in trace row (0o00101 -> "000101")
    const firstTraceRow = container.querySelector('[data-testid="agc-trace-row"]');
    expect(firstTraceRow?.textContent).toContain("000101/77770");

    // Verify BB custom Observatory popup decodes FB / EB (0o34001 >> 10 = 0o16, low 3 bits = 1)
    const bbCell = container.querySelector('[data-testid="agc-reg-BB"]') as HTMLElement;
    expect(bbCell.getAttribute("title")).toBeNull();
    act(() => {
      bbCell.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    const bbPopup = document.body.querySelector('[data-testid="observatory-popup"]');
    expect(bbPopup?.textContent).toContain("FB 16 / EB 1");
    expect(bbPopup?.textContent).toContain("WHAT");
    expect(bbPopup?.textContent).toContain("READ");
    expect(bbPopup?.textContent).toContain("NOW");
    expect(bbPopup?.textContent).toContain("MEANS");

    // Verify CH05 15-bit LED strip orders MSB (bit 15) -> LSB (bit 1)
    const ch05Bits = Array.from(
      container.querySelectorAll('[data-testid="agc-chan-CH05"] .obs-bit')
    );
    expect(ch05Bits.length).toBe(15);
    expect(ch05Bits[0].getAttribute("data-bit")).toBe("15");
    expect(ch05Bits[14].getAttribute("data-bit")).toBe("1");
    // 0o00125 has bit 1 high and bit 15 low
    expect(ch05Bits[0].getAttribute("data-high")).toBe("false");
    expect(ch05Bits[14].getAttribute("data-high")).toBe("true");

    // Mutate erasable word index 2 and verify .is-changed highlights only index 2
    const agc2: AgcSnapshot = {
      ...agc1,
      erasableSample: agc1.erasableSample.map((w, i) => (i === 2 ? 0o54321 : w)),
    };
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <AgcInspector agc={agc2} agcCyclesPerStep={1422} />
        </ObservatoryPopupProvider>
      );
    });

    const words = Array.from(
      container.querySelectorAll('[data-testid="agc-erasable-matrix"] .obs-core-word')
    );
    expect(words[2].classList.contains("is-changed")).toBe(true);
    expect(words[0].classList.contains("is-changed")).toBe(false);
  });

  it("FdaiBall projects non-identity pitched/rolled attitude and handles zero-norm quaternion without NaN", () => {
    // 45 deg pitch + 30 deg roll unnormalized quaternion
    const pitchedRolled = [1.8, 0.45, -0.72, 0.25] as const;
    act(() => {
      root.render(
        <FdaiBall
          attitude={pitchedRolled}
          eulerAnglesRad={[0.5, -0.78, 0.1]}
          imu={makeMockVehicle().imu}
          attitudeErrorDeg={[4, -6, 3]}
        />
      );
    });

    const svg = container.querySelector(".obs-fdai-svg");
    expect(svg).not.toBeNull();
    expect(svg?.innerHTML).not.toContain("NaN");
    expect(svg?.querySelectorAll("path").length).toBeGreaterThan(5);

    // Zero-norm quaternion falls back cleanly to identity with zero NaN
    act(() => {
      root.render(
        <FdaiBall
          attitude={[0, 0, 0, 0]}
          eulerAnglesRad={[0, 0, 0]}
          imu={makeMockVehicle().imu}
          attitudeErrorDeg={[0, 0, 0]}
        />
      );
    });
    expect(container.querySelector(".obs-fdai-svg")?.innerHTML).not.toContain("NaN");
  });

  it("App displays worker ERROR banner, allows dismissing, and closes LAYERS popover on Escape", () => {
    const mock = createMockSimClient();
    const mockRenderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => mockRenderer} />);
    });

    act(() => {
      mock.emit({ type: "ERROR", message: "Simulated worker fault" });
    });

    const alert = container.querySelector('[data-testid="worker-error"]');
    expect(alert).not.toBeNull();
    expect(alert?.textContent).toContain("Simulated worker fault");

    const dismissBtn = alert?.querySelector("button") as HTMLButtonElement;
    act(() => {
      dismissBtn.click();
    });
    expect(container.querySelector('[data-testid="worker-error"]')).toBeNull();

    // Open LAYERS dialog popover and close via Escape key
    const layersBtn = Array.from(container.querySelectorAll("button")).find((b) =>
      b.textContent?.startsWith("LAYERS")
    ) as HTMLButtonElement;
    act(() => {
      layersBtn.click();
    });
    expect(container.querySelector('[role="dialog"]')).not.toBeNull();

    act(() => {
      document.dispatchEvent(new KeyboardEvent("keydown", { key: "Escape" }));
    });
    expect(container.querySelector('[role="dialog"]')).toBeNull();
  });

  it("TopBar AUTO time scale button renders live multiplier, dispatches SET_AUTO_TIME_SCALE, and switches cleanly to manual scale", () => {
    const mock = createMockSimClient();
    const mockRenderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => mockRenderer} />);
    });

    // Default AUTO warp with timeScale = 1 -> "AUTO 1×"
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({ timeScale: 1, autoTimeScale: true }),
      });
    });

    const autoBtn = container.querySelector(
      '[data-testid="btn-time-scale-auto"]'
    ) as HTMLButtonElement;
    const scale1Btn = container.querySelector(
      '[data-testid="btn-time-scale-1"]'
    ) as HTMLButtonElement;
    const scale4Btn = container.querySelector(
      '[data-testid="btn-time-scale-4"]'
    ) as HTMLButtonElement;
    const scale8Btn = container.querySelector(
      '[data-testid="btn-time-scale-8"]'
    ) as HTMLButtonElement;

    expect(autoBtn).not.toBeNull();
    expect(autoBtn.textContent).toBe("AUTO 1×");
    expect(autoBtn.classList.contains("is-active-auto")).toBe(true);
    expect(autoBtn.getAttribute("aria-pressed")).toBe("true");
    expect(scale1Btn.classList.contains("is-active")).toBe(false);
    expect(scale1Btn.getAttribute("aria-pressed")).toBe("false");

    // Adaptive AUTO warp ramps to 8× -> "AUTO 8×"
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({ timeScale: 8, autoTimeScale: true }),
      });
    });
    expect(autoBtn.textContent).toBe("AUTO 8×");
    expect(autoBtn.classList.contains("is-active-auto")).toBe(true);
    expect(scale8Btn.classList.contains("is-active")).toBe(false);

    // Fractional adaptive AUTO warp -> "AUTO 1.5×"
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({ timeScale: 1.5, autoTimeScale: true }),
      });
    });
    expect(autoBtn.textContent).toBe("AUTO 1.5×");

    // Clicking AUTO dispatches SET_AUTO_TIME_SCALE enabled: true
    act(() => {
      autoBtn.click();
    });
    expect(mock.sent).toContainEqual({ type: "SET_AUTO_TIME_SCALE", enabled: true });

    // Clicking a manual multiplier dispatches SET_TIME_SCALE
    act(() => {
      scale4Btn.click();
    });
    expect(mock.sent).toContainEqual({ type: "SET_TIME_SCALE", timeScale: 4 });

    // Worker confirms manual mode (autoTimeScale: false, timeScale: 4)
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({ timeScale: 4, autoTimeScale: false }),
      });
    });
    expect(autoBtn.textContent).toBe("AUTO");
    expect(autoBtn.classList.contains("is-active-auto")).toBe(false);
    expect(autoBtn.getAttribute("aria-pressed")).toBe("false");
    expect(scale4Btn.classList.contains("is-active")).toBe(true);
    expect(scale4Btn.getAttribute("aria-pressed")).toBe("true");
  });

  it("AgcInspector keeps static comment box when currentLocation is null and static structure across 3 vs 4 waitlist entries", () => {
    const baseAgc = makeMockAgc();
    const agcNullLoc: AgcSnapshot = {
      ...baseAgc,
      currentLocation: null,
      channels: {
        ...baseAgc.channels,
        recentWrites: [],
      },
      waitlist: [
        {
          id: "wl-1",
          routine: "SERVICER",
          address: 0o4210,
          ticksRemaining: 12,
          priority: 1,
          active: true,
        },
        {
          id: "wl-2",
          routine: "DAPEXEC",
          address: 0o4500,
          ticksRemaining: 4,
          priority: 2,
          active: false,
        },
        {
          id: "wl-3",
          routine: "DSKYUPD",
          address: 0o5100,
          ticksRemaining: 20,
          priority: 3,
          active: false,
        },
      ],
    };

    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <AgcInspector agc={agcNullLoc} agcCyclesPerStep={1422} />
        </ObservatoryPopupProvider>
      );
    });

    const commentBox = container.querySelector('[data-testid="agc-current-comment"]');
    expect(commentBox).not.toBeNull();
    expect(commentBox?.classList.contains("is-empty")).toBe(true);
    expect(commentBox?.textContent).toBe("—");

    const chanWritesBox = container.querySelector('[data-testid="agc-chan-writes"]');
    expect(chanWritesBox).not.toBeNull();
    expect(chanWritesBox?.textContent).toContain("NO RECENT CHANNEL WRITES");

    const waitlistWrap = container.querySelector('[data-testid="agc-waitlist-wrap"]');
    expect(waitlistWrap).not.toBeNull();
    expect(waitlistWrap?.classList.contains("obs-table-wrap--short")).toBe(true);
    expect(container.querySelectorAll('[data-testid="agc-waitlist-row"]').length).toBe(3);
    expect(waitlistWrap?.querySelectorAll("colgroup col").length).toBe(4);

    const traceTable = container.querySelector('[data-testid="agc-trace-table"]');
    expect(traceTable?.querySelectorAll("colgroup col").length).toBe(7);

    // Transition from 3 -> 4 waitlist entries and non-null currentLocation
    const agcFourWaitlist: AgcSnapshot = {
      ...agcNullLoc,
      currentLocation: baseAgc.currentLocation,
      waitlist: [
        ...agcNullLoc.waitlist,
        {
          id: "wl-4",
          routine: "T6RUPT",
          address: 0o5300,
          ticksRemaining: 2,
          priority: 1,
          active: true,
        },
      ],
    };

    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <AgcInspector agc={agcFourWaitlist} agcCyclesPerStep={1422} />
        </ObservatoryPopupProvider>
      );
    });

    const commentBoxPopulated = container.querySelector(
      '[data-testid="agc-current-comment"]'
    ) as HTMLElement;
    expect(commentBoxPopulated).toBe(commentBox);
    expect(commentBoxPopulated?.classList.contains("is-empty")).toBe(false);
    expect(commentBoxPopulated.getAttribute("title")).toBeNull();
    act(() => {
      commentBoxPopulated.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    const commentPopup = document.body.querySelector('[data-testid="observatory-popup"]');
    expect(commentPopup?.textContent).toContain("Fire pitch/yaw RCS jets from phase-plane law");
    expect(container.querySelector('[data-testid="agc-waitlist-wrap"]')).toBe(waitlistWrap);
    expect(container.querySelectorAll('[data-testid="agc-waitlist-row"]').length).toBe(4);
  });

  it("renders both FlightStatsBar and ScaleBar cleanly inside App", () => {
    const mock = createMockSimClient();
    const renderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => renderer} />);
    });

    act(() => {
      mock.emit({
        type: "READY",
        romName: "LUMINARY-099-PERILUNE",
        romVersion: "099",
        terrainMeta: makeMockTerrainMeta(),
        stage: POWERED_DESCENT_STAGE,
      });
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot(),
      });
    });

    const statsBar = container.querySelector('[data-testid="flight-stats-bar"]');
    expect(statsBar).not.toBeNull();
    expect(statsBar?.textContent).toContain("VEL");
    expect(statsBar?.textContent).toContain("ALT");
    expect(statsBar?.textContent).toContain("TGT");
    expect(statsBar?.textContent).toContain("THR");
    expect(statsBar?.textContent).toContain("FUEL");
    expect(statsBar?.textContent).toContain("ΔV");
    // Mock vehicle at [2400, -120] vs mock Tranquility Base [-400, 50] => hypot(2800, 170) = 2.81 km
    expect(container.querySelector('[data-testid="fs-target"]')?.textContent).toContain("2.81 km");

    const scaleBar = container.querySelector('[data-testid="scale-bar"]');
    expect(scaleBar).not.toBeNull();
    expect(container.querySelector('[data-testid="scale-bar-label"]')?.textContent).toMatch(
      /^\d+(\.\d+)?\s(m|km)$/
    );
    expect(container.querySelector('[data-testid="scale-bar-caption"]')?.textContent).toContain(
      "CAM 35.0 m"
    );
    expect(container.querySelector('[data-testid="scale-bar-surf"]')?.textContent).toContain(
      "SURF ≈"
    );
  });

  it("ViewportCanvas throttles and deduplicates onCameraChange when camera is steady", () => {
    const onCameraChange = vi.fn();
    let mode: CameraMode = "CHASE_ORBIT";
    let distanceM = 18.5;
    const renderer: VectorRendererHandle = {
      ...createMockRenderer(),
      setCameraMode: vi.fn((m: CameraMode) => {
        mode = m;
      }),
      getCameraState: () => ({
        mode,
        azimuthRad: 0,
        elevationRad: 0.34,
        distanceM,
        fovDeg: 46,
        targetEnuM: [0, 0, 0],
        positionEnuM: [distanceM, 0, 6],
      }),
    };

    const rafCallbacks: FrameRequestCallback[] = [];
    const rafSpy = vi
      .spyOn(window, "requestAnimationFrame")
      .mockImplementation((cb: FrameRequestCallback) => {
        rafCallbacks.push(cb);
        return rafCallbacks.length;
      });
    const cancelSpy = vi.spyOn(window, "cancelAnimationFrame").mockImplementation(() => {});

    try {
      act(() => {
        root.render(
          <ViewportCanvas
            snapshot={null}
            terrainMeta={null}
            cameraMode="CHASE_ORBIT"
            overlays={createDefaultOverlayFlags()}
            rendererFactory={() => renderer}
            onCameraChange={onCameraChange}
          />
        );
      });

      // Initial mount emits once
      const baseNow = performance.now();
      expect(onCameraChange).toHaveBeenCalledTimes(1);
      expect(onCameraChange.mock.calls[0]?.[0].distanceM).toBe(18.5);

      // Tiny sub-0.5% jitter over many frames triggers zero extra emits
      distanceM = 18.54;
      act(() => {
        rafCallbacks.at(-1)?.(baseNow + 100);
        rafCallbacks.at(-1)?.(baseNow + 200);
      });
      expect(onCameraChange).toHaveBeenCalledTimes(1);

      // Meaningful zoom within 66 ms throttle window is deferred
      distanceM = 42.0;
      act(() => {
        rafCallbacks.at(-1)?.(baseNow + 20);
      });
      expect(onCameraChange).toHaveBeenCalledTimes(1);

      // Meaningful zoom (>0.5% delta) past throttle window emits cleanly
      act(() => {
        rafCallbacks.at(-1)?.(baseNow + 300);
      });
      expect(onCameraChange).toHaveBeenCalledTimes(2);
      expect(onCameraChange.mock.calls[1]?.[0].distanceM).toBe(42.0);
    } finally {
      rafSpy.mockRestore();
      cancelSpy.mockRestore();
    }
  });
});

describe("computeOrbitalFlightStats (Kerbal HUD orbital & propulsion math)", () => {
  it("computes exact Ap ≈ 15.24 km and Pe ≈ 15.24 km for a circular lunar orbit at 15.24 km altitude", () => {
    const altM = 15_240;
    const r = MOON_RADIUS + altM;
    const vCircInertial = Math.sqrt(MOON_MU / r); // ~1,672.54 m/s
    // Compensate for lunar eastward spin Omega * r * cos(lat) so inertial westward speed is exact v_circ
    const spinEastMps = MOON_OMEGA * Math.cos((TRANQUILITY_LAT_DEG * Math.PI) / 180) * r;
    const vEnuWest = -(vCircInertial + spinEastMps);

    const vehicle: VehicleState6Dof = {
      ...makeMockVehicle(),
      positionEnuM: [0, 0, altM],
      velocityEnuMps: [vEnuWest, 0, 0],
      altitudeM: altM,
      verticalSpeedMps: 0,
      horizontalSpeedMps: Math.abs(vEnuWest),
      mass: {
        ...makeMockVehicle().mass,
        dryMassKg: 6_895,
        totalMassKg: 15_095,
      },
      propellant: {
        ...makeMockVehicle().propellant,
        dpsPropellantTotalKg: 8_200,
        dpsPropellantPct: 100,
      },
      dps: {
        ...makeMockVehicle().dps,
        thrustN: 45_040,
        ispSec: 311,
      },
      touchdownStatus: "IN_FLIGHT",
    };

    const stats = computeOrbitalFlightStats(vehicle, [0, 0, 0]);

    expect(stats.orbitRegime).toBe("ORBITAL");
    expect(stats.isSurface).toBe(false);
    expect(stats.isSuborbital).toBe(false);
    expect(stats.apoapsisM).not.toBeNull();
    expect(stats.periapsisM).not.toBeNull();
    expect((stats.apoapsisM ?? 0) / 1000).toBeCloseTo(15.24, 2);
    expect((stats.periapsisM ?? 0) / 1000).toBeCloseTo(15.24, 2);
    expect(stats.eccentricity ?? 1).toBeLessThan(1e-4);

    // Westward equatorial Apollo orbit is retrograde (~179.3 deg relative to lunar North pole)
    expect(stats.inclinationDeg).not.toBeNull();
    expect(stats.inclinationDeg ?? 0).toBeCloseTo(180 - TRANQUILITY_LAT_DEG, 1);
    expect(stats.isRetrograde).toBe(true);

    // Exact Tsiolkovsky delta-V: Isp * g0 * ln(m_total / m_dry)
    const expectedDv = 311 * STANDARD_G0 * Math.log(15_095 / 6_895);
    expect(stats.remainingDeltaVMps).toBeCloseTo(expectedDv, 4);

    // Exact live lunar TWR: thrustN / (totalMassKg * (MOON_MU / r^2))
    const gLocal = MOON_MU / (r * r);
    const expectedTwr = 45_040 / (15_095 * gLocal);
    expect(stats.lunarTwr).toBeCloseTo(expectedTwr, 6);
  });

  it("computes Apollo 11 PDI 15.24 km / 1,695 m/s descent orbit perilune, target range, and bearing", () => {
    const altM = 15_240;
    const vehicle: VehicleState6Dof = {
      ...makeMockVehicle(),
      positionEnuM: [478_100, 0, altM - 67_000], // Curved sphere uprange East
      velocityEnuMps: [-1_695, 0, 0],
      altitudeM: altM,
      verticalSpeedMps: 0,
      horizontalSpeedMps: 1_695,
      touchdownStatus: "IN_FLIGHT",
    };

    const stats = computeOrbitalFlightStats(vehicle, [0, 0, 0]);
    expect(stats.targetDistanceM).toBeCloseTo(478_100, 1);
    expect(stats.targetBearingDeg).toBeCloseTo(270, 2);
    expect(stats.targetCardinal).toBe("W");

    // Verify 15.24 km / 1,695 m/s perilune directly over datum yields Pe ≈ 15.24 km & elliptical Ap
    const periluneVehicle: VehicleState6Dof = {
      ...vehicle,
      positionEnuM: [0, 0, altM],
      velocityEnuMps: [-1_695, 0, 0],
    };
    const pdiStats = computeOrbitalFlightStats(periluneVehicle, [0, 0, 0]);
    expect(pdiStats.orbitRegime).toBe("ORBITAL");
    expect((pdiStats.periapsisM ?? 0) / 1000).toBeCloseTo(15.24, 1);
    expect((pdiStats.apoapsisM ?? 0) / 1000).toBeGreaterThan(80);
    expect((pdiStats.apoapsisM ?? 0) / 1000).toBeLessThan(105);
  });

  it("classifies braking descent as SUBORBITAL and formats Pe as SUB", () => {
    const vehicle = makeMockVehicle(); // alt 1524 m, speed ~51.7 m/s
    const stats = computeOrbitalFlightStats(vehicle, [0, 0, 0]);

    expect(stats.orbitRegime).toBe("SUBORBITAL");
    expect(stats.isSuborbital).toBe(true);
    expect(stats.periapsisM ?? 0).toBeLessThan(0);
    expect(formatApsisLabel(stats.periapsisM, "Pe", stats.orbitRegime)).toBe("SUB");
    // Exact horizontal distance hypot(2400, -120)
    expect(stats.targetDistanceM).toBeCloseTo(Math.hypot(2400, -120), 6);
  });

  it("handles landed / stationary and degenerate inputs safely with zero NaNs", () => {
    const landedVehicle: VehicleState6Dof = {
      ...makeMockVehicle(),
      positionEnuM: [12.4, -6.8, 0],
      velocityEnuMps: [0, 0, 0],
      altitudeM: 0,
      verticalSpeedMps: 0,
      horizontalSpeedMps: 0,
      dps: {
        ...makeMockVehicle().dps,
        ignited: false,
        thrustN: 0,
      },
      propellant: {
        ...makeMockVehicle().propellant,
        dpsPropellantTotalKg: 0,
        dpsPropellantPct: 0,
      },
      touchdownStatus: "LANDED_NOMINAL",
    };

    const stats = computeOrbitalFlightStats(landedVehicle, [0, 0, 0]);
    expect(stats.isSurface).toBe(true);
    expect(stats.orbitRegime).toBe("SURFACE");
    expect(stats.apoapsisM).toBeNull();
    expect(stats.periapsisM).toBeNull();
    expect(stats.inclinationDeg).toBeNull();
    expect(stats.surfaceSpeedMps).toBe(0);
    expect(stats.lunarTwr).toBe(0);
    expect(stats.remainingDeltaVMps).toBe(0);
    expect(stats.targetDistanceM).toBeCloseTo(Math.hypot(12.4, -6.8), 6);
    expect(formatApsisLabel(stats.apoapsisM, "Ap", stats.orbitRegime)).toBe("SURFACE");

    // Verify zero NaNs across all numeric fields
    for (const value of Object.values(stats)) {
      if (typeof value === "number") {
        expect(Number.isNaN(value)).toBe(false);
        expect(Number.isFinite(value)).toBe(true);
      }
    }

    // Degenerate NaN vehicle inputs still produce finite zero-NaN outputs
    const nanVehicle: VehicleState6Dof = {
      ...landedVehicle,
      positionEnuM: [Number.NaN, Number.POSITIVE_INFINITY, Number.NaN],
      velocityEnuMps: [Number.NaN, 0, Number.NaN],
      mass: { ...landedVehicle.mass, totalMassKg: 0, dryMassKg: 0 },
      touchdownStatus: "IN_FLIGHT",
    };
    const safeStats = computeOrbitalFlightStats(nanVehicle, [0, 0, 0]);
    for (const value of Object.values(safeStats)) {
      if (typeof value === "number") {
        expect(Number.isNaN(value)).toBe(false);
        expect(Number.isFinite(value)).toBe(true);
      }
    }
  });

  it("computes Earth parking-orbit Ap/Pe/TWR cleanly when given an EARTH reference frame", () => {
    const altM = 185_000; // Apollo 11 100 nmi Earth parking orbit
    const r = EARTH_BODY.radiusM + altM;
    const vCirc = Math.sqrt(EARTH_BODY.muM3PerS2 / r);
    const earthFrame = {
      id: "EARTH_INERTIAL" as const,
      bodyId: "EARTH" as const,
      kind: "BODY_INERTIAL" as const,
      originLatDeg: KSC_LC39A_FRAME.latDeg,
      originLonDeg: KSC_LC39A_FRAME.lonDeg,
      label: "Earth Inertial",
    };

    const vehicle: VehicleState6Dof = {
      ...makeMockVehicle(),
      positionEnuM: [r, 0, 0],
      velocityEnuMps: [
        0,
        vCirc * Math.cos((32.5 * Math.PI) / 180),
        vCirc * Math.sin((32.5 * Math.PI) / 180),
      ],
      altitudeM: altM,
      touchdownStatus: "IN_FLIGHT",
    };

    const stats = computeOrbitalFlightStats(vehicle, [0, 0, 0], earthFrame);
    expect(stats.orbitRegime).toBe("ORBITAL");
    expect(stats.apoapsisM).not.toBeNull();
    expect(stats.periapsisM).not.toBeNull();
    expect(stats.apoapsisM!).toBeCloseTo(altM, -2);
    expect(stats.periapsisM!).toBeCloseTo(altM, -2);
    expect(stats.inclinationDeg!).toBeCloseTo(32.5, 1);
    expect(stats.isRetrograde).toBe(false);
    expect(stats.localGravityMps2).toBeCloseTo(EARTH_BODY.muM3PerS2 / (r * r), 4);
  });
});

describe("computeScaleBar (1-2-5 zoom-aware metric scale bar)", () => {
  it("selects exact 1-2-5 metric steps landing inside ~64-148 px from 18 m close-up to 200 km orbital view", () => {
    const sampleDistancesM = [4.5, 18, 18.5, 45, 120, 380, 1_200, 5_000, 18_000, 60_000, 200_000];
    const fovDeg = 46;
    const viewportHeightPx = 900;

    let prevStep = 0;
    for (const distM of sampleDistancesM) {
      const m = computeScaleBar(distM, fovDeg, viewportHeightPx);
      expect(SCALE_STEPS_M).toContain(m.stepMeters);
      expect(m.widthPx).toBeGreaterThanOrEqual(60);
      expect(m.widthPx).toBeLessThanOrEqual(156);
      expect(m.widthPx).toBeCloseTo(m.stepMeters / m.metersPerPixel, 4);
      expect(m.stepMeters).toBeGreaterThanOrEqual(prevStep);
      prevStep = m.stepMeters;
    }

    // Close-up 18 m zoom => 2 m step (~118 px at 46 deg FOV, 900 px height)
    const close = computeScaleBar(18, 46, 900);
    expect(close.stepMeters).toBe(2);
    expect(close.label).toBe("2 m");
    expect(close.halfLabel).toBe("1 m");
    expect(close.widthPx).toBeGreaterThanOrEqual(64);
    expect(close.widthPx).toBeLessThanOrEqual(148);

    // Orbital 200 km view => 20 km step (~106 px at 46 deg FOV, 900 px height)
    const orbital = computeScaleBar(200_000, 46, 900);
    expect(orbital.stepMeters).toBe(20_000);
    expect(orbital.label).toBe("20 km");
    expect(orbital.halfLabel).toBe("10 km");
    expect(orbital.widthPx).toBeGreaterThanOrEqual(64);
    expect(orbital.widthPx).toBeLessThanOrEqual(148);
  });

  it("handles sub-meter close-ups, km transitions, and invalid inputs gracefully", () => {
    const ultraClose = computeScaleBar(4.5, 46, 900);
    expect(ultraClose.stepMeters).toBe(0.5);
    expect(ultraClose.label).toBe("0.5 m");
    expect(ultraClose.halfLabel).toBe("0.25 m");

    const kmScale = computeScaleBar(12_000, 46, 900);
    expect(kmScale.stepMeters).toBe(1_000);
    expect(kmScale.label).toBe("1 km");
    expect(kmScale.halfLabel).toBe("500 m");

    const degenerate = computeScaleBar(Number.NaN, 0, 0);
    expect(Number.isFinite(degenerate.widthPx)).toBe(true);
    expect(Number.isFinite(degenerate.metersPerPixel)).toBe(true);
  });

  it("renders FlightStatsBar SURFACE badge and ScaleBar vector SVG cleanly", () => {
    const div = document.createElement("div");
    document.body.appendChild(div);
    const r = createRoot(div);
    try {
      const landed = {
        ...makeMockVehicle(),
        touchdownStatus: "LANDED_NOMINAL" as const,
        altitudeM: 0,
        velocityEnuMps: [0, 0, 0] as const,
      };
      const cam: CameraState = {
        mode: "FREE_ORBIT",
        azimuthRad: 0,
        elevationRad: 0.4,
        distanceM: 12_400,
        fovDeg: 50,
        targetEnuM: [0, 0, 0],
        positionEnuM: [12_400, 0, 4_000],
      };

      act(() => {
        r.render(
          <>
            <FlightStatsBar vehicle={landed} targetSiteEnuM={[0, 0, 0]} />
            <ScaleBar cameraState={cam} viewportHeightPx={900} />
          </>
        );
      });

      expect(div.querySelector('[data-testid="fs-orbit-regime"]')?.textContent).toBe("SURFACE");
      expect(div.querySelector('[data-testid="scale-bar-label"]')?.textContent).toBe("1 km");
      expect(div.querySelector('[data-testid="scale-bar-plane"]')?.textContent).toContain(
        "AT FOCUS"
      );
      expect(div.querySelector('[data-testid="scale-bar-caption"]')?.textContent).toContain(
        "ORBIT"
      );
      expect(div.querySelector('[data-testid="scale-bar-caption"]')?.textContent).toContain(
        "CAM 12.4 km"
      );
      expect(div.querySelector('[data-testid="scale-bar-svg"] path')).not.toBeNull();

      // Airborne CHASE camera at 1,930 m altitude shows AT LM plane AND projected lunar surface span
      const chaseCam: CameraState = {
        mode: "CHASE_ORBIT",
        azimuthRad: -0.72,
        elevationRad: 0.34,
        distanceM: 371,
        fovDeg: 46,
        targetEnuM: [0, 0, 1930],
        positionEnuM: [260, -230, 2054],
      };
      act(() => {
        r.render(<ScaleBar cameraState={chaseCam} viewportHeightPx={900} altitudeM={1930} />);
      });
      expect(div.querySelector('[data-testid="scale-bar-plane"]')?.textContent).toContain("AT LM");
      expect(div.querySelector('[data-testid="scale-bar-caption"]')?.textContent).toContain(
        "CAM 371 m"
      );
      expect(div.querySelector('[data-testid="scale-bar-surf"]')?.textContent).toContain("SURF ≈");
    } finally {
      act(() => {
        r.unmount();
      });
      div.remove();
    }
  });
});

describe("Custom Observatory Explanatory Popups", () => {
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

  it("renders structured WHAT/READ/NOW/MEANS popup on hover and updates live as telemetry changes", () => {
    const v1 = {
      ...makeMockVehicle(),
      altitudeM: 4200,
      velocityEnuMps: [-850, 0, -28] as const,
      horizontalSpeedMps: 850,
      verticalSpeedMps: -28,
    };
    const v2 = {
      ...makeMockVehicle(),
      altitudeM: 0,
      touchdownStatus: "LANDED_NOMINAL" as const,
      velocityEnuMps: [0, 0, 0] as const,
      horizontalSpeedMps: 0,
      verticalSpeedMps: 0,
    };

    act(() => {
      root.render(
        <ObservatoryPopupProvider liveRevision={v1} openDelayMs={0}>
          <FlightStatsBar vehicle={v1} targetSiteEnuM={[0, 0, 0]} />
        </ObservatoryPopupProvider>
      );
    });

    const velCell = container.querySelector('[data-testid="fs-velocity"]') as HTMLElement;
    expect(velCell.getAttribute("data-explain")).toBe("true");
    expect(document.body.querySelector('[data-testid="observatory-popup"]')).toBeNull();

    act(() => {
      velCell.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });

    const popup = document.body.querySelector('[data-testid="observatory-popup"]');
    expect(popup).not.toBeNull();
    expect(popup?.getAttribute("role")).toBe("tooltip");
    expect(popup?.textContent).toContain("SURFACE VELOCITY");
    expect(popup?.textContent).toContain("WHAT");
    expect(popup?.textContent).toContain("READ");
    expect(popup?.textContent).toContain("NOW");
    expect(popup?.textContent).toContain("MEANS");
    expect(
      document.body.querySelector('[data-testid="observatory-popup-means"]')?.textContent
    ).toContain("High braking velocity");

    // Telemetry ticks while still hovering: NOW & MEANS update live without re-hovering
    act(() => {
      root.render(
        <ObservatoryPopupProvider liveRevision={v2} openDelayMs={0}>
          <FlightStatsBar vehicle={v2} targetSiteEnuM={[0, 0, 0]} />
        </ObservatoryPopupProvider>
      );
    });

    expect(
      document.body.querySelector('[data-testid="observatory-popup-means"]')?.textContent
    ).toContain("stationary on the lunar surface");

    // Escape dismisses popup cleanly
    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "Escape" }));
    });
    expect(document.body.querySelector('[data-testid="observatory-popup"]')).toBeNull();
  });

  it("explains DSKY lamps, registers, and DAP phase planes without native browser title tooltips", () => {
    const dsky = makeMockDsky();
    const vehicle = makeMockVehicle();
    const dap: DapPhasePlaneState = {
      wideDeadband: false,
      minImpulseMode: true,
      pitch: {
        axis: "PITCH",
        deadbandDeg: 0.5,
        rateLimitDegPerSec: 4,
        switchLinearSec: 0.5,
        switchQuadSec2PerDeg: 0.3,
        current: { angleErrorDeg: 1.4, rateErrorDegPerSec: 0.8, firing: 1 },
        trail: [],
      },
      roll: {
        axis: "ROLL",
        deadbandDeg: 0.5,
        rateLimitDegPerSec: 4,
        switchLinearSec: 0.5,
        switchQuadSec2PerDeg: 0.3,
        current: { angleErrorDeg: 0.1, rateErrorDegPerSec: 0.0, firing: 0 },
        trail: [],
      },
      yaw: {
        axis: "YAW",
        deadbandDeg: 0.5,
        rateLimitDegPerSec: 4,
        switchLinearSec: 0.5,
        switchQuadSec2PerDeg: 0.3,
        current: { angleErrorDeg: -0.9, rateErrorDegPerSec: -0.4, firing: -1 },
        trail: [],
      },
    };
    const klumpp: KlumppState = {
      program: 64,
      tgoSec: 42.5,
      commandedThrottle: 0.45,
      commandedAccelEnuMps2: [0.5, 0, 2.2],
      commandedThrustEnuN: [4000, 0, 18000],
      commandedAttitude: IDENTITY_QUAT,
      targetPosEnuM: [0, 0, 0],
      targetVelEnuMps: [0, 0, -2.5],
      attitudeErrorDeg: [0.2, 1.1, -0.4],
      lpdAngleDeg: 28.5,
      lpdTargetEnuM: [0, 0, 0],
      redesignationOffsetEnuM: [0, 0],
    };

    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <DskyPanel dsky={dsky} operationMode="AUTO" onCommand={() => {}} />
          <GuidanceInspector dap={dap} klumpp={klumpp} vehicle={vehicle} />
        </ObservatoryPopupProvider>
      );
    });

    // Hover PROG caution lamp
    const progLamp = container.querySelector('[data-testid="dsky-lamp-prog"]') as HTMLElement;
    expect(progLamp.getAttribute("title")).toBeNull();
    act(() => {
      progLamp.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    expect(document.body.querySelector('[data-testid="observatory-popup"]')?.textContent).toContain(
      "PROGRAM ALARM"
    );

    // Move directly to DAP Pitch Phase Plane (warm instant switch)
    const pitchPlane = container.querySelector('[data-testid="dap-phase-pitch"]') as HTMLElement;
    act(() => {
      pitchPlane.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    const ppPopup = document.body.querySelector('[data-testid="observatory-popup"]');
    expect(ppPopup?.textContent).toContain("DAP PITCH PHASE-PLANE PORTRAIT");
    expect(ppPopup?.textContent).toContain("+JET FIRING");

    // Pointer down dismisses popup so it never obstructs clicks or stick drags
    act(() => {
      window.dispatchEvent(new Event("pointerdown"));
    });
    expect(document.body.querySelector('[data-testid="observatory-popup"]')).toBeNull();
  });

  it("keeps popup coordinates locked while COMP ACTY flickers illuminated vs dark", () => {
    const dskyLit = makeMockDsky({ lamps: { ...makeMockDsky().lamps, compActy: true } });
    const dskyDark = makeMockDsky({ lamps: { ...makeMockDsky().lamps, compActy: false } });

    act(() => {
      root.render(
        <ObservatoryPopupProvider liveRevision={1} openDelayMs={0}>
          <DskyPanel dsky={dskyLit} operationMode="AUTO" onCommand={() => {}} />
        </ObservatoryPopupProvider>
      );
    });

    const compActy = container.querySelector('[data-testid="dsky-lamp-compActy"]') as HTMLElement;
    act(() => {
      compActy.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });

    const popupBefore = document.body.querySelector(
      '[data-testid="observatory-popup"]'
    ) as HTMLElement;
    expect(popupBefore).not.toBeNull();
    const leftBefore = popupBefore.style.left;
    const topBefore = popupBefore.style.top;
    expect(
      document.body.querySelector('[data-testid="observatory-popup-now"]')?.textContent
    ).toContain("ILLUMINATED");

    // Flicker COMP ACTY off — NOW/MEANS update live, while top/left coordinates stay locked
    act(() => {
      root.render(
        <ObservatoryPopupProvider liveRevision={2} openDelayMs={0}>
          <DskyPanel dsky={dskyDark} operationMode="AUTO" onCommand={() => {}} />
        </ObservatoryPopupProvider>
      );
    });

    const popupAfter = document.body.querySelector(
      '[data-testid="observatory-popup"]'
    ) as HTMLElement;
    expect(popupAfter.style.left).toBe(leftBefore);
    expect(popupAfter.style.top).toBe(topBefore);
    expect(
      document.body.querySelector('[data-testid="observatory-popup-now"]')?.textContent
    ).toContain("OFF");
  });
});

function makeMockLaunch(overrides?: Partial<LaunchVehicleTelemetry>): LaunchVehicleTelemetry {
  return {
    activeStage: 1,
    stageName: "S-IC",
    enginesActive: 5,
    enginesTotal: 5,
    centerEngineCutoff: false,
    interstageAttached: true,
    lesAttached: true,
    holdDownReleased: true,
    towerCleared: true,
    axialGLoad: 2.4,
    stagePropellantKg: 1_240_000,
    stagePropellantInitialKg: 2_149_000,
    stagePropellantPct: 57.7,
    aero: {
      machNumber: 1.72,
      dynamicPressurePa: 34_100,
      maxQPa: 34_100,
      angleOfAttackDeg: 0.65,
      sideslipDeg: -0.22,
      dragN: 1_480_000,
      normalForceN: 215_000,
      aeroAsymmetryTorqueBodyNm: [142_000, -88_500, 19_200],
      windSpeedEnuMps: [24.0, -7.5, 0],
    },
    atmosphere: {
      altitudeM: 13_200,
      densityKgM3: 0.256,
      pressurePa: 16_000,
      temperatureK: 216.65,
      speedOfSoundMps: 295.1,
    },
    launchAzimuthDeg: 72,
    downrangeM: 12_450,
    gimbalPitchRad: 0.022,
    gimbalYawRad: -0.011,
    engineThrustN: 33_820_000,
    engineIspSec: 288,
    ...overrides,
  };
}

describe("Saturn V Launch Stage UI & Explanatory Popups", () => {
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

  it("boots into LAUNCH_TLI by default and switches cleanly between LAUNCH and DESCENT stages", () => {
    const mock = createMockSimClient();
    const mockRenderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => mockRenderer} />);
    });

    // Boots into Saturn V Full Mission by default
    expect(mock.sent[0]).toEqual({
      type: "INIT",
      stageId: "LAUNCH_TLI",
      preset: "FULL_MISSION",
    });
    expect(container.querySelector('[data-testid="brand-mark"]')?.textContent).toBe(
      "PERILUNE // SA-506 SATURN V"
    );
    expect(container.querySelector('[data-testid="preset-FULL_MISSION"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="preset-LAUNCH_FULL"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="preset-MAX_Q"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="preset-STAGING_S1C"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="preset-SII_BURN"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="preset-ORBIT_INSERT"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="preset-PDI_FULL"]')).toBeNull();

    // Emit READY + Launch SNAPSHOT and verify Launch stage & G-load badges replace CONTACT LIGHT
    const launch = makeMockLaunch();
    const launchSnap = makeMockSnapshot({
      stage: LAUNCH_TLI_STAGE,
      phase: "S1C_BOOST",
      launch,
      vehicle: {
        ...makeMockVehicle(),
        altitudeM: 13_200,
        positionEnuM: [11_800, 3_850, 13_200],
        velocityEnuMps: [410, 135, 315],
      },
    });
    act(() => {
      mock.emit({
        type: "READY",
        romName: "COLOSSUS-249-SATURN",
        romVersion: "2.49",
        terrainMeta: makeMockTerrainMeta(),
        stage: LAUNCH_TLI_STAGE,
      });
      mock.emit({ type: "SNAPSHOT", snapshot: launchSnap });
    });

    expect(container.querySelector('[data-testid="contact-light"]')).toBeNull();
    expect(container.querySelector('[data-testid="launch-stage-badge"]')?.textContent).toContain(
      "S-IC · 5×F-1"
    );
    expect(container.querySelector('[data-testid="launch-gload-badge"]')?.textContent).toContain(
      "2.4 G"
    );

    // Switching to DESCENT sends LOAD_STAGE for POWERED_DESCENT and clears stale launch HUD immediately
    const descentBtn = container.querySelector(
      '[data-testid="stage-toggle-POWERED_DESCENT"]'
    ) as HTMLButtonElement;
    act(() => {
      descentBtn.click();
    });
    expect(mock.sent).toContainEqual({
      type: "LOAD_STAGE",
      stageId: "POWERED_DESCENT",
      preset: "PDI_FULL",
    });
    expect(container.querySelector('[data-testid="brand-mark"]')?.textContent).toBe(
      "PERILUNE // LM-5 EAGLE"
    );
    expect(container.querySelector('[data-testid="launch-stage-badge"]')).toBeNull();
    expect(container.querySelector('[data-testid="contact-light"]')).not.toBeNull();

    // Clicking LAUNCH switches back cleanly and reconciles activePreset to FULL_MISSION on READY
    const launchBtn = container.querySelector(
      '[data-testid="stage-toggle-LAUNCH_TLI"]'
    ) as HTMLButtonElement;
    act(() => {
      launchBtn.click();
    });
    expect(mock.sent).toContainEqual({
      type: "LOAD_STAGE",
      stageId: "LAUNCH_TLI",
      preset: "FULL_MISSION",
    });
    act(() => {
      mock.emit({
        type: "READY",
        romName: "COLOSSUS-249-SATURN",
        romVersion: "2.49",
        terrainMeta: makeMockTerrainMeta(),
        stage: LAUNCH_TLI_STAGE,
      });
    });
    expect(
      container.querySelector('[data-testid="preset-FULL_MISSION"]')?.getAttribute("aria-pressed")
    ).toBe("true");
  });

  it("FlightStatsBar formats MN thrust (33.8 MN), Mach/q (M 1.7), VACUUM, and DNR downrange cleanly", () => {
    const launch = makeMockLaunch({
      engineThrustN: 33_820_000,
      downrangeM: 12_450,
      launchAzimuthDeg: 72,
      axialGLoad: 2.4,
      aero: {
        ...makeMockLaunch().aero,
        machNumber: 1.72,
        dynamicPressurePa: 34_100,
      },
    });
    const vehicle: VehicleState6Dof = {
      ...makeMockVehicle(),
      altitudeM: 13_200,
      positionEnuM: [11_800, 3_850, 13_200],
      velocityEnuMps: [410, 135, 315],
      mass: { ...makeMockVehicle().mass, totalMassKg: 2_039_000, dryMassKg: 799_000 },
    };

    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <FlightStatsBar vehicle={vehicle} frame={EARTH_KSC_FRAME_DESCRIPTOR} launch={launch} />
        </ObservatoryPopupProvider>
      );
    });

    const thrustCell = container.querySelector('[data-testid="fs-thrust"]');
    expect(thrustCell?.textContent).toContain("33.8 MN");
    expect(thrustCell?.textContent).not.toContain("kN");

    const altCell = container.querySelector('[data-testid="fs-altitude"]');
    expect(altCell?.textContent).toContain("M 1.7");
    expect(altCell?.textContent).toContain("34 kPa");

    const tgtCell = container.querySelector('[data-testid="fs-target"]');
    expect(tgtCell?.textContent).toContain("DNR");
    expect(tgtCell?.textContent).toContain("12.45 km");
    expect(tgtCell?.textContent).toContain("AZM 072°");

    // Above 100 km switches ALT sub-row to VACUUM and S-II thrust to 5.12 MN
    const s2Launch = makeMockLaunch({
      activeStage: 2,
      stageName: "S-II",
      enginesActive: 5,
      enginesTotal: 5,
      engineThrustN: 5_115_000,
      aero: { ...launch.aero, machNumber: 9.4, dynamicPressurePa: 2 },
    });
    const highVehicle: VehicleState6Dof = {
      ...vehicle,
      altitudeM: 142_000,
      positionEnuM: [240_000, 78_000, 142_000],
    };

    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <FlightStatsBar
            vehicle={highVehicle}
            frame={EARTH_KSC_FRAME_DESCRIPTOR}
            launch={s2Launch}
          />
        </ObservatoryPopupProvider>
      );
    });

    expect(container.querySelector('[data-testid="fs-aero-sub"]')?.textContent).toBe("VACUUM");
    expect(container.querySelector('[data-testid="fs-thrust"]')?.textContent).toContain("5.12 MN");

    // Depleted launch stage (stagePropellantKg = 0) reports ΔV 0 m/s and never falls back to lunar LMDE ΔV
    const depletedLaunch = makeMockLaunch({
      stagePropellantKg: 0,
      stagePropellantPct: 0,
      engineThrustN: 0,
    });
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <FlightStatsBar
            vehicle={highVehicle}
            frame={EARTH_KSC_FRAME_DESCRIPTOR}
            launch={depletedLaunch}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="fs-fuel"]')?.textContent).toContain("0 m/s");
  });

  it("VehicleInspector renders Saturn V staging, aerodynamics, Max-Q, AERO ASYM, TVC gimbal, and custom popups", () => {
    const launch = makeMockLaunch();
    const vehicle: VehicleState6Dof = {
      ...makeMockVehicle(),
      altitudeM: 13_200,
      mass: { ...makeMockVehicle().mass, totalMassKg: 2_039_000, dryMassKg: 799_000 },
    };

    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <VehicleInspector vehicle={vehicle} events={[]} launch={launch} />
        </ObservatoryPopupProvider>
      );
    });

    const inspector = container.querySelector('[data-testid="vehicle-inspector"]');
    expect(inspector?.textContent).toContain("S-IC");
    expect(inspector?.textContent).toContain("S-II");
    expect(inspector?.textContent).toContain("S-IVB");
    expect(inspector?.textContent).toContain("MACH");
    expect(inspector?.textContent).toContain("MAX-Q");
    expect(inspector?.textContent).toContain("AERO ASYM TORQUE");
    expect(inspector?.textContent).toContain("33.8 MN");
    expect(inspector?.textContent).toContain("TOWER CLEAR");
    expect(inspector?.textContent).not.toContain("LANDING GEAR (4 LEGS)");

    // TVC Gimbal crosshair SVG renders cleanly with zero NaN
    const tvcSvg = container.querySelector('[data-testid="saturn-tvc-crosshair"] svg');
    expect(tvcSvg).not.toBeNull();
    expect(tvcSvg?.innerHTML).not.toContain("NaN");

    // ALT / V↓ / V→ row displays all 3 metrics including horizontal speed
    const altVelRow = container.querySelector('[data-testid="saturn-alt-vel-row"]');
    expect(altVelRow?.textContent).toContain("13.20 km");
    expect(altVelRow?.textContent).toContain("-18.50 m/s");
    expect(altVelRow?.textContent).toContain("48.25 m/s");

    // Hover STACK MASS -> Saturn V-specific mass/CG/inertia popup (not lunar LM copy)
    const massBox = container.querySelector('[data-testid="saturn-mass-cg"]') as HTMLElement;
    act(() => {
      massBox.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    const massPopup = document.body.querySelector('[data-testid="observatory-popup"]');
    expect(massPopup?.textContent).toContain("SATURN V STACK MASS, CG & INERTIA");
    expect(massPopup?.textContent).not.toContain("ascent cabin");

    // Hover AERO ASYM TORQUE block -> structured 4-part popup appears
    const asymBox = container.querySelector('[data-testid="saturn-aero-asym"]') as HTMLElement;
    act(() => {
      asymBox.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    const popup = document.body.querySelector('[data-testid="observatory-popup"]');
    expect(popup).not.toBeNull();
    expect(popup?.textContent).toContain("AERODYNAMIC ASYMMETRY DISTURBANCE TORQUE");
    expect(popup?.textContent).toContain("WHAT");
    expect(popup?.textContent).toContain("READ");
    expect(popup?.textContent).toContain("NOW");
    expect(popup?.textContent).toContain("MEANS");

    // Pre-launch pad idle & staging coast badges do not falsely report SECO-1
    const padIdleLaunch = makeMockLaunch({
      activeStage: 1,
      holdDownReleased: false,
      towerCleared: false,
      engineThrustN: 0,
    });
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <VehicleInspector vehicle={vehicle} events={[]} launch={padIdleLaunch} />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="saturn-engine-status-flag"]')?.textContent).toBe(
      "PAD IDLE"
    );

    const coastLaunch = makeMockLaunch({
      activeStage: 2,
      stageName: "S-II",
      engineThrustN: 0,
    });
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <VehicleInspector vehicle={vehicle} events={[]} launch={coastLaunch} />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="saturn-engine-status-flag"]')?.textContent).toBe(
      "COAST"
    );
  });

  it("ScaleBar labels AT SATURN V / EARTH SURF and DskyPanel popup decodes PROG 11 / NOUN 62", () => {
    const cam: CameraState = {
      mode: "CHASE_ORBIT",
      azimuthRad: 0.4,
      elevationRad: 0.2,
      distanceM: 180,
      fovDeg: 46,
      targetEnuM: [0, 0, 5000],
      positionEnuM: [180, 0, 5040],
    };
    const launchDsky = makeMockDsky({
      prog: "11",
      verb: "06",
      noun: "62",
      r1: { sign: "+", digits: "07824" },
      r2: { sign: "+", digits: "01240" },
      r3: { sign: "+", digits: "00421" },
      alarmCode: null,
    });

    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <ScaleBar
            cameraState={cam}
            viewportHeightPx={900}
            altitudeM={5000}
            stageId="LAUNCH_TLI"
          />
          <DskyPanel
            dsky={launchDsky}
            operationMode="AUTO"
            stageId="LAUNCH_TLI"
            onCommand={() => {}}
          />
        </ObservatoryPopupProvider>
      );
    });

    expect(container.querySelector('[data-testid="scale-bar-plane"]')?.textContent).toContain(
      "AT SATURN V"
    );

    // Hover NOUN 62 -> decodes Vi, Hdot, H
    const nounEl = container.querySelector('[data-testid="dsky-noun"]') as HTMLElement;
    act(() => {
      nounEl.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    const nounPopup = document.body.querySelector('[data-testid="observatory-popup"]');
    expect(nounPopup?.textContent).toContain("Earth Orbit Insertion");
    expect(nounPopup?.textContent).toContain("Inertial Speed Vi");

    // Hover PROG 11 -> decodes P11 EOI Monitor
    const progEl = container.querySelector('[data-testid="dsky-prog"]') as HTMLElement;
    act(() => {
      progEl.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    const progPopup = document.body.querySelector('[data-testid="observatory-popup"]');
    expect(progPopup?.textContent).toContain("P11 Earth Orbit Insertion Monitor");
  });

  it("STAGE_UI_META drives MISSION_STAGES, presets, stage-contextual cameras/overlays, and cislunar scale steps", () => {
    expect(MISSION_STAGES.map((s) => s.id)).toEqual([
      "LAUNCH_TLI",
      "CISLUNAR_LOI",
      "POWERED_DESCENT",
      "LUNAR_ASCENT_RENDEZVOUS",
      "TEI_REENTRY_SPLASHDOWN",
    ]);
    expect(presetsForStage("LAUNCH_TLI")).toEqual(LAUNCH_TLI_STAGE.presets);
    expect(presetsForStage("CISLUNAR_LOI")).toEqual(CISLUNAR_LOI_STAGE.presets);
    expect(presetsForStage("POWERED_DESCENT")).toEqual(POWERED_DESCENT_STAGE.presets);
    expect(presetsForStage("LUNAR_ASCENT_RENDEZVOUS")).toEqual(
      LUNAR_ASCENT_RENDEZVOUS_STAGE.presets
    );
    expect(presetsForStage("TEI_REENTRY_SPLASHDOWN")).toEqual(TEI_REENTRY_SPLASHDOWN_STAGE.presets);
    expect(timeScalesForStage("CISLUNAR_LOI")).toEqual(HIGH_WARP_TIME_SCALES);
    expect(timeScalesForStage("LUNAR_ASCENT_RENDEZVOUS")).toEqual(MEDIUM_WARP_TIME_SCALES);
    expect(timeScalesForStage("TEI_REENTRY_SPLASHDOWN")).toEqual(HIGH_WARP_TIME_SCALES);
    expect(timeScalesForStage("TEI_REENTRY_SPLASHDOWN", 16)).toEqual([0.25, 1, 2, 4, 8, 16]);

    // Launch overlays exclude LM-only crater/radar/LPD/probe overlays and label plumes for F-1 / J-2
    const launchOverlayLabels = overlaysForStage("LAUNCH_TLI").map((o) => o.label);
    expect(launchOverlayLabels).toContain("F-1 / J-2 Exhaust Plumes");
    expect(launchOverlayLabels).not.toContain("Crater Markers");
    expect(launchOverlayLabels).not.toContain("Landing Radar Beams");
    expect(launchOverlayLabels).not.toContain("DPS & RCS Plumes");

    const launchCamLabels = camerasForStage("LAUNCH_TLI").map((c) => c.label);
    expect(launchCamLabels).toContain("PAD 39A");
    expect(launchCamLabels).not.toContain("LPD");

    expect(STAGE_UI_META.LAUNCH_TLI.capabilities).toMatchObject({
      hasLandingRadar: false,
      hasLpd: false,
      hasRod: false,
      hasDpsThrottle: false,
      hasAero: true,
    });
    expect(STAGE_UI_META.POWERED_DESCENT.capabilities).toMatchObject({
      hasLandingRadar: true,
      hasLpd: true,
      hasRod: true,
      hasDpsThrottle: true,
      hasAero: false,
    });

    // Cislunar distances up to 100,000 km select valid 1-2-5 scale steps formatted compactly in Mm
    expect(SCALE_STEPS_M.at(-1)).toBe(100_000_000);
    const cislunar = computeScaleBar(384_400_000, 46, 900);
    expect(cislunar.stepMeters).toBe(50_000_000);
    expect(cislunar.label).toBe("50 Mm");
    expect(cislunar.halfLabel).toBe("25 Mm");
    expect(cislunar.widthPx).toBeGreaterThanOrEqual(64);
    expect(cislunar.widthPx).toBeLessThanOrEqual(148);
  });

  it("lets ENGINE STOP out again once it is pressed", () => {
    const onCommand = vi.fn();
    for (const latched of [false, true]) {
      act(() => {
        root.render(
          <ObservatoryPopupProvider openDelayMs={0}>
            <ControlPanel
              operationMode="MANUAL"
              controlMode="PGNS_AUTO"
              perturbations={DEFAULT_PERTURBATIONS}
              stick={null}
              dps={null}
              klumpp={null}
              stageId="LUNAR_ASCENT_RENDEZVOUS"
              engineStopLatched={latched}
              onCommand={onCommand}
            />
          </ObservatoryPopupProvider>
        );
      });
      const button = container.querySelector<HTMLButtonElement>('[data-testid="btn-engine-stop"]')!;
      expect(button.textContent).toBe(latched ? "RELEASE STOP" : "ENG STOP");
      act(() => button.click());
    }
    expect(onCommand.mock.calls.map(([command]) => command)).toEqual([
      { type: "ENGINE_STOP" },
      { type: "ENGINE_STOP", pressed: false },
    ]);
  });

  it("ControlPanel capability-gates LM-only DPS/ROD/LPD/P66 controls and perturbations by stage", () => {
    const onCommand = vi.fn();
    const perturbations = {
      j2Gravity: true,
      coriolisAndCentrifugal: true,
      sloshDamping: true,
      cgShiftWithBurn: true,
      radarNoise: true,
      rrSlewAlarm1202: true,
      boulderFieldAtLanding: true,
    };

    // Saturn V Launch in MANUAL mode
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <ControlPanel
            operationMode="MANUAL"
            controlMode="MANUAL_DIRECT"
            perturbations={perturbations}
            stick={null}
            dps={makeMockVehicle().dps}
            klumpp={makeMockKlumpp()}
            stageId="LAUNCH_TLI"
            onCommand={onCommand}
          />
        </ObservatoryPopupProvider>
      );
    });

    expect(container.querySelector('[data-testid="vector-aca-stick"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="vector-yaw-bar"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="btn-engine-stop"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="ctrl-dps-throttle"]')).toBeNull();
    expect(container.querySelector('[data-testid="ctrl-rod-tgt"]')).toBeNull();
    expect(container.querySelector('[data-testid="ctrl-lpd-delta"]')).toBeNull();
    expect(container.querySelector('[data-testid="btn-rod-minus"]')).toBeNull();
    expect(container.querySelector('[data-testid="btn-rod-plus"]')).toBeNull();
    expect(container.querySelector('[data-testid="btn-engage-p66"]')).toBeNull();
    expect(container.querySelector('[data-testid="ctrl-mode-P66_ROD"]')).toBeNull();

    // Expand Physics Lab -> only 4 Saturn V perturbations (no LM radar/1202/boulder toggles)
    act(() => {
      (
        container.querySelector('[data-testid="btn-toggle-physics-lab"]') as HTMLButtonElement
      ).click();
    });
    expect(container.querySelector('[data-testid="perturb-j2Gravity"]')).not.toBeNull();
    expect(
      container.querySelector('[data-testid="perturb-coriolisAndCentrifugal"]')
    ).not.toBeNull();
    expect(container.querySelector('[data-testid="perturb-cgShiftWithBurn"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="perturb-sloshDamping"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="perturb-radarNoise"]')).toBeNull();
    expect(container.querySelector('[data-testid="perturb-rrSlewAlarm1202"]')).toBeNull();
    expect(container.querySelector('[data-testid="perturb-boulderFieldAtLanding"]')).toBeNull();
    expect(container.querySelector('[data-testid="lab-inject-rr-overload"]')).toBeNull();

    // Switch to Powered Descent -> all LM-only controls & all 7 perturbations appear
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <ControlPanel
            operationMode="MANUAL"
            controlMode="P66_ROD"
            perturbations={perturbations}
            stick={null}
            dps={makeMockVehicle().dps}
            klumpp={makeMockKlumpp()}
            stageId="POWERED_DESCENT"
            onCommand={onCommand}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="ctrl-dps-throttle"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="ctrl-rod-tgt"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="ctrl-lpd-delta"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="btn-engage-p66"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="perturb-rrSlewAlarm1202"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="lab-inject-rr-overload"]')).not.toBeNull();
  });

  it("GuidanceInspector hides LPD & Landing Radar during Saturn V Launch and shows P11/IGM summary", () => {
    const dap = makeMockDap();
    const klumpp = { ...makeMockKlumpp(), program: 11 };
    const vehicle = makeMockVehicle();
    const launch = makeMockLaunch();

    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <GuidanceInspector
            dap={dap}
            klumpp={klumpp}
            vehicle={vehicle}
            stageId="LAUNCH_TLI"
            launch={launch}
          />
        </ObservatoryPopupProvider>
      );
    });

    expect(container.querySelector('[data-testid="launch-igm-guidance"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="launch-igm-summary"]')?.textContent).toContain(
      "S-IC PITCH PROGRAM"
    );
    expect(container.querySelector('[data-testid="guidance-lpd-gauge"]')).toBeNull();
    expect(container.querySelector('[data-testid="guidance-dps-throttle"]')).toBeNull();
    expect(container.querySelector('[data-testid="landing-radar-block"]')).toBeNull();

    // Powered Descent shows Klumpp LPD gauge & 4-beam Landing Radar
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <GuidanceInspector
            dap={dap}
            klumpp={makeMockKlumpp()}
            vehicle={vehicle}
            stageId="POWERED_DESCENT"
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="klumpp-guidance-panel"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="guidance-lpd-gauge"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="landing-radar-block"]')).not.toBeNull();
  });

  it("DskyPanel renders stage-contextual macros (V06 N62 & V37E 11E for Launch; V37E 66E & RR OVERLOAD for Descent)", () => {
    vi.useFakeTimers();
    try {
      const onCommand = vi.fn();
      act(() => {
        root.render(
          <DskyPanel
            dsky={makeMockDsky({ prog: "11", verb: "06", noun: "62", alarmCode: null })}
            operationMode="MANUAL"
            stageId="LAUNCH_TLI"
            onCommand={onCommand}
          />
        );
      });

      expect(container.querySelector('[data-testid="dsky-macro-v06n62"]')).not.toBeNull();
      expect(container.querySelector('[data-testid="dsky-macro-v37e11e"]')).not.toBeNull();
      expect(container.querySelector('[data-testid="dsky-macro-v37e66e"]')).toBeNull();
      expect(container.querySelector('[data-testid="dsky-macro-rr-overload"]')).toBeNull();

      act(() => {
        (container.querySelector('[data-testid="dsky-macro-v06n62"]') as HTMLButtonElement).click();
        vi.advanceTimersByTime(500);
      });
      expect(onCommand.mock.calls.map((c) => c[0])).toEqual([
        { type: "DSKY_KEY", key: "VERB" },
        { type: "DSKY_KEY", key: "0" },
        { type: "DSKY_KEY", key: "6" },
        { type: "DSKY_KEY", key: "NOUN" },
        { type: "DSKY_KEY", key: "6" },
        { type: "DSKY_KEY", key: "2" },
        { type: "DSKY_KEY", key: "ENTR" },
      ]);
    } finally {
      vi.useRealTimers();
    }
  });

  it("computes unified ActivePropulsionSummary and formats thrust & mass across Saturn V and LM scales", () => {
    expect(formatThrust(33_850_000)).toBe("33.9 MN");
    expect(formatThrust(5_115_000)).toBe("5.12 MN");
    expect(formatThrust(45_040)).toBe("45.0 kN");
    expect(formatMass(2_948_300)).toBe("2948.3 t");
    expect(formatMass(8_210)).toBe("8210 kg");
    expect(formatMass(215.4)).toBe("215.4 kg");

    const vehicle: VehicleState6Dof = {
      ...makeMockVehicle(),
      altitudeM: 13_200,
      mass: { ...makeMockVehicle().mass, totalMassKg: 2_039_000, dryMassKg: 799_000 },
    };
    const launch = makeMockLaunch();
    const stats = computeOrbitalFlightStats(vehicle, [0, 0, 0], EARTH_KSC_FRAME_DESCRIPTOR, launch);

    expect(stats.propulsion.thrustN).toBe(33_820_000);
    expect(stats.propulsion.ispSec).toBe(288);
    expect(stats.propulsion.propellantKg).toBe(1_240_000);
    expect(stats.propulsion.statusTag).toBe("S-IC BURN");
    expect(stats.propulsion.engineLabel).toBe("S-IC · 5×F-1");
    expect(stats.propulsion.localTwr).toBeCloseTo(
      33_820_000 / (2_039_000 * stats.localGravityMps2),
      5
    );
    expect(stats.propulsion.remainingDeltaVMps).toBeCloseTo(
      288 * STANDARD_G0 * Math.log(2_039_000 / (2_039_000 - 1_240_000)),
      3
    );

    const lmProp = resolveActivePropulsion(makeMockVehicle(), null, 1.62);
    expect(lmProp.statusTag).toBe("IGNITED");
    expect(lmProp.engineLabel).toBe("TRW LMDE (DPS)");
    expect(lmProp.localTwr).toBeCloseTo(19820 / (8210 * 1.62), 5);

    // SECO-1 (Stage 4): engine off (thrust=0, isp=0) with ~65 t S-IVB TLI reserve still computes positive ΔV at 421 s Isp
    const secoVehicle: VehicleState6Dof = {
      ...makeMockVehicle(),
      altitudeM: 185_200,
      mass: { ...makeMockVehicle().mass, totalMassKg: 124_030, dryMassKg: 59_030 },
    };
    const secoLaunch = makeMockLaunch({
      activeStage: 4,
      stageName: "ORBIT",
      enginesActive: 0,
      enginesTotal: 1,
      engineThrustN: 0,
      engineIspSec: 0,
      stagePropellantKg: 65_000,
      stagePropellantInitialKg: 108_600,
      stagePropellantPct: 59.9,
    });
    const secoProp = resolveActivePropulsion(secoVehicle, secoLaunch, 9.25);
    expect(secoProp.statusTag).toBe("SECO-1");
    expect(secoProp.localTwr).toBe(0);
    expect(secoProp.ispSec).toBe(421);
    expect(secoProp.remainingDeltaVMps).toBeCloseTo(
      421 * STANDARD_G0 * Math.log(124_030 / 59_030),
      3
    );

    // Pad Idle (Stage 1 before hold-down release, thrust=0, isp=0): uses S-IC sea-level Isp (263 s) with TWR === 0
    const padVehicle: VehicleState6Dof = {
      ...makeMockVehicle(),
      altitudeM: 0,
      mass: { ...makeMockVehicle().mass, totalMassKg: 2_948_300, dryMassKg: 799_300 },
    };
    const padLaunch = makeMockLaunch({
      activeStage: 1,
      stageName: "S-IC",
      holdDownReleased: false,
      towerCleared: false,
      engineThrustN: 0,
      engineIspSec: 0,
      stagePropellantKg: 2_149_000,
      stagePropellantInitialKg: 2_149_000,
      stagePropellantPct: 100,
    });
    const padProp = resolveActivePropulsion(padVehicle, padLaunch, 9.81);
    expect(padProp.statusTag).toBe("PAD IDLE");
    expect(padProp.localTwr).toBe(0);
    expect(padProp.ispSec).toBe(263);
    expect(padProp.remainingDeltaVMps).toBeCloseTo(
      263 * STANDARD_G0 * Math.log(2_948_300 / 799_300),
      3
    );
  });

  it("renders stage-accurate Saturn V popups for camera, layers, inspector tabs, P11/IGM guidance, and yaw axis without LM-5 Eagle copy", () => {
    const mock = createMockSimClient();
    const mockRenderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => mockRenderer} />);
    });

    vi.useFakeTimers();
    try {
      const vehicleTab = container.querySelector('[data-testid="tab-vehicle"]') as HTMLElement;
      act(() => {
        vehicleTab.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
        vi.advanceTimersByTime(450);
      });
      const tabPopup = document.body.querySelector('[data-testid="observatory-popup"]');
      expect(tabPopup?.textContent).toContain("Saturn V SA-506");
      expect(tabPopup?.textContent).not.toContain("LM-5 Eagle");
      expect(tabPopup?.textContent).not.toContain("4 landing legs");

      const guidanceTab = container.querySelector('[data-testid="tab-guidance"]') as HTMLElement;
      act(() => {
        guidanceTab.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
      });
      const guidPopup = document.body.querySelector('[data-testid="observatory-popup"]');
      expect(guidPopup?.textContent).toContain("P11 / IGM ASCENT GUIDANCE");
      expect(guidPopup?.textContent).not.toContain("4-beam Landing Radar");

      // Hover PLAY/PAUSE & RESET buttons in LAUNCH_TLI -> no lunar/Eagle copy
      const resetBtn = container.querySelector('[data-testid="btn-reset"]') as HTMLElement;
      act(() => {
        resetBtn.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
      });
      const resetPopup = document.body.querySelector('[data-testid="observatory-popup"]');
      expect(resetPopup?.textContent).toContain("Saturn V SA-506");
      expect(resetPopup?.textContent).not.toContain("Eagle");

      // Hover Yaw axis in LAUNCH_TLI -> Saturn V TVC copy, no Eagle copy
      const yawAxis = container.querySelector('[data-testid="ctrl-yaw-axis"]') as HTMLElement;
      act(() => {
        yawAxis.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
      });
      const yawPopup = document.body.querySelector('[data-testid="observatory-popup"]');
      expect(yawPopup?.textContent).toContain("Saturn V SA-506");
      expect(yawPopup?.textContent).toContain("TVC");
      expect(yawPopup?.textContent).not.toContain("Eagle");

      // Open LAYERS popover in LAUNCH_TLI: shows 7 launch layers, no Crater Markers / Landing Radar
      const layersBtn = Array.from(container.querySelectorAll("button")).find((b) =>
        b.textContent?.startsWith("LAYERS")
      ) as HTMLButtonElement;
      expect(layersBtn.textContent).toContain("/7");
      act(() => {
        layersBtn.click();
      });
      const popoverText = container.querySelector('[role="dialog"]')?.textContent ?? "";
      expect(popoverText).toContain("F-1 / J-2 Exhaust Plumes");
      expect(popoverText).not.toContain("Crater Markers");
      expect(popoverText).not.toContain("Landing Radar Beams");

      // GuidanceInspector in LAUNCH_TLI: hovering program header & state table explains P11/IGM, not Klumpp
      act(() => {
        root.render(
          <ObservatoryPopupProvider openDelayMs={0}>
            <GuidanceInspector
              dap={makeMockDap()}
              klumpp={{ ...makeMockKlumpp(), program: 11 }}
              vehicle={makeMockVehicle()}
              stageId="LAUNCH_TLI"
              launch={makeMockLaunch()}
            />
          </ObservatoryPopupProvider>
        );
      });
      const progHdr = container.querySelector(
        '[data-testid="guidance-program-header"]'
      ) as HTMLElement;
      act(() => {
        progHdr.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
      });
      const progPopup = document.body.querySelector('[data-testid="observatory-popup"]');
      expect(progPopup?.textContent).toContain("P11 / IGM ASCENT GUIDANCE");
      expect(progPopup?.textContent).not.toContain("Klumpp");

      const stateTbl = container.querySelector(
        '[data-testid="guidance-state-table"]'
      ) as HTMLElement;
      act(() => {
        stateTbl.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
      });
      const statePopup = document.body.querySelector('[data-testid="observatory-popup"]');
      expect(statePopup?.textContent).toContain("P11 / IGM TARGET vs ACTUAL STATE");
      expect(statePopup?.textContent).not.toContain("Klumpp");
      expect(statePopup?.textContent).not.toContain("Eagle");

      // Switching stageId on DskyPanel mid-macro cancels remaining queued keystrokes cleanly
      const onCmd = vi.fn();
      act(() => {
        root.render(
          <DskyPanel
            dsky={makeMockDsky({ prog: "11", verb: "06", noun: "62", alarmCode: null })}
            operationMode="MANUAL"
            stageId="LAUNCH_TLI"
            onCommand={onCmd}
          />
        );
      });
      act(() => {
        (container.querySelector('[data-testid="dsky-macro-v06n62"]') as HTMLButtonElement).click();
        vi.advanceTimersByTime(70);
      });
      expect(onCmd).toHaveBeenCalledTimes(2);
      act(() => {
        root.render(
          <DskyPanel
            dsky={makeMockDsky()}
            operationMode="MANUAL"
            stageId="POWERED_DESCENT"
            onCommand={onCmd}
          />
        );
      });
      act(() => {
        vi.advanceTimersByTime(1000);
      });
      expect(onCmd).toHaveBeenCalledTimes(2);
    } finally {
      vi.useRealTimers();
    }
  });
});

function makeMockCislunar(overrides: Partial<CislunarTelemetry> = {}): CislunarTelemetry {
  return {
    stackConfig: "CSM_LM_DOCKED",
    activeEngine: "SPS",
    engineIgnited: true,
    engineThrustN: CSM_SPEC.spsThrustVacN,
    engineIspSec: CSM_SPEC.spsIspVacSec,
    gimbalPitchRad: 0.015,
    gimbalYawRad: -0.01,
    s4bPropellantKg: 0,
    s4bPropellantInitialKg: SIVB_TLI_SPEC.initialPropellantKg,
    spsPropellantKg: 14_200,
    spsPropellantInitialKg: CSM_SPEC.spsPropellantLoadedKg,
    smRcsPropellantKg: 540,
    dominantBody: "MOON",
    earthDistanceM: 386_200_000,
    earthAltitudeM: 379_828_991,
    earthSpeedMps: 1_510,
    moonPositionEciM: [384_400_000, 0, 0],
    moonVelocityEciMps: [0, 1_022, 0],
    moonDistanceM: MOON_RADIUS + 115_000,
    moonAltitudeM: 115_000,
    moonRelativeSpeedMps: 1_630,
    lunarPeriluneAltM: 115_000,
    timeToPeriluneSec: 185,
    losBehindMoon: true,
    slaPanelsDeployed: true,
    lmDocked: true,
    dockingRangeM: 0,
    dockingClosureMps: 0,
    vgoMps: 420.5,
    burnDurationSec: 192.4,
    ptcRollActive: false,
    coastIntegratorActive: false,
    ...overrides,
  };
}

describe("Cislunar & LOI Stage UI, SOI Orbital Math & High-Warp Controls", () => {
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

  it("enables CISLUNAR_LOI in TopBar, sends LOAD_STAGE TLI_FULL on click, and renders high-warp controls (64x, 512x, 4096x)", () => {
    const mock = createMockSimClient();
    const mockRenderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => mockRenderer} />);
    });

    const cislunarToggle = container.querySelector(
      '[data-testid="stage-toggle-CISLUNAR_LOI"]'
    ) as HTMLButtonElement;
    expect(cislunarToggle).not.toBeNull();
    expect(cislunarToggle.textContent).toBe("CISLUNAR");

    // Click CISLUNAR stage toggle -> sends LOAD_STAGE with default preset TLI_FULL
    act(() => {
      cislunarToggle.click();
    });
    expect(mock.sent).toContainEqual({
      type: "LOAD_STAGE",
      stageId: "CISLUNAR_LOI",
      preset: "TLI_FULL",
    });

    // Brand switches to CSM-107 Columbia and high-warp buttons appear
    expect(container.querySelector('[data-testid="brand-mark"]')?.textContent).toBe(
      "PERILUNE // CSM-107 COLUMBIA"
    );
    expect(container.querySelector('[data-testid="btn-time-scale-64"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="btn-time-scale-512"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="btn-time-scale-4096"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="preset-TLI_FULL"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="preset-LOI_BURN"]')).not.toBeNull();

    // Clicking 4096x dispatches SET_TIME_SCALE 4096
    act(() => {
      (container.querySelector('[data-testid="btn-time-scale-4096"]') as HTMLButtonElement).click();
    });
    expect(mock.sent).toContainEqual({ type: "SET_TIME_SCALE", timeScale: 4096 });

    // Emit a cislunar LOI_BURN snapshot with FAR-SIDE LOS
    const cislunar = makeMockCislunar();
    const snap = makeMockSnapshot({
      stage: CISLUNAR_LOI_STAGE,
      phase: "LOI_BURN",
      cislunar,
      launch: undefined,
      klumpp: { ...makeMockKlumpp(), program: 40, tgoSec: 175 },
    });
    act(() => {
      mock.emit({ type: "SNAPSHOT", snapshot: snap });
    });

    expect(container.querySelector('[data-testid="cislunar-status-badge"]')?.textContent).toContain(
      "LOI-1"
    );
    expect(container.querySelector('[data-testid="cislunar-soi-badge"]')?.textContent).toBe("LOS");
    expect(container.querySelector('[data-testid="contact-light"]')).toBeNull();

    // Switch right inspector to VEHICLE -> renders CsmVehicleSection
    act(() => {
      (container.querySelector('[data-testid="tab-vehicle"]') as HTMLButtonElement).click();
    });
    expect(container.querySelector('[data-testid="csm-stack-panel"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="csm-los-badge"]')?.textContent).toBe(
      "FAR-SIDE LOS"
    );
  });

  it("CsmVehicleSection renders stack config, Earth/Moon ranges, FAR-SIDE LOS badge, propulsion, and 16-jet SM RCS", () => {
    const baseVehicle = makeMockVehicle();
    const smRcsJets: VehicleState6Dof["rcsJets"] = ([1, 2, 3, 4] as const).flatMap((quad) =>
      (["U", "D", "F", "A"] as const).map((dir, idx) => ({
        id: `Q${quad}-${dir}`,
        quad,
        positionBodyM: [0, 0, 0] as const,
        forceDirBody: [0, 0, 1] as const,
        channel: quad <= 2 ? AgcChannelIds.CHAN_PYJETS : AgcChannelIds.CHAN_ROLLJETS,
        bitMask: 1 << idx,
        thrustN: CSM_SPEC.smRcsJetThrustN,
        firing: quad === 1 && idx === 0,
        dutyCycle: quad === 1 && idx === 0 ? 0.5 : 0,
        pulseCount: quad * 10 + idx,
      }))
    );
    const vehicle: VehicleState6Dof = {
      ...baseVehicle,
      rcsJets: smRcsJets,
      mass: {
        ...baseVehicle.mass,
        totalMassKg: 43_000,
        dryMassKg: CSM_SPEC.dryMassKg + 15_103,
      },
    };
    const cislunar = makeMockCislunar({
      stackConfig: "CSM_LM_DOCKED",
      losBehindMoon: true,
      ptcRollActive: true,
    });

    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <VehicleInspector
            vehicle={vehicle}
            events={[]}
            activeVehicle="CSM_COLUMBIA"
            cislunar={cislunar}
          />
        </ObservatoryPopupProvider>
      );
    });

    expect(container.querySelector('[data-testid="csm-stack-config"]')?.textContent).toBe(
      "CSM + LM DOCKED"
    );
    expect(container.querySelector('[data-testid="csm-soi-tag"]')?.textContent).toBe("LUNAR SOI");
    expect(container.querySelector('[data-testid="csm-los-badge"]')?.textContent).toBe(
      "FAR-SIDE LOS"
    );
    expect(container.querySelector('[data-testid="csm-ptc-badge"]')?.textContent).toBe("PTC ROLL");
    expect(container.querySelector('[data-testid="csm-earth-dist"]')?.textContent).toContain("Mm");
    expect(container.querySelector('[data-testid="csm-moon-dist"]')?.textContent).toContain("km");
    expect(container.querySelector('[data-testid="csm-propulsion-panel"]')?.textContent).toContain(
      "AJ10-137 SPS"
    );
    expect(container.querySelector('[data-testid="csm-tvc-crosshair"]')).not.toBeNull();
    // 16 SM RCS jets rendered across 4 quads, with CSM Service Module R-4D popup (no LM copy)
    const rcsJets = container.querySelectorAll('[data-testid="csm-rcs-panel"] .obs-rcs-jet');
    expect(rcsJets).toHaveLength(16);
    act(() => {
      rcsJets[0].dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    const rcsPopup = document.body.querySelector('[data-testid="observatory-popup"]');
    expect(rcsPopup?.textContent).toContain("Service Module");
    expect(rcsPopup?.textContent).toContain("R-4D");
    expect(rcsPopup?.textContent).not.toContain("LM hull");
  });

  it("computeOrbitalFlightStats switches between Earth-centric (TLI) and Moon-centric (LOI-1) elements and computes coast ΔV with nominal Isp fallback", () => {
    // 1) Earth SOI: 185.2 km circular Earth Parking Orbit (ECI) with S-IVB engine shut down (isp = 0 -> fallback 421 s)
    const rEpo = EARTH_BODY.radiusM + 185_200;
    const vEpo = Math.sqrt(EARTH_BODY.muM3PerS2 / rEpo);
    const baseVehicle = makeMockVehicle();
    const epoVehicle: VehicleState6Dof = {
      ...baseVehicle,
      positionEnuM: [rEpo, 0, 0],
      velocityEnuMps: [0, vEpo, 0],
      mass: {
        ...baseVehicle.mass,
        totalMassKg: 130_000,
        dryMassKg: 60_300,
      },
    };
    const epoCislunar = makeMockCislunar({
      stackConfig: "SIVB_STACK",
      activeEngine: "NONE",
      engineIgnited: false,
      engineThrustN: 0,
      engineIspSec: 0,
      s4bPropellantKg: 69_700,
      s4bPropellantInitialKg: 69_700,
      dominantBody: "EARTH",
      earthDistanceM: rEpo,
      earthAltitudeM: 185_200,
      earthSpeedMps: vEpo,
      losBehindMoon: false,
    });

    const earthStats = computeOrbitalFlightStats(
      epoVehicle,
      [0, 0, 0],
      EARTH_INERTIAL_FRAME_DESCRIPTOR,
      null,
      epoCislunar
    );
    expect(earthStats.orbitRegime).toBe("ORBITAL");
    expect(earthStats.apoapsisM!).toBeCloseTo(185_200, -2);
    expect(earthStats.periapsisM!).toBeCloseTo(185_200, -2);
    expect(earthStats.periodSec).toBeGreaterThan(5_000);
    expect(earthStats.propulsion.engineLabel).toBe("S-IVB J-2");
    expect(earthStats.propulsion.ispSec).toBe(SIVB_TLI_SPEC.ispVacSec);
    expect(earthStats.propulsion.localTwr).toBe(0);
    expect(earthStats.propulsion.remainingDeltaVMps).toBeGreaterThan(3_000);

    // 2) Lunar SOI: 115 km circular retrograde lunar orbit (MCI relative to moving Moon) with SPS coast (isp = 0 -> fallback 314.5 s)
    const moonPos: [number, number, number] = [384_400_000, 0, 0];
    const moonVel: [number, number, number] = [0, 1_022, 0];
    const rLunar = MOON_BODY.radiusM + 115_000;
    const vLunar = Math.sqrt(MOON_BODY.muM3PerS2 / rLunar);
    const lunarVehicle: VehicleState6Dof = {
      ...baseVehicle,
      positionEnuM: [moonPos[0] + rLunar, moonPos[1], moonPos[2]],
      velocityEnuMps: [moonVel[0], moonVel[1] - vLunar, moonVel[2]],
      mass: {
        ...baseVehicle.mass,
        totalMassKg: 35_000,
        dryMassKg: CSM_SPEC.dryMassKg + 15_103,
      },
    };
    const lunarCislunar = makeMockCislunar({
      stackConfig: "CSM_LM_DOCKED",
      activeEngine: "NONE",
      engineIgnited: false,
      engineThrustN: 0,
      engineIspSec: 0,
      spsPropellantKg: 7_997,
      spsPropellantInitialKg: CSM_SPEC.spsPropellantLoadedKg,
      dominantBody: "MOON",
      moonPositionEciM: moonPos,
      moonVelocityEciMps: moonVel,
      moonDistanceM: rLunar,
      moonAltitudeM: 115_000,
      moonRelativeSpeedMps: vLunar,
      losBehindMoon: true,
    });

    const lunarStats = computeOrbitalFlightStats(
      lunarVehicle,
      [0, 0, 0],
      EARTH_INERTIAL_FRAME_DESCRIPTOR,
      null,
      lunarCislunar
    );
    expect(lunarStats.orbitRegime).toBe("ORBITAL");
    expect(lunarStats.apoapsisM!).toBeCloseTo(115_000, -2);
    expect(lunarStats.periapsisM!).toBeCloseTo(115_000, -2);
    expect(lunarStats.isRetrograde).toBe(true);
    expect(lunarStats.periodSec).toBeGreaterThan(6_800);
    expect(lunarStats.propulsion.engineLabel).toBe("CSM SPS");
    expect(lunarStats.propulsion.ispSec).toBe(CSM_SPEC.spsIspVacSec);
    expect(lunarStats.propulsion.localTwr).toBe(0);
    expect(lunarStats.propulsion.remainingDeltaVMps).toBeGreaterThan(750);

    // 3) Hyperbolic lunar approach inside Lunar SOI (ecc > 1, orbitRegime = ESCAPE, Ap = ESC)
    const vHyperbolic = Math.sqrt((2 * MOON_BODY.muM3PerS2) / rLunar) + 450; // > lunar escape speed (~2,300 m/s)
    const hypVehicle: VehicleState6Dof = {
      ...baseVehicle,
      positionEnuM: [moonPos[0] + rLunar, moonPos[1], moonPos[2]],
      velocityEnuMps: [moonVel[0], moonVel[1] - vHyperbolic, moonVel[2]],
      mass: lunarVehicle.mass,
    };
    const hypStats = computeOrbitalFlightStats(
      hypVehicle,
      [0, 0, 0],
      EARTH_INERTIAL_FRAME_DESCRIPTOR,
      null,
      {
        ...lunarCislunar,
        moonRelativeSpeedMps: vHyperbolic,
      }
    );
    expect(hypStats.orbitRegime).toBe("ESCAPE");
    expect(hypStats.eccentricity!).toBeGreaterThan(1);
    expect(hypStats.apoapsisM).toBeNull();
    expect(hypStats.periodSec).toBeNull();
    expect(hypStats.periapsisM!).toBeCloseTo(115_000, -2);
    expect(formatApsisLabel(hypStats.apoapsisM, "Ap", hypStats.orbitRegime)).toBe("ESC");
  });

  it("FlightStatsBar, GuidanceInspector, and DskyPanel render cislunar readouts, VGO, LOS, P15/P40 summary, and V06 N40/N62/N81 macros cleanly", () => {
    const vehicle = makeMockVehicle();
    const cislunar = makeMockCislunar({
      dominantBody: "MOON",
      losBehindMoon: true,
      vgoMps: 312,
      burnDurationSec: 180,
    });

    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <FlightStatsBar
            vehicle={vehicle}
            frame={EARTH_INERTIAL_FRAME_DESCRIPTOR}
            cislunar={cislunar}
            stageId="CISLUNAR_LOI"
          />
          <GuidanceInspector
            dap={makeMockDap()}
            klumpp={{ ...makeMockKlumpp(), program: 40, tgoSec: 120 }}
            vehicle={vehicle}
            stageId="CISLUNAR_LOI"
            cislunar={cislunar}
          />
          <DskyPanel
            dsky={makeMockDsky({ prog: "40", verb: "06", noun: "40", alarmCode: null })}
            operationMode="MANUAL"
            stageId="CISLUNAR_LOI"
            onCommand={vi.fn()}
          />
        </ObservatoryPopupProvider>
      );
    });

    expect(container.querySelector('[data-testid="fs-soi-alt-sub"]')?.textContent).toBe("MOON ALT");
    expect(container.querySelector('[data-testid="fs-los-badge"]')?.textContent).toBe("LOS");
    expect(container.querySelector('[data-testid="fs-vgo"]')?.textContent).toContain("312 m/s");
    expect(container.querySelector('[data-testid="cislunar-guidance-panel"]')).not.toBeNull();
    expect(
      container.querySelector('[data-testid="cislunar-guidance-summary"]')?.textContent
    ).toContain("P40 SPS BURN");
    expect(
      container.querySelector('[data-testid="cislunar-guidance-summary"]')?.textContent
    ).toContain("FAR-SIDE LOS");
    expect(container.querySelector('[data-testid="landing-radar-block"]')).toBeNull();
    expect(container.querySelector('[data-testid="guidance-lpd-gauge"]')).toBeNull();
    expect(container.querySelector('[data-testid="dsky-macro-v06n40"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="dsky-macro-v06n62"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="dsky-macro-v06n81"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="dsky-macro-rr-overload"]')).toBeNull();
    // ECI position rows labeled X/Y/Z POS in Cislunar GuidanceInspector
    const stateTblText =
      container.querySelector('[data-testid="guidance-state-table"]')?.textContent ?? "";
    expect(stateTblText).toContain("X POS");
    expect(stateTblText).toContain("Y POS");
    expect(stateTblText).toContain("Z POS");
  });

  it("renders cislunar-accurate ACA stick and DSKY PROG popups without Klumpp copy and omits SURF projection on cislunar ScaleBar", () => {
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <ControlPanel
            operationMode="AUTO"
            controlMode="PGNS_AUTO"
            perturbations={{
              j2Gravity: true,
              coriolisAndCentrifugal: false,
              sloshDamping: false,
              cgShiftWithBurn: true,
              radarNoise: false,
              rrSlewAlarm1202: false,
              boulderFieldAtLanding: false,
            }}
            stick={{ pitch: 0.4, roll: 0.2, yaw: 0 }}
            dps={makeMockVehicle().dps}
            klumpp={{ ...makeMockKlumpp(), program: 40 }}
            stageId="CISLUNAR_LOI"
            onCommand={vi.fn()}
          />
          <DskyPanel
            dsky={makeMockDsky({ prog: "40", verb: "06", noun: "40", alarmCode: null })}
            operationMode="AUTO"
            stageId="CISLUNAR_LOI"
            onCommand={vi.fn()}
          />
          <ScaleBar
            cameraState={{
              mode: "CHASE_ORBIT",
              azimuthRad: 0,
              elevationRad: 0.4,
              distanceM: 50_000,
              fovDeg: 46,
              positionEnuM: [0, -40_000, 30_000],
              targetEnuM: [0, 0, 0],
            }}
            viewportHeightPx={900}
            altitudeM={185_200}
            stageId="CISLUNAR_LOI"
          />
        </ObservatoryPopupProvider>
      );
    });

    const stick = container.querySelector('[data-testid="vector-aca-stick"]') as Element;
    act(() => {
      stick.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    const stickPopup = document.body.querySelector('[data-testid="observatory-popup"]');
    expect(stickPopup?.textContent).toContain("Colossus");
    expect(stickPopup?.textContent).toContain("SM RCS");
    expect(stickPopup?.textContent).not.toContain("Klumpp");

    const prog = container.querySelector('[data-testid="dsky-prog"]') as HTMLElement;
    act(() => {
      prog.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    const progPopup = document.body.querySelector('[data-testid="observatory-popup"]');
    expect(progPopup?.textContent).toContain("P15");
    expect(progPopup?.textContent).toContain("P40");
    expect(progPopup?.textContent).toContain("LOI-1");

    // ScaleBar omits non-physical SURF ≈ projection in deep-space Cislunar mode
    expect(container.querySelector('[data-testid="scale-bar"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="scale-bar-surf"]')).toBeNull();
  });
});

function makeMockLvdc(overrides: Partial<LvdcSnapshot> = {}): LvdcSnapshot {
  return {
    mode: "S2_IGM",
    authority: "LVDC_PRIMARY",
    activeStage: 2,
    cycleCount: 1420,
    majorModeLabel: "S-II IGM",
    igmPitchCmdDeg: 28.4,
    igmYawCmdDeg: -0.6,
    igmRollCmdDeg: 72.0,
    gimbalPitchCmdRad: 0.025,
    gimbalYawCmdRad: -0.012,
    targetOrbitAltKm: 185.2,
    velocityToGoMps: 4_120.5,
    timeToCutoffSec: 214.3,
    injectionTimeSec: null,
    navSpeedMps: 3_672.1,
    navAltitudeM: 124_500,
    discreteFlags: {
      holdDownRelease: true,
      centerEngineCutoff: false,
      stageSepArm: true,
      interstageJettison: true,
      lesJettison: true,
      engineCutoff: false,
    },
    ...overrides,
  };
}

describe("LVDC vs. AGC Authority UI & Inspectable Telemetry", () => {
  let container: HTMLDivElement;
  let root: Root;

  beforeEach(() => {
    hideIntroPermanently();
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

  it("GuidanceInspector renders IBM LVDC / ST-124M panel during Launch and S-IVB TLI, switches to CMC BACKUP, and hides when DETACHED", () => {
    const dap = makeMockDap();
    const vehicle = makeMockVehicle();
    const launch = makeMockLaunch({ activeStage: 2, stageName: "S-II" });
    const launchLvdc = makeMockLvdc();

    // 1. Saturn V Launch — LVDC PRIMARY
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <GuidanceInspector
            dap={dap}
            klumpp={{ ...makeMockKlumpp(), program: 11 }}
            vehicle={vehicle}
            stageId="LAUNCH_TLI"
            launch={launch}
            lvdc={launchLvdc}
          />
        </ObservatoryPopupProvider>
      );
    });

    const lvdcPanel = container.querySelector('[data-testid="lvdc-guidance-panel"]');
    expect(lvdcPanel).not.toBeNull();
    expect(container.querySelector('[data-testid="lvdc-authority-status"]')?.textContent).toBe(
      "LVDC PRIMARY"
    );
    expect(container.querySelector('[data-testid="lvdc-major-mode"]')?.textContent).toContain(
      "S-II IGM"
    );
    expect(container.querySelector('[data-testid="lvdc-vg-tgo"]')?.textContent).toContain(
      "4120.5 m/s"
    );
    expect(container.querySelector('[data-testid="lvdc-discretes"]')?.textContent).toContain(
      "HOLD-DOWN"
    );
    expect(container.querySelector('[data-testid="lvdc-discretes"]')?.textContent).toContain(
      "INTERSTAGE"
    );
    expect(
      container.querySelector('[data-testid="guidance-program-header"]')?.textContent
    ).toContain("CMC P11 ASCENT MONITOR (BACKUP)");

    // Hover LVDC steering block -> accurate LVDC IGM popup
    const igmCmd = container.querySelector('[data-testid="lvdc-igm-cmd"]') as HTMLElement;
    act(() => {
      igmCmd.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    const lvdcPopup = document.body.querySelector('[data-testid="observatory-popup"]');
    expect(lvdcPopup?.textContent).toContain("LVDC IGM STEERING");
    expect(lvdcPopup?.textContent).toContain("4121 m/s");

    // 2. Saturn V Launch — CMC BACKUP (MANUAL override)
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <GuidanceInspector
            dap={dap}
            klumpp={{ ...makeMockKlumpp(), program: 11 }}
            vehicle={vehicle}
            stageId="LAUNCH_TLI"
            launch={launch}
            lvdc={makeMockLvdc({ authority: "CMC_BACKUP" })}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="lvdc-guidance-panel"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="lvdc-authority-status"]')?.textContent).toBe(
      "CMC BACKUP"
    );

    // 3. Cislunar S-IVB TLI — LVDC PRIMARY + CMC P15 TLI MONITOR (BACKUP)
    const tliCislunar = makeMockCislunar({
      stackConfig: "SIVB_STACK",
      activeEngine: "J2_TLI",
      dominantBody: "EARTH",
      losBehindMoon: false,
      vgoMps: 2_450,
    });
    const tliLvdc = makeMockLvdc({
      mode: "TLI_IGM",
      authority: "LVDC_PRIMARY",
      activeStage: 3,
      majorModeLabel: "TLI IGM",
      velocityToGoMps: 2_450.2,
      timeToCutoffSec: 185.0,
      injectionTimeSec: null,
    });
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <GuidanceInspector
            dap={dap}
            klumpp={{ ...makeMockKlumpp(), program: 15, tgoSec: 185 }}
            vehicle={vehicle}
            stageId="CISLUNAR_LOI"
            cislunar={tliCislunar}
            lvdc={tliLvdc}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="lvdc-guidance-panel"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="lvdc-authority-status"]')?.textContent).toBe(
      "LVDC PRIMARY"
    );
    expect(
      container.querySelector('[data-testid="guidance-program-header"]')?.textContent
    ).toContain("CMC P15 TLI MONITOR (BACKUP)");

    // 4. Cislunar LOI-1 — LVDC DETACHED -> hides LVDC panel and shows CMC P20 / P40 PRIMARY GUIDANCE
    const loiCislunar = makeMockCislunar({
      stackConfig: "CSM_LM_DOCKED",
      activeEngine: "SPS",
      dominantBody: "MOON",
    });
    const detachedLvdc = makeMockLvdc({
      mode: "DETACHED",
      authority: "DETACHED",
      majorModeLabel: "DETACHED",
      velocityToGoMps: 0,
      timeToCutoffSec: 0,
      injectionTimeSec: null,
    });
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <GuidanceInspector
            dap={dap}
            klumpp={{ ...makeMockKlumpp(), program: 40, tgoSec: 120 }}
            vehicle={vehicle}
            stageId="CISLUNAR_LOI"
            cislunar={loiCislunar}
            lvdc={detachedLvdc}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="lvdc-guidance-panel"]')).toBeNull();
    expect(
      container.querySelector('[data-testid="guidance-program-header"]')?.textContent
    ).toContain("CMC P20 / P40 PRIMARY GUIDANCE");
    expect(container.querySelector('[data-testid="lvdc-detached-note"]')?.textContent).toBe(
      "LVDC DETACHED"
    );
  });

  it("TopBar displays live LVDC PRI / CMC BKUP / CMC PRI authority badges with honest popups and flushes urgently on authority change", () => {
    const mock = createMockSimClient();
    const mockRenderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => mockRenderer} />);
    });

    const baseLaunchSnap: ObservatorySnapshot = {
      ...makeMockSnapshot(),
      stage: LAUNCH_TLI_STAGE,
      phase: "S2_BOOST",
      launch: makeMockLaunch({ activeStage: 2, stageName: "S-II" }),
      lvdc: makeMockLvdc({ authority: "LVDC_PRIMARY" }),
    };

    act(() => {
      mock.emit({
        type: "READY",
        romName: "COLOSSUS-249",
        romVersion: "1.0",
        terrainMeta: null,
        stage: LAUNCH_TLI_STAGE,
      });
      mock.emit({ type: "SNAPSHOT", snapshot: baseLaunchSnap });
    });

    const badge = container.querySelector('[data-testid="lvdc-authority-badge"]') as HTMLElement;
    expect(badge).not.toBeNull();
    expect(badge.textContent).toBe("LVDC PRI");

    // Hover authority badge -> honest LVDC PRIMARY popup
    vi.useFakeTimers();
    try {
      act(() => {
        badge.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
        vi.advanceTimersByTime(450);
      });
      const popup = document.body.querySelector('[data-testid="observatory-popup"]');
      expect(popup?.textContent).toContain("LVDC PRIMARY");
      expect(popup?.textContent).toContain("ST-124M");

      // Immediate second snapshot with CMC_BACKUP must flush urgently (bypassing 80ms throttle)
      act(() => {
        mock.emit({
          type: "SNAPSHOT",
          snapshot: {
            ...baseLaunchSnap,
            lvdc: makeMockLvdc({ authority: "CMC_BACKUP" }),
          },
        });
      });
      expect(container.querySelector('[data-testid="lvdc-authority-badge"]')?.textContent).toBe(
        "CMC BKUP"
      );

      // Switch to CISLUNAR_LOI: stale Launch LVDC badge disappears until matching CISLUNAR_LOI snapshot arrives
      act(() => {
        (
          container.querySelector('[data-testid="stage-toggle-CISLUNAR_LOI"]') as HTMLButtonElement
        ).click();
      });
      expect(container.querySelector('[data-testid="lvdc-authority-badge"]')).toBeNull();

      act(() => {
        mock.emit({
          type: "SNAPSHOT",
          snapshot: {
            ...makeMockSnapshot(),
            stage: CISLUNAR_LOI_STAGE,
            phase: "LOI_BURN",
            cislunar: makeMockCislunar(),
            lvdc: makeMockLvdc({ mode: "DETACHED", authority: "DETACHED" }),
          },
        });
      });
      const cmcPriBadge = container.querySelector(
        '[data-testid="lvdc-authority-badge"]'
      ) as HTMLElement;
      expect(cmcPriBadge.textContent).toBe("CMC PRI");

      act(() => {
        cmcPriBadge.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
        vi.advanceTimersByTime(450);
      });
      const detachedPopup = document.body.querySelector('[data-testid="observatory-popup"]');
      expect(detachedPopup?.textContent).toContain("CMC PRIMARY");
      expect(detachedPopup?.textContent).toContain("LVDC DETACHED");
    } finally {
      vi.useRealTimers();
    }
  });

  it("SaturnVVehicleSection and CsmVehicleSection show live FLIGHT COMPUTER pills with accurate popups", () => {
    const vehicle = makeMockVehicle();
    const launch = makeMockLaunch();

    // Saturn V — LVDC PRIMARY
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <VehicleInspector
            vehicle={vehicle}
            events={[]}
            activeVehicle="SATURN_V"
            launch={launch}
            lvdc={makeMockLvdc({ authority: "LVDC_PRIMARY" })}
          />
        </ObservatoryPopupProvider>
      );
    });
    const saturnPill = container.querySelector(
      '[data-testid="saturn-flight-computer-pill"]'
    ) as HTMLElement;
    expect(saturnPill.textContent).toBe("LVDC PRIMARY");
    act(() => {
      saturnPill.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    expect(document.body.querySelector('[data-testid="observatory-popup"]')?.textContent).toContain(
      "IBM LVDC"
    );

    // Saturn V — CMC BACKUP
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <VehicleInspector
            vehicle={vehicle}
            events={[]}
            activeVehicle="SATURN_V"
            launch={launch}
            lvdc={makeMockLvdc({ authority: "CMC_BACKUP" })}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(
      container.querySelector('[data-testid="saturn-flight-computer-pill"]')?.textContent
    ).toBe("CMC BACKUP");

    // CSM — LVDC (S-IVB TLI)
    const tliCislunar = makeMockCislunar({ stackConfig: "SIVB_STACK", activeEngine: "J2_TLI" });
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <VehicleInspector
            vehicle={vehicle}
            events={[]}
            activeVehicle="CSM_COLUMBIA"
            cislunar={tliCislunar}
            lvdc={makeMockLvdc({ mode: "TLI_IGM", authority: "LVDC_PRIMARY" })}
          />
        </ObservatoryPopupProvider>
      );
    });
    const csmTliPill = container.querySelector(
      '[data-testid="csm-flight-computer-pill"]'
    ) as HTMLElement;
    expect(csmTliPill.textContent).toBe("LVDC (S-IVB TLI)");
    act(() => {
      csmTliPill.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    expect(document.body.querySelector('[data-testid="observatory-popup"]')?.textContent).toContain(
      "S-IVB"
    );

    // CSM — CMC COLOSSUS (after LVDC detachment)
    const loiCislunar = makeMockCislunar({ stackConfig: "CSM_LM_DOCKED", activeEngine: "SPS" });
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <VehicleInspector
            vehicle={vehicle}
            events={[]}
            activeVehicle="CSM_COLUMBIA"
            cislunar={loiCislunar}
            lvdc={makeMockLvdc({ mode: "DETACHED", authority: "DETACHED" })}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="csm-flight-computer-pill"]')?.textContent).toBe(
      "CMC COLOSSUS"
    );
  });
});

function makeMockMission(
  overrides: Partial<MissionContinuityTelemetry> = {}
): MissionContinuityTelemetry {
  return {
    continuousMission: true,
    activeLeg: "LAUNCH",
    missionElapsedSec: 120,
    propellants: {
      s1cPropKg: 1_200_000,
      s2PropKg: 456_100,
      s4bPropKg: 108_600,
      spsPropKg: 18_100,
      smRcsPropKg: 600,
      lmDpsFuelKg: 3_154,
      lmDpsOxKg: 5_046,
      lmApsPropKg: 2_319,
      lmRcsPropKg: 287,
      lmGearDeployFrac: 0,
      lmUndocked: false,
    },
    handoffCount: 0,
    tliWindowSec: null,
    mcc2DeltaVMps: null,
    doiWindowSec: null,
    ...overrides,
  };
}

describe("Continuous Full-Mission Leg Tracking, Propellant Tree & LM-5 Hardware UI", () => {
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

  it("synchronizes activeStage seamlessly across LAUNCH_TLI -> CISLUNAR_LOI -> POWERED_DESCENT without sending LOAD_STAGE and adapts warp controls dynamically", () => {
    const mock = createMockSimClient();
    const mockRenderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => mockRenderer} />);
    });
    expect(mock.sent).toEqual([{ type: "INIT", stageId: "LAUNCH_TLI", preset: "FULL_MISSION" }]);

    // 1. Launch leg snapshot (maxTimeScale 16 -> 16× warp button, no 4096×)
    const launchSnap = makeMockSnapshot({
      stage: LAUNCH_TLI_STAGE,
      phase: "EARTH_ORBIT",
      launch: makeMockLaunch({ activeStage: 4, stageName: "S-IVB" }),
      mission: makeMockMission({
        activeLeg: "LAUNCH",
        missionElapsedSec: 720,
        handoffCount: 0,
        tliWindowSec: 9_856,
      }),
    });
    act(() => {
      mock.emit({ type: "SNAPSHOT", snapshot: launchSnap });
    });
    expect(container.querySelector('[data-testid="continuous-mission-badge"]')?.textContent).toBe(
      "FULL MISSION"
    );
    expect(
      container
        .querySelector('[data-testid="stage-toggle-LAUNCH_TLI"]')
        ?.getAttribute("aria-pressed")
    ).toBe("true");
    expect(container.querySelector('[data-testid="btn-time-scale-16"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="btn-time-scale-4096"]')).toBeNull();

    // 2. Seamless handoff to CISLUNAR_LOI (LM_UNDOCKING phase) -> activeStage auto-syncs, 4096× appears, ZERO LOAD_STAGE sent!
    const cislunarUndockSnap = makeMockSnapshot({
      stage: CISLUNAR_LOI_STAGE,
      phase: "LM_UNDOCKING",
      cislunar: makeMockCislunar({
        dominantBody: "MOON",
        stackConfig: "CSM_LM_DOCKED",
        lmDocked: false,
      }),
      mission: makeMockMission({
        activeLeg: "CISLUNAR",
        missionElapsedSec: 360_000,
        handoffCount: 1,
        mcc2DeltaVMps: 6.42,
        doiWindowSec: 364_200,
        propellants: {
          ...makeMockMission().propellants,
          s1cPropKg: 0,
          s2PropKg: 0,
          s4bPropKg: 0,
          spsPropKg: 7_450,
          lmGearDeployFrac: 0.5,
          lmUndocked: true,
        },
      }),
    });
    act(() => {
      mock.emit({ type: "SNAPSHOT", snapshot: cislunarUndockSnap });
    });
    expect(mock.sent.filter((c) => c.type === "LOAD_STAGE")).toHaveLength(0);
    expect(
      container
        .querySelector('[data-testid="stage-toggle-CISLUNAR_LOI"]')
        ?.getAttribute("aria-pressed")
    ).toBe("true");
    expect(container.querySelector('[data-testid="phase-pill"]')?.textContent).toBe("LM UNDOCKING");
    expect(container.querySelector('[data-testid="cislunar-status-badge"]')?.textContent).toBe(
      "LM UNDOCK"
    );
    expect(container.querySelector('[data-testid="btn-time-scale-4096"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="preset-LUNAR_ORBIT_DOI"]')).not.toBeNull();

    // 3. DOI_BURN phase badge renders cleanly
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: {
          ...cislunarUndockSnap,
          phase: "DOI_BURN",
          cislunar: makeMockCislunar({
            dominantBody: "MOON",
            engineIgnited: true,
          }),
        },
      });
    });
    expect(container.querySelector('[data-testid="phase-pill"]')?.textContent).toBe("DOI BURN");
    expect(container.querySelector('[data-testid="cislunar-status-badge"]')?.textContent).toBe(
      "DOI · DPS"
    );

    // 4. Seamless handoff to POWERED_DESCENT -> activeStage auto-syncs, warp clamps back to 16×, ZERO LOAD_STAGE sent!
    const descentSnap = makeMockSnapshot({
      stage: POWERED_DESCENT_STAGE,
      phase: "P63_BRAKING",
      mission: makeMockMission({
        activeLeg: "DESCENT",
        missionElapsedSec: 369_185,
        handoffCount: 2,
        propellants: {
          ...makeMockMission().propellants,
          s1cPropKg: 0,
          s2PropKg: 0,
          s4bPropKg: 0,
          spsPropKg: 7_450,
          lmDpsFuelKg: 3_080,
          lmDpsOxKg: 4_920,
          lmGearDeployFrac: 1,
          lmUndocked: true,
        },
      }),
    });
    act(() => {
      mock.emit({ type: "SNAPSHOT", snapshot: descentSnap });
    });
    expect(mock.sent.filter((c) => c.type === "LOAD_STAGE")).toHaveLength(0);
    expect(
      container
        .querySelector('[data-testid="stage-toggle-POWERED_DESCENT"]')
        ?.getAttribute("aria-pressed")
    ).toBe("true");
    expect(container.querySelector('[data-testid="btn-time-scale-4096"]')).toBeNull();
    expect(container.querySelector('[data-testid="btn-time-scale-16"]')).not.toBeNull();

    // Resetting while activePreset is still FULL_MISSION reloads LAUNCH_TLI + FULL_MISSION cleanly
    const resetBtn = container.querySelector('[data-testid="btn-reset"]') as HTMLButtonElement;
    act(() => {
      resetBtn.click();
    });
    expect(mock.sent.at(-1)).toEqual({
      type: "LOAD_STAGE",
      stageId: "LAUNCH_TLI",
      preset: "FULL_MISSION",
    });
  });

  it("VehicleInspector and GuidanceInspector display LM-5 gear states, continuous propellant tree, exact handoffs, and maneuver windows with popups", () => {
    const vehicle = makeMockVehicle();
    const launch = makeMockLaunch();
    const cislunar = makeMockCislunar({ dominantBody: "MOON", lmDocked: false });
    const snap = makeMockSnapshot();

    // Launch leg: LM-5 gear STOWED IN SLA (0%), full propellant tree carried from T+0
    const launchMission = makeMockMission({
      activeLeg: "LAUNCH",
      handoffCount: 0,
      tliWindowSec: 9_856,
    });
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <VehicleInspector
            vehicle={vehicle}
            events={[]}
            activeVehicle="SATURN_V"
            launch={launch}
            mission={launchMission}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(
      container.querySelector('[data-testid="mission-lm-gear-status"]')?.textContent
    ).toContain("STOWED IN SLA");
    expect(
      container.querySelector('[data-testid="mission-lm-dock-status"]')?.textContent
    ).toContain("STOWED IN SLA");
    expect(container.querySelector('[data-testid="mission-handoff-count"]')?.textContent).toContain(
      "0 EXACT"
    );
    expect(container.querySelector('[data-testid="mission-tli-window"]')?.textContent).toContain(
      "002:44:16"
    );
    expect(container.querySelector('[data-testid="prop-tree-s1c"]')?.textContent).toContain(
      "1200.0 t"
    );
    expect(container.querySelector('[data-testid="prop-tree-lm-dps"]')?.textContent).toContain(
      "8200 kg"
    );
    expect(container.querySelector('[data-testid="prop-tree-lm-aps"]')?.textContent).toContain(
      "2319 kg"
    );

    // Cislunar LM_UNDOCKING: gear DEPLOYING 45%, MCC-2 & DOI windows populated
    const undockMission = makeMockMission({
      activeLeg: "CISLUNAR",
      handoffCount: 1,
      mcc2DeltaVMps: 4.35,
      doiWindowSec: 364_200,
      propellants: {
        ...launchMission.propellants,
        s1cPropKg: 0,
        s2PropKg: 0,
        s4bPropKg: 0,
        spsPropKg: 7_500,
        lmGearDeployFrac: 0.45,
        lmUndocked: true,
      },
    });
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <VehicleInspector
            vehicle={vehicle}
            events={[]}
            activeVehicle="CSM_COLUMBIA"
            cislunar={cislunar}
            mission={undockMission}
          />
        </ObservatoryPopupProvider>
      );
    });
    const gearRow = container.querySelector(
      '[data-testid="mission-lm-gear-status"]'
    ) as HTMLElement;
    expect(gearRow.textContent).toContain("DEPLOYING 45%");
    expect(
      container.querySelector('[data-testid="mission-lm-dock-status"]')?.textContent
    ).toContain("UNDOCKED");
    expect(container.querySelector('[data-testid="mission-mcc2-dv"]')?.textContent).toContain(
      "4.35 m/s"
    );
    expect(container.querySelector('[data-testid="mission-doi-window"]')?.textContent).toContain(
      "101:10:00"
    );
    act(() => {
      gearRow.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    expect(document.body.querySelector('[data-testid="observatory-popup"]')?.textContent).toContain(
      "DEPLOYING 45%"
    );

    // Descent leg: gear DEPLOYED & LOCKED (100%), 2 exact handoffs
    const descentMission = makeMockMission({
      activeLeg: "DESCENT",
      handoffCount: 2,
      propellants: {
        ...undockMission.propellants,
        lmGearDeployFrac: 1,
        lmUndocked: true,
      },
    });
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <VehicleInspector
            vehicle={vehicle}
            events={[]}
            activeVehicle="LM_EAGLE_DESCENT"
            mission={descentMission}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(
      container.querySelector('[data-testid="mission-lm-gear-status"]')?.textContent
    ).toContain("DEPLOYED & LOCKED");
    const handoffRow = container.querySelector(
      '[data-testid="mission-handoff-count"]'
    ) as HTMLElement;
    expect(handoffRow.textContent).toContain("2 EXACT");
    act(() => {
      handoffRow.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    expect(document.body.querySelector('[data-testid="observatory-popup"]')?.textContent).toContain(
      "NOT checkpoint resets"
    );

    // GuidanceInspector surfaces solved maneuver windows and exact handoff count
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <GuidanceInspector
            dap={snap.dap}
            klumpp={snap.klumpp}
            vehicle={vehicle}
            stageId="CISLUNAR_LOI"
            cislunar={cislunar}
            mission={undockMission}
          />
        </ObservatoryPopupProvider>
      );
    });
    const guidanceWindows = container.querySelector('[data-testid="guidance-mission-windows"]');
    expect(guidanceWindows?.textContent).toContain("4.35 m/s");
    expect(guidanceWindows?.textContent).toContain("1 EXACT");
  });

  it("resets LUNAR_ORBIT_DOI via LOAD_STAGE after crossing into POWERED_DESCENT, ignores stale READY during stage switches, and surfaces LM-5 DPS telemetry during DOI_BURN", () => {
    const mock = createMockSimClient();
    const mockRenderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => mockRenderer} />);
    });

    // Switch to CISLUNAR_LOI and select LUNAR_ORBIT_DOI checkpoint
    act(() => {
      (
        container.querySelector('[data-testid="stage-toggle-CISLUNAR_LOI"]') as HTMLButtonElement
      ).click();
    });

    // Stale READY from LAUNCH_TLI arriving while switch to CISLUNAR_LOI is pending MUST be ignored
    act(() => {
      mock.emit({
        type: "READY",
        romName: "COLOSSUS-249-SATURN",
        romVersion: "2.49",
        terrainMeta: null,
        stage: LAUNCH_TLI_STAGE,
      });
    });
    expect(
      container
        .querySelector('[data-testid="stage-toggle-CISLUNAR_LOI"]')
        ?.getAttribute("aria-pressed")
    ).toBe("true");

    // Matching CISLUNAR_LOI READY completes the switch
    act(() => {
      mock.emit({
        type: "READY",
        romName: "COLOSSUS-249",
        romVersion: "2.49",
        terrainMeta: null,
        stage: CISLUNAR_LOI_STAGE,
      });
    });
    act(() => {
      (
        container.querySelector('[data-testid="preset-LUNAR_ORBIT_DOI"]') as HTMLButtonElement
      ).click();
    });

    // DOI_BURN driven by LM DPS (cislunar.engineIgnited=false, vehicle.dps.ignited=true)
    const doiVehicle = makeMockVehicle();
    doiVehicle.dps = { ...doiVehicle.dps, ignited: true, thrustN: 18_500, throttleActual: 0.4 };
    const doiCislunar = makeMockCislunar({
      dominantBody: "MOON",
      engineIgnited: false,
      engineThrustN: 0,
      lmDocked: false,
    });
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: CISLUNAR_LOI_STAGE,
          phase: "DOI_BURN",
          cislunar: doiCislunar,
          vehicle: doiVehicle,
          mission: makeMockMission({
            continuousMission: false,
            activeLeg: "CISLUNAR",
            handoffCount: 0,
          }),
        }),
      });
    });
    const statusBadge = container.querySelector(
      '[data-testid="cislunar-status-badge"]'
    ) as HTMLElement;
    expect(statusBadge.textContent).toBe("DOI · DPS");
    expect(statusBadge.className).toContain("obs-pill--amber");
    // FlightStatsBar falls through to LM DPS thrust during DOI_BURN
    expect(container.querySelector('[data-testid="fs-thrust"]')?.textContent).toContain("18.5");

    // Seamless SNAPSHOT-only handoff into POWERED_DESCENT reconciles activeStage & fallback ROM name
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: POWERED_DESCENT_STAGE,
          phase: "P63_BRAKING",
          mission: makeMockMission({
            continuousMission: false,
            activeLeg: "DESCENT",
            handoffCount: 1,
          }),
        }),
      });
    });
    expect(
      container
        .querySelector('[data-testid="stage-toggle-POWERED_DESCENT"]')
        ?.getAttribute("aria-pressed")
    ).toBe("true");
    expect(container.textContent).toContain("LUMINARY-099-PERILUNE");

    // Clicking RESET reloads CISLUNAR_LOI + LUNAR_ORBIT_DOI via LOAD_STAGE
    act(() => {
      (container.querySelector('[data-testid="btn-reset"]') as HTMLButtonElement).click();
    });
    expect(mock.sent.at(-1)).toEqual({
      type: "LOAD_STAGE",
      stageId: "CISLUNAR_LOI",
      preset: "LUNAR_ORBIT_DOI",
    });
  });
});

describe("Stage 4: Lunar Ascent & Rendezvous (LUNAR_ASCENT_RENDEZVOUS) UI, Propulsion & Continuity", () => {
  let container: HTMLDivElement;
  let root: Root;

  function makeMockAscent(
    overrides: Partial<AscentRendezvousTelemetry> = {}
  ): AscentRendezvousTelemetry {
    return {
      staged: true,
      apsIgnited: true,
      apsThrustN: LM_ASCENT_SPEC.apsThrustVacN,
      apsIspSec: LM_ASCENT_SPEC.apsIspVacSec,
      apsPropellantKg: 1_850,
      apsPropellantInitialKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
      apsPropellantPct: (1_850 / LM_ASCENT_SPEC.apsPropellantLoadedKg) * 100,
      burnElapsedSec: 92,
      targetInsertionAltM: LM_ASCENT_SPEC.targetInsertionAltM,
      targetHorizVelMps: LM_ASCENT_SPEC.targetInsertionHorizVelMps,
      velocityToGoMps: 1_120,
      timeToCutoffSec: 268,
      csmRangeM: 145_200,
      csmRangeRateMps: -84.5,
      csmElevationDeg: 26.6,
      csmPhaseAngleDeg: 11.4,
      csmAltitudeM: 110_000,
      deltaAltitudeM: 27_800,
      radarLocked: true,
      activeManeuver: "P12_ASCENT",
      nextManeuverEtaSec: 1_920,
      nextManeuverDvMps: 15.4,
      docked: false,
      descentStagePosEnuM: [0, 0, 0],
      lunarOrbitPeriluneAltM: 16_700,
      lunarOrbitApoluneAltM: 87_000,
      lunarOrbitEccentricity: 0.0196,
      ...overrides,
    };
  }

  beforeEach(() => {
    hideIntroPermanently();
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

  it("renders ASCENT stage tab, switches cleanly, exposes 1,024× warp, auto-syncs DESCENT -> ASCENT without LOAD_STAGE, and supports cross-leg RESET", () => {
    const mock = createMockSimClient();
    const mockRenderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => mockRenderer} />);
    });

    const ascentBtn = container.querySelector(
      '[data-testid="stage-toggle-LUNAR_ASCENT_RENDEZVOUS"]'
    ) as HTMLButtonElement;
    expect(ascentBtn).not.toBeNull();
    expect(ascentBtn.textContent).toBe("ASCENT");

    // Click ASCENT stage tab -> dispatches LOAD_STAGE with ASCENT_FULL and exposes 1,024× warp
    act(() => {
      ascentBtn.click();
    });
    expect(mock.sent.at(-1)).toEqual({
      type: "LOAD_STAGE",
      stageId: "LUNAR_ASCENT_RENDEZVOUS",
      preset: "ASCENT_FULL",
    });
    expect(container.querySelector('[data-testid="btn-time-scale-1024"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="btn-time-scale-4096"]')).toBeNull();

    // Emit matching ASCENT READY & SNAPSHOT
    act(() => {
      mock.emit({
        type: "READY",
        romName: "LUMINARY-099-PERILUNE",
        romVersion: "0.99",
        terrainMeta: null,
        stage: LUNAR_ASCENT_RENDEZVOUS_STAGE,
      });
    });

    const ascentSnap = makeMockSnapshot({
      stage: LUNAR_ASCENT_RENDEZVOUS_STAGE,
      phase: "ASCENT_BURN",
      ascent: makeMockAscent({ apsIgnited: true, radarLocked: true }),
    });
    act(() => {
      mock.emit({ type: "SNAPSHOT", snapshot: ascentSnap });
    });
    expect(container.querySelector('[data-testid="brand-mark"]')?.textContent).toBe(
      "PERILUNE // LM-5 ASCENT"
    );
    expect(container.querySelector('[data-testid="ascent-status-badge"]')?.textContent).toBe(
      "APS BURN"
    );
    expect(container.querySelector('[data-testid="ascent-radar-badge"]')?.textContent).toBe(
      "RR LOCK"
    );

    // TPI_BURN & DOCKED_LUNAR_ORBIT status badges
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: LUNAR_ASCENT_RENDEZVOUS_STAGE,
          phase: "TPI_BURN",
          ascent: makeMockAscent({
            apsIgnited: false,
            activeManeuver: "TPI",
            csmElevationDeg: 26.6,
          }),
        }),
      });
    });
    expect(container.querySelector('[data-testid="ascent-status-badge"]')?.textContent).toBe(
      "TPI 26.6°"
    );

    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: LUNAR_ASCENT_RENDEZVOUS_STAGE,
          phase: "DOCKED_LUNAR_ORBIT",
          ascent: makeMockAscent({ apsIgnited: false, docked: true, csmRangeM: 0 }),
        }),
      });
    });
    expect(container.querySelector('[data-testid="ascent-status-badge"]')?.textContent).toBe(
      "HARD DOCK"
    );

    // Select LUNAR_DOCKING preset, then test continuous DESCENT -> ASCENT auto-sync without LOAD_STAGE
    act(() => {
      (
        container.querySelector('[data-testid="preset-LUNAR_DOCKING"]') as HTMLButtonElement
      ).click();
    });
    expect(mock.sent.at(-1)).toEqual({ type: "LOAD_PRESET", preset: "LUNAR_DOCKING" });

    // Simulate continuous mission starting in POWERED_DESCENT and crossing into LUNAR_ASCENT_RENDEZVOUS
    const loadStageCountBefore = mock.sent.filter((c) => c.type === "LOAD_STAGE").length;
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: POWERED_DESCENT_STAGE,
          phase: "P68_LANDED",
          mission: {
            continuousMission: true,
            activeLeg: "DESCENT",
            missionElapsedSec: 370_000,
            propellants: {
              s1cPropKg: 0,
              s2PropKg: 0,
              s4bPropKg: 0,
              spsPropKg: 7_500,
              smRcsPropKg: 540,
              lmDpsFuelKg: 120,
              lmDpsOxKg: 192,
              lmApsPropKg: 2_319,
              lmRcsPropKg: 260,
              lmGearDeployFrac: 1,
              lmUndocked: true,
              lmStaged: false,
            },
            handoffCount: 2,
            tliWindowSec: null,
            mcc2DeltaVMps: null,
            doiWindowSec: null,
            ascentWindowSec: 447_720,
          },
        }),
      });
    });
    expect(
      container
        .querySelector('[data-testid="stage-toggle-POWERED_DESCENT"]')
        ?.getAttribute("aria-pressed")
    ).toBe("true");
    // Cross-leg RESET from LUNAR_DOCKING while activeStage is POWERED_DESCENT dispatches LOAD_STAGE
    act(() => {
      (container.querySelector('[data-testid="btn-reset"]') as HTMLButtonElement).click();
    });
    expect(mock.sent.at(-1)).toEqual({
      type: "LOAD_STAGE",
      stageId: "LUNAR_ASCENT_RENDEZVOUS",
      preset: "LUNAR_DOCKING",
    });

    // Clear pending switch with matching READY, then verify continuous auto-sync DESCENT -> ASCENT sends no LOAD_STAGE
    act(() => {
      mock.emit({
        type: "READY",
        romName: "LUMINARY-099-PERILUNE",
        romVersion: "0.99",
        terrainMeta: null,
        stage: LUNAR_ASCENT_RENDEZVOUS_STAGE,
      });
    });
    const countAfterReset = mock.sent.filter((c) => c.type === "LOAD_STAGE").length;
    expect(countAfterReset).toBe(loadStageCountBefore + 1);

    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: POWERED_DESCENT_STAGE,
          phase: "P68_LANDED",
        }),
      });
    });
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: LUNAR_ASCENT_RENDEZVOUS_STAGE,
          phase: "SURFACE_STAY",
          ascent: makeMockAscent({ staged: false, apsIgnited: false }),
        }),
      });
    });
    expect(mock.sent.filter((c) => c.type === "LOAD_STAGE").length).toBe(countAfterReset);
    expect(ascentBtn.getAttribute("aria-pressed")).toBe("true");

    // buildPhasePopup uses dedicated Ascent & Rendezvous copy (not Powered Descent copy)
    const tpiPopup = buildPhasePopup("TPI_BURN");
    expect(tpiPopup.what).toContain("Lunar Ascent & Rendezvous");
    expect(tpiPopup.what).not.toContain("Powered Descent");
  });

  it("LmAscentVehicleSection displays pyrotechnic staging, RS-18 APS propellant, Rendezvous Radar range/elevation/Δh, and MissionContinuitySection", () => {
    const vehicle = makeMockVehicle();
    vehicle.mass = { ...vehicle.mass, totalMassKg: 4_210, dryMassKg: LM_ASCENT_SPEC.dryMassKg };
    const ascent = makeMockAscent({
      staged: true,
      apsIgnited: true,
      apsPropellantKg: 1_850,
      csmRangeM: 48_250,
      csmRangeRateMps: -31.2,
      csmElevationDeg: 26.6,
      deltaAltitudeM: 27_800,
      radarLocked: true,
    });
    const mission: MissionContinuityTelemetry = {
      continuousMission: true,
      activeLeg: "ASCENT",
      missionElapsedSec: 447_812,
      propellants: {
        s1cPropKg: 0,
        s2PropKg: 0,
        s4bPropKg: 0,
        spsPropKg: 7_500,
        smRcsPropKg: 540,
        lmDpsFuelKg: 0,
        lmDpsOxKg: 0,
        lmApsPropKg: 1_850,
        lmRcsPropKg: 255,
        lmGearDeployFrac: 1,
        lmUndocked: true,
        lmStaged: true,
      },
      handoffCount: 3,
      tliWindowSec: null,
      mcc2DeltaVMps: null,
      doiWindowSec: null,
      ascentWindowSec: 447_720,
    };

    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <VehicleInspector
            vehicle={vehicle}
            events={[]}
            activeVehicle="LM_EAGLE_ASCENT"
            stageId="LUNAR_ASCENT_RENDEZVOUS"
            ascent={ascent}
            mission={mission}
          />
        </ObservatoryPopupProvider>
      );
    });

    expect(container.querySelector('[data-testid="ascent-staged-badge"]')?.textContent).toContain(
      "STAGED · SOLO"
    );
    // Fixed 82px right column shows mass only (avoiding overflow); paired % · mass appears in KV row
    expect(
      container.querySelector('[data-testid="ascent-aps-prop"] .obs-mono-val')?.textContent
    ).toBe("1850 kg");
    expect(container.querySelector('[data-testid="ascent-aps-metrics"]')?.textContent).toContain(
      "79.8% · 1850 kg"
    );
    expect(container.querySelector('[data-testid="ascent-rr-badge"]')?.textContent).toBe("RR LOCK");
    expect(container.querySelector('[data-testid="ascent-csm-range"]')?.textContent).toContain(
      "48.25 km"
    );
    expect(container.querySelector('[data-testid="ascent-csm-elev"]')?.textContent).toContain(
      "26.6°"
    );
    expect(container.querySelector('[data-testid="ascent-delta-alt"]')?.textContent).toContain(
      "27.80 km"
    );
    expect(
      container.querySelector('[data-testid="mission-lm-staged-status"]')?.textContent
    ).toContain("LM STAGED");
    expect(container.querySelector('[data-testid="mission-ascent-window"]')?.textContent).toContain(
      "124:22:00"
    );
  });

  it("FlightStatsBar and orbitalStats compute RS-18 APS thrust/ΔV during ASCENT_BURN and LM RCS + CSM range during rendezvous", () => {
    const vehicle = makeMockVehicle();
    vehicle.mass = { ...vehicle.mass, totalMassKg: 4_210, dryMassKg: LM_ASCENT_SPEC.dryMassKg };
    vehicle.dps = { ...vehicle.dps, ignited: false, thrustN: 0, throttleActual: 0 };
    vehicle.altitudeM = 12_400;
    vehicle.positionEnuM = [-45_000, 0, 12_400];
    vehicle.velocityEnuMps = [-980, 0, 125];

    const ascentBurn = makeMockAscent({
      staged: true,
      apsIgnited: true,
      apsThrustN: LM_ASCENT_SPEC.apsThrustVacN,
      apsIspSec: LM_ASCENT_SPEC.apsIspVacSec,
      apsPropellantKg: 1_850,
      velocityToGoMps: 720,
      csmRangeM: 96_400,
      csmRangeRateMps: -115.2,
    });

    const burnProp = resolveActivePropulsion(
      vehicle,
      null,
      MOON_BODY.surfaceGravityMps2,
      null,
      "ASCENT_BURN",
      ascentBurn
    );
    expect(burnProp.engineLabel).toBe("RS-18 APS");
    expect(burnProp.thrustN).toBeCloseTo(15_570, 0);
    expect(burnProp.ispSec).toBe(311);
    const expectedBurnDv = 311 * STANDARD_G0 * Math.log(4_210 / LM_ASCENT_SPEC.dryMassKg);
    expect(burnProp.remainingDeltaVMps).toBeCloseTo(expectedBurnDv, 1);

    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <FlightStatsBar
            vehicle={vehicle}
            ascent={ascentBurn}
            stageId="LUNAR_ASCENT_RENDEZVOUS"
            phase="ASCENT_BURN"
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="fs-thrust"]')?.textContent).toContain("15.6");
    expect(container.querySelector('[data-testid="fs-vgo"]')?.textContent).toContain("720");
    expect(container.querySelector('[data-testid="fs-csm-range"]')?.textContent).toContain(
      "96.40 km"
    );
    expect(container.querySelector('[data-testid="fs-csm-cls"]')?.textContent).toContain("-115.2");

    // Orbital rendezvous (TPI_BURN in MCI): switches propulsion readout to LM RCS
    const mciVehicle = makeMockVehicle();
    mciVehicle.mass = {
      ...mciVehicle.mass,
      totalMassKg: 2_615,
      dryMassKg: LM_ASCENT_SPEC.dryMassKg,
    };
    mciVehicle.positionEnuM = [MOON_RADIUS + 82_200, 0, 0];
    mciVehicle.velocityEnuMps = [0, -1_645, 0];
    mciVehicle.altitudeM = 82_200;
    mciVehicle.rcsJets = mciVehicle.rcsJets.map((jet, i) =>
      i < 2 ? { ...jet, firing: true, thrustN: 445 } : { ...jet, firing: false }
    );
    const tpiAscent = makeMockAscent({
      staged: true,
      apsIgnited: false,
      apsThrustN: 0,
      activeManeuver: "TPI",
      csmRangeM: 61_500,
      csmRangeRateMps: -24.8,
      csmElevationDeg: 26.6,
    });
    const mciStats = computeOrbitalFlightStats(
      mciVehicle,
      [0, 0, 0],
      MOON_INERTIAL_FRAME_DESCRIPTOR,
      null,
      null,
      "TPI_BURN",
      tpiAscent
    );
    expect(mciStats.propulsion.engineLabel).toBe("LM RCS");
    expect(mciStats.propulsion.thrustN).toBeCloseTo(890, 0);
    expect(mciStats.isSurface).toBe(false);
    expect(mciStats.altitudeM).toBeCloseTo(82_200, 0);

    // Pre-staging SURFACE_STAY computes true post-staging APS ΔV (~1,930 m/s), excluding Descent Stage mass
    const padVehicle = makeMockVehicle();
    padVehicle.mass = {
      ...padVehicle.mass,
      totalMassKg: 7_300,
      dryMassKg: 4_394,
    };
    padVehicle.propellant = {
      ...padVehicle.propellant,
      rcsPropellantKg: 260,
      rcsPropellantInitialKg: 287,
    };
    const padAscent = makeMockAscent({
      staged: false,
      apsIgnited: false,
      apsThrustN: 0,
      apsPropellantKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
      apsPropellantInitialKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
      apsPropellantPct: 100,
    });
    const padProp = resolveActivePropulsion(
      padVehicle,
      null,
      MOON_BODY.surfaceGravityMps2,
      null,
      "SURFACE_STAY",
      padAscent
    );
    const postStagingBurnout = LM_ASCENT_SPEC.dryMassKg + 260;
    const expectedPadDv =
      LM_ASCENT_SPEC.apsIspVacSec *
      STANDARD_G0 *
      Math.log((postStagingBurnout + LM_ASCENT_SPEC.apsPropellantLoadedKg) / postStagingBurnout);
    expect(padProp.remainingDeltaVMps).toBeCloseTo(expectedPadDv, 1);
    expect(padProp.remainingDeltaVMps).toBeGreaterThan(1_850);
  });

  it("GuidanceInspector, ScaleBar, and DskyPanel render Stage 4 MCI X/Y/Z axes, suppress ScaleBar SURF in MCI, and show Stage 4 LGC copy & macros", () => {
    const vehicle = makeMockVehicle();
    const klumpp = { ...makeMockKlumpp(), program: 34, tgoSec: 18.5 };
    const ascent = makeMockAscent({
      apsIgnited: false,
      activeManeuver: "TPI",
      nextManeuverEtaSec: 420,
      nextManeuverDvMps: 7.4,
      csmRangeM: 61_500,
      csmElevationDeg: 26.6,
      radarLocked: true,
    });
    const mission: MissionContinuityTelemetry = {
      continuousMission: true,
      activeLeg: "ASCENT",
      missionElapsedSec: 457_400,
      propellants: {
        s1cPropKg: 0,
        s2PropKg: 0,
        s4bPropKg: 0,
        spsPropKg: 7_500,
        smRcsPropKg: 540,
        lmDpsFuelKg: 0,
        lmDpsOxKg: 0,
        lmApsPropKg: 165,
        lmRcsPropKg: 210,
        lmGearDeployFrac: 1,
        lmUndocked: true,
        lmStaged: true,
      },
      handoffCount: 3,
      tliWindowSec: null,
      mcc2DeltaVMps: null,
      doiWindowSec: null,
      ascentWindowSec: 447_720,
    };

    const mciCamera: CameraState = {
      mode: "CHASE_ORBIT",
      azimuthRad: 0.4,
      elevationRad: 0.3,
      distanceM: 45,
      fovDeg: 46,
      targetEnuM: [MOON_RADIUS + 82_200, 0, 0],
      positionEnuM: [MOON_RADIUS + 82_245, 0, 15],
    };

    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <GuidanceInspector
            dap={makeMockDap()}
            klumpp={klumpp}
            vehicle={vehicle}
            stageId="LUNAR_ASCENT_RENDEZVOUS"
            frame={MOON_INERTIAL_FRAME_DESCRIPTOR}
            ascent={ascent}
            mission={mission}
          />
          <ScaleBar
            cameraState={mciCamera}
            viewportHeightPx={900}
            altitudeM={82_200}
            stageId="LUNAR_ASCENT_RENDEZVOUS"
            frame={MOON_INERTIAL_FRAME_DESCRIPTOR}
          />
          <DskyPanel
            dsky={makeMockDsky({ prog: "12", verb: "16", noun: "76" })}
            operationMode="MANUAL"
            stageId="LUNAR_ASCENT_RENDEZVOUS"
            onCommand={vi.fn()}
          />
        </ObservatoryPopupProvider>
      );
    });

    expect(container.querySelector('[data-testid="ascent-program-title"]')?.textContent).toBe(
      "P34 TPI"
    );
    expect(
      container.querySelector('[data-testid="guidance-ascent-window"]')?.textContent
    ).toContain("124:22:00");
    expect(container.querySelector('[data-testid="guidance-rr-lock-flag"]')?.textContent).toBe(
      "RR LOCK"
    );
    // MCI frame renders X/Y/Z POS axes instead of E/N/U POS
    const stateTableText =
      container.querySelector('[data-testid="guidance-state-table"]')?.textContent ?? "";
    expect(stateTableText).toContain("X POS");
    expect(stateTableText).toContain("Y POS");
    expect(stateTableText).toContain("Z POS");
    expect(stateTableText).not.toContain("E POS");

    // MCI state popup reports MCI 3D position/velocity delta
    const mciStatePopup = buildKlumppPopup(
      "STATE",
      klumpp,
      vehicle,
      "LUNAR_ASCENT_RENDEZVOUS",
      null,
      MOON_INERTIAL_FRAME_DESCRIPTOR
    );
    expect(mciStatePopup.title).toContain("MCI");
    expect(mciStatePopup.now).toContain("Δr");
    expect(mciStatePopup.now).toContain("Δv");

    // ScaleBar suppresses flat-Z SURF projection in MOON_INERTIAL frame
    expect(container.querySelector('[data-testid="scale-bar-surf"]')).toBeNull();

    // Operation mode popup references Block II LGC Luminary & 16-jet LM RCS (not CMC)
    const opPopup = buildOperationModePopup("MANUAL", "MANUAL", "LUNAR_ASCENT_RENDEZVOUS");
    expect(opPopup.howToRead).toContain("Block II LGC Luminary");
    expect(opPopup.howToRead).toContain("16-jet LM RCS");
    expect(opPopup.howToRead).not.toContain("Block II CMC");

    expect(container.querySelector('[data-testid="dsky-macro-v16n76"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="dsky-macro-v16n81"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="dsky-macro-v37e12e"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="dsky-macro-key-rel"]')).not.toBeNull();
  });
});

function makeMockReentry(overrides?: Partial<ReentryTelemetry>): ReentryTelemetry {
  return {
    lmJettisoned: true,
    smJettisoned: false,
    spsIgnited: false,
    spsThrustN: 0,
    spsPropellantKg: 6_200,
    teiVgoMps: 990,
    teiBurnTimeRemSec: 150,
    earthDistanceM: 384_400_000,
    earthAltitudeM: 378_029_000,
    earthSpeedMps: 1_850,
    flightPathAngleDeg: -6.48,
    predictedEntryPerigeeAltM: 38_400,
    predictedEntryGammaDeg: -6.48,
    machNumber: 0,
    dynamicPressurePa: 0,
    gLoad: 0,
    peakGLoad: 0,
    bankAngleDeg: 0,
    commandedBankAngleDeg: 0,
    liftToDrag: 0.3,
    heatFluxWcm2: 0,
    heatLoadJcm2: 0,
    heatShieldTempK: 300,
    avcoatAblatedKg: 0,
    plasmaIntensity: 0,
    commBlackout: false,
    drogueDeployed: false,
    drogueDeployFrac: 0,
    mainChutesDeployed: false,
    mainChutesDeployFrac: 0,
    splashedDown: false,
    splashdownSpeedMps: null,
    rangeToHornetM: 2_400_000,
    cmRcsPropellantKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
    cmRcsPropellantInitialKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
    ...overrides,
  };
}

describe("Stage 5: TEI, Reentry & Splashdown (TEI_REENTRY_SPLASHDOWN) UI, Thermal, Chutes & Continuity", () => {
  let container: HTMLDivElement;
  let root: Root;

  beforeEach(() => {
    hideIntroPermanently();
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

  it("renders RETURN stage tab, auto-syncs ASCENT -> RETURN without LOAD_STAGE, adapts 4096× -> 16× at Entry Interface, displays Stage 5 badges, and supports cross-leg RESET", () => {
    const sent: SimCommand[] = [];
    let listener: SimClientListener | null = null;
    const simClient: SimClient = {
      send: (cmd) => sent.push(cmd),
      subscribe: (fn) => {
        listener = fn;
        return () => {
          listener = null;
        };
      },
      dispose: vi.fn(),
    };
    const mockRenderer = createMockRenderer();

    const recoveryStage = {
      ...TEI_REENTRY_SPLASHDOWN_STAGE,
      frame: EARTH_RECOVERY_FRAME_DESCRIPTOR,
      maxTimeScale: 16,
    };

    act(() => {
      root.render(<App simClient={simClient} rendererFactory={() => mockRenderer} />);
    });

    // All 5 stage buttons present in TopBar
    expect(container.querySelector('[data-testid="stage-toggle-LAUNCH_TLI"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="stage-toggle-CISLUNAR_LOI"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="stage-toggle-POWERED_DESCENT"]')).not.toBeNull();
    expect(
      container.querySelector('[data-testid="stage-toggle-LUNAR_ASCENT_RENDEZVOUS"]')
    ).not.toBeNull();
    const returnBtn = container.querySelector(
      '[data-testid="stage-toggle-TEI_REENTRY_SPLASHDOWN"]'
    ) as HTMLButtonElement;
    expect(returnBtn).not.toBeNull();
    expect(returnBtn.textContent).toBe("RETURN");

    // Start in Stage 4 DOCKED_LUNAR_ORBIT via continuous mission snapshot
    const baseMission: MissionContinuityTelemetry = {
      continuousMission: true,
      activeLeg: "ASCENT",
      missionElapsedSec: 487_200,
      propellants: {
        s1cPropKg: 0,
        s2PropKg: 0,
        s4bPropKg: 0,
        spsPropKg: 6_200,
        smRcsPropKg: 420,
        lmDpsFuelKg: 0,
        lmDpsOxKg: 0,
        lmApsPropKg: 140,
        lmRcsPropKg: 160,
        lmGearDeployFrac: 1,
        lmUndocked: true,
        lmStaged: true,
        smJettisoned: false,
      },
      handoffCount: 3,
      tliWindowSec: null,
      mcc2DeltaVMps: null,
      doiWindowSec: null,
      teiWindowSec: 487_422,
      mccReturnDeltaVMps: 1.35,
      smJettisoned: false,
    };

    sent.length = 0;
    act(() => {
      listener?.({
        type: "SNAPSHOT",
        snapshot: {
          ...makeMockSnapshot({
            stage: LUNAR_ASCENT_RENDEZVOUS_STAGE,
            phase: "DOCKED_LUNAR_ORBIT",
            mission: baseMission,
          }),
        },
      });
    });

    // Seamless auto-sync ASCENT -> RETURN without sending LOAD_STAGE; 4096× warp available in TEI/Coast
    act(() => {
      listener?.({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: TEI_REENTRY_SPLASHDOWN_STAGE,
          phase: "TEI_BURN",
          reentry: makeMockReentry({ spsIgnited: true, spsThrustN: CSM_SPEC.spsThrustVacN }),
          mission: { ...baseMission, activeLeg: "RETURN", handoffCount: 4 },
        }),
      });
    });
    expect(sent.filter((c) => c.type === "LOAD_STAGE")).toHaveLength(0);
    expect(returnBtn.getAttribute("aria-pressed")).toBe("true");
    expect(container.querySelector('[data-testid="brand-mark"]')?.textContent).toBe(
      "PERILUNE // CM-107 RETURN"
    );
    expect(container.querySelector('[data-testid="reentry-status-badge"]')?.textContent).toBe(
      "TEI SPS"
    );
    expect(container.querySelector('[data-testid="btn-time-scale-4096"]')).not.toBeNull();

    // Entry Interface clamps stage.maxTimeScale to 16 -> warp buttons adapt 4096× -> 16× dynamically
    act(() => {
      listener?.({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: recoveryStage,
          phase: "ENTRY_PLASMA",
          reentry: makeMockReentry({
            smJettisoned: true,
            gLoad: 6.4,
            peakGLoad: 6.4,
            heatShieldTempK: 2_690,
            heatFluxWcm2: 345,
            plasmaIntensity: 0.94,
            commBlackout: true,
          }),
          mission: { ...baseMission, activeLeg: "RETURN", handoffCount: 5, smJettisoned: true },
        }),
      });
    });
    expect(container.querySelector('[data-testid="btn-time-scale-4096"]')).toBeNull();
    expect(container.querySelector('[data-testid="btn-time-scale-16"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="reentry-status-badge"]')?.textContent).toBe(
      "PLASMA · 6.4G"
    );
    const commBadge = container.querySelector('[data-testid="reentry-comm-badge"]') as HTMLElement;
    expect(commBadge.textContent).toBe("COMM BLACKOUT");
    expect(commBadge.className).toContain("obs-pill--crimson");
    expect(commBadge.className).toContain("obs-pill--blackout-flash");

    // Splashdown updates badges to emerald SPLASHDOWN & USS HORNET
    act(() => {
      listener?.({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: recoveryStage,
          phase: "SPLASHDOWN",
          reentry: makeMockReentry({
            smJettisoned: true,
            drogueDeployed: true,
            drogueDeployFrac: 1,
            mainChutesDeployed: true,
            mainChutesDeployFrac: 1,
            splashedDown: true,
            splashdownSpeedMps: 8.9,
            rangeToHornetM: 18_500,
          }),
          mission: { ...baseMission, activeLeg: "RETURN", handoffCount: 5, smJettisoned: true },
        }),
      });
    });
    expect(container.querySelector('[data-testid="reentry-status-badge"]')?.textContent).toBe(
      "SPLASHDOWN"
    );
    expect(container.querySelector('[data-testid="reentry-comm-badge"]')?.textContent).toBe(
      "USS HORNET"
    );

    // Cross-leg RESET from Stage 5 while activePreset is FULL_MISSION dispatches LOAD_STAGE back to LAUNCH_TLI
    sent.length = 0;
    const resetBtn = container.querySelector('[data-testid="btn-reset"]') as HTMLButtonElement;
    act(() => {
      resetBtn.click();
    });
    expect(sent).toContainEqual({
      type: "LOAD_STAGE",
      stageId: "LAUNCH_TLI",
      preset: "FULL_MISSION",
    });
  });

  it("CmReentryVehicleSection displays AVCOAT temp, COMM BLACKOUT, G-load, bank angle, Drogue/Main chutes, USS Hornet range, MissionContinuitySection, and safeFinite guards", () => {
    const vehicle = makeMockVehicle();
    const reentry = makeMockReentry({
      lmJettisoned: true,
      smJettisoned: true,
      spsPropellantKg: 0,
      heatShieldTempK: 2_710,
      heatFluxWcm2: 362.5,
      heatLoadJcm2: 18_420,
      avcoatAblatedKg: 28.4,
      gLoad: 6.52,
      peakGLoad: 6.7,
      machNumber: 24.3,
      dynamicPressurePa: 22_400,
      bankAngleDeg: -58,
      commandedBankAngleDeg: -60,
      liftToDrag: 0.3,
      plasmaIntensity: 0.92,
      commBlackout: true,
      drogueDeployed: true,
      drogueDeployFrac: 0.65,
      mainChutesDeployed: true,
      mainChutesDeployFrac: 0.4,
      splashedDown: false,
      rangeToHornetM: 21_400,
    });
    const mission: MissionContinuityTelemetry = {
      continuousMission: true,
      activeLeg: "RETURN",
      missionElapsedSec: 702_400,
      propellants: {
        s1cPropKg: 0,
        s2PropKg: 0,
        s4bPropKg: 0,
        spsPropKg: 0,
        smRcsPropKg: 0,
        lmDpsFuelKg: 0,
        lmDpsOxKg: 0,
        lmApsPropKg: 0,
        lmRcsPropKg: 0,
        lmGearDeployFrac: 1,
        lmUndocked: true,
        lmStaged: true,
        smJettisoned: true,
      },
      handoffCount: 5,
      tliWindowSec: null,
      mcc2DeltaVMps: null,
      doiWindowSec: null,
      teiWindowSec: 487_422,
      mccReturnDeltaVMps: 1.42,
      smJettisoned: true,
    };

    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <VehicleInspector
            vehicle={vehicle}
            events={[]}
            stageId="TEI_REENTRY_SPLASHDOWN"
            reentry={reentry}
            mission={mission}
          />
        </ObservatoryPopupProvider>
      );
    });

    expect(container.querySelector('[data-testid="reentry-stack-badge"]')?.textContent).toBe(
      "CM-107 SOLO"
    );
    expect(container.querySelector('[data-testid="reentry-comm-status"]')?.textContent).toBe(
      "COMM BLACKOUT"
    );
    expect(container.querySelector('[data-testid="reentry-shield-temp"]')?.textContent).toContain(
      "2,710 K"
    );
    expect(container.querySelector('[data-testid="reentry-gload"]')?.textContent).toContain(
      "6.52G / 6.7G"
    );
    expect(container.querySelector('[data-testid="reentry-bank"]')?.textContent).toContain(
      "-58° / -60°"
    );
    expect(container.querySelector('[data-testid="reentry-drogue-status"]')?.textContent).toContain(
      "DEPLOYING 65%"
    );
    expect(container.querySelector('[data-testid="reentry-main-status"]')?.textContent).toContain(
      "REEFED 40%"
    );
    expect(container.querySelector('[data-testid="reentry-hornet-range"]')?.textContent).toContain(
      "21.40 km"
    );
    expect(container.querySelector('[data-testid="mission-tei-window"]')?.textContent).toContain(
      "135:23:42"
    );
    expect(container.querySelector('[data-testid="mission-mcc5-dv"]')?.textContent).toContain(
      "1.42 m/s"
    );
    expect(
      container.querySelector('[data-testid="mission-sm-jettison-status"]')?.textContent
    ).toContain("SM JETTISONED");

    // NaN / non-finite telemetry is safely guarded with zero "NaN" rendered anywhere
    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <VehicleInspector
            vehicle={vehicle}
            events={[]}
            stageId="TEI_REENTRY_SPLASHDOWN"
            reentry={makeMockReentry({
              smJettisoned: true,
              heatShieldTempK: Number.NaN,
              heatFluxWcm2: Number.NaN,
              gLoad: Number.NaN,
              peakGLoad: Number.NaN,
              bankAngleDeg: Number.NaN,
              commandedBankAngleDeg: Number.NaN,
              drogueDeployFrac: Number.NaN,
              mainChutesDeployFrac: Number.NaN,
              rangeToHornetM: Number.NaN,
              splashedDown: true,
              splashdownSpeedMps: Number.NaN,
            })}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.textContent).not.toContain("NaN");
    expect(container.querySelector('[data-testid="reentry-main-status"]')?.textContent).toContain(
      "CUT AWAY"
    );
  });

  it("FlightStatsBar & orbitalStats handle TEI_REENTRY_SPLASHDOWN in both EARTH_INERTIAL (TEI_BURN) and EARTH_RECOVERY_ENU (ENTRY_PLASMA / MAIN_CHUTES / SPLASHDOWN)", () => {
    const vehicle = makeMockVehicle();
    const teiReentry = makeMockReentry({
      smJettisoned: false,
      spsIgnited: true,
      spsThrustN: CSM_SPEC.spsThrustVacN,
      spsPropellantKg: 5_400,
      teiVgoMps: 620,
      earthDistanceM: 380_000_000,
      earthAltitudeM: 373_629_000,
      earthSpeedMps: 2_420,
      flightPathAngleDeg: -6.48,
    });

    const teiProp = resolveActivePropulsion(
      vehicle,
      null,
      EARTH_BODY.surfaceGravityMps2,
      null,
      "TEI_BURN",
      null,
      teiReentry
    );
    expect(teiProp.engineLabel).toBe("AJ10-137 SPS");
    expect(teiProp.statusTag).toBe("TEI BURN");
    expect(teiProp.thrustN).toBeCloseTo(CSM_SPEC.spsThrustVacN, 0);
    expect(teiProp.remainingDeltaVMps).toBeGreaterThan(0);

    const mcc5Prop = resolveActivePropulsion(
      vehicle,
      null,
      EARTH_BODY.surfaceGravityMps2,
      null,
      "MCC_RETURN_BURN",
      null,
      teiReentry
    );
    expect(mcc5Prop.statusTag).toBe("MCC-5 BURN");

    // Nested NaN altitudeM + earthAltitudeM never produces NaN
    const nanAltStats = computeOrbitalFlightStats(
      { ...vehicle, altitudeM: Number.NaN },
      [0, 0, 0],
      EARTH_RECOVERY_FRAME_DESCRIPTOR,
      null,
      null,
      "ENTRY_PLASMA",
      null,
      makeMockReentry({ smJettisoned: true, earthAltitudeM: Number.NaN })
    );
    expect(Number.isFinite(nanAltStats.altitudeM)).toBe(true);
    expect(nanAltStats.altitudeM).toBe(0);

    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <FlightStatsBar
            vehicle={vehicle}
            frame={EARTH_INERTIAL_FRAME_DESCRIPTOR}
            reentry={teiReentry}
            stageId="TEI_REENTRY_SPLASHDOWN"
            phase="TEI_BURN"
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="fs-reentry-alt-sub"]')?.textContent).toContain(
      "EARTH · γ -6.5°"
    );
    expect(container.querySelector('[data-testid="fs-vgo"]')?.textContent).toContain("620 m/s");

    // Switch to EARTH_RECOVERY_ENU during ENTRY_PLASMA
    const entryReentry = makeMockReentry({
      smJettisoned: true,
      spsPropellantKg: 0,
      earthAltitudeM: 58_000,
      machNumber: 25.4,
      gLoad: 6.3,
      peakGLoad: 6.5,
      heatShieldTempK: 2_650,
      commBlackout: true,
      rangeToHornetM: 420_000,
      cmRcsPropellantKg: 94,
    });
    const entryStats = computeOrbitalFlightStats(
      { ...vehicle, altitudeM: 58_000, velocityEnuMps: [4_200, 0, -420] },
      [0, 0, 0],
      EARTH_RECOVERY_FRAME_DESCRIPTOR,
      null,
      null,
      "ENTRY_PLASMA",
      null,
      entryReentry
    );
    expect(entryStats.propulsion.engineLabel).toBe("CM-RCS");

    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <FlightStatsBar
            vehicle={{ ...vehicle, altitudeM: 58_000, velocityEnuMps: [4_200, 0, -420] }}
            frame={EARTH_RECOVERY_FRAME_DESCRIPTOR}
            reentry={entryReentry}
            stageId="TEI_REENTRY_SPLASHDOWN"
            phase="ENTRY_PLASMA"
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="fs-hornet-range"]')?.textContent).toContain(
      "420.0 km"
    );
    expect(container.querySelector('[data-testid="fs-reentry-gload"]')?.textContent).toContain(
      "6.30"
    );
    expect(container.querySelector('[data-testid="fs-reentry-gload-tag"]')?.textContent).toBe(
      "RCS"
    );
    expect(container.querySelector('[data-testid="fs-reentry-alt-sub"]')?.textContent).toContain(
      "2650K"
    );

    // When all CM-RCS jets are idle during lifting entry, compact tag shows LIFT
    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <FlightStatsBar
            vehicle={{
              ...vehicle,
              altitudeM: 58_000,
              velocityEnuMps: [4_200, 0, -420],
              rcsJets: vehicle.rcsJets.map((j) => ({ ...j, firing: false })),
            }}
            frame={EARTH_RECOVERY_FRAME_DESCRIPTOR}
            reentry={entryReentry}
            stageId="TEI_REENTRY_SPLASHDOWN"
            phase="ENTRY_PLASMA"
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="fs-reentry-gload-tag"]')?.textContent).toBe(
      "LIFT"
    );

    // Chutes sink rate, compact MAINS tag (no "RCS " prefix), & SPLASHDOWN Pacific regime
    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <FlightStatsBar
            vehicle={{
              ...vehicle,
              altitudeM: 1_400,
              verticalSpeedMps: -9.1,
              velocityEnuMps: [0, 0, -9.1],
            }}
            frame={EARTH_RECOVERY_FRAME_DESCRIPTOR}
            reentry={makeMockReentry({
              smJettisoned: true,
              drogueDeployed: true,
              drogueDeployFrac: 1,
              mainChutesDeployed: true,
              mainChutesDeployFrac: 1,
              rangeToHornetM: 18_900,
            })}
            stageId="TEI_REENTRY_SPLASHDOWN"
            phase="MAIN_CHUTES"
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="fs-chute-sink"]')?.textContent).toContain("-9.1");
    expect(container.querySelector('[data-testid="fs-reentry-gload-tag"]')?.textContent).toBe(
      "MAINS"
    );
    expect(container.querySelector('[data-testid="fs-thrust"]')?.textContent).not.toContain("RCS ");

    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <FlightStatsBar
            vehicle={{ ...vehicle, altitudeM: 0, velocityEnuMps: [0, 0, 0] }}
            frame={EARTH_RECOVERY_FRAME_DESCRIPTOR}
            reentry={makeMockReentry({
              smJettisoned: true,
              splashedDown: true,
              splashdownSpeedMps: 8.9,
              rangeToHornetM: 18_500,
            })}
            stageId="TEI_REENTRY_SPLASHDOWN"
            phase="SPLASHDOWN"
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="fs-orbit-regime"]')?.textContent).toBe("PACIFIC");
    expect(container.querySelector('[data-testid="fs-reentry-gload-tag"]')?.textContent).toBe(
      "SPLSH"
    );
  });

  it("GuidanceInspector, ScaleBar, DskyPanel, and popups support ECI X/Y/Z vs Recovery ENU E/N/U axes, P40/P61-P67 programs, N64/N67, and Stage 5 macros", () => {
    const vehicle = makeMockVehicle();
    const klumppTei = { ...makeMockKlumpp(), program: 40, tgoSec: 128.4 };
    const reentryTei = makeMockReentry({
      spsIgnited: true,
      predictedEntryPerigeeAltM: 38_400,
      predictedEntryGammaDeg: -6.48,
    });

    // 1. EARTH_INERTIAL renders X/Y/Z POS, P40 TEI, and suppresses ScaleBar SURF projection
    const eciCam: CameraState = {
      mode: "CHASE_ORBIT",
      azimuthRad: 0.4,
      elevationRad: 0.3,
      distanceM: 35,
      fovDeg: 46,
      targetEnuM: [384_400_000, 0, 0],
      positionEnuM: [384_400_035, 0, 12],
    };
    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <GuidanceInspector
            dap={makeMockDap()}
            klumpp={klumppTei}
            vehicle={vehicle}
            stageId="TEI_REENTRY_SPLASHDOWN"
            frame={EARTH_INERTIAL_FRAME_DESCRIPTOR}
            reentry={reentryTei}
          />
          <ScaleBar
            cameraState={eciCam}
            viewportHeightPx={900}
            altitudeM={378_029_000}
            stageId="TEI_REENTRY_SPLASHDOWN"
            frame={EARTH_INERTIAL_FRAME_DESCRIPTOR}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="reentry-program-title"]')?.textContent).toBe(
      "P40 TEI"
    );
    const eciTableText =
      container.querySelector('[data-testid="guidance-state-table"]')?.textContent ?? "";
    expect(eciTableText).toContain("X POS");
    expect(eciTableText).not.toContain("E POS");
    expect(container.querySelector('[data-testid="scale-bar-surf"]')).toBeNull();
    expect(
      formatScaleReferencePlane(
        "COCKPIT_LPD",
        378_029_000,
        "TEI_REENTRY_SPLASHDOWN",
        EARTH_INERTIAL_FRAME_DESCRIPTOR
      )
    ).toBe("AT FOCUS");

    // 2. EARTH_RECOVERY_ENU renders E/N/U POS, P64 ENTRY GUID, bank cmd/act, and Stage 5 DSKY macros
    const klumppEntry = { ...makeMockKlumpp(), program: 64, tgoSec: 215.0 };
    const reentryEntry = makeMockReentry({
      smJettisoned: true,
      bankAngleDeg: -55.0,
      commandedBankAngleDeg: -60.0,
      liftToDrag: 0.3,
      predictedEntryPerigeeAltM: 38_400,
      predictedEntryGammaDeg: -6.48,
      commBlackout: true,
      rangeToHornetM: 640_000,
    });

    const recoveryCam: CameraState = {
      mode: "CHASE_ORBIT",
      azimuthRad: 0.4,
      elevationRad: 0.3,
      distanceM: 25,
      fovDeg: 46,
      targetEnuM: [0, 0, 58_000],
      positionEnuM: [25, 0, 58_010],
    };

    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <GuidanceInspector
            dap={makeMockDap()}
            klumpp={klumppEntry}
            vehicle={vehicle}
            stageId="TEI_REENTRY_SPLASHDOWN"
            frame={EARTH_RECOVERY_FRAME_DESCRIPTOR}
            reentry={reentryEntry}
          />
          <ScaleBar
            cameraState={recoveryCam}
            viewportHeightPx={900}
            altitudeM={58_000}
            stageId="TEI_REENTRY_SPLASHDOWN"
            frame={EARTH_RECOVERY_FRAME_DESCRIPTOR}
          />
          <DskyPanel
            dsky={makeMockDsky({ prog: "64", verb: "16", noun: "64" })}
            operationMode="MANUAL"
            stageId="TEI_REENTRY_SPLASHDOWN"
            onCommand={vi.fn()}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="reentry-program-title"]')?.textContent).toBe(
      "P64 ENTRY GUID"
    );
    expect(container.querySelector('[data-testid="reentry-guidance-bank"]')?.textContent).toContain(
      "-60.0° / -55.0°"
    );
    expect(
      container.querySelector('[data-testid="reentry-guidance-corridor"]')?.textContent
    ).toContain("-6.48°");
    const enuTableText =
      container.querySelector('[data-testid="guidance-state-table"]')?.textContent ?? "";
    expect(enuTableText).toContain("E POS");
    expect(enuTableText).toContain("N POS");
    expect(enuTableText).toContain("U POS");
    // ScaleBar renders projected SURF span in EARTH_RECOVERY_ENU when airborne
    expect(container.querySelector('[data-testid="scale-bar-surf"]')).not.toBeNull();

    expect(container.querySelector('[data-testid="dsky-macro-v16n64"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="dsky-macro-v16n40"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="dsky-macro-v37e63e"]')).not.toBeNull();
    expect(container.querySelector('[data-testid="dsky-macro-key-rel"]')).not.toBeNull();

    // Popups: Stage 5 phase, operation mode, dock/rom/stick/perturb/RCS/comm/TGT & DSKY PROG 61-67 / NOUN 64/67
    expect(buildPhasePopup("ENTRY_PLASMA").what).toContain("CMC Colossus");
    const opPopup = buildOperationModePopup("MANUAL", "MANUAL", "TEI_REENTRY_SPLASHDOWN");
    expect(opPopup.howToRead).toContain("Block II CMC Colossus");
    expect(opPopup.howToRead).toContain("12-jet CM-RCS");

    expect(buildDockTogglePopup("right", true, "TEI_REENTRY_SPLASHDOWN").what).toContain(
      "CM-107 Columbia"
    );
    expect(buildRomBadgePopup("COLOSSUS-249", "249", "TEI_REENTRY_SPLASHDOWN").howToRead).toContain(
      "12-jet CM-RCS"
    );
    expect(buildAcaStickPopup(true, "PGNS_AUTO", 0.5, 0, "TEI_REENTRY_SPLASHDOWN").means).toContain(
      "12-jet CM-RCS"
    );
    expect(
      buildPerturbationPopup("coriolisAndCentrifugal", true, "TEI_REENTRY_SPLASHDOWN").what
    ).toContain("Pacific Recovery Zone");
    expect(
      buildCsmRcsJetPopup(
        {
          ...vehicle.rcsJets[0],
          id: "Q1-P+",
          quad: 1,
          firing: true,
          thrustN: 414,
          dutyCycle: 0.5,
          pulseCount: 7,
        },
        true
      ).title
    ).toContain("CM-RCS THRUSTER");
    expect(
      buildReentryCommBadgePopup(
        "DROGUE_DEPLOY",
        makeMockReentry({ smJettisoned: true, drogueDeployed: true })
      ).tone
    ).toBe("cyan");
    const smJettTgtPopup = buildFlightStatPopup(
      "TGT",
      computeOrbitalFlightStats(
        vehicle,
        [0, 0, 0],
        EARTH_INERTIAL_FRAME_DESCRIPTOR,
        null,
        null,
        "SM_JETTISON",
        null,
        makeMockReentry({ smJettisoned: true, rangeToHornetM: 2_400_000 })
      ),
      vehicle,
      null,
      null,
      null,
      makeMockReentry({ smJettisoned: true, rangeToHornetM: 2_400_000 }),
      false
    );
    expect(smJettTgtPopup.title).toContain("USS HORNET");

    expect(
      buildDskyDisplayPopup("PROG", makeMockDsky({ prog: "63" }), "TEI_REENTRY_SPLASHDOWN").means
    ).toContain("Entry Initialization");
    expect(
      buildDskyDisplayPopup("PROG", makeMockDsky({ prog: "66" }), "TEI_REENTRY_SPLASHDOWN").means
    ).toContain("Entry Ballistic");
    expect(
      buildDskyDisplayPopup("PROG", makeMockDsky({ prog: "67" }), "TEI_REENTRY_SPLASHDOWN").means
    ).toContain("Final Phase");
    expect(
      buildDskyDisplayPopup("NOUN", makeMockDsky({ noun: "64" }), "TEI_REENTRY_SPLASHDOWN").means
    ).toContain("Entry Monitor");
    expect(
      buildDskyDisplayPopup("NOUN", makeMockDsky({ noun: "67" }), "TEI_REENTRY_SPLASHDOWN").means
    ).toContain("USS Hornet");
  });

  it("Final Polish regressions: drogue CUT AWAY, CM-RCS standby & CM-Q/stripped IDs, stage-aware CrewBanner, DSKY stageId popups, FDAI frame labels, 5-leg progress strip, SM jettison NO MAIN ENG, dynamic soundtrack count, and phone tour copy", () => {
    const vehicle = makeMockVehicle();

    // 1. Drogue status CUT AWAY on splashdown or main-chutes with frac < 0.05, preserving DEPLOYING 65% mid-handoff
    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <VehicleInspector
            vehicle={{ ...vehicle, rcsJets: [] }}
            events={[]}
            stageId="TEI_REENTRY_SPLASHDOWN"
            reentry={makeMockReentry({
              smJettisoned: true,
              drogueDeployed: true,
              drogueDeployFrac: 0.65,
              mainChutesDeployed: true,
              mainChutesDeployFrac: 0.2,
              splashedDown: false,
            })}
            mission={makeMockMission({ activeLeg: "RETURN", handoffCount: 4 })}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="reentry-drogue-status"]')?.textContent).toContain(
      "DEPLOYING 65%"
    );
    // Empty RCS jets render crisp standby row instead of 4 empty boxes
    expect(container.querySelector('[data-testid="reentry-rcs-standby"]')?.textContent).toContain(
      "RCS MANIFOLD STANDBY — COASTING"
    );
    // 5-leg mission progress strip highlights RETURN active and LAUNCH..ASCENT done
    expect(
      container.querySelector('[data-testid="mission-leg-launch"]')?.getAttribute("data-leg-state")
    ).toBe("done");
    expect(
      container.querySelector('[data-testid="mission-leg-ascent"]')?.getAttribute("data-leg-state")
    ).toBe("done");
    expect(
      container.querySelector('[data-testid="mission-leg-return"]')?.getAttribute("data-leg-state")
    ).toBe("active");

    // Drogue CUT AWAY once mainChutesDeployed && frac < 0.05, and CM-Q labels + stripped CM- IDs
    const cmJets = [
      { ...vehicle.rcsJets[0], id: "CM-R1+", quad: 1 as const, thrustN: 414 },
      { ...vehicle.rcsJets[0], id: "CM-P1-", quad: 1 as const, thrustN: 414 },
      { ...vehicle.rcsJets[0], id: "CM-Y2+", quad: 4 as const, thrustN: 414 },
    ];
    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <VehicleInspector
            vehicle={{ ...vehicle, rcsJets: cmJets }}
            events={[]}
            stageId="TEI_REENTRY_SPLASHDOWN"
            reentry={makeMockReentry({
              smJettisoned: true,
              drogueDeployed: true,
              drogueDeployFrac: 0.01,
              mainChutesDeployed: true,
              mainChutesDeployFrac: 1,
              splashedDown: false,
            })}
            mission={makeMockMission({ activeLeg: "DESCENT", handoffCount: 2 })}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="reentry-drogue-status"]')?.textContent).toContain(
      "CUT AWAY"
    );
    const quadTitles = Array.from(container.querySelectorAll(".obs-rcs-quad-title")).map(
      (el) => el.textContent
    );
    expect(quadTitles).toContain("CM-Q1");
    expect(quadTitles).toContain("CM-Q4");
    expect(quadTitles.some((t) => t?.includes("RING"))).toBe(false);
    const jetIds = Array.from(container.querySelectorAll(".obs-rcs-jet-id")).map(
      (el) => el.textContent
    );
    expect(jetIds).toEqual(["R1+", "P1-", "Y2+"]);
    // Mid-mission leg progress strip (DESCENT active -> LAUNCH/CISLUNAR done, ASCENT/RETURN upcoming)
    expect(
      container
        .querySelector('[data-testid="mission-leg-cislunar"]')
        ?.getAttribute("data-leg-state")
    ).toBe("done");
    expect(
      container.querySelector('[data-testid="mission-leg-descent"]')?.getAttribute("data-leg-state")
    ).toBe("active");
    expect(
      container.querySelector('[data-testid="mission-leg-ascent"]')?.getAttribute("data-leg-state")
    ).toBe("upcoming");

    // 2. Stage-aware CrewBanner standby channel + S-band blackout warning style
    const stageBannerCases: [
      Parameters<typeof CrewBanner>[0]["stageId"],
      boolean,
      string,
      boolean,
    ][] = [
      ["LAUNCH_TLI", false, "CAPE KENNEDY LAUNCH CONTROL VOICE LOOP // STANDBY", false],
      ["CISLUNAR_LOI", false, "DEEP SPACE NETWORK S-BAND VOICE LOOP // STANDBY", false],
      ["POWERED_DESCENT", false, "STATIO TRANQUILLITATIS VOICE CHANNEL // STANDBY", false],
      ["LUNAR_ASCENT_RENDEZVOUS", false, "LUNAR ORBIT RENDEZVOUS VOICE LOOP // STANDBY", false],
      ["TEI_REENTRY_SPLASHDOWN", false, "PACIFIC RECOVERY S-BAND VOICE LOOP // STANDBY", false],
      ["TEI_REENTRY_SPLASHDOWN", true, "S-BAND PLASMA IONIZATION // COMM BLACKOUT", true],
    ];
    for (const [stageId, commBlackout, expectedText, expectBlackoutClass] of stageBannerCases) {
      act(() => {
        root.render(
          <ObservatoryPopupProvider>
            <CrewBanner callout={null} stageId={stageId} commBlackout={commBlackout} />
          </ObservatoryPopupProvider>
        );
      });
      const banner = container.querySelector('[data-testid="crew-banner-idle"]');
      expect(banner?.textContent).toContain(expectedText);
      expect(banner?.classList.contains("obs-crew-banner--blackout")).toBe(expectBlackoutClass);
    }
    expect(buildCrewBannerPopup(null, "TEI_REENTRY_SPLASHDOWN", true).badge?.label).toBe(
      "BLACKOUT"
    );
    expect(buildCrewBannerPopup(null).what).toContain("FLIGHT");

    // 3. ControlPanel offers the SEP switches, then disables ENG STOP as NO MAIN ENG after SM Jettison
    const onCmd = vi.fn();
    const renderReturnControls = (smJettisoned: boolean) =>
      act(() => {
        root.render(
          <ObservatoryPopupProvider openDelayMs={0}>
            <ControlPanel
              operationMode="MANUAL"
              controlMode="PGNS_ATT_HOLD"
              perturbations={makeMockSnapshot().perturbations}
              stick={{ pitch: 0, roll: 0, yaw: 0 }}
              dps={vehicle.dps}
              klumpp={makeMockSnapshot().klumpp}
              stageId="TEI_REENTRY_SPLASHDOWN"
              smJettisoned={smJettisoned}
              onCommand={onCmd}
            />
          </ObservatoryPopupProvider>
        );
      });
    const sepButton = () =>
      container.querySelector<HTMLButtonElement>('[data-testid="btn-separate-sm"]');
    renderReturnControls(false);
    act(() => sepButton()!.click());
    expect(onCmd).toHaveBeenCalledWith({ type: "SEPARATE_SM" });
    onCmd.mockClear();
    renderReturnControls(true);
    expect(sepButton()).toBeNull();
    const engStopBtn = container.querySelector(
      '[data-testid="btn-engine-stop"]'
    ) as HTMLButtonElement;
    expect(engStopBtn.disabled).toBe(false);
    expect(engStopBtn.getAttribute("aria-disabled")).toBe("true");
    expect(engStopBtn.textContent).toBe("NO MAIN ENG");
    act(() => {
      engStopBtn.click();
    });
    expect(onCmd).not.toHaveBeenCalled();
    act(() => {
      engStopBtn.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    const noMainEngPopup = document.body.querySelector('[data-testid="observatory-popup"]');
    expect(noMainEngPopup?.textContent).toContain("NO MAIN ENGINE (SM JETTISONED)");
    expect(
      buildManualActionPopup("ENGINE_STOP", "PGNS_ATT_HOLD", "TEI_REENTRY_SPLASHDOWN", true).title
    ).toContain("NO MAIN ENGINE");

    // 4. FdaiBall displays frame-aware EULER (ECI) / (MCI) / (ENU) & stage-contextual popups
    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <FdaiBall
            attitude={IDENTITY_QUAT}
            eulerAnglesRad={[0, 0, 0]}
            imu={vehicle.imu}
            attitudeErrorDeg={[0, 0, 0]}
            stageId="CISLUNAR_LOI"
            frame={EARTH_INERTIAL_FRAME_DESCRIPTOR}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="fdai-euler-subhead"]')?.textContent).toBe(
      "EULER (ECI)"
    );
    act(() => {
      root.render(
        <ObservatoryPopupProvider>
          <FdaiBall
            attitude={IDENTITY_QUAT}
            eulerAnglesRad={[0, 0, 0]}
            imu={vehicle.imu}
            attitudeErrorDeg={[0, 0, 0]}
            stageId="LUNAR_ASCENT_RENDEZVOUS"
            frame={MOON_INERTIAL_FRAME_DESCRIPTOR}
          />
        </ObservatoryPopupProvider>
      );
    });
    expect(container.querySelector('[data-testid="fdai-euler-subhead"]')?.textContent).toBe(
      "EULER (MCI)"
    );
    expect(
      buildFdaiSpherePopup([0, 0, 0], [0, 0, 0], vehicle.imu, false, "LAUNCH_TLI", "ENU").what
    ).toContain("Saturn V SA-506");
    expect(
      buildFdaiMetricsPopup("EULER", [0, 0, 0], [0, 0, 0], vehicle.imu, "CISLUNAR_LOI", "ECI").title
    ).toBe("EULER ATTITUDE ANGLES (ECI)");

    // 5. Dynamic 14-state Voltaflora Modular Rig popup copy, Stage 1 PROG branch, Stage 4 CG Shift override, 5-stage DSKY key copy, CISLUNAR accent class & Phone tour copy
    const audioPopup = buildAudioPopup("MASTER", {
      muted: false,
      unlocked: true,
      musicEnabled: true,
      sfxEnabled: true,
      activeStage: "return-reentry",
      activeTrackTitle: "Homeward Plasma",
      activeRigLayers: ["high_thrust", "comm_blackout"],
    });
    expect(audioPopup.what).toContain("14-state");
    expect(audioPopup.what).toContain("adaptive modular soundtrack");
    expect(audioPopup.what).not.toMatch(/voltaflora/i);
    expect(audioPopup.howToRead).toContain("14 continuous mission states");
    expect(audioPopup.howToRead).toContain("reversible telemetry layers");
    expect(audioPopup.now).toBe("STATE: HOMEWARD PLASMA · LAYERS: HIGH THRUST + COMM BLACKOUT");
    const bgmPopup = buildAudioPopup("BGM", {
      muted: false,
      unlocked: true,
      musicEnabled: true,
      sfxEnabled: true,
      activeStage: "ascent-liftoff",
      activeTrackTitle: "Tranquility Liftoff",
      activeRigLayers: ["high_thrust"],
    });
    expect(bgmPopup.what).toContain("14-state");
    expect(bgmPopup.now).toBe("STATE: TRANQUILITY LIFTOFF · LAYERS: HIGH THRUST");

    expect(
      buildDskyDisplayPopup("PROG", makeMockDsky({ prog: "11" }), "LAUNCH_TLI").what
    ).toContain("Saturn V");
    expect(
      buildDskyDisplayPopup("R1", makeMockDsky({ noun: "64" }), "TEI_REENTRY_SPLASHDOWN").means
    ).toContain("Sensed Drag Deceleration");
    expect(buildDskyKeyPopup("PRO", "AUTO", false).means).toContain(
      "Launch, Cislunar, Descent, Ascent, and Return"
    );
    expect(
      buildPerturbationPopup("cgShiftWithBurn", true, "LUNAR_ASCENT_RENDEZVOUS").what
    ).toContain("RS-18 APS");
    expect(STAGE_UI_META.CISLUNAR_LOI.stageAccentClass).toBe("is-active-cislunar");
    expect(STAGE_UI_META.LAUNCH_TLI.popupCopy.stageStandbyMeans).toContain("Pacific Splashdown");
    const phoneMoreStep = PHONE_TOUR.find((s) => s.phonePanel === "MORE");
    expect(phoneMoreStep?.text).toContain("Switch to VEHICLE");
  });
});

describe("Interactive GFX Settings UI (Phase 4)", () => {
  let container: HTMLDivElement;
  let root: Root;

  beforeEach(() => {
    window.localStorage.clear();
    hideIntroPermanently();
    container = document.createElement("div");
    document.body.appendChild(container);
    root = createRoot(container);
  });

  afterEach(() => {
    act(() => {
      root.unmount();
    });
    container.remove();
    window.localStorage.clear();
    vi.restoreAllMocks();
  });

  it("loadGraphicsSettings, saveGraphicsSettings, countEnabledGraphicsSettings & getGraphicsPresetMode handle ULTRA, CLASSIC, CUSTOM and partial localStorage migration", () => {
    // Empty localStorage -> all 8 enabled (ULTRA)
    const defaults = loadGraphicsSettings();
    expect(defaults).toEqual(DEFAULT_GRAPHICS_SETTINGS);
    expect(countEnabledGraphicsSettings(defaults)).toBe(8);
    expect(getGraphicsPresetMode(defaults)).toBe("ULTRA");

    // Save CLASSIC (all 8 disabled) and reload
    saveGraphicsSettings({ ...CLASSIC_GRAPHICS_SETTINGS });
    const classicLoaded = loadGraphicsSettings();
    expect(classicLoaded).toEqual(CLASSIC_GRAPHICS_SETTINGS);
    expect(countEnabledGraphicsSettings(classicLoaded)).toBe(0);
    expect(getGraphicsPresetMode(classicLoaded)).toBe("CLASSIC");

    // Partial localStorage migration: missing/new keys MUST default to true
    window.localStorage.setItem(
      GRAPHICS_STORAGE_KEY,
      JSON.stringify({
        litSurfaces: false,
        hdrFilmicBloom: false,
        rayMarchedAtmosphere: "invalid-type",
      })
    );
    const migrated = loadGraphicsSettings();
    expect(migrated.litSurfaces).toBe(false);
    expect(migrated.hdrFilmicBloom).toBe(false);
    expect(migrated.rayMarchedAtmosphere).toBe(true);
    expect(migrated.dynamicLighting).toBe(true);
    expect(migrated.rayTracedShadows).toBe(true);
    expect(migrated.volumetricPlumes).toBe(true);
    expect(migrated.silhouetteContours).toBe(true);
    expect(migrated.proceduralSurfaceFx).toBe(true);
    expect(countEnabledGraphicsSettings(migrated)).toBe(6);
    expect(getGraphicsPresetMode(migrated)).toBe("CUSTOM");

    // Corrupted JSON falls back cleanly to all 8 true
    window.localStorage.setItem(GRAPHICS_STORAGE_KEY, "{not-valid-json");
    expect(loadGraphicsSettings()).toEqual(DEFAULT_GRAPHICS_SETTINGS);
  });

  it("TopBar renders GFX 8/8, toggles presets CLASSIC <-> ULTRA and individual features, closes mutually with LAYERS, and opens Observatory popups on hover", () => {
    let currentGraphics: GraphicsSettings = { ...DEFAULT_GRAPHICS_SETTINGS };
    const onToggleGraphics = vi.fn((key: keyof GraphicsSettings) => {
      currentGraphics = { ...currentGraphics, [key]: !currentGraphics[key] };
    });
    const onSelectGraphicsPreset = vi.fn((preset: "ULTRA" | "CLASSIC") => {
      currentGraphics =
        preset === "ULTRA" ? { ...DEFAULT_GRAPHICS_SETTINGS } : { ...CLASSIC_GRAPHICS_SETTINGS };
    });

    const renderTopBar = () => {
      act(() => {
        root.render(
          <ObservatoryPopupProvider openDelayMs={0}>
            <TopBar
              romName="COLOSSUS-249-SATURN"
              romVersion="1.0"
              snapshot={makeMockSnapshot()}
              activeStage="LAUNCH_TLI"
              activePreset="FULL_MISSION"
              operationMode="AUTO"
              soundState={{
                muted: true,
                unlocked: false,
                musicEnabled: true,
                sfxEnabled: true,
                activeStage: "launch-ascent",
                activeTrackTitle: "Saturn Ignition",
                activeRigLayers: [],
              }}
              cameraMode="CHASE_ORBIT"
              overlays={createDefaultOverlayFlags()}
              graphics={currentGraphics}
              leftDockOpen={true}
              rightDockOpen={true}
              onCommand={vi.fn()}
              onSelectStage={vi.fn()}
              onSelectPreset={vi.fn()}
              onOperationModeChange={vi.fn()}
              onToggleMute={vi.fn()}
              onToggleMusic={vi.fn()}
              onToggleSfx={vi.fn()}
              onCameraModeChange={vi.fn()}
              onToggleOverlay={vi.fn()}
              onToggleGraphics={onToggleGraphics}
              onSelectGraphicsPreset={onSelectGraphicsPreset}
              onToggleLeftDock={vi.fn()}
              onToggleRightDock={vi.fn()}
              onOpenLearn={vi.fn()}
              onOpenHelp={vi.fn()}
            />
          </ObservatoryPopupProvider>
        );
      });
    };

    renderTopBar();

    const gfxBtn = container.querySelector('[data-testid="btn-graphics"]') as HTMLButtonElement;
    expect(gfxBtn).not.toBeNull();
    expect(gfxBtn.textContent).toBe("GFX 8/8");
    expect(container.querySelector('[data-testid="graphics-popover"]')).toBeNull();

    // Hovering GFX button opens Observatory popup
    act(() => {
      gfxBtn.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    const btnPopup = document.body.querySelector('[data-testid="observatory-popup"]');
    expect(btnPopup?.textContent).toContain("3D RENDERING & SHADERS (GFX)");
    expect(btnPopup?.textContent).not.toMatch(/chimera/i);
    expect(btnPopup?.textContent).toContain("ULTRA · 8/8");

    // Open GFX popover on click
    act(() => {
      gfxBtn.click();
    });
    const popover = container.querySelector('[data-testid="graphics-popover"]');
    expect(popover).not.toBeNull();
    expect(popover?.textContent).toContain("RENDER ENGINE · GFX");
    expect(container.querySelector('[data-testid="gfx-mode-badge"]')?.textContent).toBe("ULTRA");

    // All 8 individual toggle rows present
    for (const item of GRAPHICS_SETTING_ITEMS) {
      const row = container.querySelector(`[data-testid="gfx-toggle-${item.key}"]`);
      expect(row).not.toBeNull();
      expect(row?.getAttribute("aria-checked")).toBe("true");
    }

    // Hovering an individual feature row opens its Observatory popup with GPU technique & showcase
    const atmoToggle = container.querySelector(
      '[data-testid="gfx-toggle-rayMarchedAtmosphere"]'
    ) as HTMLButtonElement;
    act(() => {
      atmoToggle.dispatchEvent(new MouseEvent("mouseover", { bubbles: true }));
    });
    const itemPopup = document.body.querySelector('[data-testid="observatory-popup"]');
    expect(itemPopup?.textContent).toContain("ATMOSPHERE");
    expect(itemPopup?.textContent).toContain("Rayleigh/Mie");
    expect(itemPopup?.textContent).toContain("Cislunar 2-Body");

    // Click CLASSIC (WIREFRAME) -> switches to GFX 0/8
    const classicBtn = container.querySelector(
      '[data-testid="btn-gfx-classic"]'
    ) as HTMLButtonElement;
    act(() => {
      classicBtn.click();
    });
    expect(onSelectGraphicsPreset).toHaveBeenCalledWith("CLASSIC");
    renderTopBar();
    expect(gfxBtn.textContent).toBe("GFX 0/8");
    expect(container.querySelector('[data-testid="gfx-mode-badge"]')?.textContent).toBe("CLASSIC");

    // Toggle individual feature -> CUSTOM 1/8
    const bloomToggle = container.querySelector(
      '[data-testid="gfx-toggle-hdrFilmicBloom"]'
    ) as HTMLButtonElement;
    act(() => {
      bloomToggle.click();
    });
    expect(onToggleGraphics).toHaveBeenCalledWith("hdrFilmicBloom");
    renderTopBar();
    expect(gfxBtn.textContent).toBe("GFX 1/8");
    expect(container.querySelector('[data-testid="gfx-mode-badge"]')?.textContent).toBe("CUSTOM");
    expect(bloomToggle.getAttribute("aria-checked")).toBe("true");

    // Click ULTRA (ALL ON) -> back to GFX 8/8
    const ultraBtn = container.querySelector('[data-testid="btn-gfx-ultra"]') as HTMLButtonElement;
    act(() => {
      ultraBtn.click();
    });
    expect(onSelectGraphicsPreset).toHaveBeenCalledWith("ULTRA");
    renderTopBar();
    expect(gfxBtn.textContent).toBe("GFX 8/8");

    // Opening LAYERS closes GFX mutually, and opening GFX closes LAYERS mutually
    const layersBtn = Array.from(container.querySelectorAll("button")).find((b) =>
      b.textContent?.startsWith("LAYERS")
    ) as HTMLButtonElement;
    act(() => {
      layersBtn.click();
    });
    expect(container.querySelector('[data-testid="graphics-popover"]')).toBeNull();
    expect(container.querySelector('[aria-label="Vector Overlay Layers"]')).not.toBeNull();

    act(() => {
      gfxBtn.click();
    });
    expect(container.querySelector('[aria-label="Vector Overlay Layers"]')).toBeNull();
    expect(container.querySelector('[data-testid="graphics-popover"]')).not.toBeNull();

    // Escape closes GFX popover
    act(() => {
      document.dispatchEvent(new KeyboardEvent("keydown", { key: "Escape" }));
    });
    expect(container.querySelector('[data-testid="graphics-popover"]')).toBeNull();
  });

  it("App wires GFX toggles, CLASSIC/ULTRA presets, and localStorage persistence directly into VectorRendererHandle.setGraphicsSettings", () => {
    const mock = createMockSimClient();
    const mockRenderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => mockRenderer} />);
    });

    // Renderer initialized with default ULTRA graphics settings
    expect(mockRenderer.setGraphicsSettings).toHaveBeenCalledWith(DEFAULT_GRAPHICS_SETTINGS);

    // Open GFX popover and flip to CLASSIC
    const gfxBtn = container.querySelector('[data-testid="btn-graphics"]') as HTMLButtonElement;
    expect(gfxBtn.textContent).toBe("GFX 8/8");
    act(() => {
      gfxBtn.click();
    });

    act(() => {
      (container.querySelector('[data-testid="btn-gfx-classic"]') as HTMLButtonElement).click();
    });
    expect(gfxBtn.textContent).toBe("GFX 0/8");
    expect(mockRenderer.setGraphicsSettings).toHaveBeenLastCalledWith(CLASSIC_GRAPHICS_SETTINGS);
    expect(loadGraphicsSettings()).toEqual(CLASSIC_GRAPHICS_SETTINGS);

    // Enable rayMarchedAtmosphere and hdrFilmicBloom individually
    act(() => {
      (
        container.querySelector(
          '[data-testid="gfx-toggle-rayMarchedAtmosphere"]'
        ) as HTMLButtonElement
      ).click();
    });
    act(() => {
      (
        container.querySelector('[data-testid="gfx-toggle-hdrFilmicBloom"]') as HTMLButtonElement
      ).click();
    });
    const expectedCustom: GraphicsSettings = {
      ...CLASSIC_GRAPHICS_SETTINGS,
      rayMarchedAtmosphere: true,
      hdrFilmicBloom: true,
    };
    expect(gfxBtn.textContent).toBe("GFX 2/8");
    expect(mockRenderer.setGraphicsSettings).toHaveBeenLastCalledWith(expectedCustom);
    expect(loadGraphicsSettings()).toEqual(expectedCustom);

    // Flip back to ULTRA
    act(() => {
      (container.querySelector('[data-testid="btn-gfx-ultra"]') as HTMLButtonElement).click();
    });
    expect(gfxBtn.textContent).toBe("GFX 8/8");
    expect(mockRenderer.setGraphicsSettings).toHaveBeenLastCalledWith(DEFAULT_GRAPHICS_SETTINGS);
    expect(loadGraphicsSettings()).toEqual(DEFAULT_GRAPHICS_SETTINGS);
  });

  it("PhoneShell renders GRAPHICS ENGINE A/B presets and all 8 toggles cleanly inside the MORE sheet", () => {
    let currentGraphics: GraphicsSettings = { ...DEFAULT_GRAPHICS_SETTINGS };
    const onToggleGraphics = vi.fn((key: keyof GraphicsSettings) => {
      currentGraphics = { ...currentGraphics, [key]: !currentGraphics[key] };
    });
    const onSelectGraphicsPreset = vi.fn((preset: "ULTRA" | "CLASSIC") => {
      currentGraphics =
        preset === "ULTRA" ? { ...DEFAULT_GRAPHICS_SETTINGS } : { ...CLASSIC_GRAPHICS_SETTINGS };
    });

    const renderPhone = () => {
      act(() => {
        root.render(
          <ObservatoryPopupProvider openDelayMs={0}>
            <PhoneShell
              romName="COLOSSUS-249-SATURN"
              snapshot={makeMockSnapshot()}
              activeStage="LAUNCH_TLI"
              activePreset="FULL_MISSION"
              operationMode="AUTO"
              soundState={{
                muted: true,
                unlocked: false,
                musicEnabled: true,
                sfxEnabled: true,
                activeStage: "launch-ascent",
                activeTrackTitle: "Saturn Ignition",
                activeRigLayers: [],
              }}
              cameraMode="CHASE_ORBIT"
              overlays={createDefaultOverlayFlags()}
              graphics={currentGraphics}
              workerError={null}
              openPanel="MORE"
              onOpenPanel={vi.fn()}
              onDismissError={vi.fn()}
              onOpenLearn={vi.fn()}
              onOpenHelp={vi.fn()}
              onCommand={vi.fn()}
              onSelectStage={vi.fn()}
              onSelectPreset={vi.fn()}
              onOperationModeChange={vi.fn()}
              onToggleMute={vi.fn()}
              onToggleMusic={vi.fn()}
              onToggleSfx={vi.fn()}
              onCameraModeChange={vi.fn()}
              onToggleOverlay={vi.fn()}
              onToggleGraphics={onToggleGraphics}
              onSelectGraphicsPreset={onSelectGraphicsPreset}
              flightStats={<div />}
              scaleBar={<div />}
              dsky={<div />}
              attitude={<div />}
              controls={<div />}
              agc={<div />}
              guidance={<div data-testid="mock-guidance" />}
              vehicle={<div data-testid="mock-vehicle" />}
            />
          </ObservatoryPopupProvider>
        );
      });
    };

    renderPhone();

    const gfxSection = container.querySelector('[data-testid="phone-graphics-section"]');
    expect(gfxSection).not.toBeNull();
    expect(gfxSection?.textContent).toContain("GRAPHICS ENGINE");
    expect(container.querySelector('[data-testid="gfx-mode-badge"]')?.textContent).toBe(
      "ULTRA 8/8"
    );

    // All 8 toggles rendered in MORE sheet
    for (const item of GRAPHICS_SETTING_ITEMS) {
      const pill = container.querySelector(`[data-testid="gfx-toggle-${item.key}"]`);
      expect(pill).not.toBeNull();
      expect(pill?.textContent).toContain(item.label);
      expect(pill?.getAttribute("aria-checked")).toBe("true");
    }

    // Click CLASSIC preset on PhoneShell
    act(() => {
      (container.querySelector('[data-testid="btn-gfx-classic"]') as HTMLButtonElement).click();
    });
    expect(onSelectGraphicsPreset).toHaveBeenCalledWith("CLASSIC");
    renderPhone();
    expect(container.querySelector('[data-testid="gfx-mode-badge"]')?.textContent).toBe(
      "CLASSIC 0/8"
    );

    // Toggle volumetricPlumes on PhoneShell
    act(() => {
      (
        container.querySelector('[data-testid="gfx-toggle-volumetricPlumes"]') as HTMLButtonElement
      ).click();
    });
    expect(onToggleGraphics).toHaveBeenCalledWith("volumetricPlumes");
    renderPhone();
    expect(container.querySelector('[data-testid="gfx-mode-badge"]')?.textContent).toBe(
      "CUSTOM 1/8"
    );

    // Verify popup builders & help documentation for Chimera HD GFX
    expect(buildGraphicsButtonPopup(DEFAULT_GRAPHICS_SETTINGS).badge?.label).toBe("ULTRA · 8/8");
    expect(buildGraphicsPresetPopup("CLASSIC", "ULTRA").title).toContain("CLASSIC");
    expect(buildGraphicsItemPopup("hdrFilmicBloom", true).howToRead).toContain("RGBA16F");
    const gfxHelp = HELP_SECTIONS.find((s) => s.id === "graphics");
    expect(gfxHelp).toBeDefined();
    expect(gfxHelp?.blocks[0]?.terms?.length).toBe(8);
  });

  it("computes KSP auto-switch camera recommendations & ECI Map availability across all 5 mission legs", () => {
    expect(MAP_FOCUS_TARGETS).toEqual(["SYSTEM", "EARTH", "SHIP", "MOON"]);

    // ECI Map availability
    expect(isEciMapAvailable("LAUNCH_TLI", "EARTH_KSC_ENU")).toBe(false);
    expect(isEciMapAvailable("CISLUNAR_LOI", "EARTH_INERTIAL")).toBe(true);
    expect(isEciMapAvailable("POWERED_DESCENT", "MOON_TRANQUILITY_ENU")).toBe(false);
    expect(isEciMapAvailable("LUNAR_ASCENT_RENDEZVOUS", "MOON_INERTIAL")).toBe(false);
    expect(isEciMapAvailable("TEI_REENTRY_SPLASHDOWN", "EARTH_INERTIAL")).toBe(true);
    expect(isEciMapAvailable("TEI_REENTRY_SPLASHDOWN", "EARTH_RECOVERY_ENU")).toBe(false);

    // Stage 1: Launch
    expect(computeRecommendedCameraForMissionState("LAUNCH_TLI", "S1C_BOOST", 1)).toEqual({
      mode: "CHASE_ORBIT",
      regimeKey: "LAUNCH_TLI:FLIGHT:CHASE",
    });

    // Stage 2: Cislunar EPO 1× vs 64×, TLI, Coast, LOI, Lunar Orbit 1× vs 64×, Undocking, DOI
    expect(
      computeRecommendedCameraForMissionState("CISLUNAR_LOI", "EARTH_ORBIT", 1, "EARTH_INERTIAL")
    ).toEqual({
      mode: "CHASE_ORBIT",
      regimeKey: "CISLUNAR_LOI:EARTH_ORBIT:CHASE",
    });
    expect(
      computeRecommendedCameraForMissionState("CISLUNAR_LOI", "EARTH_ORBIT", 64, "EARTH_INERTIAL")
    ).toEqual({
      mode: "FREE_ORBIT",
      mapFocus: "EARTH",
      regimeKey: "CISLUNAR_LOI:EARTH_ORBIT:MAP_COAST",
    });
    expect(
      computeRecommendedCameraForMissionState("CISLUNAR_LOI", "TLI_BURN", 1, "EARTH_INERTIAL")
    ).toEqual({
      mode: "CHASE_ORBIT",
      regimeKey: "CISLUNAR_LOI:TLI_BURN:CHASE",
    });
    expect(
      computeRecommendedCameraForMissionState(
        "CISLUNAR_LOI",
        "TRANSLUNAR_COAST",
        512,
        "EARTH_INERTIAL"
      )
    ).toEqual({
      mode: "FREE_ORBIT",
      mapFocus: "SYSTEM",
      regimeKey: "CISLUNAR_LOI:TRANSLUNAR_COAST:MAP",
    });
    expect(
      computeRecommendedCameraForMissionState("CISLUNAR_LOI", "LOI_BURN", 1, "EARTH_INERTIAL")
    ).toEqual({
      mode: "CHASE_ORBIT",
      regimeKey: "CISLUNAR_LOI:LOI_BURN:CHASE",
    });
    expect(
      computeRecommendedCameraForMissionState("CISLUNAR_LOI", "LUNAR_ORBIT", 1, "EARTH_INERTIAL")
    ).toEqual({
      mode: "CHASE_ORBIT",
      regimeKey: "CISLUNAR_LOI:LUNAR_ORBIT:CHASE",
    });
    expect(
      computeRecommendedCameraForMissionState("CISLUNAR_LOI", "LUNAR_ORBIT", 64, "EARTH_INERTIAL")
    ).toEqual({
      mode: "FREE_ORBIT",
      mapFocus: "MOON",
      regimeKey: "CISLUNAR_LOI:LUNAR_ORBIT:MAP_COAST",
    });

    // Stage 3 & 4: Powered Descent & Lunar Ascent automatically return to CHASE
    expect(
      computeRecommendedCameraForMissionState(
        "POWERED_DESCENT",
        "P63_BRAKING",
        1,
        "MOON_TRANQUILITY_ENU"
      )
    ).toEqual({
      mode: "CHASE_ORBIT",
      regimeKey: "POWERED_DESCENT:FLIGHT:CHASE",
    });
    expect(
      computeRecommendedCameraForMissionState(
        "LUNAR_ASCENT_RENDEZVOUS",
        "ASCENT_BURN",
        1,
        "MOON_INERTIAL"
      )
    ).toEqual({
      mode: "CHASE_ORBIT",
      regimeKey: "LUNAR_ASCENT_RENDEZVOUS:FLIGHT:CHASE",
    });

    // Stage 5: TEI, Transearth Coast, Entry Interface (EARTH_RECOVERY_ENU)
    expect(
      computeRecommendedCameraForMissionState(
        "TEI_REENTRY_SPLASHDOWN",
        "TEI_BURN",
        1,
        "EARTH_INERTIAL"
      )
    ).toEqual({
      mode: "CHASE_ORBIT",
      regimeKey: "TEI_REENTRY_SPLASHDOWN:TEI_BURN:CHASE",
    });
    expect(
      computeRecommendedCameraForMissionState(
        "TEI_REENTRY_SPLASHDOWN",
        "TRANSEARTH_COAST",
        512,
        "EARTH_INERTIAL"
      )
    ).toEqual({
      mode: "FREE_ORBIT",
      mapFocus: "SYSTEM",
      regimeKey: "TEI_REENTRY_SPLASHDOWN:TRANSEARTH_COAST:MAP",
    });
    expect(
      computeRecommendedCameraForMissionState(
        "TEI_REENTRY_SPLASHDOWN",
        "ENTRY_INTERFACE",
        1,
        "EARTH_RECOVERY_ENU"
      )
    ).toEqual({
      mode: "CHASE_ORBIT",
      regimeKey: "TEI_REENTRY_SPLASHDOWN:ENTRY_INTERFACE:CHASE",
    });
    expect(
      computeRecommendedCameraForMissionState(
        "TEI_REENTRY_SPLASHDOWN",
        "TRANSEARTH_COAST",
        1,
        "EARTH_RECOVERY_ENU"
      )
    ).toEqual({
      mode: "CHASE_ORBIT",
      regimeKey: "TEI_REENTRY_SPLASHDOWN:TRANSEARTH_COAST:CHASE",
    });

    // KSP MAP camera labels, copy, popups & Help documentation
    const cislunarMapCam = camerasForStage("CISLUNAR_LOI").find((c) => c.mode === "FREE_ORBIT");
    const returnMapCam = camerasForStage("TEI_REENTRY_SPLASHDOWN").find(
      (c) => c.mode === "FREE_ORBIT"
    );
    expect(cislunarMapCam?.label).toBe("MAP");
    expect(cislunarMapCam?.keyHint).toBe("5 · M");
    expect(cislunarMapCam?.title).toBe("SYSTEM MAP (1:1 SCALE)");
    expect(returnMapCam?.label).toBe("MAP");
    expect(returnMapCam?.keyHint).toBe("5 · M");
    expect(returnMapCam?.title).toBe("SYSTEM MAP (1:1 SCALE)");
    expect(buildMapFocusPopup("SYSTEM", "SYSTEM").title).toBe("MAP FOCUS: EARTH–MOON (1:1)");
    expect(buildMapFocusPopup("EARTH", "EARTH").title).toBe("MAP FOCUS: EARTH (1:1)");
    expect(buildMapFocusPopup("SHIP", "SYSTEM").title).toBe("MAP FOCUS: SPACECRAFT (1:1)");
    expect(buildMapFocusPopup("MOON", "SYSTEM").title).toBe("MAP FOCUS: MOON (1:1)");
    expect(buildMapFocusPopup("MOON", "SYSTEM").what).toContain("1,737 km");
    expect(buildMapFocusPopup("EARTH", "EARTH").badge?.label).toBe("FOCUSED");
    expect(buildMapReturnChasePopup().badge?.label).toBe("KEY M");

    const keysHelp = HELP_SECTIONS.find((s) => s.id === "keys");
    const keyTerms = keysHelp?.blocks[0]?.terms?.map((t) => t.term) ?? [];
    expect(keyTerms).toContain("M");
    expect(keyTerms).toContain("Tab");
  });

  it("App auto-switches CHASE <-> MAP across cislunar/descent/return phases, respects user override within a regime, and clears pins on reset", () => {
    const mock = createMockSimClient();
    const mockRenderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => mockRenderer} />);
    });

    // 1. TRANSLUNAR_COAST auto-switches to FREE_ORBIT (MAP) + SYSTEM focus and shows MapFocusBar
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: CISLUNAR_LOI_STAGE,
          phase: "TRANSLUNAR_COAST",
          timeScale: 512,
        }),
      });
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("FREE_ORBIT");
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("SYSTEM");
    expect(container.querySelector('[data-testid="map-focus-bar"]')).not.toBeNull();
    expect(
      container.querySelector('[data-testid="map-focus-SYSTEM"]')?.getAttribute("aria-pressed")
    ).toBe("true");

    // 2. User override: clicking CHASE during TRANSLUNAR_COAST stays on CHASE across subsequent coast snapshots
    const chaseBtn = container.querySelector(
      '[data-testid="btn-map-return-chase"]'
    ) as HTMLButtonElement;
    act(() => {
      chaseBtn.click();
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("CHASE_ORBIT");
    expect(container.querySelector('[data-testid="map-focus-bar"]')).toBeNull();

    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: CISLUNAR_LOI_STAGE,
          phase: "TRANSLUNAR_COAST",
          timeScale: 4096,
        }),
      });
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("CHASE_ORBIT");
    expect(container.querySelector('[data-testid="map-focus-bar"]')).toBeNull();

    // 3. Reset on a cislunar preset clears user override pin so next TRANSLUNAR_COAST snapshot auto-switches back to MAP
    act(() => {
      (
        container.querySelector('[data-testid="preset-TRANSLUNAR_COAST"]') as HTMLButtonElement
      ).click();
    });
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: CISLUNAR_LOI_STAGE,
          phase: "TRANSLUNAR_COAST",
          timeScale: 512,
        }),
      });
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("FREE_ORBIT");
    expect(container.querySelector('[data-testid="map-focus-bar"]')).not.toBeNull();

    // Override again and verify RESET button itself clears the pin
    act(() => {
      (
        container.querySelector('[data-testid="btn-map-return-chase"]') as HTMLButtonElement
      ).click();
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("CHASE_ORBIT");
    act(() => {
      (container.querySelector('[data-testid="btn-reset"]') as HTMLButtonElement).click();
    });
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: CISLUNAR_LOI_STAGE,
          phase: "TRANSLUNAR_COAST",
          timeScale: 512,
        }),
      });
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("FREE_ORBIT");
    expect(container.querySelector('[data-testid="map-focus-bar"]')).not.toBeNull();

    // 4. Phase transition to LOI_BURN auto-switches back to CHASE and hides MapFocusBar
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: CISLUNAR_LOI_STAGE,
          phase: "LOI_BURN",
          timeScale: 1,
        }),
      });
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("CHASE_ORBIT");
    expect(container.querySelector('[data-testid="map-focus-bar"]')).toBeNull();

    // 5. High-warp LUNAR_ORBIT (64×) auto-switches to MAP focused on MOON
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: CISLUNAR_LOI_STAGE,
          phase: "LUNAR_ORBIT",
          timeScale: 64,
        }),
      });
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("FREE_ORBIT");
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("MOON");
    expect(
      container.querySelector('[data-testid="map-focus-MOON"]')?.getAttribute("aria-pressed")
    ).toBe("true");

    // 6. Handoff into POWERED_DESCENT auto-returns from MAP to CHASE and hides MapFocusBar
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: POWERED_DESCENT_STAGE,
          phase: "P63_BRAKING",
          timeScale: 1,
        }),
      });
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("CHASE_ORBIT");
    expect(container.querySelector('[data-testid="map-focus-bar"]')).toBeNull();

    // 7. Stage 5 TRANSEARTH_COAST (ECI) shows MapFocusBar, while EARTH_RECOVERY_ENU hides it even in FREE_ORBIT
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: TEI_REENTRY_SPLASHDOWN_STAGE,
          phase: "TRANSEARTH_COAST",
          timeScale: 512,
        }),
      });
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("FREE_ORBIT");
    expect(container.querySelector('[data-testid="map-focus-bar"]')).not.toBeNull();

    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: {
            ...TEI_REENTRY_SPLASHDOWN_STAGE,
            frame: EARTH_RECOVERY_FRAME_DESCRIPTOR,
            maxTimeScale: 16,
          },
          phase: "ENTRY_INTERFACE",
          timeScale: 1,
        }),
      });
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("CHASE_ORBIT");
    expect(container.querySelector('[data-testid="map-focus-bar"]')).toBeNull();

    // Even if user manually switches to FREE_ORBIT during EARTH_RECOVERY_ENU, MapFocusBar stays hidden
    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "m" }));
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("FREE_ORBIT");
    expect(container.querySelector('[data-testid="map-focus-bar"]')).toBeNull();
  });

  it("App wires M toggle, Tab focus cycling (blocked when popovers open), and MapFocusBar buttons to VectorRendererHandle.setMapFocus", () => {
    const mock = createMockSimClient();
    const mockRenderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => mockRenderer} />);
    });

    // Start in CISLUNAR_LOI EPO at 1× (CHASE_ORBIT)
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: CISLUNAR_LOI_STAGE,
          phase: "EARTH_ORBIT",
          timeScale: 1,
        }),
      });
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("CHASE_ORBIT");
    expect(container.querySelector('[data-testid="map-focus-bar"]')).toBeNull();

    // Press M -> enters MAP (FREE_ORBIT) with SYSTEM focus immediately
    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "m" }));
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("FREE_ORBIT");
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("SYSTEM");
    expect(container.querySelector('[data-testid="map-focus-bar"]')).not.toBeNull();

    // Press Tab -> cycles SYSTEM -> EARTH -> SHIP -> MOON -> SYSTEM
    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "Tab", cancelable: true }));
    });
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("EARTH");
    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "Tab", cancelable: true }));
    });
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("SHIP");
    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "Tab", cancelable: true }));
    });
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("MOON");
    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "Tab", cancelable: true }));
    });
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("SYSTEM");

    // Open GFX popover (role="dialog") -> Tab must NOT hijack focus cycling
    act(() => {
      (container.querySelector('[data-testid="btn-graphics"]') as HTMLButtonElement).click();
    });
    expect(container.querySelector('[data-testid="graphics-popover"]')).not.toBeNull();
    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "Tab", cancelable: true }));
    });
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("SYSTEM");
    act(() => {
      document.dispatchEvent(new KeyboardEvent("keydown", { key: "Escape" }));
    });

    // Click MapFocusBar EARTH and MOON buttons directly
    act(() => {
      (container.querySelector('[data-testid="map-focus-EARTH"]') as HTMLButtonElement).click();
    });
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("EARTH");
    act(() => {
      (container.querySelector('[data-testid="map-focus-MOON"]') as HTMLButtonElement).click();
    });
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("MOON");

    // Press M -> toggles back to CHASE_ORBIT; pressing M again re-enters MAP at SYSTEM focus
    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "M" }));
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("CHASE_ORBIT");
    expect(container.querySelector('[data-testid="map-focus-bar"]')).toBeNull();

    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "m" }));
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("FREE_ORBIT");
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("SYSTEM");

    // Click CHASE button in MapFocusBar -> returns cleanly to CHASE_ORBIT
    act(() => {
      (
        container.querySelector('[data-testid="btn-map-return-chase"]') as HTMLButtonElement
      ).click();
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("CHASE_ORBIT");
    expect(container.querySelector('[data-testid="map-focus-bar"]')).toBeNull();
  });

  it("pins user MAP override across warp thresholds (1× -> 32×/64×) within EARTH_ORBIT, returns to CHASE on TLI_BURN, and keeps Tab free on focused HUD controls", () => {
    const mock = createMockSimClient();
    const mockRenderer = createMockRenderer();

    act(() => {
      root.render(<App simClient={mock.client} rendererFactory={() => mockRenderer} />);
    });

    // 1. Start in CISLUNAR_LOI EARTH_ORBIT at 1× (auto CHASE_ORBIT)
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: CISLUNAR_LOI_STAGE,
          phase: "EARTH_ORBIT",
          timeScale: 1,
        }),
      });
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("CHASE_ORBIT");

    // 2. Manually enter MAP and select MOON focus while in EARTH_ORBIT at 1×
    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "m" }));
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("FREE_ORBIT");
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("SYSTEM");
    act(() => {
      (container.querySelector('[data-testid="map-focus-MOON"]') as HTMLButtonElement).click();
    });
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("MOON");

    // 3. Tab dispatched from a focused TopBar button must NOT hijack focus cycling (WCAG 2.1.2)
    const playPauseBtn = container.querySelector(
      '[data-testid="btn-play-pause"]'
    ) as HTMLButtonElement;
    const tabFromBtn = new KeyboardEvent("keydown", {
      key: "Tab",
      bubbles: true,
      cancelable: true,
    });
    act(() => {
      playPauseBtn.focus();
      playPauseBtn.dispatchEvent(tabFromBtn);
    });
    expect(tabFromBtn.defaultPrevented).toBe(false);
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("MOON");

    // 4. Held repeat Tab on viewport still prevents browser tabbing without advancing focus
    const repeatTab = new KeyboardEvent("keydown", {
      key: "Tab",
      repeat: true,
      cancelable: true,
    });
    act(() => {
      window.dispatchEvent(repeatTab);
    });
    expect(repeatTab.defaultPrevented).toBe(true);
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("MOON");

    // 5. Warp rises to 32× and 64× inside EARTH_ORBIT -> user's MOON Map override is preserved (NOT overwritten to EARTH)
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: CISLUNAR_LOI_STAGE,
          phase: "EARTH_ORBIT",
          timeScale: 32,
        }),
      });
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("FREE_ORBIT");
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("MOON");

    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: CISLUNAR_LOI_STAGE,
          phase: "EARTH_ORBIT",
          timeScale: 64,
        }),
      });
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("FREE_ORBIT");
    expect(mockRenderer.setMapFocus).toHaveBeenLastCalledWith("MOON");

    // 6. Phase advances to TLI_BURN -> pin clears and camera returns cleanly to CHASE_ORBIT
    act(() => {
      mock.emit({
        type: "SNAPSHOT",
        snapshot: makeMockSnapshot({
          stage: CISLUNAR_LOI_STAGE,
          phase: "TLI_BURN",
          timeScale: 1,
        }),
      });
    });
    expect(mockRenderer.setCameraMode).toHaveBeenLastCalledWith("CHASE_ORBIT");
    expect(container.querySelector('[data-testid="map-focus-bar"]')).toBeNull();
  });
});
