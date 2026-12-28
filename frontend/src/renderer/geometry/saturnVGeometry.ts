/**
 * Procedural super-HD "Chimera" wireframe CAD geometry, solid dark-void
 * depth occluders, detached companion-body stage meshes, ambient-pressure
 * expanding engine plumes, and Max-Q Mach shock cones for the 110.6 m
 * Apollo 11 Saturn V (SA-506) launch vehicle.
 *
 * Frame: Right-handed Saturn V Body frame (strict SI meters):
 *   +X = Forward / downrange pitch axis (after roll program)
 *   +Y = Port / left axis
 *   +Z = Up along vehicle centerline (Z = 0 at S-IC engine gimbal plane -> 110.6 m LES tip)
 *
 * Pure TypeScript with zero DOM, WebGL, or React dependencies.
 */

import {
  SATURN_V_GEOMETRY,
  SATURN_V_STAGES,
  type CompanionBodyState,
  type LaunchVehicleTelemetry,
  type ObservatorySnapshot,
  type SaturnVStageIndex,
  type Vec3,
} from "../../contracts";
import { LineSegmentBatch, SolidMeshBuilder, type SolidMeshData } from "../lineBuffer";
import {
  bodyPointToCamRel,
  clamp,
  lmStructuralOriginEnu,
  quatRotateVec3,
  vec3Add,
  vec3Cross,
  vec3Normalize,
  vec3Scale,
  type Vec3Mut,
} from "../math";
import { PALETTE, withAlpha, type Rgba } from "../palette";
import {
  LM_GEOMETRY_CONSTANTS,
  buildLmWireframe,
  createDefaultLmGeometryState,
  type LmGeometryState,
} from "./lmGeometry";
import { addSolidFrustum, applyGimbalRotation, pushWireFrustumZ } from "./primitives";

/** Separable Saturn V structural sub-assemblies. */
export type SaturnVSubAssemblyId = "S1C" | "INTERSTAGE" | "S2" | "S4B" | "SLA_CSM" | "LES";

/** All separable sub-assembly IDs in bottom-to-top stack order. */
export const SATURN_V_SUB_ASSEMBLIES: readonly SaturnVSubAssemblyId[] = [
  "S1C",
  "INTERSTAGE",
  "S2",
  "S4B",
  "SLA_CSM",
  "LES",
];

/** Key Saturn V reference coordinates in Saturn V Body frame (m). */
export const SATURN_V_RENDER_CONSTANTS = {
  /** Commander's eye inside Command Module window looking downrange/outward (m). */
  cmWindowEyeBodyM: [1.05, 0.32, 99.15] as Vec3,
  /** F-1 engine exit plane Z (m). */
  f1ExitZM: SATURN_V_GEOMETRY.s1c.engineGimbalPlaneZM,
  /** F-1 engine throat/gimbal pivot Z (m). */
  f1PivotZM: 3.6,
  /** F-1 nozzle exit radius (m; authentic 3.70 m exit diameter). */
  f1ExitRadiusM: 1.85,
  /** Outboard F-1 radial offset from centerline (m; mounted at 45/135/225/315 deg). */
  f1OutboardRadiusM: 4.5,
  /** S-II J-2 engine exit plane Z (m; nested inside S-IC/S-II interstage cavity). */
  s2J2ExitZM: 44.6,
  /** S-II J-2 engine gimbal pivot Z (m). */
  s2J2PivotZM: 47.6,
  /** J-2 nozzle exit radius (m; authentic 2.05 m exit diameter). */
  j2ExitRadiusM: 1.02,
  /** Outboard S-II J-2 radial offset from centerline (m). */
  s2J2OutboardRadiusM: 2.65,
  /** S-IVB single J-2 engine exit plane Z (m). */
  s4bJ2ExitZM: 67.3,
  /** S-IVB single J-2 engine gimbal pivot Z (m). */
  s4bJ2PivotZM: 70.5,
  /** Instrument Unit avionics ring lower/upper Z (m). */
  iuBottomZM: 84.6,
  iuTopZM: 85.5,
  /** Service Module / Command Module separation plane Z (m). */
  cmBaseZM: 98.2,
  /**
   * Axial Z station of stowed LM-5 Eagle body origin inside the Saturn V SLA
   * (`z = 85.5..94.0 m`, upright: Ascent docking hatch `+Z` facing CSM nose,
   * Descent Stage + folded legs `-Z` clearing the S-IVB IU by 10 cm).
   */
  slaLmMountZM: SATURN_V_GEOMETRY.sla.zBaseM + LM_GEOMETRY_CONSTANTS.slaMountOffsetAboveBaseM,
} as const;

/** Input telemetry subset controlling Saturn V stack geometry & live articulation. */
export interface SaturnVGeometryState {
  readonly activeStage: SaturnVStageIndex;
  readonly enginesActive: number;
  readonly centerEngineCutoff: boolean;
  readonly interstageAttached: boolean;
  readonly lesAttached: boolean;
  readonly gimbalPitchRad: number;
  readonly gimbalYawRad: number;
  readonly engineThrustN: number;
  /** LM-5 Eagle landing gear deployment fraction inside the SLA (default `0` = stowed/folded). */
  readonly lmGearDeployFrac?: number;
  /**
   * Whether to emit the stowed LM-5 wireframe directly into the main Saturn V batch
   * (default `true`; `SaturnLaunchScene` sets `false` and renders it via a dedicated
   * cyan/gold X-ray buffer so the SLA occluder lets it shine through cleanly).
   */
  readonly includeStowedLm?: boolean;
}

const STOWED_LM_TEMPLATE: LmGeometryState = createDefaultLmGeometryState();
const STOWED_LM_SCRATCH_STATE = {
  dps: STOWED_LM_TEMPLATE.dps,
  propellant: STOWED_LM_TEMPLATE.propellant,
  legs: STOWED_LM_TEMPLATE.legs,
  radarAntennaPosition: STOWED_LM_TEMPLATE.radarAntennaPosition,
  showContactProbes: false,
  gearDeployFrac: 0,
};
const STOWED_LM_ORIGIN_SCRATCH: Vec3Mut = [0, 0, 0];
const STOWED_LM_TRANSFORM_SCRATCH = {
  centerWorldM: STOWED_LM_ORIGIN_SCRATCH,
  colorTint: PALETTE.lmStowedCyan,
  colorMix: 0.48,
  widthScale: 0.88,
  glowBoost: 0.14,
};

/**
 * Append the real folded-gear LM-5 Eagle wireframe mounted upright inside the Saturn V
 * SLA (`z = 85.5..94.0 m`) in subtle cyan/gold X-ray accent styling.
 */
export function buildSaturnVStowedLmWireframe(
  batch: LineSegmentBatch,
  gearDeployFrac = 0,
  zShiftM = 0
): void {
  STOWED_LM_SCRATCH_STATE.gearDeployFrac = clamp(gearDeployFrac, 0, 1);
  STOWED_LM_ORIGIN_SCRATCH[0] = 0;
  STOWED_LM_ORIGIN_SCRATCH[1] = 0;
  STOWED_LM_ORIGIN_SCRATCH[2] = SATURN_V_RENDER_CONSTANTS.slaLmMountZM + zShiftM;
  buildLmWireframe(batch, STOWED_LM_SCRATCH_STATE, STOWED_LM_TRANSFORM_SCRATCH);
}

/** Default fully assembled SA-506 liftoff configuration on LC-39A. */
export function createDefaultSaturnVGeometryState(): SaturnVGeometryState {
  return {
    activeStage: 1,
    enginesActive: 5,
    centerEngineCutoff: false,
    interstageAttached: true,
    lesAttached: true,
    gimbalPitchRad: 0,
    gimbalYawRad: 0,
    engineThrustN: 0,
    lmGearDeployFrac: 0,
    includeStowedLm: true,
  };
}

/** Extract `SaturnVGeometryState` directly from `LaunchVehicleTelemetry`. */
export function saturnVStateFromLaunchTelemetry(
  launch: LaunchVehicleTelemetry
): SaturnVGeometryState {
  return {
    activeStage: launch.activeStage,
    enginesActive: launch.enginesActive,
    centerEngineCutoff: launch.centerEngineCutoff,
    interstageAttached: launch.interstageAttached,
    lesAttached: launch.lesAttached,
    gimbalPitchRad: launch.gimbalPitchRad,
    gimbalYawRad: launch.gimbalYawRad,
    engineThrustN: launch.engineThrustN,
  };
}

/** Discrete structural attachment signature used to cache solid occluder uploads. */
export function saturnVAttachmentKey(state: SaturnVGeometryState): string {
  return `${state.activeStage}:${state.interstageAttached ? 1 : 0}:${state.lesAttached ? 1 : 0}`;
}

/**
 * Determine which sub-assemblies remain structurally attached to the active Saturn V stack.
 */
export function getAttachedSaturnVSubAssemblies(
  state: SaturnVGeometryState
): readonly SaturnVSubAssemblyId[] {
  const parts: SaturnVSubAssemblyId[] = [];
  if (state.activeStage === 1) {
    parts.push("S1C");
  }
  if (state.activeStage === 1 || (state.activeStage === 2 && state.interstageAttached)) {
    parts.push("INTERSTAGE");
  }
  if (state.activeStage <= 2) {
    parts.push("S2");
  }
  parts.push("S4B", "SLA_CSM");
  if (state.lesAttached) {
    parts.push("LES");
  }
  return parts;
}

/**
 * Dry-mass center Z (m) of each separable Saturn V sub-assembly in Saturn V body frame.
 * Used to center detached `CompanionBodyState` spent stages cleanly about their own CG.
 */
export function getSubAssemblyCenterZM(part: SaturnVSubAssemblyId): number {
  const g = SATURN_V_GEOMETRY;
  switch (part) {
    case "S1C":
      return 0.5 * (g.s1c.zBaseM + g.s1c.zTopM);
    case "INTERSTAGE":
      return 0.5 * (g.interstage.zBaseM + g.interstage.zTopM);
    case "S2":
      return 0.5 * (g.s2.zBaseM + g.s2.zTopM);
    case "S4B":
      return 0.5 * (g.s4b.zBaseM + g.s4b.zTopM);
    case "SLA_CSM":
      return 0.5 * (g.sla.zBaseM + g.csm.zTopM);
    case "LES":
      return 0.5 * (g.les.zBaseM + g.les.zTopM);
  }
}

/**
 * Map a detached `CompanionBodyState` (`id` / `label`) to the corresponding Saturn V
 * sub-assembly mesh so receding spent stages tumble cleanly in world ENU.
 */
export function classifyCompanionSubAssembly(
  companion: Pick<CompanionBodyState, "id" | "label" | "vehicleModel">
): SaturnVSubAssemblyId | null {
  const token = `${companion.id} ${companion.label}`.toLowerCase();
  if (token.includes("interstage") || token.includes("skirt")) {
    return "INTERSTAGE";
  }
  if (token.includes("les") || token.includes("escape") || token.includes("tower")) {
    return "LES";
  }
  if (
    token.includes("s-ic") ||
    token.includes("s1c") ||
    token.includes("stage 1") ||
    token.includes("first stage")
  ) {
    return "S1C";
  }
  if (
    token.includes("s-ii") ||
    token.includes("s2") ||
    token.includes("stage 2") ||
    token.includes("second stage")
  ) {
    return "S2";
  }
  if (
    token.includes("s-ivb") ||
    token.includes("s4b") ||
    token.includes("stage 3") ||
    token.includes("third stage")
  ) {
    return "S4B";
  }
  if (token.includes("csm") || token.includes("sla")) {
    return "SLA_CSM";
  }
  return companion.vehicleModel === "SATURN_V" ? "S1C" : null;
}

/**
 * Rotate an engine-local vector by `R_y(gimbalPitchRad) * R_x(gimbalYawRad)`.
 */
export function applySaturnVGimbalRotation(
  localVec: Vec3,
  gimbalPitchRad: number,
  gimbalYawRad: number
): Vec3Mut {
  return applyGimbalRotation(localVec, gimbalPitchRad, gimbalYawRad);
}

/** Helper to push a clean circular frustum wireframe via shared `pushWireFrustumZ`. */
function pushFrustumWireframe(
  batch: LineSegmentBatch,
  zBottom: number,
  zTop: number,
  rBottom: number,
  rTop: number,
  ringSegs: number,
  ribCount: number,
  hoopFracs: readonly number[],
  ringColor: Rgba,
  ribColor: Rgba,
  ringWidthPx: number,
  ribWidthPx: number,
  glowWeight = 0
): void {
  pushWireFrustumZ(batch, {
    zBottom,
    zTop,
    rBottom,
    rTop,
    ringSegments: ringSegs,
    ribCount,
    hoopFracs,
    ringColor,
    ribColor,
    ringWidthPx,
    ribWidthPx,
    glowWeight,
  });
}

/** Push a crisp partial circular arc (used for Apollo Saturn V black/white roll patterns). */
function pushHorizontalArc(
  batch: LineSegmentBatch,
  z: number,
  radius: number,
  startRad: number,
  endRad: number,
  segs: number,
  color: Rgba,
  widthPx: number,
  glowWeight = 0
): void {
  const pts: Vec3[] = [];
  for (let i = 0; i <= segs; i++) {
    const a = startRad + ((endRad - startRad) * i) / segs;
    pts.push([Math.cos(a) * radius, Math.sin(a) * radius, z]);
  }
  batch.pushPolyline(pts, color, widthPx, glowWeight, false);
}

/** Push a realistic gimbaled bell nozzle (F-1 or J-2) with clean hoops & meridional ribs. */
function pushEngineBell(
  batch: LineSegmentBatch,
  pivotBodyM: Vec3,
  lengthM: number,
  throatRadiusM: number,
  exitRadiusM: number,
  gimbalPitchRad: number,
  gimbalYawRad: number,
  hotFactor: number,
  hotColor: Rgba = PALETTE.svEngineHot
): void {
  const h = clamp(hotFactor, 0, 1);
  const bellColor: Rgba = [
    PALETTE.svEngineCold[0] * (1 - h) + hotColor[0] * h,
    PALETTE.svEngineCold[1] * (1 - h) + hotColor[1] * h,
    PALETTE.svEngineCold[2] * (1 - h) + hotColor[2] * h,
    0.95,
  ];
  const glow = h * 0.65;
  const segs = 14;
  const stations: readonly [number, number][] = [
    [0.0, throatRadiusM],
    [-lengthM * 0.28, throatRadiusM + (exitRadiusM - throatRadiusM) * 0.45],
    [-lengthM * 0.62, throatRadiusM + (exitRadiusM - throatRadiusM) * 0.8],
    [-lengthM, exitRadiusM],
  ];

  const rings: Vec3Mut[][] = [];
  for (let s = 0; s < stations.length; s++) {
    const [dz, r] = stations[s];
    const ring: Vec3Mut[] = [];
    for (let i = 0; i < segs; i++) {
      const a = (i / segs) * Math.PI * 2;
      const rot = applySaturnVGimbalRotation(
        [Math.cos(a) * r, Math.sin(a) * r, dz],
        gimbalPitchRad,
        gimbalYawRad
      );
      ring.push([pivotBodyM[0] + rot[0], pivotBodyM[1] + rot[1], pivotBodyM[2] + rot[2]]);
    }
    rings.push(ring);
    const isExit = s === stations.length - 1;
    batch.pushPolyline(
      ring,
      isExit ? bellColor : PALETTE.svHullSecondary,
      isExit ? 1.8 : 1.05,
      isExit ? glow : glow * 0.4,
      true
    );
  }
  for (let i = 0; i < segs; i += 2) {
    for (let s = 0; s < rings.length - 1; s++) {
      batch.pushSegment(rings[s][i], rings[s + 1][i], bellColor, 1.0, glow * 0.35);
    }
  }
}

/**
 * Append wireframe geometry for a single Saturn V sub-assembly shifted vertically by `zShiftM`.
 * Use `zShiftM = 0` for the assembled stack (Saturn V body frame), or
 * `zShiftM = -getSubAssemblyCenterZM(part)` for a CG-centered detached companion stage.
 */
export function buildSaturnVSubAssemblyWireframe(
  batch: LineSegmentBatch,
  part: SaturnVSubAssemblyId,
  state: SaturnVGeometryState,
  zShiftM = 0,
  includeS2UpperFrustum = false
): void {
  const g = SATURN_V_GEOMETRY;
  const z = (val: number): number => val + zShiftM;

  switch (part) {
    case "S1C": {
      const r = g.s1c.radiusM;
      const zSkirtBot = z(3.6);
      const zRp1Top = z(19.5);
      const zIntertankTop = z(24.2);
      const zLoxTop = z(39.0);
      const zTop = z(g.s1c.zTopM);

      // Primary ribbed cylindrical hull sections
      pushFrustumWireframe(
        batch,
        zSkirtBot,
        zRp1Top,
        r,
        r,
        24,
        16,
        [0, 0.25, 0.55, 0.8, 1.0],
        PALETTE.svHullPrimary,
        PALETTE.svHullSecondary,
        1.7,
        1.0
      );
      // Corrugated intertank section (high-density vertical structural ribs)
      pushFrustumWireframe(
        batch,
        zRp1Top,
        zIntertankTop,
        r * 0.995,
        r * 0.995,
        24,
        24,
        [0, 0.5, 1.0],
        PALETTE.svHullSecondary,
        PALETTE.svRollBandDark,
        1.45,
        0.95
      );
      // Upper LOX tank + forward skirt
      pushFrustumWireframe(
        batch,
        zIntertankTop,
        zTop,
        r,
        r,
        24,
        16,
        [0, 0.25, 0.55, 0.82, 1.0],
        PALETTE.svHullPrimary,
        PALETTE.svHullSecondary,
        1.7,
        1.0
      );

      // Iconic Apollo roll-pattern panel rings & crimson-red USA / band rings
      for (const quadIdx of [0, 2]) {
        const a0 = quadIdx * (Math.PI * 0.5);
        const a1 = a0 + Math.PI * 0.5;
        for (const zBand of [5.4, 7.2, 37.5, 40.2]) {
          pushHorizontalArc(batch, z(zBand), r + 0.04, a0, a1, 8, PALETTE.svRollBandDark, 2.1, 0);
        }
      }
      // Crisp USA / Apollo red band stripes
      batch.pushCircle([0, 0, z(13.8)], [1, 0, 0], [0, 1, 0], r + 0.04, 24, PALETTE.svUsaRed, 1.5);
      batch.pushCircle([0, 0, z(16.2)], [1, 0, 0], [0, 1, 0], r + 0.04, 24, PALETTE.svUsaRed, 1.5);
      batch.pushCircle([0, 0, z(36.2)], [1, 0, 0], [0, 1, 0], r + 0.04, 24, PALETTE.svUsaRed, 1.35);

      // 4 External LOX propellant tunnels (0, 90, 180, 270 deg) + prominent asymmetric
      // systems/umbilical cable raceway along -X (facing LUT) & instrumentation fairing at 15 deg
      const tunnelAngles = [0, Math.PI * 0.5, Math.PI, Math.PI * 1.5];
      for (let t = 0; t < tunnelAngles.length; t++) {
        const a = tunnelAngles[t];
        const ca = Math.cos(a);
        const sa = Math.sin(a);
        const tx = -sa;
        const ty = ca;
        const isMainRaceway = t === 2; // -X LUT-facing umbilical cable raceway
        const outR = isMainRaceway ? r + 0.54 : r + 0.36;
        const halfW = isMainRaceway ? 0.44 : 0.28;
        const z0 = z(8.0);
        const z1 = isMainRaceway ? zTop : zLoxTop;

        const pL0: Vec3 = [ca * outR + tx * halfW, sa * outR + ty * halfW, z0];
        const pL1: Vec3 = [ca * outR + tx * halfW, sa * outR + ty * halfW, z1];
        const pR0: Vec3 = [ca * outR - tx * halfW, sa * outR - ty * halfW, z0];
        const pR1: Vec3 = [ca * outR - tx * halfW, sa * outR - ty * halfW, z1];
        batch.pushSegment(pL0, pL1, PALETTE.svUmbilicalTunnel, isMainRaceway ? 1.55 : 1.15);
        batch.pushSegment(pR0, pR1, PALETTE.svUmbilicalTunnel, isMainRaceway ? 1.55 : 1.15);
        // Periodic aerodynamic tunnel clamp hoops
        for (let k = 0; k <= 6; k++) {
          const zk = z0 + ((z1 - z0) * k) / 6;
          batch.pushSegment(
            [ca * r + tx * halfW, sa * r + ty * halfW, zk],
            [ca * outR + tx * halfW, sa * outR + ty * halfW, zk],
            PALETTE.svUmbilicalTunnel,
            1.0
          );
          batch.pushSegment(
            [ca * outR + tx * halfW, sa * outR + ty * halfW, zk],
            [ca * outR - tx * halfW, sa * outR - ty * halfW, zk],
            PALETTE.svUmbilicalTunnel,
            1.1
          );
          batch.pushSegment(
            [ca * outR - tx * halfW, sa * outR - ty * halfW, zk],
            [ca * r - tx * halfW, sa * r - ty * halfW, zk],
            PALETTE.svUmbilicalTunnel,
            1.0
          );
        }
      }
      // Asymmetric offset instrumentation & retro-rocket fairing conduit (+15 deg)
      const asymA = (15 * Math.PI) / 180;
      const aca = Math.cos(asymA);
      const asa = Math.sin(asymA);
      batch.pushSegment(
        [aca * (r + 0.42), asa * (r + 0.42), z(10.0)],
        [aca * (r + 0.42), asa * (r + 0.42), z(38.5)],
        PALETTE.svIuCyan,
        1.1,
        0.2
      );

      // 4 Aerodynamic Engine Fairings + Swept Delta Stabilizing Fins (45/135/225/315 deg)
      const finAngles = [Math.PI * 0.25, Math.PI * 0.75, Math.PI * 1.25, Math.PI * 1.75];
      for (const fa of finAngles) {
        const ca = Math.cos(fa);
        const sa = Math.sin(fa);
        const tx = -sa;
        const ty = ca;

        // Conical engine fairing shroud bulging out over each outboard F-1
        const fairingTopZ = z(10.6);
        const fairingBotZ = z(3.2);
        const fairingTopR = r + 0.1;
        const fairingBotR = 6.38;
        const fHalfWBot = 1.42;
        const fHalfWTop = 0.62;

        const fTopC: Vec3 = [ca * fairingTopR, sa * fairingTopR, fairingTopZ];
        const fBotC: Vec3 = [ca * fairingBotR, sa * fairingBotR, fairingBotZ];
        const fTopL: Vec3 = [
          ca * fairingTopR + tx * fHalfWTop,
          sa * fairingTopR + ty * fHalfWTop,
          fairingTopZ,
        ];
        const fTopR: Vec3 = [
          ca * fairingTopR - tx * fHalfWTop,
          sa * fairingTopR - ty * fHalfWTop,
          fairingTopZ,
        ];
        const fBotL: Vec3 = [
          ca * fairingBotR + tx * fHalfWBot,
          sa * fairingBotR + ty * fHalfWBot,
          fairingBotZ,
        ];
        const fBotR: Vec3 = [
          ca * fairingBotR - tx * fHalfWBot,
          sa * fairingBotR - ty * fHalfWBot,
          fairingBotZ,
        ];

        batch.pushSegment(fTopC, fBotC, PALETTE.svHullPrimary, 1.55);
        batch.pushSegment(fTopL, fBotL, PALETTE.svHullPrimary, 1.45);
        batch.pushSegment(fTopR, fBotR, PALETTE.svHullPrimary, 1.45);
        batch.pushPolyline([fBotL, fBotC, fBotR], PALETTE.svHullPrimary, 1.6, 0, false);
        batch.pushPolyline([fTopL, fTopC, fTopR], PALETTE.svHullSecondary, 1.15, 0, false);

        // Swept delta stabilizing fin extending out to `finSpanRadiusM = 9.1 m`
        const finRootR = 6.2;
        const finTipR = g.s1c.finSpanRadiusM;
        const finHalfThick = 0.14;
        const rootLead: Vec3 = [ca * finRootR, sa * finRootR, z(9.2)];
        const rootTrail: Vec3 = [ca * finRootR, sa * finRootR, z(3.3)];
        const tipLead: Vec3 = [ca * finTipR, sa * finTipR, z(6.2)];
        const tipTrail: Vec3 = [ca * finTipR, sa * finTipR, z(3.55)];

        for (const side of [-1, 1] as const) {
          const offX = tx * finHalfThick * side;
          const offY = ty * finHalfThick * side;
          batch.pushPolyline(
            [
              [rootLead[0] + offX, rootLead[1] + offY, rootLead[2]],
              [tipLead[0] + offX, tipLead[1] + offY, tipLead[2]],
              [tipTrail[0] + offX, tipTrail[1] + offY, tipTrail[2]],
              [rootTrail[0] + offX, rootTrail[1] + offY, rootTrail[2]],
            ],
            PALETTE.svHullPrimary,
            1.5,
            0,
            false
          );
        }
        // Leading & trailing edge tips + mid-chord structural rib
        batch.pushSegment(tipLead, tipTrail, PALETTE.svHullPrimary, 1.65);
        batch.pushSegment(
          [ca * ((finRootR + finTipR) * 0.5), sa * ((finRootR + finTipR) * 0.5), z(7.7)],
          [ca * ((finRootR + finTipR) * 0.5), sa * ((finRootR + finTipR) * 0.5), z(3.42)],
          PALETTE.svHullSecondary,
          1.0
        );
      }

      // 5x Rocketdyne F-1 Engine Bells (1 center fixed + 4 outboard live-gimbaled)
      const s1Active =
        state.activeStage === 1 && state.enginesActive > 0 && state.engineThrustN > 0;
      const f1Heat = s1Active
        ? clamp(state.engineThrustN / SATURN_V_STAGES[0].thrustVacN, 0.25, 1)
        : 0;
      const centerHot =
        s1Active && !state.centerEngineCutoff && state.enginesActive >= 5 ? f1Heat : 0;
      const bellLen = SATURN_V_RENDER_CONSTANTS.f1PivotZM - SATURN_V_RENDER_CONSTANTS.f1ExitZM;

      // Center F-1 (fixed, no gimbal)
      pushEngineBell(
        batch,
        [0, 0, z(SATURN_V_RENDER_CONSTANTS.f1PivotZM)],
        bellLen,
        0.52,
        SATURN_V_RENDER_CONSTANTS.f1ExitRadiusM,
        0,
        0,
        centerHot,
        PALETTE.svEngineHot
      );
      // 4 Outboard F-1 bells (live-gimbaled!)
      const obR = SATURN_V_RENDER_CONSTANTS.f1OutboardRadiusM;
      for (const fa of finAngles) {
        pushEngineBell(
          batch,
          [Math.cos(fa) * obR, Math.sin(fa) * obR, z(SATURN_V_RENDER_CONSTANTS.f1PivotZM)],
          bellLen,
          0.52,
          SATURN_V_RENDER_CONSTANTS.f1ExitRadiusM,
          state.activeStage === 1 ? state.gimbalPitchRad : 0,
          state.activeStage === 1 ? state.gimbalYawRad : 0,
          f1Heat,
          PALETTE.svEngineHot
        );
      }
      break;
    }

    case "INTERSTAGE": {
      const r = g.interstage.radiusM;
      const z0 = z(g.interstage.zBaseM);
      const z1 = z(g.interstage.zTopM);
      const zMid = 0.5 * (z0 + z1);

      // Separation plane rings (crisp bright forward & aft separation bands)
      batch.pushCircle([0, 0, z0], [1, 0, 0], [0, 1, 0], r, 24, PALETTE.svUsaRed, 1.75, 0.18);
      batch.pushCircle([0, 0, zMid], [1, 0, 0], [0, 1, 0], r, 24, PALETTE.svRollBandDark, 1.35);
      batch.pushCircle([0, 0, z1], [1, 0, 0], [0, 1, 0], r, 24, PALETTE.svUsaRed, 1.75, 0.18);

      // Corrugated lattice skirt stringers
      const segs = 20;
      for (let i = 0; i < segs; i++) {
        const a = (i / segs) * Math.PI * 2;
        const ca = Math.cos(a);
        const sa = Math.sin(a);
        batch.pushSegment(
          [ca * r, sa * r, z0],
          [ca * r, sa * r, z1],
          i % 2 === 0 ? PALETTE.svHullPrimary : PALETTE.svHullSecondary,
          i % 2 === 0 ? 1.25 : 0.9
        );
      }

      // 8 solid-propellant ullage rocket motor fairings mounted around interstage ring
      for (let u = 0; u < 8; u++) {
        const a = (u / 8) * Math.PI * 2 + Math.PI / 8;
        const ca = Math.cos(a);
        const sa = Math.sin(a);
        const uR = r + 0.34;
        batch.pushSegment(
          [ca * uR, sa * uR, z0 + 0.9],
          [ca * uR, sa * uR, z1 - 0.9],
          PALETTE.svUmbilicalTunnel,
          1.45
        );
        batch.pushSegment(
          [ca * r, sa * r, z1 - 0.9],
          [ca * uR, sa * uR, z1 - 1.3],
          PALETTE.svUmbilicalTunnel,
          1.1
        );
        batch.pushSegment(
          [ca * r, sa * r, z0 + 0.9],
          [ca * uR, sa * uR, z0 + 0.9],
          PALETTE.svUmbilicalTunnel,
          1.1
        );
      }
      break;
    }

    case "S2": {
      const r = g.s2.radiusM;
      const zBot = z(g.s2.zBaseM);
      const zConeTop = z(50.4);
      const zTop = z(g.s2.zTopM);

      // Aft thrust cone tapering from engine mount ring (3.3 m) to full 5.03 m hull
      pushFrustumWireframe(
        batch,
        zBot - 0.4,
        zConeTop,
        3.35,
        r,
        20,
        12,
        [0, 0.5, 1.0],
        PALETTE.svHullSecondary,
        PALETTE.svHullDetail,
        1.45,
        1.0
      );

      // Main LH2/LOX ribbed tank hull
      pushFrustumWireframe(
        batch,
        zConeTop,
        zTop,
        r,
        r,
        24,
        16,
        [0, 0.22, 0.44, 0.66, 0.86, 1.0],
        PALETTE.svHullPrimary,
        PALETTE.svHullSecondary,
        1.65,
        0.95
      );

      // Roll-pattern dark band near S-II forward skirt + external LH2 tunnel on -X
      for (const quadIdx of [1, 3]) {
        const a0 = quadIdx * (Math.PI * 0.5);
        pushHorizontalArc(
          batch,
          z(65.4),
          r + 0.04,
          a0,
          a0 + Math.PI * 0.5,
          8,
          PALETTE.svRollBandDark,
          2.0
        );
      }
      batch.pushSegment(
        [-(r + 0.38), -0.3, zConeTop],
        [-(r + 0.38), -0.3, zTop],
        PALETTE.svUmbilicalTunnel,
        1.35
      );
      batch.pushSegment(
        [-(r + 0.38), 0.3, zConeTop],
        [-(r + 0.38), 0.3, zTop],
        PALETTE.svUmbilicalTunnel,
        1.35
      );

      // Stepped S-II / S-IVB interstage frustum stays attached to S-II when S-II detaches
      if (includeS2UpperFrustum) {
        pushFrustumWireframe(
          batch,
          zTop,
          z(71.4),
          r,
          g.s4b.radiusM,
          24,
          12,
          [0, 0.5, 1.0],
          PALETTE.svHullPrimary,
          PALETTE.svRollBandDark,
          1.55,
          1.0
        );
      }

      // 5x Rocketdyne J-2 Engine Bells (dramatically visible once interstage drops!)
      const s2Active =
        state.activeStage === 2 && state.enginesActive > 0 && state.engineThrustN > 0;
      const j2Heat = s2Active
        ? clamp(state.engineThrustN / SATURN_V_STAGES[1].thrustVacN, 0.25, 1)
        : 0;
      const centerHot =
        s2Active && !state.centerEngineCutoff && state.enginesActive >= 5 ? j2Heat : 0;
      const bellLen = SATURN_V_RENDER_CONSTANTS.s2J2PivotZM - SATURN_V_RENDER_CONSTANTS.s2J2ExitZM;

      pushEngineBell(
        batch,
        [0, 0, z(SATURN_V_RENDER_CONSTANTS.s2J2PivotZM)],
        bellLen,
        0.3,
        SATURN_V_RENDER_CONSTANTS.j2ExitRadiusM,
        0,
        0,
        centerHot,
        PALETTE.j2PlumeInner
      );
      const obAngles = [Math.PI * 0.25, Math.PI * 0.75, Math.PI * 1.25, Math.PI * 1.75];
      const obR = SATURN_V_RENDER_CONSTANTS.s2J2OutboardRadiusM;
      for (const a of obAngles) {
        pushEngineBell(
          batch,
          [Math.cos(a) * obR, Math.sin(a) * obR, z(SATURN_V_RENDER_CONSTANTS.s2J2PivotZM)],
          bellLen,
          0.3,
          SATURN_V_RENDER_CONSTANTS.j2ExitRadiusM,
          state.activeStage === 2 ? state.gimbalPitchRad : 0,
          state.activeStage === 2 ? state.gimbalYawRad : 0,
          j2Heat,
          PALETTE.j2PlumeInner
        );
      }
      break;
    }

    case "S4B": {
      const r = g.s4b.radiusM;
      const zFrustumBot = z(g.s4b.zBaseM);
      const zTankBot = z(71.4);
      const zIuBot = z(SATURN_V_RENDER_CONSTANTS.iuBottomZM);
      const zIuTop = z(SATURN_V_RENDER_CONSTANTS.iuTopZM);

      // Stepped S-II / S-IVB interstage frustum (5.03 -> 3.30 m) while S-II is attached
      if (state.activeStage <= 2) {
        pushFrustumWireframe(
          batch,
          zFrustumBot,
          zTankBot,
          g.s2.radiusM,
          r,
          24,
          12,
          [0, 0.5, 1.0],
          PALETTE.svHullPrimary,
          PALETTE.svRollBandDark,
          1.55,
          1.0
        );
      } else {
        // Aft thrust cone skirt exposed cleanly once S-II separates
        pushFrustumWireframe(
          batch,
          z(70.2),
          zTankBot,
          1.95,
          r,
          20,
          12,
          [0, 1.0],
          PALETTE.svHullSecondary,
          PALETTE.svHullDetail,
          1.45,
          1.0
        );
      }

      // S-IVB LH2/LOX tank hull (71.4..84.6 m, R = 3.30 m)
      pushFrustumWireframe(
        batch,
        zTankBot,
        zIuBot,
        r,
        r,
        22,
        12,
        [0, 0.25, 0.5, 0.78, 1.0],
        PALETTE.svHullPrimary,
        PALETTE.svHullSecondary,
        1.65,
        0.95
      );

      // Black/white roll-pattern band on S-IVB upper tank
      for (const quadIdx of [0, 2]) {
        const a0 = quadIdx * (Math.PI * 0.5);
        pushHorizontalArc(
          batch,
          z(82.4),
          r + 0.04,
          a0,
          a0 + Math.PI * 0.5,
          8,
          PALETTE.svRollBandDark,
          1.9
        );
      }

      // 2 Auxiliary Propulsion System (APS) roll/ullage thruster modules (+Y and -Y sides)
      for (const side of [-1, 1] as const) {
        const yIn = side * r;
        const yOut = side * (r + 0.46);
        const zA0 = z(72.0);
        const zA1 = z(74.6);
        const hw = 0.34;
        batch.pushPolyline(
          [
            [-hw, yOut, zA0],
            [hw, yOut, zA0],
            [hw, yOut, zA1],
            [-hw, yOut, zA1],
          ],
          PALETTE.svUmbilicalTunnel,
          1.3,
          0,
          true
        );
        batch.pushSegment([-hw, yIn, zA0], [-hw, yOut, zA0], PALETTE.svHullSecondary, 1.0);
        batch.pushSegment([hw, yIn, zA0], [hw, yOut, zA0], PALETTE.svHullSecondary, 1.0);
        batch.pushSegment([-hw, yIn, zA1], [-hw, yOut, zA1], PALETTE.svHullSecondary, 1.0);
        batch.pushSegment([hw, yIn, zA1], [hw, yOut, zA1], PALETTE.svHullSecondary, 1.0);
      }

      // Cyan-accented Instrument Unit (IU) avionics ring (84.6..85.5 m, IBM LVDC + ST-124M!)
      pushFrustumWireframe(
        batch,
        zIuBot,
        zIuTop,
        r + 0.03,
        r + 0.03,
        24,
        16,
        [0, 0.5, 1.0],
        PALETTE.svIuCyan,
        PALETTE.svIuCyan,
        1.75,
        1.15,
        0.48
      );

      // Single S-IVB J-2 Engine Bell (live-gimbaled during Stage 3 burn!)
      const s3Active =
        state.activeStage === 3 && state.enginesActive > 0 && state.engineThrustN > 0;
      const j2Heat = s3Active
        ? clamp(state.engineThrustN / SATURN_V_STAGES[2].thrustVacN, 0.25, 1)
        : 0;
      pushEngineBell(
        batch,
        [0, 0, z(SATURN_V_RENDER_CONSTANTS.s4bJ2PivotZM)],
        SATURN_V_RENDER_CONSTANTS.s4bJ2PivotZM - SATURN_V_RENDER_CONSTANTS.s4bJ2ExitZM,
        0.3,
        SATURN_V_RENDER_CONSTANTS.j2ExitRadiusM,
        state.activeStage === 3 ? state.gimbalPitchRad : 0,
        state.activeStage === 3 ? state.gimbalYawRad : 0,
        j2Heat,
        PALETTE.j2PlumeInner
      );
      break;
    }

    case "SLA_CSM": {
      const zSlaBot = z(g.sla.zBaseM);
      const zSlaTop = z(g.sla.zTopM);
      const zCmBot = z(SATURN_V_RENDER_CONSTANTS.cmBaseZM);
      const zCmTop = z(g.csm.zTopM);

      // SLA (Spacecraft-LM Adapter) tapered shroud (3.30 -> 1.95 m) with 4 petal seams
      pushFrustumWireframe(
        batch,
        zSlaBot,
        zSlaTop,
        g.sla.radiusBottomM,
        g.sla.radiusTopM,
        22,
        12,
        [0, 0.35, 0.7, 1.0],
        PALETTE.svHullPrimary,
        PALETTE.svHullSecondary,
        1.65,
        1.0
      );
      // 4 accentuated SLA separation petal seams (0, 90, 180, 270 deg)
      for (let p = 0; p < 4; p++) {
        const a = (p * Math.PI) / 2;
        const ca = Math.cos(a);
        const sa = Math.sin(a);
        batch.pushSegment(
          [ca * (g.sla.radiusBottomM + 0.03), sa * (g.sla.radiusBottomM + 0.03), zSlaBot],
          [ca * (g.sla.radiusTopM + 0.03), sa * (g.sla.radiusTopM + 0.03), zSlaTop],
          PALETTE.svHullPrimary,
          1.6
        );
      }

      // Physically mounted folded-gear LM-5 Eagle stowed inside the SLA from Pad 39A T+0
      if (state.includeStowedLm !== false) {
        buildSaturnVStowedLmWireframe(batch, state.lmGearDeployFrac ?? 0, zShiftM);
      }

      // Service Module (SM) cylinder (94.0..98.2 m, R = 1.95 m) with radiator panels & RCS quads
      const rCsm = g.csm.radiusM;
      pushFrustumWireframe(
        batch,
        zSlaTop,
        zCmBot,
        rCsm,
        rCsm,
        20,
        12,
        [0, 0.32, 0.68, 1.0],
        PALETTE.svHullPrimary,
        PALETTE.svHullSecondary,
        1.65,
        1.05
      );
      // 4 SM radiator panel bands & 4 SM RCS thruster quad pods
      for (let q = 0; q < 4; q++) {
        const a = q * (Math.PI * 0.5) + Math.PI * 0.25;
        const ca = Math.cos(a);
        const sa = Math.sin(a);
        const podR = rCsm + 0.28;
        const zPod = z(96.8);
        batch.pushSegment(
          [ca * rCsm, sa * rCsm, zPod],
          [ca * podR, sa * podR, zPod],
          PALETTE.svHullPrimary,
          1.35
        );
        batch.pushCircle(
          [ca * podR, sa * podR, zPod],
          [-sa, ca, 0],
          [0, 0, 1],
          0.14,
          8,
          PALETTE.svHullSecondary,
          1.0
        );
      }

      // Command Module (CM) conical capsule (98.2..100.5 m, 1.95 -> 0.52 m)
      pushFrustumWireframe(
        batch,
        zCmBot,
        zCmTop,
        rCsm,
        0.52,
        20,
        12,
        [0, 0.45, 1.0],
        PALETTE.svHullPrimary,
        PALETTE.svHullSecondary,
        1.75,
        1.05
      );
      // Crisp CM crew window frame outline on +X side
      const winPts: Vec3[] = [
        [1.48, 0.14, z(98.95)],
        [1.48, 0.46, z(98.95)],
        [1.16, 0.38, z(99.55)],
        [1.16, 0.16, z(99.55)],
      ];
      batch.pushPolyline(winPts, PALETTE.svIuCyan, 1.45, 0.25, true);
      break;
    }

    case "LES": {
      const zBase = z(g.les.zBaseM);
      const zTowerBase = z(101.2);
      const zMotorBot = z(105.6);
      const zNoseBot = z(109.2);
      const zTip = z(g.les.zTopM);

      // Boost Protective Cover (BPC) apex collar over CM tip
      batch.pushCircle([0, 0, zBase], [1, 0, 0], [0, 1, 0], 0.92, 16, PALETTE.svHullPrimary, 1.35);

      // Iconic 4-legged open lattice truss tower (101.2..105.6 m)
      const rBot = 0.84;
      const rTop = 0.34;
      const tiers = 3;
      const legAngles = [Math.PI * 0.25, Math.PI * 0.75, Math.PI * 1.25, Math.PI * 1.75];

      const tierRing = (frac: number): Vec3[] => {
        const r = rBot + (rTop - rBot) * frac;
        const zt = zTowerBase + (zMotorBot - zTowerBase) * frac;
        return legAngles.map((a) => [Math.cos(a) * r, Math.sin(a) * r, zt]);
      };

      let prevRing = tierRing(0);
      batch.pushPolyline(prevRing, PALETTE.svHullPrimary, 1.45, 0, true);
      for (let t = 1; t <= tiers; t++) {
        const curRing = tierRing(t / tiers);
        batch.pushPolyline(curRing, PALETTE.svHullPrimary, 1.35, 0, true);
        for (let i = 0; i < 4; i++) {
          const next = (i + 1) % 4;
          // Corner legs
          batch.pushSegment(prevRing[i], curRing[i], PALETTE.svHullPrimary, 1.5);
          // Authentic open-truss X-bracing on all 4 tower bays
          batch.pushSegment(prevRing[i], curRing[next], PALETTE.svLesAccent, 1.0);
          batch.pushSegment(prevRing[next], curRing[i], PALETTE.svLesAccent, 1.0);
        }
        prevRing = curRing;
      }

      // Launch Escape Motor cylindrical body (105.6..109.2 m) + 4 canted escape nozzles
      pushFrustumWireframe(
        batch,
        zMotorBot,
        zNoseBot,
        rTop,
        rTop,
        14,
        8,
        [0, 0.5, 1.0],
        PALETTE.svHullPrimary,
        PALETTE.svHullSecondary,
        1.5,
        1.0
      );
      for (const a of legAngles) {
        const ca = Math.cos(a);
        const sa = Math.sin(a);
        batch.pushSegment(
          [ca * rTop, sa * rTop, zMotorBot + 0.25],
          [ca * (rTop + 0.32), sa * (rTop + 0.32), zMotorBot - 0.35],
          PALETTE.svLesAccent,
          1.35
        );
      }

      // Pitch-control rocket & Q-ball nosecone tip (109.2..110.6 m)
      const noseBaseRing: Vec3[] = [];
      for (let i = 0; i < 12; i++) {
        const a = (i / 12) * Math.PI * 2;
        noseBaseRing.push([Math.cos(a) * rTop, Math.sin(a) * rTop, zNoseBot]);
      }
      const tipPt: Vec3 = [0, 0, zTip];
      batch.pushPolyline(noseBaseRing, PALETTE.svLesAccent, 1.45, 0.15, true);
      for (let i = 0; i < 12; i += 2) {
        batch.pushSegment(noseBaseRing[i], tipPt, PALETTE.svLesAccent, 1.35, 0.15);
      }
      break;
    }
  }
}

/**
 * Append solid dark-void occlusion triangles for a single Saturn V sub-assembly
 * (inset slightly from wireframe surfaces to guarantee crisp hidden-line rendering).
 */
export function buildSaturnVSubAssemblyOccluder(
  builder: SolidMeshBuilder,
  part: SaturnVSubAssemblyId,
  zShiftM = 0,
  includeS2UpperFrustum = false,
  activeStage: SaturnVStageIndex = 1
): void {
  const g = SATURN_V_GEOMETRY;
  const inset = 0.08;
  const z = (val: number): number => val + zShiftM;

  switch (part) {
    case "S1C":
      addSolidFrustum(
        builder,
        z(3.65),
        z(g.s1c.zTopM - 0.05),
        g.s1c.radiusM - inset,
        g.s1c.radiusM - inset,
        18
      );
      break;
    case "INTERSTAGE":
      addSolidFrustum(
        builder,
        z(g.interstage.zBaseM + 0.05),
        z(g.interstage.zTopM - 0.05),
        g.interstage.radiusM - inset,
        g.interstage.radiusM - inset,
        18
      );
      break;
    case "S2":
      addSolidFrustum(builder, z(g.s2.zBaseM), z(50.4), 3.25, g.s2.radiusM - inset, 18);
      addSolidFrustum(
        builder,
        z(50.4),
        z(g.s2.zTopM - 0.05),
        g.s2.radiusM - inset,
        g.s2.radiusM - inset,
        18
      );
      if (includeS2UpperFrustum) {
        addSolidFrustum(
          builder,
          z(g.s2.zTopM),
          z(71.35),
          g.s2.radiusM - inset,
          g.s4b.radiusM - inset,
          18
        );
      }
      break;
    case "S4B":
      if (activeStage <= 2) {
        addSolidFrustum(
          builder,
          z(g.s4b.zBaseM + 0.05),
          z(71.4),
          g.s2.radiusM - inset,
          g.s4b.radiusM - inset,
          18
        );
      }
      addSolidFrustum(
        builder,
        z(71.4),
        z(g.s4b.zTopM - 0.05),
        g.s4b.radiusM - inset,
        g.s4b.radiusM - inset,
        18
      );
      break;
    case "SLA_CSM":
      addSolidFrustum(
        builder,
        z(g.sla.zBaseM + 0.05),
        z(g.sla.zTopM),
        g.sla.radiusBottomM - inset,
        g.sla.radiusTopM - inset,
        16
      );
      addSolidFrustum(
        builder,
        z(g.sla.zTopM),
        z(SATURN_V_RENDER_CONSTANTS.cmBaseZM),
        g.csm.radiusM - inset,
        g.csm.radiusM - inset,
        16
      );
      addSolidFrustum(
        builder,
        z(SATURN_V_RENDER_CONSTANTS.cmBaseZM),
        z(g.csm.zTopM - 0.05),
        g.csm.radiusM - inset,
        0.48,
        16
      );
      break;
    case "LES":
      // Only occlude the solid upper Launch Escape Motor casing (keep lower lattice open!)
      addSolidFrustum(builder, z(105.65), z(109.15), 0.3, 0.3, 12);
      break;
  }
}

/**
 * Build the complete live Saturn V wireframe for all currently attached stages
 * in Saturn V Body frame (`Z = 0..110.6 m`).
 */
export function buildSaturnVWireframe(batch: LineSegmentBatch, state: SaturnVGeometryState): void {
  const parts = getAttachedSaturnVSubAssemblies(state);
  for (const part of parts) {
    buildSaturnVSubAssemblyWireframe(batch, part, state, 0, false);
  }
}

/**
 * Build the matching watertight Pass 1 matte-void depth occluder mesh for the
 * currently attached Saturn V stages.
 */
export function buildSaturnVOccluderMesh(state: SaturnVGeometryState): SolidMeshData {
  const builder = new SolidMeshBuilder();
  const parts = getAttachedSaturnVSubAssemblies(state);
  for (const part of parts) {
    buildSaturnVSubAssemblyOccluder(builder, part, 0, false, state.activeStage);
  }
  return builder.build();
}

/**
 * Build a CG-centered static wireframe + occluder pair for a detached spent stage
 * (`CompanionBodyState`) so tumbling stages get full 3-pass Chimera occlusion.
 */
export function buildDetachedSubAssemblyGeometry(part: SaturnVSubAssemblyId): {
  readonly wireframe: LineSegmentBatch;
  readonly occluder: SolidMeshData;
} {
  const zShift = -getSubAssemblyCenterZM(part);
  const coldState: SaturnVGeometryState = {
    activeStage: 4,
    enginesActive: 0,
    centerEngineCutoff: true,
    interstageAttached: false,
    lesAttached: false,
    gimbalPitchRad: 0,
    gimbalYawRad: 0,
    engineThrustN: 0,
  };
  const wireframe = new LineSegmentBatch(512);
  buildSaturnVSubAssemblyWireframe(wireframe, part, coldState, zShift, part === "S2");

  const occBuilder = new SolidMeshBuilder();
  buildSaturnVSubAssemblyOccluder(occBuilder, part, zShift, part === "S2", 4);
  return {
    wireframe,
    occluder: occBuilder.build(),
  };
}

/** Helper to push a single expanding rocket engine plume in camera-relative ENU. */
function pushEnginePlume(
  plumeBatch: LineSegmentBatch,
  exitRel: Vec3,
  exhaustDirEnu: Vec3,
  exitRadiusM: number,
  maxLenM: number,
  altExpansion: number,
  pressureRatio: number,
  thrustFrac: number,
  coreColor: Rgba,
  innerColor: Rgba,
  outerColor: Rgba,
  timeSec: number,
  phaseSeed: number,
  isF1: boolean
): void {
  const ref: Vec3 = Math.abs(exhaustDirEnu[2]) < 0.85 ? [0, 0, 1] : [1, 0, 0];
  const u = vec3Normalize(vec3Cross(exhaustDirEnu, ref));
  const v = vec3Cross(exhaustDirEnu, u);

  const ringFracs = [0.08, 0.24, 0.46, 0.72, 1.0];
  const ribs = isF1 ? 10 : 8;
  const prevOuter: Vec3Mut[] = [];

  for (let rIdx = 0; rIdx < ringFracs.length; rIdx++) {
    const f = ringFracs[rIdx];
    const dist = f * maxLenM;
    const center = vec3Add(exitRel, vec3Scale(exhaustDirEnu, dist));

    // Ambient-pressure expansion: tight roaring column at sea level -> blossoming vacuum bell at altitude!
    const spreadSlope = isF1 ? 1.15 + 4.4 * altExpansion : 1.7 + 3.6 * altExpansion;
    const outerR = exitRadiusM * (1.0 + spreadSlope * Math.pow(f, 0.88));
    const alphaOuter = clamp((1 - f * 0.7) * (0.45 + 0.55 * thrustFrac), 0.12, 0.96);
    const col = rIdx <= 1 ? withAlpha(innerColor, alphaOuter) : withAlpha(outerColor, alphaOuter);
    const glow = (1 - f * 0.45) * (0.65 + 0.35 * thrustFrac);

    plumeBatch.pushCircle(
      center,
      u,
      v,
      outerR,
      16,
      col,
      isF1 ? 2.1 - f * 0.6 : 1.7 - f * 0.5,
      glow
    );

    // Intense shock-diamond core rings (strongest at sea level for F-1, crisp vacuum core for J-2)
    if (f <= 0.75) {
      const diamondWave = isF1
        ? 0.52 +
          0.48 *
            Math.abs(Math.sin(f * Math.PI * (3.2 + 2.5 * pressureRatio) - timeSec * 16 + phaseSeed))
        : 0.72 + 0.28 * Math.abs(Math.sin(f * Math.PI * 2.2 - timeSec * 12 + phaseSeed));
      const coreR = Math.max(0.18, exitRadiusM * (0.66 - 0.42 * f) * diamondWave);
      const coreAlpha = clamp((1 - f * 0.8) * (0.6 + 0.4 * thrustFrac), 0.2, 1.0);
      plumeBatch.pushCircle(
        center,
        u,
        v,
        coreR,
        12,
        withAlpha(coreColor, coreAlpha),
        isF1 ? 2.2 : 1.8,
        1.0
      );
    }

    const curRing: Vec3Mut[] = [];
    for (let k = 0; k < ribs; k++) {
      const ang = (k / ribs) * Math.PI * 2 + timeSec * 0.4 + phaseSeed;
      const c = Math.cos(ang) * outerR;
      const s = Math.sin(ang) * outerR;
      curRing.push([
        center[0] + u[0] * c + v[0] * s,
        center[1] + u[1] * c + v[1] * s,
        center[2] + u[2] * c + v[2] * s,
      ]);
    }
    if (rIdx === 0) {
      for (let k = 0; k < ribs; k++) {
        const ang = (k / ribs) * Math.PI * 2 + timeSec * 0.4 + phaseSeed;
        const c = Math.cos(ang) * exitRadiusM;
        const s = Math.sin(ang) * exitRadiusM;
        const rootPt: Vec3 = [
          exitRel[0] + u[0] * c + v[0] * s,
          exitRel[1] + u[1] * c + v[1] * s,
          exitRel[2] + u[2] * c + v[2] * s,
        ];
        plumeBatch.pushSegment(rootPt, curRing[k], col, isF1 ? 1.65 : 1.3, glow);
      }
    } else {
      for (let k = 0; k < ribs; k++) {
        plumeBatch.pushSegment(prevOuter[k], curRing[k], col, isF1 ? 1.35 : 1.1, glow * 0.85);
      }
    }
    prevOuter.length = 0;
    for (const pt of curRing) {
      prevOuter.push(pt);
    }
  }

  // Blinding core spine needle
  const spineTip = vec3Add(exitRel, vec3Scale(exhaustDirEnu, maxLenM * 0.78));
  plumeBatch.pushSegment(exitRel, spineTip, coreColor, isF1 ? 2.9 : 2.3, 1.0);
}

/**
 * Append dynamic ambient-pressure expanding Saturn V exhaust plumes (Stage 1 F-1s,
 * Stage 2 J-2s, Stage 3 J-2) AND Max-Q Mach shock cones / aerodynamic shimmer
 * into `plumeBatch` (additive HDR bloom) in camera-relative ENU coordinates.
 */
export function pushSaturnVPlumes(
  plumeBatch: LineSegmentBatch,
  snapshot: ObservatorySnapshot,
  cameraPosEnuM: Vec3,
  nowMs: number
): void {
  const launch = snapshot.launch;
  if (!launch) {
    return;
  }

  const { vehicle } = snapshot;
  const att = vehicle.attitude;
  const structPos = lmStructuralOriginEnu(vehicle.positionEnuM, att, vehicle.mass.cgBodyM);
  const timeSec = nowMs * 0.001;

  // Ambient pressure expansion ratio (0 = sea level, 1 = vacuum)
  const pressureRatio = clamp(launch.atmosphere.pressurePa / 101_325, 0, 1);
  const altExpansion = 1 - Math.pow(pressureRatio, 0.28);

  // =========================================================================
  // 1. STAGE PROPULSION PLUMES (F-1 AMBER-WHITE / J-2 CYAN-VIOLET)
  // =========================================================================
  if (launch.enginesActive > 0 && launch.engineThrustN > 1_000) {
    const obAngles = [Math.PI * 0.25, Math.PI * 0.75, Math.PI * 1.25, Math.PI * 1.75];

    if (launch.activeStage === 1) {
      const thrustFrac = clamp(launch.engineThrustN / SATURN_V_STAGES[0].thrustVacN, 0.2, 1.0);
      const pulse = 1 + 0.045 * Math.sin(timeSec * 42) + 0.025 * Math.cos(timeSec * 67);
      const baseLen = (40 + 68 * altExpansion) * thrustFrac * pulse;
      const bellLen = SATURN_V_RENDER_CONSTANTS.f1PivotZM - SATURN_V_RENDER_CONSTANTS.f1ExitZM;

      // Center F-1 (cuts off at CECO T+135.2 s)
      if (!launch.centerEngineCutoff && launch.enginesActive >= 5) {
        const exitRel = bodyPointToCamRel(
          [0, 0, SATURN_V_RENDER_CONSTANTS.f1ExitZM],
          structPos,
          att,
          cameraPosEnuM
        );
        const dirEnu = vec3Normalize(quatRotateVec3(att, [0, 0, -1]));
        pushEnginePlume(
          plumeBatch,
          exitRel,
          dirEnu,
          SATURN_V_RENDER_CONSTANTS.f1ExitRadiusM * 0.94,
          baseLen * 1.08,
          altExpansion,
          pressureRatio,
          thrustFrac,
          PALETTE.f1PlumeCore,
          PALETTE.f1PlumeInner,
          PALETTE.f1PlumeOuter,
          timeSec,
          0,
          true
        );
      }

      // 4 Outboard gimbaled F-1 engines
      const gDirBody = vec3Normalize(
        applySaturnVGimbalRotation([0, 0, -1], launch.gimbalPitchRad, launch.gimbalYawRad)
      );
      const gDirEnu = vec3Normalize(quatRotateVec3(att, gDirBody));
      const gOffset = applySaturnVGimbalRotation(
        [0, 0, -bellLen],
        launch.gimbalPitchRad,
        launch.gimbalYawRad
      );

      for (let i = 0; i < 4; i++) {
        const a = obAngles[i];
        const pivotBody: Vec3 = [
          Math.cos(a) * SATURN_V_RENDER_CONSTANTS.f1OutboardRadiusM,
          Math.sin(a) * SATURN_V_RENDER_CONSTANTS.f1OutboardRadiusM,
          SATURN_V_RENDER_CONSTANTS.f1PivotZM,
        ];
        const exitBody: Vec3 = [
          pivotBody[0] + gOffset[0],
          pivotBody[1] + gOffset[1],
          pivotBody[2] + gOffset[2],
        ];
        const exitRel = bodyPointToCamRel(exitBody, structPos, att, cameraPosEnuM);
        pushEnginePlume(
          plumeBatch,
          exitRel,
          gDirEnu,
          SATURN_V_RENDER_CONSTANTS.f1ExitRadiusM * 0.92,
          baseLen,
          altExpansion,
          pressureRatio,
          thrustFrac,
          PALETTE.f1PlumeCore,
          PALETTE.f1PlumeInner,
          PALETTE.f1PlumeOuter,
          timeSec,
          (i + 1) * 1.3,
          true
        );
      }
    } else if (launch.activeStage === 2) {
      const thrustFrac = clamp(launch.engineThrustN / SATURN_V_STAGES[1].thrustVacN, 0.2, 1.0);
      const pulse = 1 + 0.03 * Math.sin(timeSec * 36);
      const baseLen = (30 + 26 * altExpansion) * thrustFrac * pulse;
      const bellLen = SATURN_V_RENDER_CONSTANTS.s2J2PivotZM - SATURN_V_RENDER_CONSTANTS.s2J2ExitZM;

      // Center J-2 (cuts off at T+460.6 s)
      if (!launch.centerEngineCutoff && launch.enginesActive >= 5) {
        const exitRel = bodyPointToCamRel(
          [0, 0, SATURN_V_RENDER_CONSTANTS.s2J2ExitZM],
          structPos,
          att,
          cameraPosEnuM
        );
        const dirEnu = vec3Normalize(quatRotateVec3(att, [0, 0, -1]));
        pushEnginePlume(
          plumeBatch,
          exitRel,
          dirEnu,
          SATURN_V_RENDER_CONSTANTS.j2ExitRadiusM * 0.94,
          baseLen * 1.08,
          altExpansion,
          pressureRatio,
          thrustFrac,
          PALETTE.j2PlumeCore,
          PALETTE.j2PlumeInner,
          PALETTE.j2PlumeOuter,
          timeSec,
          0.5,
          false
        );
      }

      // 4 Outboard gimbaled J-2 engines
      const gDirBody = vec3Normalize(
        applySaturnVGimbalRotation([0, 0, -1], launch.gimbalPitchRad, launch.gimbalYawRad)
      );
      const gDirEnu = vec3Normalize(quatRotateVec3(att, gDirBody));
      const gOffset = applySaturnVGimbalRotation(
        [0, 0, -bellLen],
        launch.gimbalPitchRad,
        launch.gimbalYawRad
      );

      for (let i = 0; i < 4; i++) {
        const a = obAngles[i];
        const pivotBody: Vec3 = [
          Math.cos(a) * SATURN_V_RENDER_CONSTANTS.s2J2OutboardRadiusM,
          Math.sin(a) * SATURN_V_RENDER_CONSTANTS.s2J2OutboardRadiusM,
          SATURN_V_RENDER_CONSTANTS.s2J2PivotZM,
        ];
        const exitBody: Vec3 = [
          pivotBody[0] + gOffset[0],
          pivotBody[1] + gOffset[1],
          pivotBody[2] + gOffset[2],
        ];
        const exitRel = bodyPointToCamRel(exitBody, structPos, att, cameraPosEnuM);
        pushEnginePlume(
          plumeBatch,
          exitRel,
          gDirEnu,
          SATURN_V_RENDER_CONSTANTS.j2ExitRadiusM * 0.92,
          baseLen,
          altExpansion,
          pressureRatio,
          thrustFrac,
          PALETTE.j2PlumeCore,
          PALETTE.j2PlumeInner,
          PALETTE.j2PlumeOuter,
          timeSec,
          (i + 1) * 1.1,
          false
        );
      }
    } else if (launch.activeStage === 3) {
      const thrustFrac = clamp(launch.engineThrustN / SATURN_V_STAGES[2].thrustVacN, 0.2, 1.0);
      const pulse = 1 + 0.03 * Math.sin(timeSec * 34);
      const baseLen = (26 + 22 * altExpansion) * thrustFrac * pulse;
      const bellLen =
        SATURN_V_RENDER_CONSTANTS.s4bJ2PivotZM - SATURN_V_RENDER_CONSTANTS.s4bJ2ExitZM;

      const gDirBody = vec3Normalize(
        applySaturnVGimbalRotation([0, 0, -1], launch.gimbalPitchRad, launch.gimbalYawRad)
      );
      const gDirEnu = vec3Normalize(quatRotateVec3(att, gDirBody));
      const gOffset = applySaturnVGimbalRotation(
        [0, 0, -bellLen],
        launch.gimbalPitchRad,
        launch.gimbalYawRad
      );
      const exitBody: Vec3 = [
        gOffset[0],
        gOffset[1],
        SATURN_V_RENDER_CONSTANTS.s4bJ2PivotZM + gOffset[2],
      ];
      const exitRel = bodyPointToCamRel(exitBody, structPos, att, cameraPosEnuM);
      pushEnginePlume(
        plumeBatch,
        exitRel,
        gDirEnu,
        SATURN_V_RENDER_CONSTANTS.j2ExitRadiusM * 0.94,
        baseLen,
        altExpansion,
        pressureRatio,
        thrustFrac,
        PALETTE.j2PlumeCore,
        PALETTE.j2PlumeInner,
        PALETTE.j2PlumeOuter,
        timeSec,
        0.2,
        false
      );
    }
  }

  // =========================================================================
  // 2. MAX-Q MACH SHOCK CONE & AERODYNAMIC SHIMMER (dynamicPressurePa > 8 kPa)
  // =========================================================================
  const qPa = launch.aero.dynamicPressurePa;
  if (qPa > 8_000) {
    const qIntensity = clamp((qPa - 8_000) / 28_000, 0, 1);
    const mach = Math.max(0.6, launch.aero.machNumber);
    // Mach cone half-angle narrows as Mach rises past 1.0
    const halfAngleRad =
      mach > 1.05
        ? clamp(Math.asin(1 / mach), 24 * (Math.PI / 180), 62 * (Math.PI / 180))
        : 62 * (Math.PI / 180);
    const tanHalf = Math.tan(halfAngleRad);

    const axisUpEnu = vec3Normalize(quatRotateVec3(att, [0, 0, 1]));
    const axisXEnu = vec3Normalize(quatRotateVec3(att, [1, 0, 0]));
    const axisYEnu = vec3Normalize(quatRotateVec3(att, [0, 1, 0]));

    const pushShockCone = (
      apexZBody: number,
      coneLenM: number,
      baseRadM: number,
      seed: number
    ): void => {
      const apexRel = bodyPointToCamRel([0, 0, apexZBody], structPos, att, cameraPosEnuM);
      const ringCount = 5;
      const shimmerPhase = (timeSec * 3.2 + seed) % 1;

      for (let rIdx = 0; rIdx < ringCount; rIdx++) {
        const f = clamp((rIdx + shimmerPhase) / ringCount, 0.08, 1.0);
        const dz = f * coneLenM;
        const r = baseRadM + dz * tanHalf * 0.52;
        const center = vec3Add(apexRel, vec3Scale(axisUpEnu, -dz));

        // Alternate translucent cyan compression & warm amber aero-shimmer rings
        const baseCol = rIdx % 2 === 0 ? PALETTE.maxQShockCyan : PALETTE.maxQShockAmber;
        const alpha = clamp((1 - f * 0.72) * (0.28 + 0.68 * qIntensity), 0.08, 0.88);
        const glow = (0.35 + 0.55 * qIntensity) * (1 - f * 0.5);
        plumeBatch.pushCircle(
          center,
          axisXEnu,
          axisYEnu,
          r,
          24,
          withAlpha(baseCol, alpha),
          1.45,
          glow
        );
      }

      // 8 swept Mach-cone shimmer streamlines
      const endCenter = vec3Add(apexRel, vec3Scale(axisUpEnu, -coneLenM));
      const endR = baseRadM + coneLenM * tanHalf * 0.52;
      const rayCol = withAlpha(PALETTE.maxQShockCyan, clamp(0.22 + 0.45 * qIntensity, 0.1, 0.72));
      for (let k = 0; k < 8; k++) {
        const ang = (k / 8) * Math.PI * 2 + timeSec * 0.25;
        const c = Math.cos(ang);
        const s = Math.sin(ang);
        const startPt: Vec3 = [
          apexRel[0] + (axisXEnu[0] * c + axisYEnu[0] * s) * baseRadM,
          apexRel[1] + (axisXEnu[1] * c + axisYEnu[1] * s) * baseRadM,
          apexRel[2] + (axisXEnu[2] * c + axisYEnu[2] * s) * baseRadM,
        ];
        const endPt: Vec3 = [
          endCenter[0] + (axisXEnu[0] * c + axisYEnu[0] * s) * endR,
          endCenter[1] + (axisXEnu[1] * c + axisYEnu[1] * s) * endR,
          endCenter[2] + (axisXEnu[2] * c + axisYEnu[2] * s) * endR,
        ];
        plumeBatch.pushSegment(startPt, endPt, rayCol, 1.1, 0.35 * qIntensity);
      }
    };

    // Primary bow shock cone around CSM / LES nosecone + secondary compression collar at SLA shoulder
    const noseZ = launch.lesAttached ? 109.8 : 100.4;
    pushShockCone(noseZ, 18.0, launch.lesAttached ? 0.55 : 0.9, 0.0);
    pushShockCone(SATURN_V_GEOMETRY.sla.zTopM, 14.5, SATURN_V_GEOMETRY.sla.radiusTopM + 0.35, 0.45);
  }
}
