/**
 * Procedural topological CAD geometry for Apollo 11 LM-5 "Eagle".
 *
 * Frame: Right-handed LM Body frame (SI meters):
 *   +X = Forward (Commander & LMP triangular windows, forward porch, Leg 1)
 *   +Y = Port / Left (Commander station, Leg 2)
 *   +Z = Up / DPS thrust axis (Ascent Stage roof & docking hatch)
 *
 * Design principles:
 * - ZERO diagonal triangulation lines: every edge is an intentional structural
 *   silhouette, panel seam, truss member, hoop, or propellant ring.
 * - Matches authentic Grumman LM-5 proportions (4.27 m octagonal Descent Stage
 *   across flats, 9.40 m footpad-to-footpad gear span, 35 cm nozzle-to-pad clearance
 *   matching `src/physics/landingGear.ts`).
 * - Live articulated kinematics:
 *     * 4 landing legs (`1=+X, 2=+Y, 3=-X, 4=-Y`) compress by `leg.strutCompressionM`
 *       and light up their 1.7 m lunar contact probes on `leg.probeContact`.
 *     * TRW LMDE nozzle gimbals live by `dps.gimbalPitchRad` and `dps.gimbalRollRad`.
 *     * 4 internal Descent propellant tanks show live fill-level rings tracking
 *       `propellant.dpsPropellantPct` and `propellant.sloshAngleRad`.
 */

import {
  CONTACT_PROBE_LENGTH_M,
  DPS_NOZZLE_LENGTH_M,
  DPS_NOZZLE_PIVOT_BODY_M,
  FOOTPAD_RADIUS_M,
  FOOTPAD_Z_BODY_M,
  RADAR_MOUNT_BODY_M,
  type DpsState,
  type LandingLegId,
  type LandingLegState,
  type PropellantTankState,
  type Quat,
  type RcsJetState,
  type Vec3,
} from "../../contracts";
import { LineSegmentBatch, SolidMeshBuilder, type SolidMeshData } from "../lineBuffer";
import {
  clamp,
  vec3Add,
  vec3Cross,
  vec3Normalize,
  vec3Scale,
  vec3Sub,
  type Vec3Mut,
} from "../math";
import { PALETTE, withAlpha, type Rgba } from "../palette";
import {
  addSolidBox,
  addSolidFrustum,
  applyGimbalRotation,
  pushWireBox,
  pushWireFrustumZ,
} from "./primitives";

/** Key LM-5 structural reference points in LM Body frame (meters). */
export const LM_GEOMETRY_CONSTANTS = {
  /** Descent stage distance across flats = 4.27 m -> flat radius = 2.135 m. */
  descentFlatRadiusM: 2.135,
  /** Descent stage bottom heatshield Z (m). */
  descentBottomZM: -1.28,
  /** Descent stage upper deck Z (m). */
  descentTopZM: 0.08,
  /** TRW LMDE gimbal pivot center in LM Body frame (m). */
  nozzleGimbalPivotBodyM: DPS_NOZZLE_PIVOT_BODY_M,
  /** Nozzle exit distance below gimbal pivot along local -Z (m; exit at Z = -2.00 m). */
  nozzleLengthM: DPS_NOZZLE_LENGTH_M,
  /** Nozzle exit diameter = 1.48 m -> radius = 0.74 m. */
  nozzleExitRadiusM: 0.74,
  /** Commander's eye position inside the port triangular window in LM Body frame (m). */
  commanderEyeBodyM: [1.02, 0.39, 1.96] as Vec3,
  /** Landing Radar 4-beam antenna mount on aft-bottom Descent Stage (m). */
  landingRadarMountBodyM: RADAR_MOUNT_BODY_M,
  /** Default uncompressed footpad radius from Z axis (m; span = 9.40 m). */
  defaultFootpadRadiusM: FOOTPAD_RADIUS_M,
  /** Default uncompressed footpad dish bottom Z (m). */
  defaultFootpadZM: FOOTPAD_Z_BODY_M,
  /** Lunar surface contact probe length below footpad (m). */
  contactProbeLengthM: CONTACT_PROBE_LENGTH_M,
  /**
   * Axial height of LM Body origin (`Z = 0`) above the Saturn V / S-IVB SLA base ring
   * (`z = 85.5 m` on Saturn V, `z = 19.9 m` on S-IVB) so the DPS nozzle (`z_lm = -2.00 m`)
   * clears the IU deck by 10 cm and the entire folded LM fits cleanly inside the SLA taper.
   */
  slaMountOffsetAboveBaseM: 2.1,
  /** Fixed RS-18 / LMAE Ascent Engine mount / throat center in LM Body frame (m). */
  apsNozzlePivotBodyM: [0.0, 0.0, 0.62] as Vec3,
  /** Fixed RS-18 / LMAE Ascent Engine bell length along local -Z (m; exit at Z = -0.18 m). */
  apsNozzleLengthM: 0.8,
  /** Fixed RS-18 / LMAE Ascent Engine throat radius (m). */
  apsNozzleThroatRadiusM: 0.15,
  /** Fixed RS-18 / LMAE Ascent Engine exit radius (m; ~0.72 m dia). */
  apsNozzleExitRadiusM: 0.36,
  /** Fixed RS-18 / LMAE Ascent Engine exit plane center in LM Body frame (m). */
  apsNozzleExitBodyM: [0.0, 0.0, -0.18] as Vec3,
  /** Overhead docking tunnel hatch / drogue center in LM Body frame (m). */
  dockingTunnelTopBodyM: [-0.18, 0.0, 3.22] as Vec3,
  /** Rendezvous Radar steerable dish hub in LM Body frame (m). */
  rendezvousRadarHubBodyM: [1.05, 0.0, 3.16] as Vec3,
  /** Overhead rendezvous window eye position looking +Z toward Columbia / docking drogue (m). */
  rendezvousWindowEyeBodyM: [0.22, 0.42, 2.38] as Vec3,
} as const;

/** Input telemetry subset required to generate Ascent-Stage-Only LM-5 Eagle geometry. */
export interface LmAscentGeometryState {
  /** True while the fixed 15.57 kN RS-18 Ascent Propulsion System is firing. */
  readonly apsIgnited?: boolean;
  /** Optional APS bell thermal glow factor in `[0, 1]` (defaults to `1` when `apsIgnited`, `0` otherwise). */
  readonly apsHeatFactor?: number;
  /** Remaining usable APS propellant percentage in `[0, 100]` for live Ascent tank fill rings. */
  readonly apsPropellantPct?: number;
  /** Optional live 16-jet RCS states. */
  readonly rcsJets?: readonly RcsJetState[];
}

/** Wireframe + watertight solid depth-occluder pair for an LM-5 stage sub-assembly. */
export interface LmStageAssemblyGeometry {
  readonly wireframe: LineSegmentBatch;
  readonly occluder: SolidMeshData;
}

/** Optional rigid transform and accent styling applied when emitting LM-5 Eagle wireframe. */
export interface LmWireframeTransform {
  /** World or parent-body origin where LM Body `[0, 0, 0]` is placed (m). */
  readonly centerWorldM?: Vec3;
  /** Orientation quaternion (`body -> target frame`). Omit for identity. */
  readonly attitudeQuat?: Quat;
  /** Uniform scale multiplier (default `1`). */
  readonly scale?: number;
  /** Optional accent color tint blended into emitted segments. */
  readonly colorTint?: Rgba;
  /** Blend factor in `[0, 1]` toward `colorTint` (default `0`). */
  readonly colorMix?: number;
  /** Multiplicative line width scale (default `1`). */
  readonly widthScale?: number;
  /** Additive HDR glow boost (default `0`). */
  readonly glowBoost?: number;
}

/** Input telemetry subset required to generate a live frame of LM-5 geometry. */
export interface LmGeometryState {
  dps: Pick<
    DpsState,
    | "ignited"
    | "throttleActual"
    | "gimbalPitchRad"
    | "gimbalRollRad"
    | "chamberTempK"
    | "exhaustPlumeFactor"
  >;
  propellant: Pick<PropellantTankState, "dpsPropellantPct" | "sloshAngleRad">;
  legs: readonly LandingLegState[];
  rcsJets?: readonly RcsJetState[];
  radarAntennaPosition?: 1 | 2;
  /** Whether to draw the 1.7 m lunar contact probes beneath footpads. */
  showContactProbes?: boolean;
  /**
   * Landing gear deployment fraction in `[0, 1]` (default `1` = fully deployed & locked):
   * - `0`: folded/stowed tightly against octagonal Descent Stage inside Saturn V SLA
   * - `0 < f < 1`: smooth continuous kinematic leg deployment & footpad/probe articulation
   * - `1`: fully deployed 9.40 m span with 1.7 m lunar contact probes extended
   */
  gearDeployFrac?: number;
}

/** Semantic alias for `LmGeometryState` used across dynamic multi-stage renderers. */
export type LmDynamicRenderState = LmGeometryState;

/** Default resting state useful for initial pre-snapshot rendering and unit tests. */
export function createDefaultLmGeometryState(): LmGeometryState {
  const r = LM_GEOMETRY_CONSTANTS.defaultFootpadRadiusM;
  const z = LM_GEOMETRY_CONSTANTS.defaultFootpadZM;
  const mkLeg = (
    id: LandingLegId,
    label: LandingLegState["label"],
    footpadBodyM: Vec3
  ): LandingLegState => ({
    id,
    label,
    footpadBodyM,
    probeContact: false,
    footpadContact: false,
    strutCompressionM: 0,
    normalForceN: 0,
    groundClearanceM: 50,
  });

  return {
    dps: {
      ignited: false,
      throttleActual: 0,
      gimbalPitchRad: 0,
      gimbalRollRad: 0,
      chamberTempK: 300,
      exhaustPlumeFactor: 0,
    },
    propellant: {
      dpsPropellantPct: 100,
      sloshAngleRad: [0, 0],
    },
    legs: [
      mkLeg(1, "FWD", [r, 0, z]),
      mkLeg(2, "PORT", [0, r, z]),
      mkLeg(3, "AFT", [-r, 0, z]),
      mkLeg(4, "STBD", [0, -r, z]),
    ],
    radarAntennaPosition: 2,
    showContactProbes: true,
    gearDeployFrac: 1,
  };
}

/**
 * Rotate a nozzle-local vector by `R_y(gimbalPitchRad) * R_x(gimbalRollRad)`.
 * Pitch is about body +Y (Port), roll is about body +X (Forward).
 */
export function applyDpsGimbalRotation(
  localVec: Vec3,
  gimbalPitchRad: number,
  gimbalRollRad: number
): Vec3Mut {
  return applyGimbalRotation(localVec, gimbalPitchRad, gimbalRollRad);
}

/**
 * Compute the live center of the TRW LMDE nozzle exit plane in LM Body frame (m).
 */
export function computeGimbaledNozzleExitBodyM(
  gimbalPitchRad: number,
  gimbalRollRad: number
): Vec3Mut {
  const pivot = LM_GEOMETRY_CONSTANTS.nozzleGimbalPivotBodyM;
  const offset = applyDpsGimbalRotation(
    [0, 0, -LM_GEOMETRY_CONSTANTS.nozzleLengthM],
    gimbalPitchRad,
    gimbalRollRad
  );
  return [pivot[0] + offset[0], pivot[1] + offset[1], pivot[2] + offset[2]];
}

/**
 * Compute the unit exhaust jet direction (pointing OUT of the nozzle, nominal `-Z`)
 * in LM Body frame given live gimbal pitch & roll deflections.
 */
export function computeGimbaledExhaustDirBody(
  gimbalPitchRad: number,
  gimbalRollRad: number
): Vec3Mut {
  return vec3Normalize(applyDpsGimbalRotation([0, 0, -1], gimbalPitchRad, gimbalRollRad));
}

/** Build the 8 vertices of a regular octagon with flat faces perpendicular to ±X and ±Y. */
function makeOctagonRing(flatRadius: number, z: number): Vec3Mut[] {
  const cornerRadius = flatRadius / Math.cos(Math.PI / 8);
  const pts: Vec3Mut[] = [];
  for (let i = 0; i < 8; i++) {
    const angle = (i + 0.5) * (Math.PI / 4); // 22.5 deg offset -> flats face +X, +Y, -X, -Y
    pts.push([Math.cos(angle) * cornerRadius, Math.sin(angle) * cornerRadius, z]);
  }
  return pts;
}

/** Build a clean cylinder wireframe via shared `pushWireFrustumZ` (zero diagonals). */
function pushWireCylinderZ(
  batch: LineSegmentBatch,
  cx: number,
  cy: number,
  zBottom: number,
  zTop: number,
  radius: number,
  ringSegments: number,
  ribCount: number,
  color: Rgba,
  widthPx: number,
  glowWeight = 0
): void {
  pushWireFrustumZ(batch, {
    cx,
    cy,
    zBottom,
    zTop,
    rBottom: radius,
    rTop: radius,
    ringSegments,
    ribCount,
    ringColor: color,
    ringWidthPx: widthPx,
    glowWeight,
    ribGlowScale: 1,
  });
}

const ZERO_OFFSET: Vec3 = [0, 0, 0];

/**
 * Append the complete topological CAD wireframe of LM-5 Eagle into `batch`
 * in LM Body frame coordinates (meters), or transformed into an arbitrary
 * target frame when `transform` is provided (zero extra heap allocations).
 */
export function buildLmWireframe(
  batch: LineSegmentBatch,
  state: LmGeometryState,
  transform?: LmWireframeTransform
): void {
  const startSegmentIndex = batch.segmentCount;
  const flatR = LM_GEOMETRY_CONSTANTS.descentFlatRadiusM;
  const zBot = LM_GEOMETRY_CONSTANTS.descentBottomZM;
  const zTop = LM_GEOMETRY_CONSTANTS.descentTopZM;
  const zMid = (zBot + zTop) * 0.5;
  const deployFrac = clamp(state.gearDeployFrac ?? 1, 0, 1);

  // =========================================================================
  // 1. DESCENT STAGE OCTAGONAL STRUCTURAL CHASSIS
  // =========================================================================
  const octBot = makeOctagonRing(flatR, zBot);
  const octTop = makeOctagonRing(flatR, zTop);
  const octMid = makeOctagonRing(flatR + 0.02, zMid);

  batch.pushPolyline(octBot, PALETTE.lmPrimary, 1.65, 0, true);
  batch.pushPolyline(octTop, PALETTE.lmPrimary, 1.75, 0, true);
  batch.pushPolyline(octMid, PALETTE.lmFoilRib, 1.05, 0, true);

  for (let i = 0; i < 8; i++) {
    batch.pushSegment(octBot[i], octTop[i], PALETTE.lmPrimary, 1.55, 0);

    // Panel mid-vertical framing rib on each of the 8 flat faces (strictly quad CAD, no diagonals)
    const next = (i + 1) % 8;
    const midBot: Vec3 = [
      (octBot[i][0] + octBot[next][0]) * 0.5,
      (octBot[i][1] + octBot[next][1]) * 0.5,
      zBot,
    ];
    const midTop: Vec3 = [
      (octTop[i][0] + octTop[next][0]) * 0.5,
      (octTop[i][1] + octTop[next][1]) * 0.5,
      zTop,
    ];
    batch.pushSegment(midBot, midTop, PALETTE.lmSecondary, 0.95, 0);
  }

  // Cruciform interstage top deck structural beams (+X/-X and +Y/-Y)
  const beamHalf = 0.62;
  batch.pushSegment(
    [-flatR, beamHalf, zTop],
    [flatR, beamHalf, zTop],
    PALETTE.lmSecondary,
    1.15,
    0
  );
  batch.pushSegment(
    [-flatR, -beamHalf, zTop],
    [flatR, -beamHalf, zTop],
    PALETTE.lmSecondary,
    1.15,
    0
  );
  batch.pushSegment(
    [beamHalf, -flatR, zTop],
    [beamHalf, flatR, zTop],
    PALETTE.lmSecondary,
    1.15,
    0
  );
  batch.pushSegment(
    [-beamHalf, -flatR, zTop],
    [-beamHalf, flatR, zTop],
    PALETTE.lmSecondary,
    1.15,
    0
  );

  // Interstage separation truss struts linking Descent deck to Ascent stage belly
  const interstageBases: Vec3[] = [
    [1.25, 0.95, zTop],
    [1.25, -0.95, zTop],
    [-1.25, 0.95, zTop],
    [-1.25, -0.95, zTop],
  ];
  const interstageTops: Vec3[] = [
    [1.05, 0.78, 0.62],
    [1.05, -0.78, 0.62],
    [-1.15, 0.78, 0.62],
    [-1.15, -0.78, 0.62],
  ];
  for (let i = 0; i < 4; i++) {
    batch.pushSegment(interstageBases[i], interstageTops[i], PALETTE.lmSecondary, 1.25, 0);
  }

  // Forward egress porch (+X face, just beneath Commander hatch)
  const porchZ = 0.34;
  const porchPts: Vec3[] = [
    [flatR - 0.15, -0.56, porchZ],
    [flatR + 0.52, -0.52, porchZ],
    [flatR + 0.52, 0.52, porchZ],
    [flatR - 0.15, 0.56, porchZ],
  ];
  batch.pushPolyline(porchPts, PALETTE.lmPrimary, 1.35, 0, true);
  // Porch handrails
  batch.pushSegment(
    [flatR + 0.52, -0.52, porchZ],
    [flatR + 0.52, -0.52, porchZ + 0.48],
    PALETTE.lmSecondary,
    1.0,
    0
  );
  batch.pushSegment(
    [flatR + 0.52, 0.52, porchZ],
    [flatR + 0.52, 0.52, porchZ + 0.48],
    PALETTE.lmSecondary,
    1.0,
    0
  );
  batch.pushSegment(
    [flatR - 0.15, -0.56, porchZ + 0.48],
    [flatR + 0.52, -0.52, porchZ + 0.48],
    PALETTE.lmSecondary,
    1.0,
    0
  );
  batch.pushSegment(
    [flatR - 0.15, 0.56, porchZ + 0.48],
    [flatR + 0.52, 0.52, porchZ + 0.48],
    PALETTE.lmSecondary,
    1.0,
    0
  );

  // =========================================================================
  // 2. INTERNAL 4 DESCENT PROPELLANT TANKS (LIVE LEVEL RINGS + SLOSH TILT)
  // =========================================================================
  const tankPct = clamp(state.propellant.dpsPropellantPct / 100, 0, 1);
  const [sloshX, sloshY] = state.propellant.sloshAngleRad;
  const tankRadius = 0.58;
  const tankZBot = zBot + 0.08;
  const tankZTop = zTop - 0.06;
  const tankFillZ = tankZBot + (tankZTop - tankZBot) * tankPct;
  const tankCenters: readonly [number, number][] = [
    [1.26, 0], // +X Fuel tank
    [-1.26, 0], // -X Fuel tank
    [0, 1.26], // +Y Oxidizer tank
    [0, -1.26], // -Y Oxidizer tank
  ];
  // Gram-Schmidt orthonormal basis for the slosh-tilted propellant free-surface plane
  const fillNormal = vec3Normalize([
    -Math.sin(clamp(sloshY, -0.35, 0.35)),
    -Math.sin(clamp(sloshX, -0.35, 0.35)),
    1,
  ]);
  const fillU = vec3Normalize(vec3Cross([0, 1, 0], fillNormal));
  const fillV = vec3Cross(fillNormal, fillU);

  for (const [tx, ty] of tankCenters) {
    pushWireCylinderZ(
      batch,
      tx,
      ty,
      tankZBot,
      tankZTop,
      tankRadius,
      12,
      4,
      PALETTE.lmTankOutline,
      0.85
    );
    if (tankPct > 0.01) {
      batch.pushCircle(
        [tx, ty, tankFillZ],
        fillU,
        fillV,
        tankRadius * 0.96,
        14,
        PALETTE.lmTankFill,
        1.15,
        0.2
      );
    }
  }

  // =========================================================================
  // 3. TRW LMDE DESCENT ENGINE NOZZLE BELL (LIVE GIMBALED!)
  // =========================================================================
  const pivot = LM_GEOMETRY_CONSTANTS.nozzleGimbalPivotBodyM;
  const gPitch = state.dps.gimbalPitchRad;
  const gRoll = state.dps.gimbalRollRad;
  const heatFactor = clamp(
    Math.max(state.dps.exhaustPlumeFactor, (state.dps.chamberTempK - 450) / 1800),
    0,
    1
  );
  const nozzleColor: Rgba = [
    PALETTE.lmNozzleCold[0] * (1 - heatFactor) + PALETTE.lmNozzleHot[0] * heatFactor,
    PALETTE.lmNozzleCold[1] * (1 - heatFactor) + PALETTE.lmNozzleHot[1] * heatFactor,
    PALETTE.lmNozzleCold[2] * (1 - heatFactor) + PALETTE.lmNozzleHot[2] * heatFactor,
    0.95,
  ];
  const nozzleGlow = heatFactor * 0.55;

  const nozzleLen = LM_GEOMETRY_CONSTANTS.nozzleLengthM;
  const nozzleStations: readonly [number, number][] = [
    [0.0, 0.24], // throat collar at pivot
    [-nozzleLen * 0.18, 0.34],
    [-nozzleLen * 0.38, 0.5],
    [-nozzleLen * 0.6, 0.62],
    [-nozzleLen * 0.82, 0.69],
    [-nozzleLen, LM_GEOMETRY_CONSTANTS.nozzleExitRadiusM],
  ];
  const nozzleRings: Vec3Mut[][] = [];
  const nozzleSegs = 16;

  for (let s = 0; s < nozzleStations.length; s++) {
    const [dz, r] = nozzleStations[s];
    const ring: Vec3Mut[] = [];
    for (let i = 0; i < nozzleSegs; i++) {
      const a = (i / nozzleSegs) * Math.PI * 2;
      const rot = applyDpsGimbalRotation([Math.cos(a) * r, Math.sin(a) * r, dz], gPitch, gRoll);
      ring.push([pivot[0] + rot[0], pivot[1] + rot[1], pivot[2] + rot[2]]);
    }
    nozzleRings.push(ring);
    const isExit = s === nozzleStations.length - 1;
    batch.pushPolyline(
      ring,
      isExit ? nozzleColor : PALETTE.lmSecondary,
      isExit ? 1.85 : 1.05,
      isExit ? nozzleGlow : nozzleGlow * 0.4,
      true
    );
  }
  // 8 clean meridional nozzle ribs
  for (let i = 0; i < nozzleSegs; i += 2) {
    for (let s = 0; s < nozzleRings.length - 1; s++) {
      batch.pushSegment(
        nozzleRings[s][i],
        nozzleRings[s + 1][i],
        nozzleColor,
        1.05,
        nozzleGlow * 0.4
      );
    }
  }

  // =========================================================================
  // 4. LANDING RADAR 4-BEAM PLANAR ANTENNA (BOTTOM-AFT HEATSHIELD)
  // =========================================================================
  const lrPos = LM_GEOMETRY_CONSTANTS.landingRadarMountBodyM;
  const lrTiltRad = state.radarAntennaPosition === 1 ? 0.42 : 0.08;
  const lrCos = Math.cos(lrTiltRad);
  const lrSin = Math.sin(lrTiltRad);
  const lrHalfX = 0.34;
  const lrHalfY = 0.38;
  const lrCorners: Vec3[] = [
    [lrPos[0] - lrHalfX * lrCos, lrPos[1] - lrHalfY, lrPos[2] - lrHalfX * lrSin],
    [lrPos[0] + lrHalfX * lrCos, lrPos[1] - lrHalfY, lrPos[2] + lrHalfX * lrSin],
    [lrPos[0] + lrHalfX * lrCos, lrPos[1] + lrHalfY, lrPos[2] + lrHalfX * lrSin],
    [lrPos[0] - lrHalfX * lrCos, lrPos[1] + lrHalfY, lrPos[2] - lrHalfX * lrSin],
  ];
  batch.pushPolyline(lrCorners, PALETTE.lmSecondary, 1.15, 0, true);
  batch.pushSegment(
    [lrPos[0], lrPos[1], zBot],
    [lrPos[0], lrPos[1], lrPos[2] + 0.04],
    PALETTE.lmDetail,
    1.1,
    0
  );

  // =========================================================================
  // 5. FOUR ARTICULATING LANDING GEAR LEGS (1=+X, 2=+Y, 3=-X, 4=-Y)
  //    Smoothly articulated by `deployFrac` in [0, 1]:
  //      0 = folded tightly against octagonal Descent Stage inside Saturn V SLA
  //      1 = fully deployed 9.40 m span (identical to Powered Descent geometry)
  // =========================================================================
  const defaultLegs = createDefaultLmGeometryState().legs;
  const legsToDraw = state.legs.length === 4 ? state.legs : defaultLegs;

  // Stowed vs deployed kinematic parameters (in radial/axial plane of each leg)
  const hingeExt = 0.34 + (0.68 - 0.34) * deployFrac;
  const lowerApexExt = 0.16 + (0.62 - 0.16) * deployFrac;
  const lowerApexZ = zBot + 0.06 + (0.02 - 0.06) * deployFrac;
  // Stowed primary strut folds inward & parallel to octagonal Descent wall (`r = 2.375, z = -1.48`)
  const stowedPadJointR = flatR + 0.24;
  const stowedPadJointZ = -1.48;
  const stowedHingeR = flatR + 0.34;
  const stowedHingeZ = zTop - 0.1;
  const stowedDr = stowedPadJointR - stowedHingeR;
  const stowedDz = stowedPadJointZ - stowedHingeZ;
  const stowedStrutLen = Math.hypot(stowedDr, stowedDz);
  const stowedStrutAng = Math.atan2(stowedDr, -stowedDz);
  // Footpad circular dish folds upward 78 deg against leg when stowed (`0 deg` horizontal when deployed)
  const padFoldRad = (1 - deployFrac) * ((78 * Math.PI) / 180);
  const cosPadFold = Math.cos(padFoldRad);
  const sinPadFold = Math.sin(padFoldRad);

  for (const leg of legsToDraw) {
    // Cardinal radial unit direction based on leg.id (1=+X, 2=+Y, 3=-X, 4=-Y)
    const dirAngle = (leg.id - 1) * (Math.PI * 0.5);
    const rx = Math.cos(dirAngle);
    const ry = Math.sin(dirAngle);
    const tx = -ry; // tangent unit vector CCW around +Z
    const ty = rx;

    const comp = clamp(leg.strutCompressionM, 0, 0.85) * deployFrac;

    // Outrigger truss anchored on Descent Stage flat face
    const outTopL: Vec3 = [rx * flatR + tx * 0.62, ry * flatR + ty * 0.62, zTop - 0.08];
    const outTopR: Vec3 = [rx * flatR - tx * 0.62, ry * flatR - ty * 0.62, zTop - 0.08];
    const outBotL: Vec3 = [rx * flatR + tx * 0.62, ry * flatR + ty * 0.62, zBot + 0.1];
    const outBotR: Vec3 = [rx * flatR - tx * 0.62, ry * flatR - ty * 0.62, zBot + 0.1];
    const upperHingeR = flatR + hingeExt;
    const upperHingeZ = zTop - 0.1;
    const upperHinge: Vec3 = [rx * upperHingeR, ry * upperHingeR, upperHingeZ];

    // Compute live footpad ball-joint & dish orientation along smooth polar swing arc
    let padJoint: Vec3;
    let padCenter: Vec3;
    let padU: Vec3;
    let padV: Vec3;
    let padN: Vec3;

    if (deployFrac >= 1 - 1e-6) {
      // Exact deployed path: bit-for-bit identical to canonical Powered Descent geometry
      padCenter = [leg.footpadBodyM[0], leg.footpadBodyM[1], leg.footpadBodyM[2] + comp];
      padJoint = [padCenter[0], padCenter[1], padCenter[2] + 0.14];
      padU = [1, 0, 0];
      padV = [0, 1, 0];
      padN = [0, 0, 1];
    } else {
      const deployedPadJointR = rx * leg.footpadBodyM[0] + ry * leg.footpadBodyM[1];
      const deployedPadJointT = tx * leg.footpadBodyM[0] + ty * leg.footpadBodyM[1];
      const deployedPadJointZ = leg.footpadBodyM[2] + comp + 0.14;
      const deployedDr = deployedPadJointR - (flatR + 0.68);
      const deployedDz = deployedPadJointZ - upperHingeZ;
      const deployedStrutLen = Math.hypot(deployedDr, deployedDz);
      const deployedStrutAng = Math.atan2(deployedDr, -deployedDz);

      const curLen = stowedStrutLen + (deployedStrutLen - stowedStrutLen) * deployFrac;
      const curAng = stowedStrutAng + (deployedStrutAng - stowedStrutAng) * deployFrac;
      const curJointR = upperHingeR + curLen * Math.sin(curAng);
      const curJointZ = upperHingeZ - curLen * Math.cos(curAng);
      const curJointT = deployedPadJointT * deployFrac;

      padJoint = [rx * curJointR + tx * curJointT, ry * curJointR + ty * curJointT, curJointZ];
      // Tilted footpad plane: radial axis tilts upward by `padFoldRad` around tangent axis
      padU = [rx * cosPadFold, ry * cosPadFold, sinPadFold];
      padV = [tx, ty, 0];
      padN = [-rx * sinPadFold, -ry * sinPadFold, cosPadFold];
      padCenter = [
        padJoint[0] - padN[0] * 0.14,
        padJoint[1] - padN[1] * 0.14,
        padJoint[2] - padN[2] * 0.14,
      ];
    }

    // Outrigger triangular support brackets
    batch.pushSegment(outTopL, upperHinge, PALETTE.lmSecondary, 1.2, 0);
    batch.pushSegment(outTopR, upperHinge, PALETTE.lmSecondary, 1.2, 0);
    batch.pushSegment(outBotL, upperHinge, PALETTE.lmDetail, 1.0, 0);
    batch.pushSegment(outBotR, upperHinge, PALETTE.lmDetail, 1.0, 0);

    // Primary telescopic strut: upper outer barrel + lower crushable honeycomb piston
    const strutVec = vec3Sub(padJoint, upperHinge);
    const pistonStart = vec3Add(upperHinge, vec3Scale(strutVec, 0.54));
    batch.pushSegment(upperHinge, pistonStart, PALETTE.lmPrimary, 2.0, 0);
    batch.pushSegment(pistonStart, padJoint, PALETTE.lmFoilRib, 1.45, 0);

    // Secondary A-frame drag struts (connecting lower chassis to mid-strut collar)
    const collar = vec3Add(upperHinge, vec3Scale(strutVec, 0.58));
    const lowerApex: Vec3 = [rx * (flatR + lowerApexExt), ry * (flatR + lowerApexExt), lowerApexZ];
    batch.pushSegment(outBotL, lowerApex, PALETTE.lmSecondary, 1.1, 0);
    batch.pushSegment(outBotR, lowerApex, PALETTE.lmSecondary, 1.1, 0);
    batch.pushSegment(lowerApex, collar, PALETTE.lmPrimary, 1.3, 0);
    batch.pushSegment(outBotL, collar, PALETTE.lmSecondary, 1.05, 0);
    batch.pushSegment(outBotR, collar, PALETTE.lmSecondary, 1.05, 0);

    // Boarding ladder rails on Forward Leg 1 (+X)
    if (leg.id === 1) {
      const ladderOff = 0.24;
      const topL: Vec3 = [upperHinge[0] + 0.08, ladderOff, upperHinge[2] - 0.12];
      const topR: Vec3 = [upperHinge[0] + 0.08, -ladderOff, upperHinge[2] - 0.12];
      const botL: Vec3 = [pistonStart[0] + 0.1, ladderOff, pistonStart[2] - 0.16];
      const botR: Vec3 = [pistonStart[0] + 0.1, -ladderOff, pistonStart[2] - 0.16];
      batch.pushSegment(topL, botL, PALETTE.lmSecondary, 0.95, 0);
      batch.pushSegment(topR, botR, PALETTE.lmSecondary, 0.95, 0);
      for (let rung = 1; rung <= 6; rung++) {
        const f = rung / 7;
        const rl: Vec3 = [
          topL[0] + (botL[0] - topL[0]) * f,
          ladderOff,
          topL[2] + (botL[2] - topL[2]) * f,
        ];
        const rr: Vec3 = [
          topR[0] + (botR[0] - topR[0]) * f,
          -ladderOff,
          topR[2] + (botR[2] - topR[2]) * f,
        ];
        batch.pushSegment(rl, rr, PALETTE.lmDetail, 0.85, 0);
      }
    }

    // Circular dish footpad (0.94 m diameter -> radius 0.47 m)
    const padRadius = 0.47;
    const padColor =
      leg.footpadContact && deployFrac > 0.95 ? PALETTE.lmProbeContact : PALETTE.lmPrimary;
    const padGlow = leg.footpadContact && deployFrac > 0.95 ? 0.55 : 0;
    batch.pushCircle(padCenter, padU, padV, padRadius, 14, padColor, 1.55, padGlow);
    batch.pushCircle(
      [padCenter[0] + padN[0] * 0.07, padCenter[1] + padN[1] * 0.07, padCenter[2] + padN[2] * 0.07],
      padU,
      padV,
      padRadius * 0.72,
      12,
      PALETTE.lmSecondary,
      1.0,
      padGlow * 0.4
    );
    // 4 radial dish spokes from pad joint to rim
    for (let s = 0; s < 4; s++) {
      const sa = (s * Math.PI) / 2;
      const cs = Math.cos(sa) * padRadius;
      const ss = Math.sin(sa) * padRadius;
      batch.pushSegment(
        padJoint,
        [
          padCenter[0] + padU[0] * cs + padV[0] * ss,
          padCenter[1] + padU[1] * cs + padV[1] * ss,
          padCenter[2] + padU[2] * cs + padV[2] * ss,
        ],
        PALETTE.lmSecondary,
        0.95,
        0
      );
    }

    // 1.7 m Lunar Surface Contact Probe (folded upward against strut when stowed, swinging smoothly
    // downward as landing gear unfolds to `deployFrac = 1`)
    if (state.showContactProbes !== false) {
      const probeLen = LM_GEOMETRY_CONSTANTS.contactProbeLengthM;
      if (deployFrac >= 1 - 1e-6) {
        const probeRoot: Vec3 = [
          padCenter[0] + rx * 0.42,
          padCenter[1] + ry * 0.42,
          padCenter[2] + 0.04,
        ];
        // Slight bend outward when probe contacts regolith; flatten along regolith on footpad touchdown
        const bend = leg.footpadContact ? 0.38 : leg.probeContact ? 0.28 : 0.04;
        const visibleLen = leg.footpadContact
          ? 0.08
          : clamp(Math.min(probeLen, leg.groundClearanceM + 0.15), 0.35, probeLen);
        const probeTip: Vec3 = [
          probeRoot[0] + rx * bend,
          probeRoot[1] + ry * bend,
          probeRoot[2] - visibleLen,
        ];
        const probeColor = leg.probeContact ? PALETTE.lmProbeContact : PALETTE.lmProbeIdle;
        const probeGlow = leg.probeContact ? 0.9 : 0;
        batch.pushSegment(
          probeRoot,
          probeTip,
          probeColor,
          leg.probeContact ? 1.85 : 1.05,
          probeGlow
        );
        if (leg.probeContact) {
          batch.pushCircle(
            probeTip,
            [1, 0, 0],
            [0, 1, 0],
            0.24,
            12,
            PALETTE.lmProbeContact,
            1.5,
            0.85
          );
        }
      } else {
        // Articulating probe: folded compactly upward against stowed leg at deployFrac=0,
        // swinging smoothly downward and extending to full 1.7 m length as deployFrac -> 1
        const probeRoot: Vec3 = [
          padCenter[0] + padU[0] * 0.42 + padN[0] * 0.04,
          padCenter[1] + padU[1] * 0.42 + padN[1] * 0.04,
          padCenter[2] + padU[2] * 0.42 + padN[2] * 0.04,
        ];
        const swingRad = (1 - deployFrac) * Math.PI;
        const len = 0.45 + (probeLen - 0.45) * deployFrac * deployFrac;
        const radialSwing = Math.sin(swingRad) * (0.04 + 0.52 * deployFrac);
        const probeDir = vec3Normalize([rx * radialSwing, ry * radialSwing, -Math.cos(swingRad)]);
        const probeTip: Vec3 = [
          probeRoot[0] + probeDir[0] * len,
          probeRoot[1] + probeDir[1] * len,
          probeRoot[2] + probeDir[2] * len,
        ];
        batch.pushSegment(probeRoot, probeTip, PALETTE.lmProbeIdle, 1.0, 0);
      }
    }
  }

  // =========================================================================
  // 6. ASCENT STAGE FACETED ASYMMETRIC HULL, ANTENNAS & 4x4 RCS QUADS
  // =========================================================================
  appendLmAscentHullWireframe(batch, false, 0, undefined);

  if (transform) {
    batch.transformSegments(
      startSegmentIndex,
      transform.centerWorldM ?? ZERO_OFFSET,
      transform.attitudeQuat,
      transform.scale ?? 1,
      transform.colorTint,
      transform.colorMix ?? 0,
      transform.widthScale ?? 1,
      transform.glowBoost ?? 0
    );
  }
}

/**
 * Append the Grumman LM-5 Eagle Ascent Stage CAD wireframe (faceted forward cabin,
 * triangular windows, overhead docking drogue/tunnel, S-band & Rendezvous Radar
 * dishes, 4×4 RCS thruster quads, and optionally the protruding fixed RS-18 APS
 * engine bell when rendered as a standalone separated Ascent Stage).
 */
function appendLmAscentHullWireframe(
  batch: LineSegmentBatch,
  includeApsBell: boolean,
  apsHeatFactor: number,
  apsPropellantPct: number | undefined
): void {
  // Forward crew cabin (faceted octagonal/chamfered fuselage along X, z in [0.65, 2.72])
  const cabinProfileYZ: readonly [number, number][] = [
    [-0.82, 0.68],
    [0.82, 0.68],
    [1.28, 1.18],
    [1.28, 2.18],
    [0.78, 2.72],
    [-0.78, 2.72],
    [-1.28, 2.18],
    [-1.28, 1.18],
  ];
  const cabinAftX = 0.08;
  const cabinMidX = 1.18;
  const cabinFrontX = 1.72;

  const cabinAftRing: Vec3[] = cabinProfileYZ.map(([y, z]) => [cabinAftX, y, z]);
  const cabinMidRing: Vec3[] = cabinProfileYZ.map(([y, z]) => [cabinMidX, y, z]);
  // Slightly tapered forward nose bulkhead
  const cabinFrontRing: Vec3[] = cabinProfileYZ.map(([y, z]) => [
    cabinFrontX,
    y * 0.84,
    1.7 + (z - 1.7) * 0.82,
  ]);

  batch.pushPolyline(cabinAftRing, PALETTE.lmPrimary, 1.55, 0, true);
  batch.pushPolyline(cabinMidRing, PALETTE.lmPrimary, 1.45, 0, true);
  batch.pushPolyline(cabinFrontRing, PALETTE.lmPrimary, 1.65, 0, true);
  for (let i = 0; i < cabinProfileYZ.length; i++) {
    batch.pushSegment(cabinAftRing[i], cabinMidRing[i], PALETTE.lmPrimary, 1.45, 0);
    batch.pushSegment(cabinMidRing[i], cabinFrontRing[i], PALETTE.lmPrimary, 1.5, 0);
  }

  // Iconic Commander (+Y) & LMP (-Y) canted triangular forward windows
  // Sized so the full 0..45 deg etched LPD scale sits cleanly inside the window bezel
  for (const side of [1, -1] as const) {
    const winOuter: Vec3[] = [
      [cabinFrontX + 0.02, side * 0.14, 1.44], // inner-lower vertex
      [cabinFrontX + 0.02, side * 0.84, 1.4], // outer-lower vertex
      [cabinFrontX + 0.02, side * 0.34, 2.3], // upper apex
    ];
    const winInner: Vec3[] = [
      [cabinFrontX - 0.06, side * 0.18, 1.48],
      [cabinFrontX - 0.06, side * 0.76, 1.45],
      [cabinFrontX - 0.06, side * 0.35, 2.22],
    ];
    batch.pushPolyline(winOuter, PALETTE.lmWindowFrame, 1.75, 0.15, true);
    batch.pushPolyline(winInner, PALETTE.lmSecondary, 1.0, 0, true);
    for (let k = 0; k < 3; k++) {
      batch.pushSegment(winOuter[k], winInner[k], PALETTE.lmDetail, 0.9, 0);
    }
  }

  // Overhead Commander rendezvous docking window (+Z roof port above Commander station)
  const rdvWin: Vec3[] = [
    [0.14, 0.2, 2.73],
    [0.54, 0.2, 2.73],
    [0.54, 0.58, 2.73],
    [0.14, 0.58, 2.73],
  ];
  batch.pushPolyline(rdvWin, PALETTE.lmWindowFrame, 1.25, 0.12, true);

  // Forward square egress hatch below windows (+X bulkhead)
  const hatchRing: Vec3[] = [
    [cabinFrontX + 0.01, -0.42, 0.86],
    [cabinFrontX + 0.01, 0.42, 0.86],
    [cabinFrontX + 0.01, 0.42, 1.36],
    [cabinFrontX + 0.01, -0.42, 1.36],
  ];
  batch.pushPolyline(hatchRing, PALETTE.lmSecondary, 1.25, 0, true);

  // Midsection avionics/equipment bay (-X aft box, x in [-1.72, 0.08])
  pushWireBox(batch, -1.68, cabinAftX, -1.04, 1.04, 0.62, 2.58, PALETTE.lmPrimary, 1.5);
  // Subtle structural bay ribs on aft equipment box
  batch.pushSegment([-0.85, -1.04, 0.62], [-0.85, -1.04, 2.58], PALETTE.lmSecondary, 0.95, 0);
  batch.pushSegment([-0.85, 1.04, 0.62], [-0.85, 1.04, 2.58], PALETTE.lmSecondary, 0.95, 0);
  batch.pushSegment([-1.68, -1.04, 1.6], [-1.68, 1.04, 1.6], PALETTE.lmSecondary, 0.95, 0);
  batch.pushSegment([-1.68, 0, 0.62], [-1.68, 0, 2.58], PALETTE.lmSecondary, 0.95, 0);

  // Asymmetric side propellant tank fairings (Port +Y Fuel, Starboard -Y Oxidizer)
  // Port (+Y) fuel bulge
  pushWireCylinderZ(batch, -0.42, 1.34, 0.88, 2.28, 0.56, 12, 4, PALETTE.lmPrimary, 1.25);
  // Starboard (-Y) oxidizer bulge (slightly larger & further outboard per LM asymmetry)
  pushWireCylinderZ(batch, -0.32, -1.46, 0.84, 2.34, 0.64, 12, 4, PALETTE.lmPrimary, 1.25);

  // Live APS propellant level rings inside Port/Starboard Ascent tanks during Stage 4 ascent
  if (apsPropellantPct !== undefined) {
    const pct = clamp(apsPropellantPct / 100, 0, 1);
    if (pct > 0.01) {
      const fuelZ = 0.92 + (2.22 - 0.92) * pct;
      const oxZ = 0.88 + (2.28 - 0.88) * pct;
      batch.pushCircle(
        [-0.42, 1.34, fuelZ],
        [1, 0, 0],
        [0, 1, 0],
        0.52,
        12,
        PALETTE.lmTankFill,
        1.15,
        0.25
      );
      batch.pushCircle(
        [-0.32, -1.46, oxZ],
        [1, 0, 0],
        [0, 1, 0],
        0.6,
        12,
        PALETTE.lmTankFill,
        1.15,
        0.25
      );
    }
  }

  // Top Docking Tunnel & Overhead Hatch Ring (z in [2.66, 3.22])
  pushWireCylinderZ(batch, -0.18, 0.0, 2.68, 3.22, 0.48, 16, 4, PALETTE.lmPrimary, 1.45);
  batch.pushCircle([-0.18, 0.0, 3.22], [1, 0, 0], [0, 1, 0], 0.34, 12, PALETTE.lmSecondary, 1.0, 0);
  // Docking alignment cross
  batch.pushSegment([-0.46, 0, 3.22], [0.1, 0, 3.22], PALETTE.lmDetail, 0.9, 0);
  batch.pushSegment([-0.18, -0.28, 3.22], [-0.18, 0.28, 3.22], PALETTE.lmDetail, 0.9, 0);

  // Antenna suite (Rendezvous Radar dish, S-Band steerable dish, VHF omni whips)
  const rrHub = LM_GEOMETRY_CONSTANTS.rendezvousRadarHubBodyM;
  batch.pushSegment([0.92, 0, 2.72], [1.05, 0, 2.98], PALETTE.lmSecondary, 1.25, 0);
  const rrAxisU = vec3Normalize([0.22, 0, 0.975]);
  const rrAxisV: Vec3 = [0, 1, 0];
  batch.pushCircle(rrHub, rrAxisU, rrAxisV, 0.34, 16, PALETTE.lmPrimary, 1.35, 0);
  batch.pushCircle(
    [rrHub[0] - 0.08, rrHub[1], rrHub[2] - 0.02],
    rrAxisU,
    rrAxisV,
    0.18,
    12,
    PALETTE.lmSecondary,
    0.95,
    0
  );
  // RR feed horn tripod
  const rrFeed: Vec3 = [rrHub[0] + 0.28, 0, rrHub[2] + 0.06];
  batch.pushSegment([rrHub[0], 0.3, rrHub[2]], rrFeed, PALETTE.lmDetail, 0.85, 0);
  batch.pushSegment([rrHub[0], -0.3, rrHub[2]], rrFeed, PALETTE.lmDetail, 0.85, 0);
  batch.pushSegment([rrHub[0] + 0.07, 0, rrHub[2] + 0.32], rrFeed, PALETTE.lmDetail, 0.85, 0);

  // S-Band steerable high-gain dish (starboard-forward upper mast)
  const sbBase: Vec3 = [0.65, -0.95, 2.62];
  const sbHub: Vec3 = [0.85, -1.28, 3.12];
  batch.pushSegment(sbBase, sbHub, PALETTE.lmSecondary, 1.15, 0);
  const sbU = vec3Normalize([0.65, 0.35, 0.67]);
  const sbV = vec3Normalize(vec3Cross(sbU, [0, 0, 1]));
  batch.pushCircle(sbHub, sbU, sbV, 0.32, 14, PALETTE.lmPrimary, 1.25, 0);

  // VHF Omni whip antennas (fore/aft thin crisp vectors)
  batch.pushSegment([0.55, 0.72, 2.72], [0.72, 0.96, 3.65], PALETTE.lmDetail, 0.9, 0);
  batch.pushSegment([-1.42, -0.58, 2.58], [-1.72, -0.82, 3.45], PALETTE.lmDetail, 0.9, 0);

  // Four diagonal RCS thruster quads (16 nozzle bells)
  const quadAngles = [
    Math.PI * 0.25, // Q1 (+X, +Y)
    Math.PI * 0.75, // Q2 (-X, +Y)
    Math.PI * 1.25, // Q3 (-X, -Y)
    Math.PI * 1.75, // Q4 (+X, -Y)
  ];
  const quadZ = 1.72;
  const quadR = 2.18;

  for (let q = 0; q < 4; q++) {
    const ang = quadAngles[q];
    const ca = Math.cos(ang);
    const sa = Math.sin(ang);
    const root: Vec3 = [ca * 1.35, sa * 1.35, quadZ];
    const hub: Vec3 = [ca * quadR, sa * quadR, quadZ];

    // Outrigger support boom & manifold collar
    batch.pushSegment(root, hub, PALETTE.lmSecondary, 1.35, 0);
    batch.pushSegment([ca * 1.35, sa * 1.35, quadZ - 0.32], hub, PALETTE.lmDetail, 0.95, 0);
    batch.pushCircle(hub, [1, 0, 0], [0, 1, 0], 0.16, 8, PALETTE.lmPrimary, 1.15, 0);

    // 4 directional micro-nozzle bells: Up (+Z), Down (-Z), Fore/Aft, Left/Right
    const nozzleDirs: Vec3[] = [
      [0, 0, 1],
      [0, 0, -1],
      [ca > 0 ? 1 : -1, 0, 0],
      [0, sa > 0 ? 1 : -1, 0],
    ];
    for (const dir of nozzleDirs) {
      const tip: Vec3 = [hub[0] + dir[0] * 0.28, hub[1] + dir[1] * 0.28, hub[2] + dir[2] * 0.28];
      batch.pushSegment(hub, tip, PALETTE.lmPrimary, 1.1, 0);
      const ref: Vec3 = Math.abs(dir[2]) < 0.8 ? [0, 0, 1] : [1, 0, 0];
      const u = vec3Normalize(vec3Cross(dir, ref));
      const v = vec3Cross(dir, u);
      batch.pushCircle(tip, u, v, 0.085, 8, withAlpha(PALETTE.lmSecondary, 0.9), 0.95, 0);
    }
  }

  // Separated Ascent Stage belly thermal shield, severed pyrotechnic stubs & fixed RS-18 APS engine bell
  if (includeApsBell) {
    const heat = clamp(apsHeatFactor, 0, 1);
    const bellCol: Rgba = [
      PALETTE.lmNozzleCold[0] * (1 - heat) + PALETTE.lmNozzleHot[0] * heat,
      PALETTE.lmNozzleCold[1] * (1 - heat) + PALETTE.lmNozzleHot[1] * heat,
      PALETTE.lmNozzleCold[2] * (1 - heat) + PALETTE.lmNozzleHot[2] * heat,
      0.96,
    ];
    const bellGlow = heat * 0.65;

    // Exposed thermal blanket underside & 4 short severed interstage separation stubs
    const bellyZ = 0.62;
    const bellyRing: Vec3[] = [
      [1.05, 0.78, bellyZ],
      [1.05, -0.78, bellyZ],
      [-1.15, -0.78, bellyZ],
      [-1.15, 0.78, bellyZ],
    ];
    batch.pushPolyline(bellyRing, PALETTE.lmFoilRib, 1.25, 0, true);
    for (let i = 0; i < 4; i++) {
      const pt = bellyRing[i];
      batch.pushSegment(pt, [pt[0], pt[1], bellyZ - 0.16], PALETTE.lmFoilRib, 1.15, 0);
    }

    // Protruding fixed non-gimbaled RS-18 / LMAE Ascent Engine bell (-Z, z = 0.62 -> -0.18 m)
    const pivot = LM_GEOMETRY_CONSTANTS.apsNozzlePivotBodyM;
    const apsLen = LM_GEOMETRY_CONSTANTS.apsNozzleLengthM;
    const apsStations: readonly [number, number][] = [
      [0.0, LM_GEOMETRY_CONSTANTS.apsNozzleThroatRadiusM],
      [-apsLen * 0.22, 0.21],
      [-apsLen * 0.48, 0.28],
      [-apsLen * 0.75, 0.33],
      [-apsLen, LM_GEOMETRY_CONSTANTS.apsNozzleExitRadiusM],
    ];
    const apsSegs = 14;
    const apsRings: Vec3Mut[][] = [];
    for (let s = 0; s < apsStations.length; s++) {
      const [dz, r] = apsStations[s];
      const ring: Vec3Mut[] = [];
      for (let i = 0; i < apsSegs; i++) {
        const a = (i / apsSegs) * Math.PI * 2;
        ring.push([pivot[0] + Math.cos(a) * r, pivot[1] + Math.sin(a) * r, pivot[2] + dz]);
      }
      apsRings.push(ring);
      const isExit = s === apsStations.length - 1;
      batch.pushPolyline(
        ring,
        isExit ? bellCol : PALETTE.lmSecondary,
        isExit ? 1.85 : 1.05,
        isExit ? bellGlow : bellGlow * 0.45,
        true
      );
    }
    for (let i = 0; i < apsSegs; i += 2) {
      for (let s = 0; s < apsRings.length - 1; s++) {
        batch.pushSegment(apsRings[s][i], apsRings[s + 1][i], bellCol, 1.05, bellGlow * 0.45);
      }
    }
  }
}

/**
 * Append the watertight solid depth-occluder sub-meshes for the LM-5 Ascent Stage
 * hull (cabin, equipment bay, Port/Starboard Ascent tanks, docking tunnel, and
 * optionally the protruding RS-18 APS engine bell).
 */
function appendLmAscentOccluder(builder: SolidMeshBuilder, includeApsBell: boolean): void {
  // Forward crew cabin prism along X
  const cabinProfileYZ: readonly [number, number][] = [
    [-0.78, 0.72],
    [0.78, 0.72],
    [1.24, 1.2],
    [1.24, 2.15],
    [0.75, 2.68],
    [-0.75, 2.68],
    [-1.24, 2.15],
    [-1.24, 1.2],
  ];
  const aftRing: Vec3[] = cabinProfileYZ.map(([y, z]) => [0.1, y, z]);
  const frontRing: Vec3[] = cabinProfileYZ.map(([y, z]) => [
    1.68,
    y * 0.84,
    1.7 + (z - 1.7) * 0.82,
  ]);
  builder.addClosedPrism(aftRing, frontRing);

  // Ascent midsection equipment bay box
  addSolidBox(builder, -1.65, 0.06, -1.01, 1.01, 0.65, 2.55);

  // Port & Starboard Ascent tank cylinders
  addSolidFrustum(builder, 0.91, 2.25, 0.53, 0.53, 12, -0.42, 1.34);
  addSolidFrustum(builder, 0.87, 2.31, 0.61, 0.61, 12, -0.32, -1.46);

  // Docking tunnel cylinder
  addSolidFrustum(builder, 2.7, 3.19, 0.45, 0.45, 12, -0.18, 0.0);

  // Fixed RS-18 APS engine bell frustum underneath Ascent Stage
  if (includeApsBell) {
    const pivot = LM_GEOMETRY_CONSTANTS.apsNozzlePivotBodyM;
    addSolidFrustum(
      builder,
      pivot[2] - LM_GEOMETRY_CONSTANTS.apsNozzleLengthM + 0.02,
      pivot[2],
      LM_GEOMETRY_CONSTANTS.apsNozzleExitRadiusM - 0.025,
      LM_GEOMETRY_CONSTANTS.apsNozzleThroatRadiusM - 0.015,
      12,
      pivot[0],
      pivot[1]
    );
  }
}

/**
 * Append ONLY the separated LM-5 Eagle Ascent Stage wireframe (faceted cabin,
 * triangular windows, overhead docking drogue, S-band & RR dishes, 4×4 RCS quads,
 * and protruding fixed RS-18 APS engine bell) — with ZERO Descent Stage!
 */
export function buildLmAscentWireframe(
  batch: LineSegmentBatch,
  state?: LmAscentGeometryState,
  transform?: LmWireframeTransform
): void {
  const startSegmentIndex = batch.segmentCount;
  const apsIgnited = Boolean(state?.apsIgnited);
  const heatFactor = state?.apsHeatFactor ?? (apsIgnited ? 1.0 : 0.0);
  appendLmAscentHullWireframe(batch, true, heatFactor, state?.apsPropellantPct);

  if (transform) {
    batch.transformSegments(
      startSegmentIndex,
      transform.centerWorldM ?? ZERO_OFFSET,
      transform.attitudeQuat,
      transform.scale ?? 1,
      transform.colorTint,
      transform.colorMix ?? 0,
      transform.widthScale ?? 1,
      transform.glowBoost ?? 0
    );
  }
}

/**
 * Build the watertight Pass 1 solid depth-occluder mesh for ONLY the separated
 * LM-5 Eagle Ascent Stage (ZERO Descent Stage).
 */
export function buildLmAscentOccluder(): SolidMeshData {
  const builder = new SolidMeshBuilder();
  appendLmAscentOccluder(builder, true);
  return builder.build();
}

/**
 * Build both the wireframe and watertight solid occluder for the separated
 * LM-5 Eagle Ascent Stage in a single call.
 */
export function buildLmAscentStageGeometry(
  state?: LmAscentGeometryState,
  batch: LineSegmentBatch = new LineSegmentBatch(1024),
  occluder: SolidMeshBuilder = new SolidMeshBuilder()
): LmStageAssemblyGeometry {
  buildLmAscentWireframe(batch, state);
  appendLmAscentOccluder(occluder, true);
  return {
    wireframe: batch,
    occluder: occluder.build(),
  };
}

/**
 * Append ONLY the left-behind LM-5 Eagle Descent Stage wireframe resting on
 * Tranquility Base after pyrotechnic separation: octagonal chassis, 4 deployed
 * landing legs & footpads, porch/boarding ladder, foil ribs, cold LMDE bell,
 * and the exposed pyrotechnic interstage deck + central APS blast deflector!
 */
export function buildLmDescentStageOnlyWireframe(
  batch: LineSegmentBatch,
  state?: Pick<LmGeometryState, "legs" | "showContactProbes" | "gearDeployFrac">
): void {
  const flatR = LM_GEOMETRY_CONSTANTS.descentFlatRadiusM;
  const zBot = LM_GEOMETRY_CONSTANTS.descentBottomZM;
  const zTop = LM_GEOMETRY_CONSTANTS.descentTopZM;
  const zMid = (zBot + zTop) * 0.5;

  // 1. Octagonal Descent Stage hull
  const octBot = makeOctagonRing(flatR, zBot);
  const octTop = makeOctagonRing(flatR, zTop);
  const octMid = makeOctagonRing(flatR + 0.02, zMid);

  batch.pushPolyline(octBot, PALETTE.lmPrimary, 1.65, 0, true);
  batch.pushPolyline(octTop, PALETTE.lmPrimary, 1.75, 0, true);
  batch.pushPolyline(octMid, PALETTE.lmFoilRib, 1.05, 0, true);

  for (let i = 0; i < 8; i++) {
    batch.pushSegment(octBot[i], octTop[i], PALETTE.lmPrimary, 1.55, 0);
    const next = (i + 1) % 8;
    const midBot: Vec3 = [
      (octBot[i][0] + octBot[next][0]) * 0.5,
      (octBot[i][1] + octBot[next][1]) * 0.5,
      zBot,
    ];
    const midTop: Vec3 = [
      (octTop[i][0] + octTop[next][0]) * 0.5,
      (octTop[i][1] + octTop[next][1]) * 0.5,
      zTop,
    ];
    batch.pushSegment(midBot, midTop, PALETTE.lmSecondary, 0.95, 0);
  }

  // 2. Exposed pyrotechnic interstage deck (cruciform beams + APS exhaust blast deflector cone + 4 severed bolt mounts)
  const beamHalf = 0.62;
  batch.pushSegment(
    [-flatR, beamHalf, zTop],
    [flatR, beamHalf, zTop],
    PALETTE.lmSecondary,
    1.15,
    0
  );
  batch.pushSegment(
    [-flatR, -beamHalf, zTop],
    [flatR, -beamHalf, zTop],
    PALETTE.lmSecondary,
    1.15,
    0
  );
  batch.pushSegment(
    [beamHalf, -flatR, zTop],
    [beamHalf, flatR, zTop],
    PALETTE.lmSecondary,
    1.15,
    0
  );
  batch.pushSegment(
    [-beamHalf, -flatR, zTop],
    [-beamHalf, flatR, zTop],
    PALETTE.lmSecondary,
    1.15,
    0
  );

  // Central octagonal APS blast deflector / thermal shield on top deck (where RS-18 fired!)
  const blastBase = makeOctagonRing(0.88, zTop + 0.02);
  const blastCrown = makeOctagonRing(0.28, zTop + 0.24);
  batch.pushPolyline(blastBase, PALETTE.lmFoilRib, 1.35, 0.12, true);
  batch.pushPolyline(blastCrown, PALETTE.lmFoilRib, 1.25, 0.18, true);
  for (let i = 0; i < 8; i++) {
    batch.pushSegment(blastBase[i], blastCrown[i], PALETTE.lmFoilRib, 1.0, 0.08);
  }

  // 4 severed pyrotechnic interstage separation bolt mounts
  const pyroMounts: Vec3[] = [
    [1.25, 0.95, zTop],
    [1.25, -0.95, zTop],
    [-1.25, 0.95, zTop],
    [-1.25, -0.95, zTop],
  ];
  for (let i = 0; i < 4; i++) {
    const base = pyroMounts[i];
    const stubTop: Vec3 = [base[0], base[1], zTop + 0.2];
    batch.pushSegment(base, stubTop, PALETTE.lmFoilRib, 1.35, 0.12);
    batch.pushCircle(stubTop, [1, 0, 0], [0, 1, 0], 0.09, 8, PALETTE.lmFoilRib, 1.0, 0.15);
  }

  // 3. Forward egress porch & handrails (+X face)
  const porchZ = 0.34;
  const porchPts: Vec3[] = [
    [flatR - 0.15, -0.56, porchZ],
    [flatR + 0.52, -0.52, porchZ],
    [flatR + 0.52, 0.52, porchZ],
    [flatR - 0.15, 0.56, porchZ],
  ];
  batch.pushPolyline(porchPts, PALETTE.lmPrimary, 1.35, 0, true);
  batch.pushSegment(
    [flatR + 0.52, -0.52, porchZ],
    [flatR + 0.52, -0.52, porchZ + 0.48],
    PALETTE.lmSecondary,
    1.0,
    0
  );
  batch.pushSegment(
    [flatR + 0.52, 0.52, porchZ],
    [flatR + 0.52, 0.52, porchZ + 0.48],
    PALETTE.lmSecondary,
    1.0,
    0
  );
  batch.pushSegment(
    [flatR - 0.15, -0.56, porchZ + 0.48],
    [flatR + 0.52, -0.52, porchZ + 0.48],
    PALETTE.lmSecondary,
    1.0,
    0
  );
  batch.pushSegment(
    [flatR - 0.15, 0.56, porchZ + 0.48],
    [flatR + 0.52, 0.52, porchZ + 0.48],
    PALETTE.lmSecondary,
    1.0,
    0
  );

  // 4. Cold TRW LMDE descent nozzle bell underneath + Landing Radar antenna
  const pivot = LM_GEOMETRY_CONSTANTS.nozzleGimbalPivotBodyM;
  const nozzleLen = LM_GEOMETRY_CONSTANTS.nozzleLengthM;
  pushWireFrustumZ(batch, {
    cx: pivot[0],
    cy: pivot[1],
    zBottom: pivot[2] - nozzleLen,
    zTop: pivot[2],
    rBottom: LM_GEOMETRY_CONSTANTS.nozzleExitRadiusM,
    rTop: 0.24,
    ringSegments: 14,
    ribCount: 7,
    ringColor: PALETTE.lmNozzleCold,
    ringWidthPx: 1.4,
    ribColor: PALETTE.lmSecondary,
    ribWidthPx: 1.0,
  });

  // 5. Four deployed landing gear legs, boarding ladder on Leg 1, footpads & flattened contact probes
  const defaultLegs = createDefaultLmGeometryState().legs;
  const legsToDraw = state?.legs && state.legs.length === 4 ? state.legs : defaultLegs;

  for (const leg of legsToDraw) {
    const dirAngle = (leg.id - 1) * (Math.PI * 0.5);
    const rx = Math.cos(dirAngle);
    const ry = Math.sin(dirAngle);
    const tx = -ry;
    const ty = rx;

    const comp = clamp(leg.strutCompressionM, 0, 0.85);
    const outTopL: Vec3 = [rx * flatR + tx * 0.62, ry * flatR + ty * 0.62, zTop - 0.08];
    const outTopR: Vec3 = [rx * flatR - tx * 0.62, ry * flatR - ty * 0.62, zTop - 0.08];
    const outBotL: Vec3 = [rx * flatR + tx * 0.62, ry * flatR + ty * 0.62, zBot + 0.1];
    const outBotR: Vec3 = [rx * flatR - tx * 0.62, ry * flatR - ty * 0.62, zBot + 0.1];
    const upperHinge: Vec3 = [rx * (flatR + 0.68), ry * (flatR + 0.68), zTop - 0.1];
    const padCenter: Vec3 = [leg.footpadBodyM[0], leg.footpadBodyM[1], leg.footpadBodyM[2] + comp];
    const padJoint: Vec3 = [padCenter[0], padCenter[1], padCenter[2] + 0.14];

    batch.pushSegment(outTopL, upperHinge, PALETTE.lmSecondary, 1.2, 0);
    batch.pushSegment(outTopR, upperHinge, PALETTE.lmSecondary, 1.2, 0);
    batch.pushSegment(outBotL, upperHinge, PALETTE.lmDetail, 1.0, 0);
    batch.pushSegment(outBotR, upperHinge, PALETTE.lmDetail, 1.0, 0);

    const strutVec = vec3Sub(padJoint, upperHinge);
    const pistonStart = vec3Add(upperHinge, vec3Scale(strutVec, 0.54));
    batch.pushSegment(upperHinge, pistonStart, PALETTE.lmPrimary, 2.0, 0);
    batch.pushSegment(pistonStart, padJoint, PALETTE.lmFoilRib, 1.45, 0);

    const collar = vec3Add(upperHinge, vec3Scale(strutVec, 0.58));
    const lowerApex: Vec3 = [rx * (flatR + 0.62), ry * (flatR + 0.62), zBot + 0.02];
    batch.pushSegment(outBotL, lowerApex, PALETTE.lmSecondary, 1.1, 0);
    batch.pushSegment(outBotR, lowerApex, PALETTE.lmSecondary, 1.1, 0);
    batch.pushSegment(lowerApex, collar, PALETTE.lmPrimary, 1.3, 0);
    batch.pushSegment(outBotL, collar, PALETTE.lmSecondary, 1.05, 0);
    batch.pushSegment(outBotR, collar, PALETTE.lmSecondary, 1.05, 0);

    // Boarding ladder on Forward Leg 1 (+X)
    if (leg.id === 1) {
      const ladderOff = 0.24;
      const topL: Vec3 = [upperHinge[0] + 0.08, ladderOff, upperHinge[2] - 0.12];
      const topR: Vec3 = [upperHinge[0] + 0.08, -ladderOff, upperHinge[2] - 0.12];
      const botL: Vec3 = [pistonStart[0] + 0.1, ladderOff, pistonStart[2] - 0.16];
      const botR: Vec3 = [pistonStart[0] + 0.1, -ladderOff, pistonStart[2] - 0.16];
      batch.pushSegment(topL, botL, PALETTE.lmSecondary, 0.95, 0);
      batch.pushSegment(topR, botR, PALETTE.lmSecondary, 0.95, 0);
      for (let rung = 1; rung <= 6; rung++) {
        const f = rung / 7;
        batch.pushSegment(
          [topL[0] + (botL[0] - topL[0]) * f, ladderOff, topL[2] + (botL[2] - topL[2]) * f],
          [topR[0] + (botR[0] - topR[0]) * f, -ladderOff, topR[2] + (botR[2] - topR[2]) * f],
          PALETTE.lmDetail,
          0.85,
          0
        );
      }
    }

    // Circular dish footpad (0.94 m dia)
    const padRadius = 0.47;
    batch.pushCircle(padCenter, [1, 0, 0], [0, 1, 0], padRadius, 14, PALETTE.lmPrimary, 1.55, 0);
    batch.pushCircle(
      [padCenter[0], padCenter[1], padCenter[2] + 0.07],
      [1, 0, 0],
      [0, 1, 0],
      padRadius * 0.72,
      12,
      PALETTE.lmSecondary,
      1.0,
      0
    );
    for (let s = 0; s < 4; s++) {
      const sa = (s * Math.PI) / 2;
      batch.pushSegment(
        padJoint,
        [
          padCenter[0] + Math.cos(sa) * padRadius,
          padCenter[1] + Math.sin(sa) * padRadius,
          padCenter[2],
        ],
        PALETTE.lmSecondary,
        0.95,
        0
      );
    }

    // Resting bent lunar surface contact probe
    if (state?.showContactProbes !== false) {
      const probeRoot: Vec3 = [
        padCenter[0] + rx * 0.42,
        padCenter[1] + ry * 0.42,
        padCenter[2] + 0.04,
      ];
      const probeTip: Vec3 = [
        probeRoot[0] + rx * 0.38,
        probeRoot[1] + ry * 0.38,
        probeRoot[2] - 0.06,
      ];
      batch.pushSegment(probeRoot, probeTip, PALETTE.lmProbeIdle, 1.0, 0);
    }
  }
}

/**
 * Build the watertight Pass 1 solid depth-occluder mesh for ONLY the left-behind
 * LM-5 Eagle Descent Stage (static & cacheable on GPU, ZERO Ascent Stage).
 */
export function buildLmDescentStageOnlyOccluder(): SolidMeshData {
  const builder = new SolidMeshBuilder();
  const inset = 0.028;
  const octR = LM_GEOMETRY_CONSTANTS.descentFlatRadiusM - inset;
  const octBot = makeOctagonRing(octR, LM_GEOMETRY_CONSTANTS.descentBottomZM + inset);
  const octTop = makeOctagonRing(octR, LM_GEOMETRY_CONSTANTS.descentTopZM - inset);
  builder.addClosedPrism(octBot, octTop);
  return builder.build();
}

/**
 * Build both the static wireframe and watertight solid occluder for the
 * left-behind LM-5 Descent Stage resting on Tranquility Base.
 */
export function buildLmDescentStageOnlyGeometry(
  batch: LineSegmentBatch = new LineSegmentBatch(1024),
  occluder: SolidMeshBuilder = new SolidMeshBuilder()
): LmStageAssemblyGeometry {
  buildLmDescentStageOnlyWireframe(batch);
  const inset = 0.028;
  const octR = LM_GEOMETRY_CONSTANTS.descentFlatRadiusM - inset;
  const octBot = makeOctagonRing(octR, LM_GEOMETRY_CONSTANTS.descentBottomZM + inset);
  const octTop = makeOctagonRing(octR, LM_GEOMETRY_CONSTANTS.descentTopZM - inset);
  occluder.addClosedPrism(octBot, octTop);
  return {
    wireframe: batch,
    occluder: occluder.build(),
  };
}

// Pre-allocated scratch buffers for ZERO per-frame heap allocations in `pushApsPlume` & `pushLmRcsPlumes`
const APS_PLUME_RING_FRACS = [0.08, 0.25, 0.48, 0.74, 1.0] as const;
const APS_PLUME_RIBS = 8;
const APS_PREV_RING: Vec3Mut[] = Array.from({ length: APS_PLUME_RIBS }, () => [0, 0, 0]);
const APS_CUR_RING: Vec3Mut[] = Array.from({ length: APS_PLUME_RIBS }, () => [0, 0, 0]);
const APS_NOZZLE_EXIT_REL: Vec3Mut = [0, 0, 0];
const APS_EXHAUST_DIR: Vec3Mut = [0, 0, -1];
const APS_U: Vec3Mut = [1, 0, 0];
const APS_V: Vec3Mut = [0, 1, 0];
const APS_CENTER: Vec3Mut = [0, 0, 0];
const APS_ROOT_PT: Vec3Mut = [0, 0, 0];
const APS_CORE_TIP: Vec3Mut = [0, 0, 0];
const APS_OUTER_COL: [number, number, number, number] = [0, 0, 0, 1];
const APS_CORE_COL: [number, number, number, number] = [0, 0, 0, 1];

const RCS_ROOT_REL: Vec3Mut = [0, 0, 0];
const RCS_EXHAUST_DIR: Vec3Mut = [0, 0, -1];
const RCS_U: Vec3Mut = [1, 0, 0];
const RCS_V: Vec3Mut = [0, 1, 0];
const RCS_TIP: Vec3Mut = [0, 0, 0];
const RCS_MID: Vec3Mut = [0, 0, 0];
const RCS_CONE_PT: Vec3Mut = [0, 0, 0];
const RCS_CORE_COL: [number, number, number, number] = [0, 0, 0, 1];
const RCS_OUTER_COL: [number, number, number, number] = [0, 0, 0, 1];

/** Zero-allocation helper: rotate `(vx, vy, vz)` by Hamilton quaternion `q` into `out`. */
function writeQuatRotated(q: Quat, vx: number, vy: number, vz: number, out: Vec3Mut): void {
  const w = q[0];
  const qx = q[1];
  const qy = q[2];
  const qz = q[3];
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  out[0] = vx + w * tx + (qy * tz - qz * ty);
  out[1] = vy + w * ty + (qz * tx - qx * tz);
  out[2] = vz + w * tz + (qx * ty - qy * tx);
}

/** Zero-allocation helper: write `bodyPointToCamRel` into `out` in float64. */
function writeBodyPointToCamRel(
  pt: Vec3,
  structOriginM: Vec3,
  attitude: Quat,
  cameraPosM: Vec3,
  out: Vec3Mut
): void {
  writeQuatRotated(attitude, pt[0], pt[1], pt[2], out);
  out[0] += structOriginM[0] - cameraPosM[0];
  out[1] += structOriginM[1] - cameraPosM[1];
  out[2] += structOriginM[2] - cameraPosM[2];
}

/** Zero-allocation helper: construct orthonormal basis `(outU, outV)` perpendicular to unit `dir`. */
function writePerpBasis(dir: Vec3Mut, outU: Vec3Mut, outV: Vec3Mut): void {
  const rx = Math.abs(dir[2]) < 0.85 ? 0 : 1;
  const ry = 0;
  const rz = Math.abs(dir[2]) < 0.85 ? 1 : 0;
  const ux = dir[1] * rz - dir[2] * ry;
  const uy = dir[2] * rx - dir[0] * rz;
  const uz = dir[0] * ry - dir[1] * rx;
  const uLen = Math.hypot(ux, uy, uz);
  if (uLen > 1e-12) {
    const inv = 1 / uLen;
    outU[0] = ux * inv;
    outU[1] = uy * inv;
    outU[2] = uz * inv;
  } else {
    outU[0] = 1;
    outU[1] = 0;
    outU[2] = 0;
  }
  outV[0] = dir[1] * outU[2] - dir[2] * outU[1];
  outV[1] = dir[2] * outU[0] - dir[0] * outU[2];
  outV[2] = dir[0] * outU[1] - dir[1] * outU[0];
}

/**
 * Push an authentic fixed `15.57 kN` RS-18 / LMAE hypergolic Aerozine-50 / N2O4
 * vacuum exhaust plume emerging along body `-Z` from `apsNozzleExitBodyM` into
 * `plumeBatch` (additive HDR bloom, camera-relative Float64-shifted coordinates,
 * ZERO per-frame heap allocations).
 */
export function pushApsPlume(
  plumeBatch: LineSegmentBatch,
  structOriginM: Vec3,
  attitude: Quat,
  cameraPosM: Vec3,
  intensity: number,
  nowMs: number
): void {
  const level = clamp(Number.isFinite(intensity) ? intensity : 0, 0, 1);
  if (level <= 0.01) {
    return;
  }

  const timeSec = nowMs * 0.001;
  writeBodyPointToCamRel(
    LM_GEOMETRY_CONSTANTS.apsNozzleExitBodyM,
    structOriginM,
    attitude,
    cameraPosM,
    APS_NOZZLE_EXIT_REL
  );
  writeQuatRotated(attitude, 0, 0, -1, APS_EXHAUST_DIR);
  const dirLen = Math.hypot(APS_EXHAUST_DIR[0], APS_EXHAUST_DIR[1], APS_EXHAUST_DIR[2]);
  if (dirLen > 1e-12) {
    const inv = 1 / dirLen;
    APS_EXHAUST_DIR[0] *= inv;
    APS_EXHAUST_DIR[1] *= inv;
    APS_EXHAUST_DIR[2] *= inv;
  } else {
    APS_EXHAUST_DIR[0] = 0;
    APS_EXHAUST_DIR[1] = 0;
    APS_EXHAUST_DIR[2] = -1;
  }
  writePerpBasis(APS_EXHAUST_DIR, APS_U, APS_V);

  // Scaled cleanly for 15.57 kN (3,500 lbf) vacuum hypergolic bell plume
  const pulse = 1 + 0.045 * Math.sin(timeSec * 44) + 0.025 * Math.cos(timeSec * 69);
  const maxLen = (2.1 + 6.4 * level) * pulse;
  const exitR = LM_GEOMETRY_CONSTANTS.apsNozzleExitRadiusM * 0.94;

  for (let rIdx = 0; rIdx < APS_PLUME_RING_FRACS.length; rIdx++) {
    const f = APS_PLUME_RING_FRACS[rIdx];
    const dist = f * maxLen;
    APS_CENTER[0] = APS_NOZZLE_EXIT_REL[0] + APS_EXHAUST_DIR[0] * dist;
    APS_CENTER[1] = APS_NOZZLE_EXIT_REL[1] + APS_EXHAUST_DIR[1] * dist;
    APS_CENTER[2] = APS_NOZZLE_EXIT_REL[2] + APS_EXHAUST_DIR[2] * dist;

    const outerR = exitR * (1 + 1.85 * Math.pow(f, 0.88));
    const alphaOuter = clamp((1 - f * 0.74) * (0.45 + 0.55 * level), 0.1, 0.96);
    const outerSrc = rIdx <= 1 ? PALETTE.spsPlumeInner : PALETTE.spsPlumeOuter;
    APS_OUTER_COL[0] = outerSrc[0];
    APS_OUTER_COL[1] = outerSrc[1];
    APS_OUTER_COL[2] = outerSrc[2];
    APS_OUTER_COL[3] = alphaOuter;
    const glowOuter = (1 - f * 0.45) * (0.6 + 0.4 * level);

    plumeBatch.pushCircle(
      APS_CENTER,
      APS_U,
      APS_V,
      outerR,
      16,
      APS_OUTER_COL,
      1.7 - f * 0.45,
      glowOuter
    );

    if (f <= 0.76) {
      const machWave = 0.72 + 0.28 * Math.abs(Math.sin(f * Math.PI * 2.8 - timeSec * 15));
      const coreR = exitR * (0.62 - 0.42 * f) * machWave;
      APS_CORE_COL[0] = PALETTE.dpsPlumeCore[0];
      APS_CORE_COL[1] = PALETTE.dpsPlumeCore[1];
      APS_CORE_COL[2] = PALETTE.dpsPlumeCore[2];
      APS_CORE_COL[3] = clamp(1 - f * 0.82, 0.22, 0.98);
      plumeBatch.pushCircle(
        APS_CENTER,
        APS_U,
        APS_V,
        Math.max(0.05, coreR),
        12,
        APS_CORE_COL,
        1.85,
        1.0
      );
    }

    for (let k = 0; k < APS_PLUME_RIBS; k++) {
      const ang = (k / APS_PLUME_RIBS) * Math.PI * 2 + timeSec * 0.42;
      const c = Math.cos(ang) * outerR;
      const s = Math.sin(ang) * outerR;
      const dst = APS_CUR_RING[k];
      dst[0] = APS_CENTER[0] + APS_U[0] * c + APS_V[0] * s;
      dst[1] = APS_CENTER[1] + APS_U[1] * c + APS_V[1] * s;
      dst[2] = APS_CENTER[2] + APS_U[2] * c + APS_V[2] * s;
    }

    if (rIdx === 0) {
      for (let k = 0; k < APS_PLUME_RIBS; k++) {
        const ang = (k / APS_PLUME_RIBS) * Math.PI * 2 + timeSec * 0.42;
        const c = Math.cos(ang) * exitR;
        const s = Math.sin(ang) * exitR;
        APS_ROOT_PT[0] = APS_NOZZLE_EXIT_REL[0] + APS_U[0] * c + APS_V[0] * s;
        APS_ROOT_PT[1] = APS_NOZZLE_EXIT_REL[1] + APS_U[1] * c + APS_V[1] * s;
        APS_ROOT_PT[2] = APS_NOZZLE_EXIT_REL[2] + APS_U[2] * c + APS_V[2] * s;
        plumeBatch.pushSegment(APS_ROOT_PT, APS_CUR_RING[k], APS_OUTER_COL, 1.35, glowOuter);
      }
    } else {
      for (let k = 0; k < APS_PLUME_RIBS; k++) {
        plumeBatch.pushSegment(
          APS_PREV_RING[k],
          APS_CUR_RING[k],
          APS_OUTER_COL,
          1.15,
          glowOuter * 0.85
        );
      }
    }

    for (let k = 0; k < APS_PLUME_RIBS; k++) {
      const src = APS_CUR_RING[k];
      const dst = APS_PREV_RING[k];
      dst[0] = src[0];
      dst[1] = src[1];
      dst[2] = src[2];
    }
  }

  const coreLen = maxLen * 0.72;
  APS_CORE_TIP[0] = APS_NOZZLE_EXIT_REL[0] + APS_EXHAUST_DIR[0] * coreLen;
  APS_CORE_TIP[1] = APS_NOZZLE_EXIT_REL[1] + APS_EXHAUST_DIR[1] * coreLen;
  APS_CORE_TIP[2] = APS_NOZZLE_EXIT_REL[2] + APS_EXHAUST_DIR[2] * coreLen;
  plumeBatch.pushSegment(APS_NOZZLE_EXIT_REL, APS_CORE_TIP, PALETTE.dpsPlumeCore, 2.3, 1.0);
}

/**
 * Push live firing plumes for the 16 LM-5 Eagle Marquardt R-4D RCS jets into
 * `plumeBatch` in camera-relative coordinates (shared by Descent & Ascent stages,
 * ZERO per-frame heap allocations).
 */
export function pushLmRcsPlumes(
  plumeBatch: LineSegmentBatch,
  rcsJets: readonly RcsJetState[],
  structOriginM: Vec3,
  attitude: Quat,
  cameraPosM: Vec3,
  nowMs: number
): void {
  const timeSec = nowMs * 0.001;
  for (let i = 0; i < rcsJets.length; i++) {
    const jet = rcsJets[i];
    const intensity = jet.firing ? Math.max(0.75, jet.dutyCycle) : jet.dutyCycle;
    if (intensity <= 0.03) {
      continue;
    }
    writeBodyPointToCamRel(jet.positionBodyM, structOriginM, attitude, cameraPosM, RCS_ROOT_REL);
    writeQuatRotated(
      attitude,
      -jet.forceDirBody[0],
      -jet.forceDirBody[1],
      -jet.forceDirBody[2],
      RCS_EXHAUST_DIR
    );
    const dirLen = Math.hypot(RCS_EXHAUST_DIR[0], RCS_EXHAUST_DIR[1], RCS_EXHAUST_DIR[2]);
    if (dirLen > 1e-12) {
      const inv = 1 / dirLen;
      RCS_EXHAUST_DIR[0] *= inv;
      RCS_EXHAUST_DIR[1] *= inv;
      RCS_EXHAUST_DIR[2] *= inv;
    } else {
      continue;
    }

    const jitter = 0.9 + 0.14 * Math.sin(timeSec * 68 + jet.quad * 1.7);
    const len = (1.1 + 1.85 * intensity) * jitter;
    RCS_TIP[0] = RCS_ROOT_REL[0] + RCS_EXHAUST_DIR[0] * len;
    RCS_TIP[1] = RCS_ROOT_REL[1] + RCS_EXHAUST_DIR[1] * len;
    RCS_TIP[2] = RCS_ROOT_REL[2] + RCS_EXHAUST_DIR[2] * len;

    RCS_CORE_COL[0] = PALETTE.rcsPlumeCore[0];
    RCS_CORE_COL[1] = PALETTE.rcsPlumeCore[1];
    RCS_CORE_COL[2] = PALETTE.rcsPlumeCore[2];
    RCS_CORE_COL[3] = clamp(intensity * 1.1, 0.25, 1);
    plumeBatch.pushSegment(RCS_ROOT_REL, RCS_TIP, RCS_CORE_COL, 2.1, 0.95 * intensity);

    writePerpBasis(RCS_EXHAUST_DIR, RCS_U, RCS_V);
    const midLen = len * 0.68;
    RCS_MID[0] = RCS_ROOT_REL[0] + RCS_EXHAUST_DIR[0] * midLen;
    RCS_MID[1] = RCS_ROOT_REL[1] + RCS_EXHAUST_DIR[1] * midLen;
    RCS_MID[2] = RCS_ROOT_REL[2] + RCS_EXHAUST_DIR[2] * midLen;

    const coneR = 0.22 * (0.6 + 0.5 * intensity);
    RCS_OUTER_COL[0] = PALETTE.rcsPlumeOuter[0];
    RCS_OUTER_COL[1] = PALETTE.rcsPlumeOuter[1];
    RCS_OUTER_COL[2] = PALETTE.rcsPlumeOuter[2];
    RCS_OUTER_COL[3] = clamp(intensity * 0.85, 0.2, 0.9);
    const coneGlow = 0.75 * intensity;

    // 4 cardinal cone rays (+U, -U, +V, -V) using a single pre-allocated scratch Vec3Mut
    RCS_CONE_PT[0] = RCS_MID[0] + RCS_U[0] * coneR;
    RCS_CONE_PT[1] = RCS_MID[1] + RCS_U[1] * coneR;
    RCS_CONE_PT[2] = RCS_MID[2] + RCS_U[2] * coneR;
    plumeBatch.pushSegment(RCS_ROOT_REL, RCS_CONE_PT, RCS_OUTER_COL, 1.15, coneGlow);

    RCS_CONE_PT[0] = RCS_MID[0] - RCS_U[0] * coneR;
    RCS_CONE_PT[1] = RCS_MID[1] - RCS_U[1] * coneR;
    RCS_CONE_PT[2] = RCS_MID[2] - RCS_U[2] * coneR;
    plumeBatch.pushSegment(RCS_ROOT_REL, RCS_CONE_PT, RCS_OUTER_COL, 1.15, coneGlow);

    RCS_CONE_PT[0] = RCS_MID[0] + RCS_V[0] * coneR;
    RCS_CONE_PT[1] = RCS_MID[1] + RCS_V[1] * coneR;
    RCS_CONE_PT[2] = RCS_MID[2] + RCS_V[2] * coneR;
    plumeBatch.pushSegment(RCS_ROOT_REL, RCS_CONE_PT, RCS_OUTER_COL, 1.15, coneGlow);

    RCS_CONE_PT[0] = RCS_MID[0] - RCS_V[0] * coneR;
    RCS_CONE_PT[1] = RCS_MID[1] - RCS_V[1] * coneR;
    RCS_CONE_PT[2] = RCS_MID[2] - RCS_V[2] * coneR;
    plumeBatch.pushSegment(RCS_ROOT_REL, RCS_CONE_PT, RCS_OUTER_COL, 1.15, coneGlow);

    plumeBatch.pushCircle(RCS_MID, RCS_U, RCS_V, coneR, 8, RCS_OUTER_COL, 1.0, 0.65 * intensity);
  }
}

/**
 * Build the watertight solid depth-occluder triangle mesh for the LM Descent &
 * Ascent hulls (inset ~2.5 cm from wireframe surfaces to prevent z-fighting).
 *
 * Used strictly in Pass 1 (matte-void `#05070b` depth pre-pass) to drive
 * Chimera hidden-line + 14%-alpha X-Ray back-edge occlusion. NEVER drawn as wireframes.
 */
export function buildLmOccluderMesh(): SolidMeshData {
  const builder = new SolidMeshBuilder();
  const inset = 0.028;

  // 1. Descent stage octagonal hull
  const octR = LM_GEOMETRY_CONSTANTS.descentFlatRadiusM - inset;
  const octBot = makeOctagonRing(octR, LM_GEOMETRY_CONSTANTS.descentBottomZM + inset);
  const octTop = makeOctagonRing(octR, LM_GEOMETRY_CONSTANTS.descentTopZM - inset);
  builder.addClosedPrism(octBot, octTop);

  // 2. Ascent stage hulls (without protruding APS bell, which sits tucked above Descent deck)
  appendLmAscentOccluder(builder, false);

  return builder.build();
}
