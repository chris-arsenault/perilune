/**
 * Dynamic articulated Kennedy Space Center Launch Complex 39A (July 16, 1969)
 * launch hardware in "Chimera" super-HD wireframe:
 *   - 4x Saturn V Hold-Down Arms (3.35 m tall) with locking jaws, linkage struts
 *     & hinged blast shield covers that kick back cleanly at T+0 clamp release
 *   - 3x Tail Service Masts (9.10 m tall) on the West blast-pit edge with
 *     retracting S-IC umbilical carrier booms & fall-back blast hoods
 *   - 9x Launch Umbilical Tower (LUT) Swing Arms + Apollo Crew Access White Room
 *     (Arm #9 at Z = 97.5 m) hinging smoothly back against the LUT on liftoff
 *   - Pre-ignition / liftoff 300,000 gpm water-deluge blast-pit spray ring
 *
 * Frame: `EARTH_KSC_ENU` (`+X` East, `+Y` North, `+Z` Up, origin `[0, 0, 0]` at
 * Mobile Launcher top deck `padDeckZ = 0.0 m`).
 *
 * Pure TypeScript with zero DOM, WebGL, or React dependencies.
 */

import { SATURN_V_GEOMETRY, type ObservatorySnapshot, type Vec3 } from "../../contracts";
import { LineSegmentBatch } from "../lineBuffer";
import { clamp, lmStructuralOriginEnu } from "../math";
import { PALETTE, withAlpha } from "../palette";
import { pushWireBox } from "./primitives";

/** Live articulation state for all moving LC-39A clamps, TSMs & LUT swing arms. */
export interface KscArticulatedPadState {
  /** Hold-down arm kick-back fraction in `[0, 1]` (`0` = locked gripping S-IC, `1` = retracted + shielded). */
  readonly holdDownRetractFrac: number;
  /** Tail Service Mast umbilical boom retraction fraction in `[0, 1]`. */
  readonly tsmRetractFrac: number;
  /** LUT umbilical swing arm #1..#8 swing-back fraction in `[0, 1]`. */
  readonly swingArmRetractFrac: number;
  /** Crew Access Arm #9 (White Room) swing-back fraction in `[0, 1]` (retracted early before ignition). */
  readonly whiteRoomRetractFrac: number;
  /** Water deluge spray ring activation intensity in `[0, 1]` (ramps up on F-1 ignition, fades as rocket clears tower). */
  readonly delugeIntensity: number;
  /** Thermal glow intensity on hold-down hoods & TSMs from F-1 proximity in `[0, 1]`. */
  readonly blastHeatFrac: number;
  /** Animation clock in seconds (for deluge shimmer & umbilical flutter). */
  readonly timeSec: number;
}

/** Exact Apollo 11 SA-506 LUT swing arm stations (m above Mobile Launcher deck `Z = 0`). */
export interface LutSwingArmSpec {
  readonly index: number;
  readonly z: number;
  readonly tipX: number;
  /** Swing direction when retracting toward LUT: `+1` swings North (+Y), `-1` swings South (-Y). */
  readonly swingSign: 1 | -1;
  readonly isWhiteRoom?: boolean;
}

export const APOLLO11_LUT_SWING_ARMS: readonly LutSwingArmSpec[] = [
  { index: 1, z: 14.0, tipX: -5.3, swingSign: -1 },
  { index: 2, z: 24.0, tipX: -5.3, swingSign: 1 },
  { index: 3, z: 34.0, tipX: -5.3, swingSign: -1 },
  { index: 4, z: 44.5, tipX: -5.3, swingSign: 1 }, // S-IC / S-II interstage
  { index: 5, z: 56.0, tipX: -5.3, swingSign: -1 }, // S-II mid
  { index: 6, z: 68.0, tipX: -5.1, swingSign: 1 }, // S-II / S-IVB interstage
  { index: 7, z: 78.0, tipX: -3.55, swingSign: -1 }, // S-IVB tank
  { index: 8, z: 85.2, tipX: -3.45, swingSign: 1 }, // Instrument Unit umbilical
  { index: 9, z: 97.5, tipX: -2.15, swingSign: 1, isWhiteRoom: true }, // Apollo Crew Access White Room
];

/** Default pre-launch quiescent pad state (arms mated, clamps locked, deluge off). */
export function createDefaultKscArticulatedPadState(): KscArticulatedPadState {
  return {
    holdDownRetractFrac: 0,
    tsmRetractFrac: 0,
    swingArmRetractFrac: 0,
    whiteRoomRetractFrac: 0.16,
    delugeIntensity: 0,
    blastHeatFrac: 0,
    timeSec: 0,
  };
}

/** Smooth cubic ease-out helper in `[0, 1]`. */
function easeOutCubic(t: number): number {
  const c = clamp(t, 0, 1);
  const inv = 1 - c;
  return 1 - inv * inv * inv;
}

/** Smooth Hermite step in `[0, 1]`. */
function smoothstep(edge0: number, edge1: number, x: number): number {
  const t = clamp((x - edge0) / Math.max(1e-6, edge1 - edge0), 0, 1);
  return t * t * (3 - 2 * t);
}

/**
 * Derive deterministic, smooth LC-39A clamp, TSM, swing-arm & deluge kinematics directly
 * from the current `ObservatorySnapshot` (works identically at 1x, high time-warp, and
 * jump-in checkpoints).
 */
export function computeKscArticulatedPadState(
  snapshot: ObservatorySnapshot | null,
  nowMs: number
): KscArticulatedPadState {
  const timeSec = nowMs * 0.001;
  if (!snapshot || !snapshot.launch) {
    return {
      ...createDefaultKscArticulatedPadState(),
      timeSec,
    };
  }

  const launch = snapshot.launch;
  const structPos = lmStructuralOriginEnu(
    snapshot.vehicle.positionEnuM,
    snapshot.vehicle.attitude,
    snapshot.vehicle.mass.cgBodyM
  );
  const baseAltM = Math.max(0, structPos[2]);
  const f1ThrustFrac =
    launch.activeStage === 1 ? clamp(launch.engineThrustN / 33_850_000, 0, 1) : 0;

  // Once Saturn V is well clear of the pad or past Stage 1, all clamps & arms sit fully parked
  if (launch.activeStage > 1 || baseAltM > 140) {
    return {
      holdDownRetractFrac: 1,
      tsmRetractFrac: 1,
      swingArmRetractFrac: 1,
      whiteRoomRetractFrac: 1,
      delugeIntensity: 0,
      blastHeatFrac: 0,
      timeSec,
    };
  }

  // White Room Crew Access Arm #9: parked at 16% standby during terminal count, swings fully
  // back as F-1 ignition begins and clamps release.
  let whiteRoomRetractFrac = 0.16;
  if (launch.holdDownReleased) {
    whiteRoomRetractFrac = clamp(0.45 + 0.55 * easeOutCubic(baseAltM / 12), 0, 1);
  } else if (f1ThrustFrac > 0.01) {
    whiteRoomRetractFrac = clamp(0.16 + 0.29 * smoothstep(0.01, 0.9, f1ThrustFrac), 0, 1);
  } else if (snapshot.vehicle.getSec < 0) {
    // Smooth standby retraction motion during the final T-16 s -> T-8 s countdown window
    const cdFrac = smoothstep(-16, -6, snapshot.vehicle.getSec);
    whiteRoomRetractFrac = 0.04 + 0.18 * cdFrac;
  }

  // Hold-down clamps snap open cleanly the instant holdDownReleased flips & vehicle rises first 1.2 m
  const holdDownRetractFrac = launch.holdDownReleased
    ? clamp(0.28 + 0.72 * easeOutCubic(baseAltM / 1.4), 0, 1)
    : 0;

  // 3x Tail Service Masts detach umbilical booms & swing back into armored hoods over 0 -> 4.5 m rise
  const tsmRetractFrac = launch.holdDownReleased
    ? clamp(0.12 + 0.88 * easeOutCubic(baseAltM / 4.5), 0, 1)
    : 0;

  // 8x LUT Umbilical Swing Arms hinge away smoothly as Saturn V climbs 0 -> 28 m
  const swingArmRetractFrac = launch.holdDownReleased
    ? clamp(0.06 + 0.94 * easeOutCubic(baseAltM / 28.0), 0, 1)
    : 0;

  // Deluge sound-suppression water spray activates on F-1 ignition (or T-4 s pre-wet) and fades past 95 m
  const preWet =
    !launch.holdDownReleased && snapshot.vehicle.getSec > -4.5
      ? smoothstep(-4.5, -1.5, snapshot.vehicle.getSec) * 0.45
      : 0;
  const altFade = clamp(1 - baseAltM / 95, 0, 1);
  const delugeIntensity = clamp(Math.max(preWet, f1ThrustFrac * altFade), 0, 1);

  // Blast heat glow on hold-down hoods & TSMs while F-1 bells are within 35 m of the ML deck
  const blastHeatFrac = clamp(f1ThrustFrac * (1 - baseAltM / 38), 0, 1);

  return {
    holdDownRetractFrac,
    tsmRetractFrac,
    swingArmRetractFrac,
    whiteRoomRetractFrac,
    delugeIntensity,
    blastHeatFrac,
    timeSec,
  };
}

/** LUT outer half-width at elevation `zM` above pad deck (matches `kscPadGeometry.ts`). */
function lutHalfWidthAt(zM: number): number {
  const t = clamp((zM - 84) / 36, 0, 1);
  return 6.0 - 1.1 * t;
}

/** Rotate a 2D offset `(dx, dy)` about Z by `angleRad`. */
function rotateXY(dx: number, dy: number, angleRad: number): [number, number] {
  const c = Math.cos(angleRad);
  const s = Math.sin(angleRad);
  return [dx * c - dy * s, dx * s + dy * c];
}

/**
 * Emit all dynamic articulated LC-39A hardware (4x 3.35 m hold-down arms, 3x 9.10 m
 * Tail Service Masts, 9x LUT swing arms + White Room, and ML blast-pit water deluge spray)
 * into `batch` in `EARTH_KSC_ENU` frame.
 */
export function buildKscArticulatedClamps(
  batch: LineSegmentBatch,
  state: KscArticulatedPadState
): void {
  const pad = SATURN_V_GEOMETRY.pad;
  const zDeck = pad.padDeckZ; // 0.0 m
  const armH = pad.holdDownArmHeightM; // 3.35 m
  const holeHalf = pad.exhaustOpeningM * 0.5; // 6.86 m
  const [lutX, lutY] = pad.lutOffsetEnuM;

  // =========================================================================
  // 1. 4x SATURN V HOLD-DOWN ARMS (3.35 m TALL, 45/135/225/315 DEG)
  // =========================================================================
  const holdAngles = [Math.PI * 0.25, Math.PI * 0.75, Math.PI * 1.25, Math.PI * 1.75];
  const kickAngleRad = state.holdDownRetractFrac * 0.56; // 0 -> ~32 deg outward kick-back
  const cosK = Math.cos(kickAngleRad);
  const sinK = Math.sin(kickAngleRad);
  const armCol =
    state.blastHeatFrac > 0.1
      ? ([
          PALETTE.kscLutAmber[0],
          PALETTE.kscLutAmber[1] * (1 - 0.18 * state.blastHeatFrac),
          PALETTE.kscLutAmber[2] * (1 - 0.45 * state.blastHeatFrac),
          PALETTE.kscLutAmber[3],
        ] as const)
      : PALETTE.kscLutAmber;
  const armGlow = 0.2 + 0.45 * state.blastHeatFrac;

  for (const a of holdAngles) {
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    // Tangent unit vector perpendicular to radial direction
    const tx = -sa;
    const ty = ca;
    const halfW = 0.62;

    // Helper mapping (radialR, tangentT, zAboveDeck) -> ENU point
    const pt = (r: number, t: number, z: number): Vec3 => [
      ca * r + tx * t,
      sa * r + ty * t,
      zDeck + z,
    ];

    // Fixed forged-steel support base bolted to ML deck around blast pit rim (r = 6.9..9.1 m)
    const bInnerL = pt(6.95, -halfW, 0);
    const bInnerR = pt(6.95, halfW, 0);
    const bOuterL = pt(9.05, -halfW * 1.2, 0);
    const bOuterR = pt(9.05, halfW * 1.2, 0);
    const pInnerL = pt(7.25, -halfW * 0.85, 1.85);
    const pInnerR = pt(7.25, halfW * 0.85, 1.85);
    const pOuterL = pt(8.65, -halfW, 1.65);
    const pOuterR = pt(8.65, halfW, 1.65);

    batch.pushPolyline(
      [bInnerL, bOuterL, bOuterR, bInnerR],
      PALETTE.kscMobileLauncher,
      1.35,
      0,
      true
    );
    batch.pushPolyline(
      [pInnerL, pOuterL, pOuterR, pInnerR],
      PALETTE.kscMobileLauncher,
      1.25,
      0,
      true
    );
    batch.pushSegment(bInnerL, pInnerL, PALETTE.kscMobileLauncher, 1.3);
    batch.pushSegment(bInnerR, pInnerR, PALETTE.kscMobileLauncher, 1.3);
    batch.pushSegment(bOuterL, pOuterL, PALETTE.kscMobileLauncher, 1.25);
    batch.pushSegment(bOuterR, pOuterR, PALETTE.kscMobileLauncher, 1.25);

    // Articulated upper forged-steel clamp arm pivoting outward around (rPivot = 7.45 m, zPivot = 1.65 m)
    const rPivot = 7.45;
    const zPivot = 1.65;
    const rotArm = (rLocal: number, zLocal: number, t: number): Vec3 => {
      // Local coordinates relative to pivot: dr positive outward, dz positive upward
      const dr = rLocal - rPivot;
      const dz = zLocal - zPivot;
      // Kick outward: top of arm (dz > 0) rotates outward (+dr), inner tip (dr < 0) lifts (+dz)
      const rr = rPivot + dr * cosK + dz * sinK;
      const zz = zPivot - dr * sinK + dz * cosK;
      return pt(rr, t, zz);
    };

    const jHalfW = 0.44;
    const pivotL = rotArm(rPivot, zPivot, -jHalfW);
    const pivotR = rotArm(rPivot, zPivot, jHalfW);
    const kneeL = rotArm(6.9, armH, -jHalfW);
    const kneeR = rotArm(6.9, armH, jHalfW);
    const jawTopL = rotArm(5.08, armH, -jHalfW * 0.72);
    const jawTopR = rotArm(5.08, armH, jHalfW * 0.72);
    const jawGripL = rotArm(5.05, armH - 0.42, -jHalfW * 0.72);
    const jawGripR = rotArm(5.05, armH - 0.42, jHalfW * 0.72);
    const linkRear = rotArm(8.45, 2.35, 0);

    // Primary dual-beam clamp jaw reaching inward to grip S-IC base skirt (R = 5.03 m, Z = 3.35 m)
    batch.pushPolyline([pivotL, kneeL, jawTopL, jawGripL], armCol, 1.75, armGlow, false);
    batch.pushPolyline([pivotR, kneeR, jawTopR, jawGripR], armCol, 1.75, armGlow, false);
    batch.pushSegment(kneeL, kneeR, armCol, 1.5, armGlow);
    batch.pushSegment(jawTopL, jawTopR, armCol, 1.65, armGlow);
    batch.pushSegment(jawGripL, jawGripR, armCol, 1.45, armGlow);
    // Pneumatic release linkage cylinder & rear wedge toggle
    batch.pushSegment(pt(8.65, 0, 0.35), linkRear, PALETTE.kscMobileLauncher, 1.25);
    batch.pushSegment(linkRear, rotArm(6.9, armH, 0), armCol, 1.25, armGlow * 0.6);

    // Hinged blast-shield protective hood flipping closed over clamp mechanism on liftoff
    const hoodClose = state.holdDownRetractFrac;
    const hoodFrontZ = 0.85 + 1.95 * (1 - 0.45 * hoodClose);
    const hoodFrontR = 7.15 - 0.55 * hoodClose;
    const hoodL0 = pt(8.85, -halfW, 1.75);
    const hoodR0 = pt(8.85, halfW, 1.75);
    const hoodL1 = pt(hoodFrontR, -halfW * 0.9, hoodFrontZ);
    const hoodR1 = pt(hoodFrontR, halfW * 0.9, hoodFrontZ);
    batch.pushPolyline([hoodL0, hoodL1, hoodR1, hoodR0], PALETTE.kscPedestal, 1.1, 0, false);
  }

  // =========================================================================
  // 2. 3x TAIL SERVICE MASTS (TSMs, 9.10 m TALL ON WEST EDGE OF BLAST PIT)
  // =========================================================================
  const tsmH = 9.1;
  const tsmRetractRad = state.tsmRetractFrac * 1.12; // swings upward & back into armored mast
  const cosT = Math.cos(tsmRetractRad);
  const sinT = Math.sin(tsmRetractRad);

  for (const ty of [-4.6, 0, 4.6]) {
    // Tapered armored steel blast-hood mast (base wider than top cap)
    const xBack = -11.1;
    const xFrontBot = -8.15;
    const xFrontTop = -8.85;
    const hwBot = 0.95;
    const hwTop = 0.72;

    const baseRing: Vec3[] = [
      [xBack, ty - hwBot, zDeck],
      [xFrontBot, ty - hwBot, zDeck],
      [xFrontBot, ty + hwBot, zDeck],
      [xBack, ty + hwBot, zDeck],
    ];
    const topRing: Vec3[] = [
      [xBack + 0.35, ty - hwTop, zDeck + tsmH],
      [xFrontTop, ty - hwTop, zDeck + tsmH],
      [xFrontTop, ty + hwTop, zDeck + tsmH],
      [xBack + 0.35, ty + hwTop, zDeck + tsmH],
    ];
    batch.pushPolyline(baseRing, PALETTE.kscMobileLauncher, 1.35, 0, true);
    batch.pushPolyline(topRing, PALETTE.kscMobileLauncher, 1.3, 0, true);
    for (let i = 0; i < 4; i++) {
      batch.pushSegment(baseRing[i], topRing[i], PALETTE.kscMobileLauncher, 1.25);
    }
    // Mid-height stiffening collar
    const zMid = zDeck + tsmH * 0.5;
    const xFrontMid = 0.5 * (xFrontBot + xFrontTop);
    const hwMid = 0.5 * (hwBot + hwTop);
    batch.pushPolyline(
      [
        [xBack + 0.18, ty - hwMid, zMid],
        [xFrontMid, ty - hwMid, zMid],
        [xFrontMid, ty + hwMid, zMid],
        [xBack + 0.18, ty + hwMid, zMid],
      ],
      withAlpha(PALETTE.kscMobileLauncher, 0.72),
      0.95,
      0,
      true
    );

    // Articulated umbilical carrier boom pivoting around (xPivot = -8.45, zPivot = 3.2 m)
    const xPiv = -8.45;
    const zPiv = zDeck + 3.2;
    const boomDx = 3.35; // reaches from -8.45 -> -5.10 m (S-IC aft skirt!)
    const boomDz = 1.45; // reaches up to Z = 4.65 m
    // Rotating upward/westward back into the mast hood
    const tipX = xPiv + boomDx * cosT - boomDz * sinT;
    const tipZ = zPiv + boomDx * sinT + boomDz * cosT;
    const elbowX = xPiv + boomDx * 0.52 * cosT - (boomDz * 0.52 + 0.45) * sinT;
    const elbowZ = zPiv + boomDx * 0.52 * sinT + (boomDz * 0.52 + 0.45) * cosT;

    batch.pushPolyline(
      [
        [xPiv, ty - 0.34, zPiv],
        [elbowX, ty - 0.28, elbowZ],
        [tipX, ty - 0.22, tipZ],
      ],
      armCol,
      1.4,
      armGlow * 0.7,
      false
    );
    batch.pushPolyline(
      [
        [xPiv, ty + 0.34, zPiv],
        [elbowX, ty + 0.28, elbowZ],
        [tipX, ty + 0.22, tipZ],
      ],
      armCol,
      1.4,
      armGlow * 0.7,
      false
    );
    // Umbilical quick-disconnect plate at boom tip
    batch.pushSegment(
      [tipX, ty - 0.32, tipZ - 0.25],
      [tipX, ty + 0.32, tipZ - 0.25],
      armCol,
      1.45,
      armGlow
    );
    batch.pushSegment(
      [tipX, ty - 0.32, tipZ + 0.25],
      [tipX, ty + 0.32, tipZ + 0.25],
      armCol,
      1.45,
      armGlow
    );
  }

  // =========================================================================
  // 3. 9x LUT UMBILICAL / SERVICE SWING ARMS + APOLLO WHITE ROOM (ARM #9)
  // =========================================================================
  for (const arm of APOLLO11_LUT_SWING_ARMS) {
    const hw = lutHalfWidthAt(arm.z);
    const hingeX = lutX + hw;
    // Alternate North/South hinge pin on LUT East column corners
    const hingeY = lutY + arm.swingSign * (arm.isWhiteRoom ? 2.6 : 1.8);
    const armLen = arm.tipX - hingeX; // positive length reaching East toward Saturn V

    // Stagger lower arms slightly faster than upper arms for authentic wave retraction
    const stagger = arm.isWhiteRoom ? 0 : (arm.index - 1) * 0.04;
    const rawFrac = arm.isWhiteRoom
      ? state.whiteRoomRetractFrac
      : clamp((state.swingArmRetractFrac - stagger) / Math.max(0.25, 1 - stagger), 0, 1);
    const swingAngleRad = arm.swingSign * rawFrac * 1.32; // swings up to ~75 deg back against LUT

    const armColCurr = arm.isWhiteRoom ? PALETTE.kscWhiteRoom : PALETTE.kscLutAmber;
    const glow = arm.isWhiteRoom ? 0.36 : 0.12 + 0.12 * state.blastHeatFrac;
    const armW = arm.isWhiteRoom ? 1.55 : 1.25;
    const halfY = arm.isWhiteRoom ? 1.15 : 0.68;
    const hZ = arm.isWhiteRoom ? 2.45 : 1.32;

    // Local point along arm: `u` in [0, armLen] from hinge, `v` lateral offset, `dz` above arm.z
    // When swingAngleRad = 0, u points +X (East), offset so arm center meets lutY at rocket!
    const yAimOffset = lutY - hingeY;
    const armPt = (u: number, v: number, dz: number): Vec3 => {
      // Smoothly bring arm centerline from hingeY to lutY at u = armLen
      const frac = armLen > 1e-3 ? u / armLen : 0;
      const localX = u;
      const localY = v + yAimOffset * frac;
      const [rx, ry] = rotateXY(localX, localY, swingAngleRad);
      return [hingeX + rx, hingeY + ry, arm.z + dz];
    };

    // 4 primary longitudinal truss chords (lower-L, lower-R, upper-L, upper-R)
    const p00 = armPt(0, -halfY, 0);
    const p10 = armPt(armLen, -halfY, 0);
    const p01 = armPt(0, halfY, 0);
    const p11 = armPt(armLen, halfY, 0);
    const q00 = armPt(0, -halfY, hZ);
    const q10 = armPt(armLen, -halfY, hZ);
    const q01 = armPt(0, halfY, hZ);
    const q11 = armPt(armLen, halfY, hZ);

    batch.pushSegment(p00, p10, armColCurr, armW, glow);
    batch.pushSegment(p01, p11, armColCurr, armW, glow);
    batch.pushSegment(q00, q10, armColCurr, armW * 0.85, glow);
    batch.pushSegment(q01, q11, armColCurr, armW * 0.85, glow);

    // Truss bays along the swing arm (vertical frames + side diagonal bracing)
    const bays = arm.isWhiteRoom ? 4 : 3;
    for (let b = 0; b <= bays; b++) {
      const u = (armLen * b) / bays;
      const bl = armPt(u, -halfY, 0);
      const br = armPt(u, halfY, 0);
      const tl = armPt(u, -halfY, hZ);
      const tr = armPt(u, halfY, hZ);
      batch.pushPolyline([bl, br, tr, tl], armColCurr, armW * 0.78, glow * 0.7, true);
      if (b < bays) {
        const uNext = (armLen * (b + 1)) / bays;
        batch.pushSegment(bl, armPt(uNext, -halfY, hZ), withAlpha(armColCurr, 0.65), 0.82, 0);
        batch.pushSegment(br, armPt(uNext, halfY, hZ), withAlpha(armColCurr, 0.65), 0.82, 0);
      }
    }

    // Apollo White Room enclosed crew cabin riding at tip of Swing Arm #9
    if (arm.isWhiteRoom) {
      const wrStart = armLen - 3.6;
      const wrEnd = armLen + 0.15;
      const wrHy = 1.48;
      const wrBot = -0.15;
      const wrTop = 2.85;
      const b0 = armPt(wrStart, -wrHy, wrBot);
      const b1 = armPt(wrEnd, -wrHy, wrBot);
      const b2 = armPt(wrEnd, wrHy, wrBot);
      const b3 = armPt(wrStart, wrHy, wrBot);
      const t0 = armPt(wrStart, -wrHy, wrTop);
      const t1 = armPt(wrEnd, -wrHy, wrTop);
      const t2 = armPt(wrEnd, wrHy, wrTop);
      const t3 = armPt(wrStart, wrHy, wrTop);
      batch.pushPolyline([b0, b1, b2, b3], PALETTE.kscWhiteRoom, 1.65, 0.42, true);
      batch.pushPolyline([t0, t1, t2, t3], PALETTE.kscWhiteRoom, 1.65, 0.42, true);
      batch.pushSegment(b0, t0, PALETTE.kscWhiteRoom, 1.6, 0.42);
      batch.pushSegment(b1, t1, PALETTE.kscWhiteRoom, 1.6, 0.42);
      batch.pushSegment(b2, t2, PALETTE.kscWhiteRoom, 1.6, 0.42);
      batch.pushSegment(b3, t3, PALETTE.kscWhiteRoom, 1.6, 0.42);
    }
  }

  // =========================================================================
  // 4. PRE-IGNITION / LIFTOFF WATER-DELUGE SPRAY RING INSIDE ML BLAST PIT
  // =========================================================================
  if (state.delugeIntensity > 0.02) {
    const dInt = state.delugeIntensity;
    const sprayCol = withAlpha(PALETTE.kscDelugeMist, clamp(0.68 * dInt, 0.06, 0.78));
    const jetCount = 12;
    for (let i = 0; i < jetCount; i++) {
      const f = (i + 0.5) / jetCount;
      const span = -holeHalf + 1.0 + f * (2 * holeHalf - 2.0);
      const pulse = 0.75 + 0.25 * Math.sin(state.timeSec * 14 + i * 1.9);
      const reach = (2.4 + 2.6 * dInt) * pulse;
      const drop = 2.6 + 2.8 * dInt;
      // East and West deluge header nozzles spraying inward & downward into the exhaust shaft
      batch.pushSegment(
        [-holeHalf + 0.15, span, zDeck - 1.2],
        [-holeHalf + 0.15 + reach, span, zDeck - 1.2 - drop],
        sprayCol,
        1.15,
        0.18 * dInt
      );
      batch.pushSegment(
        [holeHalf - 0.15, span, zDeck - 1.2],
        [holeHalf - 0.15 - reach, span, zDeck - 1.2 - drop],
        sprayCol,
        1.15,
        0.18 * dInt
      );
    }
    // Swirling steam-mist perimeter ring around exhaust opening rim
    const ringPulse = 0.4 * Math.sin(state.timeSec * 9.0);
    pushWireBox(
      batch,
      -holeHalf - 0.35 - ringPulse * 0.2,
      holeHalf + 0.35 + ringPulse * 0.2,
      -holeHalf - 0.35 - ringPulse * 0.2,
      holeHalf + 0.35 + ringPulse * 0.2,
      zDeck - 0.2,
      zDeck + 0.65 * dInt,
      withAlpha(PALETTE.kscDelugeMist, 0.38 * dInt),
      1.05,
      0.16 * dInt
    );
  }
}
