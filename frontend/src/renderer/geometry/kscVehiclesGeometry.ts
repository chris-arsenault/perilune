/**
 * Authentic July 16, 1969 Apollo 11 Kennedy Space Center Launch Complex 39
 * ground vehicles and live animated site motion in "Chimera" super-HD wireframe:
 *   - Crawler-Transporter (CT-1/CT-2, 40 x 35 x 6.1 m, 4 dual-track trucks,
 *     2 diagonal operator cabs, 4 hydraulic leveling cylinders) at launch-day park spur
 *   - Mobile Service Structure (MSS, 125 m tall open-truss A-frame gantry) at park site
 *   - M113 Armored Rescue APC stationed at the LC-39A Slidewire Emergency Bunker
 *   - Pad Perimeter Crash/Fire Trucks & Apollo Crew Transfer Van ("Astrovan")
 *   - Live animated perimeter patrol vehicle, Saturn V optical tracking radar dish,
 *     LH2 burn-off flare stack live flickering flame & pulsing aviation/vehicle beacons
 *
 * Pure TypeScript with zero DOM, WebGL, or React dependencies.
 */

import { EARTH_RADIUS, SATURN_V_GEOMETRY, type Vec3 } from "../../contracts";
import { LineSegmentBatch, SolidMeshBuilder } from "../lineBuffer";
import { clamp } from "../math";
import { PALETTE, withAlpha, type Rgba } from "../palette";
import { addSolidBox, pushWireBox, sphericalCurvatureDropM } from "./primitives";

/** Exact KSC ground elevation helper on Earth's curved sphere. */
function groundZAt(x: number, y: number, zGround: number): number {
  return sphericalCurvatureDropM(x, y, EARTH_RADIUS) + zGround;
}

/** Shared landmarks used by both static and animated KSC vehicle/site builders. */
export const KSC_VEHICLE_LANDMARKS = {
  /** Crawler-Transporter launch-day park spur along the Crawlerway (~460 m W of pad). */
  crawlerCenterXY: [-460, 0] as readonly [number, number],
  /** Mobile Service Structure (MSS) launch-day park site (~2.1 km W along Crawlerway). */
  mssCenterXY: [-2_100, -48] as readonly [number, number],
  /** M113 Armored Rescue APC parked beside the Slidewire Emergency Bunker (~355 m WSW). */
  m113CenterXY: [-352, -78] as readonly [number, number],
  /** LH2 burn-off flare stack tip location (~300 m NW of pad). */
  lh2FlareXY: [-280, 235] as readonly [number, number],
  lh2FlareHeightM: 28,
  /** SW Optical Tracking Radar Dish pad (offset SE of viewing mound so PAD 39A sightline stays clear). */
  trackingDishXY: [-155, -255] as readonly [number, number],
  /** Pad Perimeter Gatehouse & Fire/Support Staging Area (~370 m WSW). */
  gatehouseXY: [-372, -182] as readonly [number, number],
} as const;

/**
 * Push a compact rotated wireframe box centered at `(cx, cy)` resting on `z0..z1`
 * with heading `yawRad` (0 = facing +X East).
 */
function pushYawedBox(
  batch: LineSegmentBatch,
  cx: number,
  cy: number,
  halfLen: number,
  halfWid: number,
  z0: number,
  z1: number,
  yawRad: number,
  color: Rgba,
  widthPx: number,
  glow = 0,
  occluder?: SolidMeshBuilder
): void {
  const c = Math.cos(yawRad);
  const s = Math.sin(yawRad);
  const corners: [number, number][] = [
    [-halfLen, -halfWid],
    [halfLen, -halfWid],
    [halfLen, halfWid],
    [-halfLen, halfWid],
  ];
  const bot: Vec3[] = corners.map(([lx, ly]) => [cx + lx * c - ly * s, cy + lx * s + ly * c, z0]);
  const top: Vec3[] = corners.map(([lx, ly]) => [cx + lx * c - ly * s, cy + lx * s + ly * c, z1]);

  batch.pushPolyline(bot, color, widthPx, glow, true);
  batch.pushPolyline(top, color, widthPx, glow, true);
  for (let i = 0; i < 4; i++) {
    batch.pushSegment(bot[i], top[i], color, widthPx, glow);
  }
  if (occluder) {
    occluder.addClosedPrism(bot, top);
  }
}

/**
 * Append all static launch-day 1969 KSC vehicles & mobile gantry structures
 * (Crawler-Transporter, Mobile Service Structure, M113 Rescue APC, Fire/Crash Trucks,
 * and Apollo Crew Transfer Van) into `batch` and `occluder`.
 */
export function appendKscStaticVehicles(
  batch: LineSegmentBatch,
  occluder: SolidMeshBuilder,
  zGround: number
): void {
  // =========================================================================
  // 1. APOLLO CRAWLER-TRANSPORTER (CT-1 / CT-2: 40 x 35 x 6.1 m) AT [-460, 0]
  // =========================================================================
  const [ctX, ctY] = KSC_VEHICLE_LANDMARKS.crawlerCenterXY;
  const ctZ = groundZAt(ctX, ctY, zGround);
  const ctDeckBot = ctZ + 3.1;
  const ctDeckTop = ctZ + 6.1;

  // Main flat steel upper platform chassis (40 m East-West x 35 m North-South)
  pushWireBox(
    batch,
    ctX - 20,
    ctX + 20,
    ctY - 17.5,
    ctY + 17.5,
    ctDeckBot,
    ctDeckTop,
    PALETTE.kscCrawlerAmber,
    1.5,
    0.08
  );
  addSolidBox(
    occluder,
    ctX - 19.7,
    ctX + 19.7,
    ctY - 17.2,
    ctY + 17.2,
    ctDeckBot + 0.15,
    ctDeckTop - 0.15
  );
  // Central diesel-generator deck framing ribs & radiator louvers
  for (const gx of [-12, -4, 4, 12]) {
    batch.pushSegment(
      [ctX + gx, ctY - 17.5, ctDeckTop],
      [ctX + gx, ctY + 17.5, ctDeckTop],
      withAlpha(PALETTE.kscCrawlerAmber, 0.65),
      0.95
    );
  }
  for (const gy of [-10, 0, 10]) {
    batch.pushSegment(
      [ctX - 20, ctY + gy, ctDeckTop],
      [ctX + 20, ctY + gy, ctDeckTop],
      withAlpha(PALETTE.kscCrawlerAmber, 0.55),
      0.9
    );
  }

  // 4 Massive Dual-Track Crawler Trucks (each 12.5 m long x 7.3 m wide x 3.0 m tall)
  // + 4 Corner Hydraulic Jacking / Equalization Leveling Cylinders (JAL)
  const truckOffsets: readonly [number, number][] = [
    [-13.5, -13.5],
    [13.5, -13.5],
    [13.5, 13.5],
    [-13.5, 13.5],
  ];
  for (const [ox, oy] of truckOffsets) {
    const tx = ctX + ox;
    const ty = ctY + oy;
    // Twin parallel caterpillar track belts per corner truck
    for (const beltOffY of [-2.1, 2.1]) {
      const by = ty + beltOffY;
      // Sloped-end caterpillar track silhouette in X-Z
      const bY0 = by - 1.25;
      const bY1 = by + 1.25;
      const loop0: Vec3[] = [
        [tx - 4.9, bY0, ctZ],
        [tx + 4.9, bY0, ctZ],
        [tx + 6.25, bY0, ctZ + 1.45],
        [tx + 4.8, bY0, ctZ + 2.95],
        [tx - 4.8, bY0, ctZ + 2.95],
        [tx - 6.25, bY0, ctZ + 1.45],
      ];
      const loop1: Vec3[] = loop0.map(([x, , z]) => [x, bY1, z]);
      batch.pushPolyline(loop0, PALETTE.kscMobileLauncher, 1.3, 0, true);
      batch.pushPolyline(loop1, PALETTE.kscMobileLauncher, 1.3, 0, true);
      for (let k = 0; k < loop0.length; k++) {
        batch.pushSegment(loop0[k], loop1[k], PALETTE.kscMobileLauncher, 1.05);
      }
      addSolidBox(occluder, tx - 5.2, tx + 5.2, bY0 + 0.1, bY1 - 0.1, ctZ + 0.15, ctZ + 2.8);
    }
    // Corner hydraulic JAL jacking cylinder connecting truck bolster to upper chassis
    pushWireBox(
      batch,
      tx - 1.4,
      tx + 1.4,
      ty - 1.4,
      ty + 1.4,
      ctZ + 2.6,
      ctDeckTop + 1.3,
      PALETTE.kscCrawlerAmber,
      1.2
    );
  }

  // 2 Diagonally Opposite Glass-Framed Operator Driver Cabs (NE & SW corners)
  const cabCorners: readonly [number, number][] = [
    [ctX + 18.0, ctY + 15.2],
    [ctX - 18.0, ctY - 15.2],
  ];
  for (const [cx, cy] of cabCorners) {
    pushWireBox(
      batch,
      cx - 2.3,
      cx + 2.3,
      cy - 1.8,
      cy + 1.8,
      ctDeckBot - 0.4,
      ctDeckTop + 1.8,
      PALETTE.kscLccWindow,
      1.35,
      0.22
    );
  }

  // =========================================================================
  // 2. APOLLO MOBILE SERVICE STRUCTURE (MSS, 125 m TALL A-FRAME GANTRY)
  // =========================================================================
  const [mssX, mssY] = KSC_VEHICLE_LANDMARKS.mssCenterXY;
  const mssZ = groundZAt(mssX, mssY, zGround);
  const mssH = 125.0;

  // 4 Stepped Steel Support Piers on concrete park pads (40 m base span)
  const mssPierSpan = 20.0;
  const mssBaseCorners: Vec3[] = [
    [mssX - mssPierSpan, mssY - mssPierSpan, mssZ],
    [mssX + mssPierSpan, mssY - mssPierSpan, mssZ],
    [mssX + mssPierSpan, mssY + mssPierSpan, mssZ],
    [mssX - mssPierSpan, mssY + mssPierSpan, mssZ],
  ];
  // 5 structural truss tiers tapering smoothly upward into the service tower
  const mssTiers: readonly { z: number; hwX: number; hwY: number }[] = [
    { z: 0, hwX: 20, hwY: 20 },
    { z: 22, hwX: 17, hwY: 17 },
    { z: 54, hwX: 13.5, hwY: 14 },
    { z: 86, hwX: 11.5, hwY: 12 },
    { z: 112, hwX: 10.5, hwY: 11 },
    { z: mssH, hwX: 9.5, hwY: 9.5 },
  ];
  let prevMssRing = mssBaseCorners;
  batch.pushPolyline(prevMssRing, PALETTE.kscMobileLauncher, 1.35, 0, true);
  for (let t = 1; t < mssTiers.length; t++) {
    const tier = mssTiers[t];
    const curRing: Vec3[] = [
      [mssX - tier.hwX, mssY - tier.hwY, mssZ + tier.z],
      [mssX + tier.hwX, mssY - tier.hwY, mssZ + tier.z],
      [mssX + tier.hwX, mssY + tier.hwY, mssZ + tier.z],
      [mssX - tier.hwX, mssY + tier.hwY, mssZ + tier.z],
    ];
    batch.pushPolyline(curRing, PALETTE.kscMobileLauncher, 1.25, 0, true);
    for (let i = 0; i < 4; i++) {
      const next = (i + 1) % 4;
      batch.pushSegment(prevMssRing[i], curRing[i], PALETTE.kscMobileLauncher, 1.45);
      // Iconic A-frame X-bracing
      batch.pushSegment(prevMssRing[i], curRing[next], withAlpha(PALETTE.kscPedestal, 0.72), 0.95);
      batch.pushSegment(prevMssRing[next], curRing[i], withAlpha(PALETTE.kscPedestal, 0.72), 0.95);
    }
    prevMssRing = curRing;
  }
  // Upper spacecraft service enclosure housing (Z = 68..108 m on East face)
  pushWireBox(
    batch,
    mssX + 4,
    mssX + 14.5,
    mssY - 8.5,
    mssY + 8.5,
    mssZ + 68,
    mssZ + 108,
    PALETTE.kscVabAccent,
    1.2
  );
  addSolidBox(occluder, mssX + 4.3, mssX + 14.2, mssY - 8.2, mssY + 8.2, mssZ + 68.5, mssZ + 107.5);

  // =========================================================================
  // 3. M113 ARMORED RESCUE APC AT SLIDEWIRE EMERGENCY BUNKER ([-352, -78])
  // =========================================================================
  const [apcX, apcY] = KSC_VEHICLE_LANDMARKS.m113CenterXY;
  const apcZ = groundZAt(apcX, apcY, zGround);
  const apcYaw = 0.28; // angled outward toward escape road
  // Main armored hull (4.86 x 2.69 x 2.2 m)
  pushYawedBox(
    batch,
    apcX,
    apcY,
    2.45,
    1.35,
    apcZ + 0.45,
    apcZ + 2.25,
    apcYaw,
    PALETTE.kscVehicleHull,
    1.3,
    0.05,
    occluder
  );
  // Dual caterpillar track assemblies
  const ca = Math.cos(apcYaw);
  const sa = Math.sin(apcYaw);
  for (const side of [-1.22, 1.22]) {
    pushYawedBox(
      batch,
      apcX - side * sa,
      apcY + side * ca,
      2.3,
      0.32,
      apcZ,
      apcZ + 0.85,
      apcYaw,
      PALETTE.kscConcrete,
      1.1
    );
  }
  // Commander cupola hatch on roof
  pushYawedBox(
    batch,
    apcX + 0.4 * ca,
    apcY + 0.4 * sa,
    0.55,
    0.55,
    apcZ + 2.25,
    apcZ + 2.75,
    apcYaw,
    PALETTE.kscCrawlerAmber,
    1.15
  );

  // =========================================================================
  // 4. PAD PERIMETER FIRE/CRASH TRUCKS & APOLLO ASTROVAN AT GATEHOUSE
  // =========================================================================
  const [gx, gy] = KSC_VEHICLE_LANDMARKS.gatehouseXY;
  const gz = groundZAt(gx, gy, zGround);

  // 2x KSC Fire/Crash Trucks (10.2 x 2.8 x 3.2 m, red/amber emergency striping)
  for (let i = 0; i < 2; i++) {
    const fx = gx + 16 + i * 7.5;
    const fy = gy - 8 + i * 5.2;
    const fz = groundZAt(fx, fy, zGround);
    const fyaw = 0.62;
    // Main pump/water tank body
    pushYawedBox(
      batch,
      fx,
      fy,
      4.8,
      1.4,
      fz + 0.6,
      fz + 3.1,
      fyaw,
      PALETTE.kscLutRed,
      1.3,
      0.08,
      occluder
    );
    // Forward cab & roof water cannon turret
    const fc = Math.cos(fyaw);
    const fs = Math.sin(fyaw);
    pushYawedBox(
      batch,
      fx + 3.4 * fc,
      fy + 3.4 * fs,
      1.6,
      1.32,
      fz + 2.1,
      fz + 3.6,
      fyaw,
      PALETTE.kscWhiteRoom,
      1.15
    );
    batch.pushSegment(
      [fx + 2.8 * fc, fy + 2.8 * fs, fz + 3.6],
      [fx + 4.9 * fc, fy + 4.9 * fs, fz + 4.25],
      PALETTE.kscLutAmber,
      1.25
    );
  }

  // Apollo Crew Transfer Van ("Astrovan" — sleek 9.5 m silver-white coach parked near gatehouse)
  const vx = gx - 12;
  const vy = gy - 14;
  pushYawedBox(
    batch,
    vx,
    vy,
    4.75,
    1.3,
    gz + 0.45,
    gz + 2.85,
    0.45,
    PALETTE.kscWhiteRoom,
    1.3,
    0.1,
    occluder
  );
  // Subtle blue-cyan Apollo side window stripe on Astrovan
  pushYawedBox(
    batch,
    vx,
    vy,
    4.4,
    1.34,
    gz + 1.65,
    gz + 2.35,
    0.45,
    PALETTE.kscLccWindow,
    0.95,
    0.15
  );
}

/**
 * Emit live animated 1969 KSC vehicles & site activity into the dynamic pad batch
 * (rebuilt per frame only while vehicle is near LC-39A `< 500 m` altitude):
 *   - Moving Pad Perimeter Security Patrol Truck cruising along the SW perimeter road
 *   - Slewing Optical Tracking / Telemetry Radar Dish pointing live at Saturn V
 *   - Live flickering LH2 burn-off flare stack flame
 *   - Pulsing aviation warning strobes (120 m LUT crane, MSS top, perimeter towers)
 *     and rotating amber hazard beacons on the Crawler-Transporter & M113 rescue APC
 */
export function appendKscAnimatedVehicles(
  batch: LineSegmentBatch,
  nowMs: number,
  vehiclePosEnuM: Vec3,
  zGround: number
): void {
  const timeSec = nowMs * 0.001;

  // =========================================================================
  // 1. MOVING PERIMETER SECURITY PATROL TRUCK CRUISING SW PERIMETER ROAD
  // =========================================================================
  // Smooth sinusoidal patrol loop along the SW perimeter access road outside the blast fence
  const loopPhase = (timeSec * 0.032) % 1;
  const patrolT = 0.5 - 0.5 * Math.cos(loopPhase * Math.PI * 2);
  const startX = -355;
  const startY = -215;
  const endX = -135;
  const endY = -325;
  const px = startX + (endX - startX) * patrolT;
  const py = startY + (endY - startY) * patrolT;
  const pz = groundZAt(px, py, zGround);
  const dirSign = Math.sin(loopPhase * Math.PI * 2) >= 0 ? 1 : -1;
  const roadYaw = Math.atan2((endY - startY) * dirSign, (endX - startX) * dirSign);
  const rc = Math.cos(roadYaw);
  const rs = Math.sin(roadYaw);

  // Patrol truck body & cab
  pushYawedBox(batch, px, py, 2.9, 1.15, pz + 0.4, pz + 1.85, roadYaw, PALETTE.kscVehicleHull, 1.3);
  pushYawedBox(
    batch,
    px + 0.7 * rc,
    py + 0.7 * rs,
    1.1,
    1.05,
    pz + 1.85,
    pz + 2.55,
    roadYaw,
    PALETTE.kscWhiteRoom,
    1.2
  );
  // Headlight beams sweeping the road ahead
  const beamCol = withAlpha(PALETTE.kscWhiteRoom, 0.34);
  for (const side of [-0.75, 0.75]) {
    const hx = px + 2.9 * rc - side * rs;
    const hy = py + 2.9 * rs + side * rc;
    batch.pushSegment(
      [hx, hy, pz + 1.1],
      [hx + 16 * rc - side * 1.8 * rs, hy + 16 * rs + side * 1.8 * rc, pz + 0.3],
      beamCol,
      1.1,
      0.16
    );
  }
  // Pulsing roof emergency lightbar
  const strobe = 0.4 + 0.6 * Math.abs(Math.sin(timeSec * 6.5));
  batch.pushCircle(
    [px + 0.7 * rc, py + 0.7 * rs, pz + 2.75],
    [1, 0, 0],
    [0, 1, 0],
    0.45 + 0.35 * strobe,
    8,
    withAlpha(PALETTE.kscLutAmber, strobe),
    1.45,
    0.55 * strobe
  );

  // =========================================================================
  // 2. SLEWING OPTICAL TRACKING / TELEMETRY DISH TRACKING SATURN V LIVE
  // =========================================================================
  const [dx, dy] = KSC_VEHICLE_LANDMARKS.trackingDishXY;
  const dz = groundZAt(dx, dy, zGround);
  const dishBaseZ = dz + 6.2;

  // Pedestal base + azimuth yoke
  pushWireBox(
    batch,
    dx - 1.6,
    dx + 1.6,
    dy - 1.6,
    dy + 1.6,
    dz,
    dishBaseZ,
    PALETTE.kscConcrete,
    1.2
  );
  const toVehX = vehiclePosEnuM[0] - dx;
  const toVehY = vehiclePosEnuM[1] - dy;
  const toVehZ = Math.max(vehiclePosEnuM[2] + 25, dishBaseZ + 12) - dishBaseZ;
  const horizD = Math.max(1, Math.hypot(toVehX, toVehY));
  const az = Math.atan2(toVehY, toVehX);
  const el = clamp(Math.atan2(toVehZ, horizD), 0.12, 1.48);

  const cosEl = Math.cos(el);
  const sinEl = Math.sin(el);
  const cosAz = Math.cos(az);
  const sinAz = Math.sin(az);
  // Dish boresight unit vector pointing directly at Saturn V
  const fVec: Vec3 = [cosEl * cosAz, cosEl * sinAz, sinEl];
  const rVec: Vec3 = [-sinAz, cosAz, 0];
  const uVec: Vec3 = [-sinEl * cosAz, -sinEl * sinAz, cosEl];
  const dishCenter: Vec3 = [dx + fVec[0] * 1.4, dy + fVec[1] * 1.4, dishBaseZ + fVec[2] * 1.4];
  const feedTip: Vec3 = [dx + fVec[0] * 4.4, dy + fVec[1] * 4.4, dishBaseZ + fVec[2] * 4.4];

  batch.pushCircle(dishCenter, rVec, uVec, 3.6, 16, PALETTE.kscLccWindow, 1.45, 0.25);
  batch.pushCircle(
    [dx + fVec[0] * 0.7, dy + fVec[1] * 0.7, dishBaseZ + fVec[2] * 0.7],
    rVec,
    uVec,
    1.8,
    12,
    PALETTE.kscMobileLauncher,
    1.05
  );
  // 4 dish ribs + central feedhorn tripod
  for (let k = 0; k < 4; k++) {
    const a = (k * Math.PI) / 2;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    const rimPt: Vec3 = [
      dishCenter[0] + (ca * rVec[0] + sa * uVec[0]) * 3.6,
      dishCenter[1] + (ca * rVec[1] + sa * uVec[1]) * 3.6,
      dishCenter[2] + (ca * rVec[2] + sa * uVec[2]) * 3.6,
    ];
    batch.pushSegment([dx, dy, dishBaseZ], rimPt, PALETTE.kscMobileLauncher, 1.0);
    batch.pushSegment(rimPt, feedTip, PALETTE.kscLccWindow, 0.95, 0.2);
  }

  // =========================================================================
  // 3. LIVE FLICKERING LH2 BURN-OFF FLARE STACK FLAME ([-280, +235])
  // =========================================================================
  const [flX, flY] = KSC_VEHICLE_LANDMARKS.lh2FlareXY;
  const flTipZ = groundZAt(flX, flY, zGround) + KSC_VEHICLE_LANDMARKS.lh2FlareHeightM;
  const windSwayX = 1.4 + 0.7 * Math.sin(timeSec * 5.2);
  const windSwayY = 0.6 * Math.cos(timeSec * 6.8);
  const flameH = 4.6 + 1.8 * Math.sin(timeSec * 11.4);

  const flTip: Vec3 = [flX, flY, flTipZ];
  const flMid: Vec3 = [flX + windSwayX * 0.5, flY + windSwayY * 0.5, flTipZ + flameH * 0.55];
  const flTop: Vec3 = [flX + windSwayX, flY + windSwayY, flTipZ + flameH];
  batch.pushPolyline([flTip, flMid, flTop], PALETTE.f1PlumeInner, 2.2, 0.75, false);
  for (let k = 0; k < 4; k++) {
    const a = k * Math.PI * 0.5 + timeSec * 3.1;
    const tongue: Vec3 = [
      flX + Math.cos(a) * 1.15 + windSwayX * 0.4,
      flY + Math.sin(a) * 1.15 + windSwayY * 0.4,
      flTipZ + flameH * (0.45 + 0.18 * Math.sin(timeSec * 9.0 + k)),
    ];
    batch.pushSegment(flTip, tongue, PALETTE.f1PlumeOuter, 1.5, 0.55);
  }

  // =========================================================================
  // 4. PULSING AVIATION STROBES & VEHICLE ROTATING WARNING BEACONS
  // =========================================================================
  const slowBlink = 0.25 + 0.75 * Math.pow(0.5 + 0.5 * Math.sin(timeSec * 3.2), 3);
  const altBlink = 0.25 + 0.75 * Math.pow(0.5 + 0.5 * Math.sin(timeSec * 3.2 + Math.PI), 3);
  const [lutX, lutY] = SATURN_V_GEOMETRY.pad.lutOffsetEnuM;
  const lutTopZ = SATURN_V_GEOMETRY.pad.lutHeightM + 10.2;

  // LUT Hammerhead Crane aviation warning strobe
  batch.pushCircle(
    [lutX, lutY, lutTopZ],
    [1, 0, 0],
    [0, 1, 0],
    1.1 + 0.8 * slowBlink,
    10,
    withAlpha(PALETTE.kscBeaconRed, slowBlink),
    1.8,
    0.72 * slowBlink
  );
  // Crawler-Transporter diagonal cab amber rotating beacons
  const [ctX, ctY] = KSC_VEHICLE_LANDMARKS.crawlerCenterXY;
  const ctBeaconZ = groundZAt(ctX, ctY, zGround) + 8.3;
  for (const [bx, by] of [
    [ctX + 18.0, ctY + 15.2],
    [ctX - 18.0, ctY - 15.2],
  ] as const) {
    const rotA = timeSec * 4.5;
    batch.pushSegment(
      [bx - Math.cos(rotA) * 2.2, by - Math.sin(rotA) * 2.2, ctBeaconZ],
      [bx + Math.cos(rotA) * 2.2, by + Math.sin(rotA) * 2.2, ctBeaconZ],
      withAlpha(PALETTE.kscCrawlerAmber, 0.85),
      1.4,
      0.5
    );
  }
  // M113 Rescue APC amber roof beacon
  const [apcX, apcY] = KSC_VEHICLE_LANDMARKS.m113CenterXY;
  const apcZ = groundZAt(apcX, apcY, zGround) + 3.0;
  batch.pushCircle(
    [apcX, apcY, apcZ],
    [1, 0, 0],
    [0, 1, 0],
    0.6 + 0.45 * altBlink,
    8,
    withAlpha(PALETTE.kscLutAmber, altBlink),
    1.35,
    0.45 * altBlink
  );
}
