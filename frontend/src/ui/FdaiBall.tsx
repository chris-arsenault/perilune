import { useId, useMemo } from "react";
import {
  DEG_TO_RAD,
  IDENTITY_QUAT,
  RAD_TO_DEG,
  type ImuState,
  type MissionStageId,
  type Quat,
  type ReferenceFrameDescriptor,
  type Vec3,
} from "../contracts";
import { formatRadAsDeg, formatSigned, safeFinite } from "./format";
import { useExplain } from "./observatoryPopupContext";
import { buildFdaiMetricsPopup, buildFdaiSpherePopup } from "./popupContentFlightDeck";

export interface FdaiBallProps {
  attitude: Quat | null;
  eulerAnglesRad: Vec3 | null;
  imu: ImuState | null;
  attitudeErrorDeg: Vec3 | null;
  stageId?: MissionStageId;
  frame?: ReferenceFrameDescriptor;
}

function getFdaiFrameTag(frame?: ReferenceFrameDescriptor): "ECI" | "MCI" | "ENU" {
  if (frame?.id === "EARTH_INERTIAL") return "ECI";
  if (frame?.id === "MOON_INERTIAL") return "MCI";
  return "ENU";
}

const CX = 90;
const CY = 90;
const R = 64;

interface PolyPath {
  key: string;
  d: string;
  kind: "horizon" | "meridian" | "latitude" | "gimbal-lock";
}

/**
 * Normalize quaternion `q` to unit length with identity fallback when degenerate.
 */
function normalizeQuat(q: Quat): [number, number, number, number] {
  const w = safeFinite(q[0], 1);
  const x = safeFinite(q[1], 0);
  const y = safeFinite(q[2], 0);
  const z = safeFinite(q[3], 0);
  const norm = Math.hypot(w, x, y, z);
  if (norm < 1e-9) {
    return [1, 0, 0, 0];
  }
  const inv = 1 / norm;
  return [w * inv, x * inv, y * inv, z * inv];
}

/** Rotate vector `v` from ENU into LM Body frame using `conj(q)` where `q` maps `body -> enu`. */
function rotateEnuToBody(q: Quat, vx: number, vy: number, vz: number): [number, number, number] {
  const [nw, nx, ny, nz] = normalizeQuat(q);
  const qw = nw;
  const qx = -nx;
  const qy = -ny;
  const qz = -nz;

  // t = 2 * cross(q.xyz, v)
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);

  // v' = v + qw * t + cross(q.xyz, t)
  const rx = vx + qw * tx + (qy * tz - qz * ty);
  const ry = vy + qw * ty + (qz * tx - qx * tz);
  const rz = vz + qw * tz + (qx * ty - qy * tx);
  return [rx, ry, rz];
}

/**
 * Project a closed or open loop of unit-sphere ENU points onto the front hemisphere
 * of the FDAI ball (looking forward along LM Body `+X`: screenX = `-Y`, screenY = `-Z`, depth = `+X`).
 */
function projectSphereCurve(q: Quat, points: readonly [number, number, number][]): string {
  const segments: string[] = [];
  let inRun = false;

  for (let i = 0; i < points.length; i++) {
    const [ex, ey, ez] = points[i];
    const [bx, by, bz] = rotateEnuToBody(q, ex, ey, ez);

    // Front hemisphere facing out the LM window (+X body)
    if (bx >= 0) {
      const sx = CX - by * R;
      const sy = CY - bz * R;
      if (!inRun) {
        segments.push(`M ${sx.toFixed(1)} ${sy.toFixed(1)}`);
        inRun = true;
      } else {
        segments.push(`L ${sx.toFixed(1)} ${sy.toFixed(1)}`);
      }
    } else {
      inRun = false;
    }
  }

  return segments.join(" ");
}

function buildLatitudePoints(latDeg: number, steps = 48): [number, number, number][] {
  const lat = latDeg * DEG_TO_RAD;
  const cosLat = Math.cos(lat);
  const sinLat = Math.sin(lat);
  const pts: [number, number, number][] = [];
  for (let i = 0; i <= steps; i++) {
    const lon = (i / steps) * Math.PI * 2;
    pts.push([cosLat * Math.cos(lon), cosLat * Math.sin(lon), sinLat]);
  }
  return pts;
}

function buildMeridianPoints(lonDeg: number, steps = 36): [number, number, number][] {
  const lon = lonDeg * DEG_TO_RAD;
  const cosLon = Math.cos(lon);
  const sinLon = Math.sin(lon);
  const pts: [number, number, number][] = [];
  for (let i = 0; i <= steps; i++) {
    const lat = -Math.PI / 2 + (i / steps) * Math.PI;
    const cosLat = Math.cos(lat);
    pts.push([cosLat * cosLon, cosLat * sinLon, Math.sin(lat)]);
  }
  return pts;
}

const STATIC_SPHERE_CURVES: readonly {
  key: string;
  kind: PolyPath["kind"];
  points: [number, number, number][];
}[] = [
  { key: "lat-0", kind: "horizon", points: buildLatitudePoints(0, 64) },
  { key: "lat-30", kind: "latitude", points: buildLatitudePoints(30) },
  { key: "lat-m30", kind: "latitude", points: buildLatitudePoints(-30) },
  { key: "lat-60", kind: "latitude", points: buildLatitudePoints(60) },
  { key: "lat-m60", kind: "latitude", points: buildLatitudePoints(-60) },
  { key: "gl-p70", kind: "gimbal-lock", points: buildLatitudePoints(70, 40) },
  { key: "gl-m70", kind: "gimbal-lock", points: buildLatitudePoints(-70, 40) },
  ...Array.from({ length: 12 }, (_, idx) => ({
    key: `lon-${idx * 30}`,
    kind: "meridian" as const,
    points: buildMeridianPoints(idx * 30),
  })),
];

function clampUnit(val: number): number {
  return Math.max(-1, Math.min(1, safeFinite(val, 0)));
}

export function FdaiBall({
  attitude,
  eulerAnglesRad,
  imu,
  attitudeErrorDeg,
  stageId = "POWERED_DESCENT",
  frame,
}: FdaiBallProps) {
  const clipId = `fdai-sphere-clip-${useId()}`;
  const explain = useExplain();
  const frameTag = getFdaiFrameTag(frame);
  const q: Quat = attitude ?? IDENTITY_QUAT;
  const gimbal = imu?.gimbalAnglesRad ?? [0, 0, 0];
  const bodyRates = imu?.bodyRatesRadPerSec ?? [0, 0, 0];
  const errDeg = attitudeErrorDeg ?? [0, 0, 0];
  const euler = eulerAnglesRad ?? [0, 0, 0];

  const gimbalLock =
    (imu?.gimbalLockWarning ?? false) || Math.abs(safeFinite(gimbal[2], 0) * RAD_TO_DEG) >= 70;

  const paths = useMemo<PolyPath[]>(() => {
    const out: PolyPath[] = [];
    for (const curve of STATIC_SPHERE_CURVES) {
      const d = projectSphereCurve(q, curve.points);
      if (d) {
        out.push({ key: curve.key, d, kind: curve.kind });
      }
    }
    return out;
  }, [q]);

  // Error needles (full scale +/-15 deg)
  const rollErrNorm = clampUnit(errDeg[0] / 15);
  const pitchErrNorm = clampUnit(errDeg[1] / 15);
  const yawErrNorm = clampUnit(errDeg[2] / 15);

  const pitchNeedleY = CY + pitchErrNorm * 42;
  const yawNeedleX = CX + yawErrNorm * 42;
  const rollPointerX = CX + rollErrNorm * 38;

  // Body rate bars (full scale +/-10 deg/s)
  const pRateDeg = safeFinite(bodyRates[0], 0) * RAD_TO_DEG;
  const qRateDeg = safeFinite(bodyRates[1], 0) * RAD_TO_DEG;
  const rRateDeg = safeFinite(bodyRates[2], 0) * RAD_TO_DEG;

  const pNorm = clampUnit(pRateDeg / 10);
  const qNorm = clampUnit(qRateDeg / 10);
  const rNorm = clampUnit(rRateDeg / 10);

  return (
    <section
      className={`obs-panel obs-fdai ${gimbalLock ? "obs-panel--danger" : ""}`}
      aria-label="3D Wireframe FDAI 8-Ball"
    >
      <header className="obs-panel-header">
        <span className="obs-panel-title perilune-heading">FDAI // 8-BALL</span>
        <div className="obs-panel-meta">
          {gimbalLock ? (
            <span className="obs-alarm-badge">GIMBAL LOCK &gt;70°</span>
          ) : (
            <span className="obs-micro-tag">IMU ALIGNED</span>
          )}
        </div>
      </header>

      <div className="obs-fdai-body">
        <svg
          className="obs-fdai-svg"
          viewBox="0 0 180 180"
          role="img"
          aria-label="Flight Director Attitude Indicator wireframe sphere"
          {...explain(
            "fdai-sphere",
            () => buildFdaiSpherePopup(euler, errDeg, imu, gimbalLock, stageId, frameTag),
            "right"
          )}
        >
          <defs>
            <clipPath id={clipId}>
              <circle cx={CX} cy={CY} r={R} />
            </clipPath>
          </defs>

          {/* Outer calibration bezel */}
          <circle
            cx={CX}
            cy={CY}
            r={R + 6}
            fill="none"
            stroke={gimbalLock ? "#ff4655" : "#1e2d45"}
            strokeWidth="1"
          />
          <circle
            cx={CX}
            cy={CY}
            r={R}
            fill="#04070d"
            stroke={gimbalLock ? "#ff4655" : "#38e8ff"}
            strokeOpacity={gimbalLock ? 0.9 : 0.4}
            strokeWidth="1"
          />

          {/* Roll bezel ticks */}
          {[-60, -45, -30, -15, 0, 15, 30, 45, 60].map((deg) => {
            const rad = (deg - 90) * DEG_TO_RAD;
            const r1 = R + 1;
            const r2 = deg % 30 === 0 ? R + 6 : R + 4;
            return (
              <line
                key={deg}
                x1={(CX + Math.cos(rad) * r1).toFixed(1)}
                y1={(CY + Math.sin(rad) * r1).toFixed(1)}
                x2={(CX + Math.cos(rad) * r2).toFixed(1)}
                y2={(CY + Math.sin(rad) * r2).toFixed(1)}
                stroke={deg === 0 ? "#38e8ff" : "#5c6f8c"}
                strokeWidth={deg === 0 ? "1.4" : "0.9"}
              />
            );
          })}

          {/* Projected 3D wireframe sphere */}
          <g clipPath={`url(#${clipId})`}>
            {paths.map((p) => (
              <path
                key={p.key}
                d={p.d}
                fill="none"
                stroke={
                  p.kind === "horizon"
                    ? "#38e8ff"
                    : p.kind === "gimbal-lock"
                      ? "#ff4655"
                      : p.kind === "latitude"
                        ? "#3a5070"
                        : "#273852"
                }
                strokeWidth={
                  p.kind === "horizon" ? "1.5" : p.kind === "gimbal-lock" ? "1.3" : "0.85"
                }
                strokeDasharray={p.kind === "gimbal-lock" ? "3 2" : undefined}
              />
            ))}

            {/* Attitude Error Needles (Klumpp command error) */}
            <line
              x1={CX - 36}
              y1={pitchNeedleY.toFixed(1)}
              x2={CX + 36}
              y2={pitchNeedleY.toFixed(1)}
              stroke="#38e8ff"
              strokeWidth="1.25"
              strokeOpacity="0.88"
            />
            <line
              x1={yawNeedleX.toFixed(1)}
              y1={CY - 36}
              x2={yawNeedleX.toFixed(1)}
              y2={CY + 36}
              stroke="#a78bfa"
              strokeWidth="1.25"
              strokeOpacity="0.88"
            />
          </g>

          {/* Roll Error Pointer (Top) */}
          <polygon
            points={`${rollPointerX.toFixed(1)},${CY - R - 1} ${(rollPointerX - 4).toFixed(1)},${CY - R - 7} ${(rollPointerX + 4).toFixed(1)},${CY - R - 7}`}
            fill="#ff9e2c"
          />

          {/* Fixed Aircraft Reticle */}
          <g stroke="#eef4ff" strokeWidth="1.6" fill="none">
            <line x1={CX - 18} y1={CY} x2={CX - 6} y2={CY} />
            <line x1={CX + 6} y1={CY} x2={CX + 18} y2={CY} />
            <polyline
              points={`${CX - 6},${CY} ${CX - 3},${CY + 4} ${CX},${CY} ${CX + 3},${CY + 4} ${CX + 6},${CY}`}
            />
            <circle cx={CX} cy={CY} r="1.4" fill="#eef4ff" />
          </g>

          {/* Peripheral Rate Bars: Roll (Top), Pitch (Right), Yaw (Bottom) */}
          {/* Top Roll Rate Bar */}
          <g aria-label="Roll Rate Bar">
            <line x1={CX - 34} y1={10} x2={CX + 34} y2={10} stroke="#1e2d45" strokeWidth="3" />
            <line
              x1={CX}
              y1={10}
              x2={(CX + pNorm * 34).toFixed(1)}
              y2={10}
              stroke="#ff9e2c"
              strokeWidth="3"
            />
            <text x={CX - 48} y={13} fill="#7d93b5" fontSize="7.5" fontFamily="monospace">
              P
            </text>
          </g>

          {/* Right Pitch Rate Bar */}
          <g aria-label="Pitch Rate Bar">
            <line x1={170} y1={CY - 34} x2={170} y2={CY + 34} stroke="#1e2d45" strokeWidth="3" />
            <line
              x1={170}
              y1={CY}
              x2={170}
              y2={(CY - qNorm * 34).toFixed(1)}
              stroke="#38e8ff"
              strokeWidth="3"
            />
            <text x={167} y={CY - 40} fill="#7d93b5" fontSize="7.5" fontFamily="monospace">
              Q
            </text>
          </g>

          {/* Bottom Yaw Rate Bar */}
          <g aria-label="Yaw Rate Bar">
            <line x1={CX - 34} y1={170} x2={CX + 34} y2={170} stroke="#1e2d45" strokeWidth="3" />
            <line
              x1={CX}
              y1={170}
              x2={(CX + rNorm * 34).toFixed(1)}
              y2={170}
              stroke="#a78bfa"
              strokeWidth="3"
            />
            <text x={CX - 48} y={173} fill="#7d93b5" fontSize="7.5" fontFamily="monospace">
              R
            </text>
          </g>
        </svg>

        <div className="obs-fdai-metrics">
          <div
            className="obs-kv-group"
            {...explain(
              "fdai-euler",
              () => buildFdaiMetricsPopup("EULER", euler, errDeg, imu, stageId, frameTag),
              "right"
            )}
          >
            <span className="obs-subhead" data-testid="fdai-euler-subhead">
              EULER ({frameTag})
            </span>
            <div className="obs-kv">
              <span>ROLL</span>
              <span className="obs-val">{formatRadAsDeg(euler[0])}</span>
            </div>
            <div className="obs-kv">
              <span>PITCH</span>
              <span className="obs-val">{formatRadAsDeg(euler[1])}</span>
            </div>
            <div className="obs-kv">
              <span>YAW</span>
              <span className="obs-val">{formatRadAsDeg(euler[2])}</span>
            </div>
          </div>

          <div
            className="obs-kv-group"
            {...explain(
              "fdai-err-rate",
              () => buildFdaiMetricsPopup("ERR_RATE", euler, errDeg, imu, stageId, frameTag),
              "right"
            )}
          >
            <span className="obs-subhead">ERR / RATE</span>
            <div className="obs-kv">
              <span className="obs-txt-amber">ΔR / P</span>
              <span className="obs-val">
                {formatSigned(errDeg[0], 1)}° · {formatSigned(pRateDeg, 1)}
              </span>
            </div>
            <div className="obs-kv">
              <span className="obs-txt-cyan">ΔP / Q</span>
              <span className="obs-val">
                {formatSigned(errDeg[1], 1)}° · {formatSigned(qRateDeg, 1)}
              </span>
            </div>
            <div className="obs-kv">
              <span className="obs-txt-violet">ΔY / R</span>
              <span className="obs-val">
                {formatSigned(errDeg[2], 1)}° · {formatSigned(rRateDeg, 1)}
              </span>
            </div>
          </div>
        </div>
      </div>
    </section>
  );
}
