/**
 * Pure telemetry-to-whiteboard patch adapter for Perilune's Module 03:
 * Apollo 11 Orbital Mechanics & Coelliptic Rendezvous Playbook.
 *
 * Transforms any `ObservatorySnapshot` (or `null` baseline) across all 5 mission
 * legs into a structurally compatible `WhiteboardPatchMap` updating the coelliptic
 * rendezvous sequence, live orbital elements ledger, Rendezvous Radar status,
 * width-adaptive progress bars, and 3-body SOI readouts.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  EARTH_MOON_DISTANCE_M,
  EARTH_RADIUS,
  LM_ASCENT_SPEC,
  LUNAR_SOI_RADIUS_M,
  MOON_RADIUS,
  type AscentRendezvousTelemetry,
  type CelestialBodyId,
  type GuidancePhase,
  type ObservatorySnapshot,
} from "../../contracts";
import { formatPhaseLabel, formatSigned, formatSpeed, safeFinite } from "../format";
import {
  computeOrbitalFlightStats,
  formatApsisLabel,
  formatHudDistance,
  type OrbitalFlightStats,
} from "../orbitalStats";
import {
  RENDEZVOUS_BAR_MAX_WIDTH,
  RENDEZVOUS_BAR_MIN_WIDTH,
  RENDEZVOUS_BLOCK_ANCHORS,
  RENDEZVOUS_SEQUENCE_ORDER,
  type RendezvousSequenceId,
  type RendezvousTopicId,
  type RendezvousTrackId,
} from "./rendezvousWhiteboardSource";
import type {
  WhiteboardItemPatch,
  WhiteboardLookPatch,
  WhiteboardModuleBindingResult,
} from "./whiteboardTypes";

/** Canonical baseline subtitles for every orbital track block (matching `.arconis`). */
export const RENDEZVOUS_BASE_SUBTITLES: Readonly<Record<RendezvousTrackId, string>> = {
  orb_csm_track: "Circular 110 km · Target Orbit",
  orb_p12: "18.3 × 87 km · RS-18 APS",
  orb_csi: "Raise Perilune · Start Catch-Up",
  orb_cdh: "Lock Δh = 27.8 km Coelliptic",
  orb_phase: "Lower = Faster! Overtake Below",
  orb_tpi: "26.6° LOS Elevation · 130° Transfer",
  orb_tpf: "Midcourse Trims · Manual Braking",
  orb_dock: "Latch Capture · Sample Transfer",
};

// ---------------------------------------------------------------------------
// Dark Mission Control Blueprint Looks
// ---------------------------------------------------------------------------

const LOOK_ORB_UPCOMING: WhiteboardLookPatch = {
  fill: "#0d1626",
  line: "#1e2d45",
  lineWidth: 2,
  textColor: "#8ba3c7",
  opacity: 72,
  bold: false,
  dashed: false,
};

const LOOK_ORB_DONE: WhiteboardLookPatch = {
  fill: "#091f1a",
  line: "#238a5e",
  lineWidth: 2,
  textColor: "#8fe6bc",
  opacity: 92,
  bold: false,
  dashed: false,
};

const LOOK_ORB_ACTIVE: WhiteboardLookPatch = {
  fill: "#0c2b3d",
  line: "#38e8ff",
  lineWidth: 3,
  textColor: "#eef4ff",
  opacity: 100,
  bold: true,
  dashed: false,
};

const LOOK_ORB_BURNING: WhiteboardLookPatch = {
  fill: "#2c1b09",
  line: "#ff9e2c",
  lineWidth: 3,
  textColor: "#eef4ff",
  opacity: 100,
  bold: true,
  dashed: false,
};

const LOOK_CSM_IDLE: WhiteboardLookPatch = {
  fill: "#131833",
  line: "#6c56b8",
  lineWidth: 2,
  textColor: "#d9ccff",
  opacity: 88,
  bold: false,
  dashed: false,
};

const LOOK_CSM_ACTIVE: WhiteboardLookPatch = {
  fill: "#1c163b",
  line: "#a78bfa",
  lineWidth: 3,
  textColor: "#eef4ff",
  opacity: 100,
  bold: true,
  dashed: false,
};

// ---------------------------------------------------------------------------
// Formatting & Geometry Helpers
// ---------------------------------------------------------------------------

function clamp01(value: number): number {
  const safe = safeFinite(value, 0);
  if (safe <= 0) return 0;
  if (safe >= 1) return 1;
  return safe;
}

function formatPeriodMin(periodSec: number | null): string {
  if (periodSec === null || !Number.isFinite(periodSec) || periodSec <= 0) {
    return "--";
  }
  const mins = periodSec / 60;
  if (mins >= 1000) {
    return `${(mins / 60).toFixed(1)} hr`;
  }
  return `${mins.toFixed(1)} min`;
}

function formatEccentricity(ecc: number | null): string {
  if (ecc === null || !Number.isFinite(ecc)) {
    return "--";
  }
  return ecc.toFixed(4);
}

function formatInclination(incDeg: number | null, isRetrograde: boolean): string {
  if (incDeg === null || !Number.isFinite(incDeg)) {
    return "--";
  }
  const dir = isRetrograde ? "RETROGRADE · Westward" : "PROGRADE · Eastward";
  return `${incDeg.toFixed(1)}° (${dir})`;
}

function formatSpecificEnergyMj(energyM2PerS2: number): string {
  const mj = safeFinite(energyM2PerS2, 0) / 1_000_000;
  return `${formatSigned(mj, 2)} MJ/kg`;
}

function formatKilometers(meters: number): string {
  const km = safeFinite(meters, 0) / 1000;
  if (Math.abs(km) >= 1000) {
    return `${Math.round(km).toLocaleString("en-US")} km`;
  }
  return `${km.toFixed(1)} km`;
}

function buildAdaptiveBarPatch(
  frac: number,
  fullLabel: string,
  midLabel: string,
  fillColor: string,
  inactiveOpacity = 42
): WhiteboardItemPatch {
  const clamped = clamp01(frac);
  const width = Math.round(
    RENDEZVOUS_BAR_MIN_WIDTH + (RENDEZVOUS_BAR_MAX_WIDTH - RENDEZVOUS_BAR_MIN_WIDTH) * clamped
  );
  const pct = Math.round(clamped * 100);
  // Arconis bold mono 11px estimates ~7.16 px/char + 12px horizontal padding; use 7.8 px/char + 24px
  // margin so every width tier stays strictly single-line with zero layout overflow across 0%..100%.
  const minFullWidth = Math.max(165, Math.ceil(fullLabel.length * 7.8) + 24);
  const minMidWidth = Math.max(96, Math.ceil(midLabel.length * 7.8) + 24);
  const name =
    width >= minFullWidth
      ? fullLabel
      : width >= minMidWidth
        ? midLabel
        : width >= 52
          ? `${pct}%`
          : "";
  return {
    hidden: false,
    width,
    name,
    look: {
      fill: fillColor,
      line: fillColor,
      textColor: "#05070b",
      opacity: clamped > 1e-3 ? 100 : inactiveOpacity,
      bold: true,
    },
  };
}

// ---------------------------------------------------------------------------
// Phase & Sequence Resolution
// ---------------------------------------------------------------------------

/** Resolve which lower-track coelliptic sequence step corresponds to an ascent phase. */
export function resolveRendezvousSequenceId(
  phase: GuidancePhase,
  ascent: AscentRendezvousTelemetry | null | undefined
): RendezvousSequenceId | null {
  switch (phase) {
    case "SURFACE_STAY":
    case "ASCENT_BURN":
      return "orb_p12";
    case "CSI_BURN":
      return "orb_csi";
    case "CDH_BURN":
      return "orb_cdh";
    case "ASCENT_ORBIT": {
      if (ascent?.activeManeuver === "CSI") return "orb_csi";
      if (ascent?.activeManeuver === "CDH") return "orb_cdh";
      if (ascent?.activeManeuver === "TPI") return "orb_tpi";
      if (ascent?.activeManeuver === "TPF") return "orb_tpf";
      return "orb_phase";
    }
    case "TPI_BURN":
      return "orb_tpi";
    case "TPF_BRAKING":
      return "orb_tpf";
    case "LUNAR_DOCKING":
    case "DOCKED_LUNAR_ORBIT":
      return "orb_dock";
    default:
      return null;
  }
}

function isPostRendezvousPhase(phase: GuidancePhase): boolean {
  switch (phase) {
    case "LM_JETTISON":
    case "TEI_BURN":
    case "TRANSEARTH_COAST":
    case "MCC_RETURN_BURN":
    case "SM_JETTISON":
    case "ENTRY_INTERFACE":
    case "ENTRY_PLASMA":
    case "DROGUE_DEPLOY":
    case "MAIN_CHUTES":
    case "SPLASHDOWN":
      return true;
    default:
      return false;
  }
}

function resolveDominantBody(snapshot: ObservatorySnapshot): CelestialBodyId {
  if (snapshot.cislunar) {
    return snapshot.cislunar.dominantBody;
  }
  if (snapshot.reentry) {
    const earthDistanceM = Math.max(
      EARTH_RADIUS,
      safeFinite(snapshot.reentry.earthDistanceM, EARTH_RADIUS)
    );
    const moonDistanceM = Math.max(MOON_RADIUS, Math.abs(EARTH_MOON_DISTANCE_M - earthDistanceM));
    return moonDistanceM <= LUNAR_SOI_RADIUS_M ? "MOON" : "EARTH";
  }
  return snapshot.stage.frame.bodyId;
}

interface BodyDistances {
  readonly earthDistanceM: number;
  readonly moonDistanceM: number;
  readonly insideLunarSoi: boolean;
  readonly soiProgressFrac: number;
}

function resolveBodyDistances(
  snapshot: ObservatorySnapshot,
  stats: OrbitalFlightStats,
  dominantBody: CelestialBodyId
): BodyDistances {
  if (snapshot.cislunar) {
    const earthDistanceM = Math.max(
      EARTH_RADIUS,
      safeFinite(snapshot.cislunar.earthDistanceM, EARTH_RADIUS)
    );
    const moonDistanceM = Math.max(
      MOON_RADIUS,
      safeFinite(snapshot.cislunar.moonDistanceM, EARTH_MOON_DISTANCE_M)
    );
    const insideLunarSoi = moonDistanceM <= LUNAR_SOI_RADIUS_M;
    const soiProgressFrac = computeSoiProgressFrac(moonDistanceM);
    return { earthDistanceM, moonDistanceM, insideLunarSoi, soiProgressFrac };
  }

  if (snapshot.reentry) {
    const earthDistanceM = Math.max(
      EARTH_RADIUS,
      safeFinite(snapshot.reentry.earthDistanceM, EARTH_RADIUS + Math.max(0, stats.altitudeM))
    );
    const moonDistanceM = Math.max(MOON_RADIUS, Math.abs(EARTH_MOON_DISTANCE_M - earthDistanceM));
    const insideLunarSoi = moonDistanceM <= LUNAR_SOI_RADIUS_M;
    const soiProgressFrac = computeSoiProgressFrac(moonDistanceM);
    return { earthDistanceM, moonDistanceM, insideLunarSoi, soiProgressFrac };
  }

  if (dominantBody === "MOON") {
    const moonDistanceM = MOON_RADIUS + Math.max(0, safeFinite(stats.altitudeM, 0));
    return {
      earthDistanceM: EARTH_MOON_DISTANCE_M,
      moonDistanceM,
      insideLunarSoi: true,
      soiProgressFrac: computeSoiProgressFrac(moonDistanceM),
    };
  }

  // Earth launch / parking orbit
  const earthDistanceM = EARTH_RADIUS + Math.max(0, safeFinite(stats.altitudeM, 0));
  const moonDistanceM = Math.max(LUNAR_SOI_RADIUS_M, EARTH_MOON_DISTANCE_M - earthDistanceM);
  return {
    earthDistanceM,
    moonDistanceM,
    insideLunarSoi: false,
    soiProgressFrac: computeSoiProgressFrac(moonDistanceM),
  };
}

function computeSoiProgressFrac(moonDistanceM: number): number {
  const safeDist = Math.max(MOON_RADIUS, safeFinite(moonDistanceM, EARTH_MOON_DISTANCE_M));
  if (safeDist > LUNAR_SOI_RADIUS_M) {
    const span = Math.max(1, EARTH_MOON_DISTANCE_M - LUNAR_SOI_RADIUS_M);
    return clamp01((EARTH_MOON_DISTANCE_M - safeDist) / span) * 0.75;
  }
  const innerSpan = Math.max(1, LUNAR_SOI_RADIUS_M - MOON_RADIUS);
  return 0.75 + 0.25 * clamp01((LUNAR_SOI_RADIUS_M - safeDist) / innerSpan);
}

function resolveFocusAndSlide(
  snapshot: ObservatorySnapshot,
  activeSeqId: RendezvousSequenceId | null
): {
  readonly activeFocusId: string;
  readonly activeTopicId: RendezvousTopicId;
  readonly activeSlideId: string;
} {
  if (activeSeqId) {
    switch (activeSeqId) {
      case "orb_p12":
        return {
          activeFocusId: "orb_p12",
          activeTopicId: "topic_lambert",
          activeSlideId: "slide_orb_coelliptic",
        };
      case "orb_csi":
      case "orb_cdh":
        return {
          activeFocusId: activeSeqId,
          activeTopicId: "topic_coelliptic",
          activeSlideId: "slide_orb_coelliptic",
        };
      case "orb_phase":
        return {
          activeFocusId: "orb_phase",
          activeTopicId: "topic_phasing",
          activeSlideId: "slide_orb_phasing",
        };
      case "orb_tpi":
      case "orb_tpf":
      case "orb_dock":
        return {
          activeFocusId: activeSeqId,
          activeTopicId: "topic_lambert",
          activeSlideId: "slide_orb_tpi",
        };
    }
  }

  switch (snapshot.stage.id) {
    case "LAUNCH_TLI":
      return {
        activeFocusId: snapshot.phase === "EARTH_ORBIT" ? "orb_ledger_frame" : "topic_lambert",
        activeTopicId: snapshot.phase === "EARTH_ORBIT" ? "topic_phasing" : "topic_lambert",
        activeSlideId: snapshot.phase === "EARTH_ORBIT" ? "slide_orb_ledger" : "slide_orb_tpi",
      };
    case "CISLUNAR_LOI":
      return {
        activeFocusId: snapshot.phase === "LUNAR_ORBIT" ? "orb_csm_track" : "topic_soi",
        activeTopicId: "topic_soi",
        activeSlideId: "slide_orb_soi",
      };
    case "POWERED_DESCENT":
      return {
        activeFocusId: "orb_ledger_frame",
        activeTopicId: "topic_phasing",
        activeSlideId: "slide_orb_ledger",
      };
    case "TEI_REENTRY_SPLASHDOWN":
      return {
        activeFocusId:
          snapshot.phase === "TEI_BURN" ||
          snapshot.phase === "TRANSEARTH_COAST" ||
          snapshot.phase === "MCC_RETURN_BURN"
            ? "topic_soi"
            : "orb_ledger_frame",
        activeTopicId: "topic_soi",
        activeSlideId:
          snapshot.phase === "TEI_BURN" ||
          snapshot.phase === "TRANSEARTH_COAST" ||
          snapshot.phase === "MCC_RETURN_BURN"
            ? "slide_orb_soi"
            : "slide_orb_ledger",
      };
    default:
      return {
        activeFocusId: "orb_p12",
        activeTopicId: "topic_coelliptic",
        activeSlideId: "slide_orb_overview",
      };
  }
}

// ---------------------------------------------------------------------------
// Baseline Null-Snapshot Builder
// ---------------------------------------------------------------------------

function buildNullRendezvousBindings(): WhiteboardModuleBindingResult {
  const patches: Record<string, WhiteboardItemPatch> = {};

  patches.orb_csm_track = {
    look: LOOK_CSM_IDLE,
    subtitle: RENDEZVOUS_BASE_SUBTITLES.orb_csm_track,
  };

  for (const id of RENDEZVOUS_SEQUENCE_ORDER) {
    patches[id] = {
      look: LOOK_ORB_UPCOMING,
      subtitle: RENDEZVOUS_BASE_SUBTITLES[id],
    };
  }

  const p12Anchor = RENDEZVOUS_BLOCK_ANCHORS.orb_p12;
  patches.orb_live_marker = {
    x: p12Anchor.x,
    y: p12Anchor.markerY,
    name: "LIVE · STANDBY",
    look: { fill: "#38e8ff", line: "#eef4ff", textColor: "#05070b", bold: true },
  };

  patches.orb_live_banner = {
    name: "LIVE ORBITAL TELEMETRY · STANDBY · TARGET CSM 110 km · COELLIPTIC Δh 27.8 km · TPI 26.6°",
  };

  patches.orb_regime_card = {
    name: [
      "### DOMINANT BODY & SOI REGIME",
      "- **Dominant Body:** Moon (Lunar SOI Nominal)",
      "- **Orbital Regime:** ORBITAL",
      "- **Moon Distance:** 1,847 km (SOI Boundary: 66,183 km)",
      "- **Earth Distance:** 384,400 km",
      "- **Local Gravity g:** 1.44 m/s²  ·  **Specific Energy:** -1.33 MJ/kg",
    ].join("\n"),
  };

  patches.orb_apsides_card = {
    name: [
      "### OSCULATING KEPLERIAN ELEMENTS",
      "- **Apoapsis (Ap):** 110.0 km  ·  **Periapsis (Pe):** 110.0 km",
      "- **Eccentricity (e):** 0.0000  ·  **Period (T):** 118.8 min",
      "- **Semi-Major Axis (a):** 1,847.4 km",
      "- **Inclination:** 180.0° (RETROGRADE · Westward)",
      "- **Inertial Speed:** 1,629.1 m/s  ·  **Vertical Speed:** +0.0 m/s",
    ].join("\n"),
  };

  patches.orb_radar_card = {
    name: [
      "### LM RENDEZVOUS RADAR & COELLIPTIC LOCK",
      "- **Radar Lock:** STANDBY (Awaiting Simulation)",
      "- **Slant Range to CSM:** --  ·  **Range Rate:** --",
      "- **Altitude Separation Δh:** -- (Target: 27.8 km Coelliptic)",
      "- **CSM LOS Elevation:** -- (Target: 26.6° TPI Trigger)",
      "- **CSM Phase Ahead:** --  ·  **Active Maneuver:** NONE",
    ].join("\n"),
  };

  patches.bar_orb_elev = buildAdaptiveBarPatch(0, "TPI EL 0% · 0.0° / 26.6°", "EL 0%", "#ff9e2c");
  patches.bar_orb_soi = buildAdaptiveBarPatch(
    0.97,
    "LUNAR SOI 97% · 1,847 km (MOON SOI)",
    "SOI 97%",
    "#38e8ff"
  );

  patches.live_coelliptic_note = {
    name: "LIVE COELLIPTIC STATUS · Δh: -- (Target 27.8 km) · CSM EL: -- (Target 26.6°) · Radar: STANDBY",
  };

  patches.live_soi_note = {
    name: "LIVE 3-BODY SOI STATUS · Dominant: Moon · Moon Dist: 1,847 km (Inside 66,183 km SOI) · Earth Dist: 384,400 km",
  };

  return {
    patches,
    activeFocusId: "orb_p12",
    activeTopicId: "topic_coelliptic",
    activeSlideId: "slide_orb_overview",
    recommendedLab: "rendezvous-phasing",
  };
}

// ---------------------------------------------------------------------------
// Main Live Telemetry Patch Adapter
// ---------------------------------------------------------------------------

/**
 * Compute live Arconis whiteboard patches and navigation targets for Module 03
 * from the current Perilune simulation snapshot. Pure and deterministic.
 */
export function buildRendezvousWhiteboardPatches(
  snapshot: ObservatorySnapshot | null
): WhiteboardModuleBindingResult {
  if (!snapshot) {
    return buildNullRendezvousBindings();
  }

  const stats = computeOrbitalFlightStats(
    snapshot.vehicle,
    snapshot.klumpp.targetPosEnuM,
    snapshot.stage.frame,
    snapshot.launch ?? null,
    snapshot.cislunar ?? null,
    snapshot.phase,
    snapshot.ascent ?? null,
    snapshot.reentry ?? null
  );

  const patches: Record<string, WhiteboardItemPatch> = {};
  const ascent = snapshot.ascent ?? null;
  const activeSeqId = resolveRendezvousSequenceId(snapshot.phase, ascent);
  const postRendezvous = isPostRendezvousPhase(snapshot.phase);
  const engineBurning = stats.propulsion.thrustN > 50;
  const dominantBody = resolveDominantBody(snapshot);
  const bodyName = dominantBody === "MOON" ? "Moon" : "Earth";
  const distances = resolveBodyDistances(snapshot, stats, dominantBody);
  const phaseLabel = formatPhaseLabel(snapshot.phase);

  // 1. Upper CSM-107 Columbia Track (always emits canonical or live subtitle)
  const csmActive =
    activeSeqId !== null ||
    snapshot.phase === "LUNAR_ORBIT" ||
    snapshot.phase === "LM_UNDOCKING" ||
    snapshot.phase === "DOI_BURN" ||
    snapshot.stage.id === "POWERED_DESCENT";
  const csmAltKm = ascent
    ? safeFinite(ascent.csmAltitudeM, LM_ASCENT_SPEC.nominalCsmOrbitAltM) / 1000
    : 110;
  patches.orb_csm_track = {
    look: csmActive ? LOOK_CSM_ACTIVE : LOOK_CSM_IDLE,
    subtitle: ascent
      ? `Circular ${csmAltKm.toFixed(1)} km · Range ${formatHudDistance(ascent.csmRangeM)} · EL ${safeFinite(ascent.csmElevationDeg, 0).toFixed(1)}°`
      : RENDEZVOUS_BASE_SUBTITLES.orb_csm_track,
  };

  // 2. Lower Coelliptic Rendezvous Sequence (always emit defined subtitle on EVERY orb_* node!)
  const activeIdx = activeSeqId ? RENDEZVOUS_SEQUENCE_ORDER.indexOf(activeSeqId) : -1;
  for (let i = 0; i < RENDEZVOUS_SEQUENCE_ORDER.length; i += 1) {
    const id = RENDEZVOUS_SEQUENCE_ORDER[i];
    if (postRendezvous) {
      patches[id] = {
        look: LOOK_ORB_DONE,
        subtitle: RENDEZVOUS_BASE_SUBTITLES[id],
      };
    } else if (activeIdx >= 0 && i < activeIdx) {
      patches[id] = {
        look: LOOK_ORB_DONE,
        subtitle: RENDEZVOUS_BASE_SUBTITLES[id],
      };
    } else if (activeIdx >= 0 && i === activeIdx) {
      const liveSub = buildActiveRendezvousSubtitle(id, snapshot, stats, ascent);
      patches[id] = {
        look: engineBurning ? LOOK_ORB_BURNING : LOOK_ORB_ACTIVE,
        subtitle: liveSub,
      };
    } else {
      patches[id] = {
        look: LOOK_ORB_UPCOMING,
        subtitle: RENDEZVOUS_BASE_SUBTITLES[id],
      };
    }
  }

  // 3. Live Marker & Status Banner
  const markerAnchorId: RendezvousTrackId = activeSeqId
    ? activeSeqId
    : postRendezvous
      ? "orb_dock"
      : "orb_p12";
  const markerAnchor = RENDEZVOUS_BLOCK_ANCHORS[markerAnchorId];
  patches.orb_live_marker = {
    x: markerAnchor.x,
    y: markerAnchor.markerY,
    name: `LIVE · ${phaseLabel}`,
    look: engineBurning
      ? { fill: "#ff9e2c", line: "#eef4ff", textColor: "#05070b", bold: true }
      : { fill: "#38e8ff", line: "#eef4ff", textColor: "#05070b", bold: true },
  };

  const apLabel = formatApsisLabel(stats.apoapsisM, "Ap", stats.orbitRegime);
  const peLabel = formatApsisLabel(stats.periapsisM, "Pe", stats.orbitRegime);
  const periodLabel = formatPeriodMin(stats.periodSec);
  const csmBannerSnippet = ascent
    ? `CSM ${formatHudDistance(ascent.csmRangeM)} · EL ${safeFinite(ascent.csmElevationDeg, 0).toFixed(1)}°`
    : `MOON ${formatKilometers(distances.moonDistanceM)}`;

  patches.orb_live_banner = {
    name: `LIVE ORBITAL TELEMETRY · ${bodyName.toUpperCase()} · ${stats.orbitRegime} · Ap ${apLabel} / Pe ${peLabel} · T ${periodLabel} · ${csmBannerSnippet}`,
  };

  // 4. Live Orbital Elements & Rendezvous Radar Ledger Cards
  const soiStatusTag = distances.insideLunarSoi
    ? "INSIDE 66,183 km LUNAR SOI"
    : `${formatKilometers(Math.max(0, distances.moonDistanceM - LUNAR_SOI_RADIUS_M))} outside Lunar SOI`;

  patches.orb_regime_card = {
    name: [
      "### DOMINANT BODY & SOI REGIME",
      `- **Dominant Body:** ${bodyName} (${distances.insideLunarSoi ? "Lunar SOI" : "Earth SOI"})`,
      `- **Orbital Regime:** ${stats.orbitRegime}  ·  **Phase:** ${phaseLabel}`,
      `- **Moon Distance:** ${formatKilometers(distances.moonDistanceM)} (${soiStatusTag})`,
      `- **Earth Distance:** ${formatKilometers(distances.earthDistanceM)}`,
      `- **Local Gravity g:** ${safeFinite(stats.localGravityMps2, 0).toFixed(2)} m/s²  ·  **Specific Energy:** ${formatSpecificEnergyMj(stats.specificEnergyM2PerS2)}`,
    ].join("\n"),
  };

  const smaLabel =
    stats.semiMajorAxisM !== null && Number.isFinite(stats.semiMajorAxisM)
      ? formatKilometers(stats.semiMajorAxisM)
      : "--";

  patches.orb_apsides_card = {
    name: [
      "### OSCULATING KEPLERIAN ELEMENTS",
      `- **Apoapsis (Ap):** ${apLabel}  ·  **Periapsis (Pe):** ${peLabel}`,
      `- **Eccentricity (e):** ${formatEccentricity(stats.eccentricity)}  ·  **Period (T):** ${periodLabel}`,
      `- **Semi-Major Axis (a):** ${smaLabel}`,
      `- **Inclination:** ${formatInclination(stats.inclinationDeg, stats.isRetrograde)}`,
      `- **Inertial Speed:** ${formatSpeed(stats.inertialSpeedMps)}  ·  **Vertical Speed:** ${formatSpeed(stats.verticalSpeedMps, true)}`,
    ].join("\n"),
  };

  if (ascent) {
    const radarLockText = ascent.docked
      ? "HARD DOCKED (Capture Complete)"
      : ascent.radarLocked
        ? "LOCKED · X-Band Transponder"
        : "SEARCH / STANDBY";
    const deltaHKm = safeFinite(ascent.deltaAltitudeM, 0) / 1000;
    const elevDeg = safeFinite(ascent.csmElevationDeg, 0);
    const phaseDeg = safeFinite(ascent.csmPhaseAngleDeg, 0);
    const rangeRate = safeFinite(ascent.csmRangeRateMps, 0);

    patches.orb_radar_card = {
      name: [
        "### LM RENDEZVOUS RADAR & COELLIPTIC LOCK",
        `- **Radar Lock:** ${radarLockText}`,
        `- **Slant Range to CSM:** ${formatHudDistance(ascent.csmRangeM)}  ·  **Range Rate:** ${formatSpeed(rangeRate, true)}`,
        `- **Altitude Separation Δh:** ${deltaHKm.toFixed(1)} km (Target: 27.8 km Coelliptic)`,
        `- **CSM LOS Elevation:** ${elevDeg.toFixed(1)}° (Target: 26.6° TPI Trigger)`,
        `- **CSM Phase Ahead:** ${formatSigned(phaseDeg, 1)}°  ·  **Active Maneuver:** ${ascent.activeManeuver}`,
      ].join("\n"),
    };
  } else {
    const radarStandbyReason = postRendezvous
      ? "COMPLETE (LM Jettisoned · Earth Return)"
      : snapshot.stage.id === "POWERED_DESCENT"
        ? "STANDBY (Powered Descent — Landing Radar Active)"
        : "STANDBY (Awaiting Lunar Ascent Stage 4)";

    patches.orb_radar_card = {
      name: [
        "### LM RENDEZVOUS RADAR & COELLIPTIC LOCK",
        `- **Radar Lock:** ${radarStandbyReason}`,
        `- **Slant Range to CSM:** --  ·  **Range Rate:** --`,
        `- **Altitude Separation Δh:** -- (Target: 27.8 km Coelliptic)`,
        `- **CSM LOS Elevation:** -- (Target: 26.6° TPI Trigger)`,
        `- **CSM Phase Ahead:** --  ·  **Active Maneuver:** NONE`,
      ].join("\n"),
    };
  }

  // 5. Width-Adaptive Progress Bars (`bar_orb_elev`, `bar_orb_soi`)
  if (ascent) {
    const elevDeg = safeFinite(ascent.csmElevationDeg, 0);
    const tpiReached =
      ascent.docked ||
      snapshot.phase === "TPI_BURN" ||
      snapshot.phase === "TPF_BRAKING" ||
      snapshot.phase === "LUNAR_DOCKING" ||
      snapshot.phase === "DOCKED_LUNAR_ORBIT";
    const elevFrac = tpiReached ? 1 : clamp01(elevDeg / LM_ASCENT_SPEC.tpiElevationDeg);
    const elevPct = Math.round(elevFrac * 100);
    const elevLabel = tpiReached
      ? `TPI EL ${elevPct}% · ${elevDeg.toFixed(1)}° (TPI)`
      : `TPI EL ${elevPct}% · ${elevDeg.toFixed(1)}° / 26.6°`;
    const elevColor = tpiReached || elevFrac >= 0.94 ? "#32f59a" : "#ff9e2c";
    patches.bar_orb_elev = buildAdaptiveBarPatch(elevFrac, elevLabel, `EL ${elevPct}%`, elevColor);
  } else if (postRendezvous) {
    patches.bar_orb_elev = buildAdaptiveBarPatch(
      1,
      "TPI EL 100% · RENDEZVOUS COMPLETE",
      "EL 100%",
      "#32f59a"
    );
  } else {
    patches.bar_orb_elev = buildAdaptiveBarPatch(0, "TPI EL 0% · STANDBY", "EL 0%", "#ff9e2c");
  }

  const soiPct = Math.round(distances.soiProgressFrac * 100);
  const soiBarLabel = distances.insideLunarSoi
    ? `LUNAR SOI ${soiPct}% · ${formatHudDistance(distances.moonDistanceM)} (MOON SOI)`
    : `LUNAR SOI ${soiPct}% · ${formatHudDistance(distances.moonDistanceM)}`;
  const soiBarColor = distances.insideLunarSoi ? "#32f59a" : "#38e8ff";
  patches.bar_orb_soi = buildAdaptiveBarPatch(
    distances.soiProgressFrac,
    soiBarLabel,
    `SOI ${soiPct}%`,
    soiBarColor
  );

  // 6. Live Deep-Dive Concept Notes (`live_coelliptic_note`, `live_soi_note`)
  if (ascent) {
    const deltaHKm = safeFinite(ascent.deltaAltitudeM, 0) / 1000;
    const elevDeg = safeFinite(ascent.csmElevationDeg, 0);
    const phaseDeg = safeFinite(ascent.csmPhaseAngleDeg, 0);
    const tpiDelta = Math.abs(elevDeg - LM_ASCENT_SPEC.tpiElevationDeg);
    const windowTag = ascent.docked
      ? "DOCKED"
      : tpiDelta <= 1.5 && phaseDeg >= 0
        ? "TPI WINDOW OPEN!"
        : ascent.radarLocked
          ? "RADAR LOCKED"
          : "TRACKING";
    patches.live_coelliptic_note = {
      name: `LIVE COELLIPTIC STATUS · Δh: ${deltaHKm.toFixed(1)} km (Target 27.8 km) · CSM EL: ${elevDeg.toFixed(1)}° (Target 26.6°) · Phase ${formatSigned(phaseDeg, 1)}° · ${windowTag}`,
    };
  } else {
    patches.live_coelliptic_note = {
      name: postRendezvous
        ? "LIVE COELLIPTIC STATUS · Rendezvous & Lunar Orbit Hard Dock COMPLETE · Returning to Earth"
        : `LIVE COELLIPTIC STATUS · Phase ${phaseLabel} · Target Δh 27.8 km & 26.6° TPI activate in Lunar Ascent Stage 4`,
    };
  }

  patches.live_soi_note = {
    name: `LIVE 3-BODY SOI STATUS · Dominant: ${bodyName} · Moon Dist: ${formatKilometers(distances.moonDistanceM)} (${distances.insideLunarSoi ? "Inside" : "Outside"} 66,183 km SOI) · Earth Dist: ${formatKilometers(distances.earthDistanceM)}`,
  };

  const nav = resolveFocusAndSlide(snapshot, activeSeqId);
  return {
    patches,
    activeFocusId: nav.activeFocusId,
    activeTopicId: nav.activeTopicId,
    activeSlideId: nav.activeSlideId,
    recommendedLab: "rendezvous-phasing",
  };
}

function buildActiveRendezvousSubtitle(
  id: RendezvousSequenceId,
  snapshot: ObservatorySnapshot,
  stats: OrbitalFlightStats,
  ascent: AscentRendezvousTelemetry | null
): string {
  if (!ascent) {
    return `${formatPhaseLabel(snapshot.phase)} · ${formatHudDistance(stats.altitudeM)}`;
  }
  const deltaHKm = safeFinite(ascent.deltaAltitudeM, 0) / 1000;
  const elevDeg = safeFinite(ascent.csmElevationDeg, 0);
  const rangeStr = formatHudDistance(ascent.csmRangeM);
  const vgo = safeFinite(ascent.velocityToGoMps, 0);

  switch (id) {
    case "orb_p12":
      return ascent.apsIgnited
        ? `APS FIRING · Alt ${formatHudDistance(stats.altitudeM)} · Vgo ${vgo.toFixed(0)} m/s`
        : `${formatPhaseLabel(snapshot.phase)} · Alt ${formatHudDistance(stats.altitudeM)}`;
    case "orb_csi":
      return `CSI · Pe ${(safeFinite(ascent.lunarOrbitPeriluneAltM, 0) / 1000).toFixed(1)} km · Δh ${deltaHKm.toFixed(1)} km`;
    case "orb_cdh":
      return `CDH · Δh ${deltaHKm.toFixed(1)} km (Target 27.8 km)`;
    case "orb_phase":
      return `Δh ${deltaHKm.toFixed(1)} km · EL ${elevDeg.toFixed(1)}° / 26.6°`;
    case "orb_tpi":
      return `TPI · EL ${elevDeg.toFixed(1)}° · Range ${rangeStr}`;
    case "orb_tpf":
      return `TPF · Range ${rangeStr} · ${formatSpeed(ascent.csmRangeRateMps, true)}`;
    case "orb_dock":
      return ascent.docked
        ? "HARD DOCKED · Latches Locked"
        : `Docking · Range ${rangeStr} · ${formatSpeed(ascent.csmRangeRateMps, true)}`;
  }
}
