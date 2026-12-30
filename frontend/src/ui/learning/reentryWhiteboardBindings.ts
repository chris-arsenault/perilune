/**
 * Pure telemetry-to-whiteboard patch adapter for Perilune's Module 04:
 * Apollo 11 Reentry Corridor & Energy Management Whiteboard.
 *
 * Transforms any `ObservatorySnapshot` (or `null` standby default) into a
 * structurally compatible `WhiteboardModuleBindingResult` updating the 3-way
 * entry corridor sequence, live spacecraft marker, thermal/aero/ELS ledger
 * cards, width-adaptive telemetry bars, and deep-dive concept callout notes.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  CM_REENTRY_SPEC,
  type GuidancePhase,
  type ObservatorySnapshot,
  type ReentryTelemetry,
} from "../../contracts";
import { formatGet, formatPhaseLabel, safeFinite } from "../format";
import {
  ENT_BAR_MAX_WIDTH,
  ENT_BAR_MIN_WIDTH,
  REENTRY_SEQUENCE_ANCHORS,
  REENTRY_SEQUENCE_ORDER,
  type ReentrySequenceId,
} from "./reentryWhiteboardSource";
import type {
  WhiteboardItemPatch,
  WhiteboardLookPatch,
  WhiteboardModuleBindingResult,
} from "./whiteboardTypes";

/** Canonical baseline subtitles for every `ent_*` sequence/fork block (matching `.arconis`). */
export const REENTRY_BASE_SUBTITLES: Readonly<Record<ReentrySequenceId, string>> = {
  ent_tei: "SPS Escape · Homeward",
  ent_tec: "60 hr · Corridor Trim",
  ent_sm_jet: "P62 · Expose AVCOAT Shield",
  ent_ei: "400,000 ft / 121.9 km · 11.0 km/s",
  ent_skip: "γ > -5.3° · Skip-Out to Space",
  ent_plasma: "L/D 0.30 · ~2,700 K · S-Band Blackout",
  ent_steep: "γ < -7.7° · >12 G Overload",
  ent_drogue: "24,000 ft · 2× Conical Ribbon",
  ent_mains: "10,000 ft · 3× Ringsail",
  ent_splash: "USS Hornet CV-12",
};

/** Topic frame IDs on the Reentry Corridor Whiteboard. */
export type ReentryTopicId = "topic_energy" | "topic_corridor" | "topic_lifting" | "topic_els";

// ---------------------------------------------------------------------------
// Dark Mission Control Blueprint Looks
// ---------------------------------------------------------------------------

const LOOK_SEQ_UPCOMING: WhiteboardLookPatch = {
  fill: "#0d1626",
  line: "#1e2d45",
  lineWidth: 2,
  textColor: "#8ba3c7",
  opacity: 72,
  bold: false,
  dashed: false,
};

const LOOK_SEQ_DONE: WhiteboardLookPatch = {
  fill: "#091f1a",
  line: "#238a5e",
  lineWidth: 2,
  textColor: "#8fe6bc",
  opacity: 90,
  bold: false,
  dashed: false,
};

const LOOK_SEQ_ACTIVE: WhiteboardLookPatch = {
  fill: "#0c2b3d",
  line: "#38e8ff",
  lineWidth: 3,
  textColor: "#eef4ff",
  opacity: 100,
  bold: true,
  dashed: false,
};

const LOOK_SEQ_THERMAL_ACTIVE: WhiteboardLookPatch = {
  fill: "#2c1b09",
  line: "#ff9e2c",
  lineWidth: 3,
  textColor: "#eef4ff",
  opacity: 100,
  bold: true,
  dashed: false,
};

const LOOK_HAZARD_IDLE: WhiteboardLookPatch = {
  fill: "#1b0f17",
  line: "#692432",
  lineWidth: 2,
  textColor: "#b88791",
  opacity: 78,
  bold: false,
  dashed: true,
};

const LOOK_HAZARD_ALERT: WhiteboardLookPatch = {
  fill: "#3a0e18",
  line: "#ff4655",
  lineWidth: 3,
  textColor: "#ffe4e8",
  opacity: 100,
  bold: true,
  dashed: false,
};

// ---------------------------------------------------------------------------
// Formatting & Clamping Helpers
// ---------------------------------------------------------------------------

function clamp01(value: number): number {
  const safe = safeFinite(value, 0);
  if (safe <= 0) return 0;
  if (safe >= 1) return 1;
  return safe;
}

function formatKmOrM(meters: number): string {
  const m = Math.max(0, safeFinite(meters, 0));
  if (m >= 100_000) {
    return `${Math.round(m / 1000).toLocaleString("en-US")} km`;
  }
  if (m >= 1_000) {
    return `${(m / 1000).toFixed(1)} km`;
  }
  return `${Math.round(m)} m`;
}

function formatBankModeLabel(bankDeg: number): string {
  const abs = Math.abs(safeFinite(bankDeg, 0));
  if (abs <= 35) return "Lift-Up";
  if (abs >= 145) return "Lift-Down";
  return bankDeg >= 0 ? "Right Bank" : "Left Bank";
}

/** Map any mission `GuidancePhase` to the corresponding Reentry Whiteboard sequence block. */
export function resolveReentrySequenceIdForPhase(phase: GuidancePhase): ReentrySequenceId {
  switch (phase) {
    case "LM_JETTISON":
    case "TEI_BURN":
      return "ent_tei";
    case "TRANSEARTH_COAST":
    case "MCC_RETURN_BURN":
      return "ent_tec";
    case "SM_JETTISON":
      return "ent_sm_jet";
    case "ENTRY_INTERFACE":
      return "ent_ei";
    case "ENTRY_PLASMA":
      return "ent_plasma";
    case "DROGUE_DEPLOY":
      return "ent_drogue";
    case "MAIN_CHUTES":
      return "ent_mains";
    case "SPLASHDOWN":
      return "ent_splash";
    default:
      return "ent_tei";
  }
}

function resolveTopicAndSlide(
  seqId: ReentrySequenceId,
  skipAlert: boolean,
  steepAlert: boolean
): { readonly topicId: ReentryTopicId; readonly slideId: string } {
  if (skipAlert || steepAlert) {
    return { topicId: "topic_corridor", slideId: "slide_ent_corridor" };
  }
  switch (seqId) {
    case "ent_tei":
    case "ent_tec":
    case "ent_ei":
      return { topicId: "topic_corridor", slideId: "slide_ent_corridor" };
    case "ent_sm_jet":
      return { topicId: "topic_energy", slideId: "slide_ent_energy" };
    case "ent_plasma":
      return { topicId: "topic_lifting", slideId: "slide_ent_lifting" };
    case "ent_drogue":
    case "ent_mains":
    case "ent_splash":
      return { topicId: "topic_els", slideId: "slide_ent_els" };
    case "ent_skip":
    case "ent_steep":
      return { topicId: "topic_corridor", slideId: "slide_ent_corridor" };
  }
}

/** Build a width-adaptive horizontal telemetry gauge bar patch (`>= 165` full, `>= 52` compact, `< 52` `""`). */
function buildAdaptiveBarPatch(
  fraction: number,
  fullLabel: string,
  compactLabel: string,
  fill: string,
  textColor: string
): WhiteboardItemPatch {
  const frac = clamp01(fraction);
  const width = Math.round(ENT_BAR_MIN_WIDTH + (ENT_BAR_MAX_WIDTH - ENT_BAR_MIN_WIDTH) * frac);
  const name = width >= 165 ? fullLabel : width >= 52 ? compactLabel : "";
  return {
    hidden: false,
    width,
    name,
    look: {
      fill,
      line: fill,
      textColor,
      bold: true,
    },
  };
}

interface CorridorEvaluation {
  readonly gammaDeg: number;
  readonly gammaSource: "PREDICTED EI" | "LIVE FPA" | "TARGET";
  readonly inParachuteOrSplash: boolean;
  readonly skipHazard: boolean;
  readonly steepHazard: boolean;
  readonly statusLabel: string;
}

function evaluateCorridorStatus(
  phase: GuidancePhase,
  reentry: ReentryTelemetry | undefined
): CorridorEvaluation {
  const shallowLimit = CM_REENTRY_SPEC.corridorShallowGammaDeg; // -5.3
  const steepLimit = CM_REENTRY_SPEC.corridorSteepGammaDeg; // -7.7

  if (!reentry) {
    return {
      gammaDeg: CM_REENTRY_SPEC.targetEntryGammaDeg,
      gammaSource: "TARGET",
      inParachuteOrSplash: false,
      skipHazard: false,
      steepHazard: false,
      statusLabel: "NOMINAL TARGET WINDOW",
    };
  }

  const pred = reentry.predictedEntryGammaDeg;
  const fpa = reentry.flightPathAngleDeg;
  const hasPred = pred !== null && Number.isFinite(pred);
  const hasFpa = Number.isFinite(fpa);

  const inPreEntryOrEi =
    phase === "LM_JETTISON" ||
    phase === "TEI_BURN" ||
    phase === "TRANSEARTH_COAST" ||
    phase === "MCC_RETURN_BURN" ||
    phase === "SM_JETTISON" ||
    phase === "ENTRY_INTERFACE";

  const inEntryCorridorPhase = inPreEntryOrEi || phase === "ENTRY_PLASMA";
  const inParachuteOrSplash =
    phase === "DROGUE_DEPLOY" || phase === "MAIN_CHUTES" || phase === "SPLASHDOWN";

  const inPlasmaCorridorCheck =
    phase === "ENTRY_PLASMA" &&
    safeFinite(reentry.earthAltitudeM, 0) > 35_000 &&
    safeFinite(reentry.machNumber, 0) > 4.0;

  let gammaDeg = CM_REENTRY_SPEC.targetEntryGammaDeg;
  let gammaSource: CorridorEvaluation["gammaSource"] = "TARGET";

  if (hasPred) {
    gammaDeg = pred;
    gammaSource = "PREDICTED EI";
  } else if (hasFpa && (phase === "ENTRY_INTERFACE" || phase === "ENTRY_PLASMA")) {
    gammaDeg = fpa;
    gammaSource = "LIVE FPA";
  } else if (hasFpa && !inParachuteOrSplash) {
    gammaDeg = fpa;
    gammaSource = "LIVE FPA";
  }

  const gLoad = Math.max(0, safeFinite(reentry.gLoad, 0));
  const peakG = Math.max(gLoad, safeFinite(reentry.peakGLoad, 0));

  const checkAngle = hasPred || phase === "ENTRY_INTERFACE" || inPlasmaCorridorCheck;
  const skipHazard =
    inEntryCorridorPhase &&
    checkAngle &&
    (inPreEntryOrEi || inPlasmaCorridorCheck) &&
    gammaDeg > shallowLimit &&
    // Exclude pre-TEI lunar orbit where Earth FPA is not yet an Earth entry angle
    phase !== "LM_JETTISON";

  // Gate steepHazard strictly to entry phases so surviving a >12 G peak never locks focus on ent_steep under chutes/splashdown
  const steepHazard =
    inEntryCorridorPhase &&
    ((checkAngle &&
      (inPreEntryOrEi || inPlasmaCorridorCheck) &&
      gammaDeg < steepLimit &&
      phase !== "LM_JETTISON") ||
      gLoad > 12.0 ||
      peakG > 12.0);

  let statusLabel = "NOMINAL CAPTURE WINDOW";
  if (skipHazard) {
    statusLabel = "SKIP-OUT HAZARD (TOO SHALLOW)";
  } else if (steepHazard) {
    statusLabel = "STEEP G-OVERLOAD HAZARD";
  } else if (phase === "DROGUE_DEPLOY" || phase === "MAIN_CHUTES") {
    statusLabel = "ENTRY CAPTURED · ELS PARACHUTE DESCENT";
  } else if (phase === "SPLASHDOWN") {
    statusLabel = "SPLASHDOWN COMPLETE";
  }

  return {
    gammaDeg,
    gammaSource,
    inParachuteOrSplash,
    skipHazard,
    steepHazard,
    statusLabel,
  };
}

// ---------------------------------------------------------------------------
// Standby Default Builder (`snapshot === null` or pre-Stage-5 standby)
// ---------------------------------------------------------------------------

function buildStandbyBindings(snapshot: ObservatorySnapshot | null): WhiteboardModuleBindingResult {
  const patches: Record<string, WhiteboardItemPatch> = {};
  const activeSeqId: ReentrySequenceId = "ent_ei";

  for (const seqId of REENTRY_SEQUENCE_ORDER) {
    patches[seqId] = {
      look: seqId === activeSeqId ? LOOK_SEQ_ACTIVE : LOOK_SEQ_UPCOMING,
      subtitle: REENTRY_BASE_SUBTITLES[seqId],
    };
  }
  patches.ent_skip = {
    look: LOOK_HAZARD_IDLE,
    subtitle: REENTRY_BASE_SUBTITLES.ent_skip,
  };
  patches.ent_steep = {
    look: LOOK_HAZARD_IDLE,
    subtitle: REENTRY_BASE_SUBTITLES.ent_steep,
  };

  const anchor = REENTRY_SEQUENCE_ANCHORS[activeSeqId];
  patches.ent_live_marker = {
    x: anchor.x,
    y: anchor.markerY,
    name: "TARGET · ENTRY EI",
    look: { fill: "#38e8ff", line: "#eef4ff", textColor: "#05070b", bold: true },
  };

  const getLabel = snapshot
    ? formatGet(safeFinite(snapshot.mission?.missionElapsedSec ?? snapshot.vehicle.getSec, 0))
    : "195:03:05";
  const phaseSuffix = snapshot
    ? `PRE-REENTRY (${formatPhaseLabel(snapshot.phase)})`
    : "STANDBY · TARGET EI";

  patches.ent_live_banner = {
    name: `LIVE REENTRY · GET ${getLabel} · ${phaseSuffix} · TARGET γ -6.48° · CORRIDOR [-7.7°, -5.3°] · USS HORNET CV-12`,
  };

  patches.ent_corridor_card = {
    name: [
      "### ENTRY CORRIDOR & TARGETING",
      "**Flight-Path Angle (γ):** -6.48° (Target -6.48°)",
      "**Corridor Window:** -7.7° Steep · -5.3° Shallow (2.4° Wide)",
      "**Corridor Status:** NOMINAL TARGET WINDOW",
      "**Vacuum Perigee:** +42.0 km · **Range to USS Hornet:** 2,400 km",
    ].join("\n"),
  };

  patches.ent_thermal_card = {
    name: [
      "### THERMAL PROTECTION & BLACKOUT",
      "**Stagnation Heat Flux:** 0.0 W/cm²",
      "**Integrated Heat Load:** 0 J/cm²",
      "**AVCOAT Shield Temp:** 300 K",
      "**Ablated Char Mass:** 0.0 kg",
      "**S-Band Comm Blackout:** CLEAR (< 15 W/cm²)",
      "**Plasma Sheath Glow:** 0%",
    ].join("\n"),
  };

  patches.ent_aero_card = {
    name: [
      "### AERODYNAMICS, BANK & ELS",
      "**Mach Number:** 0.00 · **Dynamic q:** 0.0 kPa",
      "**G-Load / Peak G:** 0.00 G / 0.00 G",
      "**Bank / Cmd Bank:** 0° / 0° (Lift-Up)",
      "**Hypersonic L/D:** 0.30 (22° Offset-CG AoA)",
      `**CM-RCS Propellant:** ${CM_REENTRY_SPEC.cmRcsPropellantKg.toFixed(1)} / ${CM_REENTRY_SPEC.cmRcsPropellantKg.toFixed(1)} kg`,
      "**Chutes:** Drogues Stowed · Mains Stowed",
    ].join("\n"),
  };

  patches.bar_ent_heat = buildAdaptiveBarPatch(
    0,
    "AVCOAT 300 K · 0 W/cm²",
    "300 K",
    "#38e8ff",
    "#05070b"
  );
  patches.bar_ent_gload = buildAdaptiveBarPatch(
    0,
    "G-LOAD 0.0 G (PEAK 0.0 G)",
    "0.0 G",
    "#38e8ff",
    "#05070b"
  );
  patches.bar_ent_chutes = buildAdaptiveBarPatch(0, "ELS 0% · STOWED", "0%", "#32f59a", "#05070b");

  patches.live_energy_note = {
    name: "LIVE ENERGY & THERMAL · Nominal Lunar EI: 11.0 km/s → 60.5 MJ/kg (~2× LEO) · Stagnation Flux: 0 W/cm² · AVCOAT: 300 K",
  };
  patches.live_corridor_note = {
    name: "LIVE CORRIDOR MONITOR · Target EI γ: -6.48° · Margin to Skip (-5.3°): 1.18° · Margin to Steep (-7.7°): 1.22° · STATUS: NOMINAL",
  };
  patches.live_lifting_note = {
    name: "LIVE BANK GUIDANCE · Bank: 0° (Cmd 0° · Lift-Up) · L/D: 0.30 · CM-RCS Prop: 110.0 kg · Range to USS Hornet: 2,400 km",
  };
  patches.live_els_note = {
    name: "LIVE BLACKOUT & ELS · S-Band Link: CLEAR (< 15 W/cm²) · Drogues: STOWED (24k ft) · Mains: STOWED (10k ft) · Splashdown: PENDING",
  };

  return {
    patches,
    activeFocusId: activeSeqId,
    activeTopicId: "topic_corridor",
    activeSlideId: "slide_ent_overview",
    recommendedLab: "reentry-corridor",
  };
}

// ---------------------------------------------------------------------------
// Live Stage 5 Telemetry Patch Builder
// ---------------------------------------------------------------------------

/**
 * Transform an `ObservatorySnapshot` (or `null`) into live Arconis patches for
 * Module 04 (Reentry Corridor & Energy Management Whiteboard).
 */
export function buildReentryWhiteboardPatches(
  snapshot: ObservatorySnapshot | null
): WhiteboardModuleBindingResult {
  if (!snapshot || !snapshot.reentry) {
    return buildStandbyBindings(snapshot);
  }

  const reentry = snapshot.reentry;
  const phase = snapshot.phase;
  const patches: Record<string, WhiteboardItemPatch> = {};

  const activeSeqId = resolveReentrySequenceIdForPhase(phase);
  const activeIdx = REENTRY_SEQUENCE_ORDER.indexOf(
    activeSeqId as (typeof REENTRY_SEQUENCE_ORDER)[number]
  );

  // Extract safe finite telemetry values
  const getSec = safeFinite(snapshot.mission?.missionElapsedSec ?? snapshot.vehicle.getSec, 0);
  const earthAltM = Math.max(0, safeFinite(reentry.earthAltitudeM, 0));
  const earthSpeedMps = Math.max(0, safeFinite(reentry.earthSpeedMps, 0));
  const earthSpeedKms = earthSpeedMps / 1000;
  const specificEnergyMjKg = (0.5 * earthSpeedMps * earthSpeedMps) / 1_000_000;
  const mach = Math.max(0, safeFinite(reentry.machNumber, 0));
  const dynPressKpa = Math.max(0, safeFinite(reentry.dynamicPressurePa, 0)) / 1000;
  const gLoad = Math.max(0, safeFinite(reentry.gLoad, 0));
  const peakG = Math.max(gLoad, safeFinite(reentry.peakGLoad, 0));
  const bankDeg = safeFinite(reentry.bankAngleDeg, 0);
  const cmdBankDeg = safeFinite(reentry.commandedBankAngleDeg, 0);
  const liftToDrag = Math.max(0, safeFinite(reentry.liftToDrag, 0));
  const heatFlux = Math.max(0, safeFinite(reentry.heatFluxWcm2, 0));
  const heatLoad = Math.max(0, safeFinite(reentry.heatLoadJcm2, 0));
  const shieldTempK = Math.max(250, safeFinite(reentry.heatShieldTempK, 300));
  const ablatedKg = Math.max(0, safeFinite(reentry.avcoatAblatedKg, 0));
  const plasmaPct = Math.round(clamp01(reentry.plasmaIntensity) * 100);
  const blackout = Boolean(reentry.commBlackout);
  const drogueFrac = clamp01(reentry.drogueDeployFrac);
  const mainFrac = clamp01(reentry.mainChutesDeployFrac);
  const splashedDown = Boolean(reentry.splashedDown);
  const rangeToHornetM = Math.max(0, safeFinite(reentry.rangeToHornetM, 0));
  const rcsPropKg = Math.max(0, safeFinite(reentry.cmRcsPropellantKg, 0));
  const rcsInitKg = Math.max(
    1,
    safeFinite(reentry.cmRcsPropellantInitialKg, CM_REENTRY_SPEC.cmRcsPropellantKg)
  );
  const predPerigeeAltM =
    reentry.predictedEntryPerigeeAltM !== null && Number.isFinite(reentry.predictedEntryPerigeeAltM)
      ? reentry.predictedEntryPerigeeAltM
      : null;

  const corridor = evaluateCorridorStatus(phase, reentry);

  // 1. Sequence blocks (EVERY ent_* block always emits a defined subtitle!)
  for (let i = 0; i < REENTRY_SEQUENCE_ORDER.length; i++) {
    const seqId = REENTRY_SEQUENCE_ORDER[i];
    const isActive = seqId === activeSeqId;
    const isDone = activeIdx >= 0 && i < activeIdx;

    let look: WhiteboardLookPatch = LOOK_SEQ_UPCOMING;
    if (isDone) {
      look = LOOK_SEQ_DONE;
    } else if (isActive) {
      const isThermalOrBurn =
        (seqId === "ent_tei" && reentry.spsIgnited) ||
        seqId === "ent_plasma" ||
        (seqId === "ent_ei" && (heatFlux >= 5 || gLoad >= 0.2));
      look = isThermalOrBurn ? LOOK_SEQ_THERMAL_ACTIVE : LOOK_SEQ_ACTIVE;
    }

    let subtitle = REENTRY_BASE_SUBTITLES[seqId];
    if (isActive) {
      switch (seqId) {
        case "ent_tei":
          subtitle = reentry.spsIgnited
            ? `SPS BURN · Vgo ${Math.round(safeFinite(reentry.teiVgoMps, 0))} m/s`
            : `TEI PREP · SPS ${Math.round(safeFinite(reentry.spsPropellantKg, 0))} kg`;
          break;
        case "ent_tec":
          subtitle = `Alt ${formatKmOrM(earthAltM)} · γ ${corridor.gammaDeg.toFixed(2)}°`;
          break;
        case "ent_sm_jet":
          subtitle = reentry.smJettisoned
            ? "SM SEPARATED · SHIELD EXPOSED"
            : `P62 SEP · Alt ${formatKmOrM(earthAltM)}`;
          break;
        case "ent_ei":
          subtitle = `Alt ${formatKmOrM(earthAltM)} · ${earthSpeedKms.toFixed(2)} km/s · γ ${corridor.gammaDeg.toFixed(2)}°`;
          break;
        case "ent_plasma":
          subtitle = `${Math.round(shieldTempK)} K · ${gLoad.toFixed(1)} G · ${blackout ? "S-BAND BLACKOUT" : `Bank ${Math.round(bankDeg)}°`}`;
          break;
        case "ent_drogue":
          subtitle = `Drogues ${Math.round(drogueFrac * 100)}% · Alt ${formatKmOrM(earthAltM)}`;
          break;
        case "ent_mains":
          subtitle = `Mains ${Math.round(mainFrac * 100)}% · ${Math.round(earthSpeedMps)} m/s`;
          break;
        case "ent_splash": {
          const touchSpd =
            reentry.splashdownSpeedMps !== null && Number.isFinite(reentry.splashdownSpeedMps)
              ? `${reentry.splashdownSpeedMps.toFixed(1)} m/s`
              : `${earthSpeedMps.toFixed(1)} m/s`;
          subtitle = `SPLASHDOWN ${touchSpd} · ${formatKmOrM(rangeToHornetM)} to Hornet`;
          break;
        }
      }
    }

    patches[seqId] = { look, subtitle };
  }

  // 2. Corridor Hazard Fork Blocks (`ent_skip` & `ent_steep`)
  patches.ent_skip = {
    look: corridor.skipHazard ? LOOK_HAZARD_ALERT : LOOK_HAZARD_IDLE,
    subtitle: corridor.skipHazard
      ? `γ ${corridor.gammaDeg.toFixed(2)}° > -5.3° · SKIP HAZARD!`
      : REENTRY_BASE_SUBTITLES.ent_skip,
  };
  patches.ent_steep = {
    look: corridor.steepHazard ? LOOK_HAZARD_ALERT : LOOK_HAZARD_IDLE,
    subtitle: corridor.steepHazard
      ? peakG > 12.0
        ? `PEAK ${peakG.toFixed(1)} G > 12 G OVERLOAD!`
        : `γ ${corridor.gammaDeg.toFixed(2)}° < -7.7° · G OVERLOAD!`
      : REENTRY_BASE_SUBTITLES.ent_steep,
  };

  // 3. Live Spacecraft Marker & Status Banner
  const markerAnchor = REENTRY_SEQUENCE_ANCHORS[activeSeqId];
  const markerFill =
    corridor.skipHazard || corridor.steepHazard
      ? "#ff4655"
      : activeSeqId === "ent_plasma" || reentry.spsIgnited
        ? "#ff9e2c"
        : splashedDown
          ? "#32f59a"
          : "#38e8ff";

  patches.ent_live_marker = {
    x: markerAnchor.x,
    y: markerAnchor.markerY,
    name: `LIVE · ${markerAnchor.label}`,
    look: {
      fill: markerFill,
      line: "#eef4ff",
      textColor: "#05070b",
      bold: true,
    },
  };

  const blackoutBadge = blackout ? "BLACKOUT" : "S-BAND OK";
  patches.ent_live_banner = {
    name: `LIVE REENTRY · GET ${formatGet(getSec)} · ${formatPhaseLabel(phase)} · γ ${corridor.gammaDeg.toFixed(2)}° · M${mach.toFixed(1)} · ${gLoad.toFixed(1)} G · ${Math.round(shieldTempK)} K · ${blackoutBadge} · HORNET ${formatKmOrM(rangeToHornetM)}`,
    look: {
      line:
        corridor.skipHazard || corridor.steepHazard
          ? "#ff4655"
          : blackout
            ? "#ff9e2c"
            : splashedDown
              ? "#32f59a"
              : "#38e8ff",
    },
  };

  // 4. Region 2 Live Telemetry Cards
  const perigeeStr = predPerigeeAltM !== null ? `${(predPerigeeAltM / 1000).toFixed(1)} km` : "N/A";
  const corridorAngleLine =
    corridor.inParachuteOrSplash && corridor.gammaSource !== "PREDICTED EI"
      ? `**Entry Corridor:** ${corridor.statusLabel} (Peak ${peakG.toFixed(1)} G)`
      : `**${corridor.gammaSource} Angle (γ):** ${corridor.gammaDeg.toFixed(2)}° (Target ${CM_REENTRY_SPEC.targetEntryGammaDeg.toFixed(2)}°)`;

  patches.ent_corridor_card = {
    name: [
      "### ENTRY CORRIDOR & TARGETING",
      corridorAngleLine,
      `**Corridor Window:** ${CM_REENTRY_SPEC.corridorSteepGammaDeg.toFixed(1)}° Steep · ${CM_REENTRY_SPEC.corridorShallowGammaDeg.toFixed(1)}° Shallow (2.4° Wide)`,
      `**Corridor Status:** ${corridor.statusLabel}`,
      `**Vacuum Perigee:** ${perigeeStr} · **Range to USS Hornet:** ${formatKmOrM(rangeToHornetM)}`,
    ].join("\n"),
    look: {
      line: corridor.skipHazard || corridor.steepHazard ? "#ff4655" : "#38e8ff",
    },
  };

  patches.ent_thermal_card = {
    name: [
      "### THERMAL PROTECTION & BLACKOUT",
      `**Stagnation Heat Flux:** ${heatFlux.toFixed(1)} W/cm²`,
      `**Integrated Heat Load:** ${Math.round(heatLoad).toLocaleString("en-US")} J/cm²`,
      `**AVCOAT Shield Temp:** ${Math.round(shieldTempK).toLocaleString("en-US")} K`,
      `**Ablated Char Mass:** ${ablatedKg.toFixed(1)} kg`,
      `**S-Band Comm Blackout:** ${blackout ? "ACTIVE (> 15 W/cm²)" : "CLEAR (< 15 W/cm²)"}`,
      `**Plasma Sheath Glow:** ${plasmaPct}%`,
    ].join("\n"),
    look: {
      line: blackout ? "#ff9e2c" : heatFlux >= 5 ? "#ff9e2c" : "#38e8ff",
    },
  };

  const drogueText = reentry.drogueDeployed
    ? `Deployed (${Math.round(drogueFrac * 100)}%)`
    : "Stowed";
  const mainText = reentry.mainChutesDeployed
    ? `Deployed (${Math.round(mainFrac * 100)}%)`
    : "Stowed";

  patches.ent_aero_card = {
    name: [
      "### AERODYNAMICS, BANK & ELS",
      `**Mach Number:** ${mach.toFixed(2)} · **Dynamic q:** ${dynPressKpa.toFixed(1)} kPa`,
      `**G-Load / Peak G:** ${gLoad.toFixed(2)} G / ${peakG.toFixed(2)} G`,
      `**Bank / Cmd Bank:** ${Math.round(bankDeg)}° / ${Math.round(cmdBankDeg)}° (${formatBankModeLabel(bankDeg)})`,
      `**Active L/D:** ${liftToDrag.toFixed(2)} (22° Offset-CG AoA)`,
      `**CM-RCS Propellant:** ${rcsPropKg.toFixed(1)} / ${rcsInitKg.toFixed(1)} kg`,
      `**Chutes:** Drogues ${drogueText} · Mains ${mainText}`,
    ].join("\n"),
    look: {
      line: gLoad >= 10 ? "#ff4655" : gLoad >= 4 ? "#ff9e2c" : "#38e8ff",
    },
  };

  // 5. Three Width-Adaptive Telemetry Bars
  const heatFrac = clamp01((shieldTempK - 300) / (2800 - 300));
  const heatColor = shieldTempK >= 1800 ? "#ff4655" : shieldTempK >= 700 ? "#ff9e2c" : "#38e8ff";
  patches.bar_ent_heat = buildAdaptiveBarPatch(
    heatFrac,
    `AVCOAT ${Math.round(shieldTempK)} K · ${Math.round(heatFlux)} W/cm²`,
    `${Math.round(shieldTempK)} K`,
    heatColor,
    "#05070b"
  );

  const gFrac = clamp01(gLoad / 12);
  const gColor = gLoad >= 8 ? "#ff4655" : gLoad >= 4 ? "#ff9e2c" : "#38e8ff";
  patches.bar_ent_gload = buildAdaptiveBarPatch(
    gFrac,
    `G-LOAD ${gLoad.toFixed(1)} G (PEAK ${peakG.toFixed(1)} G)`,
    `${gLoad.toFixed(1)} G`,
    gColor,
    "#05070b"
  );

  const elsFrac = splashedDown
    ? 1
    : clamp01(
        (reentry.drogueDeployed ? drogueFrac * 0.4 : 0) +
          (reentry.mainChutesDeployed ? mainFrac * 0.6 : 0)
      );
  const elsPct = Math.round(elsFrac * 100);
  const elsStateLabel = splashedDown
    ? "SPLASHDOWN"
    : reentry.mainChutesDeployed
      ? "3× MAINS"
      : reentry.drogueDeployed
        ? "2× DROGUES"
        : "STOWED";
  patches.bar_ent_chutes = buildAdaptiveBarPatch(
    elsFrac,
    `ELS ${elsPct}% · ${elsStateLabel}`,
    `${elsPct}%`,
    "#32f59a",
    "#05070b"
  );

  // 6. Live Concept Callout Notes
  patches.live_energy_note = {
    name: `LIVE ENERGY & THERMAL · Speed: ${earthSpeedKms.toFixed(2)} km/s (${specificEnergyMjKg.toFixed(1)} MJ/kg) · Flux: ${heatFlux.toFixed(1)} W/cm² · AVCOAT: ${Math.round(shieldTempK)} K (${ablatedKg.toFixed(1)} kg ablated)`,
  };

  const corridorNoteText =
    corridor.inParachuteOrSplash && corridor.gammaSource !== "PREDICTED EI"
      ? `LIVE CORRIDOR MONITOR · ${corridor.statusLabel} · Peak Entry Load: ${peakG.toFixed(1)} G · Range to Hornet: ${formatKmOrM(rangeToHornetM)}`
      : (() => {
          const marginShallow = CM_REENTRY_SPEC.corridorShallowGammaDeg - corridor.gammaDeg;
          const marginSteep = corridor.gammaDeg - CM_REENTRY_SPEC.corridorSteepGammaDeg;
          return `LIVE CORRIDOR MONITOR · ${corridor.gammaSource} γ: ${corridor.gammaDeg.toFixed(2)}° · Margin to Skip: ${marginShallow.toFixed(2)}° · Margin to Steep: ${marginSteep.toFixed(2)}° · ${corridor.statusLabel}`;
        })();

  patches.live_corridor_note = {
    name: corridorNoteText,
    look: {
      line: corridor.skipHazard || corridor.steepHazard ? "#ff4655" : "#32f59a",
      textColor: corridor.skipHazard || corridor.steepHazard ? "#ff808b" : "#32f59a",
    },
  };

  patches.live_lifting_note = {
    name: `LIVE BANK GUIDANCE · Bank: ${Math.round(bankDeg)}° (Cmd ${Math.round(cmdBankDeg)}° · ${formatBankModeLabel(bankDeg)}) · L/D: ${liftToDrag.toFixed(2)} · CM-RCS: ${rcsPropKg.toFixed(1)} kg · Hornet: ${formatKmOrM(rangeToHornetM)}`,
  };

  const splashSummary = splashedDown
    ? reentry.splashdownSpeedMps !== null && Number.isFinite(reentry.splashdownSpeedMps)
      ? `COMPLETE (${reentry.splashdownSpeedMps.toFixed(1)} m/s)`
      : "COMPLETE"
    : "PENDING";
  patches.live_els_note = {
    name: `LIVE BLACKOUT & ELS · S-Band: ${blackout ? "PLASMA BLACKOUT" : "NOMINAL"} · Drogues: ${drogueText.toUpperCase()} · Mains: ${mainText.toUpperCase()} · Splashdown: ${splashSummary}`,
    look: {
      line: blackout ? "#ff9e2c" : "#32f59a",
      textColor: blackout ? "#ff9e2c" : "#32f59a",
    },
  };

  const { topicId, slideId } = resolveTopicAndSlide(
    activeSeqId,
    corridor.skipHazard,
    corridor.steepHazard
  );

  return {
    patches,
    activeFocusId: corridor.skipHazard
      ? "ent_skip"
      : corridor.steepHazard
        ? "ent_steep"
        : activeSeqId,
    activeTopicId: topicId,
    activeSlideId: slideId,
    recommendedLab: "reentry-corridor",
  };
}
