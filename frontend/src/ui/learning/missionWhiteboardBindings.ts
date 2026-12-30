/**
 * Pure telemetry-to-whiteboard patch adapter for Perilune's Apollo 11
 * Mission & Vehicle Block Whiteboard.
 *
 * Transforms any `ObservatorySnapshot` (or `null` pre-launch default) across
 * all 5 mission legs into a structurally compatible `WhiteboardPatchMap`
 * updating sequence progression, spacecraft marker position, vehicle stack
 * states, scaled propellant bars, and live educational readout cards.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  CM_REENTRY_SPEC,
  CSM_SPEC,
  LM_ASCENT_SPEC,
  SATURN_V_LIFTOFF_MASS_KG,
  SATURN_V_STAGES,
  STANDARD_G0,
  type FullVehiclePropellantTree,
  type GuidancePhase,
  type MissionLegId,
  type ObservatorySnapshot,
} from "../../contracts";
import { formatGet, formatMass, formatPhaseLabel, formatSpeed, safeFinite } from "../format";
import {
  computeOrbitalFlightStats,
  formatHudDistance,
  type OrbitalFlightStats,
} from "../orbitalStats";
import {
  MISSION_SEQUENCE_ORDER,
  PROP_BAR_MAX_WIDTH,
  PROP_BAR_MIN_WIDTH,
  SEQUENCE_BLOCK_ANCHORS,
  type MissionSequenceId,
} from "./whiteboardSource";
import type {
  LearningLabId,
  WhiteboardItemPatch,
  WhiteboardLookPatch,
  WhiteboardPatchMap,
} from "./whiteboardTypes";

/** Initial LM-5 Eagle usable DPS propellant mass (3,154 kg fuel + 5,046 kg oxidizer). */
const LM_DPS_PROP_INITIAL_KG = 8_200;

/** Initial LM-5 Eagle RCS propellant mass across Systems A & B (kg). */
const LM_RCS_PROP_INITIAL_KG = 287;

/** Canonical baseline subtitles for every sequence block (matching `apollo11MissionWhiteboard.arconis`). */
export const SEQUENCE_BASE_SUBTITLES: Readonly<Record<MissionSequenceId, string>> = {
  seq_pad: "S-IC 5×F-1",
  seq_ascent: "S-II & S-IVB → SECO-1",
  seq_epo: "~1.5 orbits · 185 km",
  seq_tli: "S-IVB J-2 Restart",
  seq_tde: "Flip, Dock & Extract LM",
  seq_tlc: "~3 days · PTC · MCC-2",
  seq_loi: "SPS Capture & 110 km Circ",
  seq_csm_orbit: "Orbits Overhead · Solo · 110 km",
  seq_undock_doi: "Legs Out · Drop Perilune",
  seq_pdi: "P63–P66 · Tranquility Base",
  seq_surface: "Await Ascent Window",
  seq_ascent_rndz: "Stage! P12 · P32–P35/P41 · TPF",
  seq_dock_jet: "Transfer Samples · Drop Eagle",
  seq_tei: "SPS Escape · Homeward",
  seq_tec: "~60 hr · MCC-5",
  seq_entry: "2,700 K AVCOAT · L/D 0.30",
  seq_splash: "2 Drogues · 3 Mains · USS Hornet",
};

/** Canonical baseline subtitles for every vehicle block (matching `apollo11MissionWhiteboard.arconis`). */
export const VEHICLE_BASE_SUBTITLES = {
  veh_les: "4.2 t · Jettisoned T+3:18",
  veh_cm: "5.5 t · Returns to Earth!",
  veh_sm: "SPS 18.1 t prop · LOI, MCC & TEI",
  veh_lm_ascent: "APS 2.3 t prop · Lunar Liftoff",
  veh_lm_descent: "DPS 8.2 t prop · Stays on Moon",
  veh_s4b: "108.6 t prop · 2 Burns: EOI + TLI",
  veh_s2: "456.1 t prop · 5×J-2",
  veh_s1c: "2,149 t prop · 5×F-1",
} as const;

/** Topic frame IDs on the Apollo 11 whiteboard. */
export type WhiteboardTopicId = "topic_epo" | "topic_windows" | "topic_deltav" | "topic_lor_aero";

/** Complete output produced from a telemetry snapshot for the whiteboard viewer. */
export interface MissionWhiteboardBindingResult {
  readonly patches: WhiteboardPatchMap;
  readonly activeSequenceId: MissionSequenceId;
  readonly activeTopicId: WhiteboardTopicId;
  readonly activeSlideId: string;
  readonly recommendedLab: LearningLabId;
  readonly stats: OrbitalFlightStats | null;
}

// ---------------------------------------------------------------------------
// Palette Constants (Dark Mission Control Blueprint)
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

const LOOK_SEQ_BURNING: WhiteboardLookPatch = {
  fill: "#2c1b09",
  line: "#ff9e2c",
  lineWidth: 3,
  textColor: "#eef4ff",
  opacity: 100,
  bold: true,
  dashed: false,
};

const LOOK_SEQ_CSM_ACTIVE: WhiteboardLookPatch = {
  fill: "#1c163b",
  line: "#a78bfa",
  lineWidth: 3,
  textColor: "#eef4ff",
  opacity: 100,
  bold: true,
  dashed: false,
};

const LOOK_VEH_ATTACHED: WhiteboardLookPatch = {
  fill: "#0e1a2d",
  line: "#2d4a70",
  lineWidth: 2,
  textColor: "#eef4ff",
  opacity: 100,
  dashed: false,
  bold: false,
};

const LOOK_VEH_CM_RETURN: WhiteboardLookPatch = {
  fill: "#0b241c",
  line: "#32f59a",
  lineWidth: 3,
  textColor: "#eef4ff",
  opacity: 100,
  dashed: false,
  bold: true,
};

const LOOK_VEH_BURNING: WhiteboardLookPatch = {
  fill: "#2c1a08",
  line: "#ff9e2c",
  lineWidth: 3,
  textColor: "#eef4ff",
  opacity: 100,
  dashed: false,
  bold: true,
};

const LOOK_VEH_ORBITING_COMPANION: WhiteboardLookPatch = {
  fill: "#181433",
  line: "#a78bfa",
  lineWidth: 2,
  textColor: "#d9ccff",
  opacity: 92,
  dashed: false,
  bold: false,
};

const LOOK_VEH_JETTISONED: WhiteboardLookPatch = {
  fill: "#080e19",
  line: "#2a3952",
  lineWidth: 1,
  textColor: "#637796",
  opacity: 30,
  dashed: true,
  bold: false,
};

// ---------------------------------------------------------------------------
// Phase & Leg Classification Helpers
// ---------------------------------------------------------------------------

/** Exhaustively map every `GuidancePhase` to its corresponding sequence block ID. */
export function resolveSequenceIdForPhase(phase: GuidancePhase): MissionSequenceId {
  switch (phase) {
    case "PRE_LAUNCH":
    case "S1C_BOOST":
      return "seq_pad";
    case "S2_BOOST":
    case "S4B_BOOST":
      return "seq_ascent";
    case "EARTH_ORBIT":
      return "seq_epo";
    case "TLI_BURN":
      return "seq_tli";
    case "TDE_DOCKING":
      return "seq_tde";
    case "TRANSLUNAR_COAST":
    case "MCC_BURN":
      return "seq_tlc";
    case "LOI_BURN":
    case "LUNAR_ORBIT":
      return "seq_loi";
    case "LM_UNDOCKING":
    case "DOI_BURN":
      return "seq_undock_doi";
    case "PRE_PDI":
    case "P63_BRAKING":
    case "P64_APPROACH":
    case "P65_AUTO_LAND":
    case "P66_TERMINAL":
    case "ABORT":
      return "seq_pdi";
    case "P68_LANDED":
    case "SURFACE_STAY":
      return "seq_surface";
    case "ASCENT_BURN":
    case "ASCENT_ORBIT":
    case "CSI_BURN":
    case "CDH_BURN":
    case "TPI_BURN":
    case "TPF_BRAKING":
    case "LUNAR_DOCKING":
      return "seq_ascent_rndz";
    case "DOCKED_LUNAR_ORBIT":
    case "LM_JETTISON":
      return "seq_dock_jet";
    case "TEI_BURN":
      return "seq_tei";
    case "TRANSEARTH_COAST":
    case "MCC_RETURN_BURN":
      return "seq_tec";
    case "SM_JETTISON":
    case "ENTRY_INTERFACE":
    case "ENTRY_PLASMA":
      return "seq_entry";
    case "DROGUE_DEPLOY":
    case "MAIN_CHUTES":
    case "SPLASHDOWN":
      return "seq_splash";
  }
}

function resolveLegLabel(snapshot: ObservatorySnapshot): MissionLegId {
  if (snapshot.mission?.activeLeg) {
    return snapshot.mission.activeLeg;
  }
  switch (snapshot.stage.id) {
    case "LAUNCH_TLI":
      return "LAUNCH";
    case "CISLUNAR_LOI":
      return "CISLUNAR";
    case "POWERED_DESCENT":
      return "DESCENT";
    case "LUNAR_ASCENT_RENDEZVOUS":
      return "ASCENT";
    case "TEI_REENTRY_SPLASHDOWN":
      return "RETURN";
  }
}

function resolveTopicAndSlide(activeSequenceId: MissionSequenceId): {
  topicId: WhiteboardTopicId;
  slideId: string;
  lab: LearningLabId;
} {
  switch (activeSequenceId) {
    case "seq_pad":
    case "seq_ascent":
      return { topicId: "topic_deltav", slideId: "slide_stack", lab: "rocket" };
    case "seq_epo":
      return { topicId: "topic_epo", slideId: "slide_epo", lab: "window" };
    case "seq_tli":
      return { topicId: "topic_windows", slideId: "slide_windows", lab: "window" };
    case "seq_tde":
    case "seq_tlc":
    case "seq_loi":
    case "seq_csm_orbit":
      return { topicId: "topic_lor_aero", slideId: "slide_lor", lab: "window" };
    case "seq_undock_doi":
    case "seq_pdi":
      return { topicId: "topic_lor_aero", slideId: "slide_lor", lab: "rocket" };
    case "seq_surface":
    case "seq_ascent_rndz":
    case "seq_dock_jet":
      return { topicId: "topic_windows", slideId: "slide_ascent", lab: "window" };
    case "seq_tei":
    case "seq_tec":
      return { topicId: "topic_windows", slideId: "slide_return", lab: "window" };
    case "seq_entry":
    case "seq_splash":
      return { topicId: "topic_lor_aero", slideId: "slide_return", lab: "rocket" };
  }
}

function clamp01(value: number): number {
  const n = safeFinite(value, 0);
  return n < 0 ? 0 : n > 1 ? 1 : n;
}

function formatCountdown(targetSec: number | null | undefined, nowSec: number): string {
  if (targetSec === null || targetSec === undefined || !Number.isFinite(targetSec)) {
    return "PENDING";
  }
  const delta = targetSec - safeFinite(nowSec, 0);
  if (delta <= -10) {
    return "COMPLETE";
  }
  if (delta <= 0) {
    return "OPEN NOW";
  }
  const totalSec = Math.round(delta);
  const hrs = Math.floor(totalSec / 3600);
  const mins = Math.floor((totalSec % 3600) / 60);
  const secs = totalSec % 60;
  if (hrs > 0) {
    return `T-${hrs}h ${String(mins).padStart(2, "0")}m`;
  }
  return `T-${String(mins).padStart(2, "0")}:${String(secs).padStart(2, "0")}`;
}

function resolvePropellantTree(snapshot: ObservatorySnapshot): FullVehiclePropellantTree {
  const fromMission = snapshot.mission?.propellants;
  if (fromMission) {
    return fromMission;
  }

  // Standalone stage fallback when `snapshot.mission` is absent
  const stageId = snapshot.stage.id;
  const launch = snapshot.launch;
  const cislunar = snapshot.cislunar;
  const ascent = snapshot.ascent;
  const reentry = snapshot.reentry;

  const s1cPropKg =
    stageId === "LAUNCH_TLI"
      ? launch?.activeStage === 1
        ? safeFinite(launch.stagePropellantKg, SATURN_V_STAGES[0].propellantMassKg)
        : 0
      : 0;

  const s2PropKg =
    stageId === "LAUNCH_TLI"
      ? launch?.activeStage === 1
        ? SATURN_V_STAGES[1].propellantMassKg
        : launch?.activeStage === 2
          ? safeFinite(launch.stagePropellantKg, SATURN_V_STAGES[1].propellantMassKg)
          : 0
      : 0;

  const s4bPropKg =
    stageId === "LAUNCH_TLI"
      ? launch && launch.activeStage <= 2
        ? SATURN_V_STAGES[2].propellantMassKg
        : safeFinite(launch?.stagePropellantKg ?? 69_700, 69_700)
      : stageId === "CISLUNAR_LOI" && cislunar
        ? cislunar.stackConfig === "SIVB_STACK"
          ? safeFinite(cislunar.s4bPropellantKg, 0)
          : 0
        : 0;

  const spsPropKg =
    stageId === "LAUNCH_TLI"
      ? CSM_SPEC.spsPropellantLoadedKg
      : stageId === "CISLUNAR_LOI" && cislunar
        ? safeFinite(cislunar.spsPropellantKg, CSM_SPEC.spsPropellantLoadedKg)
        : stageId === "TEI_REENTRY_SPLASHDOWN" && reentry
          ? reentry.smJettisoned
            ? 0
            : safeFinite(reentry.spsPropellantKg, 0)
          : 6_200;

  const lmDpsFuelKg =
    stageId === "LAUNCH_TLI" || stageId === "CISLUNAR_LOI"
      ? 3_154
      : stageId === "POWERED_DESCENT"
        ? safeFinite(snapshot.vehicle.propellant.dpsFuelKg, 0)
        : 0;

  const lmDpsOxKg =
    stageId === "LAUNCH_TLI" || stageId === "CISLUNAR_LOI"
      ? 5_046
      : stageId === "POWERED_DESCENT"
        ? safeFinite(snapshot.vehicle.propellant.dpsOxidizerKg, 0)
        : 0;

  const lmApsPropKg =
    stageId === "TEI_REENTRY_SPLASHDOWN"
      ? 0
      : stageId === "LUNAR_ASCENT_RENDEZVOUS" && ascent
        ? safeFinite(ascent.apsPropellantKg, 0)
        : LM_ASCENT_SPEC.apsPropellantLoadedKg;

  return {
    s1cPropKg,
    s2PropKg,
    s4bPropKg,
    spsPropKg,
    smRcsPropKg: cislunar
      ? safeFinite(cislunar.smRcsPropellantKg, CSM_SPEC.smRcsPropellantInitialKg)
      : CSM_SPEC.smRcsPropellantInitialKg,
    lmDpsFuelKg,
    lmDpsOxKg,
    lmApsPropKg,
    lmRcsPropKg:
      stageId === "POWERED_DESCENT" || stageId === "LUNAR_ASCENT_RENDEZVOUS"
        ? safeFinite(snapshot.vehicle.propellant.rcsPropellantKg, LM_RCS_PROP_INITIAL_KG)
        : LM_RCS_PROP_INITIAL_KG,
    lmGearDeployFrac:
      stageId === "POWERED_DESCENT" ||
      stageId === "LUNAR_ASCENT_RENDEZVOUS" ||
      snapshot.phase === "DOI_BURN"
        ? 1
        : 0,
    lmUndocked:
      stageId === "POWERED_DESCENT" ||
      (stageId === "LUNAR_ASCENT_RENDEZVOUS" && !(ascent?.docked ?? false)) ||
      snapshot.phase === "LM_UNDOCKING" ||
      snapshot.phase === "DOI_BURN",
    lmStaged:
      (stageId === "LUNAR_ASCENT_RENDEZVOUS" && Boolean(ascent?.staged)) ||
      stageId === "TEI_REENTRY_SPLASHDOWN",
    smJettisoned: stageId === "TEI_REENTRY_SPLASHDOWN" && Boolean(reentry?.smJettisoned),
  };
}

function formatBarMass(massKg: number): string {
  const kg = Math.max(0, safeFinite(massKg, 0));
  if (kg >= 1_000_000) {
    return `${Math.round(kg / 1000).toLocaleString("en-US")} t`;
  }
  if (kg >= 1_000) {
    return `${(kg / 1000).toFixed(1)} t`;
  }
  return `${Math.round(kg)} kg`;
}

function buildPropellantBarPatch(
  label: string,
  remainingKg: number,
  initialKg: number,
  stageJettisoned: boolean
): WhiteboardItemPatch {
  const safeRem = Math.max(0, safeFinite(remainingKg, 0));
  const safeInit = Math.max(1, safeFinite(initialKg, 1));
  const frac = clamp01(safeRem / safeInit);

  if (stageJettisoned || frac <= 1e-4) {
    return {
      hidden: true,
      width: PROP_BAR_MIN_WIDTH,
      name: "",
    };
  }

  const width = Math.round(PROP_BAR_MIN_WIDTH + (PROP_BAR_MAX_WIDTH - PROP_BAR_MIN_WIDTH) * frac);
  const pct = Math.round(frac * 100);
  const name =
    width >= 165 ? `${label} ${pct}% · ${formatBarMass(safeRem)}` : width >= 52 ? `${pct}%` : "";
  return {
    hidden: false,
    width,
    name,
  };
}

function buildActiveSequenceSubtitle(
  snapshot: ObservatorySnapshot,
  stats: OrbitalFlightStats
): string {
  const phaseLabel = formatPhaseLabel(snapshot.phase);
  const alt = formatHudDistance(stats.altitudeM);
  const spd = formatSpeed(stats.surfaceSpeedMps);
  return `${phaseLabel} · ${alt} · ${spd}`;
}

function findNextWindowSummary(snapshot: ObservatorySnapshot): string | null {
  const mission = snapshot.mission;
  const nowSec = safeFinite(mission?.missionElapsedSec ?? snapshot.vehicle.getSec, 0);
  if (!mission) {
    return "STANDALONE STAGE";
  }
  const candidates: readonly (readonly [string, number | null | undefined])[] = [
    ["TLI", mission.tliWindowSec],
    ["DOI", mission.doiWindowSec],
    ["ASCENT", mission.ascentWindowSec],
    ["TEI", mission.teiWindowSec],
  ];
  for (const [name, sec] of candidates) {
    if (sec !== null && sec !== undefined && Number.isFinite(sec) && sec > nowSec - 10) {
      return `NEXT ${name}: ${formatCountdown(sec, nowSec)}`;
    }
  }
  if (snapshot.phase === "SPLASHDOWN") {
    return "MISSION COMPLETE · PACIFIC RECOVERY";
  }
  return null;
}

// ---------------------------------------------------------------------------
// Pre-Launch Default Builder (`snapshot === null`)
// ---------------------------------------------------------------------------

function buildNullSnapshotBindings(): MissionWhiteboardBindingResult {
  const patches: Record<string, WhiteboardItemPatch> = {};
  const activeSequenceId: MissionSequenceId = "seq_pad";

  for (const seqId of MISSION_SEQUENCE_ORDER) {
    patches[seqId] = {
      look: seqId === activeSequenceId ? LOOK_SEQ_ACTIVE : LOOK_SEQ_UPCOMING,
      subtitle: SEQUENCE_BASE_SUBTITLES[seqId],
    };
  }
  patches.seq_csm_orbit = {
    look: LOOK_SEQ_UPCOMING,
    subtitle: SEQUENCE_BASE_SUBTITLES.seq_csm_orbit,
  };

  const anchor = SEQUENCE_BLOCK_ANCHORS[activeSequenceId];
  patches.live_craft_marker = {
    x: anchor.x,
    y: anchor.markerY,
    name: "LIVE · PAD 39A",
    look: { fill: "#38e8ff", line: "#eef4ff", textColor: "#05070b", bold: true },
  };
  patches.live_status_banner = {
    name: "LIVE TELEMETRY · GET 000:00:00 · LAUNCH · PRE-LAUNCH · READY ON PAD 39A",
  };

  // All 8 vehicle blocks attached on Pad 39A with canonical baseline subtitles
  patches.veh_les = { look: LOOK_VEH_ATTACHED, subtitle: VEHICLE_BASE_SUBTITLES.veh_les };
  patches.veh_cm = { look: LOOK_VEH_CM_RETURN, subtitle: VEHICLE_BASE_SUBTITLES.veh_cm };
  patches.veh_sm = { look: LOOK_VEH_ATTACHED, subtitle: VEHICLE_BASE_SUBTITLES.veh_sm };
  patches.veh_lm_ascent = {
    look: LOOK_VEH_ATTACHED,
    subtitle: VEHICLE_BASE_SUBTITLES.veh_lm_ascent,
  };
  patches.veh_lm_descent = {
    look: LOOK_VEH_ATTACHED,
    subtitle: VEHICLE_BASE_SUBTITLES.veh_lm_descent,
  };
  patches.veh_s4b = { look: LOOK_VEH_ATTACHED, subtitle: VEHICLE_BASE_SUBTITLES.veh_s4b };
  patches.veh_s2 = { look: LOOK_VEH_ATTACHED, subtitle: VEHICLE_BASE_SUBTITLES.veh_s2 };
  patches.veh_s1c = { look: LOOK_VEH_ATTACHED, subtitle: VEHICLE_BASE_SUBTITLES.veh_s1c };

  // Full 100% propellant bars
  patches.bar_s1c = buildPropellantBarPatch(
    "S-IC",
    SATURN_V_STAGES[0].propellantMassKg,
    SATURN_V_STAGES[0].propellantMassKg,
    false
  );
  patches.bar_s2 = buildPropellantBarPatch(
    "S-II",
    SATURN_V_STAGES[1].propellantMassKg,
    SATURN_V_STAGES[1].propellantMassKg,
    false
  );
  patches.bar_s4b = buildPropellantBarPatch(
    "S-IVB",
    SATURN_V_STAGES[2].propellantMassKg,
    SATURN_V_STAGES[2].propellantMassKg,
    false
  );
  patches.bar_sps = buildPropellantBarPatch(
    "SPS",
    CSM_SPEC.spsPropellantLoadedKg,
    CSM_SPEC.spsPropellantLoadedKg,
    false
  );
  patches.bar_lm_dps = buildPropellantBarPatch(
    "DPS",
    LM_DPS_PROP_INITIAL_KG,
    LM_DPS_PROP_INITIAL_KG,
    false
  );
  patches.bar_lm_aps = buildPropellantBarPatch(
    "APS",
    LM_ASCENT_SPEC.apsPropellantLoadedKg,
    LM_ASCENT_SPEC.apsPropellantLoadedKg,
    false
  );

  const s1cBurnoutMass = SATURN_V_LIFTOFF_MASS_KG - SATURN_V_STAGES[0].propellantMassKg;
  const s1cDvVac =
    SATURN_V_STAGES[0].ispVacSec *
    STANDARD_G0 *
    Math.log(SATURN_V_LIFTOFF_MASS_KG / s1cBurnoutMass);

  patches.live_mass_ledger = {
    name: [
      "### LIVE VEHICLE LEDGER",
      `**Current Mass:** ${formatMass(SATURN_V_LIFTOFF_MASS_KG)} (100.0% of liftoff)`,
      "**Active Engine:** S-IC · 5×F-1 (PAD IDLE)",
      `**Specific Impulse:** ${SATURN_V_STAGES[0].ispSeaLevelSec} s (SL)`,
      "**Local TWR:** 0.00",
      `**Stage Δv Left:** ${Math.round(s1cDvVac)} m/s`,
      "",
      "### HARDWARE FLAGS",
      "- **LES Tower:** Attached",
      "- **Interstage:** Attached",
      "- **LM Gear:** Stowed (0%)",
      "- **LM-5 / CSM:** Mated inside SLA",
      "- **LM Staged:** No",
      "- **Service Module:** Attached",
    ].join("\n"),
  };

  patches.live_epo_note = {
    name: "LIVE EPO / TLI WINDOW · Pad 39A Pre-Launch · Target EPO 185 km · TLI solves dynamically after SECO-1",
  };
  patches.live_windows_note = {
    name: "LIVE SOLVED WINDOWS · TLI: PENDING · DOI: PENDING · ASCENT: PENDING · TEI: PENDING",
  };
  patches.live_deltav_note = {
    name: `LIVE PROPULSION BUDGET · S-IC Δv: ${Math.round(s1cDvVac)} m/s · Mass Ratio: ${(SATURN_V_LIFTOFF_MASS_KG / s1cBurnoutMass).toFixed(2)} · 100.0% of Liftoff Mass`,
  };
  patches.live_lor_aero_note = {
    name: "LIVE LOR & ENTRY STATUS · Stack: Full Saturn V on Pad 39A · LM Gear: Stowed · Earth Entry: ~195 hr GET",
  };

  return {
    patches,
    activeSequenceId,
    activeTopicId: "topic_deltav",
    activeSlideId: "slide_stack",
    recommendedLab: "rocket",
    stats: null,
  };
}

// ---------------------------------------------------------------------------
// Main Live Telemetry Patch Adapter
// ---------------------------------------------------------------------------

/**
 * Compute live Arconis whiteboard item patches and navigation targets from the
 * current Perilune simulation snapshot. Pure and deterministic.
 */
export function buildMissionWhiteboardPatches(
  snapshot: ObservatorySnapshot | null
): MissionWhiteboardBindingResult {
  if (!snapshot) {
    return buildNullSnapshotBindings();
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
  const activeSequenceId = resolveSequenceIdForPhase(snapshot.phase);
  const activeIdx = MISSION_SEQUENCE_ORDER.indexOf(
    activeSequenceId === "seq_csm_orbit" ? "seq_pdi" : activeSequenceId
  );
  const engineBurning = stats.propulsion.thrustN > 50;

  // 1. Sequence Block Highlights & Live Active Subtitle (always restore baseline on non-active blocks)
  for (let i = 0; i < MISSION_SEQUENCE_ORDER.length; i += 1) {
    const seqId = MISSION_SEQUENCE_ORDER[i];
    if (i < activeIdx) {
      patches[seqId] = {
        look: LOOK_SEQ_DONE,
        subtitle: SEQUENCE_BASE_SUBTITLES[seqId],
      };
    } else if (i === activeIdx) {
      patches[seqId] = {
        look: engineBurning ? LOOK_SEQ_BURNING : LOOK_SEQ_ACTIVE,
        subtitle: buildActiveSequenceSubtitle(snapshot, stats),
      };
    } else {
      patches[seqId] = {
        look: LOOK_SEQ_UPCOMING,
        subtitle: SEQUENCE_BASE_SUBTITLES[seqId],
      };
    }
  }

  // Parallel CSM Solo Lunar Orbit Track
  const splitStartIdx = MISSION_SEQUENCE_ORDER.indexOf("seq_undock_doi");
  const splitEndIdx = MISSION_SEQUENCE_ORDER.indexOf("seq_ascent_rndz");
  if (activeIdx >= splitStartIdx && activeIdx <= splitEndIdx) {
    patches.seq_csm_orbit = {
      look: LOOK_SEQ_CSM_ACTIVE,
      subtitle:
        snapshot.ascent && Number.isFinite(snapshot.ascent.csmRangeM)
          ? `Overhead · Range ${formatHudDistance(snapshot.ascent.csmRangeM)}`
          : SEQUENCE_BASE_SUBTITLES.seq_csm_orbit,
    };
  } else if (activeIdx > splitEndIdx) {
    patches.seq_csm_orbit = {
      look: LOOK_SEQ_DONE,
      subtitle: SEQUENCE_BASE_SUBTITLES.seq_csm_orbit,
    };
  } else {
    patches.seq_csm_orbit = {
      look: LOOK_SEQ_UPCOMING,
      subtitle: SEQUENCE_BASE_SUBTITLES.seq_csm_orbit,
    };
  }

  // 2. Live Spacecraft Marker & Status Banner
  const anchor = SEQUENCE_BLOCK_ANCHORS[activeSequenceId];
  const legLabel = resolveLegLabel(snapshot);
  const phaseLabel = formatPhaseLabel(snapshot.phase);
  const getSec = safeFinite(snapshot.mission?.missionElapsedSec ?? snapshot.vehicle.getSec, 0);

  patches.live_craft_marker = {
    x: anchor.x,
    y: anchor.markerY,
    name: `LIVE · ${phaseLabel}`,
    look: engineBurning
      ? { fill: "#ff9e2c", line: "#eef4ff", textColor: "#05070b", bold: true }
      : { fill: "#38e8ff", line: "#eef4ff", textColor: "#05070b", bold: true },
  };

  const windowSummary = findNextWindowSummary(snapshot);
  patches.live_status_banner = {
    name: windowSummary
      ? `LIVE TELEMETRY · GET ${formatGet(getSec)} · ${legLabel} · ${phaseLabel} · ${windowSummary}`
      : `LIVE TELEMETRY · GET ${formatGet(getSec)} · ${legLabel} · ${phaseLabel}`,
  };

  // 3. Vehicle Stack Reduction & Live Propellant Bars
  const propTree = resolvePropellantTree(snapshot);
  const stageId = snapshot.stage.id;
  const launch = snapshot.launch;
  const cislunar = snapshot.cislunar;
  const ascent = snapshot.ascent;
  const reentry = snapshot.reentry;

  const s1cJettisoned = stageId !== "LAUNCH_TLI" || (launch ? launch.activeStage > 1 : false);
  const s2Jettisoned = stageId !== "LAUNCH_TLI" || (launch ? launch.activeStage > 2 : false);
  const s4bJettisoned =
    stageId === "POWERED_DESCENT" ||
    stageId === "LUNAR_ASCENT_RENDEZVOUS" ||
    stageId === "TEI_REENTRY_SPLASHDOWN" ||
    (stageId === "CISLUNAR_LOI" && Boolean(cislunar && cislunar.stackConfig !== "SIVB_STACK"));
  const lesJettisoned = stageId !== "LAUNCH_TLI" || (launch ? !launch.lesAttached : false);
  const interstageAttached =
    stageId === "LAUNCH_TLI" && (launch ? launch.interstageAttached : true);
  const lmStaged =
    Boolean(propTree.lmStaged) || Boolean(ascent?.staged) || stageId === "TEI_REENTRY_SPLASHDOWN";
  const lmAscentJettisoned =
    stageId === "TEI_REENTRY_SPLASHDOWN" &&
    (reentry ? reentry.lmJettisoned : snapshot.phase !== "LM_JETTISON");
  const smJettisoned =
    Boolean(propTree.smJettisoned) ||
    Boolean(snapshot.mission?.smJettisoned) ||
    Boolean(reentry?.smJettisoned) ||
    snapshot.phase === "ENTRY_INTERFACE" ||
    snapshot.phase === "ENTRY_PLASMA" ||
    snapshot.phase === "DROGUE_DEPLOY" ||
    snapshot.phase === "MAIN_CHUTES" ||
    snapshot.phase === "SPLASHDOWN";
  const csmOrbitingSolo =
    (stageId === "CISLUNAR_LOI" ||
      stageId === "POWERED_DESCENT" ||
      (stageId === "LUNAR_ASCENT_RENDEZVOUS" && !(ascent?.docked ?? false))) &&
    propTree.lmUndocked;

  const s1cBurning =
    !s1cJettisoned && stageId === "LAUNCH_TLI" && launch?.activeStage === 1 && engineBurning;
  const s2Burning =
    !s2Jettisoned && stageId === "LAUNCH_TLI" && launch?.activeStage === 2 && engineBurning;
  const s4bBurning =
    !s4bJettisoned &&
    ((stageId === "LAUNCH_TLI" && launch?.activeStage === 3 && engineBurning) ||
      (stageId === "CISLUNAR_LOI" &&
        cislunar?.stackConfig === "SIVB_STACK" &&
        Boolean(cislunar.engineIgnited)));
  const spsBurning =
    !smJettisoned &&
    ((stageId === "CISLUNAR_LOI" &&
      cislunar?.activeEngine === "SPS" &&
      Boolean(cislunar.engineIgnited)) ||
      (stageId === "TEI_REENTRY_SPLASHDOWN" && Boolean(reentry?.spsIgnited)));
  const dpsBurning =
    !lmStaged &&
    (stageId === "POWERED_DESCENT" || snapshot.phase === "DOI_BURN") &&
    Boolean(snapshot.vehicle.dps.ignited && snapshot.vehicle.dps.thrustN > 50);
  const apsBurning =
    !lmAscentJettisoned &&
    stageId === "LUNAR_ASCENT_RENDEZVOUS" &&
    Boolean(ascent ? ascent.apsIgnited : engineBurning);
  const lmRcsBurning =
    !lmAscentJettisoned && stageId === "LUNAR_ASCENT_RENDEZVOUS" && !apsBurning && engineBurning;

  patches.veh_les = {
    look: lesJettisoned ? LOOK_VEH_JETTISONED : LOOK_VEH_ATTACHED,
    subtitle: lesJettisoned ? "4.2 t · JETTISONED" : "4.2 t · Attached atop CM",
  };
  patches.veh_cm = {
    look: smJettisoned
      ? LOOK_VEH_CM_RETURN
      : csmOrbitingSolo
        ? LOOK_VEH_ORBITING_COMPANION
        : LOOK_VEH_CM_RETURN,
    subtitle: smJettisoned
      ? `5.5 t · SOLO ENTRY (${formatPhaseLabel(snapshot.phase)})`
      : csmOrbitingSolo
        ? "5.5 t · Orbiting overhead in Columbia"
        : "5.5 t · Returns to Earth (0.19%)",
  };
  patches.veh_sm = {
    look: smJettisoned
      ? LOOK_VEH_JETTISONED
      : spsBurning
        ? LOOK_VEH_BURNING
        : csmOrbitingSolo
          ? LOOK_VEH_ORBITING_COMPANION
          : LOOK_VEH_ATTACHED,
    subtitle: smJettisoned
      ? "JETTISONED prior to Entry Interface"
      : spsBurning
        ? `SPS FIRING · ${formatMass(propTree.spsPropKg)} left`
        : csmOrbitingSolo
          ? `Orbiting overhead · ${formatMass(propTree.spsPropKg)} SPS`
          : `SPS ${formatMass(propTree.spsPropKg)} remaining`,
  };
  patches.veh_lm_ascent = {
    look: lmAscentJettisoned
      ? LOOK_VEH_JETTISONED
      : apsBurning || lmRcsBurning
        ? LOOK_VEH_BURNING
        : LOOK_VEH_ATTACHED,
    subtitle: lmAscentJettisoned
      ? "JETTISONED in Lunar Orbit"
      : apsBurning
        ? `RS-18 APS FIRING · ${formatMass(propTree.lmApsPropKg)} left`
        : lmRcsBurning
          ? `LM RCS FIRING · ${formatMass(propTree.lmRcsPropKg)} RCS left`
          : `APS ${formatMass(propTree.lmApsPropKg)} remaining`,
  };
  patches.veh_lm_descent = {
    look: lmStaged ? LOOK_VEH_JETTISONED : dpsBurning ? LOOK_VEH_BURNING : LOOK_VEH_ATTACHED,
    subtitle: lmStaged
      ? "LEFT ON MOON · Statio Tranquillitatis"
      : dpsBurning
        ? `DPS THROTTLED · ${formatMass(propTree.lmDpsFuelKg + propTree.lmDpsOxKg)} left`
        : `DPS ${formatMass(propTree.lmDpsFuelKg + propTree.lmDpsOxKg)} remaining`,
  };
  patches.veh_s4b = {
    look: s4bJettisoned ? LOOK_VEH_JETTISONED : s4bBurning ? LOOK_VEH_BURNING : LOOK_VEH_ATTACHED,
    subtitle: s4bJettisoned
      ? "SEPARATED after TD&E extraction"
      : s4bBurning
        ? `J-2 FIRING · ${formatMass(propTree.s4bPropKg)} left`
        : `S-IVB ${formatMass(propTree.s4bPropKg)} remaining`,
  };
  patches.veh_s2 = {
    look: s2Jettisoned ? LOOK_VEH_JETTISONED : s2Burning ? LOOK_VEH_BURNING : LOOK_VEH_ATTACHED,
    subtitle: s2Jettisoned
      ? "STAGED & JETTISONED"
      : s2Burning
        ? `5×J-2 FIRING · ${formatMass(propTree.s2PropKg)} left`
        : `S-II ${formatMass(propTree.s2PropKg)} remaining`,
  };
  patches.veh_s1c = {
    look: s1cJettisoned ? LOOK_VEH_JETTISONED : s1cBurning ? LOOK_VEH_BURNING : LOOK_VEH_ATTACHED,
    subtitle: s1cJettisoned
      ? "STAGED & JETTISONED (T+161.6 s)"
      : s1cBurning
        ? `5×F-1 FIRING · ${formatMass(propTree.s1cPropKg)} left`
        : `S-IC ${formatMass(propTree.s1cPropKg)} remaining`,
  };

  // Propellant Bars (width scaled 0..PROP_BAR_MAX_WIDTH, hidden when empty/jettisoned)
  patches.bar_s1c = buildPropellantBarPatch(
    "S-IC",
    propTree.s1cPropKg,
    SATURN_V_STAGES[0].propellantMassKg,
    s1cJettisoned
  );
  patches.bar_s2 = buildPropellantBarPatch(
    "S-II",
    propTree.s2PropKg,
    SATURN_V_STAGES[1].propellantMassKg,
    s2Jettisoned
  );
  patches.bar_s4b = buildPropellantBarPatch(
    "S-IVB",
    propTree.s4bPropKg,
    SATURN_V_STAGES[2].propellantMassKg,
    s4bJettisoned
  );
  patches.bar_sps = buildPropellantBarPatch(
    "SPS",
    propTree.spsPropKg,
    CSM_SPEC.spsPropellantLoadedKg,
    smJettisoned
  );
  patches.bar_lm_dps = buildPropellantBarPatch(
    "DPS",
    propTree.lmDpsFuelKg + propTree.lmDpsOxKg,
    LM_DPS_PROP_INITIAL_KG,
    lmStaged
  );
  patches.bar_lm_aps = buildPropellantBarPatch(
    "APS",
    propTree.lmApsPropKg,
    LM_ASCENT_SPEC.apsPropellantLoadedKg,
    lmAscentJettisoned
  );

  // 4. Live Mass & Propulsion Ledger
  const totalMassKg = Math.max(0, safeFinite(snapshot.vehicle.mass.totalMassKg, 0));
  const liftoffPct = (totalMassKg / SATURN_V_LIFTOFF_MASS_KG) * 100;
  const ispSec = safeFinite(stats.propulsion.ispSec, 0);
  const twr = safeFinite(stats.propulsion.localTwr, 0);
  const remDv = safeFinite(stats.propulsion.remainingDeltaVMps, 0);
  const gearPct = Math.round(clamp01(propTree.lmGearDeployFrac) * 100);
  const gearLabel =
    gearPct >= 99 ? "Deployed & Locked" : gearPct > 0 ? `Deploying (${gearPct}%)` : "Stowed (0%)";
  const dockLabel = lmAscentJettisoned
    ? "LM Jettisoned"
    : cislunar?.stackConfig === "CSM_FREE_TDE"
      ? "TD&E Flip / Docking"
      : propTree.lmUndocked
        ? "Undocked (Solo Flight)"
        : s4bJettisoned
          ? "Docked (CSM + LM)"
          : "Mated inside SLA";

  patches.live_mass_ledger = {
    name: [
      "### LIVE VEHICLE LEDGER",
      `**Current Mass:** ${formatMass(totalMassKg)} (${liftoffPct.toFixed(liftoffPct < 1 ? 2 : 1)}% of liftoff)`,
      `**Active Engine:** ${stats.propulsion.engineLabel} (${stats.propulsion.statusTag})`,
      `**Specific Impulse:** ${ispSec.toFixed(0)} s`,
      `**Local TWR:** ${twr.toFixed(2)}`,
      `**Stage Δv Left:** ${Math.round(remDv)} m/s`,
      "",
      "### HARDWARE FLAGS",
      `- **LES Tower:** ${lesJettisoned ? "Jettisoned" : "Attached"}`,
      `- **Interstage:** ${interstageAttached ? "Attached" : "Jettisoned"}`,
      `- **LM Gear:** ${gearLabel}`,
      `- **LM-5 / CSM:** ${dockLabel}`,
      `- **LM Staged:** ${lmStaged ? "Yes (Descent on Moon)" : "No"}`,
      `- **Service Module:** ${smJettisoned ? "Jettisoned" : "Attached"}`,
    ].join("\n"),
  };

  // 5. Concept Frame Live Notes
  const mission = snapshot.mission;
  const tliCountdown = formatCountdown(mission?.tliWindowSec, getSec);
  const doiCountdown = formatCountdown(mission?.doiWindowSec, getSec);
  const ascCountdown = formatCountdown(mission?.ascentWindowSec, getSec);
  const teiCountdown = formatCountdown(mission?.teiWindowSec, getSec);

  patches.live_epo_note = {
    name: `LIVE EPO / TLI STATUS · Alt ${formatHudDistance(stats.altitudeM)} · Speed ${formatSpeed(stats.inertialSpeedMps)} · Regime ${stats.orbitRegime} · TLI Window: ${tliCountdown}`,
  };

  patches.live_windows_note = {
    name: `LIVE SOLVED WINDOWS (GET ${formatGet(getSec)}) · TLI: ${tliCountdown} · DOI: ${doiCountdown} · ASCENT: ${ascCountdown} · TEI: ${teiCountdown}`,
  };

  const burnoutMassKg = Math.max(
    1,
    totalMassKg - Math.max(0, safeFinite(stats.propulsion.propellantKg, 0))
  );
  const massRatio = totalMassKg > 0 ? totalMassKg / burnoutMassKg : 1;
  patches.live_deltav_note = {
    name: `LIVE PROPULSION BUDGET · ${stats.propulsion.engineLabel} Δv Left: ${Math.round(remDv)} m/s · Isp ${ispSec.toFixed(0)} s · m0/mf ${massRatio.toFixed(2)} · ${liftoffPct.toFixed(liftoffPct < 1 ? 2 : 1)}% of Liftoff`,
  };

  const lorAeroText = reentry
    ? `LIVE REENTRY STATUS · Alt ${formatHudDistance(reentry.earthAltitudeM)} · Speed ${formatSpeed(reentry.earthSpeedMps)} · Heat Shield ${Math.round(safeFinite(reentry.heatShieldTempK, 300))} K · ${safeFinite(reentry.gLoad, 0).toFixed(1)} G · CM ${formatMass(CM_REENTRY_SPEC.cmEntryTotalMassKg)}`
    : ascent
      ? `LIVE LOR RENDEZVOUS · CSM Range ${formatHudDistance(ascent.csmRangeM)} · ΔAlt ${formatHudDistance(ascent.deltaAltitudeM)} · Staged: ${ascent.staged ? "YES" : "NO"} · Docked: ${ascent.docked ? "YES" : "NO"}`
      : `LIVE LOR & ENTRY STATUS · Stack: ${dockLabel} · LM Gear: ${gearLabel} · SM: ${smJettisoned ? "Jettisoned" : "Attached"}`;
  patches.live_lor_aero_note = { name: lorAeroText };

  const { topicId, slideId, lab } = resolveTopicAndSlide(activeSequenceId);
  return {
    patches,
    activeSequenceId,
    activeTopicId: topicId,
    activeSlideId: slideId,
    recommendedLab: lab,
    stats,
  };
}
