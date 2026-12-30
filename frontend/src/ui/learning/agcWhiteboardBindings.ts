/**
 * Pure telemetry-to-whiteboard patch adapter for Perilune's
 * Module 02: Inside the AGC & Information Boundaries Whiteboard.
 *
 * Transforms any `ObservatorySnapshot` (or `null` baseline) into a structurally
 * compatible `WhiteboardModuleBindingResult` updating active computer authority
 * (LVDC vs CMC vs LGC), hardware pipeline highlights, octal registers & counters,
 * scaled Executive resource gauges, 1202/1201 alarm status, and live DAP phase-plane notes.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import { AgcChannelIds, type ObservatorySnapshot } from "../../contracts";
import { formatOctal, formatPhaseLabel, formatSigned, safeFinite } from "../format";
import {
  AGC_BAR_MAX_WIDTH,
  AGC_BAR_MIN_WIDTH,
  AGC_CORE_BLOCK_IDS,
  AGC_PIPELINE_ANCHORS,
  AGC_PIPELINE_ORDER,
  type AgcCoreBlockId,
  type AgcPipelineId,
  type AgcWhiteboardTopicId,
} from "./agcWhiteboardSource";
import type {
  WhiteboardItemPatch,
  WhiteboardLookPatch,
  WhiteboardModuleBindingResult,
} from "./whiteboardTypes";

/** Canonical baseline subtitles for every pipeline block (matching `apollo11AgcWhiteboard.arconis`). */
export const PIPE_BASE_SUBTITLES: Readonly<Record<AgcPipelineId, string>> = {
  pipe_houston: "Tracking & PADs · Never Flies Craft",
  pipe_radio: "1.28 s Light Delay · Uplink/Downlink",
  pipe_crew: "Verb/Noun Keys · Hand Controller",
  pipe_io: "Channels 0o05–0o33 · Counters · Interrupts",
  pipe_core: "15-bit 1s-Comp · 2K RAM · 36K Rope ROM",
  pipe_fsw: "Colossus 249 / Luminary 099",
  pipe_dap: "Phase-Plane Switching · 100 ms T5RUPT",
  pipe_actuators: "DPS/SPS/APS Throttle · Gimbal · RCS",
  pipe_lvdc: "Saturn V Primary Launch & TLI Steering · AGC Monitors P11/P15",
};

/** Canonical baseline subtitles for every core monitor block (matching `apollo11AgcWhiteboard.arconis`). */
export const CORE_BASE_SUBTITLES: Readonly<Record<AgcCoreBlockId, string>> = {
  core_regs: "A 000000 · L 00000 · Q 000000 · Z 04000 · 0 MCT",
  core_counters: "PIPA X/Y/Z · CDU X/Y/Z · TIME1–6 · RNRAD",
  core_exec: "Priority Jobs · 8 Core Sets · 5 VACs · BAILOUT Ready",
  core_dsky: "PROG 63 · VERB 06 · NOUN 68 · ALARMS CLEAR",
  core_dap_state: "Deadband 0.3° · Pitch +0.0° · Jets COAST",
};

// ---------------------------------------------------------------------------
// Palette Constants (Dark Mission Control Blueprint)
// ---------------------------------------------------------------------------

const LOOK_PIPE_STANDBY: WhiteboardLookPatch = {
  fill: "#0d1626",
  line: "#1e2d45",
  lineWidth: 2,
  textColor: "#8ba3c7",
  opacity: 76,
  bold: false,
  dashed: false,
};

const LOOK_PIPE_NOMINAL: WhiteboardLookPatch = {
  fill: "#0f1b2e",
  line: "#2b4266",
  lineWidth: 2,
  textColor: "#eef4ff",
  opacity: 96,
  bold: false,
  dashed: false,
};

const LOOK_PIPE_ACTIVE_CYAN: WhiteboardLookPatch = {
  fill: "#0c2b3d",
  line: "#38e8ff",
  lineWidth: 3,
  textColor: "#eef4ff",
  opacity: 100,
  bold: true,
  dashed: false,
};

const LOOK_PIPE_ACTIVE_AMBER: WhiteboardLookPatch = {
  fill: "#2c1b09",
  line: "#ff9e2c",
  lineWidth: 3,
  textColor: "#eef4ff",
  opacity: 100,
  bold: true,
  dashed: false,
};

const LOOK_PIPE_ALARM_CRIMSON: WhiteboardLookPatch = {
  fill: "#330e17",
  line: "#ff4655",
  lineWidth: 3,
  textColor: "#ffdfe3",
  opacity: 100,
  bold: true,
  dashed: false,
};

const LOOK_PIPE_LVDC_STANDBY: WhiteboardLookPatch = {
  fill: "#0b111c",
  line: "#3a3228",
  lineWidth: 1,
  textColor: "#7a8599",
  opacity: 42,
  bold: false,
  dashed: true,
};

const LOOK_CORE_NOMINAL: WhiteboardLookPatch = {
  fill: "#0e1a2d",
  line: "#2d4a70",
  lineWidth: 2,
  textColor: "#eef4ff",
  opacity: 100,
  bold: false,
  dashed: false,
};

const LOOK_CORE_ACTIVE: WhiteboardLookPatch = {
  fill: "#0c2738",
  line: "#38e8ff",
  lineWidth: 3,
  textColor: "#eef4ff",
  opacity: 100,
  bold: true,
  dashed: false,
};

const LOOK_CORE_WARN: WhiteboardLookPatch = {
  fill: "#2a1b0a",
  line: "#ff9e2c",
  lineWidth: 3,
  textColor: "#eef4ff",
  opacity: 100,
  bold: true,
  dashed: false,
};

const LOOK_CORE_ALARM: WhiteboardLookPatch = {
  fill: "#330e17",
  line: "#ff4655",
  lineWidth: 3,
  textColor: "#ffdfe3",
  opacity: 100,
  bold: true,
  dashed: false,
};

const LOOK_NOTE_NOMINAL: WhiteboardLookPatch = {
  fill: "#081523",
  line: "#32f59a",
  lineWidth: 1,
  textColor: "#32f59a",
  dashed: true,
};

const LOOK_NOTE_WARN: WhiteboardLookPatch = {
  fill: "#241809",
  line: "#ff9e2c",
  lineWidth: 2,
  textColor: "#ffbe6b",
  dashed: true,
};

const LOOK_NOTE_ALARM: WhiteboardLookPatch = {
  fill: "#2e0d15",
  line: "#ff4655",
  lineWidth: 2,
  textColor: "#ff909a",
  dashed: false,
};

type BarTone = "cyan" | "emerald" | "amber" | "crimson";

const BAR_LOOK_BY_TONE: Readonly<Record<BarTone, WhiteboardLookPatch>> = {
  cyan: { fill: "#38e8ff", line: "#38e8ff", textColor: "#05070b", bold: true },
  emerald: { fill: "#32f59a", line: "#32f59a", textColor: "#05070b", bold: true },
  amber: { fill: "#ff9e2c", line: "#ff9e2c", textColor: "#05070b", bold: true },
  crimson: { fill: "#ff4655", line: "#ff4655", textColor: "#eef4ff", bold: true },
};

// ---------------------------------------------------------------------------
// Pure Helpers
// ---------------------------------------------------------------------------

function clamp01(value: number): number {
  const safe = safeFinite(value, 0);
  return Math.min(1, Math.max(0, safe));
}

function formatAlarmOctal(code: number | null): string {
  if (code === null || !Number.isFinite(code)) {
    return "CLEAR";
  }
  return Math.trunc(code).toString(8).padStart(4, "0");
}

function formatDskyReg(sign: "+" | "-" | " ", digits: string): string {
  const cleanSign = sign === " " ? "+" : sign;
  const cleanDigits = digits.trim().length > 0 ? digits : "00000";
  return `${cleanSign}${cleanDigits}`;
}

function formatJetVerdict(firing: -1 | 0 | 1): string {
  if (firing > 0) return "+JET";
  if (firing < 0) return "-JET";
  return "COAST";
}

/**
 * Compute width and overflow-safe adaptive text for an AGC Executive resource gauge bar.
 * - `width >= 165` -> full descriptive label
 * - `width >= 52` -> compact percentage label
 * - `width < 52` -> empty string `""` (bar fill stays visible, zero text overflow)
 */
export function buildAgcResourceBarPatch(
  fraction: number,
  fullLabel: string,
  compactLabel: string,
  tone: BarTone
): WhiteboardItemPatch {
  const frac = clamp01(fraction);
  const width = Math.round(AGC_BAR_MIN_WIDTH + (AGC_BAR_MAX_WIDTH - AGC_BAR_MIN_WIDTH) * frac);
  const name = width >= 165 ? fullLabel : width >= 52 ? compactLabel : "";
  return {
    hidden: false,
    width,
    name,
    look: BAR_LOOK_BY_TONE[tone],
  };
}

type ActiveComputerKind = "LVDC" | "CMC" | "LGC";

function isFreeFlyingLmCislunar(snapshot: ObservatorySnapshot): boolean {
  return (
    snapshot.stage.id === "CISLUNAR_LOI" &&
    (Boolean(snapshot.mission?.propellants.lmUndocked) ||
      snapshot.phase === "LM_UNDOCKING" ||
      snapshot.phase === "DOI_BURN")
  );
}

function resolveActiveComputer(snapshot: ObservatorySnapshot): ActiveComputerKind {
  if (snapshot.lvdc?.authority === "LVDC_PRIMARY") {
    return "LVDC";
  }
  if (
    snapshot.stage.id === "POWERED_DESCENT" ||
    isFreeFlyingLmCislunar(snapshot) ||
    (snapshot.stage.id === "LUNAR_ASCENT_RENDEZVOUS" &&
      snapshot.phase !== "DOCKED_LUNAR_ORBIT" &&
      snapshot.phase !== "LM_JETTISON")
  ) {
    return "LGC";
  }
  return "CMC";
}

function estimateOneWayLightDelaySec(snapshot: ObservatorySnapshot): number {
  if (snapshot.stage.id === "LAUNCH_TLI") {
    return 0.01;
  }
  if (snapshot.stage.id === "CISLUNAR_LOI") {
    const distEarthM = safeFinite(snapshot.cislunar?.earthDistanceM ?? 180_000_000, 180_000_000);
    return Math.max(0.01, distEarthM / 299_792_458);
  }
  if (snapshot.stage.id === "TEI_REENTRY_SPLASHDOWN") {
    const altM = safeFinite(snapshot.reentry?.earthAltitudeM ?? 200_000_000, 200_000_000);
    return Math.max(0.01, altM / 299_792_458);
  }
  return 1.28;
}

// ---------------------------------------------------------------------------
// Null Snapshot Baseline Builder
// ---------------------------------------------------------------------------

function buildNullAgcBindings(): WhiteboardModuleBindingResult {
  const patches: Record<string, WhiteboardItemPatch> = {};

  for (const id of AGC_PIPELINE_ORDER) {
    patches[id] = {
      look:
        id === "pipe_core" || id === "pipe_fsw" || id === "pipe_dap"
          ? LOOK_PIPE_ACTIVE_CYAN
          : LOOK_PIPE_NOMINAL,
      subtitle: PIPE_BASE_SUBTITLES[id],
    };
  }
  patches.pipe_lvdc = {
    look: LOOK_PIPE_LVDC_STANDBY,
    subtitle: PIPE_BASE_SUBTITLES.pipe_lvdc,
  };

  for (const id of AGC_CORE_BLOCK_IDS) {
    patches[id] = {
      look: id === "core_exec" ? LOOK_CORE_ACTIVE : LOOK_CORE_NOMINAL,
      subtitle: CORE_BASE_SUBTITLES[id],
    };
  }

  const anchor = AGC_PIPELINE_ANCHORS.pipe_core;
  patches.agc_live_marker = {
    x: anchor.x,
    y: anchor.markerY,
    width: anchor.width,
    name: "LIVE · BLOCK II AGC",
    look: { fill: "#38e8ff", line: "#eef4ff", textColor: "#05070b", bold: true },
  };
  patches.agc_live_banner = {
    name: "LIVE AVIONICS · ACTIVE: LGC (BLOCK II AGC) · PROG 63 · VERB 06 · NOUN 68 · SERVICER · 0 MCT · ALARMS CLEAR",
    look: { line: "#38e8ff", fill: "#071120", textColor: "#eef4ff" },
  };

  patches.bar_exec_load = buildAgcResourceBarPatch(0.18, "EXEC 18% · NOMINAL", "18%", "emerald");
  patches.bar_core_sets = buildAgcResourceBarPatch(2 / 8, "CORE SETS 2/8 · 25%", "25%", "cyan");
  patches.bar_vac_slots = buildAgcResourceBarPatch(1 / 5, "VAC SLOTS 1/5 · 20%", "20%", "amber");

  patches.core_live_ledger = {
    name: [
      "### LIVE REGISTER & COUNTER LEDGER",
      "**Active Computer:** LGC (Block II AGC)",
      "**Current Routine:** SERVICER",
      "**MCT Executed:** 0 cycles (0.00 ms)",
      "**Registers:** A `000000` · L `00000` · Q `000000` · Z `04000`",
      "**Banks:** EB `00000` · FB `00000` · INHINT `OFF`",
      "",
      "### HARDWARE COUNTERS (OCTAL)",
      "- **TIME1 / TIME2:** `00000` / `00000`",
      "- **PIPA X / Y / Z:** `00000` / `00000` / `00000`",
      "- **CDU X / Y / Z:** `00000` / `00000` / `00000`",
      "- **Radar RNG / VEL:** `00000` / `00000`",
      "",
      "### DSKY REGISTERS & ALARMS",
      "- **R1 / R2 / R3:** `+00000` / `+00000` / `+00000`",
      "- **Alarms / BAILOUTs:** CLEAR · 0 restarts",
    ].join("\n"),
  };

  patches.live_boundaries_note = {
    name: "LIVE INFORMATION BOUNDARY · Active: LGC · One-Way Light Delay: ~1.28 s · I/O Channels: 0o05–0o33 Nominal · PIPA/CDU Counters Integrating",
    look: LOOK_NOTE_NOMINAL,
  };
  patches.live_1202_note = {
    name: "LIVE EXECUTIVE STATUS · CPU Load: 18% · Core Sets: 2/8 · VACs: 1/5 · BAILOUT Restarts: 0 · Alarm: CLEAR",
    look: LOOK_NOTE_NOMINAL,
  };
  patches.live_dap_note = {
    name: "LIVE DAP PHASE PLANE · Deadband: ±0.3° TIGHT · Pitch e +0.00° / ė +0.00°/s · Roll +0.00° · Yaw +0.00° · Jets: COAST",
    look: LOOK_NOTE_NOMINAL,
  };

  return {
    patches,
    activeFocusId: "pipe_core",
    activeTopicId: "topic_core_isa",
    activeSlideId: "slide_agc_overview",
    recommendedLab: "agc-exec",
  };
}

// ---------------------------------------------------------------------------
// Live Snapshot Binding Builder
// ---------------------------------------------------------------------------

/** Build live Arconis whiteboard item patches for Module 02 from any telemetry snapshot. */
export function buildAgcWhiteboardPatches(
  snapshot: ObservatorySnapshot | null
): WhiteboardModuleBindingResult {
  if (!snapshot) {
    return buildNullAgcBindings();
  }

  const patches: Record<string, WhiteboardItemPatch> = {};
  const { agc, dap, lvdc } = snapshot;
  const activeComputer = resolveActiveComputer(snapshot);
  const isLvdcPrimary = activeComputer === "LVDC";
  const phaseLabel = formatPhaseLabel(snapshot.phase);

  // Executive & Alarm metrics
  const execLoadPct = Math.max(0, safeFinite(agc.execLoadPct, 0));
  const execPctInt = Math.round(execLoadPct);
  const coreSetsMax = Math.max(1, Math.round(safeFinite(agc.coreSetsMax, 8)));
  const coreSetsUsed = Math.max(0, Math.round(safeFinite(agc.coreSetsUsed, 0)));
  const vacMax = Math.max(1, Math.round(safeFinite(agc.vacMax, 5)));
  const vacUsed = Math.max(0, Math.round(safeFinite(agc.vacUsed, 0)));
  const restartCount = Math.max(0, Math.round(safeFinite(agc.restartCount, 0)));
  const dskyAlarmCode =
    typeof agc.dsky.alarmCode === "number" && Number.isFinite(agc.dsky.alarmCode)
      ? agc.dsky.alarmCode
      : null;
  const lastAlarmCode =
    typeof agc.lastAlarmCode === "number" && Number.isFinite(agc.lastAlarmCode)
      ? agc.lastAlarmCode
      : null;
  const activeAlarmCode = dskyAlarmCode ?? lastAlarmCode;
  const isAlarmOverload = execLoadPct >= 85 || dskyAlarmCode !== null;
  const isHighLoadWarn = !isAlarmOverload && (execLoadPct >= 65 || coreSetsUsed >= coreSetsMax - 1);

  // DSKY & Routine
  const progStr =
    agc.dsky.prog.trim() ||
    String(Math.round(safeFinite(snapshot.klumpp.program, 0))).padStart(2, "0");
  const verbStr = agc.dsky.verb.trim() || "--";
  const nounStr = agc.dsky.noun.trim() || "--";
  const routine = agc.currentRoutine.trim() || "SERVICER";
  const cycles = Math.max(0, Math.round(safeFinite(agc.registers.cycles, 0)));
  const mctMs = (cycles * 11.7) / 1000;

  // Radio / LOS & Light Delay (separate Earth reentry plasma blackout vs lunar far-side LOS)
  const lightDelaySec = estimateOneWayLightDelaySec(snapshot);
  const isPlasmaBlackout = Boolean(snapshot.reentry?.commBlackout);
  const isLunarLos = Boolean(snapshot.cislunar?.losBehindMoon);
  const inLos = isPlasmaBlackout || isLunarLos;
  const radioSubtitle = isPlasmaBlackout
    ? "PLASMA COMM BLACKOUT · Onboard CMC Guidance"
    : isLunarLos
      ? "FAR-SIDE LOS BLACKOUT · Onboard Autonomous"
      : `${lightDelaySec.toFixed(2)} s Light Delay · ${agc.dsky.lamps.uplinkActy ? "UPLINK ACTY" : "Downlink Telemetry"}`;

  // DAP State
  const pitchE = safeFinite(dap.pitch.current.angleErrorDeg, 0);
  const pitchRate = safeFinite(dap.pitch.current.rateErrorDegPerSec, 0);
  const rollE = safeFinite(dap.roll.current.angleErrorDeg, 0);
  const yawE = safeFinite(dap.yaw.current.angleErrorDeg, 0);
  const deadbandDeg = Math.max(
    0.1,
    safeFinite(dap.pitch.deadbandDeg, dap.wideDeadband ? 5.0 : 0.3)
  );
  const anyJetFiring =
    dap.pitch.current.firing !== 0 || dap.roll.current.firing !== 0 || dap.yaw.current.firing !== 0;
  const pyJetsWord = safeFinite(agc.channels.values[AgcChannelIds.CHAN_PYJETS] ?? 0, 0);
  const rollJetsWord = safeFinite(agc.channels.values[AgcChannelIds.CHAN_ROLLJETS] ?? 0, 0);
  const freeFlyingLm = isFreeFlyingLmCislunar(snapshot);
  const activeThrottleFrac =
    snapshot.launch !== undefined
      ? snapshot.launch.engineThrustN > 0
        ? 1
        : 0
      : snapshot.cislunar !== undefined
        ? snapshot.cislunar.engineIgnited
          ? 1
          : snapshot.vehicle.dps.ignited || freeFlyingLm
            ? safeFinite(snapshot.vehicle.dps.throttleActual, 0)
            : 0
        : snapshot.reentry !== undefined
          ? snapshot.reentry.spsIgnited
            ? 1
            : 0
          : snapshot.ascent !== undefined
            ? snapshot.ascent.apsIgnited
              ? 1
              : 0
            : safeFinite(snapshot.vehicle.dps.throttleActual, 0);
  const throttlePct = Math.round(clamp01(activeThrottleFrac) * 100);

  // Mission Control PAD / UPRUPT messages received aboard
  const receivedCount = snapshot.received?.length ?? 0;
  const openMessagesCount =
    snapshot.received?.filter((msg) => msg.fate === "OPEN" || msg.fate === "LOADING").length ?? 0;
  const houstonNominalSubtitle =
    receivedCount === 0
      ? PIPE_BASE_SUBTITLES.pipe_houston
      : openMessagesCount > 0
        ? `${openMessagesCount} Open PAD${openMessagesCount === 1 ? "" : "s"} (${receivedCount} Rcvd) · Never Flies Craft`
        : `${receivedCount} PAD${receivedCount === 1 ? "" : "s"} Rcvd · Never Flies Craft`;

  // ---- Pipeline Blocks (EVERY pipe_* ALWAYS gets a defined subtitle!) ----
  patches.pipe_houston = {
    look: inLos ? LOOK_PIPE_STANDBY : LOOK_PIPE_NOMINAL,
    subtitle: isPlasmaBlackout
      ? "Plasma Sheath Blackout · Waiting AOS"
      : isLunarLos
        ? "Signal Blocked Behind Moon · Waiting AOS"
        : houstonNominalSubtitle,
  };
  patches.pipe_radio = {
    look: inLos
      ? LOOK_PIPE_ACTIVE_AMBER
      : agc.dsky.lamps.uplinkActy
        ? LOOK_PIPE_ACTIVE_CYAN
        : LOOK_PIPE_NOMINAL,
    subtitle: radioSubtitle,
  };
  patches.pipe_crew = {
    look: agc.dsky.verbNounFlash ? LOOK_PIPE_ACTIVE_AMBER : LOOK_PIPE_NOMINAL,
    subtitle: `DSKY P${progStr} V${verbStr} N${nounStr} · ${snapshot.controlMode.replace(/_/g, " ")}`,
  };
  patches.pipe_io = {
    look: isAlarmOverload
      ? LOOK_PIPE_ALARM_CRIMSON
      : isLvdcPrimary
        ? LOOK_PIPE_NOMINAL
        : LOOK_PIPE_ACTIVE_CYAN,
    subtitle: isAlarmOverload
      ? "COUNTER FLOOD · Cycle-Stealing Active!"
      : `Ch 0o05=${formatOctal(pyJetsWord, 3)} · 0o06=${formatOctal(rollJetsWord, 3)} · Counters Live`,
  };
  patches.pipe_core = {
    look: isAlarmOverload
      ? LOOK_PIPE_ALARM_CRIMSON
      : isLvdcPrimary
        ? LOOK_PIPE_STANDBY
        : LOOK_PIPE_ACTIVE_CYAN,
    subtitle: isAlarmOverload
      ? activeAlarmCode !== null
        ? `ALARM ${formatAlarmOctal(activeAlarmCode)} · CPU ${execPctInt}% · BAILOUT`
        : `EXEC OVERLOAD · CPU ${execPctInt}% · BAILOUT RISK`
      : isLvdcPrimary
        ? `Backup Monitor · ${cycles.toLocaleString("en-US")} MCT`
        : `${activeComputer} Primary · ${execPctInt}% Load · ${cycles.toLocaleString("en-US")} MCT`,
  };
  patches.pipe_fsw = {
    look: isAlarmOverload
      ? LOOK_PIPE_ACTIVE_AMBER
      : isLvdcPrimary
        ? LOOK_PIPE_STANDBY
        : LOOK_PIPE_ACTIVE_CYAN,
    subtitle:
      activeComputer === "LGC"
        ? `Luminary 099 · ${routine} · P${progStr}`
        : `Colossus 249 · ${routine} · P${progStr}`,
  };
  patches.pipe_dap = {
    look: isLvdcPrimary
      ? LOOK_PIPE_STANDBY
      : anyJetFiring
        ? LOOK_PIPE_ACTIVE_AMBER
        : LOOK_PIPE_ACTIVE_CYAN,
    subtitle: isLvdcPrimary
      ? "Standby · LVDC Steering Saturn V"
      : `±${deadbandDeg.toFixed(1)}° ${dap.wideDeadband ? "WIDE" : "TIGHT"} · Pitch ${formatJetVerdict(dap.pitch.current.firing)}`,
  };
  patches.pipe_actuators = {
    look: isLvdcPrimary
      ? LOOK_PIPE_ACTIVE_AMBER
      : throttlePct > 0 || anyJetFiring
        ? LOOK_PIPE_ACTIVE_AMBER
        : LOOK_PIPE_ACTIVE_CYAN,
    subtitle: isLvdcPrimary
      ? `Saturn V Gimbal & Engines · Throttle ${throttlePct}%`
      : `Throttle ${throttlePct}% · RCS ${anyJetFiring ? "FIRING" : "COAST"}`,
  };

  // Parallel Saturn V LVDC Block
  const lvdcModeLabel = lvdc?.majorModeLabel?.trim() || lvdc?.mode || "DETACHED";
  patches.pipe_lvdc = {
    look: isLvdcPrimary ? LOOK_PIPE_ACTIVE_AMBER : LOOK_PIPE_LVDC_STANDBY,
    subtitle: isLvdcPrimary
      ? `LVDC PRIMARY · ${lvdcModeLabel} · IGM Pitch ${formatSigned(safeFinite(lvdc?.igmPitchCmdDeg ?? 0, 0), 1)}°`
      : lvdc
        ? `${lvdc.authority} · ${lvdcModeLabel} · AGC Monitoring`
        : "DETACHED · S-IVB Spent · Block II AGC in Primary Command",
  };

  // ---- Top Banner & Moving Active Marker ----
  const alarmBannerText =
    dskyAlarmCode !== null
      ? `ALARM ${formatAlarmOctal(dskyAlarmCode)} (BAILOUT #${restartCount})`
      : isAlarmOverload
        ? `CPU ${execPctInt}% OVERLOAD`
        : lastAlarmCode !== null
          ? `LAST ALARM ${formatAlarmOctal(lastAlarmCode)} · RECOVERED (${restartCount} RESTARTS)`
          : "ALARMS CLEAR";

  patches.agc_live_banner = {
    name: `LIVE AVIONICS · ACTIVE: ${activeComputer} · ${phaseLabel} · PROG ${progStr} · V${verbStr} N${nounStr} · ${routine} · ${cycles.toLocaleString("en-US")} MCT · ${alarmBannerText}`,
    look: isAlarmOverload
      ? { fill: "#2e0d15", line: "#ff4655", textColor: "#ffdfe3" }
      : isLvdcPrimary
        ? { fill: "#241708", line: "#ff9e2c", textColor: "#eef4ff" }
        : { fill: "#071120", line: "#38e8ff", textColor: "#eef4ff" },
  };

  const markerTarget: AgcPipelineId = isAlarmOverload
    ? "pipe_core"
    : isLvdcPrimary
      ? "pipe_lvdc"
      : anyJetFiring
        ? "pipe_dap"
        : "pipe_core";
  const markerAnchor = AGC_PIPELINE_ANCHORS[markerTarget];
  patches.agc_live_marker = {
    x: markerAnchor.x,
    y: markerAnchor.markerY,
    width: Math.min(390, markerAnchor.width),
    name: isAlarmOverload
      ? activeAlarmCode !== null
        ? `ALARM ${formatAlarmOctal(activeAlarmCode)} · BAILOUT`
        : `CPU ${execPctInt}% OVERLOAD`
      : isLvdcPrimary
        ? "LIVE · IBM LVDC PRIMARY"
        : `LIVE · ${activeComputer} ${routine}`,
    look: isAlarmOverload
      ? { fill: "#ff4655", line: "#eef4ff", textColor: "#eef4ff", bold: true }
      : isLvdcPrimary
        ? { fill: "#ff9e2c", line: "#eef4ff", textColor: "#05070b", bold: true }
        : { fill: "#38e8ff", line: "#eef4ff", textColor: "#05070b", bold: true },
  };

  // ---- Core Monitor Subsystems (EVERY core_* ALWAYS gets a defined subtitle!) ----
  const regA = formatOctal(agc.registers.a, 6);
  const regL = formatOctal(agc.registers.l, 5);
  const regQ = formatOctal(agc.registers.q, 6);
  const regZ = formatOctal(agc.registers.z, 5);

  patches.core_regs = {
    look: isLvdcPrimary ? LOOK_CORE_NOMINAL : LOOK_CORE_ACTIVE,
    subtitle: `A ${regA} · L ${regL} · Q ${regQ} · Z ${regZ} · ${cycles.toLocaleString("en-US")} MCT`,
  };
  patches.core_counters = {
    look: isAlarmOverload ? LOOK_CORE_WARN : LOOK_CORE_NOMINAL,
    subtitle: `PIPA ${formatOctal(agc.counters.pipax, 5)}/${formatOctal(agc.counters.pipay, 5)}/${formatOctal(agc.counters.pipaz, 5)} · T1 ${formatOctal(agc.counters.time1, 5)} · RNRAD ${formatOctal(agc.counters.radarRng, 5)}`,
  };
  patches.core_exec = {
    look: isAlarmOverload ? LOOK_CORE_ALARM : isHighLoadWarn ? LOOK_CORE_WARN : LOOK_CORE_ACTIVE,
    subtitle: `CPU ${execPctInt}% · Core Sets ${coreSetsUsed}/${coreSetsMax} · VAC ${vacUsed}/${vacMax} · Restarts ${restartCount}`,
  };
  patches.core_dsky = {
    look:
      dskyAlarmCode !== null
        ? LOOK_CORE_ALARM
        : agc.dsky.verbNounFlash
          ? LOOK_CORE_WARN
          : LOOK_CORE_NOMINAL,
    subtitle: `PROG ${progStr} · VERB ${verbStr} · NOUN ${nounStr} · ${alarmBannerText}`,
  };
  patches.core_dap_state = {
    look: anyJetFiring ? LOOK_CORE_WARN : LOOK_CORE_NOMINAL,
    subtitle: `Deadband ±${deadbandDeg.toFixed(1)}° · Pitch ${formatSigned(pitchE, 2)}° (${formatSigned(pitchRate, 2)}°/s) · ${formatJetVerdict(dap.pitch.current.firing)}`,
  };

  // ---- 3 Live Scaled Resource Bars ----
  const execTone: BarTone = isAlarmOverload ? "crimson" : execLoadPct >= 65 ? "amber" : "emerald";
  const coreTone: BarTone =
    coreSetsUsed >= coreSetsMax ? "crimson" : coreSetsUsed >= coreSetsMax - 1 ? "amber" : "cyan";
  const vacTone: BarTone = vacUsed >= vacMax ? "crimson" : vacUsed >= vacMax - 1 ? "amber" : "cyan";

  const corePctInt = Math.round(clamp01(coreSetsUsed / coreSetsMax) * 100);
  const vacPctInt = Math.round(clamp01(vacUsed / vacMax) * 100);

  patches.bar_exec_load = buildAgcResourceBarPatch(
    execLoadPct / 100,
    `EXEC ${execPctInt}% · ${isAlarmOverload ? "OVERLOAD" : execLoadPct >= 65 ? "HIGH" : "NOMINAL"}`,
    `${execPctInt}%`,
    execTone
  );
  patches.bar_core_sets = buildAgcResourceBarPatch(
    coreSetsUsed / coreSetsMax,
    `CORE SETS ${coreSetsUsed}/${coreSetsMax} · ${corePctInt}%`,
    `${corePctInt}%`,
    coreTone
  );
  patches.bar_vac_slots = buildAgcResourceBarPatch(
    vacUsed / vacMax,
    `VAC SLOTS ${vacUsed}/${vacMax} · ${vacPctInt}%`,
    `${vacPctInt}%`,
    vacTone
  );

  // ---- Live Register & Counter Inspection Ledger ----
  const r1Text = formatDskyReg(agc.dsky.r1.sign, agc.dsky.r1.digits);
  const r2Text = formatDskyReg(agc.dsky.r2.sign, agc.dsky.r2.digits);
  const r3Text = formatDskyReg(agc.dsky.r3.sign, agc.dsky.r3.digits);

  patches.core_live_ledger = {
    name: [
      "### LIVE REGISTER & COUNTER LEDGER",
      `**Active Computer:** ${activeComputer} (${activeComputer === "LVDC" ? "Saturn V IU" : activeComputer === "LGC" ? "LM-5 Eagle" : "CSM-107 Columbia"})`,
      `**Current Routine:** ${routine} (P${progStr})`,
      `**MCT Executed:** ${cycles.toLocaleString("en-US")} cycles (${mctMs.toFixed(2)} ms)`,
      `**Registers:** A \`${regA}\` · L \`${regL}\` · Q \`${regQ}\` · Z \`${regZ}\``,
      `**Banks:** EB \`${formatOctal(agc.registers.eb, 5)}\` · FB \`${formatOctal(agc.registers.fb, 5)}\` · INHINT \`${agc.registers.inhint ? "ON" : "OFF"}\``,
      "",
      "### HARDWARE COUNTERS (OCTAL)",
      `- **TIME1 / TIME2:** \`${formatOctal(agc.counters.time1, 5)}\` / \`${formatOctal(agc.counters.time2, 5)}\``,
      `- **PIPA X / Y / Z:** \`${formatOctal(agc.counters.pipax, 5)}\` / \`${formatOctal(agc.counters.pipay, 5)}\` / \`${formatOctal(agc.counters.pipaz, 5)}\``,
      `- **CDU X / Y / Z:** \`${formatOctal(agc.counters.cdux, 5)}\` / \`${formatOctal(agc.counters.cduy, 5)}\` / \`${formatOctal(agc.counters.cduz, 5)}\``,
      `- **Radar RNG / VEL:** \`${formatOctal(agc.counters.radarRng, 5)}\` / \`${formatOctal(agc.counters.radarVel, 5)}\``,
      "",
      "### DSKY REGISTERS & ALARMS",
      `- **R1 / R2 / R3:** \`${r1Text}\` / \`${r2Text}\` / \`${r3Text}\``,
      `- **Alarms / BAILOUTs:** ${alarmBannerText} · ${restartCount} restarts`,
    ].join("\n"),
    look: isAlarmOverload
      ? { fill: "#210b12", line: "#ff4655", textColor: "#ffdfe3" }
      : { fill: "#071120", line: "#38e8ff", textColor: "#eef4ff" },
  };

  // ---- Deep-Dive Live Status Notes ----
  const radioNoteText = isPlasmaBlackout
    ? "REENTRY PLASMA BLACKOUT"
    : isLunarLos
      ? "FAR-SIDE LOS BLACKOUT"
      : `${lightDelaySec.toFixed(2)} s one-way`;

  patches.live_boundaries_note = {
    name: `LIVE INFORMATION BOUNDARY · Active: ${activeComputer} · Radio: ${radioNoteText} · PIPA/CDU Counters Active · Ch 0o05=${formatOctal(pyJetsWord, 3)} / 0o06=${formatOctal(rollJetsWord, 3)}`,
    look: inLos ? LOOK_NOTE_WARN : LOOK_NOTE_NOMINAL,
  };

  patches.live_1202_note = {
    name: isAlarmOverload
      ? activeAlarmCode !== null
        ? `ALARM ${formatAlarmOctal(activeAlarmCode)} ACTIVE · CPU Load: ${execPctInt}% · Core Sets: ${coreSetsUsed}/${coreSetsMax} · VACs: ${vacUsed}/${vacMax} · BAILOUT Restarts: ${restartCount} (Guidance & DAP Protected!)`
        : `EXEC OVERLOAD · CPU Load: ${execPctInt}% · Core Sets: ${coreSetsUsed}/${coreSetsMax} · VACs: ${vacUsed}/${vacMax} · BAILOUT Restarts: ${restartCount} (Approaching 1202/1201 Threshold)`
      : `LIVE EXECUTIVE STATUS · CPU Load: ${execPctInt}% · Core Sets: ${coreSetsUsed}/${coreSetsMax} · VACs: ${vacUsed}/${vacMax} · BAILOUT Restarts: ${restartCount} · Alarm: ${formatAlarmOctal(activeAlarmCode)}`,
    look: isAlarmOverload ? LOOK_NOTE_ALARM : isHighLoadWarn ? LOOK_NOTE_WARN : LOOK_NOTE_NOMINAL,
  };

  patches.live_dap_note = {
    name: `LIVE DAP PHASE PLANE · Deadband: ±${deadbandDeg.toFixed(1)}° ${dap.wideDeadband ? "WIDE" : "TIGHT"}${dap.minImpulseMode ? " (MIN-IMP)" : ""} · Pitch e ${formatSigned(pitchE, 2)}° / ė ${formatSigned(pitchRate, 2)}°/s · Roll ${formatSigned(rollE, 2)}° · Yaw ${formatSigned(yawE, 2)}° · Jets: ${formatJetVerdict(dap.pitch.current.firing)}`,
    look: anyJetFiring ? LOOK_NOTE_WARN : LOOK_NOTE_NOMINAL,
  };

  // ---- Follow-Live Routing ----
  let activeFocusId: string = "pipe_core";
  let activeTopicId: AgcWhiteboardTopicId = "topic_core_isa";
  let activeSlideId = "slide_agc_core";

  if (isAlarmOverload) {
    activeFocusId = "topic_1202";
    activeTopicId = "topic_1202";
    activeSlideId = "slide_agc_1202";
  } else if (isLvdcPrimary) {
    activeFocusId = "pipe_lvdc";
    activeTopicId = "topic_boundaries";
    activeSlideId = "slide_agc_lvdc";
  } else if (inLos) {
    activeFocusId = "topic_boundaries";
    activeTopicId = "topic_boundaries";
    activeSlideId = "slide_agc_boundaries";
  } else if (anyJetFiring) {
    activeFocusId = "topic_dap_plane";
    activeTopicId = "topic_dap_plane";
    activeSlideId = "slide_agc_dap";
  }

  return {
    patches,
    activeFocusId,
    activeTopicId,
    activeSlideId,
    recommendedLab: "agc-exec",
  };
}
