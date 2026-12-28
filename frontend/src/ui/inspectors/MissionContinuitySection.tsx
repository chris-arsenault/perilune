import {
  CSM_SPEC,
  SATURN_V_STAGES,
  type AscentRendezvousTelemetry,
  type CislunarTelemetry,
  type MissionContinuityTelemetry,
  type ReentryTelemetry,
} from "../../contracts";
import { formatGet, formatMass, safeFinite } from "../format";
import { useExplain } from "../observatoryPopupContext";
import {
  buildMissionContinuityOverviewPopup,
  buildMissionDockPopup,
  buildMissionGearPopup,
  buildMissionHandoffPopup,
  buildMissionManeuverWindowsPopup,
  buildMissionPropellantTreePopup,
  buildMissionSmJettisonPopup,
  buildMissionStagingPopup,
} from "../popupContentInspectors";

export interface MissionContinuitySectionProps {
  mission: MissionContinuityTelemetry;
  cislunar?: CislunarTelemetry | null;
  ascent?: AscentRendezvousTelemetry | null;
  reentry?: ReentryTelemetry | null;
}

const S1C_INITIAL_PROP_KG = SATURN_V_STAGES[0].propellantMassKg;
const S2_INITIAL_PROP_KG = SATURN_V_STAGES[1].propellantMassKg;
const S4B_INITIAL_PROP_KG = SATURN_V_STAGES[2].propellantMassKg;
const SPS_INITIAL_PROP_KG = CSM_SPEC.spsPropellantLoadedKg;
/** Authentic LM-5 Eagle initial usable DPS propellant (3,154 kg fuel + 5,046 kg oxidizer). */
const LM_DPS_INITIAL_PROP_KG = 8_200;
/** Authentic LM-5 Eagle initial usable APS propellant (892 kg fuel + 1,427 kg oxidizer). */
const LM_APS_INITIAL_PROP_KG = 2_319;

function pctOf(valueKg: number, initialKg: number): number {
  if (!Number.isFinite(valueKg) || !Number.isFinite(initialKg) || initialKg <= 0) {
    return 0;
  }
  return Math.max(0, Math.min(100, (valueKg / initialKg) * 100));
}

function formatGearStatus(frac: number): { label: string; toneClass: string } {
  const clamped = Math.max(0, Math.min(1, safeFinite(frac, 0)));
  if (clamped >= 0.999) {
    return { label: "DEPLOYED & LOCKED", toneClass: "obs-txt-emerald" };
  }
  if (clamped > 0.001) {
    return { label: `DEPLOYING ${Math.round(clamped * 100)}%`, toneClass: "obs-txt-amber" };
  }
  return { label: "STOWED IN SLA", toneClass: "obs-txt-dim" };
}

function formatDockStatus(
  mission: MissionContinuityTelemetry,
  cislunar: CislunarTelemetry | null,
  ascent: AscentRendezvousTelemetry | null,
  reentry: ReentryTelemetry | null
): { label: string; toneClass: string } {
  if (mission.activeLeg === "RETURN" || reentry) {
    return reentry && !reentry.lmJettisoned
      ? { label: "DOCKED PRE-TEI", toneClass: "obs-txt-emerald" }
      : { label: "LM JETTISONED", toneClass: "obs-txt-cyan" };
  }
  if (ascent?.docked) {
    return { label: "HARD DOCKED", toneClass: "obs-txt-emerald" };
  }
  if (mission.activeLeg === "ASCENT") {
    return { label: "RENDEZVOUS", toneClass: "obs-txt-amber" };
  }
  if (mission.propellants.lmUndocked || mission.activeLeg === "DESCENT") {
    return { label: "UNDOCKED", toneClass: "obs-txt-emerald" };
  }
  if (mission.activeLeg === "LAUNCH") {
    return { label: "STOWED IN SLA", toneClass: "obs-txt-dim" };
  }
  if (cislunar) {
    if (cislunar.lmDocked) {
      return { label: "DOCKED", toneClass: "obs-txt-cyan" };
    }
    if (cislunar.stackConfig === "SIVB_STACK") {
      return { label: "STOWED IN SLA", toneClass: "obs-txt-dim" };
    }
    return { label: "TD&E EXTRACTION", toneClass: "obs-txt-amber" };
  }
  return { label: "DOCKED", toneClass: "obs-txt-cyan" };
}

const MISSION_LEGS: readonly {
  readonly id: MissionContinuityTelemetry["activeLeg"];
  readonly label: string;
  readonly accentClass: string;
}[] = [
  { id: "LAUNCH", label: "LAUNCH", accentClass: "is-leg-launch" },
  { id: "CISLUNAR", label: "CISLUNAR", accentClass: "is-leg-cislunar" },
  { id: "DESCENT", label: "DESCENT", accentClass: "is-leg-descent" },
  { id: "ASCENT", label: "ASCENT", accentClass: "is-leg-ascent" },
  { id: "RETURN", label: "RETURN", accentClass: "is-leg-return" },
];

export function MissionContinuitySection({
  mission,
  cislunar = null,
  ascent = null,
  reentry = null,
}: MissionContinuitySectionProps) {
  const explain = useExplain();
  const { propellants } = mission;
  const activeLegIdx = MISSION_LEGS.findIndex((leg) => leg.id === mission.activeLeg);
  const gear = formatGearStatus(propellants.lmGearDeployFrac);
  const dock = formatDockStatus(mission, cislunar, ascent, reentry);
  const lmStaged = Boolean(propellants.lmStaged || ascent?.staged);
  const showLmStaging =
    propellants.lmStaged !== undefined || mission.activeLeg === "ASCENT" || ascent !== null;
  const smJettisoned = Boolean(
    propellants.smJettisoned || mission.smJettisoned || reentry?.smJettisoned
  );
  const showSmJettison =
    propellants.smJettisoned !== undefined ||
    mission.smJettisoned !== undefined ||
    mission.activeLeg === "RETURN" ||
    reentry !== null;
  const lmDpsTotalKg =
    Math.max(0, safeFinite(propellants.lmDpsFuelKg, 0)) +
    Math.max(0, safeFinite(propellants.lmDpsOxKg, 0));
  const hasAscentWindow = mission.ascentWindowSec !== null && mission.ascentWindowSec !== undefined;
  const hasTeiWindow = mission.teiWindowSec !== null && mission.teiWindowSec !== undefined;
  const hasMccReturn =
    mission.mccReturnDeltaVMps !== null && mission.mccReturnDeltaVMps !== undefined;
  const hasWindows =
    mission.tliWindowSec !== null ||
    mission.mcc2DeltaVMps !== null ||
    mission.doiWindowSec !== null ||
    hasAscentWindow ||
    hasTeiWindow ||
    hasMccReturn;

  const propRows: readonly {
    id: string;
    label: string;
    massKg: number;
    initialKg: number;
    fillClass: string;
  }[] = [
    {
      id: "s1c",
      label: "S-IC",
      massKg: propellants.s1cPropKg,
      initialKg: S1C_INITIAL_PROP_KG,
      fillClass: "obs-meter-fill--amber",
    },
    {
      id: "s2",
      label: "S-II",
      massKg: propellants.s2PropKg,
      initialKg: S2_INITIAL_PROP_KG,
      fillClass: "obs-meter-fill--amber",
    },
    {
      id: "s4b",
      label: "S-IVB",
      massKg: propellants.s4bPropKg,
      initialKg: S4B_INITIAL_PROP_KG,
      fillClass: "obs-meter-fill--cyan",
    },
    {
      id: "sps",
      label: "CSM SPS",
      massKg: propellants.spsPropKg,
      initialKg: SPS_INITIAL_PROP_KG,
      fillClass: "obs-meter-fill--cyan",
    },
    {
      id: "lm-dps",
      label: "LM DPS",
      massKg: lmDpsTotalKg,
      initialKg: LM_DPS_INITIAL_PROP_KG,
      fillClass: "obs-meter-fill--emerald",
    },
    {
      id: "lm-aps",
      label: "LM APS",
      massKg: propellants.lmApsPropKg,
      initialKg: LM_APS_INITIAL_PROP_KG,
      fillClass: "obs-meter-fill--emerald",
    },
  ];

  return (
    <>
      <section
        className="obs-subpanel"
        aria-label="Continuous Mission Continuity and LM-5 Hardware"
        data-testid="mission-continuity-panel"
      >
        <header
          className="obs-subpanel-header"
          {...explain(
            "mission-continuity-hdr",
            () => buildMissionContinuityOverviewPopup(mission),
            "left"
          )}
        >
          <span className="obs-subhead">CONTINUOUS MISSION</span>
          <span
            className={`obs-micro-tag ${
              mission.continuousMission ? "obs-micro-tag--emerald" : "obs-micro-tag--cyan"
            }`}
            data-testid="mission-active-leg-tag"
          >
            {mission.continuousMission ? "FULL" : "CKPT"} · {mission.activeLeg}
          </span>
        </header>

        <div
          className="obs-mission-legs"
          role="list"
          aria-label="5-Leg Apollo 11 Mission Progress"
          data-testid="mission-leg-progress"
          {...explain(
            "mission-leg-progress",
            () => buildMissionContinuityOverviewPopup(mission),
            "left"
          )}
        >
          {MISSION_LEGS.map((leg, idx) => {
            const state =
              idx < activeLegIdx ? "done" : idx === activeLegIdx ? "active" : "upcoming";
            const stateClass =
              state === "done"
                ? "is-done"
                : state === "active"
                  ? `is-active ${leg.accentClass}`
                  : "is-upcoming";
            return (
              <span
                key={leg.id}
                role="listitem"
                className={`obs-mission-leg ${stateClass}`}
                data-testid={`mission-leg-${leg.id.toLowerCase()}`}
                data-leg-state={state}
              >
                {leg.label}
              </span>
            );
          })}
        </div>

        <div className="obs-kv-group">
          <div
            className="obs-kv"
            data-testid="mission-lm-gear-status"
            {...explain("mission-lm-gear", () => buildMissionGearPopup(mission), "left")}
          >
            <span>LM-5 GEAR</span>
            <span className={`obs-val ${gear.toneClass}`}>{gear.label}</span>
          </div>
          <div
            className="obs-kv"
            data-testid="mission-lm-dock-status"
            {...explain(
              "mission-lm-dock",
              () => buildMissionDockPopup(mission, cislunar, ascent, reentry),
              "left"
            )}
          >
            <span>LM-5 DOCKING</span>
            <span className={`obs-val ${dock.toneClass}`}>{dock.label}</span>
          </div>
          {showLmStaging && (
            <div
              className="obs-kv"
              data-testid="mission-lm-staged-status"
              {...explain(
                "mission-lm-staged",
                () => buildMissionStagingPopup(mission, ascent),
                "left"
              )}
            >
              <span>LM STAGING</span>
              <span className={`obs-val ${lmStaged ? "obs-txt-amber" : "obs-txt-dim"}`}>
                {lmStaged ? "LM STAGED" : "MATED"}
              </span>
            </div>
          )}
          {showSmJettison && (
            <div
              className="obs-kv"
              data-testid="mission-sm-jettison-status"
              {...explain(
                "mission-sm-jettison",
                () => buildMissionSmJettisonPopup(mission, reentry),
                "left"
              )}
            >
              <span>SM JETTISON</span>
              <span className={`obs-val ${smJettisoned ? "obs-txt-amber" : "obs-txt-cyan"}`}>
                {smJettisoned ? "SM JETTISONED" : "ATTACHED"}
              </span>
            </div>
          )}
          <div
            className="obs-kv"
            data-testid="mission-handoff-count"
            {...explain("mission-handoffs", () => buildMissionHandoffPopup(mission), "left")}
          >
            <span>FRAME HANDOFFS</span>
            <span className={`obs-val ${mission.handoffCount > 0 ? "obs-txt-cyan" : ""}`}>
              {mission.handoffCount} EXACT
            </span>
          </div>
        </div>

        {hasWindows && (
          <div
            className="obs-kv-group"
            data-testid="mission-maneuver-windows"
            {...explain(
              "mission-maneuver-windows",
              () => buildMissionManeuverWindowsPopup(mission),
              "left"
            )}
          >
            {mission.tliWindowSec !== null && (
              <div className="obs-kv" data-testid="mission-tli-window">
                <span>TLI WINDOW</span>
                <span className="obs-val obs-txt-cyan">GET {formatGet(mission.tliWindowSec)}</span>
              </div>
            )}
            {mission.mcc2DeltaVMps !== null && (
              <div className="obs-kv" data-testid="mission-mcc2-dv">
                <span>MCC-2 ΔV</span>
                <span className="obs-val obs-txt-amber">
                  {safeFinite(mission.mcc2DeltaVMps, 0).toFixed(2)} m/s
                </span>
              </div>
            )}
            {mission.doiWindowSec !== null && (
              <div className="obs-kv" data-testid="mission-doi-window">
                <span>DOI WINDOW</span>
                <span className="obs-val obs-txt-emerald">
                  GET {formatGet(mission.doiWindowSec)}
                </span>
              </div>
            )}
            {hasAscentWindow && (
              <div className="obs-kv" data-testid="mission-ascent-window">
                <span>ASCENT WINDOW</span>
                <span className="obs-val obs-txt-emerald">
                  GET {formatGet(mission.ascentWindowSec!)}
                </span>
              </div>
            )}
            {hasTeiWindow && (
              <div className="obs-kv" data-testid="mission-tei-window">
                <span>TEI WINDOW</span>
                <span className="obs-val obs-txt-cyan">GET {formatGet(mission.teiWindowSec!)}</span>
              </div>
            )}
            {hasMccReturn && (
              <div className="obs-kv" data-testid="mission-mcc5-dv">
                <span>MCC-5 ΔV</span>
                <span className="obs-val obs-txt-amber">
                  {safeFinite(mission.mccReturnDeltaVMps!, 0).toFixed(2)} m/s
                </span>
              </div>
            )}
          </div>
        )}
      </section>

      <section
        className="obs-subpanel"
        aria-label="Mission Stack Propellant Tree"
        data-testid="mission-propellant-tree"
        {...explain("mission-prop-tree", () => buildMissionPropellantTreePopup(mission), "left")}
      >
        <header className="obs-subpanel-header">
          <span className="obs-subhead">MISSION PROPELLANT TREE</span>
          <span className="obs-micro-tag obs-micro-tag--emerald">T+0 CARRIED</span>
        </header>

        {propRows.map((row) => {
          const pct = pctOf(row.massKg, row.initialKg);
          const depleted = safeFinite(row.massKg, 0) <= 0.5;
          return (
            <div
              key={row.id}
              className="obs-exec-bar-row obs-exec-bar-row--prop-tree"
              data-testid={`prop-tree-${row.id}`}
            >
              <span className="obs-micro-label">{row.label}</span>
              <div className="obs-meter">
                <div
                  className={`obs-meter-fill ${depleted ? "" : row.fillClass}`}
                  style={{ width: `${pct.toFixed(1)}%` }}
                />
              </div>
              <span className="obs-mono-val">{formatMass(row.massKg)}</span>
            </div>
          );
        })}
      </section>
    </>
  );
}
