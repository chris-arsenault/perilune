import type { CrewTapeEvent, MissionStageId } from "../contracts";
import { useExplain } from "./observatoryPopupContext";
import { buildCrewBannerPopup } from "./popupContentTopBar";

export interface CrewBannerProps {
  callout: CrewTapeEvent | null;
  stageId?: MissionStageId;
  commBlackout?: boolean;
}

function getStandbyChannelLabel(
  stageId: MissionStageId | undefined,
  commBlackout: boolean
): string {
  switch (stageId) {
    case "LAUNCH_TLI":
      return "CAPE KENNEDY LAUNCH CONTROL VOICE LOOP // STANDBY";
    case "CISLUNAR_LOI":
      return "DEEP SPACE NETWORK S-BAND VOICE LOOP // STANDBY";
    case "LUNAR_ASCENT_RENDEZVOUS":
      return "LUNAR ORBIT RENDEZVOUS VOICE LOOP // STANDBY";
    case "TEI_REENTRY_SPLASHDOWN":
      return commBlackout
        ? "S-BAND PLASMA IONIZATION // COMM BLACKOUT"
        : "PACIFIC RECOVERY S-BAND VOICE LOOP // STANDBY";
    case "POWERED_DESCENT":
    default:
      return "STATIO TRANQUILLITATIS VOICE CHANNEL // STANDBY";
  }
}

export function CrewBanner({ callout, stageId, commBlackout = false }: CrewBannerProps) {
  const explain = useExplain();

  if (!callout) {
    const isBlackout = stageId === "TEI_REENTRY_SPLASHDOWN" && commBlackout;
    return (
      <aside
        className={`obs-crew-banner obs-crew-banner--idle ${isBlackout ? "obs-crew-banner--blackout" : ""}`}
        aria-label="Apollo 11 Voice Loop"
        data-testid="crew-banner-idle"
        {...explain("crew-banner", () => buildCrewBannerPopup(null, stageId, isBlackout), "top")}
      >
        <span className={`obs-crew-tag ${isBlackout ? "obs-crew-tag--blackout" : ""}`}>
          {isBlackout ? "S-BAND LOS" : "A/G LOOP"}
        </span>
        <span className="obs-crew-idle-text">{getStandbyChannelLabel(stageId, isBlackout)}</span>
      </aside>
    );
  }

  return (
    <aside
      className={`obs-crew-banner ${callout.highlight ? "obs-crew-banner--highlight" : ""}`}
      aria-label={
        callout.speaker === "PAO"
          ? "Apollo 11 Launch Commentary"
          : "Apollo 11 Air-to-Ground Callout"
      }
      aria-live="polite"
      {...explain("crew-banner", () => buildCrewBannerPopup(callout, stageId, commBlackout), "top")}
    >
      <span className="obs-crew-get">{callout.getLabel}</span>
      <span className={`obs-crew-speaker obs-crew-speaker--${callout.speaker.toLowerCase()}`}>
        {!callout.id.startsWith("radio-") && "SIM · "}
        {callout.speaker}
      </span>
      <span className="obs-crew-text">“{callout.text}”</span>
    </aside>
  );
}
