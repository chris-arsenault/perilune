import type { CrewTapeEvent } from "../contracts";
import { useExplain } from "./observatoryPopupContext";
import { buildCrewBannerPopup } from "./popupContentTopBar";

export interface CrewBannerProps {
  callout: CrewTapeEvent | null;
}

export function CrewBanner({ callout }: CrewBannerProps) {
  const explain = useExplain();

  if (!callout) {
    return (
      <aside
        className="obs-crew-banner obs-crew-banner--idle"
        aria-label="Apollo 11 Voice Loop"
        {...explain("crew-banner", () => buildCrewBannerPopup(null), "top")}
      >
        <span className="obs-crew-tag">A/G LOOP</span>
        <span className="obs-crew-idle-text">STATIO TRANQUILLITATIS VOICE CHANNEL // STANDBY</span>
      </aside>
    );
  }

  return (
    <aside
      className={`obs-crew-banner ${callout.highlight ? "obs-crew-banner--highlight" : ""}`}
      aria-label="Apollo 11 Air-to-Ground Callout"
      aria-live="polite"
      {...explain("crew-banner", () => buildCrewBannerPopup(callout), "top")}
    >
      <span className="obs-crew-get">{callout.getLabel}</span>
      <span className={`obs-crew-speaker obs-crew-speaker--${callout.speaker.toLowerCase()}`}>
        {callout.speaker}
      </span>
      <span className="obs-crew-text">“{callout.text}”</span>
    </aside>
  );
}
