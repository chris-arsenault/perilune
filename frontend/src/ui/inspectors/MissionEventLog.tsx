import type { MissionEvent } from "../../contracts";
import { formatMet } from "../format";
import { useExplain } from "../observatoryPopupContext";
import { buildEventLogPopup } from "../popupContentInspectors";

export interface MissionEventLogProps {
  events: readonly MissionEvent[];
}

export function MissionEventLog({ events }: MissionEventLogProps) {
  const explain = useExplain();

  return (
    <section className="obs-subpanel" aria-label="Mission Event Log">
      <header
        className="obs-subpanel-header"
        {...explain("event-log-hdr", () => buildEventLogPopup(events.length), "left")}
      >
        <span className="obs-subhead">MISSION EVENT LOG</span>
        <span className="obs-micro-tag">{events.length} EVT</span>
      </header>

      <div className="obs-event-log">
        {events.length === 0 ? (
          <div className="obs-table-empty">NO MISSION EVENTS RECORDED</div>
        ) : (
          [...events].reverse().map((ev) => (
            <div key={ev.id} className={`obs-event-row obs-event-row--${ev.severity}`}>
              <div className="obs-event-top">
                <span className="obs-event-time">{formatMet(ev.missionTimeSec)}</span>
                <span className="obs-event-kind">{ev.kind}</span>
                <strong className="obs-event-title">{ev.title}</strong>
              </div>
              <div className="obs-event-detail">{ev.detail}</div>
            </div>
          ))
        )}
      </div>
    </section>
  );
}
