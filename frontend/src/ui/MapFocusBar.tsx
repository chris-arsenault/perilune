import type { MapFocusTarget } from "../contracts";
import { useExplain } from "./observatoryPopupContext";
import { buildMapFocusPopup, buildMapReturnChasePopup } from "./popupContentTopBar";

export interface MapFocusBarProps {
  mapFocus: MapFocusTarget;
  onSelectMapFocus: (focus: MapFocusTarget) => void;
  onReturnToChase: () => void;
}

const FOCUS_ITEMS: readonly { readonly target: MapFocusTarget; readonly label: string }[] = [
  { target: "SYSTEM", label: "SYS" },
  { target: "EARTH", label: "EARTH" },
  { target: "SHIP", label: "SHIP" },
  { target: "MOON", label: "MOON" },
];

/**
 * Compact KSP-style 1:1 System Map focus HUD strip (`SYS | EARTH | SHIP | MOON` + `CHASE`).
 *
 * Rendered directly above `ScaleBar` in the bottom-left viewport whenever ECI `MAP`
 * (`FREE_ORBIT`) view is active on Desktop or Phone.
 */
export function MapFocusBar({ mapFocus, onSelectMapFocus, onReturnToChase }: MapFocusBarProps) {
  const explain = useExplain();

  return (
    <aside className="obs-map-focus-bar" aria-label="System Map Focus" data-testid="map-focus-bar">
      <span className="obs-map-focus-label" aria-hidden="true">
        MAP
      </span>
      <div className="obs-map-focus-group" role="group" aria-label="Map Focus Target">
        {FOCUS_ITEMS.map((item) => {
          const active = mapFocus === item.target;
          return (
            <button
              key={item.target}
              type="button"
              className={`obs-btn obs-map-focus-btn ${active ? "is-active" : ""}`}
              aria-pressed={active}
              onClick={() => onSelectMapFocus(item.target)}
              data-testid={`map-focus-${item.target}`}
              {...explain(
                `map-focus-${item.target}`,
                () => buildMapFocusPopup(item.target, mapFocus),
                "top"
              )}
            >
              {item.label}
            </button>
          );
        })}
      </div>
      <span className="obs-map-focus-sep" aria-hidden="true" />
      <button
        type="button"
        className="obs-btn obs-map-focus-chase"
        onClick={onReturnToChase}
        data-testid="btn-map-return-chase"
        {...explain("map-return-chase", buildMapReturnChasePopup, "top")}
      >
        CHASE
      </button>
    </aside>
  );
}
