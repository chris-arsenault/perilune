import { useMemo, useRef, useState } from "react";
import { VolvelleViewer, type VolvelleHandle } from "volvelle/viewer";
import "volvelle/viewer.css";
import type { ObservatorySnapshot } from "../../../contracts";
import { missionPlate } from "./plate";
import { kernels } from "./experiments";
import { missionTelemetry } from "./flight";
import "./mission.css";

const chapters: Record<string, string> = {
  overview: "Overview",
  staging: "Staging",
  fuel: "Delta-v",
  timing: "Windows",
  aim: "Aim ahead",
  arrival: "Arrival",
  docking: "Docking",
  moon: "Landing",
  home: "Return",
  recap: "Review",
};
const { order } = missionPlate.presentation;
export function MissionPlate({ snapshot }: { snapshot: ObservatorySnapshot | null }) {
  const guide = useRef<HTMLElement | null>(null);
  const handle = useRef<VolvelleHandle | null>(null);
  const live = useMemo(() => missionTelemetry(snapshot), [snapshot]);
  const [scene, setScene] = useState(order[0]);
  const index = order.indexOf(scene);
  return (
    <section ref={guide} className="mission-guide" aria-label="Apollo flight guide">
      <nav aria-label="Flight guide chapters" className="mission-nav">
        <button type="button" disabled={!index} onClick={() => handle.current?.stepPrevious()}>
          ← Back
        </button>
        <select
          aria-label="Choose chapter"
          value={scene}
          onChange={(e) => handle.current?.goToScene(e.target.value)}
        >
          {order.map((id, i) => (
            <option key={id} value={id}>
              {i + 1} / {order.length} · {chapters[id]}
            </option>
          ))}
        </select>
        <button
          type="button"
          disabled={index === order.length - 1}
          onClick={() => handle.current?.stepNext()}
        >
          Next →
        </button>
      </nav>
      <VolvelleViewer
        document={missionPlate}
        theme="dark"
        kernels={kernels}
        showNavigation={false}
        liveData={live}
        livePhaseKey={snapshot?.phase}
        onReady={(h) => {
          handle.current = h;
        }}
        onSceneChange={(id) => {
          setScene(id);
          if (guide.current) guide.current.scrollTop = 0;
        }}
      />
      {live && (
        <footer className="mission-live">
          <strong>● Live flight</strong>
          <span>
            {live.clock} · {live.phase}
          </span>
          <span>Mass {(live.mass / 1000).toFixed(1)} t</span>
          <span>Propellant {(live.propellant / 1000).toFixed(1)} t</span>
          <span>Δv {Math.round(live.deltaV)} m/s</span>
          {scene === "timing" &&
            live.windows.map((w) => (
              <span key={w.label}>
                {w.label} {w.countdown}
              </span>
            ))}
        </footer>
      )}
    </section>
  );
}
