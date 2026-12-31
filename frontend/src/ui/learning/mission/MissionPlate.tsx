import { useEffect, useMemo, useRef, useState } from "react";
import { useVolvelleMount } from "volvelle/react";
import "volvelle/viewer.css";
import type { ObservatorySnapshot } from "../../../contracts";
import { mountMission } from "./plate";
import { missionTelemetry } from "./flight";
import "./mission.css";

export function MissionPlate({ snapshot }: { snapshot: ObservatorySnapshot | null }) {
  const guide = useRef<HTMLElement>(null);
  const host = useRef<HTMLDivElement>(null);
  const [scene, setScene] = useState("overview");
  const live = useMemo(() => missionTelemetry(snapshot), [snapshot]);
  const mission = useVolvelleMount(host, (container) =>
    mountMission(container, (id) => {
      setScene(id);
      if (guide.current) guide.current.scrollTop = 0;
    })
  );
  useEffect(() => {
    mission.current?.update(live);
  }, [live, mission]);
  return (
    <section ref={guide} className="mission-guide" aria-label="Apollo flight guide">
      <div className="mission-figure" ref={host} />
      {live && (
        <footer className="mission-live" data-chapter={scene}>
          <strong>● Live flight</strong>
          <span>
            {live.clock} · {live.phase}
          </span>
          <span>Mass {(live.mass / 1000).toFixed(1)} t</span>
          <span>Propellant {(live.propellant / 1000).toFixed(1)} t</span>
          <span>Δv {Math.round(live.deltaV)} m/s</span>
          <div className="mission-windows">
            {live.windows.map((w) => (
              <span key={w.label}>
                {w.label} {w.countdown}
              </span>
            ))}
          </div>
        </footer>
      )}
    </section>
  );
}
