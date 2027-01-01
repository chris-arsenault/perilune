import { useEffect, useMemo, useRef, useState, type ReactNode } from "react";
import { useVolvelleMount } from "volvelle/react";
import type { ObservatorySnapshot } from "../../contracts";
import { formatGet, formatOctal } from "../format";
import "volvelle/viewer.css";
import { mountMission } from "./mission/plate";
import { missionTelemetry } from "./mission/flight";
import "./mission/mission.css";
import { mountAgc } from "./agc";
import { mountRendezvous } from "./rendezvous";
import { mountReentry } from "./reentry";

const guides = { agc: mountAgc, rendezvous: mountRendezvous, reentry: mountReentry };
type Id = keyof typeof guides;

function telemetry(id: Id, s: ObservatorySnapshot) {
  const { agc, ascent: a, reentry: r } = s;
  switch (id) {
    case "agc":
      return [
        "P" + (agc.dsky.prog.trim() || "—"),
        agc.currentRoutine,
        Math.round(agc.execLoadPct) + "% CPU",
        agc.coreSetsUsed + "/" + agc.coreSetsMax + " Core Sets",
        agc.vacUsed + "/" + agc.vacMax + " VAC",
        agc.dsky.alarmCode === null
          ? "Alarms clear"
          : "Alarm " + formatOctal(agc.dsky.alarmCode, 4),
        agc.restartCount + " restarts",
      ];
    case "rendezvous":
      return a
        ? [
            a.docked ? "Docked" : a.radarLocked ? "Radar locked" : "Radar searching",
            "Range " + (a.csmRangeM / 1000).toFixed(2) + " km",
            "Range rate " + a.csmRangeRateMps.toFixed(1) + " m/s",
            "Elevation " + a.csmElevationDeg.toFixed(1) + "°",
          ]
        : ["Rendezvous radar on standby"];
    case "reentry":
      return r
        ? [
            "Altitude " + (r.earthAltitudeM / 1000).toFixed(1) + " km",
            r.gLoad.toFixed(1) + " g",
            Math.round(r.heatFluxWcm2) + " W/cm²",
            Math.round(r.heatShieldTempK) + " K",
            "AVCOAT lost " + r.avcoatAblatedKg.toFixed(1) + " kg",
            r.commBlackout ? "Blackout" : "Radio clear",
          ]
        : ["Entry instruments on standby"];
  }
}

interface GuideProps<L> {
  live: L | undefined;
  mount: (
    container: HTMLElement,
    onChapter: (chapter: string) => void
  ) => { update: (next: L | undefined) => void; dispose: () => void };
  children: ReactNode;
}

function Guide<L>({ live, mount, children }: GuideProps<L>) {
  const guide = useRef<HTMLElement>(null);
  const host = useRef<HTMLDivElement>(null);
  const [scene, setScene] = useState("");
  const lesson = useVolvelleMount(host, (container) =>
    mount(container, (id) => {
      setScene(id);
      if (guide.current) guide.current.scrollTop = 0;
    })
  );
  useEffect(() => {
    lesson.current?.update(live);
  }, [live, lesson]);
  return (
    <section ref={guide} className="mission-guide" aria-label="Apollo flight guide">
      <div className="mission-figure" ref={host} />
      {live && (
        <footer className="mission-live" data-chapter={scene}>
          <strong>● Live flight</strong>
          {children}
        </footer>
      )}
    </section>
  );
}

export function FlightPlate({
  snapshot,
  id,
}: {
  snapshot: ObservatorySnapshot | null;
  id: Id | "mission";
}) {
  const live = useMemo(
    () => (id === "mission" ? missionTelemetry(snapshot) : undefined),
    [id, snapshot]
  );
  if (id === "mission")
    return (
      <Guide live={live} mount={mountMission}>
        {live && (
          <>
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
          </>
        )}
      </Guide>
    );
  return (
    <Guide live={snapshot ?? undefined} mount={guides[id]}>
      {snapshot && (
        <>
          <span>
            {formatGet(snapshot.mission?.missionElapsedSec ?? snapshot.vehicle.getSec)} ·{" "}
            {snapshot.phase.replaceAll("_", " ")}
          </span>
          {telemetry(id, snapshot).map((value) => (
            <span key={value}>{value}</span>
          ))}
        </>
      )}
    </Guide>
  );
}
