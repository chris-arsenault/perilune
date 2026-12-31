import type { SvgBindingsMap, SvgPanelController, VolvelleFigure } from "volvelle";
import type { MissionTelemetry } from "./flight";
import route from "./route.svg?raw";
import vehicle from "./vehicle.svg?raw";

const events = [
  ["Launch from Pad 39A", "The lander, Eagle, is tucked below the crew."],
  ["First stage away", "Five hydrogen engines take over the climb."],
  ["Second stage away", "The third stage finishes the climb to orbit."],
  ["Parking orbit", "The engine shuts down. The stack coasts."],
  ["Departure burn", "The third stage fires for a second time."],
  ["Turn and dock", "Columbia turns to face the stowed lander."],
  ["Coast to the Moon", "Columbia has pulled Eagle out of the rocket."],
  ["Lunar orbit", "The service module’s engine brakes both spacecraft."],
  ["Two flight paths", "Eagle descends. Columbia stays in orbit."],
  ["Tranquility Base", "The lower stage becomes a launch pad."],
  ["Reunion in orbit", "The crew and samples transfer to Columbia."],
  ["Leaving the Moon", "The service module’s engine sends the crew home."],
  ["Coast to Earth", "The service module still supplies power."],
  ["Approaching Earth", "The crew prepares the capsule for entry."],
  ["Atmospheric entry", "Only the capsule has a heat shield."],
  ["Pacific splashdown", "Three astronauts return in one capsule."],
];

// Each leg has a separate maneuver interval, so edits to an arc cannot move
// another maneuver or switch branches at the crossing.
const legs = [
  [0, 3, "rise"],
  [3, 4, "park"],
  [4, 7, "outward"],
  [7, 8, "capture"],
  [8, 9, "down"],
  [9, 10, "up"],
  [10, 11, "depart"],
  [11, 14, "home"],
  [14, 15, "entry"],
] as const;

function onPath(panel: SvgPanelController, id: string, progress: number) {
  const p = panel.samplePath(id, progress);
  if (!p) throw new Error(`Missing flight path ${id}`);
  return { attrs: { transform: `translate(${p.x} ${p.y}) rotate(${p.angleDeg})` } };
}

function onRoute(panel: SvgPanelController, t: number) {
  const [start, end, id] = legs.find(([, end]) => t < end) ?? legs[legs.length - 1];
  return onPath(panel, id, (t - start) / (end - start));
}

function inOrbit(panel: SvgPanelController, t: number) {
  if (t < 8 || t >= 10) return { visible: false };
  if (t < 8.5) return onPath(panel, "depart", 2 * (t - 8));
  if (t < 9.5) return onPath(panel, "columbia", t - 8.5);
  return onPath(panel, "capture", 2 * (t - 9.5));
}

function eventAt(t: number) {
  if (t >= 5.8 && t < 6) return ["Extraction", "Columbia pulls Eagle free."];
  if (t >= 9.25 && t < 10) return ["Lunar liftoff", "Only the upper half of Eagle lifts off."];
  if (t >= 10.6 && t < 11) return ["Eagle released", "The crew releases the empty ascent stage."];
  if (t >= 13.9 && t < 14) return ["Service module away", "The heat shield is exposed for entry."];
  if (t >= 14.6 && t < 15)
    return ["Parachutes open", "Three main chutes slow the capsule over the Pacific."];
  return events[Math.floor(t)];
}

function spacecraft(t: number, live: MissionTelemetry): SvgBindingsMap {
  const progress = (start: number, duration: number) =>
    Math.max(0, Math.min(1, (t - start) / duration));
  function discard(start: number) {
    const distance = progress(start, 1 / 3);
    return {
      visible: t < start + 0.36,
      attrs: {
        opacity: 1 - progress(start, 0.36),
        transform: `translate(${-85 * distance} ${70 * distance})`,
      },
    };
  }
  const [event, action] = eventAt(t);
  const separation = progress(8, 0.25);
  const eagle = 155 + 15 * progress(5.8, 0.2) - 60 * separation;
  // With the two ports touching, their module origins are 63 units apart.
  // Eagle's cabin travels the separation distance again for lunar rendezvous.
  const gap = 137 * separation;
  const chutes = t >= 14.6;
  const ship =
    t < 5
      ? 363
      : chutes
        ? 174
        : eagle + 63 + 96 * (1 - progress(5.55, 0.25)) + gap - 100 * progress(10.6, 0.4);
  const angle = chutes ? -90 : 180 * progress(5.1, 0.45);
  return {
    event: { text: event },
    action: { text: action },
    tankOne: { clipFill: live?.tank1 ?? 1 },
    tankTwo: { clipFill: live?.tank2 ?? 1 },
    tankThree: { clipFill: live?.tank3 ?? 1 },
    first: discard(1),
    second: discard(2),
    third: {
      visible: t < 6.16,
      attrs: {
        opacity: 1 - progress(5.8, 0.36),
        transform: t < 5 ? "translate(0)" : "translate(-189)",
      },
    },
    adapter: { visible: t < 5 },
    tower: { visible: t < 1.1 },
    lander: {
      visible: t >= 5 && t < 10.6,
      attrs: { transform: `translate(${eagle} 0) scale(1.35)` },
    },
    gear: { visible: t >= 8 && t < 10 },
    descent: { visible: t < 10 },
    ascent: { attrs: { transform: `translate(${(gap / 1.35) * progress(9.25, 0.75)} 0)` } },
    ship: {
      attrs: {
        transform: `translate(${ship} ${chutes ? 49 : 0}) rotate(${angle}) scale(${t < 5 ? 0.82 : 1.35})`,
      },
    },
    sm: { visible: t < 13.9 },
    chutes: { visible: chutes && t < 15 },
    block1: { dim: t >= 1 },
    block2: { dim: t >= 2 },
    block3: { dim: t >= 5 },
    block4: { dim: t >= 10.6 },
    block5: { dim: t >= 13.9 },
    lmText: { text: t >= 9.25 && t < 10.6 ? "LM ↑" : "LM" },
    inventoryNote: {
      text:
        t < 5
          ? "Tank fill is live. Select a block for details."
          : t < 10.6
            ? "LM · Eagle   /   SM + CM · Columbia"
            : "SM · Service module   /   CM · Command module",
    },
  };
}

export function createJourney(figure: VolvelleFigure) {
  const path = figure.svgPanel({
    id: "route",
    title: "Flight path",
    viewBox: [0, 0, 640, 410],
    svg: route,
    scaleBadge: { mode: "schematic", label: "Schematic · green dot is live" },
  });
  const stack = figure.svgPanel({
    id: "vehicle",
    title: "Spacecraft",
    viewBox: [0, 0, 420, 270],
    svg: vehicle,
    scaleBadge: { mode: "schematic", label: "Not to scale" },
  });
  for (const progress of [0.3, 0.75])
    path.pathMarker({ pathId: "outward", progress, symbolId: "outArrow" });
  for (const progress of [0.28, 0.76])
    path.pathMarker({ pathId: "home", progress, symbolId: "backArrow" });
  return (t: number, live: MissionTelemetry) => {
    path.setBindings({
      liveDot: live ? onRoute(path, live.position) : { visible: false },
      reader: live && Math.abs(t - live.position) <= 0.001 ? { visible: false } : onRoute(path, t),
      orbiting: inOrbit(path, t),
    });
    stack.setBindings(spacecraft(t, live));
  };
}
