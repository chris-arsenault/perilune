import { validateDocument } from "volvelle/document";
import route from "./route.svg?raw";
import vehicle from "./vehicle.svg?raw";
import { experiments } from "./experiments";

const events = [
  ["Launch from Pad 39A", "The lander, Eagle, is tucked below the crew."],
  ["First stage away", "Five hydrogen engines take over the climb."],
  ["Second stage away", "The third stage finishes the climb to orbit."],
  ["Parking orbit", "The engine shuts down. The stack coasts."],
  ["Departure burn", "The third stage fires for a second time."],
  ["Turn and dock", "Columbia turns to face the stowed lander."],
  ["Coast to the Moon", "Columbia has pulled Eagle out of the rocket."],
  ["Lunar orbit", "The service engine brakes both spacecraft."],
  ["Two flight paths", "Eagle descends. Columbia stays in orbit."],
  ["Tranquility Base", "The lower stage becomes a launch pad."],
  ["Reunion in orbit", "The crew and samples transfer to Columbia."],
  ["Leaving the Moon", "The service engine sends the crew home."],
  ["Coast to Earth", "The service module still supplies power."],
  ["Approaching Earth", "The crew prepares the capsule for entry."],
  ["Atmospheric entry", "Only the capsule has a heat shield."],
  ["Pacific splashdown", "Three astronauts return in one capsule."],
];

const bind = (
  frame: string,
  targetId: string,
  attrExprs: Record<string, string>,
  textExpr = "",
  clipFillExpr = ""
) => ({ type: "svgBind", frame, targetId, attrExprs, textExpr, clipFillExpr });
const arrow = (pathId: string, progress: number, symbolId: string) => ({
  type: "pathTraveler",
  frame: "route",
  pathId,
  progressExpr: String(progress),
  mode: "arcLength",
  orientToPath: true,
  symbolId,
});
const derived = (expr: string) => ({ kind: "derived", expr });
const follow = (liveSource: string, min: number, max: number, fallback: number, label: string) => ({
  kind: "follow",
  type: "number",
  liveSource,
  min,
  max,
  step: 0.01,
  fallback,
  label,
});
const live = (path: string, fallback: number) => ({ kind: "live", type: "number", path, fallback });

// Each segment has its own time domain. Re-shaping an arc moves all of its
// travelers without changing the maneuver sequence or the crossing branch.
function routePoint(t: string) {
  const segments: [number, number, string][] = [
    [0, 3, "rise"],
    [3, 4, "park"],
    [4, 7, "outward"],
    [7, 8, "capture"],
    [8, 9, "down"],
    [9, 10, "up"],
    [10, 11, "depart"],
    [11, 14, "home"],
    [14, 15, "entry"],
  ];
  return segments.reduceRight(
    (rest, [a, b, path]) => `${t} < ${b} ? pathPoint('${path}',(${t}-${a})/${b - a}) : ${rest}`,
    "pathPoint('entry',1)"
  );
}
const transform = (point: string) =>
  `'translate(' + ${point}.x + ' ' + ${point}.y + ') rotate(' + ${point}.angleDeg + ')'`;
const sources = {
  trip: follow("position", 0, 15, 0, "Trace the trip · 0 launch to 15 splashdown"),
  climb: follow("launch", 0, 3.99, 0, "Launch · stage one to parking orbit"),
  extraction: follow("dock", 4, 6.99, 5.45, "Departure · turn, dock and extract"),
  excursion: follow("lunar", 7, 10.99, 9, "Lunar flight · orbit, land and rejoin"),
  returnTrip: follow("homeward", 11, 15, 14.3, "Return · departure to splashdown"),
};
type Source = keyof typeof sources;

// Each scene binds the same illustration to its own reader-controlled interval.
function drawings(t: Source) {
  const attr = (target: string, attrs: Record<string, string>) => bind("vehicle", target, attrs);
  const visible = (expr: string) => ({ display: `${expr} ? 'inline' : 'none'` });
  const discard = (when: number) => ({
    ...visible(`${t}<${when + 0.36}`),
    transform: `'translate(' + (-85*clamp((${t}-${when})*3,0,1)) + ' ' + (70*clamp((${t}-${when})*3,0,1)) + ')'`,
    opacity: `clamp((${when + 0.36}-${t})/.36,0,1)`,
  });
  const block = (expr: string) => ({ opacity: `${expr} ? 1 : .31` });
  const label = (id: string, expr: string) => bind("vehicle", id, {}, expr);
  const point = t + "Point";
  const separation = `clamp((${t}-8)/.25,0,1)`;
  const landerX = `155 + 15*clamp((${t}-5.8)/.2,0,1) - 60*(${separation})`;
  const turn = `clamp((${t}-5.1)/.45,0,1)`;
  // With the ports touching, the module origins are 63 units apart. Move both
  // spacecraft together through extraction and separate them at the Moon.
  const shipX = `${t}<5 ? 363 : (${t}<14.6 ? (${landerX}) + 63 + 96*(1-clamp((${t}-5.55)/.25,0,1)) + 137*(${separation}) - 100*clamp((${t}-10.6)/.4,0,1) : 174)`;
  const labelForPhase = (column: "title" | "action") => {
    const alternatives = [
      [`${t}>=5.8 && ${t}<6`, "Extraction", "Columbia pulls Eagle free."],
      [`${t}>=9.25 && ${t}<10`, "Lunar liftoff", "Only the upper half of Eagle lifts off."],
      [`${t}>=10.6 && ${t}<11`, "Eagle released", "The crew releases the empty ascent stage."],
      [`${t}>=13.9 && ${t}<14`, "Service module away", "The heat shield is exposed for entry."],
      [`${t}>=14.6 && ${t}<15`, "Parachutes open", "Parachutes slow the capsule over the Pacific."],
    ];
    return alternatives.reduceRight(
      (rest, [condition, title, action]) =>
        `${condition} ? '${column === "title" ? title : action}' : ${rest}`,
      `events[floor(${t})].${column}`
    );
  };
  const m = {
    reader: bind("route", "reader", {
      transform: transform(point),
      ...visible(`abs(${t}-flight)>0.001 || flight<0`),
    }),
    companion: bind("route", "orbiting", {
      transform: transform(t + "Companion"),
      ...visible(`${t}>=8 && ${t}<10`),
    }),
    event: label("event", labelForPhase("title")),
    action: label("action", labelForPhase("action")),
    first: attr("first", discard(1)),
    second: attr("second", discard(2)),
    third: attr("third", {
      ...discard(5.8),
      transform: `${t}<5 ? 'translate(0)' : 'translate(-189)'`,
    }),
    adapter: attr("adapter", visible(`${t}<5`)),
    tower: attr("tower", visible(`${t}<1.1`)),
    lander: attr("lander", {
      ...visible(`${t}>=5 && ${t}<10.6`),
      transform: `'translate(' + (${landerX}) + ' 0) scale(1.35)'`,
    }),
    gear: attr("gear", visible(`${t}>=8 && ${t}<10`)),
    descent: attr("descent", visible(`${t}<10`)),
    ascent: attr("ascent", {
      transform: `'translate(' + (137/1.35*clamp((${t}-9.25)/.75,0,1)) + ' 0)'`,
    }),
    ship: attr("ship", {
      transform: `'translate(' + (${shipX}) + ' ' + (${t}>=14.6 ? 49 : 0) + ') rotate(' + (${t}>=14.6 ? -90 : 180*${turn}) + ') scale(' + (${t}<5 ? .82 : 1.35) + ')'`,
    }),
    sm: attr("sm", visible(`${t}<13.9`)),
    chutes: attr("chutes", visible(`${t}>=14.6 && ${t}<15`)),
    block1: attr("block1", block(`${t}<1`)),
    block2: attr("block2", block(`${t}<2`)),
    block3: attr("block3", block(`${t}<5`)),
    block4: attr("block4", block(`${t}<10.6`)),
    block5: attr("block5", block(`${t}<13.9`)),
    lmText: label("lmText", `${t}>=9.25 && ${t}<10.6 ? 'LM ↑' : 'LM'`),
    note: label(
      "inventoryNote",
      `${t}<5 ? 'Tank fill is live. Select a block for details.' : (${t}<10.6 ? 'LM · Eagle   /   SM + CM · Columbia' : 'SM · Service module   /   CM · Command module')`
    ),
  };
  return Object.fromEntries(Object.entries(m).map(([k, v]) => [t + "_" + k, v]));
}
const positions = Object.keys(sources) as Source[];
const drawingsBySource = Object.fromEntries(positions.map((t) => [t, drawings(t)]));
const mainMarks = {
  outboundArrow: arrow("outward", 0.3, "outArrow"),
  arrivingArrow: arrow("outward", 0.75, "outArrow"),
  returnArrow: arrow("home", 0.28, "backArrow"),
  entryArrow: arrow("home", 0.76, "backArrow"),
  liveMarker: bind("route", "liveDot", {
    transform: transform("flightPoint"),
    display: "flight>=0 ? 'inline' : 'none'",
  }),
  ...Object.fromEntries(
    ["One", "Two", "Three"].map((n, i) => [
      "fill" + n,
      bind("vehicle", "tank" + n, {}, "", "tank" + (i + 1)),
    ])
  ),
};
const legs = ["earthLoop", "outArc", "lunarLoop", "returnArc"];
function guide(t: Source, title: string, caption: string, focus: string[] = [], activeWhen = "") {
  return {
    title,
    captionExpr: JSON.stringify(caption),
    activeWhen,
    frames: ["route", "vehicle"],
    controls: [t + "Slider"],
    show: Object.keys(drawingsBySource[t]),
    dim: focus.length ? legs.filter((id) => !focus.includes(id)) : [],
  };
}
const scenes = {
  overview: guide(
    "trip",
    "What makes it all the way back?",
    "Six pieces leave Florida together. Move the slider to see which ones reach the Moon and which one splashes down. Select Earth or the Moon to learn more."
  ),
  staging: guide(
    "climb",
    "Why drop an engine that still works?",
    "Once its tanks run dry, a stage becomes cargo. Slide past the first separation. The next engines can put all their effort into accelerating the smaller stack. Select a block to see its job.",
    ["earthLoop"],
    "live.position < 3"
  ),
  ...experiments.scenes,
  docking: guide(
    "extraction",
    "How do you reach a lander packed behind you?",
    "Eagle rides below Columbia’s engine, inside an adapter. After the last rocket burn, Columbia pulls clear, turns its nose toward Eagle and docks. Slide through the turn to see how the crew pulls the lander free.",
    ["outArc"],
    "live.position >= 5 && live.position < 7"
  ),
  moon: guide(
    "excursion",
    "Why leave one astronaut in orbit?",
    "Every kilogram that lands needs fuel to get down and back up. Collins keeps Columbia in orbit while Armstrong and Aldrin descend in Eagle. Slide past touchdown. The legs and landing engine stay behind.",
    ["lunarLoop"],
    "live.position >= 7 && live.position < 11"
  ),
  home: guide(
    "returnTrip",
    "Which part can survive the trip home?",
    "The service module supplies the push out of lunar orbit, then power and oxygen on the way home. Before entry the crew discards it. The capsule turns its blunt heat shield into the airflow, then opens parachutes.",
    ["returnArc"],
    "live.position >= 11"
  ),
  recap: guide(
    "trip",
    "Where did the rest of the rocket go?",
    "Retrace the trip. Find the last rocket stage, Eagle’s landing gear and the service module as each finishes its job. The command module alone carries the crew and lunar samples into the Pacific."
  ),
};

const frameOrder = ["route", "vehicle", ...Object.keys(experiments.frames)];
const result = validateDocument({
  formatVersion: "1.0",
  id: "apollo-flight",
  title: "Apollo 11  /  Flight guide",
  state: {
    ...sources,
    flight: live("position", -1),
    tank1: live("tank1", 1),
    tank2: live("tank2", 1),
    tank3: live("tank3", 1),
    flightPoint: derived(routePoint("flight")),
    ...Object.fromEntries(
      positions.flatMap((t) => [
        [t + "Point", derived(routePoint(t))],
        [
          t + "Companion",
          derived(
            `${t}<8.5 ? pathPoint('depart',2*(${t}-8)) : (${t}<9.5 ? pathPoint('columbia',${t}-8.5) : pathPoint('capture',2*(${t}-9.5)))`
          ),
        ],
      ])
    ),
    ...experiments.state,
  },
  data: { events: { kind: "inline", rows: events.map(([title, action]) => ({ title, action })) } },
  compute: experiments.compute,
  layouts: {
    desktop: { columns: "1.52fr 1fr", gapPx: 12, frameOrder },
    compact: { columns: "1fr", gapPx: 8, frameOrder },
  },
  frames: {
    route: {
      kind: "artwork",
      title: "Flight path",
      viewBox: [0, 0, 640, 410],
      svg: route,
      scaleDisclosure: { mode: "schematic", label: "Schematic · green dot is live" },
    },
    vehicle: {
      kind: "artwork",
      title: "Spacecraft",
      viewBox: [0, 0, 420, 270],
      svg: vehicle,
      scaleDisclosure: { mode: "schematic", label: "Unscaled inventory" },
    },
    ...experiments.frames,
  },
  marks: {
    ...mainMarks,
    ...Object.fromEntries(
      Object.values(drawingsBySource).flatMap((group) => Object.entries(group))
    ),
    ...experiments.marks,
  },
  interactions: {
    ...Object.fromEntries(
      positions.map((t) => [
        t + "Slider",
        { kind: "control", controlType: "slider", writes: t, label: sources[t].label },
      ])
    ),
    ...experiments.interactions,
  },
  concepts: {
    equation: {
      title: "The rocket equation",
      category: "Ideal speed change",
      summary:
        "Divide the mass just before the burn by the mass just after it, before dropping any hardware. The logarithm makes each further gain in speed cost more fuel.",
      formula: "\\Delta v = I_{sp} g_0 \\ln(m_{start}/m_{end})",
      keyTakeaway:
        "Higher specific impulse means more thrust per unit of propellant flow. The curve ignores gravity and drag.",
    },
    eagle: {
      title: "LM · Lunar module",
      summary:
        "Eagle carries two astronauts down to the surface. Its upper stage has a separate engine for the climb back to Columbia.",
    },
    serviceModule: {
      title: "SM · Service module",
      summary:
        "The large engine at the back of Columbia slows both spacecraft into lunar orbit. It fires again for the journey home. Fuel cells supply electricity and water.",
    },
    commandModule: {
      title: "CM · Command module",
      summary:
        "The crew rides here during launch and entry. The heat shield on the wide end protects the cabin as Earth’s atmosphere slows it down.",
    },
    parking: {
      title: "A pause at orbital speed",
      category: "Earth",
      summary:
        "The rocket is falling toward Earth, but moves sideways fast enough to keep missing it. The crew can check the spacecraft before committing to the Moon.",
      keyTakeaway: "The third stage can wait in orbit without burning fuel for thrust.",
    },
    landing: {
      title: "Two spacecraft, two jobs",
      category: "Moon",
      summary:
        "Eagle has legs and a landing engine. Columbia has the heat shield and the fuel for the return to Earth. They need to meet again in lunar orbit.",
      keyTakeaway: "Only the lightest part of Eagle has to climb back up.",
    },
    firstStage: {
      title: "S-IC · First stage",
      summary:
        "Five F-1 engines burn kerosene and liquid oxygen. They lift the whole stack through the thickest part of the atmosphere.",
    },
    secondStage: {
      title: "S-II · Second stage",
      summary:
        "Five J-2 engines burn liquid hydrogen and oxygen. Most of the speed they add is sideways, building toward orbit.",
    },
    restart: {
      title: "S-IVB · Third stage",
      summary:
        "One J-2 engine fires twice. The first burn completes Earth orbit. The second stretches that orbit all the way out to the Moon.",
    },
  },
  presentation: {
    base: {
      frames: ["route", "vehicle"],
      show: [...legs, ...Object.keys(mainMarks), ...Object.keys(experiments.marks)],
    },
    order: Object.keys(scenes),
    scenes,
  },
});
if (!result.ok) throw new Error(JSON.stringify(result.diagnostics));
export const missionPlate = result.document;
