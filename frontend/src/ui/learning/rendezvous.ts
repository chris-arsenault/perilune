import { createExperimentState, type VolvelleFigure } from "volvelle";
import {
  DEG_TO_RAD,
  EARTH_MOON_DISTANCE_M,
  EARTH_MU,
  LUNAR_SOI_RADIUS_M,
  MOON_MU,
  type ObservatorySnapshot,
} from "../../contracts";
import { computeOrbitalFlightStats, formatApsisLabel, formatHudDistance } from "../orbitalStats";
import {
  COELLIPTIC_NOMINAL_DELTA_H_KM,
  DELTA_H_MIN_KM,
  DELTA_H_MAX_KM,
  DELTA_H_STEP_KM,
  PHASE_MIN_DEG,
  PHASE_MAX_DEG,
  TPI_TARGET_ELEVATION_DEG,
  TPI_TRANSFER_ARC_DEG,
  computeRendezvousPhasingLab,
  computeTpiPhaseAngleDeg,
  extractLiveRendezvousParams,
} from "./rendezvousPhasingLab";
import {
  answer,
  inspect,
  explain,
  columbia,
  comparison,
  dim,
  earth,
  eagle,
  field,
  gold,
  ice,
  ink,
  line,
  mint,
  moon,
  move,
  panel,
  readings,
  result,
  repeat,
  text,
  white,
} from "./art";
import { mountLesson, type Chapter, type Edit } from "./lesson";

const sequence = [
  ["Lift off", "P12", "Ascent engine", "Reach orbit", "Leave the descent stage on the Moon."],
  [
    "Raise orbit",
    "P32 · CSI",
    "Thrusters",
    "Raise the low orbit",
    "Shape the first loop to set up the chase.",
  ],
  [
    "Set the gap",
    "P33 · CDH",
    "Thrusters",
    "Hold below Columbia",
    "Match the shape of the higher orbit.",
  ],
  ["Catch up", "Coast", "Radar", "Close the lead", "Stay low until Columbia rises to 26.6°."],
  [
    "Intercept",
    "P34 · TPI",
    "Thrusters",
    "Climb toward Columbia",
    "Aim for where Columbia will be.",
  ],
  ["Brake", "TPF", "Crew", "Match speeds", "Slow the approach before contact."],
  [
    "Dock",
    "Crew",
    "Docking probe",
    "Join the two ships",
    "Transfer the crew and samples to Columbia.",
  ],
];
const controls = {
  step: {
    label: "Rendezvous maneuver",
    min: 0,
    max: 6,
    step: 1,
    format: (i: number) => sequence[i][0],
  },
  height: {
    label: "Eagle’s orbit below Columbia",
    min: DELTA_H_MIN_KM,
    max: DELTA_H_MAX_KM,
    step: DELTA_H_STEP_KM,
    unit: "km",
  },
  braking: { label: "Arrival braking applied", min: 0, max: 100, step: 1, unit: "%" },
  minutes: { label: "Coast time", min: 0, max: 180, step: 1, unit: "min" },
  approach: { label: "Columbia’s lead near the cue", min: 0, max: 6, step: 0.01, unit: "°" },
  phase: {
    label: "Columbia’s starting lead",
    min: PHASE_MIN_DEG,
    max: PHASE_MAX_DEG,
    step: 0.01,
    unit: "°",
  },
  distance: {
    label: "Distance to the Moon’s center",
    min: 10000,
    max: 150000,
    step: 1,
    format: (d: number) => d.toLocaleString("en-US") + " km",
  },
};
type Key = keyof typeof controls;
const gap = COELLIPTIC_NOMINAL_DELTA_H_KM;
const boundaryKm = LUNAR_SOI_RADIUS_M / 1000;
const cue = (height: number) => Math.round(computeTpiPhaseAngleDeg(height) * 100) / 100;
const chapters: Chapter<Key>[] = [
  {
    id: "chase",
    title: "Reunion",
    heading: "How does Eagle get back to Columbia?",
    caption:
      "Columbia is already in orbit. Eagle must catch it, climb and slow to a stop alongside it. Select any gold waypoint to move Eagle there and find out why the crew needs that maneuver.",
    presets: { Liftoff: { step: 0 }, Intercept: { step: 4 }, Dock: { step: 6 } },
    panels: ["route", "maneuver"],
    controls: ["step"],
  },
  {
    id: "laps",
    title: "Lower orbit",
    heading: "Which spacecraft finishes a lap first?",
    caption:
      "Start together, then advance one hour. Eagle takes the inside track and also moves faster. Select either spacecraft to see why lowering Eagle lets it gain ground without firing a jet.",
    presets: { Start: { minutes: 0 }, "One hour": { minutes: 60 }, "Two hours": { minutes: 120 } },
    panels: ["laps", "periods"],
    controls: ["height", "minutes"],
  },
  {
    id: "cue",
    title: "Burn cue",
    heading: "What does the crew need to see?",
    caption:
      "Choose Too early, then drag the dot on the white sight line up to the green 26.6° target. As Eagle catches up from below, Columbia rises in the window. Select the target to see why the crew burns there.",
    presets: {
      "Too early": { height: gap, approach: 5 },
      "At cue": { height: gap, approach: cue(gap) },
      "Too late": { height: gap, approach: 0.5 },
    },
    panels: ["view", "sight"],
    controls: ["approach", "height"],
  },
  {
    id: "wait",
    title: "Waiting time",
    heading: "How long until the burn window opens?",
    caption:
      "Give Columbia the same head start in both races. Select a bar to learn why the wait changes. Try Passed to see why a negative lead means the crew has missed its chance to climb.",
    presets: { "Far ahead": { phase: 20 }, "Near cue": { phase: 2 }, Passed: { phase: -5 } },
    panels: ["clock", "rates"],
    controls: ["phase", "height"],
  },
  {
    id: "transfer",
    title: "Intercept",
    heading: "Why does meeting take two burns?",
    caption:
      "Reaching Columbia’s position still leaves Eagle moving past it. Try No braking, then apply the second burn. Watch how far the two ships would drift apart in one minute at the remaining speed.",
    presets: {
      "No braking": { braking: 0 },
      "Half burn": { braking: 50 },
      Match: { braking: 100 },
    },
    panels: ["arc", "impulses"],
    controls: ["height", "braking"],
  },
  {
    id: "gravity",
    title: "Two gravities",
    heading: "Where does the Moon take over?",
    caption:
      "Drag the spacecraft across the dashed boundary. Both worlds still pull, but the flight display changes the body it uses to describe an orbit. Select the boundary or a live orbital measurement to learn why.",
    presets: {
      Outside: { distance: 100000 },
      Boundary: { distance: boundaryKm },
      Inside: { distance: 30000 },
    },
    panels: ["gravity", "orbit"],
    controls: ["distance"],
  },
];
const concepts = {
  liftoff: explain(
    "P12 · leave the Moon",
    "Eagle leaves its landing gear, descent engine and empty tanks on the surface. The lighter ascent stage turns sideways as it climbs to build orbital speed.",
    "Going straight up could reach Columbia’s height but would leave Eagle falling back toward the Moon."
  ),
  csi: explain(
    "CSI · raise the far end",
    "Coelliptic sequence initiation is a small push along the flight path. It raises the opposite side of Eagle’s orbit while the crew stays below Columbia.",
    "The crew sets up the next maneuver an orbit segment in advance. A burn has its largest effect far from where it happens."
  ),
  cdh: explain(
    "CDH · make the gap steady",
    "The constant differential height maneuver shapes Eagle’s path to run roughly parallel to Columbia’s. That makes the rate of catch-up predictable.",
    "The nominal height difference is 27.8 km, about 15 nautical miles. Both ships keep moving."
  ),
  coast: explain(
    "Why waiting closes the gap",
    "Each minute Eagle sweeps through a slightly larger angle around the Moon. The crew watches the line of sight rise as the two ships get closer.",
    "The next two slides let you compare the lap times and look through Eagle’s window."
  ),
  climbBurn: explain(
    "TPI · leave the lower orbit",
    "Terminal phase initiation starts the climb. Eagle aims at a future point in Columbia’s orbit. While Eagle climbs, Columbia travels about 130° around the Moon.",
    "The target is moving. Flying straight toward where Columbia appears now would miss it."
  ),
  brakingBurn: explain(
    "TPF · remove closing speed",
    "The crew watches the radar range and how fast it is shrinking. Short jet pulses reduce relative speed as Eagle comes alongside Columbia.",
    "The two ships still orbit the Moon at more than 1,600 m/s. What must approach zero is their speed relative to each other."
  ),
  dock: explain(
    "Docking · the last few meters",
    "With the ships nearly stationary relative to each other, the crew lines up Columbia’s probe with the capture cone on Eagle and closes the last gap slowly.",
    "Capture holds the ships together. Retraction brings the docking rings together so the crew can seal the tunnel."
  ),
  outer: explain(
    "Columbia · the moving target",
    "Columbia keeps circling about 110 km above the Moon. Each circuit takes almost two hours. Eagle has to meet it on that moving path.",
    "Lower Eagle while holding the clock fixed. Columbia’s speed and period stay the same."
  ),
  inner: explain(
    "Eagle · the faster orbit",
    "In a circular orbit, the Moon’s pull supplies the acceleration that bends the flight path. Closer to the Moon, gravity is stronger and the circular speed is higher.",
    "Going faster down low and covering less distance each lap both help Eagle gain on Columbia."
  ),
  rangeAngle: explain(
    "What the window shows",
    "Imagine drawing a straight line from Eagle to Columbia. Elevation is the angle up from Eagle’s local horizontal to that line. Radar measures distance along the line.",
    "At the nominal cue, Columbia is about 60 km away even though its orbit is only 27.8 km higher."
  ),
  localLevel: explain(
    "Horizontal at orbital speed",
    "Local horizontal is tangent to Eagle’s orbit, perpendicular to the line down to the Moon’s center. It rotates with Eagle.",
    "Looking straight along this line gives 0° elevation. Looking straight away from the Moon gives 90°."
  ),
  target: explain(
    "Why 26.6°?",
    "At a known height gap this angle picks out the geometry for the planned climb. Earlier, Columbia is too far ahead. Later, Eagle has less room to approach from behind.",
    "Change the height gap. The target stays at 26.6°, but the lead required to reach it changes."
  ),
  lead: explain(
    "How far ahead is Columbia?",
    "Imagine looking down at the Moon’s pole. Draw one line from the Moon’s center to each spacecraft. The angle between the lines measures Columbia’s lead.",
    "As Eagle closes the gap, the lead shrinks. The angle the crew sees through the window grows at the same time."
  ),
  gain: explain(
    "How much ground does Eagle gain?",
    "In the time it takes Eagle to go around once, Columbia travels a little less than a full circle. The missing angle is the lead Eagle has erased.",
    "Move Eagle closer to Columbia’s altitude. Their orbital periods become more alike, so Eagle gains less each lap."
  ),
  reference: explain(
    "A fixed comparison",
    "This example keeps Eagle 15 km below Columbia. Only the starting lead changes. The time ends when the line of sight reaches the burn cue.",
    "Set your own height gap to 15 km and the waits become identical."
  ),
  selected: explain(
    "Trading time for propellant",
    "A larger gap puts Eagle in a shorter, faster orbit. It also lets the crew see the target elevation with more distance still to close.",
    "The quicker catch-up comes at a price. On the next slide, increase the gap to see how much more braking is needed."
  ),
  earthForce: explain(
    "Earth still pulls",
    "Earth’s gravity decreases with the square of distance from its center. It acts on the Moon as well as on both spacecraft.",
    "The lunar boundary marks a change in how the display summarizes motion. Earth’s gravity does not disappear there."
  ),
  moonForce: explain(
    "Approaching the Moon",
    "At half the distance from the Moon’s center, the lunar acceleration is four times as strong. The numbers above the path show the pulls separately.",
    "The reference change need not coincide with equal pulls. The Moon itself is accelerating toward Earth."
  ),
  high: explain(
    "Ap · highest point",
    "Apoapsis is the high point of a bound orbit. Over Earth it is called apogee, and over the Moon it is apolune.",
    "A path that escapes has no farthest point. On the pad, there is no orbit to summarize yet."
  ),
  low: explain(
    "Pe · lowest point",
    "Periapsis is the low point of the orbit inferred from the current position and velocity. Over the Moon it is called perilune.",
    "A predicted low point below the surface means the unpowered path intersects the body."
  ),
  shape: explain(
    "Eccentricity · shape",
    "A circle has eccentricity zero. Larger values below one describe progressively longer ellipses. Above one, a two-body trajectory is open.",
    "The displayed elements are a snapshot. Thrust or the other body’s gravity can change them."
  ),
  duration: explain(
    "Period · one trip around",
    "Period measures the time for one complete orbit. An orbit that reaches farther out generally takes longer to complete.",
    "An escape trajectory never comes back around, so it has no period."
  ),

  burns: {
    title: "Making two paths meet",
    summary:
      "P12 guides lunar liftoff. Coelliptic sequence initiation (CSI) and constant delta height (CDH) establish a similar orbit below Columbia. The lower path lets Eagle gain on the target.",
    keyTakeaway:
      "The ascent engine gets Eagle into orbit. Small reaction control jets handle the approach and docking.",
  },
  period: {
    title: "Shorter and faster",
    summary:
      "The Moon pulls more strongly at smaller radius. To stay in a circular orbit closer to the Moon, a spacecraft needs more speed. Radius is measured from the Moon’s center.",
    formula: "v=\\sqrt{\\mu/r},\\qquad T=2\\pi\\sqrt{r^3/\\mu}",
  },
  cue: {
    title: "Two angles, two viewpoints",
    summary:
      "Lead is an angle at the Moon’s center. Elevation is what the crew measures from Eagle’s local horizontal. Radar gives the slant range between the ships.",
    keyTakeaway:
      "This model accepts a sight line within 1.5° of the target, with Columbia ahead and visible. The slider zooms in on the last six degrees of lead.",
  },
  wait: {
    title: "Time to the optical cue",
    summary:
      "In circular orbits, subtract Columbia’s angular speed from Eagle’s. Divide the angle left to gain by that rate. Once Eagle passes the window the crew would need a new plan.",
    formula: "t=\\frac{\\phi-\\phi_{cue}}{\\omega_E-\\omega_C}",
  },
  transfer: {
    title: "Aim ahead, then brake",
    summary:
      "P34 computes terminal phase initiation (TPI). P41 directs the jets and P35 helps correct the approach. The crew manages final braking (TPF).",
    keyTakeaway:
      "The model estimates two impulses over 130° using linearized relative motion. It leaves out midcourse corrections and the final docking pulses. The drawing exaggerates the height gap.",
  },
  gravity: {
    title: "A change of reference",
    summary:
      "Both bodies pull on the spacecraft throughout the flight. At the lunar sphere of influence the display starts measuring the orbit relative to the Moon.",
    formula: "a=\\mu/r^2",
    keyTakeaway:
      "Move the probe until the two accelerations match. The balance point and the boundary fall in different places.",
  },
};
function stepFor(s: ObservatorySnapshot) {
  switch (s.phase) {
    case "CSI_BURN":
      return 1;
    case "CDH_BURN":
      return 2;
    case "ASCENT_ORBIT":
      return s.ascent?.activeManeuver === "CDH" ? 3 : 1;
    case "TPI_BURN":
      return 4;
    case "TPF_BRAKING":
      return 5;
    case "LUNAR_DOCKING":
    case "DOCKED_LUNAR_ORBIT":
    case "LM_JETTISON":
      return 6;
    default:
      return 0;
  }
}
export function mountRendezvous(container: HTMLElement, onChapter: (id: string) => void) {
  return mountLesson<Key, ObservatorySnapshot>(container, onChapter, {
    id: "apollo-rendezvous",
    chapters,
    liveReadouts: ["gravity"],
    controls,
    concepts,
    setup,
    store: createExperimentState<Record<Key, number>>(
      {
        step: { kind: "follow", fallback: 0 },
        height: { kind: "follow", fallback: gap },
        approach: { kind: "follow", fallback: cue(gap) },
        phase: { kind: "follow", fallback: 10 },
        braking: { kind: "local", initial: 100 },
        minutes: { kind: "local", initial: 114 },
        distance: { kind: "follow", fallback: 70000 },
      },
      { defaultFollowLive: false }
    ),
    flightChapter(s) {
      if (!s.ascent) return "gravity";
      if (s.phase === "ASCENT_ORBIT") return "wait";
      if (s.phase === "TPI_BURN")
        return s.ascent.csmPhaseAngleDeg > 6 || s.ascent.csmPhaseAngleDeg < 0 ? "transfer" : "cue";
      if (s.phase === "TPF_BRAKING") return "transfer";
      return "chase";
    },
    liveValues(s) {
      if (s.ascent) {
        const p = extractLiveRendezvousParams(s);
        return {
          step: stepFor(s),
          height: p.deltaAltKm,
          phase: p.csmPhaseAheadDeg,
          approach:
            p.csmPhaseAheadDeg >= 0 && p.csmPhaseAheadDeg <= controls.approach.max
              ? p.csmPhaseAheadDeg
              : undefined,
        };
      }
      const km = (s.cislunar?.moonDistanceM ?? 0) / 1000;
      if (km >= controls.distance.min && km <= controls.distance.max)
        return { distance: Math.round(km) };
      return undefined;
    },
  });
}

function setup(f: VolvelleFigure, edit: Edit<Key>) {
  const stops = [
    [54, 192],
    [117, 120],
    [200, 103],
    [275, 102],
    [343, 111],
    [426, 64],
    [504, 82],
  ];
  const waypoints = ["liftoff", "csi", "cdh", "coast", "climbBurn", "brakingBurn", "dock"];
  const route = panel(
    f,
    "route",
    "From liftoff to docking",
    "Heights exaggerated",
    `
 <path d="M0 220Q280 108 560 220V228H0Z" fill="#364e66"/>
 <path d="M0 82Q280-8 560 99" fill="none" stroke="${ice}" stroke-width="2" stroke-dasharray="6 4"/>
 ${text(280, 30, "Columbia’s orbit", ice, 16, "middle")}
 <path d="M54 192Q63 138 117 120Q221 87 343 111C373 114 382 58 426 64L504 82" fill="none" stroke="${gold}" stroke-width="2"/>
 ${stops.map(([x, y], i) => `<g data-concept="${waypoints[i]}"><rect x="${x - 29}" y="${y - 14}" width="58" height="44" fill="transparent"/><circle cx="${x}" cy="${y}" r="6" fill="${gold}"/>${text(x, y + 25, ["P12", "CSI", "CDH", "Coast", "TPI", "Brake", "Dock"][i], white, 14, "middle")}</g>`).join("")}
 <g data-concept="outer" aria-label="Columbia" transform="translate(505 55) rotate(180) scale(.77)">${columbia}</g>
 <g id="eagle" pointer-events="none">${eagle}</g>${result("route")}`,
    560,
    (concept) => {
      const step = waypoints.indexOf(concept);
      if (step >= 0) edit({ step });
    }
  );
  const maneuver = readings(f, "maneuver", "Flight plan", "Eagle", "Maneuver", "burns");
  const laps = panel(
    f,
    "laps",
    "Race around the Moon",
    "Orbit gap enlarged",
    `
 <g transform="translate(148 120)"><circle r="93" fill="none" stroke="${ice}" stroke-width="2"/>
 <circle id="inner" fill="none" stroke="${gold}" stroke-width="2"/>
 <g transform="scale(.83)">${moon}</g>
 <path d="M0 -49V-114" stroke="${dim}" stroke-dasharray="3 4"/>
 <g id="csm" data-concept="outer" aria-label="Columbia"><g transform="rotate(90) scale(.52)">${columbia}</g></g>
 <g id="lm" data-concept="inner" aria-label="Eagle"><g transform="scale(.57)">${eagle}</g></g></g>
 <g data-concept="outer" id="outerInfo">${text(292, 43, "Columbia", ice, 19)}${field("outerSpeed", 292, 74, 20)}${field("outerAlt", 292, 99, 15)}</g>
 <g data-concept="inner" id="innerInfo">${text(292, 141, "Eagle", gold, 19)}${field("innerSpeed", 292, 172, 20)}${field("innerAlt", 292, 197, 15)}</g>
 ${result("laps")}`
  );
  const periods = comparison(
    f,
    "periods",
    "Time per lap",
    "Circular orbits",
    "Orbital period",
    "period",
    ["outer", "inner"]
  );
  const look = panel(
    f,
    "view",
    "View from Eagle",
    "Angles to scale",
    `
 <path d="M54 181H515" stroke="${dim}" stroke-dasharray="4 4"/>
 <path d="M96 181L350 54" stroke="${mint}" stroke-width="6" stroke-dasharray="7 5"/>
 <path d="M190 181A94 94 0 0 0 180 139" fill="none" stroke="${mint}" stroke-width="2"/>
 ${inspect("target", "Target elevation", text(368, 55, "26.6° target", mint))}${inspect("localLevel", "Local horizontal", text(513, 205, "Local horizontal", dim, 15, "end"))}
 <g id="sightline" data-concept="rangeAngle" aria-label="Line of sight to Columbia"><path d="M0 0H290" stroke="white" stroke-width="2"/><g transform="translate(290 0) rotate(90) scale(.63)">${columbia}</g></g>
 <g data-concept="inner" aria-label="Eagle" transform="translate(96 181)">${eagle}</g>${text(96, 218, "Eagle", gold, 15, "middle")}
 ${field("direction", 280, 28, 16, "middle")}${result("view")}`
  );
  let currentGap = COELLIPTIC_NOMINAL_DELTA_H_KM;
  const sightHandle = look.angleHandle({
    cx: 96,
    cy: 181,
    radius: 104,
    label: "Elevation of Columbia",
    min: -3,
    max: 90,
    step: 0.1,
    angleDeg: TPI_TARGET_ELEVATION_DEG,
    onChange: (angle) => {
      const lead = computeTpiPhaseAngleDeg(currentGap, undefined, angle);
      edit({ approach: Math.min(controls.approach.max, Math.round(lead * 100) / 100) });
    },
  });
  const sight = readings(f, "sight", "Start the climb", "TPI", "Burn window", "cue", [
    "inner",
    "target",
    "rangeAngle",
    "lead",
  ]);
  const clock = panel(
    f,
    "clock",
    "Time to reach the cue",
    "Same starting lead",
    `
 ${text(25, 32, "Minutes of coasting", dim)}${repeat(
   2,
   (
     i
   ) => `<g data-concept="${i ? "selected" : "reference"}" transform="translate(26 ${68 + i * 82})">
 <rect y="-19" width="508" height="58" fill="transparent"/>
 ${field("depth" + i, 0, 0)}${field("until" + i, 508, 0, 18, "end", 600)}
 <rect width="508" y="16" height="16" rx="4" fill="#203c50"/>
 <rect id="coast${i}" y="16" height="16" rx="4" fill="${i ? gold : ice}"/></g>`
 )}
 ${result("clock")}`
  );
  const rates = readings(
    f,
    "rates",
    "Closing the gap",
    "Selected orbit",
    "Angular motion",
    "wait",
    ["inner", "outer", "gain", "lead"]
  );
  const arc = panel(
    f,
    "arc",
    "Climb and brake",
    "130° transfer",
    `
 <g transform="translate(173 122)">
 ${moon}
 <circle r="95" stroke="${ice}" stroke-dasharray="5 4" fill="none"/>
 <circle id="low" stroke="${gold}" fill="none"/>
 <path id="climb" fill="none" stroke="${mint}" stroke-width="4"/>
 <g id="startBurn" data-concept="climbBurn" aria-label="Intercept burn"><g transform="scale(.66)">${eagle}</g><path d="M16 0H57l-10-6v12l10-6" fill="${gold}" stroke="${gold}" stroke-width="2"/></g>
 <g data-concept="brakingBurn" aria-label="Arrival" transform="rotate(130) translate(0 -95)"><g transform="rotate(90) scale(.6)">${columbia}</g>
 <path id="brakeArrow" d="M-25 0H-64l10-6v12l-10-6" fill="${ice}" stroke="${ice}" stroke-width="2"/></g>
 </g><g data-concept="climbBurn">${text(308, 57, "1   Start the climb", gold, 18)}${text(308, 85, "Aim ahead of Columbia", dim)}</g>
 <g data-concept="brakingBurn">${text(308, 148, "2   Brake on arrival", ice, 18)}${field("remaining", 308, 176, 16)}</g>
 ${result("arc")}`
  );
  const impulses = comparison(
    f,
    "impulses",
    "Speed change",
    "At the burn cue",
    "Two impulses",
    "transfer",
    ["climbBurn", "brakingBurn"]
  );
  const gravity = panel(
    f,
    "gravity",
    "Both bodies pull",
    "Distances compressed",
    `
 <g data-concept="earthForce" aria-label="Earth gravity" transform="translate(60 123) scale(.78)">${earth}</g>
 <g data-concept="moonForce" aria-label="Lunar gravity" transform="translate(519 123) scale(.46)">${moon}</g>
 ${text(60, 195, "Earth", ice, 16, "middle")}${text(519, 195, "Moon", gold, 16, "middle")}
 <path d="M100 123H496" stroke="${line}" stroke-width="2"/>
 <path d="M399 58V202" stroke="${mint}" stroke-dasharray="5 4" />
 <g data-concept="gravity" id="boundary">${text(399, 36, boundaryKm.toLocaleString("en-US") + " km boundary", mint, 16, "middle")}<rect x="390" y="45" width="18" height="146" fill="transparent"/></g>
 <g id="probe"><g transform="scale(.55) rotate(90)">${columbia}</g></g>
 ${field("earthPull", 25, 50, 16)}${field("moonPull", 535, 219, 16, "end")}
 ${result("gravity")}`
  );
  const xAt = (km: number) => 399 - (km - LUNAR_SOI_RADIUS_M / 1000) / 620;
  const probeHandle = gravity.pointHandle({
    x: 399,
    y: 123,
    xDomain: [xAt(controls.distance.max), xAt(controls.distance.min)],
    xStep: 0.1,
    lockY: true,
    label: "Move between the Earth and Moon",
    onChange: ({ x }) =>
      edit({
        distance: Math.max(
          controls.distance.min,
          Math.min(controls.distance.max, Math.round(boundaryKm + (399 - x) * 620))
        ),
      }),
  });
  const orbit = readings(
    f,
    "orbit",
    "Live orbit",
    "Flight display",
    "Orbital elements",
    "gravity",
    ["high", "low", "shape", "duration"]
  );
  return ({ id }: Chapter<Key>, v: Record<Key, number>, s?: ObservatorySnapshot) => {
    const p = computeRendezvousPhasingLab({
      deltaAltKm: v.height,
      csmPhaseAheadDeg: id === "cue" ? v.approach : v.phase,
    });
    const status =
      p.tpiStatus === "OPEN"
        ? "Window open"
        : p.tpiStatus === "PASSED"
          ? "Window passed"
          : "Keep coasting";
    const tone = p.tpiWindowOpen ? mint : gold;
    if (id === "chase") {
      const [name, program, hardware, goal, note] = sequence[v.step];
      const [x, y] = stops[v.step];
      route.setBindings({ eagle: move(x, y - 5), ...answer("route", goal, note, gold) });
      maneuver(
        [
          ["Step", String(v.step + 1) + " of 7"],
          ["Maneuver", name, gold],
          ["Guidance", program],
          ["Hardware", hardware],
        ],
        v.step < 4
          ? "Get into position"
          : v.step === 4
            ? "Start the climb"
            : v.step === 5
              ? "Slow the approach"
              : "Docked",
        "Choose another waypoint to explore",
        ice
      );
    } else if (id === "laps") {
      const pos = (r: number, a: number) =>
        move(r * Math.sin(a * DEG_TO_RAD), -r * Math.cos(a * DEG_TO_RAD), a);
      const radius = 79 - v.height * 0.42;
      laps.setBindings({
        inner: { attrs: { r: radius } },
        csm: pos(93, v.minutes * p.csmAngularRateDegPerMin),
        lm: pos(radius, v.minutes * p.eagleAngularRateDegPerMin),
        outerSpeed: ink(p.csmSpeedMps.toFixed(1) + " m/s"),
        innerSpeed: ink(p.eagleSpeedMps.toFixed(1) + " m/s"),
        outerAlt: ink(p.csmAltKm.toFixed(1) + " km above the Moon", dim),
        innerAlt: ink(p.eagleAltKm.toFixed(1) + " km above the Moon", dim),
        ...answer(
          "laps",
          "Eagle gains " + (v.minutes * p.catchUpRateDegPerMin).toFixed(2) + "°",
          "After " + v.minutes + " min from the same starting line",
          gold
        ),
      });
      periods(
        ["Columbia", p.csmPeriodMin, p.csmPeriodMin.toFixed(2) + " min", ice],
        ["Eagle", p.eaglePeriodMin, p.eaglePeriodMin.toFixed(2) + " min", gold],
        p.periodAdvantageMin.toFixed(2) + " min faster",
        p.catchUpDegPerOrbit.toFixed(2) + "° gained per lap by Eagle"
      );
    } else if (id === "cue") {
      const elevation = p.losElevationDeg;
      const a = elevation * DEG_TO_RAD;
      const length = Math.min(290, 123 / Math.max(0.01, Math.sin(a)));
      currentGap = v.height;
      sightHandle.update({ angleDeg: elevation, radius: Math.min(184, length * 0.65) });
      look.setBindings({
        sightline: {
          attrs: { transform: `translate(96 181) rotate(${-elevation}) scale(${length / 290})` },
        },
        direction: ink(
          p.tpiWindowOpen
            ? "Aligned · start the climb"
            : p.tpiStatus === "PASSED"
              ? "Above target · cue passed"
              : "Below target · keep closing",
          tone
        ),
        ...answer(
          "view",
          elevation.toFixed(1) + "° elevation",
          "Slant range " + p.slantRangeKm.toFixed(1) + " km",
          tone
        ),
      });
      sight(
        [
          ["Height gap", v.height.toFixed(1) + " km"],
          ["Target elevation", TPI_TARGET_ELEVATION_DEG + "°", mint],
          ["Lead at cue", p.tpiPhaseAngleDeg.toFixed(2) + "°", mint],
          ["Current lead", v.approach.toFixed(2) + "°"],
        ],
        status,
        p.tpiWindowOpen
          ? "Ready to start the transfer"
          : "Set the lead to " + p.tpiPhaseAngleDeg.toFixed(2) + "° for the cue",
        tone
      );
    } else if (id === "wait") {
      const ref = computeRendezvousPhasingLab({ deltaAltKm: 15, csmPhaseAheadDeg: v.phase });
      const scale = 508 / Math.max(1, ref.timeToTpiMin ?? 0, p.timeToTpiMin ?? 0);
      clock.setBindings({
        ...Object.fromEntries(
          [ref, p].flatMap((o, i) => [
            [
              "depth" + i,
              ink((i ? "Selected" : "Reference") + " · " + o.deltaAltKm.toFixed(1) + " km below"),
            ],
            [
              "until" + i,
              ink(
                o.timeToTpiMin === null ? "Passed" : o.timeToTpiMin.toFixed(1) + " min",
                i ? gold : ice
              ),
            ],
            ["coast" + i, { attrs: { width: scale * (o.timeToTpiMin ?? 0) } }],
          ])
        ),
        ...answer(
          "clock",
          ref.timeToTpiMin !== null &&
            p.timeToTpiMin !== null &&
            ref.timeToTpiMin !== p.timeToTpiMin
            ? Math.abs(ref.timeToTpiMin - p.timeToTpiMin).toFixed(1) +
                " min " +
                (p.timeToTpiMin < ref.timeToTpiMin ? "saved" : "longer")
            : status,
          "Columbia starts " +
            Math.abs(v.phase).toFixed(2) +
            "° " +
            (v.phase < 0 ? "behind" : "ahead"),
          tone
        ),
      });
      rates(
        [
          ["Eagle", p.eagleAngularRateDegPerMin.toFixed(3) + "°/min", gold],
          ["Columbia", p.csmAngularRateDegPerMin.toFixed(3) + "°/min", ice],
          ["Gain per lap", p.catchUpDegPerOrbit.toFixed(2) + "°"],
          ["Lead at cue", p.tpiPhaseAngleDeg.toFixed(2) + "°"],
        ],
        p.catchUpRateDegPerMin.toFixed(3) + "° per min",
        "How fast Eagle gains on Columbia"
      );
    } else if (id === "transfer") {
      const r = 82 - v.height * 0.43;
      const path = Array.from({ length: 61 }, (_, i) => {
        const u = i / 60,
          a = u * TPI_TRANSFER_ARC_DEG * DEG_TO_RAD,
          radius = r + (95 - r) * u * u * (3 - 2 * u);
        return (i ? "L" : "M") + radius * Math.sin(a) + " " + -radius * Math.cos(a);
      }).join(" ");
      const applied = p.tpfBurnDeltaVMps * (v.braking / 100);
      const remaining = p.tpfBurnDeltaVMps - applied;
      arc.setBindings({
        remaining: ink(remaining.toFixed(2) + " m/s left to cancel", dim),
        brakeArrow: {
          visible: v.braking > 0,
          attrs: { transform: `translate(-25 0) scale(${v.braking / 100} 1) translate(25 0)` },
        },
        low: { attrs: { r } },
        startBurn: move(0, -r),
        climb: { attrs: { d: path } },
        ...answer(
          "arc",
          remaining === 0
            ? "Speeds matched"
            : Math.round(remaining * 60) + " m apart after one minute",
          remaining === 0
            ? p.transferTimeMin.toFixed(1) + " min to meet · ready for a slow approach"
            : "If the remaining relative speed stays constant",
          remaining === 0 ? mint : gold
        ),
      });
      impulses(
        ["Climb", p.tpiBurnDeltaVMps, p.tpiBurnDeltaVMps.toFixed(1) + " m/s", gold],
        ["Brake", applied, applied.toFixed(1) + " m/s", ice],
        (p.tpiBurnDeltaVMps + applied).toFixed(1) + " m/s used",
        "Full braking needs " + p.tpfBurnDeltaVMps.toFixed(1) + " m/s",
        ice,
        Math.max(p.tpiBurnDeltaVMps, p.tpfBurnDeltaVMps)
      );
    } else {
      const m = v.distance * 1000;
      const moonFrame = m < LUNAR_SOI_RADIUS_M;
      const offset = v.distance - boundaryKm;
      probeHandle.update({ x: xAt(v.distance) });
      gravity.setBindings({
        probe: move(xAt(v.distance), 123),
        earthPull: ink((EARTH_MU / (EARTH_MOON_DISTANCE_M - m) ** 2).toFixed(5) + " m/s²", ice),
        moonPull: ink((MOON_MU / m ** 2).toFixed(5) + " m/s²", gold),
        ...answer(
          "gravity",
          offset === 0 ? "At the lunar boundary" : moonFrame ? "Moon reference" : "Earth reference",
          offset === 0
            ? "Move closer to switch to the Moon’s frame"
            : Math.abs(offset).toLocaleString("en-US") +
                " km " +
                (moonFrame ? "inside" : "outside") +
                " the lunar boundary"
        ),
      });
      const stats =
        s &&
        computeOrbitalFlightStats(
          s.vehicle,
          s.klumpp.targetPosEnuM,
          s.stage.frame,
          s.launch ?? null,
          s.cislunar ?? null,
          s.phase,
          s.ascent ?? null,
          s.reentry ?? null
        );
      orbit(
        [
          [
            "Ap · highest",
            stats ? formatApsisLabel(stats.apoapsisM, "Ap", stats.orbitRegime) : "—",
          ],
          [
            "Pe · lowest",
            stats ? formatApsisLabel(stats.periapsisM, "Pe", stats.orbitRegime) : "—",
          ],
          ["Eccentricity", stats?.eccentricity?.toFixed(3) ?? "—"],
          ["Period", stats?.periodSec ? (stats.periodSec / 60).toFixed(1) + " min" : "—"],
        ],
        stats?.orbitRegime ?? "No live flight",
        stats ? "Altitude " + formatHudDistance(stats.altitudeM) : "Waiting for telemetry",
        ice
      );
    }
  };
}
