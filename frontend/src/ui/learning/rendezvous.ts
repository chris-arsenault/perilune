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
import { mountLesson, type Chapter } from "./lesson";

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
const chapters: Chapter<Key>[] = [
  {
    id: "chase",
    title: "Reunion",
    heading: "How does Eagle get back to Columbia?",
    caption:
      "Columbia is already racing around the Moon. Follow Eagle from liftoff to docking and watch where the crew waits, where they accelerate and where they brake.",
    panels: ["route", "maneuver"],
    controls: ["step"],
  },
  {
    id: "laps",
    title: "Lower orbit",
    heading: "Which spacecraft finishes a lap first?",
    caption:
      "Start both ships side by side in circular orbits. Lower Eagle’s orbit and move time forward. Eagle travels a shorter path at higher speed, gaining ground without burning fuel.",
    panels: ["laps", "periods"],
    controls: ["height", "minutes"],
  },
  {
    id: "cue",
    title: "Burn cue",
    heading: "What does the crew need to see?",
    caption:
      "Look forward from Eagle. Change Columbia’s lead to line up the white sight line with the green target at 26.6° above horizontal. This is the cue to start the climb. Reset returns to the burn window.",
    panels: ["view", "sight"],
    controls: ["approach", "height"],
  },
  {
    id: "wait",
    title: "Waiting time",
    heading: "How long until the burn window opens?",
    caption:
      "Compare your orbit with one 15 km below Columbia. Negative lead means Eagle has passed underneath. A bigger height gap changes both the rate of catch-up and the lead at which the crew sees the cue.",
    panels: ["clock", "rates"],
    controls: ["phase", "height"],
  },
  {
    id: "transfer",
    title: "Intercept",
    heading: "Why does meeting take two burns?",
    caption:
      "The first burn sends Eagle up to Columbia’s orbit. The second matches their velocities so they can dock. Increase the height gap and compare the speed change each burn requires.",
    panels: ["arc", "impulses"],
    controls: ["height"],
  },
  {
    id: "gravity",
    title: "Two gravities",
    heading: "Where does the Moon take over?",
    caption:
      "Move toward the Moon through the boundary used by the flight display. The reference body changes there. Earth and Moon keep pulling the whole way. The live orbit at right stays with your flight.",
    panels: ["gravity", "orbit"],
    controls: ["distance"],
  },
];
const concepts = {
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
      "Perilune integrates both gravitational pulls. The lunar sphere of influence is a convention for reporting the orbit around one body. It is not the point where the forces are equal.",
    formula: "a=\\mu/r^2",
    keyTakeaway:
      "Ap and Pe mark the highest and lowest altitudes of the orbit implied by the current motion. Eccentricity measures departure from a circle. The diagram samples a straight line between the bodies.",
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
const gap = COELLIPTIC_NOMINAL_DELTA_H_KM;
const cue = (height: number) => Math.round(computeTpiPhaseAngleDeg(height) * 100) / 100;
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

function setup(f: VolvelleFigure) {
  const stops = [
    [54, 192],
    [117, 120],
    [200, 103],
    [275, 102],
    [343, 111],
    [426, 64],
    [504, 82],
  ];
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
 ${stops.map(([x, y], i) => `<circle cx="${x}" cy="${y}" r="5" fill="${gold}"/>${text(x, y + 25, ["P12", "CSI", "CDH", "Coast", "TPI", "Brake", "Dock"][i], white, 14, "middle")}`).join("")}
 <g transform="translate(505 55) rotate(180) scale(.77)">${columbia}</g>
 <g id="eagle">${eagle}</g>${result("route")}`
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
 <g id="csm"><g transform="rotate(90) scale(.52)">${columbia}</g></g>
 <g id="lm"><g transform="scale(.57)">${eagle}</g></g></g>
 ${text(292, 43, "Columbia", ice, 19)}${field("outerSpeed", 292, 74, 20)}${field("outerAlt", 292, 99, 15)}
 ${text(292, 141, "Eagle", gold, 19)}${field("innerSpeed", 292, 172, 20)}${field("innerAlt", 292, 197, 15)}
 ${result("laps")}`
  );
  const periods = comparison(
    f,
    "periods",
    "Time per lap",
    "Circular orbits",
    "Orbital period",
    "period"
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
 ${text(368, 55, "26.6° target", mint)}${text(513, 205, "Local horizontal", dim, 15, "end")}
 <g id="sightline"><path d="M0 0H290" stroke="white" stroke-width="2"/><g transform="translate(290 0) rotate(90) scale(.63)">${columbia}</g></g>
 <g transform="translate(96 181)">${eagle}</g>${text(96, 218, "Eagle", gold, 15, "middle")}
 ${field("direction", 280, 28, 16, "middle")}${result("view")}`
  );
  const sight = readings(f, "sight", "Start the climb", "TPI", "Burn window", "cue");
  const clock = panel(
    f,
    "clock",
    "Time to reach the cue",
    "Same starting lead",
    `
 ${text(25, 32, "Minutes of coasting", dim)}${repeat(
   2,
   (i) => `<g transform="translate(26 ${68 + i * 82})">
 ${field("depth" + i, 0, 0)}${field("until" + i, 508, 0, 18, "end", 600)}
 <rect width="508" y="16" height="16" rx="4" fill="#203c50"/>
 <rect id="coast${i}" y="16" height="16" rx="4" fill="${i ? gold : ice}"/></g>`
 )}
 ${result("clock")}`
  );
  const rates = readings(f, "rates", "Closing the gap", "Selected orbit", "Angular motion", "wait");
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
 <g id="startBurn"><g transform="scale(.66)">${eagle}</g><path d="M16 0H57l-10-6v12l10-6" fill="${gold}" stroke="${gold}" stroke-width="2"/></g>
 <g transform="rotate(130) translate(0 -95)"><g transform="rotate(90) scale(.6)">${columbia}</g>
 <path d="M-25 0H-64l10-6v12l-10-6" fill="${ice}" stroke="${ice}" stroke-width="2"/></g>
 </g>${text(308, 57, "1   Start the climb", gold, 18)}${text(308, 85, "Aim ahead of Columbia", dim)}
 ${text(308, 148, "2   Brake on arrival", ice, 18)}${text(308, 176, "Match orbital speed", dim)}
 ${result("arc")}`
  );
  const impulses = comparison(
    f,
    "impulses",
    "Speed change",
    "At the burn cue",
    "Two impulses",
    "transfer"
  );
  const gravity = panel(
    f,
    "gravity",
    "Both bodies pull",
    "Distances compressed",
    `
 <g transform="translate(60 123) scale(.78)">${earth}</g>
 <g transform="translate(519 123) scale(.46)">${moon}</g>
 ${text(60, 195, "Earth", ice, 16, "middle")}${text(519, 195, "Moon", gold, 16, "middle")}
 <path d="M100 123H496" stroke="${line}" stroke-width="2"/>
 <path d="M399 58V202" stroke="${mint}" stroke-dasharray="5 4" />
 ${text(399, 36, "66,183 km boundary", mint, 16, "middle")}
 <g id="probe"><g transform="scale(.55) rotate(90)">${columbia}</g></g>
 ${field("earthPull", 25, 50, 16)}${field("moonPull", 535, 219, 16, "end")}
 ${result("gravity")}`
  );
  const orbit = readings(f, "orbit", "Live orbit", "Flight display", "Orbital elements", "gravity");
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
        "Select a step with the slider",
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
      look.setBindings({
        sightline: {
          attrs: { transform: `translate(96 181) rotate(${-elevation}) scale(${length / 290})` },
        },
        direction: ink("Looking forward", dim),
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
          status,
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
      arc.setBindings({
        low: { attrs: { r } },
        startBurn: move(0, -r),
        climb: { attrs: { d: path } },
        ...answer(
          "arc",
          p.transferTimeMin.toFixed(1) + " min to intercept",
          "Columbia travels 130° during the transfer"
        ),
      });
      impulses(
        ["Climb", p.tpiBurnDeltaVMps, p.tpiBurnDeltaVMps.toFixed(1) + " m/s", gold],
        ["Brake", p.tpfBurnDeltaVMps, p.tpfBurnDeltaVMps.toFixed(1) + " m/s", ice],
        p.transferDeltaVMps.toFixed(1) + " m/s total",
        "180° Hohmann transfer · " + p.hohmannDeltaVMps.toFixed(1) + " m/s"
      );
    } else {
      const m = v.distance * 1000;
      const moonFrame = m < LUNAR_SOI_RADIUS_M;
      gravity.setBindings({
        probe: move(399 - (m - LUNAR_SOI_RADIUS_M) / 620000, 123),
        earthPull: ink((EARTH_MU / (EARTH_MOON_DISTANCE_M - m) ** 2).toFixed(5) + " m/s²", ice),
        moonPull: ink((MOON_MU / m ** 2).toFixed(5) + " m/s²", gold),
        ...answer(
          "gravity",
          moonFrame ? "Moon reference" : "Earth reference",
          Math.round(Math.abs(m - LUNAR_SOI_RADIUS_M) / 1000).toLocaleString("en-US") +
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
