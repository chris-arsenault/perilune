import { createExperimentState, type VolvelleFigure } from "volvelle";
import { EARTH_MOON_DISTANCE_M, type ObservatorySnapshot } from "../../contracts";
import { formatOctal } from "../format";
import {
  AGC_EXEC_PRESET_1202,
  AGC_EXEC_SLIDER_BOUNDS,
  DAP_PHASE_SLIDER_BOUNDS,
  evaluateAgcExecLoad,
  evaluateDapPhasePlane,
  extractLiveAgcLabParams,
} from "./agcExecLab";
import {
  answer,
  comparison,
  dim,
  earth,
  eagle,
  field,
  gold,
  ice,
  ink,
  line,
  link,
  mint,
  moon,
  move,
  panel,
  readings,
  red,
  repeat,
  result,
  text,
  white,
} from "./art";
import { mountLesson, type Chapter } from "./lesson";

const distance = Math.round(EARTH_MOON_DISTANCE_M / 1000);
const stages = [
  [
    "Saturn V",
    "ST-124M platform",
    "LVDC",
    "Engine gimbals",
    "Steer the launch",
    "Columbia monitors ascent in P11.",
  ],
  [
    "Moon departure",
    "ST-124M platform",
    "LVDC",
    "S-IVB engine",
    "Leave Earth orbit",
    "P15 gives the crew a backup.",
  ],
  [
    "Lunar descent",
    "Landing radar",
    "Eagle’s AGC",
    "Descent engine",
    "Slow Eagle down",
    "P63 starts the braking maneuver.",
  ],
  [
    "Earth return",
    "Inertial platform",
    "Columbia’s AGC",
    "Roll jets",
    "Aim the lift",
    "Bank steers the falling capsule.",
  ],
];
const controls = {
  leg: { label: "Stage of flight", min: 0, max: 3, step: 1, format: (i: number) => stages[i][0] },
  distance: { label: "Radio path length", min: 0, max: distance, step: 100, unit: "km" },
  word: { label: "Number to store", min: -127, max: 127, step: 1 },
  radar: {
    label: "Rendezvous radar overhead",
    ...AGC_EXEC_SLIDER_BOUNDS.rrSlewStealPct,
    unit: "%",
  },
  guidance: {
    label: "Guidance and landing radar",
    ...AGC_EXEC_SLIDER_BOUNDS.guidanceRadarPct,
    unit: "%",
  },
  background: {
    label: "Display and downlink",
    ...AGC_EXEC_SLIDER_BOUNDS.backgroundDisplayPct,
    unit: "%",
  },
  angle: { label: "Angle error", ...DAP_PHASE_SLIDER_BOUNDS.angleErrorDeg, unit: "°" },
  rate: { label: "Rate error", ...DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec, unit: "°/s" },
};
type Key = keyof typeof controls;
const chapters: Chapter<Key>[] = [
  {
    id: "crew",
    title: "Control loop",
    heading: "Which computer steers the spacecraft?",
    caption:
      "Follow a measurement from the sensor to the computer and out to the hardware. Change stages to compare the Saturn V computer with the Apollo Guidance Computer (AGC). The crew display stays with your live flight.",
    panels: ["loop", "orders"],
    controls: ["leg"],
  },
  {
    id: "radio",
    title: "Radio delay",
    heading: "Could Houston steer Eagle by radio?",
    caption:
      "A report has to reach Earth before a correction can come back. Stretch the radio path to the Moon and count how many times Eagle can check its attitude while it waits.",
    panels: ["signal", "latency"],
    controls: ["distance"],
  },
  {
    id: "memory",
    title: "Inside the AGC",
    heading: "How does the AGC store a negative number?",
    caption:
      "Each data word has 15 bits plus a parity bit. Try +42 and −42. Watch every bit change when the sign flips. The registers on the right show the actual computer in your flight.",
    panels: ["bits", "registers"],
    controls: ["word"],
  },
  {
    id: "alarm",
    title: "Alarm 1202",
    heading: "How can a radar overload the computer?",
    caption:
      "The rendezvous radar takes processor time even during landing. Move its overhead from 0 to 13% and watch the same jobs run out of space. The next slide shows how Eagle recovers.",
    panels: ["budget", "pool"],
    controls: ["radar", "guidance"],
  },
  {
    id: "restart",
    title: "Priority restart",
    heading: "What keeps running after an alarm?",
    caption:
      "A priority restart clears unfinished work and brings back the jobs Eagle needs to land. Raise display demand until the alarm appears. The guidance load carries over from the previous slide.",
    panels: ["jobs", "relief"],
    controls: ["radar", "background"],
  },
  {
    id: "steer",
    title: "Steering jets",
    heading: "When should the autopilot fire a jet?",
    caption:
      "A turning spacecraft can coast toward its target. Set a small angle error and change the turn rate. The same motion can warrant a jet pulse during powered flight and a coast in free flight.",
    panels: ["plane", "bands"],
    controls: ["angle", "rate"],
  },
];
const concepts = {
  loop: {
    title: "The guidance loop",
    summary:
      "The Saturn V’s Launch Vehicle Digital Computer (LVDC) uses the ST-124M inertial platform. Each Apollo spacecraft has its own AGC. Sensors feed counters, navigation estimates motion, guidance sets a target and the autopilot commands the hardware.",
    keyTakeaway:
      "The next sensor sample measures the effect of that command. The crew uses the display and keyboard (DSKY) to select programs and inspect the result.",
  },
  radio: {
    title: "The fastest possible reply",
    summary:
      "S-band carries voice, telemetry and commands. Even an instant reply has to make two trips at light speed. Eagle’s digital autopilot runs on a local timer interrupt (T5RUPT) every 100 milliseconds.",
    formula: "t_{reply} = 2d/c",
    keyTakeaway:
      "Houston can update targets. The spacecraft handles each steering correction, even behind the Moon or during radio blackout.",
  },
  word: {
    title: "One’s complement",
    summary:
      "The left bit gives the sign. Invert all 15 bits to negate a number. This leaves two ways to write zero, all zeros and all ones. Three bits make one octal digit.",
    keyTakeaway:
      "Block II has 2,048 words of writable memory and 36,864 words of fixed rope memory. The A register holds arithmetic results, L extends precision, Q holds a return address and Z points to the next instruction.",
  },
  pools: {
    title: "Two kinds of workspace",
    summary:
      "The Executive needs a Core Set to track each job. Some calculations also need a vector accumulator (VAC). If a job cannot get a Core Set, the computer signals 1202. No free VAC means 1201. To see 1201, set the display load to zero on the restart slide, then return here and try 80% guidance with no radar overhead.",
    keyTakeaway:
      "This teaching model estimates job demand from CPU load. Real alarms depend on resource requests and timing. Sync estimates the split from the live total.",
  },
  restart: {
    title: "BAILOUT and restart protection",
    summary:
      "Restart tables tell the Executive which critical tasks to resume. Periodic interrupts keep the autopilot running. A background display update can wait.",
    keyTakeaway:
      "Shedding display work only helps if the remaining jobs fit. Set guidance to 80% on the previous slide and radar to 25% to see a persistent overload.",
  },
  plane: {
    title: "The coast band",
    summary:
      "Each boundary shifts with rate because the jets need time to stop rotation. Inside the band the jets stay off. Outside it the sign tells the autopilot which direction to fire.",
    formula: "e_{\\pm}=k_1 \\dot e + k_2 \\dot e |\\dot e| \\pm d",
    keyTakeaway:
      "A wide band saves propellant when small pointing errors matter less. The plot shows the powered band. Both decisions use the same point.",
  },
};

function flightLeg(s: ObservatorySnapshot) {
  if (s.stage.id === "LAUNCH_TLI") return s.phase === "TLI_BURN" ? 1 : 0;
  if (s.stage.id === "TEI_REENTRY_SPLASHDOWN") return 3;
  if (s.stage.id === "POWERED_DESCENT") return 2;
  return undefined;
}
function liveValues(s: ObservatorySnapshot) {
  const { exec, dap } = extractLiveAgcLabParams(s);
  const path = s.cislunar?.earthDistanceM ?? s.reentry?.earthAltitudeM;
  return {
    leg: flightLeg(s),
    distance:
      path === undefined
        ? undefined
        : Math.min(distance, Math.max(0, Math.round(path / 100000) * 100)),
    radar: exec.rrSlewStealPct,
    guidance: exec.guidanceRadarPct,
    background: exec.backgroundDisplayPct,
    angle: dap.angleErrorDeg,
    rate: dap.rateErrorDegPerSec,
  };
}
export function mountAgc(container: HTMLElement, onChapter: (id: string) => void) {
  const alarm = AGC_EXEC_PRESET_1202;
  return mountLesson<Key, ObservatorySnapshot>(container, onChapter, {
    id: "apollo-guidance",
    chapters,
    liveReadouts: ["crew", "memory"],
    concepts,
    controls,
    liveValues,
    store: createExperimentState<Record<Key, number>>(
      {
        leg: { kind: "follow", fallback: 0 },
        distance: { kind: "follow", fallback: distance },
        word: { kind: "local", initial: -42 },
        radar: { kind: "follow", fallback: alarm.rrSlewStealPct },
        guidance: { kind: "follow", fallback: alarm.guidanceRadarPct },
        background: { kind: "follow", fallback: alarm.backgroundDisplayPct },
        angle: { kind: "follow", fallback: 1 },
        rate: { kind: "follow", fallback: 0 },
      },
      { defaultFollowLive: false }
    ),
    flightChapter(s) {
      if (s.agc.dsky.alarmCode != null || s.agc.execLoadPct >= 85) return "alarm";
      if (s.stage.id === "POWERED_DESCENT") return "steer";
      return s.stage.id === "CISLUNAR_LOI" ? "radio" : "crew";
    },
    setup,
  });
}

function setup(f: VolvelleFigure) {
  const loop = panel(
    f,
    "loop",
    "From measurement to motion",
    "One steering cycle",
    `
 <path d="M105 100H455V196H105V100" fill="none" stroke="${ice}" stroke-width="2" stroke-dasharray="5 5"/>
 <path d="M184 93l12 7-12 7M364 93l12 7-12 7M98 170l7-12 7 12" fill="${ice}"/>
 ${["Measure", "Decide", "Act"]
   .map(
     (k, i) => `<g transform="translate(${102 + i * 178} 0)">
 ${text(0, 34, k, [ice, mint, gold][i], 18, "middle")}
 <rect x="-77" y="52" width="154" height="99" rx="6" fill="#102c40" stroke="${[ice, mint, gold][i]}"/>
 ${field("node" + i, 0, 133, 16, "middle", 600)}</g>`
   )
   .join("")}
 <g transform="translate(102 84)" stroke="${ice}" fill="none" stroke-width="2">
 <circle r="20"/><ellipse rx="9" ry="20" transform="rotate(-35)"/><ellipse rx="20" ry="8" transform="rotate(-35)"/></g>
 <g transform="translate(280 84)" stroke="${mint}" fill="none" stroke-width="2"><rect x="-20" y="-17" width="40" height="34"/><rect x="-12" y="-9" width="24" height="18"/>${repeat(5, (i) => `<path d="M-27 ${i * 7 - 14}h7m40 0h7"/>`)}</g>
 <g transform="translate(458 80) rotate(-20)"><path d="M-6 -14H6L16 10H-16Z" fill="${white}"/><path d="M-12 13H12L0 35Z" fill="${gold}"/></g>
 <rect x="141" y="179" width="278" height="30" fill="#0b1d2c"/>${text(280, 201, "Measure the new motion", ice, 16, "middle")}
 ${result("loop")}`
  );
  const orders = panel(
    f,
    "orders",
    "Crew display",
    "Live DSKY",
    `
 ${text(24, 33, "Display &amp; keyboard")}${link("loop")}
 <rect x="25" y="51" width="300" height="164" rx="6" fill="#071921" stroke="${line}"/>
 ${["Program", "Verb", "Noun"].map((label, i) => text(79 + i * 97, 73, label, dim, 14, "middle") + field("key" + i, 79 + i * 97, 105, 23, "middle", 600)).join("")}
 <path d="M45 117H305" stroke="${line}"/>
 ${repeat(3, (i) => text(61, 143 + i * 28, "R" + (i + 1), dim) + field("reg" + i, 284, 143 + i * 28, 21, "end", 600))}
 ${result("orders", 175)}`,
    350
  );
  const signal = panel(
    f,
    "signal",
    "Earth to Eagle",
    "Light time only",
    `
 <g transform="translate(65 111)">${earth}</g>
 <g transform="translate(495 111)">${moon}</g>
 ${text(65, 191, "Earth", ice, 16, "middle")}${text(495, 191, "Moon", dim, 16, "middle")}
 <path id="trip" fill="none" stroke="${gold}" stroke-width="2" stroke-dasharray="6 4"/>
 <path d="M134 85l-14 7 14 7" fill="${gold}"/>
 <g id="lander">${eagle}</g>
 ${text(280, 45, "Flight data to Houston", gold, 16, "middle")}
 ${text(280, 189, "Reply to Eagle", gold, 16, "middle")}
 ${result("signal")}`
  );
  const latency = panel(
    f,
    "latency",
    "Onboard control",
    "100 ms per check",
    `
 ${text(24, 33, "Time to react")}${link("radio")}
 ${repeat(30, (i) => `<rect id="tick${i}" x="${30 + (i % 10) * 30}" y="${67 + Math.floor(i / 10) * 42}" width="21" height="29" rx="3"/>`)}
 ${text(175, 210, "Each block is one complete check", dim, 15, "middle")}${result("latency", 175)}`,
    350
  );
  const bits = panel(
    f,
    "bits",
    "One word",
    "One’s complement",
    `
 ${["Positive magnitude", "Stored word"]
   .map(
     (label, i) => `<g transform="translate(23 ${35 + i * 104})">${text(0, 0, label, dim)}
 ${field("oct" + i, 514, 0, 17, "end")}${repeat(
   15,
   (j) => `<g transform="translate(${j * 33 + Math.floor(j / 3) * 7} 14)">
 <rect id="bit${i}-${j}" width="27" height="41" rx="3" stroke="${j === 0 ? gold : line}"/>
 ${field("digit" + i + "-" + j, 13.5, 28, 20, "middle", 600)}</g>`
 )}</g>`
   )
   .join("")}
 ${text(23, 217, "↑ Sign bit", gold, 14)}
 ${result("bits")}`
  );
  const registers = readings(f, "registers", "Inside the AGC", "Live · octal", "Registers", "word");
  const load = panel(
    f,
    "budget",
    "Processor time",
    "Estimated per 100 ms",
    `
 ${text(28, 36, "Guidance", ice)}${text(176, 36, "Display", mint)}${text(327, 36, "Radar overhead", gold)}
 ${text(28, 80, "Without radar overhead", dim)}${field("baseline", 532, 80, 17, "end", 600)}
 ${text(28, 161, "With radar overhead", dim)}${field("demand", 532, 161, 17, "end", 600)}
 ${repeat(2, (i) => `<g transform="translate(28 ${93 + 81 * i})"><rect width="504" height="24" rx="3" fill="#203c50"/>${repeat(i + 2, (j) => `<rect id="load${i}${j}" height="24" fill="${[ice, mint, gold][j]}"/>`)}</g>`)}
 <path d="M375.6 88V205" stroke="${white}" stroke-dasharray="4 3"/>${text(375, 220, "100 ms available", white, 14, "middle")}
 ${result("budget")}`
  );
  const pool = panel(
    f,
    "pool",
    "Job space",
    "Executive model",
    `
 ${text(24, 33, "Workspace")}${link("pools")}
 ${[8, 5]
   .map(
     (
       n,
       i
     ) => `<g transform="translate(24 ${76 + i * 86})">${text(0, 0, i ? "Vector areas" : "Core Sets")}${field("used" + i, 302, 0, 16, "end", 600)}
 ${repeat(n, (j) => `<rect id="slot${i}${j}" x="${(j * 307) / n}" y="14" width="${307 / n - 6}" height="25" rx="3"/>`)}</g>`
   )
   .join("")}
 ${result("pool", 175)}`,
    350
  );
  const jobs = panel(
    f,
    "jobs",
    "The restart list",
    "In priority order",
    `
 ${[
   "Autopilot jets",
   "Navigation",
   "Landing guidance",
   "Landing radar",
   "Display refresh",
   "Telemetry formatting",
 ]
   .map(
     (name, i) => `<g transform="translate(26 ${32 + i * 35})">
 ${text(0, 0, name)}${field("priority" + i, 222, 0, 14)}${field("job" + i, 507, 0, 16, "end", 600)}</g>`
   )
   .join("")}
 ${result("jobs")}`
  );
  const relief = comparison(
    f,
    "relief",
    "Time recovered",
    "CPU demand",
    "Priority restart",
    "restart"
  );
  const tight = evaluateDapPhasePlane({
    angleErrorDeg: 0,
    rateErrorDegPerSec: 0,
    wideDeadband: false,
  });
  const x = (a: number) => 280 + 21 * a,
    y = (r: number) => 110 - 21 * r;
  const band = [...tight.upperCurve, ...tight.lowerCurve.slice().reverse()]
    .map((p) => x(p.angleErrorDeg) + "," + y(p.rateErrorDegPerSec))
    .join(" ");
  const plane = panel(
    f,
    "plane",
    "Powered flight",
    "Rate error in °/s",
    `
 ${repeat(
   5,
   (
     i
   ) => `<path d="M70 ${26 + i * 42}H490M${70 + i * 105} 26V194" stroke="${i === 2 ? "#759cb4" : line}" stroke-dasharray="4 3"/>
 ${text(56, 31 + i * 42, String(4 - 2 * i), dim, 14, "end")}${text(70 + i * 105, 215, 5 * i - 10 + "°", dim, 14, "middle")}`
 )}
 <polygon points="${band}" fill="#287064" stroke="${mint}" stroke-width="1.6"/>
 ${text(158, 75, "− jet", gold, 20, "middle")}${text(401, 161, "+ jet", ice, 20, "middle")}
 <circle id="point" r="7" stroke="#081522" stroke-width="2" fill="white"/>
 ${result("plane")}`
  );
  const bands = panel(
    f,
    "bands",
    "Same angle and rate",
    "Coast in green",
    `
 ${text(24, 33, "Jet command")}${link("plane")}
 ${["Powered", "Free flight"]
   .map(
     (name, i) => `<g transform="translate(24 ${77 + i * 84})">
 ${text(0, 0, name)}${field("verdict" + i, 302, 0, 17, "end", 600)}
 <rect y="17" width="302" height="16" rx="3" fill="#203c50"/>
 <rect id="zone${i}" y="17" height="16" fill="#499988"/>
 <path id="marker${i}" d="M0 10V40" stroke="white" stroke-width="3"/></g>`
   )
   .join("")}
 ${result("bands", 175)}`,
    350
  );
  return ({ id }: Chapter<Key>, v: Record<Key, number>, live?: ObservatorySnapshot) => {
    if (id === "crew") {
      const [, sensor, computer, actuator, goal, note] = stages[v.leg];
      loop.setBindings({
        node0: ink(sensor, ice),
        node1: ink(computer, mint),
        node2: ink(actuator, gold),
        ...answer("loop", goal, note),
      });
      const d = live?.agc.dsky;
      orders.setBindings({
        key0: ink(d?.prog || "—", mint),
        key1: ink(d?.verb || "—", mint),
        key2: ink(d?.noun || "—", mint),
        ...Object.fromEntries(
          [d?.r1, d?.r2, d?.r3].map((r, i) => ["reg" + i, ink(r ? r.sign + r.digits : "—", mint)])
        ),
        ...answer(
          "orders",
          live
            ? live.lvdc?.authority === "LVDC_PRIMARY"
              ? "Live · LVDC steering"
              : "Live · AGC onboard"
            : "No live flight",
          "Verb selects an action, noun its data",
          ice
        ),
      });
    } else if (id === "radio") {
      const end = 151 + (v.distance / distance) * 290,
        ms = (2000 * v.distance) / 299792.458,
        checks = Math.floor(ms / 100);
      signal.setBindings({
        lander: move(end, 110),
        trip: { attrs: { d: `M${end} 92H119M119 131H${end}l-9 -6m9 6-9 6` } },
        ...answer(
          "signal",
          (ms / 1000).toFixed(2) + " s round trip",
          (ms / 2000).toFixed(2) + " s each way, before anyone thinks or speaks",
          gold
        ),
      });
      latency.setBindings({
        ...Object.fromEntries(
          Array.from({ length: 30 }, (_, i) => [
            "tick" + i,
            { attrs: { fill: i < checks ? mint : "#203c50" } },
          ])
        ),
        ...answer(
          "latency",
          checks + " local check" + (checks === 1 ? "" : "s"),
          "Before the earliest possible reply"
        ),
      });
    } else if (id === "memory") {
      const words = [Math.abs(v.word), v.word < 0 ? 32767 + v.word : v.word];
      bits.setBindings({
        ...Object.fromEntries(
          words.flatMap((w, i) => [
            ["oct" + i, ink(w.toString(8).padStart(5, "0") + " octal", ice)],
            ...w
              .toString(2)
              .padStart(15, "0")
              .split("")
              .flatMap((digit, j) => [
                [
                  "bit" + i + "-" + j,
                  { attrs: { fill: digit === "1" ? (j === 0 ? gold : ice) : "#173449" } },
                ],
                ["digit" + i + "-" + j, ink(digit, digit === "1" ? "#0b1d2c" : white)],
              ]),
          ])
        ),
        ...answer(
          "bits",
          v.word < 0 ? "All 15 bits inverted" : "Magnitude unchanged",
          "Each group of three bits gives one octal digit"
        ),
      });
      const r = live?.agc.registers;
      registers(
        [
          ["A · result", r ? formatOctal(r.a, 6) : "—"],
          ["L · extension", r ? formatOctal(r.l, 5) : "—"],
          ["Q · return", r ? formatOctal(r.q, 6) : "—"],
          ["Z · next", r ? formatOctal(r.z, 5) : "—"],
        ],
        "2,048 writable words",
        "36,864 fixed words in rope memory",
        ice
      );
    } else if (id === "steer") {
      plane.setBindings({
        point: { attrs: { cx: x(v.angle), cy: y(v.rate) } },
        ...answer(
          "plane",
          "Angle error " + v.angle.toFixed(1) + "°",
          "The white dot is the current angle and rate",
          ice
        ),
      });
      bands.setBindings({
        ...Object.fromEntries(
          [false, true].flatMap((wideDeadband, i) => {
            const p = evaluateDapPhasePlane({
              wideDeadband,
              angleErrorDeg: v.angle,
              rateErrorDegPerSec: v.rate,
            });
            return [
              [
                "verdict" + i,
                ink(
                  p.firing ? p.verdict : "Coast",
                  p.firing > 0 ? ice : p.firing < 0 ? gold : mint
                ),
              ],
              [
                "zone" + i,
                { attrs: { x: 151 + 14 * p.lowerSwitchAtRateDeg, width: 28 * p.deadbandDeg } },
              ],
              ["marker" + i, move(151 + 14 * v.angle, 0)],
            ];
          })
        ),
        ...answer("bands", "±0.3° versus ±5°", "Wider tolerance saves jet fuel"),
      });
    } else {
      const a = evaluateAgcExecLoad({
        guidanceRadarPct: v.guidance,
        rrSlewStealPct: v.radar,
        backgroundDisplayPct: v.background,
      });
      const base = v.guidance + v.background,
        total = a.totalLoadPct,
        alarm = a.bailoutTriggered;
      if (id === "alarm") {
        const k = 504 / 145;
        load.setBindings({
          ...Object.fromEntries(
            [0, 1].flatMap((i) =>
              [v.guidance, v.background, v.radar]
                .slice(0, 2 + i)
                .map((n, j) => [
                  "load" + i + j,
                  { attrs: { x: k * [0, v.guidance, base][j], width: n * k } },
                ])
            )
          ),
          baseline: ink(base + " ms"),
          demand: ink(total + " ms", total > 100 ? red : ice),
          ...answer(
            "budget",
            Math.abs(100 - total) + (total > 100 ? " ms over budget" : " ms to spare"),
            v.guidance +
              " ms guidance + " +
              v.background +
              " ms display + " +
              v.radar +
              " ms radar",
            total > 100 ? red : mint
          ),
        });
        pool.setBindings({
          ...Object.fromEntries(
            [a.coreSetsMax, a.vacMax].flatMap((n, i) => {
              const count = i ? a.vacUsed : Math.min(n, a.coreSetsUsed),
                full = i ? a.alarmCode === "1201" : a.alarmCode === "1202";
              return [
                ["used" + i, ink(count + " / " + n + (full ? " · full" : ""), full ? red : mint)],
                ...Array.from({ length: n }, (_, j) => [
                  "slot" + i + j,
                  { attrs: { fill: j < count ? (full ? red : mint) : "#203c50" } },
                ]),
              ];
            })
          ),
          ...answer(
            "pool",
            alarm ? "Alarm " + a.alarmCode : "Jobs fit",
            alarm
              ? a.alarmCode === "1202"
                ? "No free Core Set for the next job"
                : "No free vector area"
              : "All jobs have workspace",
            alarm ? red : mint
          ),
        });
      } else {
        const after = alarm ? a.postRestartLoadPct : total;
        jobs.setBindings({
          ...Object.fromEntries(
            a.jobs.flatMap((job, i) => [
              ["priority" + i, ink(job.priorityLabel, dim)],
              [
                "job" + i,
                ink(
                  !alarm ? "Running" : job.critical ? "Protected" : "Dropped",
                  alarm && !job.critical ? gold : mint
                ),
              ],
            ])
          ),
          ...answer(
            "jobs",
            alarm ? "Alarm " + a.alarmCode + " · priority restart" : "All six jobs running",
            alarm
              ? "The autopilot keeps checking attitude every 100 ms"
              : "No work has to be dropped",
            alarm ? gold : mint
          ),
        });
        relief(
          ["Requested", total, total + "%", gold],
          ["Retained", after, after + "%", ice],
          after >= 100 ? "Still overloaded" : alarm ? total - after + "% freed" : "No restart",
          v.guidance + "% guidance + " + v.radar + "% radar",
          after >= 100 ? red : mint,
          145
        );
      }
    }
  };
}
