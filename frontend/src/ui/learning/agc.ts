import { createExperimentState, type VolvelleFigure } from "volvelle";
import { EARTH_MOON_DISTANCE_M, type ObservatorySnapshot } from "../../contracts";
import { formatOctal } from "../format";
import {
  AGC_EXEC_PRESET_1202,
  AGC_EXEC_PRESET_NOMINAL_P63,
  type AgcExecSimInput,
  AGC_EXEC_SLIDER_BOUNDS,
  DAP_PHASE_SLIDER_BOUNDS,
  evaluateAgcExecLoad,
  evaluateDapPhasePlane,
  extractLiveAgcLabParams,
} from "./agcExecLab";
import {
  answer,
  inspect,
  explain,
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
import { mountLesson, type Chapter, type Edit } from "./lesson";

function radioTime(ms: number) {
  return ms < 100 ? ms.toFixed(1) + " ms" : (ms / 1000).toFixed(2) + " s";
}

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
function workload(input: AgcExecSimInput) {
  return {
    radar: input.rrSlewStealPct,
    guidance: input.guidanceRadarPct,
    background: input.backgroundDisplayPct,
  };
}
const overload = workload(AGC_EXEC_PRESET_1202);
const chapters: Chapter<Key>[] = [
  {
    id: "crew",
    title: "Control loop",
    heading: "Which computer steers the spacecraft?",
    caption:
      "The rocket has its own computer. Eagle and Columbia each carry an Apollo Guidance Computer (AGC). Choose a flight stage, then select Measure, Decide or Act to trace one steering correction.",
    presets: { Launch: { leg: 0 }, Landing: { leg: 2 }, Return: { leg: 3 } },
    panels: ["loop", "orders"],
    controls: ["leg"],
  },
  {
    id: "radio",
    title: "Radio delay",
    heading: "Could Houston steer Eagle by radio?",
    caption:
      "Houston must hear about a turn before it can send a correction. Select Near Earth, then drag Eagle toward the Moon. Count how many steering checks fit into one radio round trip.",
    presets: {
      "Near Earth": { distance: 400 },
      Halfway: { distance: distance / 2 },
      "At Moon": { distance },
    },
    panels: ["signal", "latency"],
    controls: ["distance"],
  },
  {
    id: "memory",
    title: "Inside the AGC",
    heading: "How does the AGC store a negative number?",
    caption:
      "The AGC stores a negative number by flipping all 15 bits, including the sign. Compare +42 and −42. Select a group of bits to see how the crew reads it, or a live register to learn its job.",
    presets: { "+42": { word: 42 }, Zero: { word: 0 }, "−42": { word: -42 } },
    panels: ["bits", "registers"],
    controls: ["word"],
  },
  {
    id: "alarm",
    title: "Alarm 1202",
    heading: "How can a radar overload the computer?",
    caption:
      "A radar pulse can interrupt the computer even when the crew isn’t using that radar. Compare Radar off and Alarm 1202. Then try 1201 and select the workspace that fills up first.",
    presets: {
      "Radar off": { ...overload, radar: 0 },
      "Alarm 1202": overload,
      "Alarm 1201": { radar: 0, guidance: 80, background: 10 },
    },
    panels: ["budget", "pool"],
    controls: ["radar", "guidance"],
  },
  {
    id: "restart",
    title: "Priority restart",
    heading: "What keeps running after an alarm?",
    caption:
      "The computer can postpone a display update, but Eagle still needs steering. Select a job to see what would happen without it. Try Overload, then No margin to see when a restart stops helping.",
    presets: {
      Normal: workload(AGC_EXEC_PRESET_NOMINAL_P63),
      Overload: overload,
      "No margin": { radar: 25, guidance: 80, background: 20 },
    },
    panels: ["jobs", "relief"],
    controls: ["radar", "background"],
  },
  {
    id: "steer",
    title: "Steering jets",
    heading: "When should the autopilot fire a jet?",
    caption:
      "Drag the dot left or right to change the pointing error, up or down to change how fast Eagle turns. Inside the green band the jets stay off. Compare the same motion during powered flight and a coast.",
    presets: {
      "At rest": { angle: 1, rate: 0 },
      Coasting: { angle: 1, rate: 1.7 },
      Braking: { angle: 1, rate: 3 },
    },
    panels: ["plane", "bands"],
    controls: ["angle", "rate"],
  },
];
const concepts = {
  platform: explain(
    "How the rocket senses a turn",
    "Gyros hold the ST-124M platform in a known orientation while the rocket turns around it. Accelerometers measure how the rocket’s velocity changes.",
    "The launch computer combines the measurements with its last estimate of position and speed."
  ),
  landingSensor: explain(
    "How high is the ground?",
    "The landing radar sends beams down to the surface. Travel time reveals distance, and the frequency shift tells the crew how fast Eagle moves relative to the ground.",
    "The landing radar helps Eagle descend. The separate rendezvous radar is for finding Columbia."
  ),
  inertial: explain(
    "Keeping track without a radio",
    "The command module’s inertial instruments measure acceleration and orientation. The computer uses them to keep track of speed and where the capsule is headed.",
    "During radio blackout, those measurements still reach the onboard computer."
  ),
  lvdc: explain(
    "Why Saturn V has a computer",
    "The Launch Vehicle Digital Computer rides above the third stage. It estimates where the rocket is going and steers the engines to put the spacecraft on the intended path.",
    "Columbia’s crew can monitor the launch even though another computer is steering."
  ),
  guidanceComputer: explain(
    "What Eagle decides",
    "During braking, guidance compares Eagle’s estimated position and velocity with the state needed for landing. It calculates how hard to fire and where to point the engine.",
    "A difference in horizontal speed changes how much thrust must go toward braking instead of supporting Eagle against gravity."
  ),
  entryComputer: explain(
    "Steering after the engine is gone",
    "Columbia’s computer estimates how far the capsule will travel as drag slows it down. It can command a roll to change how much lift points up.",
    "Try the bank experiment in Reentry Corridor to see how that changes splashdown."
  ),
  gimbals: explain(
    "Steering a rocket under power",
    "A gimbal lets an engine pivot. Tilting the thrust slightly off the line through the center of mass turns the rocket.",
    "The sensors measure the resulting turn so the computer can stop it at the right time."
  ),
  departureEngine: explain(
    "A second start in Earth orbit",
    "The S-IVB stage first helps finish the climb into orbit. It restarts to raise the far end of the orbit to the Moon’s distance.",
    "The cutoff time matters. A small speed error can become a large miss after several days."
  ),
  throttle: explain(
    "One engine, two jobs",
    "Eagle tilts the descent engine’s thrust to cancel horizontal speed. As it slows, more thrust points down toward the Moon.",
    "Throttle controls thrust magnitude. Attitude controls the direction of the push."
  ),
  rollJets: explain(
    "How small jets steer a heavy capsule",
    "Pairs of jets apply a turning force to the capsule. Rolling the capsule rotates its aerodynamic lift, which changes the flight path.",
    "The jets turn Columbia. Drag does most of the slowing."
  ),
  program: explain(
    "Program · the current task",
    "The program number tells the crew which major guidance routine is active. P11 monitors ascent. P63 guides the first part of lunar descent.",
    "These green digits belong to the running flight. Changing the lesson’s stage leaves them alone."
  ),
  verb: explain(
    "Verb · what to do",
    "The crew requests an operation with a two-digit verb. For example, Verb 06 asks the computer to display decimal data.",
    "A verb is only half of a request. The noun supplies the subject."
  ),
  noun: explain(
    "Noun · which data",
    "A noun identifies a particular set of quantities. The same display command can ask for different information by changing the noun.",
    "The noun also determines what units and scale to use when reading the registers."
  ),
  display: explain(
    "Reading the three windows",
    "R1, R2 and R3 show signed digits on the crew’s display and keyboard, called the DSKY. Their meaning depends on the selected noun.",
    "The crew sees formatted data here. The next slides show the words used inside the computer."
  ),
  houston: explain(
    "What Houston can send",
    "Ground tracking can refine the spacecraft’s position and velocity. Mission Control sends updated numbers and instructions over the radio.",
    "The crew can use a new target for minutes or hours. A steadying jet has to respond in a fraction of a second."
  ),
  farSide: explain(
    "When the Moon blocks the signal",
    "A direct radio link needs a clear path to Earth. Behind the Moon, rock blocks the signal regardless of how long the crew waits.",
    "The travel times in this experiment assume an unobstructed path."
  ),
  interrupt: explain(
    "Ten steering checks each second",
    "A timer interrupt gives the digital autopilot a regular opportunity to read the attitude errors and command the jets.",
    "Only complete 100 ms intervals count here. A check does not always mean a jet fires."
  ),
  octal: explain(
    "Why the display uses groups of three",
    "Three bits can represent eight values. Read a lit bit as 4, 2 or 1 from left to right and add them. A group of 101 reads as 5.",
    "Five octal digits are enough to write all 15 data bits. The separate parity bit checks for errors."
  ),
  sign: explain(
    "Why all the bits flip",
    "One’s complement uses the pattern opposite the positive number for its negative. In a 15-bit word the two patterns add to 32,767.",
    "Flipping all zeros gives all ones. Both patterns represent zero. The slider uses positive zero."
  ),
  accumulator: explain(
    "A · accumulator",
    "Many arithmetic instructions take one input from A and leave the result there. The next instruction can use it immediately.",
    "The extra high bit in the accumulator lets the computer detect overflow."
  ),
  low: explain(
    "L · lower word",
    "One word can be too coarse for navigation. The computer can keep the less significant part of a calculation in L.",
    "A and L together can represent a result with more precision than either alone."
  ),
  returnAddress: explain(
    "Q · where to return",
    "When a routine calls another routine, the computer saves the address to come back to in Q.",
    "A routine can be reused from many places because the return address travels with each call."
  ),
  counter: explain(
    "Z · where to read next",
    "Z tracks the address of the next instruction. A branch changes that address to make a decision or repeat a calculation.",
    "Watch the live value while the flight runs. An address describes a location in memory, not a measurement."
  ),
  requested: explain(
    "A hundred milliseconds of computer time",
    "The gold bar adds the time needed by guidance, radar interruptions and background work. A demand of 105% means 105 milliseconds of work arrive every 100 milliseconds.",
    "A backlog can fill the computer’s job slots. Compare Normal with Overload to see when new jobs start arriving faster than the computer can finish them."
  ),
  retained: explain(
    "What survives the restart?",
    "The restart keeps critical guidance work and discards lower priority jobs. Radar interruptions still take processor time even while those jobs are gone.",
    "Try increasing the guidance demand. If the protected work alone fills the computer, dropping background jobs can’t clear the backlog."
  ),
  radarCost: explain(
    "Why an unused radar costs time",
    "Signals from the rendezvous radar can trigger repeated hardware counter updates. Each update borrows time the processor could have spent finishing a job.",
    "Compare the orange segment with the spare time above it. The radar does not have to be running a guidance program to matter."
  ),
  core: explain(
    "1202 · no place for the next job",
    "A Core Set is a small block of memory the Executive uses to keep track of a job. Delayed work can occupy all eight while the next job is waiting to start.",
    "Alarm 1202 means the request for another Core Set failed. A busy processor is one way the backlog can build."
  ),
  vector: explain(
    "1201 · nowhere to do the math",
    "A vector accumulator is scratch space for calculations such as position and velocity. Some jobs need one of these five areas as well as a Core Set.",
    "In the 1201 example there is still time left in the interval. The missing resource is a place to work."
  ),
  nav: explain(
    "Navigation · where are we?",
    "The navigation routine adds the latest measured changes in velocity to its running estimate, accounting for lunar gravity.",
    "Without that estimate, guidance would keep aiming from an old position."
  ),
  landingGuide: explain(
    "Guidance · where should we go?",
    "Guidance works out the thrust needed to slow Eagle and reach the landing area. It needs the new position and velocity from navigation.",
    "Restart protection brings this calculation back so the descent can continue."
  ),
  refresh: explain(
    "Why a display update can wait",
    "A monitor request repeatedly formats fresh numbers for the crew. Dropping that job frees time without erasing the underlying navigation estimate.",
    "A stale display is a problem for the crew, but Eagle can keep steering while the computer catches up."
  ),
  downlink: explain(
    "What Houston misses",
    "The downlink job prepares measurements for the ground. Skipping a report creates a gap in Houston’s view of the flight.",
    "Onboard guidance can still use the measurements that would have gone into that report."
  ),
  brake: explain(
    "Why fire against a turn?",
    "A jet changes the rate of rotation. Even if Eagle is pointing a little short of the target, it may already be turning fast enough to overshoot.",
    "Try Braking. The controller can ask for a negative pulse while the pointing error is still positive."
  ),
  deadband: explain(
    "A little drift saves fuel",
    "Inside the coast band a jet pulse would cost propellant for little improvement. The band shifts with rate because the spacecraft will keep turning.",
    "The powered-flight band is narrow to keep engine thrust pointed correctly. In free flight the crew can tolerate more drift."
  ),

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
      "The Executive needs a Core Set to track each job. Some calculations also need a vector accumulator (VAC). If a job cannot get a Core Set, the computer signals 1202. No free VAC means 1201. Compare the two alarm examples to see which pool runs out.",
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
    ...workload(exec),
    angle: dap.angleErrorDeg,
    rate: dap.rateErrorDegPerSec,
  };
}
export function mountAgc(container: HTMLElement, onChapter: (id: string) => void) {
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
        radar: { kind: "follow", fallback: overload.radar },
        guidance: { kind: "follow", fallback: overload.guidance },
        background: { kind: "follow", fallback: overload.background },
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

function setup(f: VolvelleFigure, edit: Edit<Key>) {
  const loopTopics = [
    ["platform", "lvdc", "gimbals"],
    ["platform", "lvdc", "departureEngine"],
    ["landingSensor", "guidanceComputer", "throttle"],
    ["inertial", "entryComputer", "rollJets"],
  ];
  const loop = panel(
    f,
    "loop",
    "From measurement to motion",
    "Select a block",
    `
 <path d="M105 100H455V196H105V100" fill="none" stroke="${ice}" stroke-width="2" stroke-dasharray="5 5"/>
 <path d="M184 93l12 7-12 7M364 93l12 7-12 7M98 170l7-12 7 12" fill="${ice}"/>
 ${["Measure", "Decide", "Act"]
   .map(
     (
       k,
       i
     ) => `<g id="task${i}" data-concept="${loopTopics[0][i]}" transform="translate(${102 + i * 178} 0)">
 ${text(0, 34, k, [ice, mint, gold][i], 18, "middle")}
 <rect x="-77" y="52" width="154" height="99" rx="6" fill="#102c40" stroke="${[ice, mint, gold][i]}"/>
 ${field("node" + i, 0, 133, 16, "middle", 600)}</g>`
   )
   .join("")}
 <g pointer-events="none" transform="translate(102 84)" stroke="${ice}" fill="none" stroke-width="2">
 <circle r="20"/><ellipse rx="9" ry="20" transform="rotate(-35)"/><ellipse rx="20" ry="8" transform="rotate(-35)"/></g>
 <g pointer-events="none" transform="translate(280 84)" stroke="${mint}" fill="none" stroke-width="2"><rect x="-20" y="-17" width="40" height="34"/><rect x="-12" y="-9" width="24" height="18"/>${repeat(5, (i) => `<path d="M-27 ${i * 7 - 14}h7m40 0h7"/>`)}</g>
 <g pointer-events="none" transform="translate(458 80) rotate(-20)"><path d="M-6 -14H6L16 10H-16Z" fill="${white}"/><path d="M-12 13H12L0 35Z" fill="${gold}"/></g>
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
 ${["Program", "Verb", "Noun"].map((label, i) => inspect(["program", "verb", "noun"][i], label, text(79 + i * 97, 73, label, dim, 14, "middle") + field("key" + i, 79 + i * 97, 105, 23, "middle", 600))).join("")}
 <path d="M45 117H305" stroke="${line}"/>
 <g data-concept="display">${repeat(3, (i) => text(61, 143 + i * 28, "R" + (i + 1), dim) + field("reg" + i, 284, 143 + i * 28, 21, "end", 600))}</g>
 ${result("orders", 175)}`,
    350
  );
  const signal = panel(
    f,
    "signal",
    "Earth to Eagle",
    "Light time only",
    `
 <g data-concept="houston" aria-label="Houston" transform="translate(65 111)">${earth}</g>
 <g data-concept="farSide" aria-label="Far side of the Moon" transform="translate(495 111)">${moon}</g>
 ${text(65, 191, "Earth", ice, 16, "middle")}${text(495, 191, "Moon", dim, 16, "middle")}
 <path id="trip" fill="none" stroke="${gold}" stroke-width="2" stroke-dasharray="6 4"/>
 <path d="M134 85l-14 7 14 7" fill="${gold}"/>
 <g id="lander">${eagle}</g>
 ${text(280, 45, "Flight data to Houston", gold, 16, "middle")}
 ${text(280, 189, "Reply to Eagle", gold, 16, "middle")}
 ${result("signal")}`
  );
  const radioHandle = signal.pointHandle({
    label: "Move Eagle along the radio path",
    x: 441,
    y: 111,
    lockY: true,
    xDomain: [151, 441],
    xStep: 1,
    onChange: ({ x }) => edit({ distance: 100 * Math.round(((x - 151) * distance) / 29000) }),
  });
  const latency = panel(
    f,
    "latency",
    "Onboard control",
    "100 ms per check",
    `
 ${text(24, 33, "Time to react")}${link("radio")}
 <g data-concept="interrupt" aria-label="Onboard timer checks">${repeat(30, (i) => `<rect id="tick${i}" x="${30 + (i % 10) * 30}" y="${67 + Math.floor(i / 10) * 42}" width="21" height="29" rx="3"/>`)}</g>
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
     (
       label,
       i
     ) => `<g data-concept="${i ? "sign" : "octal"}" transform="translate(23 ${35 + i * 104})">${text(0, 0, label, dim)}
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
  const registers = readings(
    f,
    "registers",
    "Inside the AGC",
    "Live · octal",
    "Registers",
    "word",
    ["accumulator", "low", "returnAddress", "counter"]
  );
  const load = panel(
    f,
    "budget",
    "Processor time",
    "Estimated per 100 ms",
    `
 ${inspect("landingGuide", "Guidance", text(28, 36, "Guidance", ice))}${inspect("refresh", "Display", text(176, 36, "Display", mint))}${inspect("radarCost", "Radar overhead", text(327, 36, "Radar overhead", gold))}
 ${text(28, 80, "Without radar overhead", dim)}${field("baseline", 532, 80, 17, "end", 600)}
 ${text(28, 161, "With radar overhead", dim)}${field("demand", 532, 161, 17, "end", 600)}
 ${repeat(2, (i) => `<g transform="translate(28 ${93 + 81 * i})"><rect width="504" height="24" rx="3" fill="#203c50"/>${repeat(i + 2, (j) => `<rect data-concept="${["landingGuide", "refresh", "radarCost"][j]}" aria-label="${["Guidance", "Display", "Radar"][j]}" id="load${i}${j}" height="24" fill="${[ice, mint, gold][j]}"/>`)}</g>`)}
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
     ) => `<g data-concept="${i ? "vector" : "core"}" transform="translate(24 ${76 + i * 86})"><rect y="-23" width="302" height="65" fill="transparent"/>${text(0, 0, i ? "Vector areas" : "Core Sets")}${field("used" + i, 302, 0, 16, "end", 600)}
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
    "Select any job",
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
     (
       name,
       i
     ) => `<g data-concept="${["interrupt", "nav", "landingGuide", "landingSensor", "refresh", "downlink"][i]}" transform="translate(26 ${32 + i * 35})">
 <rect y="-22" width="508" height="34" fill="transparent"/>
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
    "restart",
    ["requested", "retained"]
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
 <polygon data-concept="deadband" aria-label="Coast band" points="${band}" fill="#287064" stroke="${mint}" stroke-width="1.6"/>
 ${inspect("brake", "Negative jet", text(158, 75, "− jet", gold, 20, "middle"))}${inspect("brake", "Positive jet", text(401, 161, "+ jet", ice, 20, "middle"))}

 ${result("plane")}`
  );
  const steering = plane.pointHandle({
    label: "Pointing error and turn rate",
    x: x(1),
    y: y(0),
    xDomain: [x(-10), x(10)],
    yDomain: [y(4), y(-4)],
    xStep: 2.1,
    yStep: 2.1,
    onChange: (pt) =>
      edit({
        angle: Math.round((pt.x - x(0)) / 2.1) / 10,
        rate: Math.round((y(0) - pt.y) / 2.1) / 10,
      }),
  });
  const bands = panel(
    f,
    "bands",
    "Same angle and rate",
    "Coast in green",
    `
 ${text(24, 33, "Jet command")}${link("plane")}
 ${["Powered", "Free flight"]
   .map(
     (
       name,
       i
     ) => `<g data-concept="${i ? "deadband" : "brake"}" transform="translate(24 ${77 + i * 84})">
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
        ...Object.fromEntries(
          loopTopics[v.leg].map((concept, i) => [
            "task" + i,
            { attrs: { "data-concept": concept } },
          ])
        ),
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
      radioHandle.update({ x: end });
      signal.setBindings({
        lander: move(end, 110),
        trip: { attrs: { d: `M${end} 92H119M119 131H${end}l-9 -6m9 6-9 6` } },
        ...answer(
          "signal",
          radioTime(ms) + " round trip",
          radioTime(ms / 2) + " each way, before anyone thinks or speaks",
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
      steering.update({ x: x(v.angle), y: y(v.rate) });
      const command = evaluateDapPhasePlane({
        angleErrorDeg: v.angle,
        rateErrorDegPerSec: v.rate,
        wideDeadband: false,
      });
      plane.setBindings({
        ...answer(
          "plane",
          command.firing === 0
            ? "Coast without firing"
            : command.firing * v.rate < 0
              ? "Brake the turn"
              : command.firing > 0
                ? "Pulse the positive jet"
                : "Pulse the negative jet",
          "Angle " + v.angle.toFixed(1) + "° · rate " + v.rate.toFixed(1) + "°/s",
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
