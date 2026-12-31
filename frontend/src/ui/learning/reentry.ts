import { createExperimentState, type VolvelleFigure } from "volvelle";
import { CM_REENTRY_SPEC as cm, DEG_TO_RAD, type ObservatorySnapshot } from "../../contracts";
import {
  APOLLO11_NOMINAL_BANK_DEG,
  APOLLO11_NOMINAL_SPEED_KMS,
  LEO_ENTRY_SPEED_KMS,
  REENTRY_LAB_BOUNDS as bounds,
  STEEP_GLOAD_LIMIT_G,
  computeReentryCorridorLab,
  extractLiveReentryLabParams,
  type ReentryCorridorResult,
  type ReentryTrajectoryPoint,
} from "./reentryCorridorLab";
import {
  answer,
  explain,
  capsule,
  serviceModule,
  comparison,
  dim,
  earth,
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
} from "./art";
import { mountLesson, type Chapter, type Edit } from "./lesson";

const steps = [
  ["Depart the Moon", "Fire the service engine", "The burn puts Columbia on a path back to Earth."],
  ["Coast home", "Trim the approach", "A small correction here changes the angle at entry."],
  ["Separate", "Discard the service module", "The command module now has its heat shield exposed."],
  ["Enter", "Turn the heat shield forward", "Air begins to slow the capsule at about 122 km."],
];
// The two plots share one inspection position as a percentage of downrange.
const controls = {
  cursor: { label: "Through the flight path", min: 0, max: 100, step: 0.1, unit: "%" },
  step: { label: "Return flight", min: 0, max: 3, step: 1, format: (i: number) => steps[i][0] },
  gamma: {
    label: "Entry angle below horizontal",
    min: bounds.gammaMinDeg,
    max: bounds.gammaMaxDeg,
    step: bounds.gammaStepDeg,
    unit: "°",
  },
  bank: {
    label: "Bank angle",
    min: bounds.bankMinDeg,
    max: bounds.bankMaxDeg,
    step: bounds.bankStepDeg,
    unit: "°",
  },
  speed: {
    label: "Speed at entry",
    min: bounds.speedMinKms,
    max: bounds.speedMaxKms,
    step: bounds.speedStepKms,
    unit: "km/s",
  },
  altitude: {
    label: "Height above the Pacific",
    min: 0,
    max: 10000,
    step: 1,
    format: (v: number) => v.toLocaleString("en-US") + " m",
  },
};
type Key = keyof typeof controls;
const nominalEntry = {
  gamma: cm.targetEntryGammaDeg,
  bank: APOLLO11_NOMINAL_BANK_DEG,
  speed: APOLLO11_NOMINAL_SPEED_KMS,
};
const lowOrbit = { ...nominalEntry, speed: LEO_ENTRY_SPEED_KMS };
const steepEntry = { ...nominalEntry, gamma: -9 };
const chapters: Chapter<Key>[] = [
  {
    id: "return",
    title: "Coming home",
    heading: "What protects the crew on the way in?",
    caption:
      "Columbia needs the service module’s engine to leave the Moon. It needs the heat shield hidden underneath to come home. Select the Moon, either part of Columbia or Earth to step through the handoff.",
    presets: { Depart: { step: 0 }, Separate: { step: 2 }, Enter: { step: 3 } },
    panels: ["home", "shield"],
    controls: ["step"],
  },
  {
    id: "corridor",
    title: "Entry angle",
    heading: "How steep is too steep?",
    caption:
      "Too shallow and Columbia can climb back out. Too steep and it slows violently in dense air. Try each entry, then drag the dot along the solid path to read the speed and load at that point.",
    presets: {
      Shallow: { ...nominalEntry, gamma: -4.5 },
      "On target": nominalEntry,
      Steep: steepEntry,
    },
    panels: ["path", "loads"],
    controls: ["gamma", "cursor"],
  },
  {
    id: "energy",
    title: "Heat shield",
    heading: "Why is a Moon return so much hotter?",
    caption:
      "Going 41% faster nearly doubles the energy that the air must absorb. Compare Low orbit and Moon return, then select each heat shield. Why does the peak heating rate change even more than the energy?",
    presets: {
      "Low orbit": lowOrbit,
      "In between": { ...nominalEntry, speed: 9.4 },
      "Moon return": nominalEntry,
    },
    panels: ["heat", "energy"],
    controls: ["speed"],
  },
  {
    id: "bank",
    title: "Steering with lift",
    heading: "Can rolling the capsule move splashdown?",
    caption:
      "Drag the lift arrow from up to down. Upward lift keeps Columbia in thin air longer. Downward lift sends it into denser air sooner. Select the gold dot inside the capsule to see where lift comes from.",
    presets: { "Lift up": { bank: 0 }, Sideways: { bank: 90 }, "Lift down": { bank: 180 } },
    panels: ["roll", "range"],
    controls: ["bank", "gamma"],
  },
  {
    id: "blackout",
    title: "Radio blackout",
    heading: "When does Houston lose the signal?",
    caption:
      "Hot gas around Columbia can block the radio. Drag the dot along the curve. Watch the link drop on orange stretches and return as heating falls. Change the entry angle to see how long the crew flies alone.",
    presets: {
      "Low orbit": lowOrbit,
      "Moon return": nominalEntry,
      Steep: steepEntry,
    },
    panels: ["plasma", "radio"],
    controls: ["speed", "gamma"],
  },
  {
    id: "chutes",
    title: "Splashdown",
    heading: "Why open two sets of parachutes?",
    caption:
      "Drag the altitude marker down toward the Pacific. Small drogues steady the capsule before the much larger mains open. Select a canopy or an altitude mark to see why the sequence matters.",
    presets: { Drogues: { altitude: 6000 }, Mains: { altitude: 2500 }, Splash: { altitude: 0 } },
    panels: ["descent", "landing"],
    controls: ["altitude"],
  },
];
const concepts = {
  depart: explain(
    "How Columbia leaves lunar orbit",
    "The engine fires in the direction of travel. The extra speed opens the orbit into a departure path that leads back to Earth.",
    "The crew still needs the service module for the burn, electrical power and life support."
  ),
  service: explain(
    "Why discard a working engine?",
    "The service module carries the main engine and supplies the crew during the coast. It attaches to the broad base of the command module, covering the heat shield.",
    "After the last course correction, the crew separates the two modules and turns the shield forward."
  ),
  cabin: explain(
    "Where the astronauts ride",
    "All three astronauts return inside the command module. It carries batteries, a guidance computer, small steering jets and parachutes of its own.",
    "After separation, the capsule can rotate but can no longer make a large correction with the service engine."
  ),
  air: explain(
    "The edge of the atmosphere",
    "The entry calculation starts about 122 km above Earth. Air is very thin there, yet at nearly 11 km/s Columbia can travel the length of a city in a second.",
    "The important choice is how fast the path takes the crew into denser air."
  ),
  entry: explain(
    "Where the angle is measured",
    "The flight-path angle is measured from the local horizontal. A more negative angle means a faster descent at the same speed.",
    "Changing the angle changes the vertical part of the velocity. The crew feels the greatest load later, once the air thickens.",
    "v_{vertical}=v\\sin\\gamma"
  ),
  escape: explain(
    "A skip out of the atmosphere",
    "At a shallow angle Columbia can still be moving very fast as its path bends back upward. It leaves dense air before drag has removed enough energy.",
    "A small climb followed by another descent can be part of a normal entry. Follow the path all the way to its end."
  ),
  overload: explain(
    "Why a steep dive hurts",
    "Columbia reaches dense air while it is still moving fast. It must lose much of its speed in a short time, so deceleration rises sharply.",
    "The model flags a peak above 12 g even if the trajectory ends in the ocean."
  ),
  capture: explain(
    "Slowing enough to stay",
    "Drag has taken enough energy out of the flight for the capsule to descend. A shallow upward arc can spread the slowing over more distance.",
    "Capture alone does not tell the crew how close they will land to the recovery ship. Try changing bank on the steering slide."
  ),
  altitude: explain(
    "Where the air starts to bite",
    "Density rises rapidly as altitude falls. Columbia can initially cover hundreds of kilometers with little slowing, then lose speed very quickly.",
    "Slide along the curve and compare the speed at the same altitude on the way down and on the way back up."
  ),
  speedAt: explain(
    "Why speed keeps falling on the climb",
    "As the capsule rises a little during entry, drag still acts against its motion. Climbing also trades kinetic energy for height.",
    "Watch speed decrease even on parts of the curve where altitude increases."
  ),
  force: explain(
    "What one g means",
    "One g is the acceleration of gravity near Earth’s surface. A reading of five g means a seat must push on its occupant with roughly five times their usual weight.",
    "The reading here is the aerodynamic load at the dot. The crew can feel very little at first despite moving extremely fast."
  ),
  maximum: explain(
    "The hardest instant of the trip",
    "Peak load is the largest acceleration anywhere along this run. It stays fixed as you inspect the path because dragging the dot only changes the sample.",
    "Compare the shallow and steep runs. A short stop can produce a high peak even if both start at the same speed."
  ),
  leo: explain(
    "Coming home from Earth orbit",
    "A capsule starting at 7.8 km/s has about 30 megajoules of kinetic energy per kilogram. The atmosphere absorbs most of that energy as the spacecraft slows.",
    "Select Low orbit to give the two capsules identical conditions. Both heating and energy ratios should equal one."
  ),
  lunar: explain(
    "Why the Moon return is faster",
    "Falling toward Earth from lunar distance gives Columbia a higher speed at entry. Each kilogram carries about 60 megajoules at 11 km/s.",
    "At equal density, convective heating rises roughly as speed cubed. The two flights can also reach peak heating in different densities."
  ),
  ablation: explain(
    "AVCOAT · spend material to keep cool",
    "The outer material heats, chars and releases gas. Chemical changes absorb energy, and the escaping material carries some of that energy away.",
    "The colored layer illustrates peak heat flow. Its size represents neither remaining shield thickness nor cabin temperature."
  ),
  offset: explain(
    "The capsule’s off-center mass",
    "The gold dot marks the center of mass, offset from the centerline. Aerodynamic forces turn the blunt capsule until it settles at an angle to the airflow.",
    "That angle gives the capsule lift. Rolling it turns the lift without changing the basic shape of the spacecraft."
  ),
  vertical: explain(
    "What is left of the lift?",
    "Rolling rotates the lift vector. At 90° the lift is still there, but none points up. Past 90° part of the lift acts downward.",
    "Drag always slows the capsule. Changing the vertical lift changes how long the crew spends in thinner air."
  ),
  target: explain(
    "Where the recovery ship waits",
    "The target bar uses the distance a nominal return travels from entry to the ocean. It stays fixed when you change the bank angle.",
    "With the entry conditions held steady, try to bring the gold bar level with the target by rolling Columbia."
  ),
  range: explain(
    "Distance along Earth’s surface",
    "Downrange measures the distance traveled over Earth’s surface since entry. The target is the distance reached in this model by a nominal return.",
    "If the capsule skips out, the bar stops at atmospheric exit. It does not predict a splashdown site."
  ),
  ionized: explain(
    "Why the link drops",
    "At high speeds the shock layer gets hot enough to separate electrons from atoms. The resulting plasma can interfere with a radio signal.",
    "The orange segment uses a heating threshold as a proxy. Watch the model’s radio change as the dot crosses it."
  ),
  peakHeat: explain(
    "When heating reaches its peak",
    "At first, increasing density makes the heating rate rise. Later the capsule loses enough speed for the rate to drop even as the air gets thicker.",
    "The hottest part of the shield can lag behind the peak in heat flow. It takes time for a material to warm up."
  ),
  threshold: explain(
    "The model’s radio threshold",
    "The experiment counts every second at or above 15 W/cm² as a lost link. The dashed line marks that threshold.",
    "A lifting entry can move in and out of the hot layer. The total includes every interval, even when there is a gap between them."
  ),
  onboard: explain(
    "Who flies during blackout?",
    "Houston cannot supply fresh instructions during a radio outage. The guidance computer continues to read inertial measurements and command the roll jets.",
    "The live radio line follows your mission. Moving the plot dot only samples the experiment."
  ),
  freefall: explain(
    "Before parachute deployment",
    "The capsule has slowed dramatically but is still descending too fast for the large parachutes. Opening them now would load the lines too suddenly.",
    "The crew needs the capsule steady and the speed low before the main canopies take the load."
  ),
  drogues: explain(
    "Two small canopies first",
    "The drogues stabilize the capsule and slow its tumble. With less area than the mains, they can be opened at a higher speed.",
    "At about 7,315 m the job is stability. It is still too soon to put the whole load on the mains."
  ),
  mains: explain(
    "Three mains carry the weight",
    "The drogues give way to three large parachutes. Their canopies open in stages, so the force on the suspension lines builds gradually.",
    "The mains present far more area to the air. This allows a much lower descent speed before water contact."
  ),
  deployment: explain(
    "Which parachutes are open?",
    "This row follows the flight in progress. It shows when the actual simulation releases the drogues and opens the mains.",
    "Move the altitude marker to rehearse the sequence. The live deployment reading stays tied to Columbia."
  ),
  splash: explain(
    "Once Columbia is in the water",
    "The crew releases the main parachutes after splashdown so wind cannot pull the capsule across the ocean. Recovery forces then reach the crew.",
    "The altitude experiment shows the sequence. When the live mission reaches the Pacific, the recovery panel reports the actual contact speed."
  ),

  shield: {
    title: "Heat shield first",
    summary:
      "The command module’s broad, blunt base pushes a shock wave ahead of the spacecraft. Much of the energy goes into the air. The AVCOAT shield chars and loses material, carrying heat away from the cabin.",
    keyTakeaway:
      "The service module covers this base until the crew discards it. Small jets on the capsule can still control its attitude.",
  },
  corridor: {
    title: "The entry corridor",
    summary:
      "The reference angles are −5.3° to −7.7°, a span of 2.4°. The useful range changes with speed and bank. The plot integrates drag, lift and Earth’s gravity starting at 121.92 km.",
    keyTakeaway:
      "The teaching model flags a skip back out of the atmosphere or a peak above 12 g. Constant bank is a simplification. Actual guidance can change it during entry.",
  },
  heat: {
    title: "Energy and heating rate",
    summary:
      "Kinetic energy per kilogram rises with the square of speed. At the same air density and nose radius, the Sutton–Graves estimate for the heating rate rises with the cube of speed.",
    formula: "E/m=v^2/2,\\qquad \\dot q \\propto \\sqrt{\\rho/R_n}\\,v^3",
    keyTakeaway:
      "The two trajectories meet different densities at their heating peaks, so the peaks need not follow a simple cube ratio.",
  },
  roll: {
    title: "Flying without wings",
    summary:
      "An offset center of mass makes the capsule trim at about 22°. That produces lift roughly 30% as strong as drag in hypersonic flight. Roll jets turn the lift vector.",
    formula: "L_{vertical} = L\\cos(\\phi)",
    keyTakeaway:
      "At 90° all lift is sideways. The planar model keeps only vertical lift and compares downrange with a nominal return. It cannot predict crossrange.",
  },
  plasma: {
    title: "Estimating radio loss",
    summary:
      "Electrons in the hot shock layer can block S-band radio. The lesson uses heating above 15 W/cm² as a proxy for blackout. It adds up the time spent above that threshold, including separate intervals.",
    keyTakeaway:
      "A real link also depends on plasma density, frequency and antenna orientation. The onboard computer can guide the capsule through a loss of contact.",
  },
  chutes: {
    title: "Taking the load in stages",
    summary:
      "At about 24,000 ft two drogue parachutes stabilize the capsule. At 10,000 ft they give way to the main parachutes. The mains open in stages to limit the shock on the lines and crew.",
    keyTakeaway:
      "The diagram shows deployment milestones on a normal descent. Live flight models gradual inflation and water contact separately.",
  },
};
function entryConditions({ gamma, bank, speed }: typeof nominalEntry) {
  return { entryGammaDeg: gamma, bankAngleDeg: bank, entrySpeedKms: speed };
}
function returnStep(s: ObservatorySnapshot) {
  if (s.phase === "TEI_BURN" || s.phase === "LM_JETTISON") return 0;
  if (s.phase === "SM_JETTISON") return 2;
  return s.reentry?.smJettisoned ? 3 : 1;
}
export function mountReentry(container: HTMLElement, onChapter: (id: string) => void) {
  return mountLesson<Key, ObservatorySnapshot>(container, onChapter, {
    id: "apollo-return",
    controls,
    chapters,
    liveReadouts: ["blackout", "chutes"],
    concepts,
    setup,
    store: createExperimentState<Record<Key, number>>(
      {
        cursor: { kind: "local", initial: 32 },
        step: { kind: "follow", fallback: 2 },
        gamma: { kind: "follow", fallback: nominalEntry.gamma },
        bank: { kind: "follow", fallback: nominalEntry.bank },
        speed: { kind: "follow", fallback: nominalEntry.speed },
        altitude: { kind: "follow", fallback: 2500 },
      },
      { defaultFollowLive: false }
    ),
    liveValues(s) {
      if (!s.reentry) return undefined;
      const p = extractLiveReentryLabParams(s);
      return {
        step: returnStep(s),
        gamma: p.entryGammaDeg,
        speed: p.entrySpeedKms,
        bank: p.bankAngleDeg,
        altitude: Math.max(0, Math.min(10000, Math.round(s.reentry.earthAltitudeM))),
      };
    },
    flightChapter(s) {
      switch (s.phase) {
        case "ENTRY_INTERFACE":
          return "corridor";
        case "ENTRY_PLASMA":
          return s.reentry?.commBlackout ? "blackout" : "bank";
        case "DROGUE_DEPLOY":
        case "MAIN_CHUTES":
        case "SPLASHDOWN":
          return "chutes";
        default:
          return "return";
      }
    },
  });
}

function profile(f: VolvelleFigure, altitude: boolean, edit: Edit<Key>) {
  const plot = f.cartesianPlot({
    id: altitude ? "path" : "plasma",
    title: altitude ? "Flight through the atmosphere" : "Heating along the path",
    scaleBadge: {
      mode: "measured",
      label: altitude ? "Dashed · nominal return" : "Orange · radio loss",
    },
    xLabel: "Downrange (km)",
    yLabel: altitude ? "Altitude (km)" : "Heating (W/cm²)",
    viewBox: [0, 0, 560, 300],
    margin: { top: 20, left: 68, right: 34, bottom: 51 },
    xDomain: [0, 5000],
    yDomain: [0, 140],
  });
  plot.grid({ xTicks: 5, yTicks: 5 });
  plot.axis({ orientation: "x", ticks: 5 });
  plot.axis({ orientation: "y", ticks: 5 });
  const x = (d: ReentryTrajectoryPoint) => d.rangeKm;
  const y = (d: ReentryTrajectoryPoint) => (altitude ? d.altitudeKm : d.heatFluxWcm2);
  const ref = altitude ? computeReentryCorridorLab(entryConditions(nominalEntry)) : undefined;
  if (ref)
    plot.line({
      x,
      y,
      data: ref.trajectory,
      tone: "reference",
      strokeWidth: 4,
      strokeStyle: "dashed",
    });
  const track = plot.line<ReentryTrajectoryPoint>({
    x,
    y,
    data: [],
    tone: "accent",
    strokeWidth: 2.5,
  });
  const loss = altitude
    ? undefined
    : plot.line<ReentryTrajectoryPoint>({
        x,
        y,
        data: [],
        defined: (d) => d.inBlackout,
        tone: "warning",
        strokeWidth: 4,
      });
  const endpoint = plot.point({
    x: 0,
    y: 0,
    radius: 5,
    tone: "nominal",
    conceptId: altitude ? "capture" : "peakHeat",
    id: altitude ? "arrivalPoint" : "peakPoint",
  });
  if (altitude)
    plot.point({
      x: 0,
      y: cm.entryInterfaceAltM / 1000,
      conceptId: "entry",
      radius: 5,
      tone: "reference",
    });
  else
    plot.rule({
      orientation: "horizontal",
      value: cm.blackoutHeatFluxThresholdWcm2,
      tone: "reference",
      dashed: true,
    });
  const guide = plot.rule({ orientation: "vertical", value: 0, dashed: true, tone: "accent" });
  let range = 1;
  const probe = plot.pointHandle({
    label: altitude ? "Sample the entry path" : "Sample the radio link",
    x: 0,
    y: 0,
    lockY: true,
    onChange: (pt) => edit({ cursor: Math.min(100, Math.round((1000 * pt.x) / range) / 10) }),
  });
  return (run: ReentryCorridorResult, percent: number) => {
    const data = run.trajectory;
    range = run.downrangeKm;
    const peak = data.reduce((a, b) => (y(a) > y(b) ? a : b));
    const end = altitude ? data[data.length - 1] : peak;
    plot.update({
      xDomain: [0, Math.max(run.downrangeKm, ref?.downrangeKm ?? 0) * 1.04],
      yDomain: [0, Math.max(altitude ? 140 : 20, y(peak) * 1.1)],
    });
    track.setData(data);
    loss?.setData(blackoutSegments(data));
    endpoint.update({
      x: end.rangeKm,
      y: y(end),
      tone: altitude ? "nominal" : "warning",
      conceptId: !altitude
        ? "peakHeat"
        : run.verdict === "SKIP_OUT"
          ? "escape"
          : run.verdict === "STEEP_G_OVERLOAD"
            ? "overload"
            : "capture",
    });
    const point = sampleEntry(run, percent);
    guide.update({ value: point.rangeKm });
    probe.update({ x: point.rangeKm, y: y(point), xDomain: [0, range], xStep: range / 1000 });
    return point;
  };
}

// Put the orange line’s endpoints at the same threshold the moving probe uses.
function blackoutSegments(points: readonly ReentryTrajectoryPoint[]) {
  const result: ReentryTrajectoryPoint[] = [];
  const threshold = cm.blackoutHeatFluxThresholdWcm2;
  for (const b of points) {
    const a = result.at(-1);
    if (a && a.inBlackout !== b.inBlackout) {
      const t = (threshold - a.heatFluxWcm2) / (b.heatFluxWcm2 - a.heatFluxWcm2);
      result.push({
        ...a,
        rangeKm: a.rangeKm + t * (b.rangeKm - a.rangeKm),
        heatFluxWcm2: threshold,
        inBlackout: true,
      });
    }
    result.push(b);
  }
  return result;
}

// Interpolate on the same segments Volvelle draws. Reentry slows sharply,
// so equal intervals in the model's sample array are not equal distances.
function sampleEntry(run: ReentryCorridorResult, percent: number): ReentryTrajectoryPoint {
  const points = run.trajectory;
  const km = (run.downrangeKm * percent) / 100;
  const i = points.findIndex((p) => p.rangeKm >= km);
  if (i <= 0) return points[i === 0 ? 0 : points.length - 1];
  const a = points[i - 1],
    b = points[i];
  const t = (km - a.rangeKm) / (b.rangeKm - a.rangeKm);
  const blend = (x: number, y: number) => x + (y - x) * t;
  const heatFluxWcm2 = blend(a.heatFluxWcm2, b.heatFluxWcm2);
  return {
    rangeKm: km,
    altitudeKm: blend(a.altitudeKm, b.altitudeKm),
    speedKms: blend(a.speedKms, b.speedKms),
    gLoad: blend(a.gLoad, b.gLoad),
    heatFluxWcm2,
    inBlackout: heatFluxWcm2 >= cm.blackoutHeatFluxThresholdWcm2,
  };
}

function canopies(count: number, r: number) {
  return repeat(count, (i) => {
    const x = (i - (count - 1) / 2) * (2 * r + 5);
    return `<g transform="translate(${x} 0)">
 <path d="M${-r} 0L${-x} 102L${r} 0M0 0L${-x} 102" stroke="${dim}" stroke-width="1.2" fill="none"/>
 <path d="M${-r} 0A${r} ${r} 0 0 1 ${r} 0Z" fill="#f7f3de"/>
 <path d="M${-r * 0.63} 0 Q${-r * 0.56} ${-r} 0 ${-r} Q${r * 0.56} ${-r} ${r * 0.63} 0Z" fill="#ec7044"/>
 <path d="M0 ${-r}V0" stroke="#fff1cf" stroke-width="5"/></g>`;
  });
}
function setup(f: VolvelleFigure, edit: Edit<Key>) {
  const home = panel(
    f,
    "home",
    "The last leg",
    "Sequence of events",
    `
 <g data-concept="depart" aria-label="Leave lunar orbit" transform="translate(67 143) scale(.8)">${moon}</g>
 <g data-concept="air" aria-label="Enter Earth’s atmosphere" transform="translate(485 131) scale(1.18)">${earth}</g>
 <path d="M66 80C163 7 389 42 426 131" fill="none" stroke="${ice}" stroke-dasharray="6 4" stroke-width="2"/>
 ${text(67, 214, "Moon", dim, 16, "middle")}${text(485, 214, "Earth", ice, 16, "middle")}
 <g id="service" data-concept="service" aria-label="Release the service module">${serviceModule}</g>
 <g id="command" data-concept="cabin" aria-label="Command module during coast">${capsule}</g>
 ${field("returnStage", 277, 175, 20, "middle", 600)}${result("home")}`,
    560,
    (concept) => edit({ step: ["depart", "cabin", "service", "air"].indexOf(concept) })
  );
  const shield = panel(
    f,
    "shield",
    "Columbia",
    "Command module",
    `
 ${text(24, 33, "Broad base first")}${link("shield")}
 <g data-concept="cabin" id="crewCabin" aria-label="The crew cabin" transform="translate(175 123) scale(3.2)">${capsule}</g>
 <g id="cover" data-concept="service" aria-label="Service module"><path d="M116 159H234V213H116Z" fill="#708ca9"/><path d="M129 159H152V213H129Z" fill="#cadbea"/><path d="M116 191H234" stroke="#152d44"/></g>
 <g id="shock" data-concept="ablation" aria-label="Heat shield"><path d="M78 99Q93 200 175 207Q257 200 272 99Q243 179 175 178Q107 179 78 99" fill="#fb8839"/>
 <path d="M89 126Q175 295 261 126Q175 253 89 126Z" fill="${gold}"/></g>
 ${result("shield", 175)}`,
    350
  );
  const path = profile(f, true, edit),
    plasma = profile(f, false, edit);
  const loads = readings(
    f,
    "loads",
    "What the crew feels",
    "Drag along the path",
    "At the dot",
    "corridor",
    ["altitude", "speedAt", "force", "maximum"]
  );
  const heat = panel(
    f,
    "heat",
    "Peak heating rate",
    "Same angle and bank",
    `
 ${["Low Earth orbit", "Your return"]
   .map(
     (
       label,
       i
     ) => `<g data-concept="${i ? "lunar" : "leo"}" transform="translate(${143 + 272 * i} 0)">
 ${text(0, 29, label, i ? gold : ice, 18, "middle")}${field("speed" + i, 0, 55, 16, "middle")}
 <g transform="translate(0 108) scale(2.05)">${capsule}</g>
 <path id="glow${i}" fill="${i ? gold : ice}"/>${field("peak" + i, 0, 214, 19, "middle", 600)}</g>`
   )
   .join("")}
 ${result("heat")}`
  );
  const energy = comparison(
    f,
    "energy",
    "Energy to lose",
    "Per kilogram",
    "Kinetic energy",
    "heat",
    ["leo", "lunar"]
  );
  const roll = panel(
    f,
    "roll",
    "Roll the lift vector",
    "Looking along the flight path",
    `
 <g transform="translate(154 115)">
 <circle r="92" stroke="${line}" fill="none"/><path d="M-100 0H100M0-100V100" stroke="${line}" stroke-dasharray="4 4"/>
 <g id="bank" data-concept="offset" aria-label="Offset center of mass"><circle r="42" fill="#63839b" stroke="#e4f5ff" stroke-width="3"/><circle r="31" fill="#284459"/>
 <circle cy="-11" r="6" fill="${gold}"/>
 <path d="M-4-24V-82H-13L0-102L13-82H4V-24Z" fill="${mint}"/></g>
 <path id="component" fill="none" stroke="${mint}" stroke-width="3" stroke-dasharray="4 4"/>
 </g>
 <g data-concept="vertical">${text(298, 41, "Lift up", mint, 17)}${text(298, 204, "Lift down", gold, 17)}
 <rect x="298" y="53" width="16" height="126" rx="3" fill="#203c50"/><rect id="vertical" x="298" width="16"/>
 <path d="M292 116H320" stroke="white"/>
 ${text(349, 93, "Vertical lift", dim)}${field("lift", 349, 131, 28, "start", 600)}${field("tilt", 349, 161, 16)}</g>
 ${result("roll")}`
  );
  const lift = roll.angleHandle({
    label: "Lift direction above horizontal",
    cx: 154,
    cy: 115,
    radius: 78,
    min: -90,
    max: 90,
    step: 1,
    angleDeg: 30,
    onChange: (elevation) => edit({ bank: 90 - elevation }),
  });
  const range = comparison(f, "range", "Distance traveled", "From entry", "Downrange", "roll", [
    "target",
    "range",
  ]);
  const radio = readings(f, "radio", "Radio contact", "Drag to sample", "At the dot", "plasma", [
    "ionized",
    "threshold",
    "peakHeat",
    "onboard",
  ]);
  const descent = panel(
    f,
    "descent",
    "Under the canopies",
    "Deployment milestones",
    `
 <path d="M0 211Q45 195 90 211T180 211T270 211T360 211T450 211T540 211L560 209V230H0Z" fill="#22648b"/>
 <path d="M403 24V206" stroke="${line}" stroke-width="2"/>
 ${[10000, cm.drogueDeployAltM, cm.mainDeployAltM, 0].map((m, i) => `<g data-concept="${["freefall", "drogues", "mains", "splash"][i]}"><path d="M397 ${206 - m * 0.0182}h12" stroke="${dim}"/>${text(418, 211 - m * 0.0182, m.toLocaleString("en-US") + " m", dim, 15)}</g>`).join("")}

 <g id="canopy"><g id="drogues" data-concept="drogues" aria-label="Drogue parachutes">${canopies(cm.drogueCount, 19)}</g><g id="mains" data-concept="mains" aria-label="Main parachutes">${canopies(cm.mainCount, 39)}</g>
 <g data-concept="cabin" aria-label="Returning capsule" transform="translate(0 116)">${capsule}</g></g>
 ${result("descent")}`,
    560,
    (concept, id) => {
      if (id === "mains" || id === "drogues") return;
      const height: Record<string, number> = {
        freefall: 10000,
        drogues: cm.drogueDeployAltM,
        mains: cm.mainDeployAltM,
        splash: 0,
      };
      if (concept in height) edit({ altitude: height[concept] });
    }
  );
  const altitudeHandle = descent.pointHandle({
    label: "Height on the way to splashdown",
    x: 399,
    y: 100,
    lockX: true,
    yDomain: [24, 206],
    yStep: 0.1,
    onChange: (pt) => edit({ altitude: Math.round((206 - pt.y) / 0.0182) }),
  });
  const landing = readings(f, "landing", "Recovery", "Pacific Ocean", "Landing system", "chutes", [
    "drogues",
    "mains",
    "deployment",
    "splash",
  ]);
  return ({ id }: Chapter<Key>, v: Record<Key, number>, s?: ObservatorySnapshot) => {
    if (id === "return") {
      const [stage, goal, note] = steps[v.step];
      const [x, y, a] = [
        [98, 61, 65],
        [242, 41, 94],
        [334, 60, 108],
        [415, 103, -35],
      ][v.step];
      home.setBindings({
        service: {
          ...(v.step === 2 ? move(x - 40, y + 2, 94) : move(x, y, a)),
          visible: v.step < 3,
        },
        command: move(x, y, a),
        returnStage: ink(stage, ice),
        ...answer("home", goal, note),
      });
      shield.setBindings({
        cover: { visible: v.step < 2 },
        shock: { visible: v.step === 3 },
        ...answer(
          "shield",
          v.step < 2
            ? "Service module attached"
            : v.step === 2
              ? "Shield exposed"
              : "Air heats the shield",
          v.step < 2 ? "The crew still needs the engine" : "AVCOAT protects the cabin",
          gold
        ),
      });
      return;
    }
    if (id === "chutes") {
      const sea = v.altitude === 0,
        main = v.altitude <= cm.mainDeployAltM,
        drogue = v.altitude <= cm.drogueDeployAltM && !main;
      const r = s?.reentry;
      altitudeHandle.update({ y: 206 - v.altitude * 0.0182 });
      descent.setBindings({
        canopy: move(191, sea ? 90 : 78 - v.altitude * 0.004),
        drogues: { visible: drogue },
        mains: { visible: main && !sea },
        ...answer(
          "descent",
          sea
            ? "Splashdown"
            : main
              ? "Three main parachutes"
              : drogue
                ? "Two drogues"
                : "Capsule alone",
          sea
            ? "The crew waits for recovery"
            : main
              ? "Large canopies slow the final descent"
              : drogue
                ? "Small canopies steady the capsule"
                : "The atmosphere has done most of the braking"
        ),
      });
      landing(
        [
          ["Drogues", "24,000 ft"],
          ["Mains", "10,000 ft"],
          [
            "Live · deploy",
            !r
              ? "—"
              : r.splashedDown
                ? "Landed"
                : r.mainChutesDeployed
                  ? "Mains"
                  : r.drogueDeployed
                    ? "Drogues"
                    : "Waiting",
          ],
          [
            "Live · contact",
            r?.splashdownSpeedMps != null ? r.splashdownSpeedMps.toFixed(1) + " m/s" : "—",
          ],
        ],
        "USS Hornet",
        r
          ? Math.round(r.rangeToHornetM / 1000).toLocaleString("en-US") + " km away in live flight"
          : "Recovery ship in the Pacific",
        ice
      );
      return;
    }
    const input = entryConditions(v);
    const run = computeReentryCorridorLab(input);
    const skip = run.verdict === "SKIP_OUT",
      steep = run.verdict === "STEEP_G_OVERLOAD";
    const verdict = skip ? "Skip out" : steep ? "Overload" : "Captured";
    const tone = skip || steep ? red : mint;
    if (id === "corridor") {
      const sample = path(run, v.cursor);
      loads(
        [
          ["Altitude", sample.altitudeKm.toFixed(1) + " km"],
          ["Speed", sample.speedKms.toFixed(2) + " km/s"],
          ["Load now", sample.gLoad.toFixed(1) + " g", ice],
          ["Peak load", run.peakGLoad.toFixed(1) + " g", tone],
        ],
        verdict,
        skip
          ? "The capsule climbs back out"
          : steep
            ? "Above the " + STEEP_GLOAD_LIMIT_G + " g model limit"
            : "Below the " + STEEP_GLOAD_LIMIT_G + " g model limit",
        tone
      );
    } else if (id === "energy") {
      const low = computeReentryCorridorLab({ ...input, entrySpeedKms: LEO_ENTRY_SPEED_KMS });
      const peak = run.peakHeatFluxWcm2;
      heat.setBindings({
        ...Object.fromEntries(
          [low, run].flatMap((o, i) => {
            const h = 144 + (43 * o.peakHeatFluxWcm2) / Math.max(peak, low.peakHeatFluxWcm2, 1);
            return [
              ["speed" + i, ink(o.input.entrySpeedKms.toFixed(2) + " km/s", dim)],
              ["glow" + i, { attrs: { d: `M-48 116Q0 161 48 116Q0 ${2 * h - 116}-48 116` } }],
              ["peak" + i, ink(Math.round(o.peakHeatFluxWcm2) + " W/cm²", i ? gold : ice)],
            ];
          })
        ),
        ...answer(
          "heat",
          (peak / low.peakHeatFluxWcm2).toFixed(2) + "× peak heating",
          "Entry angle " + v.gamma.toFixed(2) + "° · bank " + Math.round(v.bank) + "°",
          gold
        ),
      });
      energy(
        [
          "Low orbit",
          low.specificKineticEnergyMjKg,
          low.specificKineticEnergyMjKg.toFixed(1) + " MJ",
          ice,
        ],
        [
          "Your return",
          run.specificKineticEnergyMjKg,
          run.specificKineticEnergyMjKg.toFixed(1) + " MJ",
          gold,
        ],
        run.leoEnergyMultiple.toFixed(2) + "× the energy",
        "Peak shield temperature " + Math.round(run.peakAvcoatTempK) + " K"
      );
    } else if (id === "bank") {
      const a = v.bank * DEG_TO_RAD,
        k = Math.cos(a);
      lift.update({ angleDeg: 90 - v.bank });
      roll.setBindings({
        bank: move(0, 0, v.bank),
        component: { attrs: { d: `M${102 * Math.sin(a)} ${-102 * k}H0` } },
        vertical: {
          attrs: {
            height: Math.abs(63 * k),
            y: 116 - Math.max(0, 63 * k),
            fill: k > 0 ? mint : gold,
          },
        },
        lift: ink(Math.round(k * 100) + "%", k > 0 ? mint : gold),
        tilt: ink(Math.round(v.bank) + "° bank", dim),
        ...answer(
          "roll",
          verdict + " · " + run.peakGLoad.toFixed(1) + " g peak",
          "Entry speed " + v.speed.toFixed(2) + " km/s",
          tone
        ),
      });
      const miss = Math.round(run.hornetMissKm);
      range(
        ["Target", run.hornetTargetRangeKm, run.hornetTargetRangeKm + " km", ice],
        [
          skip ? "At exit" : "Your return",
          run.downrangeKm,
          Math.round(run.downrangeKm) + " km",
          gold,
        ],
        skip
          ? "No splashdown"
          : miss === 0
            ? "On target"
            : Math.abs(miss) + " km " + (miss > 0 ? "long" : "short"),
        "Target from the nominal flight",
        tone
      );
    } else {
      const sample = plasma(run, v.cursor);
      radio(
        [
          [
            "Model · radio",
            sample.inBlackout ? "Blackout" : "Clear",
            sample.inBlackout ? gold : mint,
          ],
          ["Threshold", cm.blackoutHeatFluxThresholdWcm2 + " W/cm²"],
          [
            "Heating now",
            sample.heatFluxWcm2.toFixed(1) + " W/cm²",
            sample.inBlackout ? gold : ice,
          ],
          [
            "Live · radio",
            s?.reentry?.commBlackout
              ? "Lost"
              : s?.cislunar?.losBehindMoon
                ? "Behind Moon"
                : s
                  ? "Clear"
                  : "—",
          ],
        ],
        run.blackoutDurationSec.toFixed(0) + " s offline",
        "At " + Math.round(sample.rangeKm) + " km · " + sample.altitudeKm.toFixed(1) + " km high",
        gold
      );
    }
  };
}
