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
import { mountLesson, type Chapter } from "./lesson";

const steps = [
  ["Depart the Moon", "Fire the service engine", "The burn puts Columbia on a path back to Earth."],
  ["Coast home", "Trim the approach", "A small correction here changes the angle at entry."],
  ["Separate", "Discard the service module", "The command module now has its heat shield exposed."],
  ["Enter", "Turn the heat shield forward", "Air begins to slow the capsule at about 122 km."],
];
const controls = {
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
const chapters: Chapter<Key>[] = [
  {
    id: "return",
    title: "Coming home",
    heading: "What protects the crew on the way in?",
    caption:
      "The service module provides the engine for the trip home. Step through separation to see why Columbia must turn its broad base into the airflow before it reaches the atmosphere.",
    panels: ["home", "shield"],
    controls: ["step"],
  },
  {
    id: "corridor",
    title: "Entry angle",
    heading: "How steep is too steep?",
    caption:
      "Start at −6.48°. Try −4.5° for a shallow approach, then −9° for a steep one. Compare the solid path with the dashed target. Watch how hard the crew decelerates when the capsule dives into denser air.",
    panels: ["path", "loads"],
    controls: ["gamma"],
  },
  {
    id: "energy",
    title: "Heat shield",
    heading: "Why is a Moon return so much hotter?",
    caption:
      "Compare a return from low Earth orbit at 7.8 km/s with the same capsule arriving at 11 km/s. Keep the angle fixed and change speed. The heat shield has to survive a much higher peak heating rate.",
    panels: ["heat", "energy"],
    controls: ["speed"],
  },
  {
    id: "bank",
    title: "Steering with lift",
    heading: "Can rolling the capsule move splashdown?",
    caption:
      "Roll from 0° to 180° at the same entry angle. Upward lift keeps Columbia in thin air longer. Downward lift sends it deeper. Compare how far each path takes the crew toward the recovery ship.",
    panels: ["roll", "range"],
    controls: ["bank", "gamma"],
  },
  {
    id: "blackout",
    title: "Radio blackout",
    heading: "When does Houston lose the signal?",
    caption:
      "Hot, ionized gas around the capsule interferes with radio waves. The orange part of the curve marks the model’s blackout. Change speed or entry angle and compare the time without contact.",
    panels: ["plasma", "radio"],
    controls: ["speed", "gamma"],
  },
  {
    id: "chutes",
    title: "Splashdown",
    heading: "Why open two sets of parachutes?",
    caption:
      "Follow a successful descent from 10 km to sea level. Two small drogues stabilize Columbia before the three large mains take over for the final drop into the Pacific.",
    panels: ["descent", "landing"],
    controls: ["altitude"],
  },
];
const concepts = {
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
const nominal = {
  entryGammaDeg: cm.targetEntryGammaDeg,
  bankAngleDeg: APOLLO11_NOMINAL_BANK_DEG,
  entrySpeedKms: APOLLO11_NOMINAL_SPEED_KMS,
};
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
        step: { kind: "follow", fallback: 2 },
        gamma: { kind: "follow", fallback: nominal.entryGammaDeg },
        bank: { kind: "follow", fallback: nominal.bankAngleDeg },
        speed: { kind: "follow", fallback: nominal.entrySpeedKms },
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

function profile(f: VolvelleFigure, altitude: boolean) {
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
  const ref = altitude ? computeReentryCorridorLab(nominal) : undefined;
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
  const marker = plot.point({ x: 0, y: 0, radius: 5, tone: "accent" });
  return (run: ReentryCorridorResult) => {
    const data = run.trajectory;
    const peak = data.reduce((a, b) => (y(a) > y(b) ? a : b));
    const end = altitude ? data[data.length - 1] : peak;
    plot.update({
      xDomain: [0, Math.max(run.downrangeKm, ref?.downrangeKm ?? 0) * 1.04],
      yDomain: [0, Math.max(altitude ? 140 : 20, y(peak) * 1.1)],
    });
    track.setData(data);
    loss?.setData(data);
    marker.update({ x: end.rangeKm, y: y(end), tone: end.inBlackout ? "warning" : "accent" });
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
function setup(f: VolvelleFigure) {
  const home = panel(
    f,
    "home",
    "The last leg",
    "Sequence of events",
    `
 <g transform="translate(67 143) scale(.8)">${moon}</g>
 <g transform="translate(485 131) scale(1.18)">${earth}</g>
 <path d="M66 80C163 7 389 42 426 131" fill="none" stroke="${ice}" stroke-dasharray="6 4" stroke-width="2"/>
 ${text(67, 214, "Moon", dim, 16, "middle")}${text(485, 214, "Earth", ice, 16, "middle")}
 <g id="service">${serviceModule}</g>
 <g id="command">${capsule}</g>
 ${field("returnStage", 277, 175, 20, "middle", 600)}${result("home")}`
  );
  const shield = panel(
    f,
    "shield",
    "Columbia",
    "Command module",
    `
 ${text(24, 33, "Broad base first")}${link("shield")}
 <g transform="translate(175 123) scale(3.2)">${capsule}</g>
 <g id="cover"><path d="M116 159H234V213H116Z" fill="#708ca9"/><path d="M129 159H152V213H129Z" fill="#cadbea"/><path d="M116 191H234" stroke="#152d44"/></g>
 <g id="shock"><path d="M78 99Q93 200 175 207Q257 200 272 99Q243 179 175 178Q107 179 78 99" fill="#fb8839"/>
 <path d="M89 126Q175 295 261 126Q175 253 89 126Z" fill="${gold}"/></g>
 ${result("shield", 175)}`,
    350
  );
  const path = profile(f, true),
    plasma = profile(f, false);
  const loads = readings(
    f,
    "loads",
    "What the crew feels",
    "Constant bank",
    "Entry conditions",
    "corridor"
  );
  const heat = panel(
    f,
    "heat",
    "Peak heating rate",
    "Same angle and bank",
    `
 ${["Low Earth orbit", "Your return"]
   .map(
     (label, i) => `<g transform="translate(${143 + 272 * i} 0)">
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
    "heat"
  );
  const roll = panel(
    f,
    "roll",
    "Roll the lift vector",
    "Looking along the flight path",
    `
 <g transform="translate(154 115)">
 <circle r="92" stroke="${line}" fill="none"/><path d="M-100 0H100M0-100V100" stroke="${line}" stroke-dasharray="4 4"/>
 <g id="bank"><circle r="42" fill="#63839b" stroke="#e4f5ff" stroke-width="3"/><circle r="31" fill="#284459"/>
 <circle cy="-11" r="6" fill="${gold}"/>
 <path d="M-4-24V-82H-13L0-102L13-82H4V-24Z" fill="${mint}"/></g>
 <path id="component" fill="none" stroke="${mint}" stroke-width="3" stroke-dasharray="4 4"/>
 </g>
 ${text(298, 41, "Lift up", mint, 17)}${text(298, 204, "Lift down", gold, 17)}
 <rect x="298" y="53" width="16" height="126" rx="3" fill="#203c50"/><rect id="vertical" x="298" width="16"/>
 <path d="M292 116H320" stroke="white"/>
 ${text(349, 93, "Vertical lift", dim)}${field("lift", 349, 131, 28, "start", 600)}${field("tilt", 349, 161, 16)}
 ${result("roll")}`
  );
  const range = comparison(f, "range", "Distance traveled", "From entry", "Downrange", "roll");
  const radio = readings(f, "radio", "Radio contact", "Heating proxy", "Blackout", "plasma");
  const descent = panel(
    f,
    "descent",
    "Under the canopies",
    "Deployment milestones",
    `
 <path d="M0 211Q45 195 90 211T180 211T270 211T360 211T450 211T540 211L560 209V230H0Z" fill="#22648b"/>
 <path d="M403 24V206" stroke="${line}" stroke-width="2"/>
 ${[10000, cm.drogueDeployAltM, cm.mainDeployAltM, 0].map((m) => `<path d="M397 ${206 - m * 0.0182}h12" stroke="${dim}"/>${text(418, 211 - m * 0.0182, m.toLocaleString("en-US") + " m", dim, 15)}`).join("")}
 <path id="alt" d="M0 0L-15-8V8Z" fill="${gold}"/>
 <g id="canopy"><g id="drogues">${canopies(cm.drogueCount, 19)}</g><g id="mains">${canopies(cm.mainCount, 39)}</g>
 <g transform="translate(0 116)">${capsule}</g></g>
 ${result("descent")}`
  );
  const landing = readings(f, "landing", "Recovery", "Pacific Ocean", "Landing system", "chutes");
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
      descent.setBindings({
        alt: move(395, 206 - v.altitude * 0.0182),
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
    const input = { entryGammaDeg: v.gamma, bankAngleDeg: v.bank, entrySpeedKms: v.speed };
    const run = computeReentryCorridorLab(input);
    const skip = run.verdict === "SKIP_OUT",
      steep = run.verdict === "STEEP_G_OVERLOAD";
    const verdict = skip ? "Skip out" : steep ? "Overload" : "Captured";
    const tone = skip || steep ? red : mint;
    if (id === "corridor") {
      path(run);
      loads(
        [
          ["Entry speed", v.speed.toFixed(2) + " km/s"],
          ["Bank", v.bank.toFixed(0) + "°"],
          ["Lowest altitude", run.minAltitudeKm.toFixed(1) + " km"],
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
      plasma(run);
      radio(
        [
          ["Bank", Math.round(v.bank) + "°"],
          ["Threshold", cm.blackoutHeatFluxThresholdWcm2 + " W/cm²"],
          ["Peak heating", Math.round(run.peakHeatFluxWcm2) + " W/cm²", gold],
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
        "Total time above the threshold",
        gold
      );
    }
  };
}
