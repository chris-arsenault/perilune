import type { ComputeKernel } from "volvelle/document";
import { APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG, STANDARD_G0 } from "../../../contracts";
import { computeLaunchWindowLab, MOON_LEAD_ANGLE_NOMINAL_DEG } from "../launchWindowLab";
import { compareSingleTankVsSaturnV } from "../rocketEquationLab";

export const kernels: Record<string, ComputeKernel> = {
  staging: ({ payload, isp }) => {
    const { singleStage, multiStage } = compareSingleTankVsSaturnV({
      payloadKg: Number(payload) * 1000,
      ispSec: Number(isp),
    });
    const [first, second, third] = multiStage.stages;
    return {
      scalars: {
        one: singleStage.deltaVMps,
        three: multiStage.totalDeltaVMps,
        first: first.deltaVMps,
        second: second.deltaVMps,
        third: third.deltaVMps,
        ratio: singleStage.massRatio,
        propellant: multiStage.totalPropellantKg,
        dry: multiStage.totalDryStructureKg,
      },
    };
  },
  targeting: ({ lead, delay, loops }) => {
    const r = computeLaunchWindowLab({
      padDelayHours: Number(delay),
      parkingOrbits: Number(loops),
      tliBurnAngleDeg: Number(lead),
    });
    return {
      scalars: {
        miss: r.missDistanceKm,
        error: r.angularErrorDeg,
        sun: r.tranquilitySunElevationDeg,
        rotation: r.kscRotationDeg,
        wait: r.epoDurationMin,
        plane: r.inLaunchPlaneWindow,
        light: r.inSunLightingWindow,
      },
    };
  },
};

const local = (
  initial: number,
  min: number,
  max: number,
  step: number,
  unit: string,
  label: string
) => ({ kind: "local", type: "number", initial, min, max, step, unit, label });
const slider = (writes: string, label: string) => ({
  kind: "control",
  controlType: "slider",
  writes,
  label,
});
const art = (title: string, w: number, h: number, label: string, svg: string) => ({
  kind: "artwork",
  title,
  viewBox: [0, 0, w, h],
  scaleDisclosure: { mode: "schematic", label },
  svg: `<g font-family="system-ui,sans-serif" fill="#ebf6ff" font-size="16"><rect width="${w}" height="${h}" fill="#0b1d2c"/>${svg}</g>`,
});
const text = (frame: string, targetId: string, textExpr: string) => ({
  type: "svgBind",
  frame,
  targetId,
  textExpr,
});
const attr = (frame: string, targetId: string, attrExprs: Record<string, string>) => ({
  type: "svgBind",
  frame,
  targetId,
  attrExprs,
});
const lead = MOON_LEAD_ANGLE_NOMINAL_DEG;
const scene = (
  title: string,
  caption: string,
  frames: string[],
  controls: string[],
  activeWhen = ""
) => ({ title, captionExpr: JSON.stringify(caption), frames, controls, activeWhen });
const aimControls = ["aim"];

export const experiments = {
  state: {
    payload: local(
      APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG / 1000,
      10,
      100,
      0.01,
      "t",
      "Payload on both rockets"
    ),
    isp: local(340, 250, 480, 1, "s", "Single engine · specific impulse"),
    delay: local(0, -12, 12, 0.1, "h", "Launch delay from the ideal time"),
    loops: local(1.5, 0.5, 4, 0.1, "orbits", "Wait in parking orbit"),
    lead: local(0, -15, 75, 0.1, "°", "Aim ahead of today’s Moon"),
  },
  compute: {
    performance: {
      kind: "seriesExpr",
      domain: [1, 16],
      steps: 80,
      paramName: "massRatio",
      map: { ratio: "massRatio", speed: `isp * ${STANDARD_G0} * ln(massRatio) / 1000` },
    },
    budget: {
      kind: "kernel",
      kernelId: "staging",
      inputs: { payload: "payload", isp: "isp" },
      outputs: {
        scalars: ["one", "three", "first", "second", "third", "ratio", "propellant", "dry"],
        series: [],
        events: [],
      },
    },
    shot: {
      kind: "kernel",
      kernelId: "targeting",
      inputs: { lead: "lead", delay: "delay", loops: "loops" },
      outputs: {
        scalars: ["miss", "error", "sun", "rotation", "wait", "plane", "light"],
        series: [],
        events: [],
      },
    },
  },
  frames: {
    comparison: art(
      "One tank or three stages?",
      540,
      330,
      "Ideal speed change · km/s",
      `
 <text x="24" y="38">One tank</text><text id="single" x="512" y="38" text-anchor="end" font-weight="bold"/>
 <rect x="24" y="52" width="480" height="36" fill="#203a51"/><rect id="singleBar" x="24" y="52" height="36" fill="#f5b878"/>
 <text x="24" y="128">Saturn V</text><text id="staged" x="512" y="128" text-anchor="end" font-weight="bold"/>
 <rect x="24" y="142" width="480" height="36" fill="#203a51"/>
 <rect id="a" x="24" y="142" height="36" fill="#67c1ed"/><rect id="b" y="142" height="36" fill="#76dec8"/><rect id="c" y="142" height="36" fill="#b6a3ff"/>
 <g font-size="14" fill="#b2c9db"><text x="24" y="200">0</text><text x="174" y="200">6</text><text x="333" y="200">12</text><text x="487" y="200">18</text></g>
 <text id="breakdown" x="24" y="241"/>
 <text id="sameMass" x="24" y="284" fill="#a8c7da"/><text x="24" y="309" fill="#a8c7da">Each Saturn stage keeps its own engine efficiency.</text>`
    ),
    curve: {
      kind: "cartesian",
      title: "The rocket equation",
      xDomain: [1, 16],
      yDomain: [0, 14],
      xLabel: "Start mass ÷ final mass",
      yLabel: "Ideal Δv (km/s)",
      scaleDisclosure: { mode: "measured", label: "Single tank" },
    },
    window: art(
      "Launch window",
      480,
      298,
      "Simplified pad rotation",
      `
 <g transform="translate(150 149)">
 <circle r="106" fill="#163f5d" stroke="#73a4c0"/>
 <ellipse rx="48" ry="106" fill="none" stroke="#6ba0b9"/><ellipse rx="106" ry="45" fill="none" stroke="#6ba0b9"/>
 <path d="M-126 0H126" stroke="#92ffe1" stroke-width="2" stroke-dasharray="4 4"/>
 <path d="M0 0 101-33A106 106 0 0 1 101 33Z M0 0 -101 33A106 106 0 0 1 -101-33Z" fill="#6efac1" opacity=".35"/>
 <g id="pad"><path d="M0 0H106" stroke="#f7c46c" stroke-width="3"/><circle cx="106" r="9" fill="#f7c46c"/></g>
 </g>
 <text x="292" y="81" fill="#f7c46c">Pad rotation</text><text x="292" y="109" id="rotation" font-size="23"/>
 <text x="292" y="163" fill="#92ffe1">Launch plane</text><text x="292" y="193" id="alignment" font-size="20"/>
 <text x="292" y="242" id="sunlight" font-size="15"/>`
    ),
    parking: art(
      "Parking orbit",
      340,
      211,
      "One lap ≈ 88 min",
      `
 <circle cx="92" cy="104" r="67" fill="none" stroke="#6addef" stroke-width="2" stroke-dasharray="6 5"/>
 <circle cx="92" cy="104" r="42" fill="#206384" stroke="#83d1ee"/>
 <path id="runner" d="M82 31 103 37 82 43Z" fill="white"/>
 <text x="183" y="70" fill="#adc5d6">Coast time</text><text id="wait" x="183" y="103" font-size="23"/>
 <text x="183" y="142" id="checkout" font-size="15"/>`
    ),
    aiming: art(
      "Where will the Moon be?",
      480,
      320,
      "Fixed 72-hour coast",
      `
 <circle cx="240" cy="160" r="126" fill="none" stroke="#557b99" stroke-dasharray="3 4"/>
 <path d="M240 160H366 A126 126 0 0 0 337 80Z" fill="#204552" stroke="#5f9fa6"/>
 <circle cx="240" cy="160" r="28" fill="#21759c" stroke="#76dbf5"/>
 <text x="240" y="211" text-anchor="middle">Earth</text>
 <circle cx="366" cy="160" r="12" fill="none" stroke="#afcee3" stroke-width="2"/>
 <text x="389" y="166">Now</text>
 <g transform="rotate(-${lead} 240 160)"><circle cx="366" cy="160" r="12" fill="#f4dfa9"/></g>
 <text x="360" y="65" fill="#f4dfa9">Day 3</text>
 <path id="aimRay" d="M269 160H366" stroke="#77f2f4" stroke-width="3"/>
 <text x="18" y="32" fill="#a9c8db">Moon’s travel</text><text x="18" y="61" font-size="23">${lead.toFixed(1)}°</text>`
    ),
    arrival: art(
      "At lunar distance",
      360,
      240,
      "Separation after 3 days",
      `
 <text x="180" y="47" font-size="24" text-anchor="middle" id="miss"/>
 <path d="M24 123H336" stroke="#6686a4"/>
 <circle cx="180" cy="123" r="29" stroke="#ffe7b0" stroke-dasharray="3 4" fill="#423e38"/>
 <circle cx="180" cy="123" r="10" fill="#f4dfa9"/>
 <path id="intercept" d="M0 0 -8-15H8Z" fill="#71e6fb"/>
 <text x="24" y="173" fill="#a7c5d9">Behind</text><text x="336" y="173" text-anchor="end" fill="#a7c5d9">Ahead</text>
 <text x="180" y="213" text-anchor="middle" id="result"/>`
    ),
    detail: art(
      "Arrival close-up",
      360,
      240,
      "±2° around the Moon",
      `
 <text id="separation" x="180" y="40" font-size="21" text-anchor="middle"/>
 <path d="M28 122H332M28 116V128M104 116V128M256 116V128M332 116V128" stroke="#93acc1" stroke-width="2"/>
 <circle cx="180" cy="122" r="20" fill="#ead6aa"/>
 <path id="zoomAim" d="M0 0 -8-14H8Z" fill="#71e6fb"/>
 <g text-anchor="middle" fill="#b7cfdf"><text x="28" y="162">−2°</text><text x="104" y="162">−1°</text><text x="180" y="162">0°</text><text x="256" y="162">+1°</text><text x="332" y="162">+2°</text></g>
 <text id="zoomHint" x="180" y="209" text-anchor="middle" fill="#83eafa"/>`
    ),
  },
  marks: {
    single: text("comparison", "single", "fmtNumber(budget.one/1000,2) + ' km/s'"),
    staged: text("comparison", "staged", "fmtNumber(budget.three/1000,2) + ' km/s'"),
    singleBar: attr("comparison", "singleBar", { width: "budget.one*480/18000" }),
    firstBar: attr("comparison", "a", { width: "budget.first*480/18000" }),
    secondBar: attr("comparison", "b", {
      x: "24+budget.first*480/18000",
      width: "budget.second*480/18000",
    }),
    thirdBar: attr("comparison", "c", {
      x: "24+(budget.first+budget.second)*480/18000",
      width: "budget.third*480/18000",
    }),
    breakdown: text(
      "comparison",
      "breakdown",
      "'S-IC   ' + fmtNumber(budget.first/1000,2) + '     +     S-II   ' + fmtNumber(budget.second/1000,2) + '     +     S-IVB   ' + fmtNumber(budget.third/1000,2) + ' km/s'"
    ),
    sameMass: text(
      "comparison",
      "sameMass",
      "'Both carry ' + fmtNumber(budget.propellant/1000,0) + ' t of propellant and ' + fmtNumber(budget.dry/1000,0) + ' t of structure.'"
    ),
    ratioAxis: { type: "axis", frame: "curve", orientation: "x", tickCount: 6 },
    speedAxis: { type: "axis", frame: "curve", orientation: "y", tickCount: 6 },
    logCurve: {
      type: "line",
      frame: "curve",
      series: "performance",
      xField: "ratio",
      yField: "speed",
      strokeWidth: 4,
      tone: "warning",
    },
    operating: {
      type: "point",
      frame: "curve",
      xExpr: "budget.ratio",
      yExpr: "budget.one/1000",
      rPx: 9,
      tone: "warning",
      dataConcept: "equation",
    },
    pad: attr("window", "pad", { transform: "'rotate(' + shot.rotation + ' 0 0)'" }),
    rotation: text("window", "rotation", "fmtSigned(shot.rotation,1) + '°'"),
    alignment: text("window", "alignment", "shot.plane ? 'In window' : 'Out of plane'"),
    sunlight: text(
      "window",
      "sunlight",
      "'Sun ' + fmtNumber(shot.sun,1) + (shot.light ? '° · low' : '° · outside')"
    ),
    runner: attr("parking", "runner", { transform: "'rotate(' + (360*loops) + ' 92 104)'" }),
    wait: text("parking", "wait", "fmtNumber(shot.wait,0) + ' min'"),
    checkout: text("parking", "checkout", "loops < 1 ? 'Under one lap' : 'Full lap complete'"),
    aimRay: attr("aiming", "aimRay", { transform: "'rotate(' + (-lead) + ' 240 160)'" }),
    separation: text("detail", "separation", "fmtNumber(shot.miss,0) + ' km apart'"),
    zoomAim: attr("detail", "zoomAim", {
      transform: "'translate(' + (180+shot.error*76) + ' 95)'",
      display: "abs(shot.error)<=2 ? 'inline' : 'none'",
    }),
    zoomHint: text(
      "detail",
      "zoomHint",
      "abs(shot.error)>2 ? (shot.error<0 ? 'Off scale to the left · increase aim' : 'Off scale to the right · reduce aim') : fmtSigned(shot.error,2) + '° from target'"
    ),
    miss: text("arrival", "miss", "fmtNumber(shot.miss,0) + ' km apart'"),
    intercept: attr("arrival", "intercept", {
      transform: "'translate(' + (180+clamp(shot.error*2.8,-156,156)) + ' 110)'",
    }),
    result: text(
      "arrival",
      "result",
      "abs(shot.error)<0.05 ? 'Aligned within 0.05°' : fmtNumber(abs(shot.error),1) + (shot.error<0 ? '° behind the Moon' : '° ahead of the Moon')"
    ),
  },
  interactions: {
    payloadMass: slider("payload", "Payload on both rockets"),
    efficiency: slider("isp", "Single engine · specific impulse"),
    delayHours: slider("delay", "Launch delay"),
    orbits: slider("loops", "Wait in parking orbit"),
    aim: {
      kind: "dragAngle",
      frame: "aiming",
      writes: "lead",
      radiusExpr: "126",
      originAngleExpr: "0",
      companionControl: "slider",
      label: "Aim ahead of today’s Moon",
    },
  },
  scenes: {
    fuel: scene(
      "What does throwing away a tank buy you?",
      "Delta-v (Δv) measures how much speed a rocket can gain. Double the payload. The same fuel now has to push more mass, so both bars shrink. Select the dot for the rocket equation.",
      ["comparison", "curve"],
      ["payloadMass", "efficiency"]
    ),
    timing: scene(
      "Why orbit Earth before leaving?",
      "Earth turns the launch pad through the right plane only briefly. That’s a launch window. Delay liftoff to move the pad out of the green band. Once in orbit the crew can check the spacecraft and wait for the right place to restart the engine.",
      ["window", "parking"],
      ["delayHours", "orbits"],
      "live.position >= 3 && live.position < 4"
    ),
    aim: scene(
      "Why does aiming at the Moon miss?",
      "Set the angle to zero. In three days the Moon travels nearly 40° around Earth. Drag the bright handle toward its future position. The line shows your target direction, while gravity curves the actual flight.",
      ["aiming", "arrival"],
      aimControls,
      "live.position >= 4 && live.position < 5"
    ),
    arrival: scene(
      "How close did you get?",
      "Your angle carries over. Move it just one degree either way and compare the gap at lunar distance. Matching the Moon’s direction is only the first step. The crew still has to slow down to stay in orbit.",
      ["aiming", "detail"],
      aimControls
    ),
  },
};
