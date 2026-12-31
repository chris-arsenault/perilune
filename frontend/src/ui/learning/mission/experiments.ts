import { controls } from "./parameters";
import type { VolvelleFigure } from "volvelle";
import { STANDARD_G0 } from "../../../contracts";
import { computeLaunchWindowLab, MOON_LEAD_ANGLE_NOMINAL_DEG } from "../launchWindowLab";
import { compareSingleTankVsSaturnV } from "../rocketEquationLab";

function signed(degrees: number, digits: number) {
  return (degrees > 0 ? "+" : "") + degrees.toFixed(digits) + "°";
}

export function createExperiments(figure: VolvelleFigure, setLead: (degrees: number) => void) {
  const lead = MOON_LEAD_ANGLE_NOMINAL_DEG;
  const art = (id: string, title: string, w: number, h: number, label: string, svg: string) =>
    figure.svgPanel({
      id,
      title,
      viewBox: [0, 0, w, h],
      scaleBadge: { mode: "schematic", label },
      svg: `<g font-family="system-ui,sans-serif" fill="#ebf6ff" font-size="16"><rect width="${w}" height="${h}" fill="#0b1d2c"/>${svg}</g>`,
    });
  const comparison = art(
    "comparison",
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
 <text id="sameMass" x="24" y="284" fill="#a8c7da"/><text x="24" y="309" fill="#a8c7da">Each Saturn V stage keeps its own engine efficiency.</text>`
  );

  const launch = art(
    "window",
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
  );
  const parking = art(
    "parking",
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
  );
  const aiming = art(
    "aiming",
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
  );
  const arrival = art(
    "arrival",
    "At lunar distance",
    360,
    240,
    "Gap after 3 days",
    `
 <text x="180" y="47" font-size="24" text-anchor="middle" id="miss"/>
 <path d="M24 123H336" stroke="#6686a4"/>
 <circle cx="180" cy="123" r="29" stroke="#ffe7b0" stroke-dasharray="3 4" fill="#423e38"/>
 <circle cx="180" cy="123" r="10" fill="#f4dfa9"/>
 <path id="intercept" d="M0 0 -8-15H8Z" fill="#71e6fb"/>
 <text x="24" y="173" fill="#a7c5d9">Behind</text><text x="336" y="173" text-anchor="end" fill="#a7c5d9">Ahead</text>
 <text x="180" y="213" text-anchor="middle" id="result"/>`
  );
  const detail = art(
    "detail",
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
  );

  const curve = figure.cartesianPlot({
    id: "curve",
    title: "The rocket equation",
    xDomain: [1, 16],
    yDomain: [0, 14],
    xLabel: "Start mass ÷ final mass",
    yLabel: "Ideal Δv (km/s)",
    scaleBadge: { mode: "measured", label: "Single tank" },
    viewBox: [0, 0, 420, 280],
    margin: { left: 50, right: 20, top: 20, bottom: 50 },
  });
  curve.axis({ orientation: "x", ticks: 6 });
  curve.axis({ orientation: "y", ticks: 6 });
  const line = curve.line<{ x: number; y: number }>({ data: [], strokeWidth: 4, tone: "warning" });
  const point = curve.point({ x: 1, y: 0, radius: 9, tone: "warning", conceptId: "equation" });
  const handle = aiming.angleHandle({
    cx: 240,
    cy: 160,
    radius: 126,
    angleDeg: 0,
    ...controls.lead,
    onChange: setLead,
  });

  function fuel(payload: number, isp: number) {
    const { singleStage: one, multiStage: three } = compareSingleTankVsSaturnV({
      payloadKg: payload * 1000,
      ispSec: isp,
    });
    const [a, b, c] = three.stages.map((stage) => stage.deltaVMps / 1000);
    const bar = (start: number, speed: number) => ({
      attrs: { x: 24 + (start * 480) / 18, width: (speed * 480) / 18 },
    });
    const speed = one.deltaVMps / 1000;
    comparison.setBindings({
      single: { text: `${speed.toFixed(2)} km/s` },
      staged: { text: `${(three.totalDeltaVMps / 1000).toFixed(2)} km/s` },
      singleBar: bar(0, speed),
      a: bar(0, a),
      b: bar(a, b),
      c: bar(a + b, c),
      breakdown: {
        text: `S-IC ${a.toFixed(2)} + S-II ${b.toFixed(2)} + S-IVB ${c.toFixed(2)} km/s`,
      },
      sameMass: {
        text: `Both carry ${Math.round(three.totalPropellantKg / 1000)} t of propellant and ${Math.round(three.totalDryStructureKg / 1000)} t of structure.`,
      },
    });
    line.setData(
      Array.from({ length: 81 }, (_, i) => {
        const x = 1 + (i * 15) / 80;
        return { x, y: (isp * STANDARD_G0 * Math.log(x)) / 1000 };
      })
    );
    point.update({ x: one.massRatio, y: speed });
  }

  function targeting(delay: number, loops: number, angle: number) {
    const shot = computeLaunchWindowLab({
      padDelayHours: delay,
      parkingOrbits: loops,
      tliBurnAngleDeg: angle,
    });
    const { angularErrorDeg: error, kscRotationDeg: rotation } = shot;
    launch.setBindings({
      pad: { attrs: { transform: `rotate(${rotation})` } },
      rotation: { text: signed(rotation, 1) },
      alignment: { text: shot.inLaunchPlaneWindow ? "In window" : "Out of plane" },
      sunlight: {
        text: `Sun ${shot.tranquilitySunElevationDeg.toFixed(1)}° · ${shot.inSunLightingWindow ? "in window" : "outside"}`,
      },
    });
    parking.setBindings({
      runner: { attrs: { transform: `rotate(${360 * loops} 92 104)` } },
      wait: { text: `${Math.round(shot.epoDurationMin)} min` },
      checkout: { text: loops < 1 ? "Under one lap" : "Full lap complete" },
    });
    handle.update({ angleDeg: angle });
    aiming.setBindings({ aimRay: { attrs: { transform: `rotate(${-angle} 240 160)` } } });
    const separation = { text: `${Math.round(shot.missDistanceKm)} km apart` };
    arrival.setBindings({
      miss: separation,
      intercept: {
        attrs: { transform: `translate(${180 + Math.max(-156, Math.min(156, error * 2.8))} 110)` },
      },
      result: {
        text:
          Math.abs(error) < 0.05
            ? "Aligned within 0.05°"
            : `${Math.abs(error).toFixed(1)}° ${error < 0 ? "behind" : "ahead of"} the Moon`,
      },
    });
    detail.setBindings({
      separation,
      zoomAim: {
        visible: Math.abs(error) <= 2,
        attrs: { transform: `translate(${180 + error * 76} 95)` },
      },
      zoomHint: {
        text:
          Math.abs(error) <= 2
            ? signed(error, 2) + " from target"
            : error < 0
              ? "Off scale to the left · increase aim"
              : "Off scale to the right · reduce aim",
      },
    });
  }
  return { fuel, targeting };
}
