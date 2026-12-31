import type { VolvelleFigure } from "volvelle";
import { SATURN_V_STAGES } from "../../../contracts";
import { compareStaging, stageTwoFlowKgPerSec } from "./staging";
import heightSvg from "./stagingHeight.svg?raw";
import fuelSvg from "./stagingFuel.svg?raw";

const capacityT = SATURN_V_STAGES[1].propellantMassKg / 1000;
const kilometres = new Intl.NumberFormat("en-US", { maximumFractionDigits: 0 });

function heightGain(metres: number) {
  if (metres === 0) return "Same peak height";
  if (metres < 1) return "Less than 1 m higher";
  if (metres < 1000) return `${Math.round(metres)} m higher`;
  return `${kilometres.format(metres / 1000)} km higher`;
}

export function createStagingComparison(figure: VolvelleFigure) {
  const heights = figure.svgPanel({
    id: "height",
    title: "Same fuel used",
    viewBox: [0, 0, 560, 340],
    scaleBadge: { mode: "measured", label: "Vertical flight · no drag" },
    svg: heightSvg,
  });
  const fuel = figure.svgPanel({
    id: "consumption",
    title: "Same peak height",
    viewBox: [0, 0, 360, 340],
    scaleBadge: { mode: "measured", label: "Stage 2 propellant" },
    svg: fuelSvg,
  });

  return (emptyT: number, burnedT: number) => {
    const { attachedM, droppedM, matchedBurnKg } = compareStaging(emptyT * 1000, burnedT * 1000);
    // Both heights use the same fixed axis, with 65 drawing units per 500 km.
    const attachedY = 260 - (65 * attachedM) / 500_000;
    const droppedY = 260 - (65 * droppedM) / 500_000;
    const attachedKm = kilometres.format(attachedM / 1000);
    const droppedKm = kilometres.format(droppedM / 1000);
    const matchedT = matchedBurnKg / 1000;
    const savedT = (burnedT * 1000 - matchedBurnKg) / 1000;
    const timeSaved = (savedT * 1000) / stageTwoFlowKgPerSec;
    heights.setBindings({
      attached: { attrs: { transform: `translate(76 ${attachedY})` } },
      dropped: { attrs: { transform: `translate(368 ${droppedY})` } },
      attachedTrail: { attrs: { d: `M76 260V${attachedY}` } },
      droppedTrail: { attrs: { d: `M368 260V${droppedY}` } },
      attachedPeak: { text: `${attachedKm} km` },
      droppedPeak: { text: `${droppedKm} km` },
      heightGain: { text: heightGain(droppedM - attachedM) },
      equalBurn: { text: `${burnedT.toFixed(1)} t burned by each rocket` },
    });
    fuel.setBindings({
      targetHeight: { text: `To reach ${attachedKm} km` },
      capacity: { text: `${capacityT} t capacity` },
      attachedFuel: { text: `${burnedT.toFixed(1)} t` },
      droppedFuel: { text: `${matchedT.toFixed(1)} t` },
      attachedBar: { attrs: { width: (332 * burnedT) / capacityT } },
      droppedBar: { attrs: { width: (332 * matchedT) / capacityT } },
      fuelSaved: {
        text: savedT > 0 && savedT < 0.1 ? "Under 0.1 t saved" : `${savedT.toFixed(1)} t saved`,
      },
      cutoff: {
        text:
          timeSaved >= 0.1
            ? `Engines stop ${timeSaved.toFixed(1)} s sooner`
            : timeSaved > 0
              ? "Nearly the same burn time"
              : "Same burn time",
      },
    });
  };
}
