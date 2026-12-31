import { mountLesson } from "../lesson";
import { chapters, concepts } from "./chapters";
import { createExperiments } from "./experiments";
import { flightChapter, type MissionTelemetry } from "./flight";
import { createJourney } from "./journey";
import { controls, createParameters, type Parameter } from "./parameters";

export function mountMission(container: HTMLElement, onChapter: (id: string) => void) {
  return mountLesson<Parameter, NonNullable<MissionTelemetry>>(container, onChapter, {
    id: "apollo-flight",
    chapters,
    liveReadouts: chapters.filter((c) => c.panels?.includes("route")).map((c) => c.id),
    controls,
    concepts,
    store: createParameters(),
    flightChapter: (live) => flightChapter(live.position),
    liveValues: (live) => live,

    setup(figure, edit) {
      const drawJourney = createJourney(figure);
      const experiments = createExperiments(figure, (angle) => edit({ lead: angle }));

      return (chapter, values, live) => {
        switch (chapter.id) {
          case "fuel":
            experiments.fuel(values.emptyStage, values.burned);
            break;
          case "timing":
          case "aim":
          case "arrival":
            experiments.targeting(values.delay, values.loops, values.lead);
            break;
          default:
            drawJourney(values[chapter.controls[0]], live);
        }
      };
    },
  });
}
