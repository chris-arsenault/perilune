import { VolvelleFigure } from "volvelle";
import { chapters, concepts } from "./chapters";
import { createExperiments } from "./experiments";
import { flightChapter, type MissionTelemetry } from "./flight";
import { createJourney } from "./journey";
import { controls, createParameters, type Parameter } from "./parameters";

export function mountMission(container: HTMLElement, onChapter: (id: string) => void) {
  const store = createParameters();
  let chapter = chapters[0];
  let live: MissionTelemetry;
  // Following chapters is independent of syncing a scrubbed value on the current page.
  let followChapters = false;
  const figure = new VolvelleFigure(container, {
    id: "apollo-flight",
    eyebrow: "Apollo 11  /  Flight guide",
    scenes: chapters,
    activeSceneId: chapter.id,
    concepts,
    presentation: "briefing",
    stageLayout: "primary-aside",
    fit: "contain",
    onSceneChange(id) {
      setFollow(false);
      selectChapter(id);
    },
    onReset() {
      store.reset();
      draw();
    },
    onSyncToLive() {
      store.syncToLive();
      draw();
    },
  });
  const drawJourney = createJourney(figure);
  const experiments = createExperiments(figure, (angle) => edit("lead", angle));

  const sliders = (Object.keys(controls) as Parameter[]).map((id) => {
    const options = controls[id];
    const digits = options.step === 1 ? 0 : options.step === 0.1 ? 1 : 2;
    const slider = figure.slider({
      id,
      ...options,
      value: store.getState().values[id],
      formatValue: (v) => `${Number(v.toFixed(digits))} ${options.unit}`.trim(),
      onChange: (value) => edit(id, value),
    });
    return { id, slider };
  });

  function action(label: string, run: () => void) {
    const button = document.createElement("button");
    button.type = "button";
    button.className = "volvelle-btn";
    button.textContent = label;
    button.addEventListener("click", run);
    figure.actionsElement.append(button);
    return button;
  }
  action("Reset Experiment", () => figure.resetExperiment());
  const sync = action("Sync to Live", () => figure.syncToLive());
  const follow = action("Follow Live", () => setFollow(!followChapters));
  follow.setAttribute("aria-pressed", "false");

  function setFollow(engaged: boolean) {
    followChapters = engaged;
    follow.setAttribute("aria-pressed", String(engaged));
    if (engaged && live) {
      figure.syncToLive();
      selectChapter(flightChapter(live.position));
    }
  }

  function edit(key: Parameter, value: number) {
    setFollow(false);
    store.setValue(key, value);
    draw();
  }

  function selectChapter(id: string) {
    const next = chapters.find((c) => c.id === id);
    if (!next || next === chapter) return;
    chapter = next;
    figure.update({ activeSceneId: id });
    draw();
    onChapter(id);
  }

  function draw() {
    const { values } = store.getState();
    for (const { id, slider } of sliders) {
      if (chapter.controls.includes(id)) slider.update({ value: values[id] });
    }
    switch (chapter.id) {
      case "fuel":
        experiments.fuel(values.payload, values.isp);
        break;
      case "timing":
      case "aim":
      case "arrival":
        experiments.targeting(values.delay, values.loops, values.lead);
        break;
      default:
        drawJourney(values[chapter.controls[0]], live);
    }
  }

  draw();
  return {
    update(next: MissionTelemetry) {
      live = next;
      sync.disabled = follow.disabled = !live;
      store.setLiveValues(live ?? null);
      // Live markers and tanks keep moving while the reader scrubs. Local
      // experiments have no live inputs and only redraw on reader actions.
      const target = followChapters && live ? flightChapter(live.position) : chapter.id;
      if (target !== chapter.id) {
        figure.closeConcept();
        selectChapter(target);
      } else if (chapter.panels?.includes("route")) draw();
    },
    dispose() {
      figure.dispose();
    },
  };
}
