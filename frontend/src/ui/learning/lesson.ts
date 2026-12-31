import { VolvelleFigure, type ExperimentStore, type SceneDef, type ConceptDef } from "volvelle";

export type Edit<K extends string> = (changes: Partial<Record<K, number>>) => void;
export type Chapter<K extends string> = Omit<SceneDef, "controls"> & {
  heading: string;
  controls: readonly K[];
  presets?: Readonly<Record<string, Partial<Record<K, number>>>>;
};
interface Control {
  label: string;
  min: number;
  max: number;
  step: number;
  unit?: string;
  format?: (value: number) => string;
}
interface Lesson<K extends string, L> {
  id: string;
  chapters: readonly Chapter<K>[];
  concepts: Record<string, ConceptDef>;
  controls: Record<K, Control>;
  store: ExperimentStore<Record<K, number>>;
  flightChapter: (live: L) => string;
  liveValues: (live: L) => Partial<Record<K, number>> | undefined;
  // Chapters with live readouts independent of the editable slider values.
  liveReadouts: readonly string[];
  setup: (
    figure: VolvelleFigure,
    edit: Edit<K>
  ) => (chapter: Chapter<K>, values: Record<K, number>, live: L | undefined) => void;
}

export function mountLesson<K extends string, L>(
  container: HTMLElement,
  onChapter: (id: string) => void,
  lesson: Lesson<K, L>
) {
  const { store, chapters, controls, concepts } = lesson;
  let chapter = chapters[0];
  let live: L | undefined;
  let inputs: Partial<Record<K, number>> | undefined;
  const startsLive = store.getState().followLive;
  // Following chapters is independent of syncing a scrubbed value on the current page.
  let followChapters = false;
  const figure = new VolvelleFigure(container, {
    id: lesson.id,
    scenes: chapters,
    activeSceneId: chapter.id,
    concepts,
    presentation: "lesson",
    stageLayout: "primary-aside",
    fit: "contain",
    onSceneChange(id) {
      setFollow(false);
      selectChapter(id);
    },
    onReset() {
      setFollow(false);
      store.reset();
      draw();
    },
    onSyncToLive() {
      store.syncToLive();
      draw();
    },
  });
  const render = lesson.setup(figure, edit);
  const sliders = (Object.keys(controls) as K[]).map((id) => {
    const options = controls[id];
    const digits = options.step === 1 ? 0 : options.step === 0.1 ? 1 : 2;
    const slider = figure.slider({
      id,
      ...options,
      value: store.getState().values[id],
      formatValue:
        options.format ?? ((v) => `${Number(v.toFixed(digits))} ${options.unit ?? ""}`.trim()),
      onChange: (value) => {
        beginEdit();
        store.setValue(id, value);
        draw();
      },
    });
    return { id, slider };
  });

  const scenarios = chapters.flatMap((scene) => {
    if (!scene.presets) return [];
    const options = Object.entries(scene.presets).map(([label, values]) => ({
      id: label,
      label,
      values,
    }));
    const bar = figure.presetBar<Record<K, number>>(options, edit);
    bar.element.hidden = scene !== chapter;
    return [{ scene, bar }];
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
  action("Reset", () => figure.resetExperiment());
  const sync = action("Sync to Live", () => figure.syncToLive());
  const follow = action("Follow Live", () => setFollow(!followChapters));
  follow.setAttribute("aria-pressed", "false");

  function setFollow(engaged: boolean) {
    followChapters = engaged;
    follow.setAttribute("aria-pressed", String(engaged));
    if (engaged && live) {
      figure.syncToLive();
      selectChapter(lesson.flightChapter(live));
    }
  }

  function beginEdit() {
    figure.closeConcept();
    setFollow(false);
    // Keep the conditions of a manually adjusted experiment fixed together.
    if (!startsLive && store.getState().followLive) store.setFollowLive(false);
  }

  function edit(changes: Partial<Record<K, number>>) {
    beginEdit();
    store.setValues(changes);
    draw();
  }

  function selectChapter(id: string) {
    const next = chapters.find((c) => c.id === id);
    if (!next || next === chapter) return;
    chapter = next;
    for (const { scene, bar } of scenarios) bar.element.hidden = scene !== chapter;
    figure.update({ activeSceneId: id });
    draw();
    onChapter(id);
  }

  function updateSync() {
    sync.disabled = !chapter.controls.some((key) => inputs?.[key] !== undefined);
  }

  function draw() {
    updateSync();
    const { values } = store.getState();
    for (const { id, slider } of sliders) {
      if (chapter.controls.includes(id)) slider.update({ value: values[id] });
    }
    render(chapter, values, live);
  }

  draw();
  return {
    update(next: L | undefined) {
      live = next;
      follow.disabled = !live;
      inputs = live ? lesson.liveValues(live) : undefined;
      const before = store.getState();
      store.setLiveValues(inputs ?? null);

      const target = followChapters && live ? lesson.flightChapter(live) : chapter.id;
      if (target !== chapter.id) {
        figure.closeConcept();
        selectChapter(target);
      } else if (before !== store.getState() || lesson.liveReadouts.includes(chapter.id)) draw();
      else updateSync();
    },
    dispose() {
      figure.dispose();
    },
  };
}
