import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { ArconisViewer, type ViewerHandle, type ViewerPatchMap } from "arconis/viewer";
import type { ObservatorySnapshot } from "../../contracts";
import { ModalDialog } from "../ModalDialog";
import { AgcExecLab } from "./AgcExecLab";
import { MissionPlate } from "./mission/MissionPlate";
import { ReentryCorridorLab } from "./ReentryCorridorLab";
import { RendezvousPhasingLab } from "./RendezvousPhasingLab";

import {
  WHITEBOARD_MODULES,
  getWhiteboardModule,
  recommendWhiteboardModuleForSnapshot,
  type ArconisModule,
} from "./whiteboardRegistry";
import type { LearningLabId, WhiteboardConceptMeta, WhiteboardModuleId } from "./whiteboardTypes";
import "./whiteboard.css";

export interface MissionWhiteboardModalProps {
  snapshot: ObservatorySnapshot | null;
  phone: boolean;
  onClose: () => void;
}

const WHITEBOARD_PATCH_THROTTLE_MS = 250;

function stripSlideNumberPrefix(title: string): string {
  return title.replace(/^\d+\s*·\s*/, "");
}

function getSnapshotPhaseKey(snapshot: ObservatorySnapshot | null): string {
  if (!snapshot) {
    return "NULL";
  }
  return `${snapshot.stage.id}:${snapshot.phase}:${snapshot.mission?.activeLeg ?? ""}:${snapshot.agc.dsky.alarmCode ?? ""}`;
}

function getOpenLabButtonLabel(lab: LearningLabId): string {
  switch (lab) {
    case "agc-exec":
      return "OPEN 1202 & DAP LAB";
    case "rendezvous-phasing":
      return "OPEN COELLIPTIC & TPI LAB";
    case "reentry-corridor":
      return "OPEN REENTRY CORRIDOR LAB";
  }
}

function renderLabPanel(labId: LearningLabId, snapshot: ObservatorySnapshot | null) {
  switch (labId) {
    case "agc-exec":
      return <AgcExecLab snapshot={snapshot} />;
    case "rendezvous-phasing":
      return <RendezvousPhasingLab snapshot={snapshot} />;
    case "reentry-corridor":
      return <ReentryCorridorLab snapshot={snapshot} />;
  }
}

interface ThrottledWhiteboardState {
  readonly committedSnapshot: ObservatorySnapshot | null;
}

/**
 * Throttles live simulation snapshots to ~4 Hz (250 ms) while committing immediately
 * on first mount or any mission stage/phase/leg/alarm transition. Only computes patches
 * for the currently active module and recomputes immediately when `activeModule` switches.
 */
function useThrottledSnapshot(snapshot: ObservatorySnapshot | null): ThrottledWhiteboardState {
  const [committedSnapshot, setCommittedSnapshot] = useState<ObservatorySnapshot | null>(snapshot);
  const latestSnapshotRef = useRef<ObservatorySnapshot | null>(snapshot);
  const lastCommitMsRef = useRef<number | null>(null);
  const lastPhaseKeyRef = useRef<string>(getSnapshotPhaseKey(snapshot));
  const timerRef = useRef<number | null>(null);

  latestSnapshotRef.current = snapshot;

  useEffect(() => {
    const phaseKey = getSnapshotPhaseKey(snapshot);
    const now = performance.now();
    const phaseChanged = phaseKey !== lastPhaseKeyRef.current;
    const elapsed = lastCommitMsRef.current === null ? Infinity : now - lastCommitMsRef.current;

    if (phaseChanged || elapsed >= WHITEBOARD_PATCH_THROTTLE_MS) {
      if (timerRef.current !== null) {
        window.clearTimeout(timerRef.current);
        timerRef.current = null;
      }
      lastPhaseKeyRef.current = phaseKey;
      lastCommitMsRef.current = now;
      setCommittedSnapshot(snapshot);
      return;
    }

    if (timerRef.current === null) {
      const waitMs = Math.max(16, WHITEBOARD_PATCH_THROTTLE_MS - elapsed);
      timerRef.current = window.setTimeout(() => {
        timerRef.current = null;
        lastPhaseKeyRef.current = getSnapshotPhaseKey(latestSnapshotRef.current);
        lastCommitMsRef.current = performance.now();
        setCommittedSnapshot(latestSnapshotRef.current);
      }, waitMs);
    }
  }, [snapshot]);

  useEffect(() => {
    return () => {
      if (timerRef.current !== null) {
        window.clearTimeout(timerRef.current);
        timerRef.current = null;
      }
    };
  }, []);

  return { committedSnapshot };
}

export function MissionWhiteboardModal({ snapshot, phone, onClose }: MissionWhiteboardModalProps) {
  const [activeModuleId, setActiveModuleId] = useState<WhiteboardModuleId>("mission");
  const activeModule = useMemo(() => getWhiteboardModule(activeModuleId), [activeModuleId]);

  const { committedSnapshot } = useThrottledSnapshot(snapshot);

  const recommendedModuleId = useMemo(
    () => recommendWhiteboardModuleForSnapshot(committedSnapshot),
    [committedSnapshot]
  );

  const [labOpen, setLabOpen] = useState(false);
  const [mobilePane, setMobilePane] = useState<"BOARD" | "LAB">("BOARD");
  const lessonSelect = (
    <select
      className="wb-module-select"
      aria-label="Choose lesson"
      value={activeModule.id}
      onChange={(e) => setActiveModuleId(e.target.value as WhiteboardModuleId)}
      data-testid="wb-module-select"
    >
      {WHITEBOARD_MODULES.map((mod) => {
        const isRecommended = mod.id === recommendedModuleId;
        return (
          <option key={mod.id} value={mod.id}>
            {mod.numberLabel} {phone ? mod.title.toUpperCase() : mod.title}
            {isRecommended ? " · LIVE NOW" : ""}
          </option>
        );
      })}
    </select>
  );
  const modules = (
    <>
      {/* Multi-Module Learning Studio Switcher */}
      {!phone ? (
        <nav
          className="wb-module-bar"
          role="tablist"
          aria-label="Learning Whiteboard Modules"
          data-testid="wb-module-bar"
        >
          {WHITEBOARD_MODULES.map((mod) => {
            const isActive = mod.id === activeModule.id;
            const isRecommended = mod.id === recommendedModuleId;
            return (
              <button
                key={mod.id}
                type="button"
                role="tab"
                aria-selected={isActive}
                className={`wb-module-tab ${isActive ? "is-active" : ""} ${isRecommended ? "is-recommended" : ""}`}
                onClick={() => setActiveModuleId(mod.id)}
                data-testid={`wb-module-tab-${mod.id}`}
              >
                <span className="wb-module-tab-num">{mod.numberLabel}</span>
                <span className="wb-module-tab-title">{mod.title.toUpperCase()}</span>
                {isRecommended && (
                  <span
                    className={`wb-module-live-tag ${isActive ? "is-current" : ""}`}
                    data-testid={`wb-module-live-${mod.id}`}
                  >
                    LIVE NOW
                  </span>
                )}
              </button>
            );
          })}
        </nav>
      ) : (
        <div className="wb-module-bar wb-module-bar--phone" data-testid="wb-module-bar">
          {lessonSelect}
        </div>
      )}
    </>
  );
  return (
    <ModalDialog
      labelledBy="whiteboard-title"
      className={`obs-whiteboard-modal ${phone ? "is-phone" : ""}`}
      testId="mission-whiteboard-modal"
      onClose={onClose}
    >
      {activeModule.id === "mission" ? (
        <>
          <header className="mission-header">
            <h1 className="wb-title" id="whiteboard-title" aria-label={activeModule.fullTitle}>
              {phone ? activeModule.fullTitle : "Apollo 11"}
            </h1>
            {!phone && lessonSelect}
            <button type="button" className="obs-btn" onClick={onClose} data-testid="wb-close">
              CLOSE
            </button>
          </header>
          {phone && modules}
          <MissionPlate snapshot={committedSnapshot} />
        </>
      ) : (
        <DiagramBoard
          key={activeModule.id}
          activeModule={activeModule}
          committedSnapshot={committedSnapshot}
          phone={phone}
          onClose={onClose}
          labOpen={labOpen}
          setLabOpen={setLabOpen}
          mobilePane={mobilePane}
          setMobilePane={setMobilePane}
        >
          {modules}
        </DiagramBoard>
      )}
    </ModalDialog>
  );
}

function DiagramBoard({
  activeModule,
  committedSnapshot,
  phone,
  onClose,
  children,
  labOpen,
  setLabOpen,
  mobilePane,
  setMobilePane,
}: {
  activeModule: ArconisModule;
  committedSnapshot: ObservatorySnapshot | null;
  phone: boolean;
  onClose: () => void;
  children: React.ReactNode;
  labOpen: boolean;
  setLabOpen: React.Dispatch<React.SetStateAction<boolean>>;
  mobilePane: "BOARD" | "LAB";
  setMobilePane: (pane: "BOARD" | "LAB") => void;
}) {
  const binding = useMemo(
    () => activeModule.buildBinding(committedSnapshot),
    [activeModule, committedSnapshot]
  );
  const viewerPatches: ViewerPatchMap = binding.patches;
  const viewerHandleRef = useRef<ViewerHandle | null>(null);
  const [viewerReadyCount, setViewerReadyCount] = useState(0);
  const [slideIndex, setSlideIndex] = useState(0);
  const [slideDimmingActive, setSlideDimmingActive] = useState(false);
  const [brightIds, setBrightIds] = useState<readonly string[] | null>(null);
  const [followLive, setFollowLive] = useState(false);
  const [selectedConcept, setSelectedConcept] = useState<WhiteboardConceptMeta | null>(null);

  const [activeLab, setActiveLab] = useState<LearningLabId>(() => binding.recommendedLab);

  const activeSlide = activeModule.slides[slideIndex] ?? activeModule.slides[0];

  const handleViewerReady = useCallback((handle: ViewerHandle | null) => {
    viewerHandleRef.current = handle;
    if (handle) {
      setViewerReadyCount((count) => count + 1);
    }
  }, []);

  // Automatically fly to the live active focus block while Follow Live is engaged
  useEffect(() => {
    if (!followLive) {
      return;
    }
    viewerHandleRef.current?.flyTo(binding.activeFocusId, { fill: 0.72, animate: true });
  }, [followLive, binding.activeFocusId, viewerReadyCount]);

  const handleOverviewFit = useCallback(() => {
    setFollowLive(false);
    setSelectedConcept(null);
    setSlideIndex(0);
    setSlideDimmingActive(false);
    setBrightIds(null);
    viewerHandleRef.current?.fit();
  }, []);

  const handleToggleFollowLive = useCallback(() => {
    const next = !followLive;
    setFollowLive(next);
    if (next) {
      setSlideDimmingActive(false);
      setBrightIds(null);
    }
  }, [followLive]);

  const goToWalkthroughSlide = useCallback(
    (index: number) => {
      const count = activeModule.slides.length;
      const normalized = ((index % count) + count) % count;
      const slide = activeModule.slides[normalized];
      // Slide 1 Overview clears dimming so the full whiteboard shines at 100% brightness;
      // slides 2..N expand frame IDs to include all child items for ArconisViewer's bright set.
      const nextBright: readonly string[] | null =
        normalized === 0 ? null : activeModule.expandBrightIds(slide.focusIds);

      setFollowLive(false);
      setSelectedConcept(null);
      setSlideIndex(normalized);
      setSlideDimmingActive(normalized !== 0);
      setBrightIds(nextBright);
      viewerHandleRef.current?.goToSlide(slide.deck, normalized, { animate: true });
    },
    [activeModule]
  );

  const handleSlidePillClick = useCallback(() => {
    if (slideDimmingActive) {
      setSlideDimmingActive(false);
      setBrightIds(null);
      return;
    }
    goToWalkthroughSlide(slideIndex);
  }, [slideDimmingActive, goToWalkthroughSlide, slideIndex]);

  const handleItemClick = useCallback(
    (itemId: string) => {
      const concept = activeModule.getConcept(itemId);
      const targetId = concept?.id ?? itemId;
      setFollowLive(false);
      if (concept) {
        setSelectedConcept(concept);
      }
      if (brightIds !== null && !brightIds.includes(targetId) && !brightIds.includes(itemId)) {
        setSlideDimmingActive(false);
        setBrightIds(null);
      }
      viewerHandleRef.current?.flyTo(targetId, { fill: 0.72, animate: true });
    },
    [activeModule, brightIds]
  );

  const handleFocusSelectedConcept = useCallback(() => {
    if (!selectedConcept) {
      return;
    }
    const focusGroup = activeModule.expandBrightIds([
      selectedConcept.id,
      ...selectedConcept.relatedIds,
    ]);
    setFollowLive(false);
    setSlideDimmingActive(false);
    setBrightIds(focusGroup);
    viewerHandleRef.current?.flyToItems(focusGroup, { fill: 0.82, animate: true });
  }, [activeModule, selectedConcept]);

  const handleOpenLab = useCallback(
    (lab: LearningLabId) => {
      setActiveLab(lab);
      if (phone) {
        setMobilePane("LAB");
      } else {
        setLabOpen(true);
      }
    },
    [phone, setLabOpen, setMobilePane]
  );

  const handleDismissConcept = useCallback(() => {
    setSelectedConcept(null);
    if (!slideDimmingActive) {
      setBrightIds(null);
    }
  }, [slideDimmingActive]);

  const resolvedLabId: LearningLabId = activeModule.labs.some((lab) => lab.id === activeLab)
    ? activeLab
    : activeModule.defaultLab;

  const desktopLabButtonLabel =
    activeModule.labs.length > 1
      ? `LAB: ${activeModule.labs.map((lab) => lab.shortLabel).join(" / ")}`
      : `LAB: ${activeModule.labs[0]?.label ?? "INTERACTIVE LAB"}`;

  const mobileLabTabLabel =
    activeModule.labs.length > 1
      ? `LAB: ${activeModule.labs.map((lab) => lab.shortLabel).join(" & ")}`
      : `LAB: ${activeModule.labs[0]?.shortLabel ?? "LAB"}`;

  const showCanvas = !phone || mobilePane === "BOARD";
  const showLab = phone ? mobilePane === "LAB" : labOpen;

  return (
    <>
      {/* Header & Controls Bar */}
      <header className="wb-header">
        <div className="wb-title-block">
          <h1 id="whiteboard-title" className="wb-title">
            {activeModule.fullTitle}
          </h1>
          <span className="wb-subtitle">{activeModule.subtitle}</span>
        </div>

        <div className="wb-controls">
          <button
            type="button"
            className="obs-btn"
            onClick={handleOverviewFit}
            data-testid="wb-btn-fit"
          >
            OVERVIEW / FIT
          </button>

          <button
            type="button"
            className={`obs-btn wb-btn-follow ${followLive ? "is-active" : ""}`}
            aria-pressed={followLive}
            onClick={handleToggleFollowLive}
            data-testid="wb-btn-follow"
          >
            {followLive ? "FOLLOW LIVE: ON" : "FOLLOW LIVE"}
          </button>

          <div
            className="wb-walkthrough"
            role="group"
            aria-label="Mission Walkthrough Stepper"
            data-testid="wb-walkthrough"
          >
            <button
              type="button"
              className="obs-btn wb-slide-nav-btn"
              aria-label="Previous walkthrough slide"
              onClick={() => goToWalkthroughSlide(slideIndex - 1)}
              data-testid="wb-slide-prev"
            >
              ◀
            </button>
            <button
              type="button"
              className={`obs-btn wb-slide-pill ${slideDimmingActive ? "is-dimming" : ""}`}
              aria-pressed={slideDimmingActive}
              onClick={handleSlidePillClick}
              title={activeSlide.subtitle}
              data-testid="wb-slide-pill"
            >
              {slideIndex + 1} / {activeModule.slides.length} ·{" "}
              {stripSlideNumberPrefix(activeSlide.title)}
            </button>
            <button
              type="button"
              className="obs-btn wb-slide-nav-btn"
              aria-label="Next walkthrough slide"
              onClick={() => goToWalkthroughSlide(slideIndex + 1)}
              data-testid="wb-slide-next"
            >
              ▶
            </button>
          </div>

          {!phone && (
            <button
              type="button"
              className={`obs-btn wb-btn-lab ${labOpen ? "is-active" : ""}`}
              aria-expanded={labOpen}
              onClick={() => setLabOpen((prev) => !prev)}
              data-testid="wb-btn-lab"
            >
              {desktopLabButtonLabel}
            </button>
          )}

          <button type="button" className="obs-btn" onClick={onClose} data-testid="wb-close">
            CLOSE
          </button>
        </div>
      </header>
      {children} {/* Phone BOARD / LAB Switcher */}
      {phone && (
        <div className="wb-mobile-switcher" role="tablist" aria-label="Whiteboard View">
          <button
            type="button"
            role="tab"
            aria-selected={mobilePane === "BOARD"}
            className={`obs-btn wb-mobile-tab ${mobilePane === "BOARD" ? "is-active" : ""}`}
            onClick={() => setMobilePane("BOARD")}
            data-testid="wb-mobile-tab-board"
          >
            BOARD
          </button>
          <button
            type="button"
            role="tab"
            aria-selected={mobilePane === "LAB"}
            className={`obs-btn wb-mobile-tab ${mobilePane === "LAB" ? "is-active" : ""}`}
            onClick={() => setMobilePane("LAB")}
            data-testid="wb-mobile-tab-lab"
          >
            {mobileLabTabLabel}
          </button>
        </div>
      )}
      {/* Main Split Body */}
      <div className="wb-body">
        {showCanvas && (
          <div className="wb-canvas-pane">
            <div className="wb-viewer-wrap">
              <ArconisViewer
                source={activeModule.source}
                theme="dark"
                showGrid={true}
                height="100%"
                hideSlideFrames={true}
                className="wb-viewer"
                title={activeModule.fullTitle}
                patches={viewerPatches}
                brightIds={brightIds}
                interactiveIds={activeModule.interactiveIds}
                onItemClick={handleItemClick}
                onReady={handleViewerReady}
              />
            </div>

            {selectedConcept ? (
              <section
                className="wb-concept-strip"
                aria-label="Selected Concept Inspector"
                data-testid="wb-concept-inspector"
              >
                <div className="wb-concept-head">
                  <span
                    className={`wb-concept-badge wb-concept-badge--${selectedConcept.category}`}
                  >
                    {selectedConcept.category}
                  </span>
                  <h2 className="wb-concept-title">{selectedConcept.title}</h2>
                  <div className="wb-concept-actions">
                    <button
                      type="button"
                      className="obs-btn"
                      onClick={handleFocusSelectedConcept}
                      data-testid="wb-concept-focus"
                    >
                      FOCUS ON BOARD
                    </button>
                    {selectedConcept.recommendedLab && (
                      <button
                        type="button"
                        className="obs-btn wb-btn-cyan"
                        onClick={() => handleOpenLab(selectedConcept.recommendedLab!)}
                        data-testid="wb-concept-open-lab"
                      >
                        {getOpenLabButtonLabel(selectedConcept.recommendedLab)}
                      </button>
                    )}
                    <button
                      type="button"
                      className="obs-btn wb-concept-dismiss"
                      aria-label="Dismiss concept inspector"
                      onClick={handleDismissConcept}
                      data-testid="wb-concept-dismiss"
                    >
                      ×
                    </button>
                  </div>
                </div>
                <p className="wb-concept-summary">{selectedConcept.summary}</p>
                <p className="wb-concept-detail">{selectedConcept.detail}</p>
                <div className="wb-concept-takeaway">
                  <strong>KEY TAKEAWAY:</strong> {selectedConcept.keyTakeaway}
                </div>
              </section>
            ) : (
              <div className="wb-hint-bar" data-testid="wb-hint-bar">
                <span>{activeModule.hintText}</span>
                <span className="wb-hint-live" data-testid="wb-hint-live">
                  LIVE FOCUS: {binding.activeFocusId}
                </span>
              </div>
            )}
          </div>
        )}

        {showLab && (
          <aside
            className="wb-lab-drawer"
            aria-label="Interactive Mission Physics Labs"
            data-testid="wb-lab-drawer"
          >
            {activeModule.labs.length > 1 ? (
              <div
                className="wb-lab-tabs"
                role="tablist"
                aria-label="Interactive Physics Calculators"
              >
                {activeModule.labs.map((lab) => (
                  <button
                    key={lab.id}
                    type="button"
                    role="tab"
                    aria-selected={resolvedLabId === lab.id}
                    className={`wb-lab-tab ${resolvedLabId === lab.id ? "is-active" : ""}`}
                    onClick={() => setActiveLab(lab.id)}
                    data-testid={`wb-lab-tab-${lab.id}`}
                  >
                    {lab.label}
                  </button>
                ))}
              </div>
            ) : (
              <div
                className="wb-lab-single-header"
                data-testid={`wb-lab-tab-${activeModule.labs[0].id}`}
              >
                <span className="wb-lab-single-num">MODULE {activeModule.numberLabel} LAB</span>
                <span className="wb-lab-single-title">{activeModule.labs[0].label}</span>
              </div>
            )}

            <div
              className="wb-lab-scroll"
              role={activeModule.labs.length > 1 ? "tabpanel" : undefined}
            >
              {renderLabPanel(resolvedLabId, committedSnapshot)}
            </div>
          </aside>
        )}
      </div>
    </>
  );
}

export default MissionWhiteboardModal;
