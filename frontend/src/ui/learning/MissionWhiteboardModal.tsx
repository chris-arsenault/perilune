import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { ArconisViewer, type ViewerHandle, type ViewerPatchMap } from "arconis/viewer";
import type { ObservatorySnapshot } from "../../contracts";
import { ModalDialog } from "../ModalDialog";
import { LaunchWindowLab } from "./LaunchWindowLab";
import {
  buildMissionWhiteboardPatches,
  type MissionWhiteboardBindingResult,
} from "./missionWhiteboardBindings";
import { RocketEquationLab } from "./RocketEquationLab";
import {
  APOLLO11_WHITEBOARD_SOURCE,
  INTERACTIVE_CONCEPT_IDS,
  WHITEBOARD_SLIDES,
  expandWhiteboardBrightIds,
  getWhiteboardConcept,
} from "./whiteboardSource";
import type { LearningLabId, WhiteboardConceptMeta } from "./whiteboardTypes";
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
  return `${snapshot.stage.id}:${snapshot.phase}:${snapshot.mission?.activeLeg ?? ""}`;
}

interface ThrottledWhiteboardState {
  readonly binding: MissionWhiteboardBindingResult;
  readonly committedSnapshot: ObservatorySnapshot | null;
}

/**
 * Throttles live simulation snapshots to ~4 Hz (250 ms) while committing immediately
 * on first mount or any mission stage/phase/leg transition.
 */
function useThrottledWhiteboardBinding(
  snapshot: ObservatorySnapshot | null
): ThrottledWhiteboardState {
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

  const binding = useMemo(
    () => buildMissionWhiteboardPatches(committedSnapshot),
    [committedSnapshot]
  );

  return { binding, committedSnapshot };
}

/**
 * Full dark-blueprint Mission Whiteboard modal combining the live-patched Arconis
 * Apollo 11 diagram, guided walkthrough stepper, concept inspector, and interactive
 * Rocket Equation & Launch/TLI Window mini-calculators.
 */
export function MissionWhiteboardModal({ snapshot, phone, onClose }: MissionWhiteboardModalProps) {
  const { binding, committedSnapshot } = useThrottledWhiteboardBinding(snapshot);
  // Compile-time structural compatibility verification with arconis/viewer
  const viewerPatches: ViewerPatchMap = binding.patches;

  const viewerHandleRef = useRef<ViewerHandle | null>(null);
  const [viewerReadyCount, setViewerReadyCount] = useState(0);
  const [slideIndex, setSlideIndex] = useState(0);
  const [slideDimmingActive, setSlideDimmingActive] = useState(false);
  const [brightIds, setBrightIds] = useState<readonly string[] | null>(null);
  const [followLive, setFollowLive] = useState(false);
  const [selectedConcept, setSelectedConcept] = useState<WhiteboardConceptMeta | null>(null);
  const [labOpen, setLabOpen] = useState(false);
  const [activeLab, setActiveLab] = useState<LearningLabId>(binding.recommendedLab);
  const [mobilePane, setMobilePane] = useState<"BOARD" | "LAB">("BOARD");

  const activeSlide = WHITEBOARD_SLIDES[slideIndex] ?? WHITEBOARD_SLIDES[0];

  const handleViewerReady = useCallback((handle: ViewerHandle | null) => {
    viewerHandleRef.current = handle;
    if (handle) {
      setViewerReadyCount((count) => count + 1);
    }
  }, []);

  // Automatically fly to the live active sequence block while Follow Live is engaged
  useEffect(() => {
    if (!followLive) {
      return;
    }
    viewerHandleRef.current?.flyTo(binding.activeSequenceId, { fill: 0.72, animate: true });
  }, [followLive, binding.activeSequenceId, viewerReadyCount]);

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

  const goToWalkthroughSlide = useCallback((index: number) => {
    const count = WHITEBOARD_SLIDES.length;
    const normalized = ((index % count) + count) % count;
    const slide = WHITEBOARD_SLIDES[normalized];
    // Slide 1 Overview clears dimming so the full whiteboard shines at 100% brightness;
    // slides 2..7 expand frame IDs to include all child items for ArconisViewer's per-item bright set.
    const nextBright: readonly string[] | null =
      normalized === 0 ? null : expandWhiteboardBrightIds(slide.focusIds);

    setFollowLive(false);
    setSelectedConcept(null);
    setSlideIndex(normalized);
    setSlideDimmingActive(normalized !== 0);
    setBrightIds(nextBright);
    viewerHandleRef.current?.goToSlide(slide.deck, normalized, { animate: true });
  }, []);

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
      const concept = getWhiteboardConcept(itemId);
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
    [brightIds]
  );

  const handleFocusSelectedConcept = useCallback(() => {
    if (!selectedConcept) {
      return;
    }
    const focusGroup = expandWhiteboardBrightIds([
      selectedConcept.id,
      ...selectedConcept.relatedIds,
    ]);
    setFollowLive(false);
    setSlideDimmingActive(false);
    setBrightIds(focusGroup);
    viewerHandleRef.current?.flyToItems(focusGroup, { fill: 0.82, animate: true });
  }, [selectedConcept]);

  const handleOpenLab = useCallback(
    (lab: LearningLabId) => {
      setActiveLab(lab);
      if (phone) {
        setMobilePane("LAB");
      } else {
        setLabOpen(true);
      }
    },
    [phone]
  );

  const handleDismissConcept = useCallback(() => {
    setSelectedConcept(null);
    if (!slideDimmingActive) {
      setBrightIds(null);
    }
  }, [slideDimmingActive]);

  const showCanvas = !phone || mobilePane === "BOARD";
  const showLab = phone ? mobilePane === "LAB" : labOpen;

  return (
    <ModalDialog
      labelledBy="whiteboard-title"
      className={`obs-whiteboard-modal ${phone ? "is-phone" : ""}`}
      testId="mission-whiteboard-modal"
      onClose={onClose}
    >
      {/* Header & Controls Bar */}
      <header className="wb-header">
        <div className="wb-title-block">
          <h1 id="whiteboard-title" className="wb-title">
            MISSION WHITEBOARD · APOLLO 11
          </h1>
          <span className="wb-subtitle">MODULE 01 · BLOCK NOTATION</span>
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
              {slideIndex + 1} / {WHITEBOARD_SLIDES.length} ·{" "}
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
              LAB: ROCKET EQ / WINDOWS
            </button>
          )}

          <button type="button" className="obs-btn" onClick={onClose} data-testid="wb-close">
            CLOSE
          </button>
        </div>
      </header>

      {/* Phone BOARD / LAB Switcher */}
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
            LAB: ROCKET EQ &amp; WINDOWS
          </button>
        </div>
      )}

      {/* Main Split Body */}
      <div className="wb-body">
        {showCanvas && (
          <div className="wb-canvas-pane">
            <div className="wb-viewer-wrap">
              <ArconisViewer
                source={APOLLO11_WHITEBOARD_SOURCE}
                theme="dark"
                showGrid={true}
                height="100%"
                hideSlideFrames={true}
                className="wb-viewer"
                title="Apollo 11 Mission & Vehicle Block Whiteboard"
                patches={viewerPatches}
                brightIds={brightIds}
                interactiveIds={INTERACTIVE_CONCEPT_IDS}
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
                        {selectedConcept.recommendedLab === "rocket"
                          ? "OPEN ROCKET EQ LAB"
                          : "OPEN LAUNCH WINDOW LAB"}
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
                <span>
                  Click any mission block, vehicle stage, or physics card to inspect · Drag to pan ·
                  Ctrl+Scroll to zoom
                </span>
                <span className="wb-hint-live">LIVE BLOCK: {binding.activeSequenceId}</span>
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
            <div
              className="wb-lab-tabs"
              role="tablist"
              aria-label="Interactive Physics Calculators"
            >
              <button
                type="button"
                role="tab"
                aria-selected={activeLab === "rocket"}
                className={`wb-lab-tab ${activeLab === "rocket" ? "is-active" : ""}`}
                onClick={() => setActiveLab("rocket")}
                data-testid="wb-lab-tab-rocket"
              >
                ROCKET EQUATION
              </button>
              <button
                type="button"
                role="tab"
                aria-selected={activeLab === "window"}
                className={`wb-lab-tab ${activeLab === "window" ? "is-active" : ""}`}
                onClick={() => setActiveLab("window")}
                data-testid="wb-lab-tab-window"
              >
                LAUNCH &amp; TLI WINDOWS
              </button>
            </div>

            <div className="wb-lab-scroll" role="tabpanel">
              {activeLab === "rocket" ? (
                <RocketEquationLab snapshot={committedSnapshot} />
              ) : (
                <LaunchWindowLab snapshot={committedSnapshot} />
              )}
            </div>
          </aside>
        )}
      </div>
    </ModalDialog>
  );
}

export default MissionWhiteboardModal;
