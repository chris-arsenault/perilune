import { useEffect, useMemo, useRef, useState } from "react";
import type { ObservatorySnapshot } from "../../contracts";
import { ModalDialog } from "../ModalDialog";

import { FlightPlate } from "./FlightPlate";
import {
  WHITEBOARD_MODULES,
  getWhiteboardModule,
  recommendWhiteboardModuleForSnapshot,
  type WhiteboardModuleId,
} from "./whiteboardRegistry";
import "./whiteboard.css";

export interface MissionWhiteboardModalProps {
  snapshot: ObservatorySnapshot | null;
  phone: boolean;
  onClose: () => void;
}

const SNAPSHOT_THROTTLE_MS = 250;

function getSnapshotPhaseKey(snapshot: ObservatorySnapshot | null): string {
  if (!snapshot) {
    return "NULL";
  }
  return `${snapshot.stage.id}:${snapshot.phase}:${snapshot.mission?.activeLeg ?? ""}:${snapshot.agc.dsky.alarmCode ?? ""}`;
}

interface ThrottledWhiteboardState {
  readonly committedSnapshot: ObservatorySnapshot | null;
}

/**
 * Throttles live simulation snapshots to ~4 Hz (250 ms) while committing immediately
 * on first mount or any mission stage/phase/leg/alarm transition.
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

    if (phaseChanged || elapsed >= SNAPSHOT_THROTTLE_MS) {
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
      const waitMs = Math.max(16, SNAPSHOT_THROTTLE_MS - elapsed);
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
  return (
    <ModalDialog
      labelledBy="whiteboard-title"
      className={`obs-whiteboard-modal ${phone ? "is-phone" : ""}`}
      testId="mission-whiteboard-modal"
      onClose={onClose}
    >
      <header className="mission-header">
        <h1
          className="wb-title"
          id="whiteboard-title"
          aria-label={`APOLLO 11 · ${activeModule.title.toUpperCase()}`}
        >
          {phone ? `APOLLO 11 · ${activeModule.title.toUpperCase()}` : "Apollo 11"}
        </h1>
        {!phone && lessonSelect}
        <button type="button" className="obs-btn" onClick={onClose} data-testid="wb-close">
          CLOSE
        </button>
      </header>
      {phone && <div className="wb-module-bar--phone">{lessonSelect}</div>}
      <FlightPlate key={activeModule.id} id={activeModule.id} snapshot={committedSnapshot} />
    </ModalDialog>
  );
}
export default MissionWhiteboardModal;
