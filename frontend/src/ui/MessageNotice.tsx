import { useRef } from "react";
import type { ReceivedMessageView } from "../contracts";
import { describeMessage, duration, eventLabel } from "./messageText";

/** Says that a message has arrived. The container stays, so that screen readers hear of it. */
export function MessageNotice({
  notice,
  nowSec,
  onRead,
  onDismiss,
}: {
  notice: ReceivedMessageView | null;
  nowSec: number;
  onRead: () => void;
  onDismiss: () => void;
}) {
  // Wording fixed on arrival: a running countdown would be read out again and again
  const text = useRef<{ id: string; text: string } | null>(null);
  if (notice && text.current?.id !== notice.id) {
    text.current = { id: notice.id, text: noticeText(notice, nowSec) };
  }
  return (
    <div className="obs-msg-notice-slot" role="status" data-testid="message-notice-slot">
      {notice && (
        <div className="obs-msg-notice" data-testid="message-notice">
          <span className="obs-msg-notice-text">{text.current?.text}</span>
          <button
            type="button"
            className="obs-btn obs-btn--amber"
            onClick={onRead}
            data-testid="message-notice-read"
          >
            READ
          </button>
          <button
            type="button"
            className="obs-btn"
            onClick={onDismiss}
            aria-label="Dismiss notice"
            data-testid="message-notice-dismiss"
          >
            ×
          </button>
        </div>
      )}
    </div>
  );
}

function noticeText({ message, tasks, eventSec }: ReceivedMessageView, nowSec: number): string {
  const { title } = describeMessage(message);
  if (tasks.length === 0 || eventSec === null || eventSec <= nowSec) {
    return `Mission Control: ${title}`;
  }
  const event = eventLabel(message).toLowerCase();
  return `Mission Control: ${title}, ${event} in ${duration(eventSec - nowSec)}`;
}

/** How many messages have not been opened yet, on the tab that opens them. */
export function UnreadBadge({ count = 0 }: { count?: number }) {
  if (count === 0) return null;
  return (
    <span className="obs-msg-badge" data-testid="message-unread">
      {count}
      <span className="obs-visually-hidden"> new</span>
    </span>
  );
}
