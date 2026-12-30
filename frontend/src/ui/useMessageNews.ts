import { useCallback, useEffect, useRef, useState } from "react";
import type { ReceivedMessageView } from "../contracts";

/** How long a notice stays up. The count on the tab stays until the messages are opened. */
const NOTICE_MS = 12_000;

const NONE: readonly ReceivedMessageView[] = [];

/** Keeps track of which messages have been in view. Those aboard from the start are not news. */
export function useMessageNews(messages: readonly ReceivedMessageView[] = NONE, inView: boolean) {
  const [seen, setSeen] = useState(0);
  const [notice, setNotice] = useState<ReceivedMessageView | null>(null);
  const last = useRef<{ firstId?: string; count: number }>({ count: 0 });

  useEffect(() => {
    const { firstId, count } = last.current;
    last.current = { firstId: messages[0]?.id, count: messages.length };
    const sameFlight = messages[0]?.id === firstId && messages.length >= count;
    const known = sameFlight ? count : messages.filter((m) => m.receivedSec === null).length;
    if (inView) {
      setSeen(messages.length);
      setNotice(null);
      return;
    }
    if (!sameFlight) setSeen(known);
    if (!sameFlight || messages.length > known) setNotice(messages.slice(known).at(-1) ?? null);
  }, [messages, inView]);

  useEffect(() => {
    if (!notice) return;
    const timer = window.setTimeout(() => setNotice(null), NOTICE_MS);
    return () => window.clearTimeout(timer);
  }, [notice]);

  const dismiss = useCallback(() => setNotice(null), []);
  return { unread: Math.max(0, messages.length - seen), notice, dismiss };
}
