/**
 * Extract a map of every declared `frame` ID to its direct child item IDs
 * from raw Arconis canvas source (ignoring comments and `"""` multiline strings).
 */
export function extractWhiteboardFrameChildren(
  source: string
): Readonly<Record<string, readonly string[]>> {
  const childrenByFrame = new Map<string, string[]>();
  const frameStack: string[] = [];
  let inRawMultiline = false;

  for (const rawLine of source.split("\n")) {
    const trimmed = rawLine.trim();
    if (inRawMultiline) {
      if (trimmed.startsWith('"""')) {
        inRawMultiline = false;
      }
      continue;
    }
    if (trimmed.startsWith("//") || trimmed.length === 0) {
      continue;
    }

    const match = /^(node|frame|group|card|text|note|slide|band)\s+([A-Za-z0-9_-]+)/.exec(trimmed);
    const kind = match?.[1];
    const id = match?.[2];

    if (id && frameStack.length > 0) {
      const parentId = frameStack[frameStack.length - 1];
      const list = childrenByFrame.get(parentId);
      if (list) {
        list.push(id);
      } else {
        childrenByFrame.set(parentId, [id]);
      }
    }

    if (kind === "frame" && id && trimmed.endsWith("{")) {
      if (!childrenByFrame.has(id)) {
        childrenByFrame.set(id, []);
      }
      frameStack.push(id);
    } else if (trimmed === "}" && frameStack.length > 0) {
      frameStack.pop();
    }

    if (trimmed.endsWith('"""')) {
      inRawMultiline = true;
    }
  }

  const result: Record<string, readonly string[]> = {};
  for (const [frameId, children] of childrenByFrame) {
    result[frameId] = children;
  }
  return result;
}

/**
 * Extract all declared item/frame/slide/text IDs from raw Arconis canvas source.
 * Useful in tests to verify every live telemetry patch targets an actual declared diagram item.
 */
export function extractDeclaredWhiteboardIds(source: string): Set<string> {
  const ids = new Set<string>();
  let inRawMultiline = false;
  for (const rawLine of source.split("\n")) {
    const trimmed = rawLine.trim();
    if (inRawMultiline) {
      if (trimmed.startsWith('"""')) {
        inRawMultiline = false;
      }
      continue;
    }
    if (trimmed.startsWith("//") || trimmed.length === 0) {
      continue;
    }
    const match = /^(?:node|frame|group|card|text|note|slide|band)\s+([A-Za-z0-9_-]+)/.exec(
      trimmed
    );
    if (match?.[1]) {
      ids.add(match[1]);
    }
    if (trimmed.endsWith('"""')) {
      inRawMultiline = true;
    }
  }
  return ids;
}
