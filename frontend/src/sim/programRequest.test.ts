import { describe, expect, it } from "vitest";
import type { DskyKey } from "../contracts";
import { SELECT_P00_KEYS, SELECT_P63_KEYS } from "../crew";
import { ProgramRequest } from "./programRequest";

const ask = (keys: readonly DskyKey[]) => {
  const request = new ProgramRequest(63);
  keys.forEach((key) => request.press(key, 100));
  return request;
};

describe("ProgramRequest", () => {
  it("reports a program that was selected and did not start, once", () => {
    const request = ask(SELECT_P63_KEYS);
    expect(request.hasFailed(false, 101)).toBe(false);
    expect(request.hasFailed(false, 102)).toBe(true);
    expect(request.hasFailed(false, 103)).toBe(false);
  });

  it("follows a corrected digit", () => {
    const keys = [...SELECT_P63_KEYS.slice(0, 5), "4", "CLR", "6", "3", "ENTR"] as DskyKey[];
    expect(ask(keys).hasFailed(false, 102)).toBe(true);
  });

  it("says nothing of a program that started, another one, or an unfinished entry", () => {
    const started = ask(SELECT_P63_KEYS);
    expect(started.hasFailed(true, 100.5)).toBe(false);
    expect(started.hasFailed(false, 102)).toBe(false); // It may have ended since
    expect(ask(SELECT_P00_KEYS).hasFailed(false, 102)).toBe(false);
    expect(ask(SELECT_P63_KEYS.slice(0, -1)).hasFailed(false, 102)).toBe(false);
  });
});
