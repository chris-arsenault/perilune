/** Remembers "Hide permanently" on the splash screen. Storage is shared site-wide, hence the prefix. */
const INTRO_HIDDEN_KEY = "perilune:intro-hidden";

export function isIntroHidden(): boolean {
  try {
    return window.localStorage.getItem(INTRO_HIDDEN_KEY) === "1";
  } catch {
    return false; // Storage is blocked: show the intro rather than fail to start
  }
}

export function hideIntroPermanently(): void {
  try {
    window.localStorage.setItem(INTRO_HIDDEN_KEY, "1");
  } catch {
    // Storage is blocked, so the intro can only stay hidden until the next visit
  }
}
