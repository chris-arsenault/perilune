/**
 * Opens the built site at phone sizes in headless Chrome and checks every panel for clipped
 * text, small touch targets, overlap and touch behaviour. Needs Chrome, but no packages.
 *
 *   CHROME=/path/to/chrome node scripts/phone-check.mjs [screenshot-dir]
 */
import { spawn } from "node:child_process";
import { mkdirSync, mkdtempSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import process from "node:process";
import { setTimeout as sleep } from "node:timers/promises";
import { preview } from "vite";

const SCREENS = [
  { name: "small", width: 360, height: 640 },
  { name: "portrait", width: 390, height: 844 },
  { name: "landscape", width: 844, height: 390 },
];
const PANELS = ["view", "dsky", "msgs", "fly", "agc", "more", "menu"];
const MIN_TOUCH_PX = 44;

const shotDir = process.argv[2];
if (shotDir) mkdirSync(shotDir, { recursive: true });

/** Runs in the page: everything wrong with what is on screen now. */
function inspectPage(minTouchPx) {
  const problems = [];
  const shown = (el) => el.getClientRects().length > 0;
  const name = (el) =>
    el.dataset.testid || el.textContent.trim().slice(0, 30) || el.className || el.tagName;
  const all = (selector, root = document) => [...root.querySelectorAll(selector)].filter(shown);

  if (document.documentElement.scrollWidth > window.innerWidth)
    problems.push("page scrolls sideways");

  // An open dialog makes everything behind it unreachable, so only the dialog counts
  const dialog = document.querySelector("dialog[open]");
  for (const el of all("button, select, label, [data-hold-control]", dialog ?? document)) {
    const r = el.getBoundingClientRect();
    if (r.height < minTouchPx - 0.5)
      problems.push(`small target: ${name(el)} ${Math.round(r.height)}px`);
    if (r.left < -0.5 || r.right > window.innerWidth + 0.5)
      problems.push(`off screen: ${name(el)}`);
  }
  // Text is cut off if it runs past the edge of anything that hides its overflow
  for (const el of all(dialog ? "dialog[open] *" : ".obs-phone *, .obs-tour *")) {
    if (el.children.length > 0 || !el.textContent.trim() || el.closest("svg")) continue;
    const range = document.createRange();
    range.selectNodeContents(el);
    const { right } = range.getBoundingClientRect();
    for (let box = el; box; box = box.parentElement) {
      if (!["hidden", "clip"].includes(window.getComputedStyle(box).overflowX)) continue;
      if (right > box.getBoundingClientRect().right + 1.5) {
        // One line per table column rather than one per row
        const cell = el.closest("td, th");
        problems.push(
          cell
            ? `clipped text: ${cell.closest("table").className} column ${cell.cellIndex + 1}`
            : `clipped text: ${el.className} "${name(el)}"`
        );
      }
      break;
    }
  }
  if (dialog) {
    const r = dialog.getBoundingClientRect();
    if (r.top < 0 || r.left < 0 || r.right > window.innerWidth || r.bottom > window.innerHeight)
      problems.push("dialog runs off screen");
    return [...new Set(problems)];
  }
  const popover = document.querySelector(".obs-tour")?.getBoundingClientRect();
  if (popover) {
    if (
      popover.top < 0 ||
      popover.left < 0 ||
      popover.right > window.innerWidth ||
      popover.bottom > window.innerHeight
    )
      problems.push("tour note runs off screen");
    return [...new Set(problems)];
  }
  const box = (selector) => document.querySelector(selector)?.getBoundingClientRect();
  const view = box(".obs-viewport");
  const parts = [".obs-phone-main", ".obs-phone-sheet", ".obs-phone-tabs"];
  const rects = parts.map(box).filter(Boolean);
  for (let i = 0; i < rects.length; i++) {
    for (let j = i + 1; j < rects.length; j++) {
      const w = Math.min(rects[i].right, rects[j].right) - Math.max(rects[i].left, rects[j].left);
      const h = Math.min(rects[i].bottom, rects[j].bottom) - Math.max(rects[i].top, rects[j].top);
      if (w > 1 && h > 1) problems.push("panels overlap");
    }
  }
  const sheet = box(".obs-phone-sheet");
  if (sheet && view.bottom > sheet.top + 1 && view.right > sheet.left + 1) {
    problems.push("sheet covers the 3D view");
  }
  // Crew callouts and notices come and go over the view, so they do not count against it
  const clearBox = box(".obs-phone-clear");
  if (!clearBox) {
    problems.push("missing .obs-phone-clear");
    return [...new Set(problems)];
  }
  const passing = (selector) => box(selector)?.height ?? 0;
  const clear = clearBox.height + passing(".obs-crew-banner") + passing(".obs-msg-notice-slot");
  if (clear < 60) problems.push(`only ${Math.round(clear)}px of view is clear`);
  return [...new Set(problems)];
}

async function connect(port) {
  for (let i = 0; i < 50; i++) {
    try {
      const pages = await (await fetch(`http://127.0.0.1:${port}/json`)).json();
      const page = pages.find((p) => p.type === "page");
      if (page) return new WebSocket(page.webSocketDebuggerUrl);
    } catch {
      // Chrome is still starting
    }
    await sleep(200);
  }
  throw new Error("Chrome did not start; set CHROME to its path");
}

const failures = [];
const server = await preview({ preview: { port: 4188, strictPort: true }, logLevel: "error" });
/** One browser per screen, so that the screens can be checked in parallel. */
async function checkScreen({ name, width, height }, port) {
  const profile = mkdtempSync(join(tmpdir(), "phone-check-"));
  const chrome = spawn(
    process.env.CHROME ?? "google-chrome",
    [
      "--headless=new",
      "--no-sandbox",
      "--disable-dev-shm-usage",
      "--enable-unsafe-swiftshader",
      `--remote-debugging-port=${port}`,
      `--user-data-dir=${profile}`,
      "about:blank",
    ],
    { stdio: "ignore" }
  );
  chrome.on("error", (e) => console.error(String(e)));

  try {
    const socket = await connect(port);
    await new Promise((resolve) => socket.addEventListener("open", resolve));
    const pending = new Map();
    let lastId = 0;
    socket.addEventListener("message", ({ data }) => {
      const message = JSON.parse(data);
      if (message.id) {
        pending.get(message.id)(message.result ?? {});
      } else if (message.method === "Runtime.exceptionThrown") {
        failures.push(`exception: ${message.params.exceptionDetails.exception?.description}`);
      }
    });
    const send = (method, params = {}) =>
      new Promise((resolve) => {
        pending.set(++lastId, resolve);
        socket.send(JSON.stringify({ id: lastId, method, params }));
      });
    const evaluate = async (expression) => {
      const { result, exceptionDetails } = await send("Runtime.evaluate", {
        expression,
        returnByValue: true,
      });
      if (exceptionDetails) throw new Error(exceptionDetails.exception?.description);
      return result.value;
    };
    const touch = async (testId, holdMs = 30) => {
      const point = await evaluate(`(() => {
      const el = document.querySelector('[data-testid="${testId}"]');
      el.scrollIntoView({ block: "center" });
      const r = el.getBoundingClientRect();
      return { x: r.x + r.width / 2, y: r.y + r.height / 2 };
    })()`);
      await send("Input.dispatchTouchEvent", { type: "touchStart", touchPoints: [point] });
      await sleep(holdMs);
      await send("Input.dispatchTouchEvent", { type: "touchEnd", touchPoints: [] });
      await sleep(350);
    };
    const exists = (testId) => evaluate(`!!document.querySelector('[data-testid="${testId}"]')`);
    const text = (testId) =>
      evaluate(`document.querySelector('[data-testid="${testId}"]')?.textContent`);
    const expect = (ok, what) => {
      if (!ok) failures.push(what);
    };

    await send("Runtime.enable");
    await send("Emulation.setTouchEmulationEnabled", { enabled: true });
    await send("Emulation.setDeviceMetricsOverride", {
      width,
      height,
      deviceScaleFactor: 1,
      mobile: true,
    });
    // The tour animates with the frames held back below, so it has to run without motion
    await send("Emulation.setEmulatedMedia", {
      features: [{ name: "prefers-reduced-motion", value: "reduce" }],
    });
    // Without a GPU the 3D view draws so slowly that taps arrive seconds late, so its frame
    // loop runs only while a screenshot is taken
    await send("Page.enable");
    await send("Page.addScriptToEvaluateOnNewDocument", {
      source: `{
        const nextFrame = window.requestAnimationFrame.bind(window);
        const held = [];
        let drawing = false;
        window.requestAnimationFrame = (f) => (drawing ? nextFrame(f) : held.push(f));
        window.setDrawing = (on) => {
          drawing = on;
          if (on) held.splice(0).forEach((f) => nextFrame(f));
        };
      }`,
    });
    await send("Page.navigate", { url: server.resolvedUrls.local[0] });
    for (let i = 0; i < 40; i++) {
      if (await exists("splash-screen")) break;
      await sleep(250);
    }
    await sleep(1000);

    const check = async (panel) => {
      const problems = await evaluate(`(${inspectPage})(${MIN_TOUCH_PX})`);
      failures.push(...problems.map((p) => `${name}/${panel}: ${p}`));
      if (shotDir) {
        await evaluate("setDrawing(true)");
        await sleep(600);
        const { data } = await send("Page.captureScreenshot", { format: "png" });
        await evaluate("setDrawing(false)");
        await sleep(300);
        writeFileSync(join(shotDir, `${name}-${panel}.png`), Buffer.from(data, "base64"));
      }
    };

    // First visit: splash, then the whole tour, then help
    expect(await exists("splash-screen"), `${name}: no splash screen`);
    await check("splash");
    await touch("splash-tour");
    expect(!(await exists("splash-screen")), `${name}: the tour left the splash open`);
    expect((await text("btn-play-pause")) === "PLAY", `${name}: the tour did not pause`);
    const tourProgress = () =>
      evaluate(`document.querySelector(".driver-popover-progress-text")?.textContent ?? ""`);
    const tourLength = Number((await tourProgress()).split(" ").at(-1));
    expect(tourLength > 1, `${name}: the tour did not start`);
    for (let step = 1; step <= tourLength; step++) {
      expect(
        (await tourProgress()) === `${step} of ${tourLength}`,
        `${name}: tour did not reach step ${step}`
      );
      await check(`tour-${step}`);
      await evaluate(`document.querySelector(".driver-popover-next-btn").click()`);
      await sleep(350);
    }
    expect((await tourProgress()) === "", `${name}: the tour did not end`);
    expect((await text("btn-play-pause")) === "PAUSE", `${name}: the tour left it paused`);
    await touch("btn-help");
    expect(await exists("help-modal"), `${name}: help did not open`);
    await check("help");
    await touch("help-close");
    expect(!(await exists("help-modal")), `${name}: help did not close`);

    for (const panel of PANELS) {
      await touch(panel === "menu" ? "phone-menu" : `phone-tab-${panel}`);
      expect(
        (await exists("phone-sheet")) === (panel !== "view"),
        `${name}: ${panel} did not open`
      );
      await check(panel);
      if (panel === "more") {
        await touch("phone-more-vehicle");
        await check("vehicle");
      }
    }

    await touch("stage-toggle-POWERED_DESCENT");
    await touch("phone-menu");
    await touch("phone-preset-ALARM_1202");
    expect(!(await exists("phone-sheet")), `${name}: choosing a preset left the menu open`);
    await sleep(2500);
    await check("alarm");

    await touch("phone-tab-fly");
    await touch("mode-toggle-manual");
    expect(await exists("manual-controls-strip"), `${name}: MANUAL did not engage`);
    await check("manual");
    await touch("vector-aca-stick", 700);
    expect(!(await exists("observatory-popup")), `${name}: holding the stick opened a popup`);
    await touch("phone-tab-dsky");
    await check("dsky-manual");

    // Docking by hand: P20 from its button, then a push held on the translation controller
    await touch("phone-menu");
    await touch("stage-toggle-CISLUNAR_LOI");
    await touch("phone-menu");
    await touch("phone-preset-TDE_DOCKING");
    await touch("phone-tab-fly");
    if (!(await exists("docking-controls"))) await touch("mode-toggle-manual");
    await sleep(1000);
    expect(await exists("docking-controls"), `${name}: no docking controls in MANUAL`);
    if (await exists("btn-select-p20")) {
      await check("docking-no-p20");
      await touch("btn-select-p20");
      await sleep(2500);
    }
    expect(!(await exists("btn-select-p20")), `${name}: the P20 button did not select P20`);
    await check("docking");
    await touch("translate-FWD", 700);
    expect(!(await exists("observatory-popup")), `${name}: holding FWD opened a popup`);
    const pushing = await evaluate(
      `document.querySelector('[data-testid="translate-FWD"]').classList.contains("is-active")`
    );
    expect(!pushing, `${name}: FWD stayed on after release`);

    // A burn to key in: the message, the mode switch it needs, and its keys beside the DSKY
    await touch("phone-menu");
    await touch("phone-preset-LUNAR_ORBIT_DOI");
    await sleep(1500);
    await touch("phone-tab-msgs");
    expect(await exists("message-current"), `${name}: no message for DOI`);
    await check("msgs-doi");
    await touch("message-set-mode");
    await sleep(500);
    expect(!(await exists("message-set-mode")), `${name}: PGNS AUTO was not set`);
    await touch("message-open-dsky");
    await touch("dsky-key-VERB");
    await check("msgs-dsky");
    expect((await text("key-is-done")) === "VERB", `${name}: the key guide did not move on`);
    await touch("phone-tab-dsky");

    const label = await text("btn-play-pause");
    await touch("btn-play-pause", 700);
    expect(await exists("observatory-popup"), `${name}: long press did not explain`);
    expect((await text("btn-play-pause")) === label, `${name}: long press also pressed the button`);
    await check("popup");
    await touch("btn-play-pause");
    expect((await text("btn-play-pause")) !== label, `${name}: tap did not press the button`);
    expect(!(await exists("observatory-popup")), `${name}: tap opened a popup`);
  } finally {
    const exited = new Promise((resolve) => chrome.once("exit", resolve));
    if (chrome.kill()) await exited;
    rmSync(profile, { recursive: true, force: true, maxRetries: 5 });
  }
}

try {
  await Promise.all(SCREENS.map((screen, i) => checkScreen(screen, 9344 + i)));
} finally {
  await server.close();
}

for (const failure of failures) console.error(`FAIL ${failure}`);
console.log(failures.length === 0 ? "Phone layout OK" : `${failures.length} problems`);
process.exit(failures.length === 0 ? 0 : 1);
