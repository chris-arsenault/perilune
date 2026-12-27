import type { SoundEngineState } from "../audio";
import type {
  CameraMode,
  CameraState,
  CrewTapeEvent,
  GuidancePhase,
  ObservatorySnapshot,
  OperationMode,
  RenderOverlayFlags,
  SimScenarioPreset,
  TouchdownStatus,
  VehicleState6Dof,
} from "../contracts";
import {
  formatGet,
  formatMet,
  formatPhaseLabel,
  formatPresetLabel,
  formatTouchdownStatus,
} from "./format";
import type { PopupContent, PopupTone } from "./observatoryPopupContext";
import {
  formatApsisLabel,
  formatHudDistance,
  formatHudSpeed,
  type OrbitalFlightStats,
} from "./orbitalStats";
import {
  formatCameraDistance,
  formatCameraModeCaption,
  type ScaleBarMetrics,
} from "./scaleBarMath";

/* ============================================================================
 * TopBar Popups
 * ============================================================================ */

export function buildDockTogglePopup(side: "left" | "right", open: boolean): PopupContent {
  const isLeft = side === "left";
  return {
    category: "VIEWPORT",
    title: isLeft ? "FLIGHT DECK DOCK" : "DEEP INSPECTOR DOCK",
    badge: { label: open ? "OPEN" : "HIDDEN", tone: open ? "cyan" : "muted" },
    what: isLeft
      ? "Shows or hides the left Flight Deck console (Block II DSKY, FDAI 8-Ball, and ACA Hand Controller / Physics Lab)."
      : "Shows or hides the right Deep Process Inspector (Block II AGC core, DAP & Klumpp guidance, and 6-DOF vehicle telemetry).",
    howToRead:
      "Highlighted cyan means the dock is visible. Collapse either dock to widen the 3D lunar wireframe viewport.",
    now: open ? "VISIBLE" : "COLLAPSED",
    means: open
      ? isLeft
        ? "Flight deck instruments are docked on the left edge."
        : "Deep hardware & physics inspectors are docked on the right edge."
      : "Dock is hidden to maximize the 3D vector viewport.",
    tone: open ? "cyan" : "muted",
    hint: isLeft ? "SHORTCUT: [ KEY" : "SHORTCUT: ] KEY",
  };
}

export function buildRomBadgePopup(
  romName: string | null,
  romVersion: string | null
): PopupContent {
  return {
    category: "MISSION",
    title: "BLOCK II AGC FIXED ROM",
    badge: { label: romName ? "LOADED" : "BOOTING", tone: romName ? "cyan" : "amber" },
    what: "Identifies the clean-room Block II Apollo Guidance Computer flight software assembled into fixed rope memory and running live on the opcode emulator.",
    howToRead:
      "Every steering command, throttle change, and DSKY update comes strictly from this ROM executing 15-bit AGC instructions over hardware channels.",
    now: romName ? `${romName}${romVersion ? ` (v${romVersion})` : ""}` : "INITIALIZING",
    means: romName
      ? "Powered Descent software (P63–P68, SERVICER, Klumpp guidance, and 3-axis DAP) is executing closed-loop in the worker."
      : "Assembling rope memory image and booting the Block II CPU.",
    tone: romName ? "cyan" : "amber",
  };
}

export function buildPhasePopup(phase: GuidancePhase): PopupContent {
  const details: Record<GuidancePhase, { prog: string; summary: string; tone: PopupTone }> = {
    PRE_PDI: {
      prog: "Pre-Ignition Coast",
      summary:
        "Eagle is coasting toward Powered Descent Initiation (PDI) at ~15 km altitude in perilune orbit.",
      tone: "muted",
    },
    P63_BRAKING: {
      prog: "P63 Braking Phase",
      summary:
        "Main DPS engine is firing near full throttle to shed ~1,690 m/s of orbital velocity down toward High Gate.",
      tone: "cyan",
    },
    P64_APPROACH: {
      prog: "P64 Approach Phase (High Gate)",
      summary:
        "Eagle has pitched upright so the crew can view the landing zone through the LPD window while Klumpp guidance targets Tranquility Base.",
      tone: "cyan",
    },
    P65_AUTO_LAND: {
      prog: "P65 Automatic Landing",
      summary:
        "AGC is automatically nulling horizontal drift and descending vertically toward the lunar surface.",
      tone: "emerald",
    },
    P66_TERMINAL: {
      prog: "P66 Terminal Manual ROD",
      summary:
        "Commander has taken semi-manual Rate-of-Descent control — attitude tilts steer laterally while the AGC holds vertical sink rate.",
      tone: "amber",
    },
    P68_LANDED: {
      prog: "P68 Landing Confirmation",
      summary:
        "The Eagle has landed. DPS engine is shut down and the AGC is in post-touchdown confirmation mode.",
      tone: "emerald",
    },
    ABORT: {
      prog: "P70/P71 Abort Mode",
      summary:
        "Powered descent was aborted; staging/ascent abort logic has taken over to return to lunar orbit.",
      tone: "crimson",
    },
    PRE_LAUNCH: {
      prog: "Terminal Countdown & Ignition",
      summary:
        "Saturn V SA-506 is on KSC Launch Complex 39A hold-down arms awaiting F-1 ignition and liftoff.",
      tone: "muted",
    },
    S1C_BOOST: {
      prog: "P11 S-IC First Stage Boost",
      summary:
        "Five F-1 engines producing 33.85 MN lift Apollo 11 off LC-39A through roll program, Max-Q, and center engine cutoff.",
      tone: "cyan",
    },
    S2_BOOST: {
      prog: "P11 S-II Second Stage Boost",
      summary:
        "Five cryogenic J-2 engines drive the stack into near-vacuum after interstage and Launch Escape System jettison.",
      tone: "cyan",
    },
    S4B_BOOST: {
      prog: "P11 S-IVB Orbit Insertion",
      summary:
        "Single J-2 engine completes Earth Orbit Insertion (EOI) toward the 185.2 km circular parking orbit.",
      tone: "cyan",
    },
    EARTH_ORBIT: {
      prog: "P11 Earth Parking Orbit (SECO-1)",
      summary:
        "S-IVB Burn 1 complete — Apollo 11 is in a 100 nmi Earth parking orbit checking out systems prior to TLI.",
      tone: "emerald",
    },
  };
  const info = details[phase];
  return {
    category: "MISSION",
    title: "ACTIVE MISSION PHASE",
    badge: { label: formatPhaseLabel(phase), tone: info.tone },
    what: "Displays the current Apollo 11 Powered Descent program executing inside the Block II AGC (P63 Braking → P64 Approach → P65/P66 Terminal → P68 Landed).",
    howToRead:
      "Cyan marks nominal powered guidance, amber signals manual P66 terminal flight, emerald confirms touchdown, crimson indicates an abort.",
    now: `${formatPhaseLabel(phase)} — ${info.prog}`,
    means: info.summary,
    tone: info.tone,
  };
}

export function buildOperationModePopup(
  targetMode: OperationMode,
  activeMode: OperationMode
): PopupContent {
  const isTargetAuto = targetMode === "AUTO";
  const isActive = targetMode === activeMode;
  return {
    category: "CONTROL",
    title: isTargetAuto ? "AUTOMATED RUN MODE" : "MANUAL PILOT OVERRIDE",
    badge: {
      label: isActive ? "ACTIVE" : "STANDBY",
      tone: isActive ? (isTargetAuto ? "cyan" : "amber") : "muted",
    },
    what: isTargetAuto
      ? "Lets the Block II AGC and scripted Apollo 11 crew fly the entire descent end-to-end while mirroring computer inputs on the HUD."
      : "Switches Eagle into P66 manual Rate-of-Descent authority so you can steer via the vector stick, keyboard, or DSKY keypad.",
    howToRead:
      "In AUTO, the ACA stick and DSKY flash live as the computer and crew act. In MANUAL, drag the stick or use W/S/A/D/Q/E and ROD ±1.",
    now: activeMode === "AUTO" ? "AUTO (PGNS + Crew)" : "MANUAL (Pilot Override)",
    means: isActive
      ? isTargetAuto
        ? "Onboard AGC guidance is flying Eagle hands-off and automatically clearing 1202/1201 alarms."
        : "Your stick, keyboard, and DSKY inputs are active through the AGC hardware hand-controller channel."
      : isTargetAuto
        ? "Click to hand steering back to full PGNS autonomous guidance."
        : "Click to take manual P66 pilot control right now.",
    tone: isActive ? (isTargetAuto ? "cyan" : "amber") : "muted",
    hint: isTargetAuto
      ? "OBSERVATORY MODE — FULL AUTONOMOUS FLIGHT"
      : "MANUAL KEYS: W/S PITCH · A/D ROLL · Q/E YAW",
  };
}

export function buildClockPopup(
  kind: "GET" | "MET",
  snapshot: ObservatorySnapshot | null
): PopupContent {
  const isGet = kind === "GET";
  const val = snapshot
    ? isGet
      ? formatGet(snapshot.vehicle.getSec)
      : formatMet(snapshot.vehicle.missionTimeSec)
    : "---";
  const metSec = snapshot?.vehicle.missionTimeSec ?? 0;
  return {
    category: "MISSION",
    title: isGet ? "GROUND ELAPSED TIME (GET)" : "MISSION ELAPSED TIME (MET)",
    badge: {
      label: snapshot?.paused ? "PAUSED" : "RUNNING",
      tone: snapshot?.paused ? "amber" : "cyan",
    },
    what: isGet
      ? "Official Apollo 11 mission clock counting hours:minutes:seconds since Saturn V liftoff on July 16, 1969 (PDI starts at 102:33:05)."
      : "Local countdown/elapsed timer measured relative to Powered Descent Initiation (T+00:00.0 = DPS ignition).",
    howToRead: isGet
      ? "Matches historical Apollo 11 Air-to-Ground transcripts: 102:38:22 = 1202 Alarm, 102:42:19 = High Gate, 102:45:40 = Touchdown."
      : "Compare MET against the ~12-minute (~720 s) powered descent timeline from orbit to Tranquility Base.",
    now: val,
    means: snapshot
      ? metSec < 1
        ? "At Powered Descent Initiation — descent engine burn is just starting."
        : snapshot.phase === "P68_LANDED"
          ? `Descent completed at ${formatMet(metSec)} after PDI.`
          : `${Math.round(metSec)} seconds elapsed into the powered descent burn.`
      : "Waiting for simulation worker clock.",
    tone: "cyan",
  };
}

export function buildContactLightPopup(
  contactLight: boolean,
  status: TouchdownStatus
): PopupContent {
  return {
    category: "SENSOR",
    title: "LUNAR CONTACT LIGHT",
    badge: { label: contactLight ? "LIT" : "DARK", tone: contactLight ? "cyan" : "muted" },
    what: "Blue cockpit annunciator wired to the 1.7 m electromechanical probe rods hanging beneath three of Eagle's four landing footpads.",
    howToRead:
      "Illuminates bright cyan the instant any probe touches lunar regolith (~1.7 m above footpad contact) — Buzz Aldrin's famous 'Contact light!' callout.",
    now: contactLight ? "ILLUMINATED — PROBE CONTACT" : "DARK — CLEAR OF SURFACE",
    means: contactLight
      ? status === "LANDED_NOMINAL" || status === "LANDED_HARD"
        ? "Probes compressed and footpads are settled on the lunar surface with DPS shut down."
        : "At least one probe has touched the Moon — AGC commands immediate DPS engine cutoff to avoid nozzle overpressure."
      : "All landing probes are clear of the lunar surface.",
    tone: contactLight ? "cyan" : "muted",
  };
}

export function buildTouchdownStatusPopup(
  status: TouchdownStatus,
  vehicle: VehicleState6Dof | null
): PopupContent {
  const map: Record<TouchdownStatus, { tone: PopupTone; meaning: string }> = {
    IN_FLIGHT: {
      tone: "muted",
      meaning: "Eagle is airborne in powered descent; all four footpads are above the terrain.",
    },
    CONTACT_LIGHT: {
      tone: "cyan",
      meaning:
        "Surface probes have made contact and the vehicle is settling onto its honeycomb struts.",
    },
    LANDED_NOMINAL: {
      tone: "emerald",
      meaning: "Safe touchdown within structural limits (Vv < 3 m/s, Vh < 1.2 m/s, tilt < 12°).",
    },
    LANDED_HARD: {
      tone: "amber",
      meaning: "Touchdown exceeded nominal strut comfort margins but the lander remained upright.",
    },
    CRASHED: {
      tone: "crimson",
      meaning: "Impact velocity or terrain tilt exceeded LM landing gear limits.",
    },
    ABORTED: {
      tone: "crimson",
      meaning: "Descent aborted before touchdown.",
    },
  };
  const info = map[status];
  const tdDetail =
    vehicle && vehicle.touchdownVerticalSpeedMps !== null
      ? ` (Vv ${vehicle.touchdownVerticalSpeedMps.toFixed(2)} m/s, tilt ${(vehicle.touchdownTiltDeg ?? 0).toFixed(1)}°)`
      : "";
  return {
    category: "MISSION",
    title: "TOUCHDOWN ASSESSMENT",
    badge: { label: formatTouchdownStatus(status), tone: info.tone },
    what: "Evaluates 4-leg landing gear contact forces, crushable aluminum-honeycomb strut strokes, impact speed, and final lander tilt.",
    howToRead:
      "Nominal Apollo limits require sink rate under 3.0 m/s, horizontal drift under 1.2 m/s, and resting tilt under 12° for safe ascent staging.",
    now: `${formatTouchdownStatus(status)}${tdDetail}`,
    means: info.meaning,
    tone: info.tone,
  };
}

export function buildCameraPopup(
  cam: { mode: CameraMode; label: string; keyHint: string },
  activeMode: CameraMode
): PopupContent {
  const desc: Record<CameraMode, { title: string; what: string; read: string }> = {
    CHASE_ORBIT: {
      title: "CHASE ORBIT CAMERA",
      what: "External tracking camera anchored to LM-5 Eagle with smooth orbital pan and scroll-wheel zoom.",
      read: "Drag anywhere on the 3D viewport to orbit around Eagle; scroll to zoom from 6 m close-up out to regional lunar horizon.",
    },
    COCKPIT_LPD: {
      title: "COCKPIT LPD WINDOW VIEW",
      what: "Looks outward from the Commander's triangular window through the etched Landing Point Designator (LPD) reticle.",
      read: "During P64 Approach, the cyan LPD tick mark aligns directly with the exact crater or plain the AGC is targeting.",
    },
    SURFACE_TRACK: {
      title: "TRANQUILITY BASE GROUND TRACKER",
      what: "Fixed camera positioned near the Tranquility Base landing zone looking up to track Eagle's approach.",
      read: "Best for judging final glide slope, hover alignment, and touchdown accuracy relative to the target beacon.",
    },
    RADAR_BEAM: {
      title: "LANDING RADAR BEAM VIEW",
      what: "Tactical oblique camera framed to showcase the 4-beam Landing Radar cone intersecting the lunar topography.",
      read: "Watch beams turn bright emerald when grazing angle and altitude allow range and Doppler velocity lock.",
    },
    FREE_ORBIT: {
      title: "FREE TACTICAL ORBIT",
      what: "Unconstrained wide orbital overview showing Eagle, the full powered-descent corridor, and surrounding Mare Tranquillitatis landmarks.",
      read: "Ideal for inspecting the entire 480 km braking arc, Klumpp predicted trajectory, and landmark craters.",
    },
  };
  const info = desc[cam.mode];
  const isActive = cam.mode === activeMode;
  return {
    category: "VIEWPORT",
    title: info.title,
    badge: { label: isActive ? "ACTIVE" : `KEY ${cam.keyHint}`, tone: isActive ? "cyan" : "muted" },
    what: info.what,
    howToRead: info.read,
    now: isActive
      ? `ACTIVE — ${cam.label}`
      : `STANDBY (CURRENT: ${formatCameraModeCaption(activeMode)})`,
    means: isActive
      ? "3D wireframe viewport is currently using this camera perspective."
      : `Click or press ${cam.keyHint} to switch the viewport to ${cam.label}.`,
    tone: isActive ? "cyan" : "muted",
    hint: `SHORTCUT: ${cam.keyHint} KEY · DRAG TO ORBIT · SCROLL TO ZOOM`,
  };
}

export function buildLayersButtonPopup(
  activeCount: number,
  total: number,
  open: boolean
): PopupContent {
  return {
    category: "VIEWPORT",
    title: "VECTOR OVERLAY LAYERS",
    badge: { label: `${activeCount}/${total} ON`, tone: open ? "cyan" : "muted" },
    what: "Opens the layer checklist controlling which 3D vector telemetry overlays (radar beams, velocity arrows, Klumpp arc, craters, bloom) are drawn.",
    howToRead:
      "Toggle individual overlays to declutter the scene or isolate specific physics and guidance visuals.",
    now: `${activeCount} of ${total} overlays enabled`,
    means: open
      ? "Layer menu is open — check or uncheck any visual vector layer."
      : "Click to customize which 3D wireframe telemetry overlays appear on screen.",
    tone: "cyan",
  };
}

export function buildOverlayItemPopup(
  key: keyof RenderOverlayFlags,
  label: string,
  enabled: boolean
): PopupContent {
  const details: Record<keyof RenderOverlayFlags, { what: string; read: string }> = {
    terrainContours: {
      what: "Draws sculpted lunar elevation contours, crater rims, and topographic relief grid across Mare Tranquillitatis.",
      read: "Denser contour rings highlight crater walls and ridges around Tranquility Base.",
    },
    craterLabels: {
      what: "Marks key Apollo 11 approach craters (Maskelyne, Moltke, Sabine, Ritter, West Crater) and the Tranquility Base beacon.",
      read: "Use markers to verify Eagle's ground track against real historical landmarks.",
    },
    radarBeams: {
      what: "Projects the 4 physical Landing Radar RF beams (1 range, 3 Doppler velocity) from the descent stage to the lunar surface.",
      read: "Emerald beams have active ground lock; dim dashed beams are unlocked or out of slant-range envelope.",
    },
    velocityVectors: {
      what: "Draws 3D arrows from Eagle's center of mass showing velocity and commanded acceleration.",
      read: "Compare velocity direction against the surface to spot horizontal drift before touchdown.",
    },
    thrustAndRcsPlumes: {
      what: "Renders the main DPS engine exhaust bell plume and pulsing 16-jet RCS attitude thruster plumes.",
      read: "Plume length scales with actual DPS throttle; sharp cyan/amber flashes show live DAP RCS pulses.",
    },
    trajectoryRibbon: {
      what: "Traces the historical 3D flight path Eagle has already flown through space.",
      read: "Inspect the ribbon to see the braking curve, High Gate pitchover, and hover descent.",
    },
    predictedPath: {
      what: "Projects the AGC's forward Klumpp polynomial trajectory from Eagle's current state to the target site.",
      read: "Shows where the guidance law intends to carry the lander over the remaining Time-To-Go (TGO).",
    },
    lpdReticle: {
      what: "Draws the Commander's window Landing Point Designator angular sight scale.",
      read: "In LPD camera mode, read the scale degree mark where the landing zone sits in the window.",
    },
    contactProbes: {
      what: "Renders the three 1.7 m lunar contact sensor probes extending below the LM footpads.",
      read: "Probes flash cyan on surface contact — triggering the cockpit CONTACT LIGHT.",
    },
    starfield: {
      what: "Renders the inertial celestial star background occluded cleanly behind the lunar horizon.",
      read: "Helps perceive spacecraft pitchover and rotational attitude rate against fixed inertial space.",
    },
    bloomGlow: {
      what: "Applies HDR phosphor vector bloom to bright telemetry lines, thruster plumes, and active reticles.",
      read: "Disable for ultra-crisp raw hairlines or slightly lower GPU fill-rate on integrated graphics.",
    },
  };
  const info = details[key];
  return {
    category: "VIEWPORT",
    title: label.toUpperCase(),
    badge: { label: enabled ? "VISIBLE" : "HIDDEN", tone: enabled ? "cyan" : "muted" },
    what: info.what,
    howToRead: info.read,
    now: enabled ? "ENABLED" : "DISABLED",
    means: enabled
      ? `${label} is actively rendered in the 3D WebGL2 viewport.`
      : `${label} is hidden from the 3D viewport.`,
    tone: enabled ? "cyan" : "muted",
  };
}

export function buildPresetPopup(
  preset: SimScenarioPreset,
  activePreset: SimScenarioPreset
): PopupContent {
  const details: Record<
    SimScenarioPreset,
    { title: string; what: string; read: string; start: string }
  > = {
    PDI_FULL: {
      title: "FULL POWERED DESCENT (PDI → LANDING)",
      what: "Full ~12-minute Apollo 11 powered descent starting 480 km uprange at 15.2 km perilune altitude.",
      read: "Watch P63 Braking, authentic 1202/1201 alarms, Landing Radar lock, P64 High Gate pitchover, and touchdown at Tranquility Base.",
      start: "T+00:00 · 15.2 km ALT · 1,694 m/s",
    },
    ALARM_1202: {
      title: "1202 EXECUTIVE OVERFLOW SCENARIO",
      what: "Starts just before the famous 102:38:22 Program Alarm 1202 caused by Rendezvous Radar cycle stealing.",
      read: "Watch AGC EXEC LOAD spike, CORE SETS saturate, BAILOUT warm-restart guidance, and KEY REL clear the alarm.",
      start: "Mid-P63 · ~10 km ALT · RR SLEW Active",
    },
    HIGH_GATE_P64: {
      title: "HIGH GATE APPROACH (P64)",
      what: "Begins right at High Gate pitchover (~2.3 km altitude) as Eagle tilts upright and the landing site enters the LPD window.",
      read: "Switch to the LPD camera (key 2) to see Tranquility Base framed directly in Neil Armstrong's window reticle.",
      start: "High Gate · ~2.3 km ALT · P64 Approach",
    },
    LOW_GATE_P66: {
      title: "LOW GATE TERMINAL (P66)",
      what: "Starts near Low Gate (~150 m altitude) flying past West Crater's boulder field into terminal hover and touchdown.",
      read: "Great starting point to test MANUAL mode (P66 ROD) or watch the final precision hover.",
      start: "Low Gate · ~150 m ALT · Terminal Approach",
    },
    FINAL_HOVER: {
      title: "FINAL HOVER & TOUCHDOWN",
      what: "Drops you directly into the final ~30 seconds of vertical descent just above Tranquility Base.",
      read: "Observe 1.7 m contact probes, CONTACT LIGHT ignition, DPS cutoff, and 4-leg honeycomb strut compression.",
      start: "~30 m ALT · Final Vertical Descent",
    },
    LAUNCH_FULL: {
      title: "FULL SATURN V LAUNCH (LC-39A → ORBIT)",
      what: "Complete ~11 min 40 s Apollo 11 Saturn V SA-506 ascent from Kennedy Space Center Launch Complex 39A to 185.2 km Earth parking orbit.",
      read: "Watch F-1 ignition, tower clear, 72° azimuth roll program, Max-Q, S-IC/S-II staging, LES jettison, and S-IVB orbital insertion.",
      start: "T+00:00 · KSC LC-39A · 5× F-1",
    },
    MAX_Q: {
      title: "MAXIMUM DYNAMIC PRESSURE (MAX-Q)",
      what: "Starts approaching peak aerodynamic pressure (~34 kPa) at ~13 km altitude and Mach 1.7 during S-IC boost.",
      read: "Monitor dynamic pressure q, angle of attack, wind shear torques, and F-1 gimbal authority through Max-Q.",
      start: "T+01:05 · ~10 km ALT · Transonic / Max-Q",
    },
    STAGING_S1C: {
      title: "S-IC / S-II STAGING & INTERSTAGE JETTISON",
      what: "Begins just before S-IC center engine cutoff (T+135.2 s) and outboard cutoff/separation into S-II five J-2 ignition.",
      read: "Observe axial G-load drop at CECO, S-IC separation, S-II ignition, interstage jettison (T+191.6 s), and LES jettison (T+197.9 s).",
      start: "T+02:10 · ~55 km ALT · Pre-CECO",
    },
    SII_BURN: {
      title: "S-II SECOND STAGE VACUUM ASCENT",
      what: "Starts mid-S-II boost in near-vacuum with five J-2 engines driving the stack downrange over the Atlantic.",
      read: "Track S-II center engine cutoff (T+460.6 s), orbital apoapsis/periapsis rise, and S-II/S-IVB staging.",
      start: "T+05:30 · ~155 km ALT · 5× J-2",
    },
    ORBIT_INSERT: {
      title: "S-IVB EARTH ORBIT INSERTION (SECO-1)",
      what: "Starts during S-IVB Burn 1 closing on 7,793 m/s orbital velocity at 185.2 km altitude.",
      read: "Watch periapsis rise above the atmosphere and S-IVB engine cutoff (SECO-1) establish the 100 nmi Apollo 11 parking orbit.",
      start: "T+09:30 · ~184 km ALT · 1× J-2",
    },
  };
  const info = details[preset];
  const isActive = preset === activePreset;
  return {
    category: "MISSION",
    title: info.title,
    badge: {
      label: isActive ? "LOADED" : formatPresetLabel(preset),
      tone: isActive ? "cyan" : "muted",
    },
    what: info.what,
    howToRead: info.read,
    now: isActive ? `ACTIVE SCENARIO (${info.start})` : `READY (${info.start})`,
    means: isActive
      ? "This mission checkpoint is currently loaded in the simulator."
      : "Click to reset the AGC and 6-DOF physics engine to this historical checkpoint.",
    tone: isActive ? "cyan" : "muted",
  };
}

export function buildTransportPopup(
  kind: "PLAY_PAUSE" | "STEP_CYCLE" | "STEP_FRAME" | "AUTO_WARP" | "RESET",
  snapshot: ObservatorySnapshot | null
): PopupContent {
  const paused = snapshot?.paused ?? true;
  const timeScale = snapshot?.timeScale ?? 1;
  const autoWarp = snapshot?.autoTimeScale ?? true;

  if (kind === "PLAY_PAUSE") {
    return {
      category: "TRANSPORT",
      title: "SIMULATION PLAY / PAUSE",
      badge: { label: paused ? "PAUSED" : "RUNNING", tone: paused ? "amber" : "emerald" },
      what: "Starts or freezes both the Block II AGC opcode emulator and the 6-DOF lunar physics integrator in lockstep.",
      howToRead:
        "Pause at any instant to inspect registers, phase planes, or single-step individual AGC instructions.",
      now: paused ? "SIMULATION PAUSED" : `RUNNING AT ${timeScale}× REAL TIME`,
      means: paused
        ? "Time is frozen — click PLAY or press Space to resume closed-loop flight."
        : "Closed-loop AGC and physics worker are advancing continuously.",
      tone: paused ? "amber" : "emerald",
      hint: "SHORTCUT: SPACEBAR",
    };
  }
  if (kind === "STEP_CYCLE") {
    return {
      category: "TRANSPORT",
      title: "SINGLE AGC INSTRUCTION STEP",
      badge: { label: "11.7 µs / MCT", tone: "violet" },
      what: "Executes exactly one Block II AGC opcode (1–2 Memory Cycle Times, ~11.7–23.4 microseconds) and refreshes the CPU trace.",
      howToRead:
        "Open AGC CORE on the right dock to watch register A, L, Q, Z and the source-mapped opcode trace advance instruction by instruction.",
      now: snapshot ? `CYCLE ${snapshot.agc.registers.cycles}` : "STANDBY",
      means:
        "Click or press '.' to step one single machine instruction through the Apollo flight computer.",
      tone: "violet",
      hint: "SHORTCUT: PERIOD (.) KEY",
    };
  }
  if (kind === "STEP_FRAME") {
    return {
      category: "TRANSPORT",
      title: "SINGLE PHYSICS FRAME STEP",
      badge: { label: "16.7 ms", tone: "cyan" },
      what: "Advances the simulation by one 60 Hz visual frame (~16.7 ms of mission time, ~1,422 AGC cycles).",
      howToRead:
        "Useful for inspecting rapid events like RCS jet pulses, 1202 restarts, or landing-strut compression frame by frame.",
      now: snapshot ? `MET ${formatMet(snapshot.vehicle.missionTimeSec)}` : "STANDBY",
      means: "Click to step forward one visual frame while keeping the simulation paused.",
      tone: "cyan",
    };
  }
  if (kind === "AUTO_WARP") {
    return {
      category: "TRANSPORT",
      title: "ADAPTIVE AUTO TIME WARP",
      badge: {
        label: autoWarp ? `AUTO ${timeScale}×` : "MANUAL",
        tone: autoWarp ? "cyan" : "muted",
      },
      what: "Automatically speeds up during long steady braking stretches and smoothly slows down to 1×–2× near alarms, gate transitions, and landing.",
      howToRead:
        "Clicking any fixed speed (0.25×–16×) switches to fixed warp; click AUTO anytime to re-engage adaptive pacing.",
      now: autoWarp ? `ACTIVE — CURRENTLY ${timeScale}×` : `OFF — FIXED AT ${timeScale}×`,
      means: autoWarp
        ? timeScale >= 4
          ? "Cruise segment with no imminent mission event — accelerating time smoothly."
          : "Approaching an alarm, phase transition, or landing — automatically slowed for clear observation."
        : "Time warp is locked to your manual speed selection.",
      tone: autoWarp ? "cyan" : "muted",
    };
  }
  return {
    category: "TRANSPORT",
    title: "RESET SCENARIO",
    badge: { label: "RELOAD", tone: "crimson" },
    what: "Cleanly reboots the Block II AGC, reloads erasable RAM, and resets Eagle's 6-DOF state to the beginning of the active scenario.",
    howToRead:
      "Use after experimenting with manual flight, fault injections, or Physics Lab perturbations.",
    now: snapshot ? `MET ${formatMet(snapshot.vehicle.missionTimeSec)}` : "READY",
    means: "Click to restart the active scenario cleanly from its initial orbital checkpoint.",
    tone: "crimson",
  };
}

export function buildTimeScalePopup(
  scale: number,
  currentScale: number,
  autoTimeScale: boolean
): PopupContent {
  const isManualMatch = !autoTimeScale && Math.abs(currentScale - scale) < 1e-4;
  const isAutoMatch = autoTimeScale && Math.abs(currentScale - scale) < 1e-4;
  return {
    category: "TRANSPORT",
    title: `FIXED TIME WARP (${scale}×)`,
    badge: {
      label: isManualMatch ? "ACTIVE" : isAutoMatch ? "AUTO PICK" : `${scale}×`,
      tone: isManualMatch || isAutoMatch ? "cyan" : "muted",
    },
    what: "Locks the simulation rate to a fixed multiple of real time while preserving deterministic 40 Hz physics and bit-exact AGC execution.",
    howToRead:
      "0.25× gives slow-motion inspection for landing/alarms; 1× is real time; 8×–16× fast-forwards the 12-minute descent identically.",
    now: isManualMatch
      ? `LOCKED AT ${scale}×`
      : isAutoMatch
        ? `AUTO WARP CURRENTLY AT ${scale}×`
        : `CURRENT RATE: ${currentScale}×`,
    means: isManualMatch
      ? `Simulation is advancing at a fixed ${scale}× speed.`
      : `Click to override AUTO warp and lock simulation speed to ${scale}×.`,
    tone: isManualMatch || isAutoMatch ? "cyan" : "muted",
  };
}

export function buildAudioPopup(
  kind: "MASTER" | "BGM" | "SFX",
  soundState: SoundEngineState
): PopupContent {
  if (kind === "MASTER") {
    return {
      category: "TRANSPORT",
      title: "OBSERVATORY AUDIO ENGINE",
      badge: {
        label: soundState.muted ? "MUTED" : soundState.unlocked ? "LIVE" : "LOCKED",
        tone: soundState.muted ? "muted" : soundState.unlocked ? "emerald" : "amber",
      },
      what: "Master audio switch combining procedural cockpit SFX (DSKY boops, alarm klaxons, engine shudders) and a 4-stage adaptive Voltaflora soundtrack.",
      howToRead:
        "Music crossfades automatically across P63 Braking, P64 Approach, P65/P66 Terminal, and P68 Tranquility Base.",
      now: soundState.muted
        ? "MUTED"
        : soundState.unlocked
          ? `PLAYING: ${soundState.activeTrackTitle}`
          : "AWAITING FIRST CLICK",
      means: soundState.muted
        ? "All music and cockpit sound effects are silenced. Click to unmute."
        : soundState.unlocked
          ? `Audio active — currently scoring the ${soundState.activeStage} mission phase.`
          : "Browsers require one click to unlock Web Audio. Click to enable audio.",
      tone: soundState.muted ? "muted" : "emerald",
    };
  }
  if (kind === "BGM") {
    const active = soundState.musicEnabled && !soundState.muted;
    return {
      category: "TRANSPORT",
      title: "STAGE-REACTIVE SOUNDTRACK",
      badge: { label: soundState.musicEnabled ? "ON" : "OFF", tone: active ? "cyan" : "muted" },
      what: "Toggles the soothing 4-track ambient mission soundtrack that adapts intensity to each powered descent phase.",
      howToRead:
        "Independent from cockpit SFX — mute music while keeping DSKY beeps and thruster audio.",
      now: soundState.musicEnabled ? `ON (${soundState.activeTrackTitle})` : "OFF",
      means: active
        ? "Adaptive stage soundtrack is active."
        : soundState.muted
          ? "Music is enabled but master audio is currently muted."
          : "Background music is turned off.",
      tone: active ? "cyan" : "muted",
    };
  }
  const active = soundState.sfxEnabled && !soundState.muted;
  return {
    category: "TRANSPORT",
    title: "COCKPIT & ENGINE SFX",
    badge: { label: soundState.sfxEnabled ? "ON" : "OFF", tone: active ? "cyan" : "muted" },
    what: "Toggles synthesized Web Audio hardware feedback: DSKY key boops, 1202/1201 alarm tones, DPS rumble, RCS pulses, and contact light chimes.",
    howToRead:
      "Audible cues let you hear RCS thruster firing, throttle changes, and alarms even while focusing on the 3D viewport.",
    now: soundState.sfxEnabled ? "ON" : "OFF",
    means: active
      ? "Procedural spacecraft and DSKY sound effects are active."
      : soundState.muted
        ? "SFX are enabled but master audio is muted."
        : "Cockpit and thruster sound effects are turned off.",
    tone: active ? "cyan" : "muted",
  };
}

export function buildPerfPopup(snapshot: ObservatorySnapshot): PopupContent {
  const stepMs = snapshot.perf.stepMs;
  const mct = snapshot.perf.agcCyclesPerStep;
  const healthy = stepMs < 10;
  return {
    category: "AGC CORE",
    title: "WORKER TIMING & AGC CYCLES",
    badge: { label: healthy ? "REALTIME" : "HEAVY", tone: healthy ? "emerald" : "amber" },
    what: "Measures how long the Web Worker takes to compute each physics + AGC tick (STEP ms) and how many 11.7 µs AGC Memory Cycle Times (MCT) ran.",
    howToRead:
      "Under 16.7 ms keeps the simulation comfortably ahead of 60 FPS; ~2,136 MCT corresponds to one deterministic 25 ms closed-loop step.",
    now: `${stepMs.toFixed(1)} ms/step · ${mct} MCT`,
    means: healthy
      ? "Web Worker has abundant CPU headroom with zero UI thread blocking."
      : "High time-warp load — worker is computing multiple deterministic 40 Hz substeps per frame.",
    tone: healthy ? "emerald" : "amber",
  };
}

/* ============================================================================
 * Center Viewport Flight Stats Bar & Scale Bar Popups
 * ============================================================================ */

export function buildFlightStatPopup(
  cell: "VEL" | "ALT" | "TGT" | "THR" | "FUEL" | "ORB",
  stats: OrbitalFlightStats | null,
  vehicle: VehicleState6Dof | null
): PopupContent {
  if (!stats || !vehicle) {
    return {
      category: "TELEMETRY",
      title: `${cell} TELEMETRY`,
      badge: { label: "STANDBY", tone: "muted" },
      what: "Real-time computed flight telemetry derived from Eagle's 6-DOF lunar state vector.",
      howToRead: "Populates automatically once the simulation worker initializes.",
      now: "AWAITING TELEMETRY",
      means: "Worker is initializing the powered descent state.",
      tone: "muted",
    };
  }

  if (cell === "VEL") {
    const vVert = stats.verticalSpeedMps;
    const vHoriz = stats.horizontalSpeedMps;
    const spd = stats.surfaceSpeedMps;
    let means: string;
    let tone: PopupTone = "cyan";
    if (stats.isSurface) {
      means = "Eagle is stationary on the lunar surface at Tranquility Base.";
      tone = "emerald";
    } else if (vHoriz > 400) {
      means =
        "High braking velocity — Eagle is shedding orbital speed horizontally while controlling descent rate.";
    } else if (vHoriz > 25) {
      means =
        "Approach velocity — transitioning from horizontal braking toward the vertical landing corridor.";
    } else if (vVert < -3.2) {
      means =
        "Fast sink rate near surface — watch the DPS throttle arrest descent below 3 m/s before touchdown.";
      tone = "amber";
    } else {
      means =
        "Gentle terminal hover speed — well within safe lunar landing gear envelope (< 3 m/s vertical, < 1.2 m/s lateral).";
      tone = "emerald";
    }
    return {
      category: "TELEMETRY",
      title: "SURFACE VELOCITY (V↓ / V→)",
      badge: { label: stats.isSurface ? "AT REST" : "SURFACE REF", tone },
      what: "Total speed relative to the rotating Moon, split into vertical rate (V↓ negative = descending) and horizontal ground speed (V→).",
      howToRead:
        "During P63, V→ drops from ~1,694 m/s to ~150 m/s. Before touchdown, both V↓ and V→ should converge near 0 to −1 m/s.",
      now: `${formatHudSpeed(spd)} m/s  (V↓ ${formatHudSpeed(vVert, true)} · V→ ${formatHudSpeed(vHoriz)})`,
      means,
      tone,
    };
  }

  if (cell === "ALT") {
    const alt = stats.altitudeM;
    const lrLock = vehicle.radar.rangeLock;
    let means: string;
    let tone: PopupTone = "cyan";
    if (stats.isSurface) {
      means = "Footpads are resting directly on the Tranquility Base terrain surface.";
      tone = "emerald";
    } else if (alt < 25) {
      means = "Final hover — 1.7 m contact probes are moments from touching lunar regolith.";
      tone = "amber";
    } else if (alt < 2500) {
      means = lrLock
        ? "Inside approach / terminal corridor with live Landing Radar terrain updates feeding the AGC."
        : "Approach altitude — flying on inertial navigation while awaiting radar range lock.";
      tone = lrLock ? "emerald" : "amber";
    } else {
      means = lrLock
        ? "High braking altitude with Landing Radar already locked onto the lunar surface."
        : "High braking altitude — above Landing Radar grazing angle; AGC navigates purely via IMU PIPAs.";
    }
    return {
      category: "TELEMETRY",
      title: "ALTITUDE ABOVE GROUND (AGL)",
      badge: { label: stats.isSurface ? "CONTACT" : lrLock ? "LR LOCK" : "INERTIAL", tone },
      what: "True height of Eagle's footpads above the local sculpted lunar terrain directly underneath the spacecraft.",
      howToRead:
        "Sub-label shows whether the Landing Radar (LR LOCK) is measuring terrain directly or if guidance is currently purely INERTIAL.",
      now: `${formatHudDistance(alt)} AGL`,
      means,
      tone,
    };
  }

  if (cell === "TGT") {
    const dist = stats.targetDistanceM;
    const cue =
      dist < 1
        ? "ON SITE"
        : `${Math.round(stats.targetBearingDeg).toString().padStart(3, "0")}° ${stats.targetCardinal}`;
    let means: string;
    let tone: PopupTone = "cyan";
    if (dist < 25) {
      means = stats.isSurface
        ? `Pinpoint touchdown just ${dist.toFixed(1)} m from the Tranquility Base target beacon.`
        : `Directly over the Tranquility Base landing bullseye (${dist.toFixed(1)} m).`;
      tone = "emerald";
    } else if (dist < 500) {
      means = `Final approach — ${Math.round(dist)} m remaining along bearing ${cue} to Tranquility Base.`;
      tone = "emerald";
    } else if (dist < 10_000) {
      means = `Closing on High/Low Gate — Tranquility Base lies ${formatHudDistance(dist)} ahead (${cue}).`;
    } else {
      means = `Uprange in braking flight — ${formatHudDistance(dist)} ground track remaining to Tranquility Base (${cue}).`;
    }
    return {
      category: "TELEMETRY",
      title: "TARGET DISTANCE & BEARING",
      badge: { label: dist < 25 ? "ON TARGET" : cue, tone },
      what: "Great-circle horizontal distance and compass bearing (0°=N, 90°=E, 180°=S, 270°=W) from Eagle to Tranquility Base (0.674°N, 23.473°E).",
      howToRead:
        "Eagle approaches from East to West (bearing ~270° W). At touchdown, values under 50 m represent pinpoint AGC accuracy.",
      now: `${formatHudDistance(dist)} · BRG ${cue}`,
      means,
      tone,
    };
  }

  if (cell === "THR") {
    const active = stats.thrustKn > 0.05;
    const twr = stats.lunarTwr;
    let means: string;
    let tone: PopupTone = active ? "amber" : "muted";
    if (!active) {
      means = "Descent Propulsion System is shut down (0 kN) — zero engine thrust.";
    } else if (twr > 1.8) {
      means = `High braking thrust (TWR ${twr.toFixed(2)}) — strongly decelerating Eagle against lunar gravity and orbital velocity.`;
    } else if (twr >= 0.9 && twr <= 1.15) {
      means = `Hover balance (TWR ${twr.toFixed(2)} ≈ 1.0) — engine thrust closely matches Eagle's lunar weight for gentle controlled descent.`;
      tone = "emerald";
    } else if (twr > 1.15) {
      means = `Net upward deceleration (TWR ${twr.toFixed(2)} > 1.0) — arresting sink rate and horizontal momentum.`;
    } else {
      means = `Throttle below lunar weight (TWR ${twr.toFixed(2)} < 1.0) — gravity is gently accelerating Eagle downward.`;
    }
    return {
      category: "TELEMETRY",
      title: "DPS THRUST & LUNAR TWR",
      badge: { label: active ? `TWR ${twr.toFixed(2)}` : "CUTOFF", tone },
      what: "Live Descent Propulsion System thrust in kilonewtons (max ~45.0 kN) and Lunar Thrust-to-Weight Ratio (thrust ÷ local lunar weight).",
      howToRead:
        "TWR = 1.00 hovers effortlessly in lunar gravity (1.62 m/s²). Above 1.0 decelerates descent; below 1.0 lets Eagle sink.",
      now: `${stats.thrustKn.toFixed(1)} kN  ·  Lunar TWR ${twr.toFixed(2)}`,
      means,
      tone,
    };
  }

  if (cell === "FUEL") {
    const pct = stats.dpsPropellantPct;
    const dv = Math.round(stats.remainingDeltaVMps);
    const low = vehicle.propellant.lowLevelLight || pct < 10;
    const crit = pct < 3;
    const tone: PopupTone = crit ? "crimson" : low ? "amber" : "emerald";
    let means: string;
    if (crit) {
      means = `Critical propellant reserve (${dv} m/s ΔV left) — land immediately or risk descent engine depletion.`;
    } else if (low) {
      means = `Low-level propellant regime (${dv} m/s ΔV, ~${Math.round(vehicle.propellant.hoverSecondsRemaining)} s hover) — historical Apollo 11 landed with ~25–45 s remaining.`;
    } else {
      means = `Healthy DPS propellant reserve (${vehicle.propellant.dpsPropellantTotalKg.toFixed(0)} kg / ${dv} m/s ΔV via Tsiolkovsky rocket equation).`;
    }
    return {
      category: "TELEMETRY",
      title: "DPS PROPELLANT & REMAINING ΔV",
      badge: { label: crit ? "CRITICAL" : low ? "LOW LEVEL" : "NOMINAL", tone },
      what: "Remaining Descent Stage Aerozine-50 / N₂O₄ propellant percentage and theoretical remaining ΔV computed via the Tsiolkovsky equation (Isp ≈ 311 s).",
      howToRead:
        "Emerald = comfortable margin, amber (<10%) = low-level caution light, crimson (<3%) = Bingo fuel.",
      now: `${pct.toFixed(1)}% (${vehicle.propellant.dpsPropellantTotalKg.toFixed(0)} kg) · ΔV ${dv} m/s`,
      means,
      tone,
    };
  }

  // ORB
  const apText = formatApsisLabel(stats.apoapsisM, "Ap", stats.orbitRegime);
  const peText = formatApsisLabel(stats.periapsisM, "Pe", stats.orbitRegime);
  const incText =
    stats.inclinationDeg !== null
      ? `${stats.inclinationDeg.toFixed(1)}° ${stats.isRetrograde ? "RET" : "PRO"}`
      : "---";
  let means: string;
  let tone: PopupTone = "cyan";
  if (stats.isSurface) {
    means = "On the lunar surface — no orbital trajectory; Eagle is anchored to Tranquility Base.";
    tone = "emerald";
  } else if (stats.isSuborbital) {
    means =
      "Suborbital descent trajectory — periapsis is below the lunar surface (IMPACT), meaning Eagle will intersect the Moon as braking finishes.";
    tone = "amber";
  } else {
    means = `Closed lunar orbit (${incText}) — periapsis is still above the lunar surface while braking reduces orbital energy.`;
  }
  return {
    category: "TELEMETRY",
    title: "OSCULATING LUNAR ORBIT (Ap / Pe / INC)",
    badge: {
      label: stats.isSurface ? "SURFACE" : stats.isSuborbital ? "SUBORBITAL" : "ORBITAL",
      tone,
    },
    what: "Instantaneous two-body Keplerian orbit computed from Eagle's inertial position and velocity around the Moon: Apoapsis (Ap), Periapsis (Pe), and equatorial Inclination (INC).",
    howToRead:
      "As P63 brakes, Pe drops below 0 m (amber IMPACT) — that is desired for landing! RET = retrograde (Apollo 11 flew East-to-West equatorial).",
    now: stats.isSurface
      ? "SURFACE · TRANQUILITY BASE"
      : `Ap ${apText} · Pe ${peText} · INC ${incText}`,
    means,
    tone,
  };
}

export function buildScaleBarPopup(
  cameraState: CameraState,
  metrics: ScaleBarMetrics,
  refPlane = "AT LM",
  surfaceSpanM: number | null = null
): PopupContent {
  const distText = formatCameraDistance(cameraState.distanceM);
  const modeText = formatCameraModeCaption(cameraState.mode);
  const surfText = surfaceSpanM !== null ? formatCameraDistance(surfaceSpanM) : null;
  return {
    category: "VIEWPORT",
    title: "DYNAMIC 3D VIEWPORT SCALE BAR",
    badge: { label: `${metrics.label} ${refPlane}`, tone: "cyan" },
    what: "Visual ruler showing the exact real-world length of the cyan bracket at the camera's focus plane (at LM-5 Eagle or on the lunar surface), plus its projected span on the lunar terrain below.",
    howToRead:
      "CAM shows how far the camera sits from the focused target. When Eagle is high above the Moon, SURF ≈ tells you how wide the exact same bracket spans down on the lunar surface.",
    now: surfText
      ? `${metrics.label} (${refPlane}) · CAM ${distText} · SURF ≈${surfText}`
      : `${metrics.label} (${refPlane}) · ${modeText} CAM ${distText}`,
    means: surfText
      ? `One bracket width measures ${metrics.label} at Eagle (${distText} from camera), and projects to ≈${surfText} down on the lunar surface below.`
      : `At ${distText} camera distance (${cameraState.fovDeg.toFixed(0)}° FOV), one bracket width spans exactly ${metrics.label} at ${refPlane.toLowerCase()}.`,
    tone: "cyan",
  };
}

export function buildCrewBannerPopup(callout: CrewTapeEvent | null): PopupContent {
  return {
    category: "MISSION",
    title: "APOLLO 11 AIR-TO-GROUND VOICE LOOP",
    badge: {
      label: callout ? callout.speaker : "STANDBY",
      tone: callout?.highlight ? "amber" : "cyan",
    },
    what: "Synchronized historical Apollo 11 radio callouts between Neil Armstrong (CDR), Buzz Aldrin (LMP), Charlie Duke (CAPCOM), and Flight Control (GUIDO).",
    howToRead:
      "Callouts trigger automatically as the simulation crosses matching mission phases, alarms (1202/1201), radar lock, and landing events.",
    now: callout ? `${callout.getLabel} · ${callout.speaker}` : "CHANNEL OPEN — STANDBY",
    means: callout
      ? `Latest historical transmission: “${callout.text}”`
      : "No active transmission right now; callouts will appear at key mission milestones.",
    tone: callout?.highlight ? "amber" : "cyan",
  };
}

export function buildInspectorTabPopup(
  tab: "AGC" | "GUIDANCE" | "VEHICLE",
  activeTab: "AGC" | "GUIDANCE" | "VEHICLE"
): PopupContent {
  const isActive = tab === activeTab;
  if (tab === "AGC") {
    return {
      category: "AGC CORE",
      title: "AGC CORE PROCESS INSPECTOR",
      badge: { label: isActive ? "OPEN" : "TAB", tone: isActive ? "cyan" : "muted" },
      what: "Exposes the live Block II Apollo Guidance Computer internals: 15-bit registers, Executive load, WAITLIST, opcode trace, I/O channels, and erasable RAM.",
      howToRead:
        "Watch authentic octal words and 15-bit hardware channel LEDs toggle as Luminary flight software steers Eagle.",
      now: isActive ? "ACTIVE INSPECTOR TAB" : "CLICK TO INSPECT AGC CORE",
      means: isActive
        ? "Currently displaying live Block II CPU registers, trace, and I/O bus."
        : "Switch to inspect the live opcode execution and hardware channels.",
      tone: isActive ? "cyan" : "muted",
    };
  }
  if (tab === "GUIDANCE") {
    return {
      category: "GUIDANCE",
      title: "DAP & KLUMPP GUIDANCE INSPECTOR",
      badge: { label: isActive ? "OPEN" : "TAB", tone: isActive ? "cyan" : "muted" },
      what: "Visualizes the 3-axis Digital Autopilot phase-plane switching laws, Klumpp polynomial guidance targets, IMU gimbals, and 4-beam Landing Radar.",
      howToRead:
        "Use this tab to understand *why* the AGC is firing RCS jets, throttling the DPS, or locking onto radar beams.",
      now: isActive ? "ACTIVE INSPECTOR TAB" : "CLICK TO INSPECT GUIDANCE",
      means: isActive
        ? "Currently displaying live DAP phase planes, Klumpp state vector, and IMU/Radar sensors."
        : "Switch to inspect autopilot control laws and sensor lock status.",
      tone: isActive ? "cyan" : "muted",
    };
  }
  return {
    category: "VEHICLE",
    title: "VEHICLE & 6-DOF PHYSICS INSPECTOR",
    badge: { label: isActive ? "OPEN" : "TAB", tone: isActive ? "cyan" : "muted" },
    what: "Shows LM-5 Eagle's rigid-body flight profile, shifting mass/CG/inertia tensor, fuel slosh, DPS trim gimbal, 16 RCS jets, 4 landing legs, and event log.",
    howToRead:
      "Compare spacecraft physical truth here against what the AGC believes inside AGC CORE and DAP & GUIDANCE.",
    now: isActive ? "ACTIVE INSPECTOR TAB" : "CLICK TO INSPECT 6-DOF VEHICLE",
    means: isActive
      ? "Currently displaying live 6-DOF spacecraft propulsion, mass, and landing gear telemetry."
      : "Switch to inspect physical spacecraft health, propellant, and touchdown forces.",
    tone: isActive ? "cyan" : "muted",
  };
}
