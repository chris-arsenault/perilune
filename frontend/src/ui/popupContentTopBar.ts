import type { InspectorTab } from "./guidedTour";
import {
  RIG_LAYER_LABELS,
  SOUNDTRACK_TRACKS,
  type RigLayerId,
  type SoundEngineState,
} from "../audio";
import type {
  AscentRendezvousTelemetry,
  CameraMode,
  CameraState,
  CislunarTelemetry,
  CrewTapeEvent,
  GraphicsSettings,
  GuidancePhase,
  LaunchVehicleTelemetry,
  LvdcAuthority,
  LvdcSnapshot,
  MapFocusTarget,
  MissionContinuityTelemetry,
  MissionStageId,
  ObservatorySnapshot,
  OperationMode,
  ReentryTelemetry,
  RenderOverlayFlags,
  SimScenarioPreset,
  TouchdownStatus,
  VehicleState6Dof,
} from "../contracts";
import {
  formatGet,
  formatMass,
  formatMet,
  formatPhaseLabel,
  formatPresetLabel,
  formatThrust,
  formatTouchdownStatus,
  safeFinite,
} from "./format";
import {
  GRAPHICS_SETTING_ITEMS,
  GRAPHICS_SETTING_MAP,
  countEnabledGraphicsSettings,
  getGraphicsPresetMode,
  type GraphicsPresetChoice,
  type GraphicsPresetMode,
} from "./graphicsSettings";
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
import { STAGE_UI_META, getStageUiMeta, type StageCameraMeta } from "./stageRegistry";

/* ============================================================================
 * TopBar Popups
 * ============================================================================ */

export function buildDockTogglePopup(
  side: "left" | "right",
  open: boolean,
  stageId: MissionStageId = "POWERED_DESCENT"
): PopupContent {
  const isLeft = side === "left";
  const { capabilities } = getStageUiMeta(stageId);
  return {
    category: "VIEWPORT",
    title: isLeft ? "FLIGHT DECK DOCK" : "DEEP INSPECTOR DOCK",
    badge: { label: open ? "OPEN" : "HIDDEN", tone: open ? "cyan" : "muted" },
    what: isLeft
      ? "Shows or hides the left Flight Deck console (Block II DSKY, FDAI 8-Ball, and Hand Controller / Physics Lab)."
      : capabilities.hasLpd
        ? "Shows or hides the right Deep Process Inspector (Block II AGC core, DAP & Klumpp guidance, 6-DOF vehicle telemetry, and Mission Control MESSAGES)."
        : capabilities.hasReentry
          ? "Shows or hides the right Deep Process Inspector (Block II CMC core, P40 TEI & P61–P67 lifting entry guidance, 6-DOF CM-107 Columbia return telemetry, and Mission Control MESSAGES)."
          : capabilities.hasAscent
            ? "Shows or hides the right Deep Process Inspector (Block II LGC core, P12 / P32–P35 ascent & rendezvous guidance, 6-DOF LM-5 Ascent Stage telemetry, and Mission Control MESSAGES)."
            : capabilities.hasCislunar
              ? "Shows or hides the right Deep Process Inspector (Block II CMC core, P15 / P40 cislunar guidance, 6-DOF CSM-107 Columbia telemetry, and Mission Control MESSAGES)."
              : "Shows or hides the right Deep Process Inspector (Block II CMC core, P11 / IGM ascent guidance, 6-DOF Saturn V telemetry, and Mission Control MESSAGES).",
    howToRead:
      "Highlighted cyan means the dock is visible. Collapse either dock to widen the 3D vector wireframe viewport.",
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

export function buildHelpButtonPopup(): PopupContent {
  return {
    category: "MISSION",
    title: "HELP",
    what: "Opens a plain-English guide to the flights, the displays and the computer.",
    howToRead: "Pick a topic to read about it. The guided tour can be started from there too.",
    now: "READY",
    means: "Click for the full guide. The simulation keeps running unless you pause it.",
    tone: "cyan",
  };
}

export function buildLearnButtonPopup(stageId: MissionStageId = "LAUNCH_TLI"): PopupContent {
  const stageMeta = getStageUiMeta(stageId);
  return {
    category: "MISSION",
    title: "LEARN · MISSION WHITEBOARDS",
    badge: { label: "4 MODULES", tone: "emerald" },
    what: "Opens the live dark-blueprint Apollo 11 Learning Studio with 4 interactive Mission Control whiteboards: Mission & Stack, AGC & Info Flow, Orbits & Rendezvous, and Reentry Corridor.",
    howToRead:
      "Switch across all 4 live-patched whiteboards, follow the active mission focus, click any block to inspect its physics or flight software, or open each module's interactive mini-lab.",
    now: `LIVE SYNC · ${stageMeta.descriptor.shortLabel}`,
    means:
      "Explore Saturn V staging, launch windows, Block II AGC 1202 alarms & DAP phase planes, 26.6° coelliptic rendezvous, and Earth's 2.4° reentry corridor while telemetry updates live.",
    tone: "emerald",
  };
}

export function buildRomBadgePopup(
  romName: string | null,
  romVersion: string | null,
  stageId: MissionStageId = "POWERED_DESCENT",
  lvdc: LvdcSnapshot | null = null
): PopupContent {
  const { popupCopy, capabilities } = getStageUiMeta(stageId);
  const authoritySuffix = lvdc
    ? lvdc.authority === "LVDC_PRIMARY"
      ? " · LVDC PRI"
      : lvdc.authority === "CMC_BACKUP"
        ? " · CMC BKUP"
        : " · CMC PRI"
    : "";
  const howToRead = capabilities.hasLaunchStaging
    ? "IBM LVDC steers Saturn V TVC & staging in AUTO while Block II CMC executes real opcodes over hardware channels in P11 Monitor (taking over as CMC BACKUP in MANUAL)."
    : capabilities.hasCislunar
      ? "IBM LVDC steers S-IVB TLI until SECO-2 detachment; Block II CMC Colossus runs real opcodes over hardware channels as P15 Monitor during TLI and primary for Columbia thereafter until LM-5 Eagle's Block II LGC takes over for LM undocking and DOI."
      : capabilities.hasReentry
        ? "Every AJ10-137 SPS TEI burn, Service Module jettison, 12-jet CM-RCS lifting bank reversal, and DSKY update comes strictly from this Block II CMC executing real opcodes across P40 & P61–P67."
        : capabilities.hasAscent
          ? "Every RS-18 APS ignition/cutoff, 16-jet RCS rendezvous burn, and DSKY update comes strictly from this Block II LGC executing real opcodes across P12 & P32–P35."
          : "Every steering command, DPS throttle setting, and DSKY update comes strictly from this Block II LGC executing real opcodes over hardware channels.";
  return {
    category: "MISSION",
    title: popupCopy.computerTitle,
    badge: { label: romName ? "LOADED" : "BOOTING", tone: romName ? "cyan" : "amber" },
    what: popupCopy.romWhat,
    howToRead,
    now: romName
      ? `${romName}${romVersion ? ` (v${romVersion})` : ""}${authoritySuffix}`
      : "INITIALIZING",
    means: romName
      ? popupCopy.romActiveMeans
      : "Assembling rope memory image and booting the Block II CPU.",
    tone: romName ? "cyan" : "amber",
  };
}

export function buildLvdcAuthorityPopup(
  lvdc: LvdcSnapshot | null,
  stageId: MissionStageId = "LAUNCH_TLI",
  cislunar: CislunarTelemetry | null = null
): PopupContent {
  const isCislunar = getStageUiMeta(stageId).capabilities.hasCislunar;
  const resolvedAuthority: LvdcAuthority =
    lvdc?.authority ??
    (isCislunar && cislunar && cislunar.stackConfig !== "SIVB_STACK" ? "DETACHED" : "LVDC_PRIMARY");

  if (resolvedAuthority === "CMC_BACKUP") {
    return {
      category: "CONTROL",
      title: "FLIGHT COMPUTER AUTHORITY: CMC BACKUP",
      badge: { label: "CMC BKUP", tone: "amber" },
      what: isCislunar
        ? "Manual pilot override transferred S-IVB TLI steering authority from the Saturn V Instrument Unit LVDC to the Block II Command Module Computer (CMC Colossus), mirroring Apollo's real LVDC-to-CMC backup guidance switch."
        : "Manual pilot override transferred active Saturn V steering authority from the Instrument Unit IBM LVDC to the Block II Command Module Computer (CMC Colossus), mirroring Apollo's real LVDC-to-CMC backup guidance switch.",
      howToRead:
        "CMC BKUP (amber) means Block II CMC is steering the engine gimbals from your hand controller/keyboard while IBM LVDC remains powered in standby.",
      now: lvdc
        ? `CMC BACKUP · LVDC STANDBY (${lvdc.majorModeLabel} · CYC ${Math.trunc(safeFinite(lvdc.cycleCount, 0)).toLocaleString()})`
        : "CMC BACKUP OVERRIDE",
      means:
        "Block II CMC Colossus is actively steering the engines under your manual override. Switch back to AUTO to restore LVDC PRIMARY.",
      tone: "amber",
      hint: "SWITCH TO AUTO FOR LVDC PRIMARY",
    };
  }

  if (resolvedAuthority === "DETACHED") {
    return {
      category: "CONTROL",
      title: "FLIGHT COMPUTER AUTHORITY: CMC PRIMARY",
      badge: { label: "CMC PRI", tone: "emerald" },
      what: "Following S-IVB SECO-2 and separation, the Saturn V Instrument Unit IBM LVDC is permanently detached. Block II CMC (COLOSSUS-249) holds 100% primary command of CSM-107 Columbia.",
      howToRead:
        "CMC PRI (emerald) confirms all SM RCS docking maneuvers, Passive Thermal Control (PTC) roll, and AJ10-137 SPS LOI-1 capture burns are commanded solely by Block II CMC Colossus.",
      now: "CMC PRIMARY · LVDC DETACHED",
      means:
        "Block II CMC Colossus has 100% primary command of P20 TD&E docking, P00 Translunar Coast/PTC, and P40 SPS LOI-1 lunar capture.",
      tone: "emerald",
    };
  }

  // LVDC_PRIMARY
  const vgStr = lvdc ? `VG ${Math.round(safeFinite(lvdc.velocityToGoMps, 0))} m/s` : "ACTIVE";
  const tgoStr = lvdc ? `TGO ${safeFinite(lvdc.timeToCutoffSec, 0).toFixed(1)} s` : "";
  const nowStr = lvdc
    ? `LVDC PRIMARY · ${lvdc.majorModeLabel} · ${vgStr} · ${tgoStr}`
    : isCislunar
      ? "LVDC PRIMARY · S-IVB TLI"
      : "LVDC PRIMARY · SATURN V ASCENT";

  if (isCislunar) {
    return {
      category: "CONTROL",
      title: "FLIGHT COMPUTER AUTHORITY: LVDC (S-IVB TLI)",
      badge: { label: "LVDC PRI", tone: "cyan" },
      what: "During S-IVB Trans-Lunar Injection, the Saturn V Instrument Unit IBM LVDC actively steers the J-2 engine (target VG = 3,158.6 m/s) and commands SECO-2 using its ST-124M inertial platform while Block II CMC runs P15 Monitor.",
      howToRead:
        "LVDC PRI (cyan) during S-IVB TLI; CMC BKUP (amber) if you switch to MANUAL while P15 is running; switches permanently to CMC PRI (emerald) once S-IVB detaches after SECO-2.",
      now: nowStr,
      means:
        "IBM LVDC is steering the S-IVB J-2 burn toward lunar transfer; Block II CMC Colossus monitors in P15 and assumes 100% primary command after SECO-2.",
      tone: "cyan",
      hint: "SWITCH TO MANUAL FOR CMC BACKUP",
    };
  }

  return {
    category: "CONTROL",
    title: "FLIGHT COMPUTER AUTHORITY: LVDC PRIMARY",
    badge: { label: "LVDC PRI", tone: "cyan" },
    what: "IBM's Saturn V Launch Vehicle Digital Computer (LVDC) inside the Instrument Unit holds primary steering and staging authority across all three Saturn V stages using its independent ST-124M inertial platform.",
    howToRead:
      "LVDC PRI (cyan) = Instrument Unit steers TVC & staging while Block II CMC runs P11 Monitor on its own IMU. Switch to MANUAL to transfer steering to CMC BKUP (amber).",
    now: nowStr,
    means:
      "IBM LVDC is actively steering the Saturn V F-1 / J-2 engine gimbals and sequencing cutoffs & staging; Block II CMC Colossus monitors in P11 and stands by as backup.",
    tone: "cyan",
    hint: "SWITCH TO MANUAL FOR CMC BACKUP",
  };
}

export function buildContinuousMissionBadgePopup(
  mission: MissionContinuityTelemetry,
  activeStage: MissionStageId
): PopupContent {
  const tone: PopupTone = mission.continuousMission ? "emerald" : "cyan";
  const stageMeta = getStageUiMeta(activeStage);
  return {
    category: "MISSION",
    title: mission.continuousMission
      ? "CONTINUOUS FULL MISSION (ZERO-RESET)"
      : "CONTINUOUS MISSION FROM CHECKPOINT",
    badge: {
      label: `${mission.activeLeg} · ${mission.handoffCount} HO`,
      tone,
    },
    what: "Apollo 11 flies continuously from KSC LC-39A through Earth Orbit, TLI, TD&E, Translunar Coast, MCC-2, LOI-1, LM Undocking, DOI, Powered Descent, Tranquility Base liftoff, Coelliptic Rendezvous docking, TEI, Reentry, and Pacific Ocean Splashdown without resetting state or propellant.",
    howToRead:
      "The LAUNCH · CISLUNAR · DESCENT · ASCENT · RETURN stage tabs advance automatically as exact coordinate handoffs occur; clicking any stage or preset jumps directly to that exploration/debug checkpoint and continues seamlessly forward from there.",
    now: `ACTIVE LEG: ${mission.activeLeg} (${stageMeta.descriptor.shortLabel}) · GET ${formatGet(mission.missionElapsedSec)} · ${mission.handoffCount} exact handoff${mission.handoffCount === 1 ? "" : "s"}`,
    means: mission.continuousMission
      ? "Running the unbroken 195-hour LC-39A → Tranquility Base → Lunar Orbit Hard Dock → Pacific Splashdown mission with full propellant continuity."
      : "Started from a jump-in checkpoint and flying continuously forward across upcoming mission legs.",
    tone,
  };
}

export function buildStageSwitchPopup(
  targetStage: MissionStageId,
  activeStage: MissionStageId
): PopupContent {
  const meta = getStageUiMeta(targetStage);
  const { popupCopy } = meta;
  const isActive = targetStage === activeStage;
  const activeTone = isActive ? popupCopy.stageTone : "muted";
  return {
    category: "MISSION",
    title: popupCopy.stageTitle,
    badge: {
      label: isActive ? "ACTIVE LEG" : "JUMP-IN",
      tone: activeTone,
    },
    what: popupCopy.stageWhat,
    howToRead:
      "Tracks live leg progression (LAUNCH → CISLUNAR → DESCENT → ASCENT → RETURN) automatically during continuous flight. Clicking another stage jumps straight to that leg as an exploration/debug checkpoint and continues seamlessly forward.",
    now: isActive ? popupCopy.stageActiveNow : popupCopy.stageStandbyNow,
    means: isActive ? popupCopy.stageActiveMeans : popupCopy.stageStandbyMeans,
    tone: activeTone,
  };
}

export function buildLaunchStageBadgePopup(
  launch: LaunchVehicleTelemetry | null,
  snapshot: ObservatorySnapshot | null
): PopupContent {
  if (!launch) {
    return {
      category: "VEHICLE",
      title: "SATURN V ACTIVE PROPULSION STAGE",
      badge: { label: "PAD 39A", tone: "muted" },
      what: "Displays which of the Saturn V SA-506's three propulsion stages is currently firing (S-IC 5×F-1, S-II 5×J-2, S-IVB 1×J-2) or Earth Parking Orbit status.",
      howToRead:
        "Tracks engine count through inboard center engine cutoff (CECO: 5→4 engines on S-IC & S-II) and staging separation into orbit.",
      now: "INITIALIZING LAUNCH STACK",
      means: "Loading Saturn V SA-506 at KSC Launch Complex 39A.",
      tone: "muted",
    };
  }
  const engineLabel =
    launch.activeStage === 1
      ? `${launch.enginesActive}×F-1`
      : launch.activeStage === 4
        ? "SECO-1"
        : `${launch.enginesActive}×J-2`;
  const altKm = snapshot ? (snapshot.vehicle.altitudeM / 1000).toFixed(1) : "0.0";
  const tone: PopupTone = launch.activeStage === 4 ? "emerald" : "amber";
  const stageMeans =
    launch.activeStage === 1
      ? launch.centerEngineCutoff
        ? "S-IC center F-1 shut down at T+135.2 s (CECO) to cap axial acceleration under 4 G while four outboard F-1s finish first-stage boost."
        : "Five Rocketdyne F-1 RP-1/LOX engines lifting the 2,948-tonne Saturn V stack off LC-39A."
      : launch.activeStage === 2
        ? launch.centerEngineCutoff
          ? "S-II inboard J-2 shut down early to suppress pogo oscillations while four outboard J-2s accelerate toward staging."
          : "Five LH₂/LOX J-2 engines driving the stack into vacuum; interstage & LES jettison cleanly early in S-II burn."
        : launch.activeStage === 3
          ? "Single S-IVB J-2 engine executing final orbital insertion toward the 185.2 km circular Earth parking orbit."
          : `S-IVB Burn 1 complete (SECO-1) — Apollo 11 stack coasting in ${altKm} km Earth parking orbit ready for TLI.`;

  return {
    category: "VEHICLE",
    title: "SATURN V STAGE & ENGINE CLUSTER",
    badge: { label: `${launch.stageName} · ${engineLabel}`, tone },
    what: "Identifies the active Saturn V propulsion stage, live burning engine count, and major staging milestones (CECO, Interstage, LES jettison).",
    howToRead:
      "Progresses S-IC (5→4 F-1) → S-II (5→4 J-2) → S-IVB (1 J-2) → ORBIT (SECO-1). Interstage drops at T+191.6 s, LES at T+197.9 s.",
    now: `${launch.stageName} (${engineLabel}) · Prop ${launch.stagePropellantPct.toFixed(1)}% · ${launch.interstageAttached ? "INT ATT" : "INT SEP"} · ${launch.lesAttached ? "LES ATT" : "LES SEP"}`,
    means: stageMeans,
    tone,
  };
}

export function buildLaunchGLoadPopup(launch: LaunchVehicleTelemetry | null): PopupContent {
  if (!launch) {
    return {
      category: "TELEMETRY",
      title: "AXIAL G-LOAD & MAX-Q MONITOR",
      badge: { label: "1.0 G", tone: "muted" },
      what: "Measures felt axial acceleration along the Saturn V centerline (in Earth g's) alongside aerodynamic dynamic pressure q (kPa).",
      howToRead:
        "S-IC rises from ~1.2 G at liftoff to ~3.9 G before CECO, then drops sharply on staging. Turns amber near Max-Q (>25 kPa) or high G (>3.5 G).",
      now: "PAD STANDBY",
      means: "Waiting for Saturn V launch telemetry.",
      tone: "muted",
    };
  }
  const g = launch.axialGLoad;
  const qKpa = launch.aero.dynamicPressurePa / 1000;
  const maxQKpa = launch.aero.maxQPa / 1000;
  const highQ = qKpa >= 25;
  const highG = g >= 3.5;
  const tone: PopupTone = highQ || highG ? "amber" : launch.activeStage === 4 ? "emerald" : "cyan";
  let means: string;
  if (launch.activeStage === 4) {
    means = "Zero thrust in Earth parking orbit — crew experiencing 0.0 G microgravity.";
  } else if (highQ) {
    means = `Passing through Maximum Dynamic Pressure (q = ${qKpa.toFixed(1)} kPa, peak ${maxQKpa.toFixed(1)} kPa) — peak aerodynamic stress on the vehicle structure.`;
  } else if (highG) {
    means = `High axial acceleration (${g.toFixed(2)} G) as propellant drains; inboard center engine cutoff limits peak load under 4 G.`;
  } else {
    means = `Nominal ascent acceleration (${g.toFixed(2)} G) with dynamic pressure ${qKpa.toFixed(1)} kPa (peak Max-Q ${maxQKpa.toFixed(1)} kPa).`;
  }
  return {
    category: "TELEMETRY",
    title: "AXIAL G-LOAD & DYNAMIC PRESSURE",
    badge: { label: highQ ? `MAX-Q · ${g.toFixed(1)} G` : `${g.toFixed(2)} G`, tone },
    what: "Live felt axial acceleration (thrust minus aerodynamic drag divided by mass × g₀) and atmospheric dynamic pressure q = ½ρv².",
    howToRead:
      "Liftoff starts ~1.17 G and climbs to ~3.9 G near S-IC burnout. Max-Q peaks near ~34 kPa around T+80 s (Mach 1.7, ~13 km altitude).",
    now: `${g.toFixed(2)} G · q = ${qKpa.toFixed(1)} kPa (Peak ${maxQKpa.toFixed(1)} kPa) · Mach ${launch.aero.machNumber.toFixed(2)}`,
    means,
    tone,
  };
}

export function buildCislunarStatusBadgePopup(
  phase: GuidancePhase,
  cislunar: CislunarTelemetry | null,
  vehicle: VehicleState6Dof | null = null
): PopupContent {
  if (!cislunar) {
    return {
      category: "MISSION",
      title: "CISLUNAR FLIGHT & STACK STATUS",
      badge: { label: "STANDBY", tone: "muted" },
      what: "Summarizes CSM-107 Columbia's active cislunar mission segment (TLI, TD&E, Translunar Coast, MCC, LOI-1, LM Undocking, or DOI) and spacecraft stack configuration.",
      howToRead:
        "Tracks the transition from S-IVB TLI stack → CSM free TD&E docking → docked CSM+LM translunar transfer → lunar orbit → LM-5 undocked DOI.",
      now: "INITIALIZING CISLUNAR STATE",
      means: "Loading CSM-107 Columbia in 185.2 km Earth Parking Orbit prior to TLI.",
      tone: "muted",
    };
  }
  const isLmUndockedPhase = phase === "LM_UNDOCKING" || phase === "DOI_BURN";
  const stackLabel = isLmUndockedPhase
    ? "LM-5 UNDOCKED"
    : cislunar.stackConfig === "SIVB_STACK"
      ? "S-IVB + CSM + LM"
      : cislunar.stackConfig === "CSM_FREE_TDE"
        ? "CSM FREE · TD&E"
        : "CSM + LM DOCKED";
  const dpsBurnActive = phase === "DOI_BURN" && Boolean(vehicle?.dps.ignited);
  const burnActive = cislunar.engineIgnited || dpsBurnActive;
  const activeThrustN =
    dpsBurnActive && !cislunar.engineIgnited ? (vehicle?.dps.thrustN ?? 0) : cislunar.engineThrustN;
  const activeEngineLabel =
    phase === "DOI_BURN"
      ? "LM-5 Eagle DPS"
      : cislunar.activeEngine === "J2_TLI"
        ? "S-IVB J-2"
        : "CSM AJ10-137 SPS";
  const tone: PopupTone =
    phase === "LUNAR_ORBIT"
      ? "emerald"
      : burnActive
        ? "amber"
        : phase === "TDE_DOCKING" || phase === "LM_UNDOCKING"
          ? "amber"
          : "cyan";
  const means = burnActive
    ? `${activeEngineLabel} firing at ${formatThrust(activeThrustN)} with ${Math.round(cislunar.vgoMps)} m/s Vgo remaining.`
    : phase === "LUNAR_ORBIT"
      ? "LOI-1 capture complete — CSM-107 Columbia and LM-5 Eagle are orbiting the Moon."
      : phase === "LM_UNDOCKING"
        ? "LM-5 Eagle is separating from CSM-107 Columbia in lunar orbit and deploying its four landing gear legs prior to DOI."
        : phase === "DOI_BURN"
          ? "LM-5 Eagle is aligned retrograde in lunar orbit awaiting Descent Orbit Insertion (DOI) ignition to lower perilune to 15.2 km."
          : phase === "TDE_DOCKING"
            ? cislunar.lmDocked
              ? "Hard dock confirmed — extracting LM-5 Eagle from the S-IVB SLA petals."
              : `Closing on LM-5 Eagle inside the S-IVB SLA (${cislunar.dockingRangeM.toFixed(1)} m range, ${cislunar.dockingClosureMps.toFixed(2)} m/s closure).`
            : cislunar.ptcRollActive
              ? "Coasting across Earth–Moon 3-body space in slow Passive Thermal Control (PTC) barbecue roll."
              : "Coasting on the cislunar transfer trajectory.";
  return {
    category: "MISSION",
    title: "CISLUNAR STACK & BURN STATUS",
    badge: { label: stackLabel, tone },
    what: "Displays live stack configuration, active main engine (S-IVB J-2, CSM SPS, or LM-5 DPS during DOI), and cislunar / lunar-orbit mission phase.",
    howToRead:
      "Amber during active TLI/SPS/DOI burns or TD&E / LM undocking; cyan during coast; emerald once captured in lunar orbit.",
    now: `${formatPhaseLabel(phase)} · ${stackLabel}${cislunar.ptcRollActive ? " · PTC ROLL" : ""}`,
    means,
    tone,
  };
}

export function buildCislunarSoiBadgePopup(cislunar: CislunarTelemetry | null): PopupContent {
  if (!cislunar) {
    return {
      category: "TELEMETRY",
      title: "SPHERE OF INFLUENCE & EARTH LOS",
      badge: { label: "EARTH SOI", tone: "cyan" },
      what: "Indicates whether Earth or the Moon is currently the dominant gravitational body (Lunar SOI radius ≈ 66,183 km) and alerts when Earth radio line-of-sight is occulted behind the Moon (LOS).",
      howToRead:
        "Switches from EARTH SOI (cyan) to LUNAR SOI (emerald) inside 66,183 km of the Moon, and flashes FAR-SIDE LOS (crimson) behind the lunar limb during LOI-1.",
      now: "EARTH SOI",
      means: "Awaiting live Earth–Moon 3-body state vector.",
      tone: "cyan",
    };
  }
  const inMoonSoi = cislunar.dominantBody === "MOON";
  const los = cislunar.losBehindMoon;
  const tone: PopupTone = los ? "crimson" : inMoonSoi ? "emerald" : "cyan";
  const badgeLabel = los ? "FAR-SIDE LOS" : inMoonSoi ? "LUNAR SOI" : "EARTH SOI";
  const means = los
    ? "CSM-107 Columbia is behind the lunar far side — Earth S-band radio is occulted (Loss of Signal) during the critical LOI-1 capture burn!"
    : inMoonSoi
      ? `Inside the Moon's 66,183 km Sphere of Influence (${formatHudDistance(cislunar.moonDistanceM)} from Moon center) — orbital elements are Moon-centered.`
      : `Dominated by Earth's gravity (${formatHudDistance(cislunar.earthDistanceM)} from Earth, ${formatHudDistance(cislunar.moonDistanceM)} to Moon) — orbital elements are Earth-centered.`;
  return {
    category: "TELEMETRY",
    title: "ACTIVE SOI & EARTH RADIO LINE-OF-SIGHT",
    badge: { label: badgeLabel, tone },
    what: "Tracks the dominant gravitational Sphere of Influence (Earth vs Moon at 66,183 km) and geometric Earth radio occultation behind the Moon's far side.",
    howToRead:
      "EARTH SOI = geocentric orbit/transfer; LUNAR SOI = selenocentric approach/orbit; FAR-SIDE LOS = behind the Moon with no direct Houston radio link.",
    now: `${inMoonSoi ? "LUNAR SOI" : "EARTH SOI"} · ${los ? "RADIO OCCULTED (LOS)" : "EARTH AOS"} · Moon ${formatHudDistance(cislunar.moonDistanceM)}`,
    means,
    tone,
  };
}

export function buildAscentStatusBadgePopup(
  phase: GuidancePhase,
  ascent: AscentRendezvousTelemetry | null
): PopupContent {
  if (!ascent) {
    return {
      category: "MISSION",
      title: "LM-5 ASCENT & RENDEZVOUS STATUS",
      badge: { label: "STANDBY", tone: "muted" },
      what: "Summarizes LM-5 Eagle Ascent Stage status from Tranquility Base pyrotechnic staging and RS-18 APS burn through Coelliptic Rendezvous (CSI → CDH → TPI 26.6° → TPF) to hard dock with CSM-107 Columbia.",
      howToRead:
        "Highlights APS BURN during P12 powered ascent, TPI 26.6° at Terminal Phase Initiation, DOCKING during final closure, and HARD DOCK once mated to Columbia.",
      now: "INITIALIZING ASCENT STAGE",
      means: "Loading LM-5 Eagle Ascent Stage telemetry.",
      tone: "muted",
    };
  }
  const tone: PopupTone =
    ascent.docked || phase === "DOCKED_LUNAR_ORBIT"
      ? "emerald"
      : ascent.apsIgnited ||
          phase === "ASCENT_BURN" ||
          phase === "LUNAR_DOCKING" ||
          phase === "TPF_BRAKING"
        ? "amber"
        : phase === "SURFACE_STAY"
          ? "emerald"
          : "cyan";
  const badgeLabel =
    ascent.docked || phase === "DOCKED_LUNAR_ORBIT"
      ? "HARD DOCK"
      : ascent.apsIgnited || phase === "ASCENT_BURN"
        ? "APS BURN"
        : phase === "LUNAR_DOCKING" || phase === "TPF_BRAKING"
          ? "DOCKING"
          : phase === "TPI_BURN"
            ? "TPI 26.6°"
            : formatPhaseLabel(phase);
  const safeApsPct = safeFinite(ascent.apsPropellantPct, 0);
  const safeVgoMps = safeFinite(ascent.velocityToGoMps, 0);
  const safeElevDeg = safeFinite(ascent.csmElevationDeg, 0);
  const means = ascent.docked
    ? "Hard dock confirmed — LM-5 Eagle is structurally mated to CSM-107 Columbia in 110 km lunar orbit."
    : ascent.apsIgnited
      ? `RS-18 APS firing fixed ${formatThrust(ascent.apsThrustN)} (${safeApsPct.toFixed(1)}% prop left, Vgo ${Math.round(safeVgoMps)} m/s) after leaving the Descent Stage behind.`
      : phase === "SURFACE_STAY"
        ? "LM-5 Eagle rests on Tranquility Base awaiting CSM-107 Columbia's orbital overflight window for pyrotechnic staging and P12 liftoff."
        : phase === "TPI_BURN"
          ? `Executing Terminal Phase Initiation at ${safeElevDeg.toFixed(1)}° CSM elevation (target 26.6°) for the 130° intercept transfer.`
          : phase === "LUNAR_DOCKING" || phase === "TPF_BRAKING"
            ? `Final braking & nose-to-nose closure onto CSM-107 Columbia (${formatHudDistance(ascent.csmRangeM)}, ${formatHudSpeed(ascent.csmRangeRateMps, true)} m/s).`
            : `Coelliptic rendezvous orbit (${formatHudDistance(ascent.deltaAltitudeM)} below Columbia, range ${formatHudDistance(ascent.csmRangeM)}).`;
  return {
    category: "MISSION",
    title: "LM-5 ASCENT & RENDEZVOUS STATUS",
    badge: { label: badgeLabel, tone },
    what: "Live staging, RS-18 APS burn, coelliptic maneuver, and docking status for LM-5 Eagle Ascent Stage.",
    howToRead:
      "Amber marks active RS-18 APS burn or final docking closure; cyan marks orbital rendezvous burns (CSI/CDH/TPI); emerald confirms Surface Stay or Hard Dock.",
    now: `${badgeLabel} · ${ascent.staged ? "STAGED (DESCENT LEFT BEHIND)" : "MATED ON PAD"} · CSM ${formatHudDistance(ascent.csmRangeM)}`,
    means,
    tone,
  };
}

export function buildAscentRadarBadgePopup(ascent: AscentRendezvousTelemetry | null): PopupContent {
  if (!ascent) {
    return {
      category: "SENSOR",
      title: "LM RENDEZVOUS RADAR (RR) TRACK",
      badge: { label: "STANDBY", tone: "muted" },
      what: "Tracks transponder lock between LM-5 Eagle's steerable X-band Rendezvous Radar dish and CSM-107 Columbia's orbital transponder (range up to 740 km).",
      howToRead:
        "RR LOCK (emerald) indicates active range, range-rate, and shaft/trunnion angle tracking feeding Block II LGC P20/P32–P35 rendezvous targeting.",
      now: "AWAITING RR TELEMETRY",
      means: "Initializing Rendezvous Radar state.",
      tone: "muted",
    };
  }
  const locked = ascent.radarLocked;
  const docked = ascent.docked;
  const safeElevDeg = safeFinite(ascent.csmElevationDeg, 0);
  const tone: PopupTone = docked || locked ? "emerald" : "muted";
  const badgeLabel = docked ? "CSM MATED" : locked ? "RR LOCK" : "RR SEARCH";
  return {
    category: "SENSOR",
    title: "LM RENDEZVOUS RADAR & CSM-107 TRACK",
    badge: { label: badgeLabel, tone },
    what: "Steerable X-band Rendezvous Radar atop Eagle's Ascent Stage interrogating CSM-107 Columbia's transponder for slant range, range rate, and line-of-sight elevation.",
    howToRead:
      "RR LOCK (emerald) confirms solid transponder lock (< 740 km with clear lunar horizon); watch elevation climb toward 26.6° for Terminal Phase Initiation (TPI).",
    now: `${badgeLabel} · RNG ${formatHudDistance(ascent.csmRangeM)} · RATE ${formatHudSpeed(ascent.csmRangeRateMps, true)} m/s · EL ${safeElevDeg.toFixed(1)}°`,
    means: docked
      ? "Eagle is hard-docked to CSM-107 Columbia — radar tracking complete."
      : locked
        ? `Solid transponder lock on CSM-107 Columbia at ${formatHudDistance(ascent.csmRangeM)} (elevation ${safeElevDeg.toFixed(1)}°, Δh ${formatHudDistance(ascent.deltaAltitudeM)}).`
        : "Rendezvous Radar scanning for CSM-107 Columbia transponder lock.",
    tone,
  };
}

export function buildReentryStatusBadgePopup(
  phase: GuidancePhase,
  reentry: ReentryTelemetry | null
): PopupContent {
  if (!reentry) {
    return {
      category: "VEHICLE",
      title: "CM-107 RETURN & ENTRY STATUS",
      badge: { label: "STANDBY", tone: "muted" },
      what: "Displays the active Stage 5 return propulsion, Service Module separation, atmospheric plasma heating, parachute deployment, or Pacific splashdown milestone.",
      howToRead:
        "Progresses TEI SPS → TEC COAST → SM JETTISON → PLASMA · x.xG → DROGUES → 3× MAINS → SPLASHDOWN.",
      now: "INITIALIZING STAGE 5 RETURN",
      means: "Loading CSM-107 / CM-107 Columbia return telemetry.",
      tone: "muted",
    };
  }
  const gLoad = safeFinite(reentry.gLoad, 0);
  const peakG = safeFinite(reentry.peakGLoad, 0);
  const tempK = Math.round(safeFinite(reentry.heatShieldTempK, 300));
  const tone: PopupTone =
    reentry.splashedDown ||
    phase === "SPLASHDOWN" ||
    reentry.mainChutesDeployed ||
    phase === "MAIN_CHUTES"
      ? "emerald"
      : phase === "ENTRY_PLASMA" || reentry.commBlackout
        ? "crimson"
        : reentry.drogueDeployed || phase === "DROGUE_DEPLOY"
          ? "cyan"
          : reentry.smJettisoned ||
              reentry.spsIgnited ||
              phase === "SM_JETTISON" ||
              phase === "ENTRY_INTERFACE" ||
              phase === "TEI_BURN"
            ? "amber"
            : phase === "MCC_RETURN_BURN" || phase === "TRANSEARTH_COAST"
              ? "cyan"
              : "muted";
  const label =
    reentry.splashedDown || phase === "SPLASHDOWN"
      ? "SPLASHDOWN"
      : reentry.mainChutesDeployed || phase === "MAIN_CHUTES"
        ? "3× MAINS"
        : reentry.drogueDeployed || phase === "DROGUE_DEPLOY"
          ? "DROGUES"
          : phase === "ENTRY_PLASMA"
            ? `PLASMA · ${gLoad.toFixed(1)}G`
            : phase === "ENTRY_INTERFACE"
              ? "ENTRY EI"
              : reentry.smJettisoned || phase === "SM_JETTISON"
                ? "SM JETTISON"
                : reentry.spsIgnited || phase === "TEI_BURN"
                  ? "TEI SPS"
                  : phase === "MCC_RETURN_BURN"
                    ? "MCC-5"
                    : phase === "TRANSEARTH_COAST"
                      ? "TEC COAST"
                      : "LM JETTISON";
  const means = reentry.splashedDown
    ? `CM-107 Columbia has splashed down safely in the Pacific Recovery Zone (${formatHudDistance(reentry.rangeToHornetM)} from USS Hornet CV-12).`
    : reentry.mainChutesDeployed
      ? `Three 25.4 m Ringsail main parachutes inflated (${Math.round(safeFinite(reentry.mainChutesDeployFrac, 0) * 100)}%) slowing CM-107 toward ~9 m/s Pacific splashdown.`
      : reentry.drogueDeployed
        ? `Two 5.0 m conical ribbon drogue chutes stabilizing descent (${Math.round(safeFinite(reentry.drogueDeployFrac, 0) * 100)}%) ahead of 10,000 ft main chute opening.`
        : phase === "ENTRY_PLASMA" || reentry.plasmaIntensity > 0.05
          ? `Hypersonic lifting entry at ${gLoad.toFixed(2)} G (peak ${peakG.toFixed(2)} G) with AVCOAT shield at ${tempK} K.`
          : phase === "ENTRY_INTERFACE"
            ? `Crossing 400,000 ft Entry Interface (121.92 km) at ${formatHudSpeed(reentry.earthSpeedMps)} m/s with blunt AVCOAT shield aligned.`
            : reentry.smJettisoned
              ? "Service Module jettisoned — CM-107 flying solo blunt heat-shield forward on 12-jet CM-RCS."
              : phase === "MCC_RETURN_BURN"
                ? `Executing return midcourse trim (MCC-5) to lock the -6.48° Entry Interface corridor.`
                : reentry.spsIgnited
                  ? `AJ10-137 SPS firing for Trans-Earth Injection (${safeFinite(reentry.teiVgoMps, 0).toFixed(1)} m/s Vgo remaining).`
                  : phase === "LM_JETTISON"
                    ? "Jettisoning LM-5 Eagle Ascent Stage in lunar orbit ahead of far-side Trans-Earth Injection."
                    : `Coasting across Transearth space ${formatHudDistance(reentry.earthDistanceM)} from Earth.`;
  return {
    category: "VEHICLE",
    title: "CM-107 RETURN & REENTRY STATUS",
    badge: { label, tone },
    what: "Live milestone annunciator for Apollo 11 Stage 5: far-side TEI SPS burn, Service Module jettison, hypersonic plasma G-load, drogue/main chutes, and Pacific splashdown.",
    howToRead:
      "Amber during SPS TEI & SM jettison, crimson during hypersonic plasma heating, cyan under drogues, emerald under 3× Ringsail mains and at Pacific splashdown.",
    now: `${label} · ${gLoad.toFixed(2)} G · AVCOAT ${tempK} K · Hornet ${formatHudDistance(reentry.rangeToHornetM)}`,
    means,
    tone,
  };
}

export function buildReentryCommBadgePopup(
  phase: GuidancePhase,
  reentry: ReentryTelemetry | null
): PopupContent {
  if (!reentry) {
    return {
      category: "SENSOR",
      title: "S-BAND COMMUNICATIONS & RECOVERY LINK",
      badge: { label: "STANDBY", tone: "muted" },
      what: "Monitors S-band radio link integrity through ionized hypersonic plasma blackout and recovery beacon range to USS Hornet (CV-12).",
      howToRead:
        "COMM BLACKOUT flashes crimson whenever stagnation heat flux ionizes the bow-shock sheath above 15 W/cm², blocking S-band telemetry.",
      now: "AWAITING TELEMETRY",
      means: "Initializing Stage 5 communications status.",
      tone: "muted",
    };
  }
  const flux = safeFinite(reentry.heatFluxWcm2, 0);
  const blackout = Boolean(reentry.commBlackout);
  const splashed = Boolean(reentry.splashedDown || phase === "SPLASHDOWN");
  const tone: PopupTone = blackout
    ? "crimson"
    : splashed
      ? "emerald"
      : reentry.drogueDeployed || reentry.mainChutesDeployed
        ? "cyan"
        : reentry.smJettisoned
          ? "amber"
          : "emerald";
  const label = blackout
    ? "COMM BLACKOUT"
    : splashed
      ? "USS HORNET"
      : reentry.drogueDeployed || reentry.mainChutesDeployed
        ? `HRNT ${formatHudDistance(reentry.rangeToHornetM)}`
        : reentry.smJettisoned
          ? "CM-107 SOLO"
          : "S-BAND AOS";
  return {
    category: "SENSOR",
    title: blackout ? "S-BAND PLASMA COMM BLACKOUT" : "S-BAND LINK & USS HORNET RECOVERY",
    badge: { label, tone },
    what: "Tracks S-band radio blackout caused by ionized hypersonic plasma around CM-107 (>15 W/cm² stagnation heat flux) and surface range to USS Hornet (CV-12).",
    howToRead:
      "Flashing crimson COMM BLACKOUT indicates plasma sheath ionization blocking Mission Control voice & telemetry; S-BAND AOS / USS HORNET confirms clear acquisition.",
    now: `${label} · Flux ${flux.toFixed(1)} W/cm² · Hornet ${formatHudDistance(reentry.rangeToHornetM)}`,
    means: blackout
      ? `Ionized bow-shock plasma (${flux.toFixed(1)} W/cm²) is blocking S-band voice & telemetry — CMC Colossus flies autonomously through blackout.`
      : splashed
        ? `Recovery beacon active — USS Hornet (CV-12) recovery helicopters inbound (${formatHudDistance(reentry.rangeToHornetM)}).`
        : "S-band radio link nominal with Mission Control Houston.",
    tone,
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
      prog: "LVDC S-IC Tilt Program · CMC P11 Monitor",
      summary:
        "IBM LVDC steers five F-1 engines (33.85 MN) through roll program, Max-Q, and center engine cutoff while CMC Colossus monitors in P11.",
      tone: "cyan",
    },
    S2_BOOST: {
      prog: "LVDC S-II IGM · CMC P11 Monitor",
      summary:
        "IBM LVDC Iterative Guidance Mode steers five cryogenic J-2 engines into near-vacuum after interstage and Launch Escape System jettison.",
      tone: "cyan",
    },
    S4B_BOOST: {
      prog: "LVDC S-IVB IGM · CMC P11 Monitor",
      summary:
        "IBM LVDC steers the single S-IVB J-2 engine through Earth Orbit Insertion (EOI) toward the 185.2 km circular parking orbit.",
      tone: "cyan",
    },
    EARTH_ORBIT: {
      prog: "Earth Parking Orbit (SECO-1) · CMC P11",
      summary:
        "LVDC commanded SECO-1 — Apollo 11 is in a 100 nmi Earth parking orbit checking out systems prior to TLI.",
      tone: "emerald",
    },
    TLI_BURN: {
      prog: "LVDC TLI IGM · CMC P15 Monitor",
      summary:
        "IBM LVDC steers the S-IVB J-2 restart (VG = 3,158.6 m/s) and commands SECO-2 while CMC Colossus monitors in P15.",
      tone: "cyan",
    },
    TDE_DOCKING: {
      prog: "P20 Transposition, Docking & Extraction (CMC Hand Control)",
      summary:
        "With LVDC detached, the crew flies CSM Columbia's 180° turnaround, docking with LM Eagle inside the SLA, and extraction by hand controllers under CMC P20 (using CSM/LV SEP and SIVB/LM SEP).",
      tone: "amber",
    },
    TRANSLUNAR_COAST: {
      prog: "P00 Translunar Coast & PTC Roll (CMC Primary)",
      summary:
        "Docked CSM+LM stack coasts across Earth–Moon 3-body space under CMC Colossus Passive Thermal Control barbecue roll toward lunar SOI.",
      tone: "muted",
    },
    MCC_BURN: {
      prog: "P40 Midcourse Correction (CMC Primary)",
      summary:
        "CMC Colossus fires a brief SPS burn to fine-tune the translunar corridor onto the nominal 115 km far-side lunar perilune target.",
      tone: "cyan",
    },
    LOI_BURN: {
      prog: "P40 Lunar Orbit Insertion (LOI-1 · CMC Primary)",
      summary:
        "CMC Colossus fires the SPS retrograde behind the Moon during Earth LOS to capture CSM Columbia and LM Eagle into closed lunar orbit.",
      tone: "cyan",
    },
    LUNAR_ORBIT: {
      prog: "P20 Lunar Orbit Achieved (CMC Primary)",
      summary:
        "LOI-1 complete — Apollo 11 is captured in a stable retrograde lunar orbit under CMC Colossus preparing for descent operations.",
      tone: "emerald",
    },
    LM_UNDOCKING: {
      prog: "Lunar Orbit Undocking & Gear Deployment",
      summary:
        "LM-5 Eagle separates from CSM-107 Columbia in circular lunar orbit, deploys its four landing gear legs, and prepares for Descent Orbit Insertion.",
      tone: "amber",
    },
    DOI_BURN: {
      prog: "P30/P40 Descent Orbit Insertion (LM DPS)",
      summary:
        "LM-5 Eagle fires a brief retrograde DPS burn (~22 m/s) in circular lunar orbit to lower perilune to 15.2 km (50,000 ft) for Powered Descent Initiation.",
      tone: "cyan",
    },
    SURFACE_STAY: {
      prog: "Statio Tranquillitatis Surface Stay & Liftoff Prep",
      summary:
        "LM-5 Eagle rests on Tranquility Base preparing the Ascent Stage while tracking CSM-107 Columbia overhead for the optimal lunar liftoff window.",
      tone: "emerald",
    },
    ASCENT_BURN: {
      prog: "P12 Powered Ascent (RS-18 APS · LGC Primary)",
      summary:
        "Pyrotechnic bolts separate the Ascent Stage and the fixed 15.57 kN RS-18 engine climbs through vertical rise and pitchover into lunar orbit.",
      tone: "cyan",
    },
    ASCENT_ORBIT: {
      prog: "Lunar Ascent Insertion Orbit Coast",
      summary:
        "APS cutoff achieved in ~16.7 × 87 km retrograde lunar orbit; Eagle coasts toward first apolune for Concentric Sequence Initiation (CSI).",
      tone: "muted",
    },
    CSI_BURN: {
      prog: "P32/P41 Concentric Sequence Initiation (CSI)",
      summary:
        "At first apolune, Eagle fires a prograde RCS burn to raise perilune and establish the coelliptic rendezvous catch-up corridor below Columbia.",
      tone: "cyan",
    },
    CDH_BURN: {
      prog: "P33/P41 Constant Delta Height (CDH)",
      summary:
        "Half an orbit after CSI, Eagle circularizes at constant altitude separation (~27.8 km) below Columbia and nulls relative orbital inclination.",
      tone: "cyan",
    },
    TPI_BURN: {
      prog: "P34/P41 Terminal Phase Initiation (TPI)",
      summary:
        "With Columbia at 26.6° elevation above the local horizon, Eagle executes the Lambert intercept burn to close onto CSM-107 over a 130° arc.",
      tone: "cyan",
    },
    TPF_BRAKING: {
      prog: "Manual Terminal Phase Braking Gates (Post-P35/P41)",
      summary:
        "After P35 midcourse corrections and P41 RCS burns, the crew flies multi-gate braking burns by hand to null relative velocity and line-of-sight drift as range closes inside 200 m.",
      tone: "amber",
    },
    LUNAR_DOCKING: {
      prog: "Lunar Orbit Stationkeeping & Final Docking",
      summary:
        "Nose-to-nose RCS closure brings Eagle's docking drogue gently onto CSM-107 Columbia's probe at < 0.15 m/s.",
      tone: "amber",
    },
    DOCKED_LUNAR_ORBIT: {
      prog: "Hard Dock Confirmed — Lunar Orbit",
      summary:
        "LM-5 Eagle and CSM-107 Columbia are hard-docked in lunar orbit ready for crew and lunar sample transfer.",
      tone: "emerald",
    },
    LM_JETTISON: {
      prog: "LM-5 Ascent Stage Jettison — Pre-TEI",
      summary:
        "Crew and lunar samples are sealed inside Columbia; Eagle's ascent stage is undocked prior to far-side Trans-Earth Injection.",
      tone: "muted",
    },
    TEI_BURN: {
      prog: "P30/P40 Trans-Earth Injection (TEI · AJ10-137 SPS)",
      summary:
        "Behind the Moon on the far side, Columbia ignites the 91.2 kN SPS for ~150 s to escape lunar orbit onto a ~60h Earth return corridor.",
      tone: "cyan",
    },
    TRANSEARTH_COAST: {
      prog: "P00 Transearth Coast & PTC Roll",
      summary:
        "CSM-107 coasts ~384,400 km back toward Earth under Passive Thermal Control while monitoring the 121.92 km Entry Interface corridor.",
      tone: "muted",
    },
    MCC_RETURN_BURN: {
      prog: "P30/P40 Transearth Midcourse Correction (MCC-5)",
      summary:
        "A precision SPS/RCS trim locks Columbia's inertial flight-path angle squarely onto -6.48° at Entry Interface.",
      tone: "cyan",
    },
    SM_JETTISON: {
      prog: "Service Module Jettison & CM Entry Prep",
      summary:
        "About 14 minutes before Entry Interface, the crew jettisons the Service Module under P62 and CM-107 rolls blunt AVCOAT heat-shield forward on 12-jet CM-RCS.",
      tone: "amber",
    },
    ENTRY_INTERFACE: {
      prog: "P63 Entry Interface (400,000 ft · 121.92 km)",
      summary:
        "CM-107 enters Earth's sensible atmosphere at ~11.0 km/s and -6.48° with offset-CG trim AoA (~22°, L/D 0.30).",
      tone: "amber",
    },
    ENTRY_PLASMA: {
      prog: "P64/P65/P67 Lifting Entry & S-Band Blackout",
      summary:
        "AVCOAT ablation shields the crew at ~2,700 K while CMC bank-angle reversals cap peak G near ~6.5 G and steer toward USS Hornet.",
      tone: "crimson",
    },
    DROGUE_DEPLOY: {
      prog: "ELS Drogue Parachutes Deployed (24,000 ft)",
      summary:
        "Apex cover jettisoned and two 5.0 m conical ribbon drogues stabilize CM-107 descent ahead of main chute opening.",
      tone: "cyan",
    },
    MAIN_CHUTES: {
      prog: "ELS Three Main Ringsail Chutes (10,000 ft)",
      summary:
        "Three 25.4 m Ringsail main parachutes disreef to slow CM-107 to a ~9.0 m/s terminal descent over the Pacific Recovery Zone.",
      tone: "emerald",
    },
    SPLASHDOWN: {
      prog: "Pacific Splashdown Confirmed — USS Hornet Recovery",
      summary:
        "CM-107 Columbia has splashed down safely in the Pacific Recovery Zone with main chutes cut away; Apollo 11 home safely.",
      tone: "emerald",
    },
  };
  const info = details[phase];
  const isLaunchPhase =
    phase === "PRE_LAUNCH" ||
    phase === "S1C_BOOST" ||
    phase === "S2_BOOST" ||
    phase === "S4B_BOOST" ||
    phase === "EARTH_ORBIT";
  const isCislunarPhase =
    phase === "TLI_BURN" ||
    phase === "TDE_DOCKING" ||
    phase === "TRANSLUNAR_COAST" ||
    phase === "MCC_BURN" ||
    phase === "LOI_BURN" ||
    phase === "LUNAR_ORBIT" ||
    phase === "LM_UNDOCKING" ||
    phase === "DOI_BURN";
  const isAscentPhase =
    phase === "SURFACE_STAY" ||
    phase === "ASCENT_BURN" ||
    phase === "ASCENT_ORBIT" ||
    phase === "CSI_BURN" ||
    phase === "CDH_BURN" ||
    phase === "TPI_BURN" ||
    phase === "TPF_BRAKING" ||
    phase === "LUNAR_DOCKING" ||
    phase === "DOCKED_LUNAR_ORBIT";
  const isReentryPhase =
    phase === "LM_JETTISON" ||
    phase === "TEI_BURN" ||
    phase === "TRANSEARTH_COAST" ||
    phase === "MCC_RETURN_BURN" ||
    phase === "SM_JETTISON" ||
    phase === "ENTRY_INTERFACE" ||
    phase === "ENTRY_PLASMA" ||
    phase === "DROGUE_DEPLOY" ||
    phase === "MAIN_CHUTES" ||
    phase === "SPLASHDOWN";
  return {
    category: "MISSION",
    title: "ACTIVE MISSION PHASE",
    badge: { label: formatPhaseLabel(phase), tone: info.tone },
    what: isLaunchPhase
      ? "Displays the active Apollo 11 Saturn V launch phase flown by IBM LVDC and monitored by Block II CMC Colossus Program 11 (Pre-Launch → S-IC → S-II → S-IVB → Earth Parking Orbit)."
      : isCislunarPhase
        ? "Displays the active Apollo 11 cislunar & lunar-orbit phase (LVDC-steered S-IVB TLI with CMC P15 Monitor → CMC Primary P20 TD&E Docking → P00 Coast & PTC → P40 MCC/LOI-1 → P20 Lunar Orbit → LM Undocking → P30/P40 DOI)."
        : isAscentPhase
          ? "Displays the active Apollo 11 Lunar Ascent & Rendezvous phase flown by Block II LGC Luminary and crew (Surface Stay → P12 Powered Ascent → Ascent Orbit → P32 CSI → P33 CDH → P34 TPI 26.6° → P35 Midcourse / P41 Burns → Manual TPF Braking & Docking → Hard Dock)."
          : isReentryPhase
            ? "Displays the active Apollo 11 Return, Reentry & Splashdown phase flown by Block II CMC Colossus (LM Jettison → P40 TEI SPS → P00 Transearth Coast & MCC-5 → P61/P62 SM Jettison → P63 Entry Interface → P64/P67 Lifting Plasma Entry → Drogues → 3× Main Ringsails → Pacific Splashdown)."
            : "Displays the current Apollo 11 Powered Descent program executing inside the Block II LGC (P63 Braking → P64 Approach → P65/P66 Terminal → P68 Landed).",
    howToRead: isLaunchPhase
      ? "Muted on pad, cyan during active S-IC/S-II/S-IVB powered ascent, emerald upon SECO-1 Earth Parking Orbit insertion."
      : isCislunarPhase
        ? "Cyan during active TLI/MCC/LOI-1/DOI burns, amber during TD&E docking & LM Undocking, muted during long coast, emerald once captured in Lunar Orbit."
        : isAscentPhase
          ? "Emerald on Tranquility Base stay and at Hard Dock with Columbia, cyan during P12/CSI/CDH/TPI maneuvers, muted in orbital coast, amber during TPF braking & final docking."
          : isReentryPhase
            ? "Cyan during TEI/MCC-5/Drogues, muted in Transearth Coast, amber at SM Jettison & Entry Interface, crimson during hypersonic plasma heating & S-band blackout, emerald under 3× main chutes and at Pacific splashdown."
            : "Cyan marks nominal powered guidance, amber signals manual P66 terminal flight, emerald confirms touchdown, crimson indicates an abort.",
    now: `${formatPhaseLabel(phase)} — ${info.prog}`,
    means: info.summary,
    tone: info.tone,
  };
}

export function buildOperationModePopup(
  targetMode: OperationMode,
  activeMode: OperationMode,
  stageId: MissionStageId = "POWERED_DESCENT"
): PopupContent {
  const { popupCopy, capabilities } = getStageUiMeta(stageId);
  const isTargetAuto = targetMode === "AUTO";
  const isActive = targetMode === activeMode;
  return {
    category: "CONTROL",
    title: isTargetAuto ? "AUTOMATED RUN MODE" : "MANUAL PILOT OVERRIDE",
    badge: {
      label: isActive ? "ACTIVE" : "STANDBY",
      tone: isActive ? (isTargetAuto ? "cyan" : "amber") : "muted",
    },
    what: isTargetAuto ? popupCopy.autoWhat : popupCopy.manualWhat,
    howToRead:
      (capabilities.hasRod
        ? "In AUTO, LGC Luminary flies and AutomatedCrew keys the DSKY (V16 N68, KEY REL). In MANUAL, AutomatedCrew yields control so you can fly with the stick, W/S/A/D/Q/E, and ROD ±1."
        : capabilities.hasAscent
          ? "In AUTO, Block II LGC Luminary flies P12 Ascent & P32–P35 Rendezvous (P41 burns) while AutomatedCrew keys the DSKY and flies braking/docking. In MANUAL, AutomatedCrew yields control so you can steer the 16-jet LM RCS with the stick, W/S/A/D/Q/E, and DSKY."
          : capabilities.hasReentry
            ? "In AUTO, Block II CMC Colossus flies P40 TEI, Transearth Coast, and P61–P67 Lifting Entry bank reversals via 12-jet CM-RCS while AutomatedCrew keys the DSKY (V16 N40, V16 N64, KEY REL). In MANUAL, AutomatedCrew yields control so you can roll CM-107's bank angle and steer the 12-jet CM-RCS with the stick, W/S/A/D/Q/E, and DSKY."
            : "In AUTO, the primary flight computer steers and AutomatedCrew presses real DSKY keys. In MANUAL, AutomatedCrew yields the stick and DSKY to you and steering transfers to Block II CMC (at once during Saturn V launch, and during S-IVB TLI only if P15 is running).") +
      ' Returning from MANUAL to AUTO logs "AUTO RESUMED OUT OF ALIGNMENT" if off-program or rotating >10°/s and continues forward.',
    now:
      activeMode === "AUTO" ? "AUTO (Flight Computer + AutomatedCrew)" : "MANUAL (Pilot Override)",
    means: isActive
      ? isTargetAuto
        ? popupCopy.autoMeans
        : popupCopy.manualMeans
      : isTargetAuto
        ? "Click to hand steering back to full autonomous guidance and AutomatedCrew."
        : "Click to take manual pilot control right now.",
    tone: isActive ? (isTargetAuto ? "cyan" : "amber") : "muted",
    hint: isTargetAuto ? "OBSERVATORY MODE — FULL AUTONOMOUS FLIGHT" : popupCopy.manualHint,
  };
}

export function buildClockPopup(
  kind: "GET" | "MET",
  snapshot: ObservatorySnapshot | null,
  stageId?: MissionStageId
): PopupContent {
  const isGet = kind === "GET";
  const effectiveStageId: MissionStageId = stageId ?? snapshot?.stage.id ?? "POWERED_DESCENT";
  const { popupCopy } = getStageUiMeta(effectiveStageId);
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
    what: isGet ? popupCopy.getWhat : popupCopy.metWhat,
    howToRead: isGet ? popupCopy.getRead : popupCopy.metRead,
    now: val,
    means: snapshot
      ? snapshot.launch && metSec < 0
        ? "Counting down on Pad 39A. The hold-down arms keep the Saturn V on the pad until thrust exceeds its weight."
        : metSec < 1
          ? popupCopy.metZeroMeans
          : snapshot.phase === popupCopy.metCompletePhase
            ? `${popupCopy.metCompletePrefix} ${formatMet(metSec)}.`
            : `${Math.round(metSec)} ${popupCopy.metRunningSuffix}`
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
  cam: StageCameraMeta | { mode: CameraMode; label: string; keyHint: string },
  activeMode: CameraMode,
  stageId: MissionStageId = "POWERED_DESCENT"
): PopupContent {
  const stageCam =
    getStageUiMeta(stageId).cameras.find((c) => c.mode === cam.mode) ??
    STAGE_UI_META.POWERED_DESCENT.cameras.find((c) => c.mode === cam.mode)!;
  const isActive = cam.mode === activeMode;
  const multiKey = cam.keyHint.includes("·");
  return {
    category: "VIEWPORT",
    title: stageCam.title,
    badge: {
      label: isActive ? "ACTIVE" : multiKey ? `KEYS ${cam.keyHint}` : `KEY ${cam.keyHint}`,
      tone: isActive ? "cyan" : "muted",
    },
    what: stageCam.what,
    howToRead: stageCam.read,
    now: isActive
      ? `ACTIVE — ${stageCam.label}`
      : `STANDBY (CURRENT: ${formatCameraModeCaption(activeMode, stageId)})`,
    means: isActive
      ? "3D wireframe viewport is currently using this camera perspective."
      : `Click or press ${cam.keyHint} to switch the viewport to ${stageCam.label}.`,
    tone: isActive ? "cyan" : "muted",
    hint: multiKey
      ? `SHORTCUTS: ${cam.keyHint} · DRAG TO ORBIT · SCROLL TO ZOOM`
      : `SHORTCUT: ${cam.keyHint} KEY · DRAG TO ORBIT · SCROLL TO ZOOM`,
  };
}

export function buildMapFocusPopup(
  focus: MapFocusTarget,
  activeFocus: MapFocusTarget
): PopupContent {
  const isActive = focus === activeFocus;
  const copy: Record<
    MapFocusTarget,
    { title: string; label: string; what: string; read: string; activeMeans: string }
  > = {
    SYSTEM: {
      title: "MAP FOCUS: EARTH–MOON (1:1)",
      label: "SYS",
      what: "Frames the entire 384,400 km Earth–Moon corridor at true 1:1 real scale (Earth 6,371 km radius, Moon 1,737 km radius), including the Lunar SOI and complete 3-body transfer arc.",
      read: "Drag to inspect inclination and perilune geometry; scroll freely from close-up out to 3,500,000 km from any target.",
      activeMeans: "1:1 System Map is centered on the full Earth–Moon cislunar corridor.",
    },
    EARTH: {
      title: "MAP FOCUS: EARTH (1:1)",
      label: "EARTH",
      what: "Centers the 1:1 System Map on Earth (6,371 km true radius) to inspect the 185 km Earth Parking Orbit, TLI departure hyperbola, or incoming Transearth Entry Interface corridor.",
      read: "Zoom in tight on Earth's Rayleigh atmosphere and orbit track, or scroll out up to 3,500,000 km across cislunar space.",
      activeMeans: "1:1 System Map is focused on Earth at true planetary scale.",
    },
    SHIP: {
      title: "MAP FOCUS: SPACECRAFT (1:1)",
      label: "SHIP",
      what: "Centers the 1:1 System Map directly on the active Apollo spacecraft icon while preserving true-scale Earth, Moon, and 3-body trajectory arcs.",
      read: "Scroll in toward the vehicle or zoom smoothly out to 3,500,000 km; press M or click CHASE for close-up 6 m–2,500 m spacecraft inspection.",
      activeMeans: "1:1 System Map is tracking the spacecraft's live orbital position.",
    },
    MOON: {
      title: "MAP FOCUS: MOON (1:1)",
      label: "MOON",
      what: "Centers the 1:1 System Map on the Moon (1,737 km true radius) to inspect Lunar SOI entry, far-side LOI-1 capture, 110 km lunar orbit, DOI, and TEI departure.",
      read: "Zoom in close to lunar perilune and far-side occultation geometry, or scroll out up to 3,500,000 km to see Earth across the void.",
      activeMeans: "1:1 System Map is focused on the Moon at true selenocentric scale.",
    },
  };
  const info = copy[focus];
  return {
    category: "VIEWPORT",
    title: info.title,
    badge: { label: isActive ? "FOCUSED" : info.label, tone: isActive ? "cyan" : "muted" },
    what: info.what,
    howToRead: info.read,
    now: isActive ? `ACTIVE FOCUS — ${info.label}` : `STANDBY (CURRENT: ${activeFocus})`,
    means: isActive
      ? info.activeMeans
      : `Click or press Tab to focus the 1:1 System Map on ${info.label}.`,
    tone: isActive ? "cyan" : "muted",
    hint: "SHORTCUT: TAB TO CYCLE FOCUS · M TO TOGGLE CHASE ↔ MAP",
  };
}

export function buildMapReturnChasePopup(): PopupContent {
  return {
    category: "VIEWPORT",
    title: "RETURN TO SPACECRAFT CHASE VIEW",
    badge: { label: "KEY M", tone: "emerald" },
    what: "Exits 1:1 System Map view immediately and snaps back to the close-up spacecraft CHASE camera (6 m–2,500 m) with true-scale Earth and Moon in the backdrop.",
    howToRead:
      "Pins CHASE for the current flight phase so auto-switch stays in close-up until the next major mission transition.",
    now: "MAP VIEW ACTIVE",
    means: "Click or press M to fly right back to the spacecraft.",
    tone: "emerald",
    hint: "SHORTCUT: M OR 1 KEY",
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
    what: "Opens the layer checklist controlling which 3D vector telemetry overlays are drawn in the active mission stage.",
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
  enabled: boolean,
  stageId: MissionStageId = "POWERED_DESCENT"
): PopupContent {
  const stageOverlay =
    getStageUiMeta(stageId).overlays.find((o) => o.key === key) ??
    STAGE_UI_META.POWERED_DESCENT.overlays.find((o) => o.key === key)!;
  const displayLabel = stageOverlay?.label ?? label;
  return {
    category: "VIEWPORT",
    title: displayLabel.toUpperCase(),
    badge: { label: enabled ? "VISIBLE" : "HIDDEN", tone: enabled ? "cyan" : "muted" },
    what: stageOverlay.what,
    howToRead: stageOverlay.read,
    now: enabled ? "ENABLED" : "DISABLED",
    means: enabled
      ? `${displayLabel} is actively rendered in the 3D WebGL2 viewport.`
      : `${displayLabel} is hidden from the 3D viewport.`,
    tone: enabled ? "cyan" : "muted",
  };
}

export function buildGraphicsButtonPopup(graphics: GraphicsSettings, open = false): PopupContent {
  const enabled = countEnabledGraphicsSettings(graphics);
  const total = GRAPHICS_SETTING_ITEMS.length;
  const mode = getGraphicsPresetMode(graphics);
  const tone: PopupTone = mode === "ULTRA" ? "emerald" : mode === "CLASSIC" ? "amber" : "cyan";
  return {
    category: "VIEWPORT",
    title: "CHIMERA HD ENGINE (GFX)",
    badge: { label: `${mode} · ${enabled}/${total}`, tone },
    what: "Controls the 8-feature Chimera HD WebGL2 rendering engine: lit dark technical surfaces, dynamic spill lighting, ray-marched atmospheres & volumetric plumes, analytical eclipse shadows, GPU silhouettes, procedural surface FX, and RGBA16F HDR Dual-Kawase bloom.",
    howToRead:
      "Click GFX to toggle individual GPU shaders in real time or flip 1-click between ULTRA (ALL ON) and CLASSIC (WIREFRAME) for an instant A/B visual comparison.",
    now: `${mode} MODE · ${enabled}/${total} GPU UPGRADES ACTIVE`,
    means: open
      ? "Graphics panel is open — switch ULTRA ↔ CLASSIC in one click or toggle any individual rendering shader."
      : mode === "ULTRA"
        ? "All 8 Chimera HD rendering upgrades are active."
        : mode === "CLASSIC"
          ? "Classic matte-void wireframe mode is active (all 8 rendering upgrades disabled for A/B comparison)."
          : `Custom rendering profile active with ${enabled} of ${total} GPU upgrades enabled.`,
    tone,
    hint: "A/B COMPARE: ULTRA (ALL ON) ↔ CLASSIC (WIREFRAME)",
  };
}

export function buildGraphicsPresetPopup(
  preset: GraphicsPresetChoice,
  currentMode: GraphicsPresetMode
): PopupContent {
  const isUltra = preset === "ULTRA";
  const active = currentMode === preset;
  const tone: PopupTone = isUltra ? "emerald" : "amber";
  return {
    category: "VIEWPORT",
    title: isUltra ? "ULTRA PRESET (ALL 8 ON)" : "CLASSIC PRESET (WIREFRAME)",
    badge: {
      label: active ? "ACTIVE" : currentMode,
      tone: active ? tone : "muted",
    },
    what: isUltra
      ? "Enables all 8 Chimera HD WebGL2 rendering upgrades simultaneously — lit surfaces, dynamic lighting, ray-marched atmosphere, ray-traced shadows, volumetric FX, GPU silhouettes, procedural surface FX, and HDR filmic bloom."
      : "Disables all 8 Chimera HD rendering upgrades in one click to restore the pure classic matte-void wireframe baseline.",
    howToRead:
      "Flip between ULTRA and CLASSIC mid-flight to judge the exact visual contribution of the upgraded shader pipeline in real time.",
    now: active ? `${preset} ACTIVE` : `CURRENT MODE: ${currentMode}`,
    means: active
      ? isUltra
        ? "All 8 Chimera HD GPU shaders are running."
        : "Pure classic wireframe baseline is active."
      : isUltra
        ? "Click to enable all 8 Chimera HD rendering upgrades at once."
        : "Click to disable all 8 upgrades and compare against classic wireframe.",
    tone: active ? tone : "cyan",
  };
}

export function buildGraphicsItemPopup(
  key: keyof GraphicsSettings,
  enabled: boolean
): PopupContent {
  const item = GRAPHICS_SETTING_MAP[key];
  return {
    category: "VIEWPORT",
    title: item.label,
    badge: { label: enabled ? "ON" : "OFF", tone: enabled ? "emerald" : "muted" },
    what: item.what,
    howToRead: `GPU Technique: ${item.technique} Best observed in: ${item.showcase}.`,
    now: enabled ? "ENABLED (CHIMERA HD)" : "DISABLED (CLASSIC)",
    means: enabled
      ? `${item.label} is active on the GPU. Best showcase: ${item.showcase}.`
      : item.offEffect,
    tone: enabled ? "emerald" : "muted",
    hint: `SHOWCASE: ${item.showcase.toUpperCase()}`,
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
      what: "Complete ~11 min 40 s Apollo 11 Saturn V SA-506 ascent from Kennedy Space Center Launch Complex 39A (with articulated hold-down clamps, Tail Service Masts, 9 LUT swing arms & White Room, deluge ring, VAB, LCC, Crawler-Transporter, MSS, propellant farms, and Pad 39B) to 185.2 km Earth parking orbit.",
      read: "Watch F-1 ignition, hold-down release, swing-arm retraction, tower clear, 72° azimuth roll program, Max-Q, S-IC/S-II staging, LES jettison, and S-IVB orbital insertion.",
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
      start: "T+10:10 · ~185 km ALT · 1× J-2",
    },
    TLI_FULL: {
      title: "FULL CISLUNAR FLIGHT (TLI → COAST → LOI)",
      what: "Starts 10 seconds before S-IVB TLI ignition in 185.2 km Earth Parking Orbit and flies all the way to lunar orbit capture.",
      read: "Watch J-2 TLI boost, TD&E docking, 3-day Earth–Moon 3-body coast, far-side LOS, and SPS LOI-1 capture.",
      start: "GET 02:44:06 · 185 km EPO · S-IVB Stack",
    },
    TLI_BURN: {
      title: "TRANS-LUNAR INJECTION BURN (P15)",
      what: "Starts right at S-IVB J-2 ignition in Earth Parking Orbit for the ~3.16 km/s translunar escape burn.",
      read: "Track Vgo countdown, prograde TVC steering, and rising apogee out past the Moon's orbit.",
      start: "GET 02:44:16 · 185 km EPO · J-2 Active",
    },
    TDE_DOCKING: {
      title: "TRANSPOSITION, DOCKING & EXTRACTION",
      what: "Starts after TLI cutoff with CSM Columbia separated from the S-IVB facing LM Eagle inside the open SLA.",
      read: "Monitor SM RCS 16-jet pulses, docking range and closure rate, and LM extraction.",
      start: "GET 03:14 · Post-TLI · CSM Free",
    },
    TRANSLUNAR_COAST: {
      title: "TRANSLUNAR COAST (3-BODY TRANSFER)",
      what: "Starts 36 hours into the 3-body Earth–Moon transfer with CSM+LM docked in Passive Thermal Control roll.",
      read: "Warp up to 4096× across cislunar space, cross the Lunar SOI, and watch lunar perilune approach.",
      start: "GET 38:44 · Mid-Cislunar · CSM+LM",
    },
    LOI_BURN: {
      title: "LUNAR ORBIT INSERTION (LOI-1)",
      what: "Starts 10 minutes before far-side lunar perilune inside Lunar SOI, aligned retrograde for SPS ignition.",
      read: "Watch Earth LOS behind the Moon as the SPS burns ~368 s to capture into closed retrograde lunar orbit.",
      start: "GET 77:00 · Lunar SOI · Pre-LOI",
    },
    FULL_MISSION: {
      title: "FULL MISSION (LC-39A → MOON → PACIFIC)",
      what: "Primary continuous 195-hour zero-reset Apollo 11 mission from Saturn V liftoff on LC-39A through EPO, TLI, TD&E, Translunar Coast, MCC-2, LOI-1, LM-5 undocking & gear deploy, DOI, Powered Descent touchdown, lunar liftoff, lunar-orbit hard dock with CSM-107 Columbia, far-side TEI, Transearth Coast, SM jettison, lifting plasma reentry, parachutes, and Pacific Ocean splashdown near USS Hornet (CV-12).",
      read: "Every leg transition across all 5 stages is an exact mathematical frame handoff preserving 6-DOF state, GET, and all propellant tanks carried from Pad 39A with zero checkpoint resets.",
      start: "T-00:16 · KSC LC-39A · Primary 195h Full Mission",
    },
    LUNAR_ORBIT_DOI: {
      title: "LUNAR ORBIT → UNDOCK & DOI",
      what: "Jump-in continuous checkpoint in circular 110 km retrograde lunar orbit: LM-5 Eagle undocks from CSM-107 Columbia and unfolds its landing gear, the crew keys the DOI PAD into the LGC, and the LGC flies the burn. Then seamless Powered Descent, lunar ascent & docking, far-side TEI, reentry, and Pacific splashdown.",
      read: "Watch Columbia remain overhead in 110 km orbit as Eagle deploys its landing gear, lowers perilune to 15.2 km, lands at Tranquility Base, lifts off to re-dock, and returns home to the Pacific.",
      start: "110 km Lunar Orbit · Undock, DOI → Landing → Ascent → Return",
    },
    ASCENT_FULL: {
      title: "FULL LUNAR ASCENT & RENDEZVOUS",
      what: "Starts on Statio Tranquillitatis awaiting the live CSM-107 Columbia overflight liftoff window, then executes pyrotechnic staging, P12 ascent, CSI, CDH, TPI, TPF braking, and lunar orbit docking.",
      read: "Track APS propellant burn, coelliptic catch-up, 26.6° TPI elevation trigger, and nose-to-nose hard dock with Columbia.",
      start: "GET 124:20 · Tranquility Base · Ascent Prep",
    },
    ASCENT_LIFTOFF: {
      title: "P12 LUNAR LIFTOFF & ORBIT INSERTION",
      what: "Starts at pyrotechnic staging and RS-18 APS ignition (15.57 kN fixed thrust) from Tranquility Base into a 16.7 × 87 km retrograde lunar orbit.",
      read: "Watch vertical rise, pitchover linear-tangent PEG steering, RCS CG-offset compensation, and APS orbit insertion cutoff.",
      start: "GET 124:22:00 · Tranquility Base · APS Ignition",
    },
    CSI_BURN: {
      title: "CONCENTRIC SEQUENCE INITIATION (CSI)",
      what: "Starts approaching first apolune (~85 km) after ascent insertion with CSM-107 Columbia ~16.5° ahead in 110 km lunar orbit.",
      read: "Observe the prograde CSI RCS burn raising perilune into the coelliptic rendezvous corridor below Columbia.",
      start: "GET 125:19 · ~85 km Apolune · Pre-CSI",
    },
    TPI_RENDEZVOUS: {
      title: "TERMINAL PHASE INITIATION (TPI · 26.6°)",
      what: "Starts in the 82.2 km coelliptic orbit (27.8 km below Columbia) moments before Columbia rises to the classic 26.6° TPI elevation angle.",
      read: "Watch the universal-variable Lambert intercept burn, midcourse trim, and 130° orbital transfer into TPF braking.",
      start: "GET 127:02 · 82.2 km Coelliptic · Pre-TPI",
    },
    LUNAR_DOCKING: {
      title: "LUNAR ORBIT BRAKING & HARD DOCK",
      what: "Starts 120 m aft and below CSM-107 Columbia in 110 km circular lunar orbit for final braking gates and probe-and-drogue docking.",
      read: "Observe smooth multi-gate RCS braking, lateral drift nulling, and < 0.15 m/s capture onto Columbia.",
      start: "GET 127:49 · 110 km Lunar Orbit · 120 m Range",
    },
    TEI_FULL: {
      title: "FULL TEI, REENTRY & SPLASHDOWN",
      what: "Starts in 110 km lunar orbit aboard CSM-107 Columbia prior to LM jettison and the far-side SPS Trans-Earth Injection burn, flying all the way through Transearth Coast, MCC-5, SM jettison, lifting entry, parachutes, and Pacific splashdown.",
      read: "Track SPS propellant burn, 60h return corridor convergence, peak entry G-load, AVCOAT heating, and USS Hornet range.",
      start: "GET 135:20 · 110 km Lunar Orbit · Pre-TEI",
    },
    TRANSEARTH_COAST: {
      title: "TRANSEARTH COAST & MCC-5",
      what: "Starts 15 hours into Transearth Coast after TEI with real remaining SPS propellant ready for return midcourse targeting and Earth approach.",
      read: "Monitor predicted Entry Interface flight-path angle (-6.48°) and Earth vacuum perigee altitude across cislunar return.",
      start: "GET 155:24 · Transearth Coast · Pre-MCC-5",
    },
    SM_JETTISON: {
      title: "SERVICE MODULE JETTISON & ENTRY PREP",
      what: "Starts 15 minutes before Entry Interface on the MCC-trimmed return trajectory ready for Service Module separation and blunt heat-shield alignment.",
      read: "Watch SM separation, 12-jet CM-RCS attitude orientation, and zero-reset Entry Interface handoff into Pacific Recovery ENU.",
      start: "GET 194:48 · EI -15 min · Pre-SM Jettison",
    },
    ENTRY_INTERFACE: {
      title: "ENTRY INTERFACE (400,000 FT · -6.48°)",
      what: "Starts at 121.92 km Entry Interface moving at ~11.0 km/s on Apollo 11's -6.48° corridor 2,400 km uprange of USS Hornet (CV-12).",
      read: "Observe hypersonic lifting bank-angle guidance, ~6.5 G peak deceleration, ~2,700 K AVCOAT heating, S-band plasma blackout, and chutes.",
      start: "GET 195:03:05 · 121.92 km EI · 11.0 km/s",
    },
    CHUTES_SPLASHDOWN: {
      title: "DROGUES, MAIN CHUTES & PACIFIC SPLASHDOWN",
      what: "Starts at 8,500 m subsonic descent directly above the Pacific Recovery Zone moments before 24,000 ft drogue deployment.",
      read: "Watch 2 conical ribbon drogues, 3 Ringsail main chutes stabilizing terminal descent to ~9.0 m/s, and Pacific Ocean splashdown.",
      start: "GET 195:10 · 8.5 km · Pacific Recovery Zone",
    },
  };
  const info = details[preset];
  const isActive = preset === activePreset;
  const isPrimaryFullMission = preset === "FULL_MISSION";
  return {
    category: "MISSION",
    title: info.title,
    badge: {
      label: isActive
        ? "LOADED"
        : isPrimaryFullMission
          ? "FULL MISSION"
          : `CKPT · ${formatPresetLabel(preset)}`,
      tone: isActive ? "cyan" : isPrimaryFullMission ? "emerald" : "muted",
    },
    what: info.what,
    howToRead: info.read,
    now: isActive ? `ACTIVE (${info.start})` : `READY (${info.start})`,
    means: isActive
      ? isPrimaryFullMission
        ? "Primary 195-hour continuous LC-39A → Moon → Pacific Splashdown mission is loaded."
        : "This jump-in exploration/debug checkpoint is loaded and continues seamlessly forward."
      : isPrimaryFullMission
        ? "Click to restart the primary 195-hour continuous Apollo 11 full mission from Pad 39A at T−16 seconds."
        : "Click to jump directly to this exploration/debug checkpoint (the mission continues seamlessly forward from here).",
    tone: isActive ? "cyan" : isPrimaryFullMission ? "emerald" : "muted",
  };
}

export function buildTransportPopup(
  kind: "PLAY_PAUSE" | "STEP_CYCLE" | "STEP_FRAME" | "AUTO_WARP" | "RESET",
  snapshot: ObservatorySnapshot | null,
  stageId?: MissionStageId
): PopupContent {
  const paused = snapshot?.paused ?? true;
  const timeScale = snapshot?.timeScale ?? 1;
  const autoWarp = snapshot?.autoTimeScale ?? true;
  const effectiveStageId: MissionStageId = stageId ?? snapshot?.stage.id ?? "POWERED_DESCENT";
  const stageMeta = getStageUiMeta(effectiveStageId);

  if (kind === "PLAY_PAUSE") {
    return {
      category: "TRANSPORT",
      title: "SIMULATION PLAY / PAUSE",
      badge: { label: paused ? "PAUSED" : "RUNNING", tone: paused ? "amber" : "emerald" },
      what: "Starts or freezes both the Block II flight-computer opcode emulator and the 6-DOF spacecraft physics integrator in lockstep.",
      howToRead:
        "Pause at any instant to inspect registers, phase planes, or single-step individual AGC instructions.",
      now: paused ? "SIMULATION PAUSED" : `RUNNING AT ${timeScale}× REAL TIME`,
      means: paused
        ? "Time is frozen — click PLAY or press Space to resume closed-loop flight."
        : "Closed-loop flight computer and 6-DOF physics worker are advancing continuously.",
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
        "Useful for inspecting rapid events like thruster pulses, stage separations, alarms, or landing-strut compression frame by frame.",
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
      what: "Automatically speeds up during long steady burns, multi-hour lunar stays and rendezvous orbits (up to 1,024×), and multi-day Translunar & Transearth coasts (up to 4096×) while smoothly clamping back to 1×–16× near staging, TD&E/lunar docking, alarms, LOI-1, landing, TEI, Entry Interface, and Pacific splashdown.",
      howToRead:
        "Clicking any fixed speed switches to fixed warp; click AUTO anytime to re-engage adaptive pacing.",
      now: autoWarp ? `ACTIVE — CURRENTLY ${timeScale}×` : `OFF — FIXED AT ${timeScale}×`,
      means: autoWarp
        ? timeScale >= 4
          ? "Cruise segment with no imminent mission event — accelerating time smoothly."
          : "Approaching a staging event, alarm, phase transition, burn, landing, or atmospheric entry — automatically slowed for clear observation."
        : "Time warp is locked to your manual speed selection.",
      tone: autoWarp ? "cyan" : "muted",
    };
  }
  return {
    category: "TRANSPORT",
    title: "RESET SCENARIO",
    badge: { label: "RELOAD", tone: "crimson" },
    what: `Cleanly reboots the Block II flight computer, reloads erasable RAM, and resets ${stageMeta.vehicleFullName}'s 6-DOF state to the beginning of the active scenario.`,
    howToRead:
      "Use after experimenting with manual flight, fault injections, or Physics Lab perturbations.",
    now: snapshot ? `MET ${formatMet(snapshot.vehicle.missionTimeSec)}` : "READY",
    means: "Click to restart the active scenario cleanly from its initial mission checkpoint.",
    tone: "crimson",
  };
}

const SOUNDTRACK_TRACK_COUNT = Object.keys(SOUNDTRACK_TRACKS).length;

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
    what: "Locks the simulation rate to a fixed multiple of real time while preserving deterministic physics and bit-exact AGC/CMC execution.",
    howToRead:
      scale > 1024
        ? "High-warp multipliers (64×–4096×) smoothly traverse the 73-hour Translunar and 60-hour Transearth coasts using the 3-body RK4 coast integrator, clamping automatically before Entry Interface & major burns."
        : scale > 16
          ? "Medium-high warp multipliers (32×–1,024×) smoothly fast-forward the surface stay and multi-hour lunar coelliptic rendezvous orbits between CSI, CDH, and TPI."
          : "0.25× gives slow-motion inspection; 1× is real time; 8×–16× fast-forwards powered burns and atmospheric reentry cleanly.",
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

function formatRigLayerBadges(layers: readonly string[] | undefined): string {
  if (!layers || layers.length === 0) return "";
  return layers
    .map((id) => RIG_LAYER_LABELS[id as RigLayerId] ?? id.replace(/_/g, " ").toUpperCase())
    .join(" + ");
}

export function buildAudioPopup(
  kind: "MASTER" | "BGM" | "SFX",
  soundState: SoundEngineState
): PopupContent {
  const layerSummary = formatRigLayerBadges(soundState.activeRigLayers);
  const rigNowSuffix = layerSummary ? ` · LAYERS: ${layerSummary}` : "";
  const stateTitleUpper = soundState.activeTrackTitle.toUpperCase();

  if (kind === "MASTER") {
    return {
      category: "TRANSPORT",
      title: "OBSERVATORY AUDIO ENGINE",
      badge: {
        label: soundState.muted ? "MUTED" : soundState.unlocked ? "LIVE" : "LOCKED",
        tone: soundState.muted ? "muted" : soundState.unlocked ? "emerald" : "amber",
      },
      what: `Master audio switch combining Apollo 11 radio, procedural cockpit SFX (DSKY boops, alarm klaxons, F-1/J-2, SPS, DPS & RS-18 APS engine shudders, pyrotechnic staging, RR lock, docking latch, SM jettison, hypersonic plasma roar, S-band blackout static/AOS, drogue & main chutes, Pacific splashdown) and a ${SOUNDTRACK_TRACK_COUNT}-state live Voltaflora Dynamic Modular Rig soundtrack.`,
      howToRead: `Voltaflora's Dynamic Modular Rig synthesizes all ${SOUNDTRACK_TRACK_COUNT} continuous mission states from one unified .vf rig—morphing seamlessly across staggered multi-bar transitions, reversible telemetry layers (High Thrust, 1202 Alarm, Lunar LOS, Comm Blackout), and real-time macros with unbroken reverb/delay tails.`,
      now: soundState.muted
        ? "MUTED"
        : soundState.unlocked
          ? `STATE: ${stateTitleUpper}${rigNowSuffix}`
          : "AWAITING FIRST CLICK",
      means: soundState.muted
        ? "Radio, music and cockpit sounds are muted. Captions stay on."
        : soundState.unlocked
          ? layerSummary
            ? `Voltaflora Dynamic Rig active on ${soundState.activeStage} with live telemetry layers (${layerSummary}).`
            : `Voltaflora Dynamic Rig active — synthesizing the ${soundState.activeStage} mission state.`
          : "Browsers require one click to unlock Web Audio. Click to enable audio.",
      tone: soundState.muted ? "muted" : "emerald",
    };
  }
  if (kind === "BGM") {
    const active = soundState.musicEnabled && !soundState.muted;
    return {
      category: "TRANSPORT",
      title: "VOLTAFLORA DYNAMIC RIG",
      badge: { label: soundState.musicEnabled ? "ON" : "OFF", tone: active ? "cyan" : "muted" },
      what: `Toggles the ${SOUNDTRACK_TRACK_COUNT}-state live Voltaflora Dynamic Modular Rig spanning all 5 Apollo 11 stages (Launch, Cislunar & LOI, Powered Descent, Lunar Ascent & Rendezvous, and TEI, Reentry & Splashdown) with staggered transitions, reversible telemetry layers, milestone blooms, and real-time macros.`,
      howToRead:
        "Independent from cockpit SFX — mute music while keeping DSKY beeps and thruster audio.",
      now: soundState.musicEnabled ? `STATE: ${stateTitleUpper}${rigNowSuffix}` : "OFF",
      means: active
        ? layerSummary
          ? `Dynamic rig active with reversible layers (${layerSummary}) and unbroken shimmer/delay tails.`
          : "Voltaflora Dynamic Modular Rig is synthesizing live with unbroken reverb/delay tails."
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
    what: "Toggles synthesized Web Audio hardware feedback: DSKY key boops, 1202/1201 alarm tones, F-1/J-2/SPS/DPS/APS engine rumble, RCS pulses, contact light chimes, SM jettison, reentry plasma roar, S-band blackout static/AOS, parachutes, and Pacific splashdown.",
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
  vehicle: VehicleState6Dof | null,
  launch: LaunchVehicleTelemetry | null = null,
  cislunar: CislunarTelemetry | null = null,
  ascent: AscentRendezvousTelemetry | null = null,
  reentry: ReentryTelemetry | null = null,
  isRecoveryEnu = false
): PopupContent {
  if (!stats || !vehicle) {
    return {
      category: "TELEMETRY",
      title: `${cell} TELEMETRY`,
      badge: { label: "STANDBY", tone: "muted" },
      what: reentry
        ? "Real-time Stage 5 TEI, Reentry & Splashdown telemetry derived from CM-107 Columbia's 6-DOF Earth-return state vector."
        : cislunar
          ? "Real-time 3-body cislunar telemetry derived from CSM-107 Columbia's Earth–Moon inertial state vector."
          : ascent
            ? "Real-time Lunar Ascent & Rendezvous telemetry derived from LM-5 Eagle Ascent Stage's 6-DOF lunar state vector."
            : launch
              ? "Real-time computed ascent telemetry derived from Saturn V SA-506's 6-DOF Earth-centered state vector."
              : "Real-time computed flight telemetry derived from Eagle's 6-DOF lunar state vector.",
      howToRead: "Populates automatically once the simulation worker initializes.",
      now: "AWAITING TELEMETRY",
      means: reentry
        ? "Worker is initializing the Apollo 11 TEI & Reentry state."
        : cislunar
          ? "Worker is initializing the Apollo 11 cislunar state."
          : ascent
            ? "Worker is initializing the Lunar Ascent & Rendezvous state."
            : launch
              ? "Worker is initializing the Saturn V launch state."
              : "Worker is initializing the powered descent state.",
      tone: "muted",
    };
  }

  if (reentry) {
    const gLoad = safeFinite(reentry.gLoad, 0);
    const mach = safeFinite(reentry.machNumber, 0);
    const tempK = Math.round(safeFinite(reentry.heatShieldTempK, 300));
    const gammaDeg = safeFinite(reentry.flightPathAngleDeg, 0);

    if (cell === "VEL") {
      const tone: PopupTone = reentry.splashedDown
        ? "emerald"
        : reentry.commBlackout
          ? "crimson"
          : reentry.mainChutesDeployed
            ? "emerald"
            : "cyan";
      return {
        category: "TELEMETRY",
        title: isRecoveryEnu ? "ENTRY / CHUTE DESCENT VELOCITY" : "EARTH-RETURN VELOCITY",
        badge: {
          label: reentry.splashedDown
            ? "SPLASHDOWN"
            : reentry.mainChutesDeployed
              ? "CHUTES"
              : isRecoveryEnu
                ? `M ${mach.toFixed(1)}`
                : "ECI RETURN",
          tone,
        },
        what: isRecoveryEnu
          ? "CM-107 Columbia atmospheric velocity over the Pacific Recovery Zone, including Mach number and vertical sink rate under drogues and 3× Ringsail main chutes."
          : "CSM-107 Columbia Earth-centered inertial velocity across far-side TEI escape and 60-hour Transearth Coast accelerating toward ~11.0 km/s at Entry Interface.",
        howToRead:
          "Enters 400,000 ft Entry Interface at ~11.0 km/s (Mach ~36), decelerates through hypersonic plasma to subsonic speeds by 24,000 ft drogues, and settles to ~9.0 m/s under 3× Ringsail mains.",
        now: `${formatHudSpeed(stats.surfaceSpeedMps)} m/s (V↓ ${formatHudSpeed(stats.verticalSpeedMps, true)} · V→ ${formatHudSpeed(stats.horizontalSpeedMps)} · γ ${gammaDeg.toFixed(2)}°)`,
        means: reentry.splashedDown
          ? `Splashed down safely in the Pacific Ocean at ${formatHudSpeed(reentry.splashdownSpeedMps ?? 0)} m/s.`
          : isRecoveryEnu
            ? `Descending at Mach ${mach.toFixed(1)} with ${gLoad.toFixed(2)} G aerodynamic deceleration.`
            : `Closing on Earth along the transearth return corridor (γ = ${gammaDeg.toFixed(2)}°).`,
        tone,
      };
    }

    if (cell === "ALT") {
      const tone: PopupTone = reentry.splashedDown
        ? "emerald"
        : reentry.commBlackout
          ? "crimson"
          : isRecoveryEnu
            ? "amber"
            : "cyan";
      return {
        category: "TELEMETRY",
        title: isRecoveryEnu ? "PACIFIC ENTRY ALTITUDE & AVCOAT" : "EARTH ALTITUDE & EI CORRIDOR",
        badge: {
          label: reentry.commBlackout ? "BLACKOUT" : isRecoveryEnu ? `${tempK} K` : "EARTH ALT",
          tone,
        },
        what: isRecoveryEnu
          ? "Geometric altitude above the Pacific Ocean alongside AVCOAT heat-shield surface temperature and S-band plasma blackout status."
          : "Radial altitude above Earth's mean radius descending from lunar distance (~384 Mm) down to 121.92 km Entry Interface (400,000 ft).",
        howToRead:
          "400,000 ft (121.92 km) marks Entry Interface; peak heating occurs near 55–65 km; drogues fire at 24,000 ft (7.3 km); 3× Ringsail mains open at 10,000 ft (3.0 km).",
        now: `${formatHudDistance(stats.altitudeM)} · AVCOAT ${tempK} K · ${reentry.commBlackout ? "S-BAND BLACKOUT" : "S-BAND AOS"}`,
        means: reentry.splashedDown
          ? "Floating on the Pacific Ocean surface near USS Hornet (CV-12)."
          : isRecoveryEnu
            ? `At ${formatHudDistance(stats.altitudeM)} over the Pacific Recovery Zone (AVCOAT shield ${tempK} K).`
            : `${formatHudDistance(reentry.earthAltitudeM)} above Earth approaching Entry Interface (121.92 km).`,
        tone,
      };
    }

    if (cell === "TGT") {
      const showHornetTarget = isRecoveryEnu || reentry.smJettisoned;
      const tone: PopupTone = reentry.splashedDown ? "emerald" : "cyan";
      return {
        category: "TELEMETRY",
        title: showHornetTarget ? "RANGE TO USS HORNET (CV-12)" : "EARTH RANGE & FLIGHT PATH (γ)",
        badge: {
          label: showHornetTarget
            ? formatHudDistance(reentry.rangeToHornetM)
            : `γ ${gammaDeg.toFixed(2)}°`,
          tone,
        },
        what: showHornetTarget
          ? "Great-circle surface distance from CM-107 Columbia to the USS Hornet (CV-12) Pacific Recovery Zone (13°19' N, 169°09' W)."
          : "Distance to Earth's center alongside inertial flight-path angle γ targeting Apollo 11's -6.48° Entry Interface corridor.",
        howToRead:
          "Nominal Apollo 11 Entry Interface corridor spans -5.3° (shallow skip-out) to -7.7° (steep G-limit); bank reversals steer ~2,400 km downrange directly onto USS Hornet.",
        now: showHornetTarget
          ? `USS Hornet ${formatHudDistance(reentry.rangeToHornetM)} · ${gLoad.toFixed(2)} G · Bank ${safeFinite(reentry.bankAngleDeg, 0).toFixed(0)}°`
          : `Earth ${formatHudDistance(reentry.earthDistanceM)} · γ ${gammaDeg.toFixed(2)}° · Hornet ${formatHudDistance(reentry.rangeToHornetM)}`,
        means: reentry.splashedDown
          ? `Splashed down ${formatHudDistance(reentry.rangeToHornetM)} from USS Hornet (CV-12).`
          : showHornetTarget
            ? `Closing on USS Hornet recovery zone (${formatHudDistance(reentry.rangeToHornetM)} surface range).`
            : `Returning from the Moon ${formatHudDistance(reentry.earthDistanceM)} from Earth (γ ${gammaDeg.toFixed(2)}°).`,
        tone,
      };
    }

    if (cell === "THR") {
      const { thrustN, ispSec, statusTag, engineLabel } = stats.propulsion;
      const safeVgo = Math.round(safeFinite(reentry.teiVgoMps, 0));
      const active = thrustN > 50;
      const tone: PopupTone = reentry.commBlackout
        ? "crimson"
        : active
          ? "amber"
          : reentry.splashedDown
            ? "emerald"
            : "muted";
      return {
        category: "TELEMETRY",
        title: isRecoveryEnu ? "AERODYNAMIC G-LOAD & CM-RCS" : `${engineLabel} THRUST & TEI VGO`,
        badge: {
          label: isRecoveryEnu ? `${gLoad.toFixed(1)}G` : statusTag,
          tone,
        },
        what: isRecoveryEnu
          ? "Sensed atmospheric deceleration G-load (peaking ~6.5 G) and 12-jet CM-RCS thruster output steering CM-107's lifting bank angle."
          : "Instantaneous AJ10-137 SPS vacuum thrust (91.2 kN) and remaining Velocity-to-be-Gained (Vgo) during far-side TEI and MCC-5.",
        howToRead: isRecoveryEnu
          ? "During plasma entry, aerodynamic drag supplies up to ~6.5 G braking while 12-jet CM-RCS rolls the blunt heat shield to steer lift."
          : "During far-side TEI, SPS burns ~990 m/s for ~150 s to escape lunar orbit onto the Earth return corridor.",
        now: isRecoveryEnu
          ? `${gLoad.toFixed(2)} G (Peak ${safeFinite(reentry.peakGLoad, 0).toFixed(2)} G) · CM-RCS ${formatThrust(thrustN)}`
          : `${formatThrust(thrustN)} (${engineLabel} · Isp ${safeFinite(ispSec, 0).toFixed(1)} s) · Vgo ${safeVgo} m/s`,
        means: isRecoveryEnu
          ? `Aerodynamic braking at ${gLoad.toFixed(2)} G (Mach ${mach.toFixed(1)}); 12-jet CM-RCS managing bank & attitude.`
          : active
            ? `${engineLabel} firing at ${formatThrust(thrustN)} with ${safeVgo} m/s Vgo remaining.`
            : "SPS shut down — coasting along Earth return corridor.",
        tone,
      };
    }

    if (cell === "FUEL") {
      const {
        propellantPct: pct,
        propellantKg,
        remainingDeltaVMps: dv,
        engineLabel,
      } = stats.propulsion;
      const tone: PopupTone = pct < 5 ? "crimson" : pct < 15 ? "amber" : "emerald";
      return {
        category: "TELEMETRY",
        title: `${engineLabel} PROPELLANT & ΔV BUDGET`,
        badge: { label: `${pct.toFixed(1)}%`, tone },
        what: reentry.smJettisoned
          ? "Remaining hypergolic propellant in CM-107's dual 6-jet SE-8 CM-RCS rings (110 kg loaded) for atmospheric bank reversals and attitude damping."
          : "Remaining Aerozine-50/N₂O₄ propellant in CSM-107's AJ10-137 Service Propulsion System carried continuously from T+0 through LOI-1 and TEI.",
        howToRead:
          "Before SM jettison, SPS propels far-side TEI and MCC-5. After SM jettison, 12-jet CM-RCS holds ~110 kg dedicated solely to entry bank control.",
        now: `${engineLabel}: ${pct.toFixed(1)}% (${formatMass(propellantKg)}) · ΔV ${Math.round(dv)} m/s`,
        means: `${formatMass(propellantKg)} of ${engineLabel} propellant remaining (~${Math.round(dv)} m/s Tsiolkovsky ΔV).`,
        tone,
      };
    }

    // ORB in Return/Reentry mode
    const apText = formatApsisLabel(stats.apoapsisM, "Ap", stats.orbitRegime);
    const peText = formatApsisLabel(stats.periapsisM, "Pe", stats.orbitRegime);
    const tone: PopupTone = reentry.splashedDown
      ? "emerald"
      : reentry.commBlackout
        ? "crimson"
        : isRecoveryEnu
          ? "amber"
          : "cyan";
    return {
      category: "TELEMETRY",
      title: reentry.splashedDown
        ? "PACIFIC SPLASHDOWN RECOVERY"
        : isRecoveryEnu
          ? "ATMOSPHERIC ENTRY PROFILE"
          : "EARTH-RETURN TRAJECTORY",
      badge: {
        label: reentry.splashedDown
          ? "PACIFIC"
          : isRecoveryEnu
            ? `L/D ${safeFinite(reentry.liftToDrag, 0).toFixed(2)}`
            : stats.orbitRegime,
        tone,
      },
      what: isRecoveryEnu
        ? "Atmospheric entry aerodynamic state (Mach, G-load, AVCOAT temperature, L/D) over the Pacific Recovery Zone."
        : "Earth-centered Keplerian return trajectory (Apogee, Perigee, and predicted Entry Interface corridor).",
      howToRead:
        "During Transearth Coast, vacuum Earth perigee sits near ~35–45 km to slice cleanly through the -6.48° Entry Interface corridor; after EI, aerodynamic drag captures CM-107 onto Pacific splashdown.",
      now: reentry.splashedDown
        ? `SPLASHDOWN · USS HORNET ${formatHudDistance(reentry.rangeToHornetM)}`
        : isRecoveryEnu
          ? `M ${mach.toFixed(1)} · ${gLoad.toFixed(2)}G · AVCOAT ${tempK} K · L/D ${safeFinite(reentry.liftToDrag, 0).toFixed(2)}`
          : `Ap ${apText} · Pe ${peText} · γ ${gammaDeg.toFixed(2)}°`,
      means: reentry.splashedDown
        ? "Apollo 11 home safely in the Pacific Ocean — recovery operations underway aboard USS Hornet (CV-12)."
        : isRecoveryEnu
          ? `Flying lifting atmospheric entry (L/D ${safeFinite(reentry.liftToDrag, 0).toFixed(2)}) toward USS Hornet.`
          : "Coasting on the Earth-return transearth trajectory toward the Pacific Entry Interface corridor.",
      tone,
    };
  }

  if (ascent) {
    if (cell === "VEL") {
      const spd = stats.surfaceSpeedMps;
      const vVert = stats.verticalSpeedMps;
      const vHoriz = stats.horizontalSpeedMps;
      const tone: PopupTone = ascent.docked ? "emerald" : ascent.apsIgnited ? "amber" : "cyan";
      return {
        category: "TELEMETRY",
        title: "LUNAR ASCENT & ORBITAL VELOCITY",
        badge: {
          label: ascent.docked ? "DOCKED" : ascent.apsIgnited ? "P12 CLIMB" : "ORBITAL",
          tone,
        },
        what: "LM-5 Eagle Ascent Stage speed around the Moon decomposed into radial vertical rate (V↓ positive = climbing) and horizontal orbital speed (V→).",
        howToRead:
          "During P12 Powered Ascent, horizontal speed climbs from 0 m/s on Tranquility Base to ~1,686 m/s inertial (~16.7 × 87 km orbit); in 110 km circular orbit orbital speed is ~1,630 m/s.",
        now: `${formatHudSpeed(spd)} m/s (${formatHudSpeed(stats.inertialSpeedMps)} m/s inertial · V↓ ${formatHudSpeed(vVert, true)} · V→ ${formatHudSpeed(vHoriz)})`,
        means: stats.isSurface
          ? "Resting on Tranquility Base awaiting CSM-107 Columbia overflight liftoff window."
          : ascent.apsIgnited
            ? `RS-18 APS accelerating toward ${Math.round(safeFinite(ascent.targetHorizVelMps, 0))} m/s insertion target (${Math.round(safeFinite(ascent.velocityToGoMps, 0))} m/s Vgo left).`
            : "Orbiting the Moon along the coelliptic rendezvous corridor toward CSM-107 Columbia.",
        tone,
      };
    }

    if (cell === "ALT") {
      const alt = stats.altitudeM;
      const tone: PopupTone = ascent.docked ? "emerald" : ascent.radarLocked ? "emerald" : "cyan";
      return {
        category: "TELEMETRY",
        title: "LUNAR ALTITUDE & COELLIPTIC SEPARATION",
        badge: {
          label: stats.isSurface ? "SURFACE" : ascent.radarLocked ? "RR LOCK" : "MOON ALT",
          tone,
        },
        what: "LM-5 Eagle Ascent Stage altitude above the lunar mean datum alongside altitude separation Δh below CSM-107 Columbia.",
        howToRead:
          "P12 inserts at ~18.3 km altitude; CSI & CDH establish a constant Δh ≈ 27.8 km coelliptic orbit (~82.2 km) below Columbia's ~110 km orbit before TPI rises to rendezvous.",
        now: `${formatHudDistance(alt)} Moon Alt · Δh ${formatHudDistance(ascent.deltaAltitudeM)} below CSM (${formatHudDistance(ascent.csmAltitudeM)})`,
        means: stats.isSurface
          ? "Resting on Statio Tranquillitatis awaiting lunar liftoff."
          : `Flying ${formatHudDistance(alt)} above the Moon (${formatHudDistance(ascent.deltaAltitudeM)} below CSM-107 Columbia).`,
        tone,
      };
    }

    if (cell === "TGT") {
      const safeElevDeg = safeFinite(ascent.csmElevationDeg, 0);
      const safePhaseDeg = safeFinite(ascent.csmPhaseAngleDeg, 0);
      const tone: PopupTone = ascent.docked
        ? "emerald"
        : ascent.csmRangeM < 250
          ? "amber"
          : ascent.radarLocked
            ? "cyan"
            : "muted";
      return {
        category: "TELEMETRY",
        title: "CSM-107 COLUMBIA RANGE & CLOSURE RATE",
        badge: {
          label: ascent.docked ? "HARD DOCK" : ascent.radarLocked ? "RR LOCK" : "SEARCH",
          tone,
        },
        what: "3D slant range (RNG) and line-of-sight range rate (CLS; negative = closing, positive = opening) from LM-5 Eagle to CSM-107 Columbia, plus TPI elevation angle.",
        howToRead:
          "During coelliptic catch-up, Columbia rises ahead above Eagle's horizon until reaching 26.6° for TPI. TPF braking nulls closing rate to < 0.15 m/s for soft probe-and-drogue capture.",
        now: `RNG ${formatHudDistance(ascent.csmRangeM)} · CLS ${formatHudSpeed(ascent.csmRangeRateMps, true)} m/s · EL ${safeElevDeg.toFixed(1)}°`,
        means: ascent.docked
          ? "Hard dock confirmed with CSM-107 Columbia!"
          : ascent.csmRangeM < 250
            ? `Final docking closure onto Columbia (${formatHudDistance(ascent.csmRangeM)} at ${formatHudSpeed(ascent.csmRangeRateMps, true)} m/s).`
            : `Tracking CSM-107 Columbia at ${formatHudDistance(ascent.csmRangeM)} (elevation ${safeElevDeg.toFixed(1)}°, phase ${safePhaseDeg.toFixed(1)}°).`,
        tone,
      };
    }

    if (cell === "THR") {
      const { thrustN, ispSec, localTwr, statusTag, engineLabel } = stats.propulsion;
      const safeVgo = Math.round(safeFinite(ascent.velocityToGoMps, 0));
      const active = thrustN > 50;
      const tone: PopupTone = active ? "amber" : ascent.docked ? "emerald" : "muted";
      return {
        category: "TELEMETRY",
        title: `${engineLabel} THRUST & BURN VGO`,
        badge: { label: statusTag, tone },
        what: "Instantaneous thrust of the fixed 15.57 kN RS-18 Ascent Propulsion System during P12 liftoff, or active 16-jet Marquardt R-4D LM RCS thrusters (445 N each) during CSI/CDH/TPI/TPF/Docking.",
        howToRead:
          "RS-18 APS is non-throttleable and non-gimbaled (3,500 lbf, 311 s Isp) — LGC steers attitude purely with RCS quads. VGO counts down velocity remaining in the active burn.",
        now: `${formatThrust(thrustN)} (${engineLabel} · Isp ${safeFinite(ispSec, 0).toFixed(0)} s) · Lunar TWR ${safeFinite(localTwr, 0).toFixed(2)} · Vgo ${safeVgo} m/s`,
        means: active
          ? `${engineLabel} firing at ${formatThrust(thrustN)} with ${safeVgo} m/s Vgo remaining.`
          : "Main propulsion off — coasting along lunar rendezvous orbit.",
        tone,
      };
    }

    if (cell === "FUEL") {
      const {
        propellantPct: pct,
        propellantKg,
        remainingDeltaVMps: dv,
        engineLabel,
      } = stats.propulsion;
      const tone: PopupTone = pct < 5 ? "crimson" : pct < 15 ? "amber" : "emerald";
      return {
        category: "TELEMETRY",
        title: `${engineLabel} PROPELLANT & ΔV BUDGET`,
        badge: { label: `${pct.toFixed(1)}%`, tone },
        what: "Remaining propellant percentage and Tsiolkovsky ΔV for RS-18 APS (2,319 kg Aerozine-50/N₂O₄ loaded for P12 liftoff) or 16-jet LM RCS (287 kg loaded for attitude & coelliptic rendezvous burns).",
        howToRead:
          "APS provides ~2,200 m/s ΔV to reach lunar orbit (~1,850 m/s required); after P12 insertion cutoff, LM RCS handles CSI, CDH, TPI, TPF braking, and docking.",
        now: `${engineLabel}: ${pct.toFixed(1)}% (${formatMass(propellantKg)}) · ΔV ${Math.round(dv)} m/s`,
        means: `${formatMass(propellantKg)} of ${engineLabel} propellant remaining (~${Math.round(dv)} m/s Tsiolkovsky ΔV).`,
        tone,
      };
    }

    // ORB in Ascent mode
    const apText = formatApsisLabel(stats.apoapsisM, "Ap", stats.orbitRegime);
    const peText = formatApsisLabel(stats.periapsisM, "Pe", stats.orbitRegime);
    const incText =
      stats.inclinationDeg !== null
        ? `${stats.inclinationDeg.toFixed(1)}° ${stats.isRetrograde ? "RET" : "PRO"}`
        : "---";
    const tone: PopupTone = stats.isSurface ? "emerald" : stats.isSuborbital ? "amber" : "emerald";
    return {
      category: "TELEMETRY",
      title: "OSCULATING LUNAR RENDEZVOUS ORBIT",
      badge: {
        label: stats.isSurface ? "SURFACE" : stats.isSuborbital ? "SUBORBITAL" : "ORBITAL",
        tone,
      },
      what: "Two-body selenocentric Keplerian orbit of LM-5 Eagle Ascent Stage: Apolune (Ap), Perilune (Pe), and equatorial Inclination (INC).",
      howToRead:
        "P12 inserts into ~16.7 × 87 km retrograde lunar orbit; CSI & CDH raise perilune to a ~82.2 km circular coelliptic orbit; TPI & TPF match Columbia's ~110 km circular orbit.",
      now: stats.isSurface
        ? "SURFACE · TRANQUILITY BASE"
        : `Ap ${apText} · Pe ${peText} · INC ${incText} (Pe ${formatHudDistance(ascent.lunarOrbitPeriluneAltM)} × Ap ${formatHudDistance(ascent.lunarOrbitApoluneAltM)})`,
      means: stats.isSurface
        ? "Eagle rests on Tranquility Base awaiting lunar liftoff."
        : stats.isSuborbital
          ? "Suborbital ascent climb — RS-18 APS raising perilune out of the Moon into closed lunar orbit."
          : `Closed retrograde lunar orbit (${formatHudDistance(ascent.lunarOrbitPeriluneAltM)} × ${formatHudDistance(ascent.lunarOrbitApoluneAltM)}).`,
      tone,
    };
  }

  if (cislunar) {
    const inMoonSoi = cislunar.dominantBody === "MOON";
    const bodyName = inMoonSoi ? "Moon" : "Earth";
    const soiLabel = inMoonSoi ? "LUNAR SOI" : "EARTH SOI";

    if (cell === "VEL") {
      return {
        category: "TELEMETRY",
        title: `${inMoonSoi ? "MOON-RELATIVE" : "EARTH-INERTIAL"} VELOCITY`,
        badge: { label: soiLabel, tone: inMoonSoi ? "emerald" : "cyan" },
        what: `Spacecraft speed relative to the dominant gravitational body (${bodyName}), decomposed into radial altitude rate (V↓) and tangential speed (V→).`,
        howToRead:
          "Earth Parking Orbit ≈ 7,793 m/s; TLI cutoff ≈ 10,835 m/s; mid-coast slows below 1,000 m/s before accelerating into the Moon's gravity well to ~2,450 m/s at perilune; LOI-1 brakes to ~1,630 m/s.",
        now: `${formatHudSpeed(stats.surfaceSpeedMps)} m/s (${soiLabel}) · Earth ${formatHudSpeed(cislunar.earthSpeedMps)} m/s · Moon ${formatHudSpeed(cislunar.moonRelativeSpeedMps)} m/s`,
        means: inMoonSoi
          ? "Velocity is referenced to Moon-Centered Inertial (MCI) coordinates inside the Lunar Sphere of Influence."
          : "Velocity is referenced to Earth-Centered Inertial (ECI) coordinates during TLI and translunar departure.",
        tone: inMoonSoi ? "emerald" : "cyan",
      };
    }

    if (cell === "ALT") {
      const tone: PopupTone = cislunar.losBehindMoon ? "crimson" : inMoonSoi ? "emerald" : "cyan";
      return {
        category: "TELEMETRY",
        title: `${inMoonSoi ? "LUNAR" : "EARTH"} ALTITUDE & RADIO LOS`,
        badge: {
          label: cislunar.losBehindMoon ? "FAR-SIDE LOS" : inMoonSoi ? "MOON ALT" : "EARTH ALT",
          tone,
        },
        what: `Radial altitude above ${bodyName}'s mean spherical radius, switching automatically at the 66,183 km Lunar Sphere of Influence boundary.`,
        howToRead:
          "Shows EARTH ALT from 185 km parking orbit out to ~318 Mm, then switches to MOON ALT as Columbia descends toward the ~115 km far-side lunar perilune.",
        now: `${formatHudDistance(stats.altitudeM)} above ${bodyName} · ${cislunar.losBehindMoon ? "FAR-SIDE LOS (RADIO OCCULTED)" : "EARTH AOS"}`,
        means: cislunar.losBehindMoon
          ? "Spacecraft is occluded behind the Moon's far side — Earth radio link is blocked until Acquisition of Signal (AOS)."
          : `Currently ${formatHudDistance(cislunar.earthAltitudeM)} above Earth and ${formatHudDistance(cislunar.moonAltitudeM)} above the Moon.`,
        tone,
      };
    }

    if (cell === "TGT") {
      const hasPerilune = cislunar.lunarPeriluneAltM !== null;
      const inTde = cislunar.stackConfig === "CSM_FREE_TDE" && !cislunar.lmDocked;
      if (inTde) {
        return {
          category: "TELEMETRY",
          title: "TD&E DOCKING RANGE & CLOSURE",
          badge: { label: "TD&E", tone: "amber" },
          what: "Optical/probe range and closing speed between CSM-107 Columbia's docking probe and LM-5 Eagle's drogue inside the open S-IVB SLA petals.",
          howToRead:
            "SM RCS pulses null lateral offset and hold gentle ~0.1–0.3 m/s closure until hard-dock capture latches engage.",
          now: `DOCK RNG ${cislunar.dockingRangeM.toFixed(1)} m · CLOSURE ${cislunar.dockingClosureMps.toFixed(2)} m/s`,
          means:
            "Executing Transposition, Docking & Extraction to mate CSM Columbia with LM Eagle.",
          tone: "amber",
        };
      }
      return {
        category: "TELEMETRY",
        title: hasPerilune ? "PREDICTED LUNAR PERILUNE & MOON RANGE" : "EARTH–MOON RANGE",
        badge: {
          label: hasPerilune ? formatHudDistance(cislunar.lunarPeriluneAltM!) : "MOON RNG",
          tone: inMoonSoi ? "emerald" : "cyan",
        },
        what: "Distance to the Moon's center alongside the 3-body predicted lunar perilune closest-approach altitude.",
        howToRead:
          "Nominal Apollo 11 translunar transfer targets a ~110–120 km far-side lunar perilune prior to SPS LOI-1 ignition.",
        now: hasPerilune
          ? `PERILUNE ${formatHudDistance(cislunar.lunarPeriluneAltM!)} · MOON ${formatHudDistance(cislunar.moonDistanceM)} · EARTH ${formatHudDistance(cislunar.earthDistanceM)}`
          : `MOON ${formatHudDistance(cislunar.moonDistanceM)} · EARTH ${formatHudDistance(cislunar.earthDistanceM)}`,
        means: hasPerilune
          ? `Trajectory predicts a ${formatHudDistance(cislunar.lunarPeriluneAltM!)} closest pass over the Moon's far side.`
          : `Traversing cislunar space ${formatHudDistance(cislunar.moonDistanceM)} from the Moon.`,
        tone: inMoonSoi ? "emerald" : "cyan",
      };
    }

    if (cell === "THR") {
      const { thrustN, ispSec, statusTag, engineLabel } = stats.propulsion;
      const active = cislunar.engineIgnited && thrustN > 50;
      const tone: PopupTone = active ? "amber" : "muted";
      return {
        category: "TELEMETRY",
        title: `${engineLabel} THRUST & VGO`,
        badge: { label: statusTag, tone },
        what: "Instantaneous vacuum thrust of the active cislunar engine (S-IVB J-2 at 1.023 MN for TLI or CSM AJ10-137 SPS at 91.2 kN for MCC/LOI-1) and remaining Velocity-to-be-Gained (Vgo).",
        howToRead:
          "During S-IVB TLI, IBM LVDC counts VG down to 0 m/s and commands SECO-2 while CMC P15 monitors. During P40 LOI-1, Block II CMC Colossus commands SPS cutoff directly.",
        now: active
          ? `${formatThrust(thrustN)} (${engineLabel} · Isp ${ispSec.toFixed(1)} s) · Vgo ${Math.round(cislunar.vgoMps)} m/s`
          : `0.0 kN (${engineLabel} STANDBY) · Vgo ${Math.round(cislunar.vgoMps)} m/s`,
        means: active
          ? `${engineLabel} firing in vacuum with ${Math.round(cislunar.vgoMps)} m/s velocity-to-be-gained remaining.`
          : "Main engine shut down — coasting ballistically under Earth–Moon 3-body gravity.",
        tone,
      };
    }

    if (cell === "FUEL") {
      const {
        propellantPct: pct,
        propellantKg,
        remainingDeltaVMps: dv,
        engineLabel,
      } = stats.propulsion;
      const tone: PopupTone = pct < 5 ? "crimson" : pct < 15 ? "amber" : "emerald";
      return {
        category: "TELEMETRY",
        title: `${engineLabel} PROPELLANT & ΔV BUDGET`,
        badge: { label: `${pct.toFixed(1)}%`, tone },
        what: "Remaining propellant percentage and Tsiolkovsky ΔV budget for the active propulsion stage (S-IVB LH₂/LOX during TLI, or CSM Aerozine-50/N₂O₄ SPS after separation).",
        howToRead:
          "S-IVB carries ~69.7 t (~3,160 m/s ΔV) for TLI; CSM SPS carries ~18.1 t (~2,000+ m/s ΔV with docked LM) for MCC, LOI-1 (~890 m/s), LOI-2, and TEI.",
        now: `${engineLabel}: ${pct.toFixed(1)}% (${formatMass(propellantKg)}) · ΔV ${Math.round(dv)} m/s`,
        means: `${formatMass(propellantKg)} of ${engineLabel} propellant remaining (~${Math.round(dv)} m/s Tsiolkovsky ΔV).`,
        tone,
      };
    }

    // ORB in Cislunar mode
    const apText = formatApsisLabel(stats.apoapsisM, "Ap", stats.orbitRegime);
    const peText = formatApsisLabel(stats.periapsisM, "Pe", stats.orbitRegime);
    const incText =
      stats.inclinationDeg !== null
        ? `${stats.inclinationDeg.toFixed(1)}° ${stats.isRetrograde ? "RET" : "PRO"}`
        : "---";
    const tone: PopupTone =
      stats.orbitRegime === "ORBITAL"
        ? "emerald"
        : stats.orbitRegime === "ESCAPE"
          ? "amber"
          : "cyan";
    return {
      category: "TELEMETRY",
      title: `OSCULATING ${inMoonSoi ? "LUNAR" : "EARTH"} ORBIT (${soiLabel})`,
      badge: { label: `${soiLabel} · ${stats.orbitRegime}`, tone },
      what: `Two-body osculating Keplerian elements computed in ${inMoonSoi ? "Moon-Centered Inertial (MCI)" : "Earth-Centered Inertial (ECI)"} coordinates: Apoapsis (Ap), Periapsis (Pe), and Inclination (INC).`,
      howToRead:
        "During TLI, Earth Ap expands past 384 Mm (lunar distance). Inside Lunar SOI, the approach is hyperbolic (Ap = ESC) until SPS LOI-1 closes it into a bound retrograde lunar orbit!",
      now: `Ap ${apText} · Pe ${peText} · INC ${incText}${stats.eccentricity !== null ? ` · e ${stats.eccentricity.toFixed(3)}` : ""}`,
      means:
        inMoonSoi && stats.orbitRegime === "ESCAPE"
          ? "Hyperbolic lunar approach trajectory — SPS LOI-1 retrograde burn required at perilune to capture into lunar orbit."
          : inMoonSoi && stats.orbitRegime === "ORBITAL"
            ? "Captured in a closed lunar orbit around the Moon!"
            : "Earth-centered transfer trajectory carrying Apollo 11 out across cislunar space toward the Moon.",
      tone,
    };
  }

  if (launch) {
    if (cell === "VEL") {
      const spd = stats.surfaceSpeedMps;
      const vVert = stats.verticalSpeedMps;
      const vHoriz = stats.horizontalSpeedMps;
      const inOrbit = launch.activeStage === 4;
      const tone: PopupTone = inOrbit ? "emerald" : "cyan";
      return {
        category: "TELEMETRY",
        title: "EARTH-RELATIVE & INERTIAL VELOCITY",
        badge: {
          label: inOrbit ? "ORBITAL" : `M ${launch.aero.machNumber.toFixed(1)}`,
          tone,
        },
        what: "Total Earth-relative speed split into climb rate (V↓ positive = ascending) and horizontal downrange speed (V→); Earth orbital velocity requires ~7,793 m/s inertial.",
        howToRead:
          "Starts at 0 m/s on LC-39A (already carrying +409 m/s eastward Earth rotation), accelerates past Mach 1 (~320 m/s) during S-IC and reaches ~7,385 m/s surface (~7,793 m/s inertial) at SECO-1.",
        now: `${formatHudSpeed(spd)} m/s surface · ${formatHudSpeed(stats.inertialSpeedMps)} m/s inertial (V↓ ${formatHudSpeed(vVert, true)} · V→ ${formatHudSpeed(vHoriz)})`,
        means: inOrbit
          ? "Achieved Earth Parking Orbit velocity (~7.79 km/s inertial) — S-IVB engine shut down."
          : spd < 340
            ? "Subsonic initial liftoff & pitchover climb clearing KSC Launch Complex 39A."
            : spd < 2400
              ? "Supersonic S-IC first-stage acceleration building altitude and downrange speed."
              : "Hypersonic vacuum acceleration on J-2 engines building horizontal orbital velocity.",
        tone,
      };
    }

    if (cell === "ALT") {
      const alt = stats.altitudeM;
      const qKpa = launch.aero.dynamicPressurePa / 1000;
      const maxQKpa = launch.aero.maxQPa / 1000;
      const isVacuum = alt >= 100_000;
      const tone: PopupTone = isVacuum ? "emerald" : qKpa >= 25 ? "amber" : "cyan";
      return {
        category: "TELEMETRY",
        title: "GEODETIC ALTITUDE · MACH · DYNAMIC PRESSURE",
        badge: {
          label: isVacuum ? "VACUUM" : `M ${launch.aero.machNumber.toFixed(1)}`,
          tone,
        },
        what: "Geodetic altitude above Earth's sea-level datum paired with flight Mach number and aerodynamic dynamic pressure q = ½ρv² (kPa) inside the atmosphere.",
        howToRead:
          "Below 100 km (Kármán line) displays Mach & q in kPa (amber near Max-Q ~34 kPa at ~13 km); above 100 km switches to VACUUM.",
        now: isVacuum
          ? `${formatHudDistance(alt)} · VACUUM (Peak Max-Q ${maxQKpa.toFixed(1)} kPa)`
          : `${formatHudDistance(alt)} · M ${launch.aero.machNumber.toFixed(2)} · q ${qKpa.toFixed(1)} kPa`,
        means: isVacuum
          ? "Above the 100 km Kármán line — negligible aerodynamic drag; pure vacuum rocket flight toward 185.2 km parking orbit."
          : qKpa >= 25
            ? "Near Maximum Dynamic Pressure (Max-Q) — aerodynamic loads and wind-shear torque are at peak intensity."
            : "Climbing through Earth's US Standard Atmosphere toward staging altitude.",
        tone,
      };
    }

    if (cell === "TGT") {
      const dnr = launch.downrangeM;
      const azm = Math.round(launch.launchAzimuthDeg).toString().padStart(3, "0");
      const g = launch.axialGLoad;
      const tone: PopupTone = g >= 3.5 ? "amber" : "cyan";
      return {
        category: "TELEMETRY",
        title: "DOWNRANGE DISTANCE, AZIMUTH & AXIAL G",
        badge: { label: `AZM ${azm}° · ${g.toFixed(1)}G`, tone },
        what: "Horizontal ground-track distance traveled downrange over the Atlantic from KSC LC-39A along the 72° Apollo 11 launch azimuth, plus felt axial G-load.",
        howToRead:
          "After clearing the LUT tower, the roll program aligns Saturn V onto 072° East-Northeast azimuth to inject into a 32.5° prograde orbit.",
        now: `DNR ${formatHudDistance(dnr)} · AZM ${azm}° · ${g.toFixed(2)} G`,
        means:
          dnr < 500
            ? "Vertical rise and tower clearance immediately above KSC Pad 39A."
            : `Tracking ${formatHudDistance(dnr)} downrange over the Atlantic along ${azm}° azimuth at ${g.toFixed(2)} G.`,
        tone,
      };
    }

    if (cell === "THR") {
      const { thrustN, ispSec, localTwr: twr, statusTag } = stats.propulsion;
      const active = thrustN > 500;
      const isOrbit = launch.activeStage === 4;
      const isPadIdle = launch.activeStage === 1 && !launch.holdDownReleased;
      const thrustText = formatThrust(thrustN);
      const badgeLabel = active ? `TWR ${twr.toFixed(2)}` : statusTag;
      const tone: PopupTone = active ? "amber" : isOrbit ? "emerald" : "muted";
      const means = active
        ? `Active ${launch.stageName} cluster generating ${thrustText} at Isp ${ispSec.toFixed(0)} s (Earth TWR ${twr.toFixed(2)}).`
        : isOrbit
          ? "All main engines cut off (SECO-1) — spacecraft stack coasting in Earth parking orbit."
          : isPadIdle
            ? "Saturn V on KSC LC-39A hold-down arms prior to F-1 ignition (0 kN thrust)."
            : "Stage engines cut off during interstage separation / ullage coast.";
      return {
        category: "TELEMETRY",
        title: "SATURN V THRUST & EARTH TWR",
        badge: { label: badgeLabel, tone },
        what: "Combined instantaneous thrust of all burning engines on the active Saturn V stage (MN/kN) and live Earth Thrust-to-Weight Ratio.",
        howToRead:
          "S-IC lifts off at 33.85 MN (TWR ~1.17) rising to ~38.7 MN in vacuum; S-II fires at 5.12 MN; S-IVB fires at 1.00 MN until SECO-1.",
        now: `${thrustText} (${launch.stageName} · ${launch.enginesActive}/${launch.enginesTotal} eng) · Earth TWR ${twr.toFixed(2)}`,
        means,
        tone,
      };
    }

    if (cell === "FUEL") {
      const {
        propellantPct: pct,
        propellantKg: propKg,
        remainingDeltaVMps: stageDv,
      } = stats.propulsion;
      const low = launch.activeStage < 4 && pct < 15;
      const crit = launch.activeStage < 4 && pct < 5;
      const tone: PopupTone = crit ? "crimson" : low ? "amber" : "emerald";
      const massText = formatMass(propKg);
      return {
        category: "TELEMETRY",
        title: `${launch.stageName} STAGE PROPELLANT & ΔV`,
        badge: { label: `${pct.toFixed(1)}%`, tone },
        what: "Remaining propellant percentage and Tsiolkovsky ΔV budget for the currently active Saturn V propulsion stage.",
        howToRead:
          "Depletes from 100% down to staging cutoff on S-IC (RP-1/LOX) and S-II (LH₂/LOX). S-IVB retains ~60% propellant in orbit for Translunar Injection (TLI).",
        now: `${launch.stageName}: ${pct.toFixed(1)}% (${massText}) · ΔV ${Math.round(stageDv)} m/s`,
        means:
          launch.activeStage === 4
            ? `S-IVB parked in Earth orbit with ${massText} LH₂/LOX reserved for the TLI burn.`
            : crit
              ? `Approaching ${launch.stageName} propellant depletion — stage separation imminent.`
              : `${massText} of ${launch.stageName} propellant remaining (~${Math.round(stageDv)} m/s ΔV).`,
        tone,
      };
    }

    // ORB in Launch mode
    const apText = formatApsisLabel(stats.apoapsisM, "Ap", stats.orbitRegime);
    const peText = formatApsisLabel(stats.periapsisM, "Pe", stats.orbitRegime);
    const incText =
      stats.inclinationDeg !== null
        ? `${stats.inclinationDeg.toFixed(1)}° ${stats.isRetrograde ? "RET" : "PRO"}`
        : "---";
    const onPad = stats.isSurface;
    const tone: PopupTone = onPad ? "muted" : stats.isSuborbital ? "amber" : "emerald";
    return {
      category: "TELEMETRY",
      title: "OSCULATING EARTH ORBIT (Ap / Pe / INC)",
      badge: {
        label: onPad ? "PAD 39A" : stats.isSuborbital ? "SUBORBITAL" : "ORBITAL",
        tone,
      },
      what: "Instantaneous two-body Keplerian Earth orbit computed from Saturn V's geocentric inertial position and velocity: Apoapsis (Ap), Periapsis (Pe), and equatorial Inclination (INC).",
      howToRead:
        "During ascent Pe starts SUB (below Earth's surface) while Ap climbs toward 185 km. At S-IVB SECO-1 both Ap and Pe converge near 185 km at 32.5° PRO.",
      now: onPad
        ? "KSC PAD LC-39A · 28.608° N, 80.604° W"
        : `Ap ${apText} · Pe ${peText} · INC ${incText}`,
      means: onPad
        ? "Saturn V standing on KSC Launch Complex 39A hold-down arms prior to liftoff."
        : stats.isSuborbital
          ? "Powered ascent trajectory still suborbital — J-2 stages continue raising periapsis above Earth's atmosphere."
          : `Closed Earth parking orbit established (${incText}) — periapsis clear of Earth's atmosphere!`,
      tone,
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
    const { thrustN, localTwr: twr } = stats.propulsion;
    const active = thrustN > 50;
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
      now: `${formatThrust(thrustN)}  ·  Lunar TWR ${twr.toFixed(2)}`,
      means,
      tone,
    };
  }

  if (cell === "FUEL") {
    const { propellantPct: pct, propellantKg, remainingDeltaVMps } = stats.propulsion;
    const dv = Math.round(remainingDeltaVMps);
    const low = vehicle.propellant.lowLevelLight || pct < 10;
    const crit = pct < 3;
    const tone: PopupTone = crit ? "crimson" : low ? "amber" : "emerald";
    let means: string;
    if (crit) {
      means = `Critical propellant reserve (${dv} m/s ΔV left) — land immediately or risk descent engine depletion.`;
    } else if (low) {
      means = `Low-level propellant regime (${dv} m/s ΔV, ~${Math.round(vehicle.propellant.hoverSecondsRemaining)} s hover) — historical Apollo 11 landed with ~25–45 s remaining.`;
    } else {
      means = `Healthy DPS propellant reserve (${formatMass(propellantKg)} / ${dv} m/s ΔV via Tsiolkovsky rocket equation).`;
    }
    return {
      category: "TELEMETRY",
      title: "DPS PROPELLANT & REMAINING ΔV",
      badge: { label: crit ? "CRITICAL" : low ? "LOW LEVEL" : "NOMINAL", tone },
      what: "Remaining Descent Stage Aerozine-50 / N₂O₄ propellant percentage and theoretical remaining ΔV computed via the Tsiolkovsky equation (Isp ≈ 311 s).",
      howToRead:
        "Emerald = comfortable margin, amber (<10%) = low-level caution light, crimson (<3%) = Bingo fuel.",
      now: `${pct.toFixed(1)}% (${formatMass(propellantKg)}) · ΔV ${dv} m/s`,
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
  surfaceSpanM: number | null = null,
  stageId: MissionStageId = "POWERED_DESCENT"
): PopupContent {
  const meta = getStageUiMeta(stageId);
  const distText = formatCameraDistance(cameraState.distanceM);
  const modeText = formatCameraModeCaption(cameraState.mode, stageId);
  const surfText = surfaceSpanM !== null ? formatCameraDistance(surfaceSpanM) : null;
  const vehicleName = meta.vehicleFullName;
  const surfaceName = meta.surfaceName;
  return {
    category: "VIEWPORT",
    title: "DYNAMIC 3D VIEWPORT SCALE BAR",
    badge: { label: `${metrics.label} ${refPlane}`, tone: "cyan" },
    what: `Visual ruler showing the exact real-world length of the cyan bracket at the camera's focus plane (at ${vehicleName} or on ${surfaceName}), plus its projected span on the surface below.`,
    howToRead: `CAM shows how far the camera sits from the focused target. When ${vehicleName} is airborne, SURF ≈ tells you how wide the exact same bracket spans down on ${surfaceName}.`,
    now: surfText
      ? `${metrics.label} (${refPlane}) · CAM ${distText} · SURF ≈${surfText}`
      : `${metrics.label} (${refPlane}) · ${modeText} CAM ${distText}`,
    means: surfText
      ? `One bracket width measures ${metrics.label} at ${vehicleName} (${distText} from camera), and projects to ≈${surfText} down on ${surfaceName} below.`
      : `At ${distText} camera distance (${cameraState.fovDeg.toFixed(0)}° FOV), one bracket width spans exactly ${metrics.label} at ${refPlane.toLowerCase()}.`,
    tone: "cyan",
  };
}

export function buildCrewBannerPopup(
  callout: CrewTapeEvent | null,
  stageId?: MissionStageId,
  commBlackout = false
): PopupContent {
  const isBlackout = !callout && stageId === "TEI_REENTRY_SPLASHDOWN" && commBlackout;
  return {
    category: "MISSION",
    title:
      callout?.speaker === "PAO"
        ? "APOLLO 11 LAUNCH COUNTDOWN"
        : "APOLLO 11 AIR-TO-GROUND VOICE LOOP",
    badge: {
      label: callout ? callout.speaker : isBlackout ? "BLACKOUT" : "STANDBY",
      tone: isBlackout ? "crimson" : callout?.highlight ? "amber" : "cyan",
    },
    what:
      callout?.speaker === "PAO"
        ? "Jack King, NASA’s public affairs officer at Kennedy Space Center, calls the Apollo 11 countdown and liftoff."
        : "NASA Apollo 11 radio from the crew, CAPCOM and Mission Control (FLIGHT), restored by Apollo in Real Time. SIM marks written dialogue for other flight events.",
    howToRead: callout?.id.startsWith("radio-countdown-")
      ? "The countdown follows the pad clock. At speeds other than 1×, the count continues in captions only."
      : "Live flight events start each recording. The time shows when the line began in this flight. Voices play at normal speed during time warp. Captions remain visible when muted.",
    now: callout
      ? `${callout.getLabel} · ${callout.speaker}`
      : isBlackout
        ? "S-BAND PLASMA IONIZATION — LOS"
        : "CHANNEL OPEN — STANDBY",
    means: callout
      ? `Latest callout “${callout.text}”`
      : isBlackout
        ? "Ionized hypersonic bow-shock plasma blocks S-band radio contact with Houston until deceleration drops below ~Mach 10."
        : "No active transmission right now; callouts will appear automatically at key mission milestones.",
    tone: isBlackout ? "crimson" : callout?.highlight ? "amber" : "cyan",
  };
}

export function buildInspectorTabPopup(
  tab: InspectorTab,
  activeTab: InspectorTab,
  stageId: MissionStageId = "POWERED_DESCENT"
): PopupContent {
  const { popupCopy } = getStageUiMeta(stageId);
  const isActive = tab === activeTab;
  if (tab === "AGC") {
    return {
      category: "AGC CORE",
      title: "AGC CORE PROCESS INSPECTOR",
      badge: { label: isActive ? "OPEN" : "TAB", tone: isActive ? "cyan" : "muted" },
      what: popupCopy.agcTabWhat,
      howToRead: popupCopy.agcTabRead,
      now: isActive ? "ACTIVE INSPECTOR TAB" : "CLICK TO INSPECT AGC CORE",
      means: isActive
        ? "Currently displaying live Block II CPU registers, trace, and I/O bus."
        : "Switch to inspect the live opcode execution and hardware channels.",
      tone: isActive ? "cyan" : "muted",
    };
  }
  if (tab === "MESSAGES") {
    return {
      category: "MISSION",
      title: "MESSAGES FROM MISSION CONTROL",
      badge: { label: isActive ? "OPEN" : "TAB", tone: isActive ? "cyan" : "muted" },
      what: "The messages that have reached the spacecraft by radio. The most important are PADs: lists of numbers for one engine burn, which the crew keys into the computer.",
      howToRead:
        "The message to act on comes first, with the time left and the keys to press in order. Nothing appears while it is still on its way or blocked by the Moon.",
      now: isActive ? "ACTIVE INSPECTOR TAB" : "CLICK TO READ THE MESSAGES",
      means: "In AUTO the scripted crew keys the numbers in. In MANUAL that is up to you.",
      tone: isActive ? "cyan" : "muted",
    };
  }
  if (tab === "GUIDANCE") {
    return {
      category: "GUIDANCE",
      title: popupCopy.guidanceTabTitle,
      badge: { label: isActive ? "OPEN" : "TAB", tone: isActive ? "cyan" : "muted" },
      what: popupCopy.guidanceTabWhat,
      howToRead: popupCopy.guidanceTabRead,
      now: isActive ? "ACTIVE INSPECTOR TAB" : "CLICK TO INSPECT GUIDANCE",
      means: isActive
        ? popupCopy.guidanceTabMeans
        : "Switch to inspect autopilot control laws and inertial sensor telemetry.",
      tone: isActive ? "cyan" : "muted",
    };
  }
  return {
    category: "VEHICLE",
    title: "VEHICLE & 6-DOF PHYSICS INSPECTOR",
    badge: { label: isActive ? "OPEN" : "TAB", tone: isActive ? "cyan" : "muted" },
    what: popupCopy.vehicleTabWhat,
    howToRead: popupCopy.vehicleTabRead,
    now: isActive ? "ACTIVE INSPECTOR TAB" : "CLICK TO INSPECT 6-DOF VEHICLE",
    means: isActive
      ? popupCopy.vehicleTabMeans
      : "Switch to inspect physical spacecraft propulsion, mass, and dynamics.",
    tone: isActive ? "cyan" : "muted",
  };
}
