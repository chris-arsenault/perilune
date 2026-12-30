import {
  programAlarmMeaning,
  RAD_TO_DEG,
  type ControlMode,
  type DpsState,
  type DskyKey,
  type DskyLamps,
  type DskyState,
  type ImuState,
  type KlumppState,
  type MissionStageId,
  type OperationMode,
  type PerturbationConfig,
  type Vec3,
} from "../contracts";
import { formatControlMode, formatOctal, formatRadAsDeg, formatSigned, safeFinite } from "./format";
import type { PopupContent, PopupTone } from "./observatoryPopupContext";
import { getStageUiMeta } from "./stageRegistry";

/* ============================================================================
 * DSKY Panel Popups
 * ============================================================================ */

const LAMP_DOCS: Record<
  keyof DskyLamps,
  {
    title: string;
    what: string;
    read: string;
    litMeaning: string;
    darkMeaning: string;
    litTone: PopupTone;
  }
> = {
  compActy: {
    title: "COMP ACTY (COMPUTER ACTIVITY)",
    what: "Green annunciator driven directly by AGC hardware indicating the CPU is actively executing flight software jobs.",
    read: "Flickers continuously during active flight; goes dark only in standby or hardware halt.",
    litMeaning: "Block II AGC is actively cycling through navigation, guidance, and DAP tasks.",
    darkMeaning: "CPU activity pulse is currently idle or paused.",
    litTone: "emerald",
  },
  uplinkActy: {
    title: "UPLINK ACTY",
    what: "Lights while Mission Control is typing data into Eagle's computer by radio, such as its position and the landing site.",
    read: "Leave the keys alone while it is lit. It stays dark for messages the crew keys in, and for Columbia's computer, which this simulator loads in one go.",
    litMeaning: "Data from Mission Control is going into the computer now.",
    darkMeaning: "No data is coming in from the ground.",
    litTone: "cyan",
  },
  noAtt: {
    title: "NO ATT (NO ATTITUDE)",
    what: "Warns that the Inertial Measurement Unit (IMU) stable platform has lost alignment or is slewing to a new reference.",
    read: "Must remain dark throughout active flight so guidance has a valid inertial attitude frame.",
    litMeaning:
      "IMU attitude reference is invalid or coarse-aligning — guidance cannot trust gimbal angles.",
    darkMeaning: "IMU stable member is aligned and providing valid attitude to the AGC.",
    litTone: "amber",
  },
  stby: {
    title: "STBY (STANDBY)",
    what: "Indicates the AGC is in low-power standby mode with main processing halted to conserve spacecraft power.",
    read: "Always dark during active mission operations.",
    litMeaning: "Computer is in low-power standby — flight programs are halted.",
    darkMeaning: "Computer is fully powered and running active flight software.",
    litTone: "amber",
  },
  keyRel: {
    title: "KEY REL (KEY RELEASE)",
    what: "Signals that an internal AGC program wants control of the DSKY display currently held by an astronaut or alarm readout.",
    read: "Press the KEY REL key to release the display back to the active flight program (automated in AUTO mode).",
    litMeaning:
      "Display contention active — press KEY REL to restore the live flight telemetry display.",
    darkMeaning: "Active flight program has clean control of the DSKY display.",
    litTone: "amber",
  },
  oprErr: {
    title: "OPR ERR (OPERATOR ERROR)",
    what: "Flashes when an astronaut enters an invalid Verb, Noun, or out-of-sequence keystroke on the DSKY keypad.",
    read: "Press RSET to clear the error and re-enter the intended Verb/Noun sequence.",
    litMeaning: "Last DSKY key sequence was rejected by PINBALL — press RSET to clear.",
    darkMeaning: "No operator keypad entry errors.",
    litTone: "amber",
  },
  alt: {
    title: "ALT (ALTITUDE DATA CAUTION)",
    what: "Amber caution lamp indicating the Landing Radar cannot provide valid range/altitude data to the AGC.",
    read: "Expected early in P63 above ~12 km before radar lock; should extinguish once Eagle descends into radar lock range.",
    litMeaning:
      "Landing Radar altitude is currently unlocked — AGC is propagating altitude inertially via IMU.",
    darkMeaning: "Landing Radar altitude data is valid and available to the AGC.",
    litTone: "amber",
  },
  temp: {
    title: "TEMP (IMU TEMPERATURE)",
    what: "Warns if the IMU stable-member gyro heaters drift outside their precision 54 °C thermal band.",
    read: "Should stay dark; overheating degrades gyro drift stability.",
    litMeaning: "IMU thermal control out of nominal temperature band.",
    darkMeaning: "IMU stable platform temperature is nominal.",
    litTone: "amber",
  },
  gimbalLock: {
    title: "GIMBAL LOCK WARNING",
    what: "Critical red warning that the 3-gimbal IMU middle axis is approaching ±70° (mechanical lock occurs at ±85°).",
    read: "If lit, immediately pitch/roll away from the red ±70° zone on the FDAI 8-Ball to avoid tumbling the IMU.",
    litMeaning: "Middle gimbal angle exceeds ±70° — danger of losing inertial attitude reference!",
    darkMeaning: "All three IMU gimbals are safely clear of the ±70° gimbal-lock zone.",
    litTone: "crimson",
  },
  prog: {
    title: "PROG (PROGRAM ALARM)",
    what: "Amber warning that the AGC Executive detected a software fault or resource overflow (such as Apollo 11's famous 1202 or 1201 alarms).",
    read: "Check R1 or the header alarm badge for the 4-digit octal alarm code; press RSET or KEY REL after confirming GO.",
    litMeaning: "AGC Program Alarm logged — software executed a protective BAILOUT restart.",
    darkMeaning: "No active AGC software program alarms.",
    litTone: "amber",
  },
  restart: {
    title: "RESTART (HARDWARE/SW RESTART)",
    what: "Red indicator that the AGC executed an automatic hardware or software warm restart (BAILOUT) to recover from an overload or fault.",
    read: "Because Apollo flight software uses restart-protected phasing tables, high-priority guidance and DAP resume seamlessly in milliseconds.",
    litMeaning:
      "AGC warm restart just occurred — critical guidance tasks resumed while lower-priority displays reset.",
    darkMeaning: "No restart in progress; Executive running smoothly.",
    litTone: "crimson",
  },
  tracker: {
    title: "TRACKER (RADAR / OPTICS FAULT)",
    what: "Indicates a Rendezvous Radar or optical tracker fault — notably triggered during Apollo 11 when the RR switch was left in SLEW.",
    read: "When lit alongside PROG/RESTART, suspect Rendezvous Radar cycle-stealing interrupts.",
    litMeaning: "Radar/tracker interface anomaly detected.",
    darkMeaning: "Tracker interface nominal.",
    litTone: "amber",
  },
  vel: {
    title: "VEL (VELOCITY DATA CAUTION)",
    what: "Amber caution lamp indicating the 3-beam Landing Radar Doppler velocity channels are unlocked.",
    read: "Lit early in P63 until antenna tilt and altitude bring ground echoes into lock; clears during approach.",
    litMeaning:
      "Landing Radar Doppler velocity is unlocked — AGC is relying on IMU PIPA integration.",
    darkMeaning: "Landing Radar 3-axis Doppler velocity is locked and healthy.",
    litTone: "amber",
  },
};

export function buildDskyLampPopup(key: keyof DskyLamps, lit: boolean): PopupContent {
  const doc = LAMP_DOCS[key];
  return {
    category: "DSKY",
    title: doc.title,
    badge: { label: lit ? "LIT" : "DARK", tone: lit ? doc.litTone : "muted" },
    what: doc.what,
    howToRead: doc.read,
    now: lit ? "ILLUMINATED" : "OFF",
    means: lit ? doc.litMeaning : doc.darkMeaning,
    tone: lit ? doc.litTone : "muted",
  };
}

export function buildDskyAlarmBadgePopup(dsky: DskyState): PopupContent {
  const hasAlarm = dsky.alarmCode !== null;
  const codeOct = hasAlarm ? formatOctal(dsky.alarmCode!, 4) : "NONE";
  let codeExplain = "All Executive core sets and waitlists are operating normally.";
  if (dsky.alarmCode === 0o1202) {
    codeExplain =
      "Alarm 1202 = Executive Overflow (no vacant Core Sets). Caused by Rendezvous Radar SLEW interrupts; AGC safely warm-restarts high-priority guidance.";
  } else if (dsky.alarmCode === 0o1201) {
    codeExplain =
      "Alarm 1201 = Executive Overflow (no vacant VAC areas). Same RR cycle-stealing root cause; guidance remains GO.";
  } else if (dsky.alarmCode !== null) {
    const { name, detail } = programAlarmMeaning(dsky.alarmCode);
    codeExplain = `Alarm ${codeOct} = ${name}. ${detail}`;
  }
  return {
    category: "DSKY",
    title: "AGC PROGRAM ALARM STATUS",
    badge: {
      label: hasAlarm ? `ALARM ${codeOct}` : "NOMINAL",
      tone: hasAlarm ? "crimson" : "emerald",
    },
    what: "Reports the active 4-digit octal Apollo Program Alarm code and cumulative restart/alarm count from the AGC Executive.",
    howToRead:
      "1202 = Core Set overflow, 1201 = VAC overflow, 1410 = no guidance solution, 1703 = ignition time unusable. In AUTO mode, the crew presses KEY REL ~1.6 s later; in MANUAL, press KEY REL or RSET.",
    now: hasAlarm
      ? `ACTIVE ALARM ${codeOct} (TOTAL #${dsky.alarmCount})`
      : `NOMINAL (TOTAL #${dsky.alarmCount})`,
    means: codeExplain,
    tone: hasAlarm ? "crimson" : "emerald",
  };
}

const PROG_MEANINGS: Record<string, string> = {
  "00": "P00 CMC Idling / Translunar Coast — Block II CMC Colossus primary coast mode with Passive Thermal Control (PTC) roll across Earth–Moon 3-body space.",
  "11": "P11 Earth Orbit Insertion Monitor — Block II CMC Colossus monitors Saturn V ascent on its own IMU while IBM LVDC steers (and takes over as CMC BACKUP in MANUAL).",
  "12": "P12 Powered Ascent Guidance — Block II LGC Luminary primary guidance for pyrotechnic staging, vertical rise, pitchover, and RS-18 APS lunar orbit insertion from Tranquility Base.",
  "15": "P15 Translunar Injection Monitor — Block II CMC Colossus monitors the IBM LVDC-steered S-IVB J-2 burn (and takes over as CMC BACKUP in MANUAL).",
  "20": "P20 Universal / Rendezvous Tracking — on CMC Colossus, translates crew hand-controller inputs into SM RCS firings for TD&E docking; on LGC Luminary, points Eagle's Rendezvous Radar at Columbia and updates Eagle's state vector.",
  "30": "P30 External Delta-V — targets all keyed main-engine burns (MCC-2, LOI-1, LOI-2, DOI, TEI, MCC-5) from Mission Control PADs (N33 ignition time, N22 gimbal attitude, N81 burn ΔV).",
  "32": "P32 Concentric Sequence Initiation (CSI) — works out the horizontal burn that will put Columbia 26.6° above the horizon at the planned TPI time.",
  "33": "P33 Constant Delta Height (CDH) — works out the burn that keeps Eagle a constant height below Columbia.",
  "34": "P34 Terminal Phase Initiation (TPI) — finds when Columbia will stand 26.6° above the horizon, and the burn that meets her 130° further round the Moon.",
  "35": "P35 Transfer Phase Midcourse (TPM) — works out small corrections on the way to Columbia. The crew flies the braking and the docking by hand.",
  "40": "P40 SPS / DPS Thrusting — Block II AGC primary main-engine burn guidance for MCC-2, far-side LOI-1 lunar capture, Descent Orbit Insertion (DOI), and far-side Trans-Earth Injection (TEI).",
  "41": "P41 RCS Thrusting — turns Eagle and makes the burn that P32 to P35 worked out, after the crew answers V99 with PROCEED.",
  "61": "P61 Entry Preparation — Block II CMC Colossus entry readiness check, CM-RCS pressurization, and Service Module separation preparation.",
  "62": "P62 CM/SM Separation & Pre-Entry Maneuver — holds the separation attitude while the crew throw the CM/SM SEP switches, then turns CM-107 blunt AVCOAT heat-shield forward on its 12 CM-RCS jets.",
  "63": "P63 Powered Descent Braking — Block II LGC Luminary full-throttle orbital deceleration down to High Gate.",
  "64": "P64 Approach Phase — pitched upright for LPD visual target inspection toward Tranquility Base.",
  "65": "P65 Automatic Landing — fully automated LGC vertical descent and drift nulling.",
  "66": "P66 Terminal Manual ROD — crew controls lateral tilt and ±1 ft/s descent-rate clicks.",
  "67": "P67 Entry Final Phase — Block II CMC Colossus terminal lifting bank-angle range control guiding CM-107 toward the Pacific Recovery Zone (USS Hornet CV-12).",
  "68": "P68 Landing Confirmation — engine shut down on the lunar surface.",
  "70": "P70 DPS Abort — aborting descent back to lunar orbit.",
  "71": "P71 APS Abort — ascent stage emergency orbit insertion.",
};

const REENTRY_PROG_MEANINGS: Record<string, string> = {
  "00": "P00 CMC Idling / Transearth Coast — Block II CMC Colossus primary coast mode with Passive Thermal Control (PTC) roll across Earth–Moon return space.",
  "30": "P30 External Delta-V — targets far-side Trans-Earth Injection (TEI) or MCC-5 return midcourse correction.",
  "40": "P40 SPS Thrusting — Block II CMC Colossus primary AJ10-137 SPS burn guidance for far-side Trans-Earth Injection (TEI) and MCC-5 return trim.",
  "61": "P61 Entry Preparation — CMC Colossus pre-entry checklist, 12-jet CM-RCS activation, and entry corridor verification.",
  "62": "P62 CM/SM Separation — holds the separation attitude from the PAD. The crew throw the CM/SM SEP switches about 14 minutes before Entry Interface, then the CMC turns CM-107 blunt AVCOAT heat shield forward.",
  "63": "P63 Entry Initialization — acquires 400,000 ft Entry Interface (121.92 km), senses 0.05 G atmospheric drag onset, and commands initial lifting bank attitude.",
  "64": "P64 Post-0.05 G Entry Guidance — active hypersonic lifting bank-angle guidance capping peak deceleration near ~6.5 G through ~2,700 K AVCOAT plasma heating.",
  "65": "P65 Entry Upcontrol Phase — damps skip-out lofting to keep CM-107 cleanly inside Earth's capture corridor.",
  "66": "P66 Entry Ballistic — the coasting phase of a long skip entry. This CMC does not carry it, because the planned entry never leaves the atmosphere.",
  "67": "P67 Entry Final Phase — terminal bank-angle range steering toward USS Hornet (CV-12) ahead of 24,000 ft drogue and 10,000 ft main Ringsail deployment.",
};

const VERB_MEANINGS: Record<string, string> = {
  "05": "V05 — Display octal data in R1/R2/R3 (often alarm codes).",
  "06": "V06 — Display decimal data once in R1/R2/R3.",
  "16": "V16 — Continuously monitor decimal data in R1/R2/R3.",
  "25": "V25 — Load data into R1, R2 and R3.",
  "37": "V37 — Change Major Program (follow with program number + ENTR).",
  "42": "V42 — Torque the CMC IMU stable platform by the gyro angles loaded in N93.",
  "50": "V50 — Please perform crew checklist action (flashing Verb/Noun).",
  "99": "V99 — Please enable the engine: PROCEED lets it light.",
};

const NOUN_MEANINGS: Record<string, { desc: string; r1: string; r2: string; r3: string }> = {
  "11": {
    desc: "N11 — CSI Ignition Time loaded via V25 N11 in P32.",
    r1: "Hours",
    r2: "Minutes",
    r3: "Seconds (0.01 s)",
  },
  "22": {
    desc: "N22 — Burn or CM/SM Separation IMU Gimbal Angles loaded via V25 N22 (0.01°).",
    r1: "Roll Gimbal Angle (0.01°)",
    r2: "Pitch Gimbal Angle (0.01°)",
    r3: "Yaw Gimbal Angle (0.01°)",
  },
  "33": {
    desc: "N33 — Burn Ignition or Lunar Liftoff Time loaded via V25 N33.",
    r1: "Hours",
    r2: "Minutes",
    r3: "Seconds (0.01 s)",
  },
  "37": {
    desc: "N37 — TPI Ignition Time loaded via V25 N37 in P32.",
    r1: "Hours",
    r2: "Minutes",
    r3: "Seconds (0.01 s)",
  },
  "40": {
    desc: "N40 — Burn Monitor: Time-to-Ignition / TGO, Velocity-to-be-Gained (Vgo), and Accumulated ΔV.",
    r1: "Time to Ignition / TGO (s)",
    r2: "Velocity-to-be-Gained (Vgo)",
    r3: "Accumulated ΔV (m/s)",
  },
  "60": {
    desc: "N60 — Forward velocity, altitude rate, and altitude.",
    r1: "Forward/Horizontal Speed",
    r2: "Altitude Rate (sink speed)",
    r3: "Computed Altitude AGL",
  },
  "62": {
    desc: "N62 — Earth Orbit Insertion velocity & altitude monitor: Inertial Speed Vi, Altitude Rate Hdot, and Altitude H.",
    r1: "Inertial Speed Vi (m/s)",
    r2: "Altitude Rate Hdot (m/s)",
    r3: "Altitude H (0.1 km)",
  },
  "65": {
    desc: "N65 — Computer Clock (Mission Elapsed Time): Hours, Minutes, and Seconds (0.01 s).",
    r1: "Hours",
    r2: "Minutes",
    r3: "Seconds (0.01 s)",
  },
  "76": {
    desc: "N76 — P12 Lunar Ascent Monitor: Horizontal velocity, radial climb rate, and lunar altitude.",
    r1: "Horizontal Velocity (m/s)",
    r2: "Radial Velocity (m/s)",
    r3: "Lunar Altitude (km)",
  },
  "81": {
    desc: "N81 — Burn ΔV: on LGC rendezvous, forward/right/down (0.1 m/s); on CMC, V25 N81 loads thrust-axis ΔV (0.1 ft/s) and V06/V16 displays Vgo, accumulated ΔV, and Moon range.",
    r1: "ΔV X / Forward (LGC) or Vgo (CMC)",
    r2: "ΔV Y / Right (LGC) or Acc ΔV (CMC)",
    r3: "ΔV Z / Down (LGC) or Moon Range (CMC)",
  },
  "54": {
    desc: "N54 — Rendezvous Monitor: range, range rate and elevation of Columbia, as the LGC knows them.",
    r1: "Range (0.1 km)",
    r2: "Range Rate (0.1 m/s)",
    r3: "Elevation (0.1°)",
  },
  "74": {
    desc: "N74 — Ignition countdown in P12 and P41.",
    r1: "Time to Ignition / Cutoff (s)",
    r2: "Velocity to Gain (0.1 m/s)",
    r3: "Blank",
  },
  "63": {
    desc: "N63 — Braking Phase telemetry (TGO / altitude rate / altitude).",
    r1: "Time-To-Go / Slant Range",
    r2: "Altitude Rate (V↓)",
    r3: "Altitude AGL",
  },
  "64": {
    desc: "N64 — Approach Phase LPD angle, altitude rate, and altitude (or CMC Entry Monitor: G-load, Inertial Velocity, Range-to-Go).",
    r1: "LPD Angle / Time-To-Go",
    r2: "Altitude Rate (V↓)",
    r3: "Altitude AGL",
  },
  "67": {
    desc: "N67 — CMC Entry Final Phase Monitor: Range-to-Go to USS Hornet (km), Altitude (0.1 km), and Speed (m/s).",
    r1: "Range-to-Go to USS Hornet (km)",
    r2: "Altitude (0.1 km)",
    r3: "Speed (m/s)",
  },
  "68": {
    desc: "N68 — Landing telemetry (slant range, TGO, velocity/altitude).",
    r1: "Slant Range to Target",
    r2: "Time-To-Go / Vertical Rate",
    r3: "Altitude / Residual Velocity",
  },
  "93": {
    desc: "N93 — CMC IMU Platform Torquing Angles about X, Y, Z (loaded via V25 N93 in 0.001°, monitored in 0.01° while V42 torques).",
    r1: "X Gyro Torque Angle",
    r2: "Y Gyro Torque Angle",
    r3: "Z Gyro Torque Angle",
  },
  "95": {
    desc: "N95 — S-IVB TLI Injection Velocity-to-be-Gained loaded via V25 N95 (R2 in whole ft/s).",
    r1: "Blank / Zero",
    r2: "Injection Vgo (whole ft/s)",
    r3: "Blank / Zero",
  },
  "09": {
    desc: "N09 — Octal Alarm Codes stored in FAILREG registers.",
    r1: "Latest Octal Alarm Code",
    r2: "Previous Octal Alarm Code",
    r3: "Third Alarm Register",
  },
};

const CISLUNAR_NOUN_MEANINGS: Record<string, { desc: string; r1: string; r2: string; r3: string }> =
  {
    "62": {
      desc: "N62 — Cislunar / Return Navigation Monitor: Speed (m/s), Altitude (km), and Moon Range (100 km).",
      r1: "Speed (m/s)",
      r2: "Altitude (km)",
      r3: "Moon Range (100 km)",
    },
    "81": {
      desc: "N81 — CMC Burn ΔV: V25 N81 loads thrust-axis ΔV (0.1 ft/s); V06/V16 N81 displays Vgo (m/s), accumulated ΔV (m/s), and Moon Range (100 km).",
      r1: "Velocity-to-be-Gained Vgo (m/s)",
      r2: "Accumulated ΔV (m/s)",
      r3: "Moon Range (100 km)",
    },
  };

const REENTRY_NOUN_MEANINGS: Record<string, { desc: string; r1: string; r2: string; r3: string }> =
  {
    "62": CISLUNAR_NOUN_MEANINGS["62"],
    "64": {
      desc: "N64 — CMC Entry Monitor: Sensed Drag Deceleration (G), Inertial Velocity (Vi), and Range-to-Go to Splashdown.",
      r1: "Sensed Drag Deceleration (G)",
      r2: "Inertial Velocity Vi (m/s)",
      r3: "Range-to-Go to Hornet (km)",
    },
    "67": {
      desc: "N67 — CMC Entry Final Phase Monitor: Range-to-Go to USS Hornet (km), Altitude (0.1 km), and Speed (m/s).",
      r1: "Range-to-Go to USS Hornet (km)",
      r2: "Altitude (0.1 km)",
      r3: "Speed (m/s)",
    },
    "81": CISLUNAR_NOUN_MEANINGS["81"],
  };

export function buildDskyDisplayPopup(
  field: "PROG" | "VERB" | "NOUN" | "R1" | "R2" | "R3",
  dsky: DskyState,
  stageId?: MissionStageId
): PopupContent {
  const prog = dsky.prog.trim();
  const verb = dsky.verb.trim();
  const noun = dsky.noun.trim();
  const isLaunch = stageId ? getStageUiMeta(stageId).capabilities.hasAero : false;
  const isCislunar = stageId ? getStageUiMeta(stageId).capabilities.hasCislunar : false;
  const isLunarAscent = stageId ? getStageUiMeta(stageId).capabilities.hasAscent : false;
  const isReentry = stageId ? getStageUiMeta(stageId).capabilities.hasReentry : false;
  const nounInfo =
    (isReentry
      ? REENTRY_NOUN_MEANINGS[noun]
      : isCislunar
        ? CISLUNAR_NOUN_MEANINGS[noun]
        : undefined) ?? NOUN_MEANINGS[noun];

  if (field === "PROG") {
    return {
      category: "DSKY",
      title: "PROG (MAJOR PROGRAM NUMBER)",
      badge: { label: prog ? `P${prog}` : "IDLE", tone: "emerald" },
      what: isLaunch
        ? "Two-digit electroluminescent code showing Block II CMC Colossus running P11 Earth Orbit Insertion Monitor on its own IMU while IBM LVDC steers Saturn V (and taking over as CMC BACKUP in MANUAL)."
        : isReentry
          ? "Two-digit electroluminescent code showing which Return & Atmospheric Entry program is currently executing inside Block II CMC Colossus (P40 TEI/MCC-5, P00 Transearth Coast, P61 Entry Prep, P62 CM/SM Sep, P63 Entry Init, P64 Entry Guid, P67 Final Phase)."
          : isCislunar
            ? "Two-digit electroluminescent code showing which cislunar/lunar-orbit flight program is currently executing (P15 TLI Monitor, P20 TD&E / Lunar Orbit, P00 Coast & PTC, P30/P40 MCC, LOI-1 & DOI)."
            : isLunarAscent
              ? "Two-digit electroluminescent code showing which Lunar Ascent & Rendezvous program is currently executing inside Block II LGC Luminary (P12 Powered Ascent, P32 CSI, P33 CDH, P34 TPI, P35 midcourse correction, P41 burns)."
              : "Two-digit electroluminescent code showing which Apollo flight program is currently executing inside Block II LGC Luminary (P63 Braking, P64 Approach, P65 Auto Land, P66 Manual ROD, P68 Touchdown).",
      howToRead: isLaunch
        ? "Saturn V Launch runs P11 (EOI Monitor) from Pad 39A through S-IC/S-II/S-IVB staging into 185 km Earth Parking Orbit, then hands off into P15 TLI Monitor."
        : isReentry
          ? "Earth Return progresses P40 (Far-Side TEI SPS) → P00 (Transearth Coast & MCC-5) → P61/P62 (Entry Prep & SM Jettison) → P63 (400,000 ft EI) → P64 (Hypersonic Entry Guidance) → P67 (Final Phase & Chutes)."
          : isCislunar
            ? "Cislunar flight progresses P15 (S-IVB TLI Monitor while LVDC steers) → P20 (CMC Primary TD&E Docking) → P00 (Translunar Coast & PTC) → P40 (MCC-2 / LOI-1) → P20/P30/P40 (Lunar Orbit, LM Undocking & DOI)."
            : isLunarAscent
              ? "Lunar Ascent progresses P12 (RS-18 APS Powered Ascent) → P32 (CSI) → P33 (CDH) → P34 (26.6° TPI) → P35 (midcourse corrections), with P20 tracking between and P41 making each burn. The crew flies the last 10 km."
              : "Lunar Powered Descent progresses P63 (Braking) → P64 (Approach) → P65/P66 (Terminal Landing) → P68 (Landed).",
      now: prog ? `PROG ${prog}` : "BLANK",
      means:
        (isReentry ? REENTRY_PROG_MEANINGS[prog] : undefined) ??
        PROG_MEANINGS[prog] ??
        (prog ? `Executing AGC Program P${prog}.` : "No active major program displayed."),
      tone: "emerald",
    };
  }

  if (field === "VERB") {
    return {
      category: "DSKY",
      title: "VERB (ACTION CODE)",
      badge: {
        label: dsky.verbNounFlash ? "FLASHING" : verb ? `V${verb}` : "--",
        tone: dsky.verbNounFlash ? "amber" : "emerald",
      },
      what: "Two-digit 'action' code in Apollo's Verb-Noun command language (e.g., V06 = Display, V16 = Monitor Live, V37 = Change Program).",
      howToRead:
        "Flashing VERB/NOUN asks the crew for confirmation (PRO) or attention (such as a Program Alarm).",
      now: verb ? `VERB ${verb}${dsky.verbNounFlash ? " (FLASHING)" : ""}` : "BLANK",
      means:
        VERB_MEANINGS[verb] ??
        (verb ? `Active DSKY action code V${verb}.` : "Awaiting Verb entry."),
      tone: dsky.verbNounFlash ? "amber" : "emerald",
    };
  }

  if (field === "NOUN") {
    return {
      category: "DSKY",
      title: "NOUN (DATA IDENTIFIER)",
      badge: { label: noun ? `N${noun}` : "--", tone: dsky.verbNounFlash ? "amber" : "emerald" },
      what: "Two-digit 'object' code defining what quantities are currently shown in the three 5-digit registers R1, R2, and R3.",
      howToRead:
        "Read VERB + NOUN together as a sentence: e.g., V06 N64 = 'Display Approach Phase telemetry'.",
      now: noun ? `NOUN ${noun}` : "BLANK",
      means:
        nounInfo?.desc ??
        (noun ? `Displaying telemetry group Noun ${noun}.` : "No active Noun selected."),
      tone: dsky.verbNounFlash ? "amber" : "emerald",
    };
  }

  const reg = field === "R1" ? dsky.r1 : field === "R2" ? dsky.r2 : dsky.r3;
  const formatted = `${reg.sign === " " ? "" : reg.sign}${reg.digits.trim() || "-----"}`;
  const roleLabel =
    field === "R1"
      ? (nounInfo?.r1 ?? "Primary telemetry word")
      : field === "R2"
        ? (nounInfo?.r2 ?? "Secondary telemetry word")
        : (nounInfo?.r3 ?? "Tertiary telemetry word");

  const alarmHint =
    field === "R1" && dsky.alarmCode !== null
      ? ` — Alarm ${formatOctal(dsky.alarmCode, 4)} active`
      : "";

  return {
    category: "DSKY",
    title: `DSKY REGISTER ${field}`,
    badge: { label: noun ? `N${noun}` : field, tone: "emerald" },
    what: `5-digit signed electroluminescent numeric register driven by AGC output channel CH10. Its physical meaning is set by the active NOUN.`,
    howToRead:
      "Plus/minus sign shows decimal data (no sign = octal data like alarm codes or raw memory words).",
    now: `${field} = ${formatted}${alarmHint}`,
    means: noun
      ? `Under N${noun}, ${field} displays: ${roleLabel} (currently ${formatted}).`
      : `Live numeric readout in register ${field}: ${formatted}.`,
    tone: "emerald",
  };
}

const DSKY_KEY_DOCS: Record<DskyKey, { title: string; what: string; read: string }> = {
  VERB: {
    title: "VERB KEY",
    what: "Starts entering a 2-digit Verb action code into the AGC via hardware channel CH15 (KEYRUPT1).",
    read: "Press VERB → two digits → ENTR (for example, VERB 3 7 ENTR to switch programs).",
  },
  NOUN: {
    title: "NOUN KEY",
    what: "Starts entering a 2-digit Noun data code to pick which telemetry registers R1–R3 display.",
    read: "Press NOUN → two digits → ENTR (for example, NOUN 6 8 ENTR).",
  },
  PLUS: {
    title: "PLUS (+) SIGN KEY",
    what: "Prefixes positive decimal data entry when loading values into the AGC.",
    read: "Used before entering positive numeric arguments during data-load Verbs.",
  },
  MINUS: {
    title: "MINUS (−) SIGN KEY",
    what: "Prefixes negative decimal data entry when loading values into the AGC.",
    read: "Used before entering negative numeric arguments during data-load Verbs.",
  },
  CLR: {
    title: "CLR (CLEAR) KEY",
    what: "Clears the currently typed entry register so you can re-key digits without triggering OPR ERR.",
    read: "Press if you mistyped a digit before pressing ENTR.",
  },
  PRO: {
    title: "PRO (PROCEED) KEY",
    what: "Acknowledges a flashing Verb/Noun prompt via hardware channel CH32, telling the AGC to proceed.",
    read: "Historically used by Armstrong & Aldrin to confirm PDI ignition and major mode transitions.",
  },
  KEY_REL: {
    title: "KEY REL (KEY RELEASE) KEY",
    what: "Releases the DSKY display back to the background flight program and clears display contention.",
    read: "Press whenever the KEY REL lamp lights (including after 1202/1201 alarms) to restore live flight telemetry.",
  },
  ENTR: {
    title: "ENTR (ENTER) KEY",
    what: "Commits the typed Verb, Noun, or numeric sequence to PINBALL inside the AGC.",
    read: "Final keystroke of every DSKY command sequence.",
  },
  RSET: {
    title: "RSET (RESET) KEY",
    what: "Extinguishes latched DSKY warning/caution lamps (PROG, RESTART, OPR ERR, TRACKER) once acknowledged.",
    read: "Press after inspecting an alarm code to clear the amber/red warning lamps.",
  },
  "0": {
    title: "DIGIT 0 KEY",
    what: "Sends octal/decimal digit 0 into AGC channel CH15.",
    read: "Use after VERB or NOUN to enter 2-digit codes.",
  },
  "1": {
    title: "DIGIT 1 KEY",
    what: "Sends digit 1 into AGC channel CH15.",
    read: "Use after VERB or NOUN to enter 2-digit codes.",
  },
  "2": {
    title: "DIGIT 2 KEY",
    what: "Sends digit 2 into AGC channel CH15.",
    read: "Use after VERB or NOUN to enter 2-digit codes.",
  },
  "3": {
    title: "DIGIT 3 KEY",
    what: "Sends digit 3 into AGC channel CH15.",
    read: "Use after VERB or NOUN to enter 2-digit codes.",
  },
  "4": {
    title: "DIGIT 4 KEY",
    what: "Sends digit 4 into AGC channel CH15.",
    read: "Use after VERB or NOUN to enter 2-digit codes.",
  },
  "5": {
    title: "DIGIT 5 KEY",
    what: "Sends digit 5 into AGC channel CH15.",
    read: "Use after VERB or NOUN to enter 2-digit codes.",
  },
  "6": {
    title: "DIGIT 6 KEY",
    what: "Sends digit 6 into AGC channel CH15.",
    read: "Use after VERB or NOUN to enter 2-digit codes.",
  },
  "7": {
    title: "DIGIT 7 KEY",
    what: "Sends digit 7 into AGC channel CH15.",
    read: "Use after VERB or NOUN to enter 2-digit codes.",
  },
  "8": {
    title: "DIGIT 8 KEY",
    what: "Sends digit 8 into AGC channel CH15.",
    read: "Use after VERB or NOUN to enter 2-digit codes.",
  },
  "9": {
    title: "DIGIT 9 KEY",
    what: "Sends digit 9 into AGC channel CH15.",
    read: "Use after VERB or NOUN to enter 2-digit codes.",
  },
};

export function buildDskyKeyPopup(
  key: DskyKey,
  operationMode: OperationMode,
  isHighlighted: boolean
): PopupContent {
  const doc = DSKY_KEY_DOCS[key];
  return {
    category: "DSKY",
    title: doc.title,
    badge: {
      label: isHighlighted ? "PRESSED" : operationMode,
      tone: isHighlighted ? "emerald" : operationMode === "AUTO" ? "cyan" : "amber",
    },
    what: doc.what,
    howToRead: doc.read,
    now: isHighlighted
      ? `KEY ${key} ACTIVE (CH15 INTERRUPT)`
      : operationMode === "AUTO"
        ? "READY (AUTO CREW MIRROR)"
        : "READY FOR MANUAL INPUT",
    means:
      operationMode === "AUTO"
        ? "In AUTO mode, keys light up automatically as AutomatedCrew keys real DSKY commands across Launch, Cislunar, Descent, Ascent, and Return — you can still click any key directly."
        : "Click to transmit this authentic 5-bit keycode into the AGC KEYRUPT1 interrupt.",
    tone: isHighlighted ? "emerald" : "cyan",
  };
}

export function buildDskyMacroPopup(kind: "V37E66E" | "KEY_REL" | "RR_OVERLOAD"): PopupContent {
  if (kind === "V37E66E") {
    return {
      category: "DSKY",
      title: "MACRO: VERB 37 ENTR 66 ENTR",
      badge: { label: "P66", tone: "amber" },
      what: "Types the real 7-key Apollo sequence (V-3-7-E-6-6-E) paced at 70 ms per keystroke through CH15 to switch the AGC into Program 66 Manual ROD.",
      howToRead:
        "Watch the keypad flash sequentially just as Buzz Aldrin keyed program changes in flight.",
      now: "READY — 7-KEY SEQUENCE",
      means:
        "Click to command Program 66 (manual attitude + Rate-of-Descent clicks) via genuine DSKY keystrokes.",
      tone: "amber",
    };
  }
  if (kind === "KEY_REL") {
    return {
      category: "DSKY",
      title: "QUICK KEY RELEASE",
      badge: { label: "CH15", tone: "cyan" },
      what: "Transmits a single KEY_REL keystroke into the AGC to clear display contention or restore descent telemetry after an alarm.",
      howToRead: "Same hardware action as the KEY REL button on the 19-key keypad.",
      now: "READY",
      means: "Click to release the DSKY back to the active guidance program.",
      tone: "cyan",
    };
  }
  return {
    category: "DSKY",
    title: "RENDEZVOUS RADAR OVERLOAD",
    badge: { label: "FAULT TEST", tone: "crimson" },
    what: "Lets the Rendezvous Radar steal AGC memory cycles for 2.5 s. Jobs back up until the Executive runs out of room for a new one and restarts.",
    howToRead:
      "Watch core sets and VAC areas fill in AGC CORE. With a V16 monitor display up, core sets run out first (1202); without one, VAC areas do (1201).",
    now: "FAULT INJECTOR ARMED",
    means:
      "Click to test Apollo 11's legendary restart-protected guidance recovery live in mid-flight.",
    tone: "crimson",
  };
}

/* ============================================================================
 * FDAI 8-Ball Popups
 * ============================================================================ */

export function buildFdaiSpherePopup(
  euler: Vec3,
  errDeg: Vec3,
  imu: ImuState | null,
  gimbalLock: boolean,
  stageId: MissionStageId = "POWERED_DESCENT",
  frameTag: "ECI" | "MCI" | "ENU" = "ENU"
): PopupContent {
  const stageMeta = getStageUiMeta(stageId);
  const vehicleName = stageMeta.vehicleFullName;
  const r = formatRadAsDeg(euler[0]);
  const p = formatRadAsDeg(euler[1]);
  const y = formatRadAsDeg(euler[2]);
  const totalErr = Math.hypot(errDeg[0], errDeg[1], errDeg[2]);
  const midGimbalDeg = imu ? Math.abs(safeFinite(imu.gimbalAnglesRad[2], 0) * RAD_TO_DEG) : 0;
  const tone: PopupTone = gimbalLock ? "crimson" : totalErr > 8 ? "amber" : "cyan";
  return {
    category: "ATTITUDE",
    title: "FDAI 8-BALL ATTITUDE INDICATOR",
    badge: { label: gimbalLock ? "GIMBAL LOCK" : "IMU ALIGNED", tone },
    what: `3D wireframe Flight Director Attitude Indicator ('8-Ball') projecting ${vehicleName}'s orientation in the active ${frameTag} reference frame, steering error needles, and P/Q/R rotation rate bars.`,
    howToRead:
      "Cyan equator = reference horizon plane, red dashed ±70° rings = IMU gimbal-lock danger zone. Center the cyan/violet/amber error needles on the white spacecraft reticle.",
    now: `R ${r} · P ${p} · Y ${y}  (ERR ${totalErr.toFixed(1)}° · MID ${midGimbalDeg.toFixed(0)}°)`,
    means: gimbalLock
      ? "CRITICAL: Middle IMU gimbal exceeded ±70° — pitch/roll back out of the red zone immediately!"
      : totalErr < 2.5
        ? `${vehicleName}'s attitude is tightly locked onto the active guidance steering vector.`
        : `${vehicleName} is actively slewing toward the commanded pitch/roll/yaw orientation.`,
    tone,
  };
}

export function buildFdaiMetricsPopup(
  kind: "EULER" | "ERR_RATE",
  euler: Vec3,
  errDeg: Vec3,
  imu: ImuState | null,
  stageId: MissionStageId = "POWERED_DESCENT",
  frameTag: "ECI" | "MCI" | "ENU" = "ENU"
): PopupContent {
  const stageMeta = getStageUiMeta(stageId);
  const vehicleName = stageMeta.vehicleFullName;
  const { capabilities } = stageMeta;
  const rates = imu?.bodyRatesRadPerSec ?? [0, 0, 0];
  const pDeg = safeFinite(rates[0], 0) * RAD_TO_DEG;
  const qDeg = safeFinite(rates[1], 0) * RAD_TO_DEG;
  const rDeg = safeFinite(rates[2], 0) * RAD_TO_DEG;

  if (kind === "EULER") {
    const frameBadge =
      frameTag === "ECI" ? "EARTH INERTIAL" : frameTag === "MCI" ? "MOON INERTIAL" : "LOCAL HORIZ";
    const frameDesc =
      frameTag === "ECI"
        ? "Earth-Centered Inertial (ECI) reference frame"
        : frameTag === "MCI"
          ? "Moon-Centered Inertial (MCI) reference frame"
          : capabilities.hasAero
            ? "KSC Pad 39A local East-North-Up (ENU) horizon plane"
            : capabilities.hasReentry
              ? "Pacific Recovery Zone East-North-Up (ENU) horizon plane"
              : "local lunar East-North-Up (ENU) horizontal plane";
    const howToRead = capabilities.hasAero
      ? "On Pad 39A Saturn V stands vertical, executes the 72° roll program after tower clear, and pitches gradually toward the Atlantic horizon during gravity turn and IGM."
      : capabilities.hasCislunar
        ? "Tracks inertial pointing across S-IVB TLI prograde, 180° TD&E turnaround, PTC barbecue roll, far-side retrograde LOI-1, and DOI."
        : capabilities.hasAscent
          ? "Eagle lifts off vertically from Tranquility Base, pitches downrange toward the lunar horizon under P12, then aligns nose-to-nose with Columbia for docking."
          : capabilities.hasReentry
            ? "Tracks retrograde TEI alignment, blunt-heat-shield-forward SM separation, and lifting bank-angle roll reversals during hypersonic reentry."
            : "During P63 braking, Eagle flies nearly horizontal (pitched back for braking). At P64 High Gate it pitches upright near 0° for landing.";
    const pitchDeg = Math.abs(euler[1] * RAD_TO_DEG);
    const means = capabilities.hasReentry
      ? frameTag === "ENU"
        ? `${vehicleName} is oriented in Pacific Recovery ENU — roll angle modulates the hypersonic lift vector for range and G-load control.`
        : `${vehicleName} is tracking its Earth-inertial return attitude across TEI, Transearth Coast, and SM separation.`
      : capabilities.hasCislunar
        ? `${vehicleName} is maintaining its Earth–Moon inertial attitude for the active cislunar flight phase.`
        : capabilities.hasAero
          ? pitchDeg < 18
            ? `${vehicleName} is near vertical / early climb alignment.`
            : `${vehicleName} is pitched downrange along the eastward orbital insertion trajectory.`
          : capabilities.hasAscent
            ? frameTag === "MCI"
              ? `${vehicleName} is tracking selenocentric inertial attitude for coelliptic rendezvous and docking.`
              : `${vehicleName} is pitching along the P12 powered lunar ascent trajectory.`
            : pitchDeg < 18
              ? `${vehicleName} is upright — descent engine pointed downward toward the lunar surface.`
              : `${vehicleName} is pitched into a braking/approach attitude to kill horizontal orbital velocity.`;

    return {
      category: "ATTITUDE",
      title: `EULER ATTITUDE ANGLES (${frameTag})`,
      badge: { label: frameBadge, tone: "cyan" },
      what: `${vehicleName} Roll, Pitch, and Yaw orientation relative to the ${frameDesc}.`,
      howToRead,
      now: `ROLL ${formatRadAsDeg(euler[0])} · PITCH ${formatRadAsDeg(euler[1])} · YAW ${formatRadAsDeg(euler[2])}`,
      means,
      tone: "cyan",
    };
  }
  const maxRate = Math.max(Math.abs(pDeg), Math.abs(qDeg), Math.abs(rDeg));
  const tone: PopupTone = maxRate > 6 ? "amber" : "cyan";
  return {
    category: "ATTITUDE",
    title: "ATTITUDE ERROR & BODY RATES",
    badge: { label: maxRate > 6 ? "SLEWING" : "STABLE", tone },
    what: `Displays ${vehicleName} guidance steering error (ΔR, ΔP, ΔY in degrees) beside live gyroscope body rotation rates (P roll, Q pitch, R yaw in °/s).`,
    howToRead:
      "The flight autopilot fires RCS thrusters or commands TVC gimbals whenever error or rate crosses the phase-plane switching boundaries.",
    now: `Δ ${formatSigned(errDeg[0], 1)}°/${formatSigned(errDeg[1], 1)}°/${formatSigned(errDeg[2], 1)}° · ω ${formatSigned(pDeg, 1)}/${formatSigned(qDeg, 1)}/${formatSigned(rDeg, 1)} °/s`,
    means:
      maxRate < 1.0
        ? `${vehicleName} rotation is well-damped and holding steady on target attitude.`
        : `Control actuators are actively slewing or damping ${vehicleName}'s angular rate across the body axes.`,
    tone,
  };
}

/* ============================================================================
 * Control Panel & Physics Lab Popups
 * ============================================================================ */

export function buildAcaStickPopup(
  isAuto: boolean,
  controlMode: ControlMode,
  pitch: number,
  roll: number,
  stageId: MissionStageId = "POWERED_DESCENT"
): PopupContent {
  const { vehicleFullName, capabilities } = getStageUiMeta(stageId);
  const mag = Math.hypot(pitch, roll);
  return {
    category: "CONTROL",
    title: isAuto ? "GUIDANCE HAND CONTROLLER MIRROR" : "MANUAL ACA VECTOR STICK",
    badge: {
      label: isAuto ? "AUTO MIRROR" : formatControlMode(controlMode),
      tone: isAuto ? "cyan" : "amber",
    },
    what: `2-axis rotational hand controller for ${vehicleFullName} Pitch (+P/−P) and Roll (+R/−R) steering.`,
    howToRead: isAuto
      ? "In AUTO mode, the cyan reticle mirrors live autopilot torque commands in real time so you can see how the flight computer flies."
      : "Drag the amber puck inside the ring (or hold W/S/A/D) to command pitch & roll rates; releases smoothly back to center.",
    now: `PITCH ${formatSigned(pitch * 100, 0)}% · ROLL ${formatSigned(roll * 100, 0)}%`,
    means: isAuto
      ? mag > 0.12
        ? capabilities.hasAero
          ? "IBM LVDC PRIMARY is actively commanding Saturn V TVC attitude torque along the ascent profile."
          : capabilities.hasCislunar
            ? "IBM LVDC (S-IVB TLI) or CMC Colossus (P20 / P00 / P40) is actively commanding TVC & 16-jet SM RCS attitude torque."
            : capabilities.hasReentry
              ? "Block II CMC Colossus Digital Autopilot is actively firing 16-jet SM-RCS / 12-jet CM-RCS to steer P40 TEI and P61–P67 lifting entry bank angles."
              : capabilities.hasAscent
                ? "Block II LGC Digital Autopilot is actively firing the 16-jet LM RCS to steer P12 Ascent & P32–P35 Rendezvous."
                : "Block II LGC Digital Autopilot is actively commanding attitude torque to track Klumpp guidance."
        : "Attitude is inside the autopilot deadband — holding current steering vector."
      : mag > 0.05
        ? capabilities.hasAero
          ? "CMC BACKUP override active — transmitting your manual attitude rate command into the Block II CMC hand-controller channel."
          : "Transmitting your manual attitude rate command into the Block II AGC hand-controller channel."
        : "Stick centered — autopilot is holding current attitude.",
    tone: isAuto ? "cyan" : "amber",
    hint: isAuto ? "SWITCH TOP BAR TO MANUAL TO FLY" : "DRAG PUCK OR HOLD W/S (PITCH) · A/D (ROLL)",
  };
}

export function buildDpsThrottleBarPopup(
  actualPct: number,
  cmdPct: number,
  dps: DpsState | null
): PopupContent {
  const ignited = dps?.ignited ?? false;
  return {
    category: "CONTROL",
    title: "DPS THROTTLE (ACTUAL vs AGC CMD)",
    badge: {
      label: ignited ? `${actualPct.toFixed(0)}%` : "CUTOFF",
      tone: ignited ? "amber" : "muted",
    },
    what: "Vertical bar comparing actual Descent Propulsion System thrust (amber fill) against the AGC's commanded throttle notch (cyan marker on CH14).",
    howToRead:
      "The real LM DPS throttles between 10% and 65% smoothly, or jumps to full 92.5% FTP (Fixed Throttle Position) during P63 braking.",
    now: `ACTUAL ${actualPct.toFixed(1)}% · AGC CMD ${cmdPct.toFixed(1)}%`,
    means: !ignited
      ? "Descent engine is shut down."
      : actualPct >= 88
        ? "Full Throttle Position (FTP) — maximum braking power to shed orbital velocity."
        : actualPct <= 15
          ? "Near minimum throttle (~10%) — fine hover or approach throttling."
          : "Deep-throttling region — AGC is modulating thrust continuously to track the landing profile.",
    tone: ignited ? "amber" : "muted",
  };
}

export function buildYawAxisPopup(
  isAuto: boolean,
  yaw: number,
  stageId: MissionStageId = "POWERED_DESCENT"
): PopupContent {
  const { vehicleFullName, capabilities } = getStageUiMeta(stageId);
  const actuatorLabel = capabilities.hasAero ? "TVC gimbal & attitude" : "DAP yaw thruster";
  return {
    category: "CONTROL",
    title: "YAW COMMAND AXIS",
    badge: { label: isAuto ? "AUTO" : "MANUAL", tone: isAuto ? "cyan" : "amber" },
    what: capabilities.hasAero
      ? `Controls yaw steering for ${vehicleFullName} to hold the launch azimuth and counter crosswind shear.`
      : `Controls rotation around ${vehicleFullName}'s vertical thrust axis (Z-axis), twisting the windows left or right relative to the ground track.`,
    howToRead: isAuto
      ? `Cyan marker mirrors live ${actuatorLabel} commands.`
      : "Drag left/right (or hold Q / E) to command manual yaw rate; springs back to center on release.",
    now: `YAW CMD ${formatSigned(yaw * 100, 0)}%`,
    means:
      Math.abs(yaw) > 0.1
        ? `Commanding yaw torque to steer ${vehicleFullName}'s heading.`
        : "Yaw axis centered — holding steady heading.",
    tone: isAuto ? "cyan" : "amber",
    hint: isAuto ? "AUTO MIRROR" : "DRAG BAR OR HOLD Q / E",
  };
}

export function buildRodTargetPopup(klumpp: KlumppState | null): PopupContent {
  const vz = klumpp ? klumpp.targetVelEnuMps[2] : null;
  return {
    category: "GUIDANCE",
    title: "RATE OF DESCENT TARGET (ROD TGT)",
    badge: { label: vz !== null ? `${vz.toFixed(1)} m/s` : "--", tone: "cyan" },
    what: "Vertical velocity currently targeted by the AGC throttle controller (negative values mean descending toward the Moon).",
    howToRead:
      "In P66 Manual ROD, each ROD −1 / +1 click nudges this target by ±1 ft/s (±0.305 m/s) while the AGC adjusts throttle automatically.",
    now: vz !== null ? `${formatSigned(vz, 2)} m/s` : "STANDBY",
    means:
      vz === null
        ? "Awaiting guidance telemetry."
        : Math.abs(vz) < 1.2
          ? "Gentle terminal touchdown rate — safe for lunar contact."
          : vz < -10
            ? "Steep braking/approach descent rate — still well above final hover."
            : "Controlled approach sink rate descending smoothly toward hover.",
    tone: "cyan",
  };
}

export function buildLpdOffsetPopup(offsetE: number, offsetN: number): PopupContent {
  const mag = Math.hypot(offsetE, offsetN);
  return {
    category: "GUIDANCE",
    title: "LPD REDESIGNATION OFFSET",
    badge: {
      label: mag > 0.5 ? `${mag.toFixed(0)} m SHIFT` : "NOMINAL",
      tone: mag > 0.5 ? "amber" : "cyan",
    },
    what: "Cumulative East/North landing-site shift applied via Landing Point Redesignation (LPD) when avoiding boulders or West Crater.",
    howToRead:
      "0E / 0N targets the nominal Tranquility Base coordinates; non-zero values show how far the target aim point has been nudged.",
    now: `${formatSigned(offsetE, 1)} m East · ${formatSigned(offsetN, 1)} m North`,
    means:
      mag > 0.5
        ? `Target aim point shifted ${mag.toFixed(1)} m from nominal Tranquility Base.`
        : "Aiming directly at the nominal Tranquility Base coordinates with zero offset.",
    tone: mag > 0.5 ? "amber" : "cyan",
  };
}

export function buildManualActionPopup(
  kind:
    | "ROD_MINUS"
    | "ROD_PLUS"
    | "ENGAGE_P66"
    | "ENGINE_STOP"
    | "RELEASE_STOP"
    | "SEPARATE_SM"
    | ControlMode,
  currentMode: ControlMode,
  stageId: MissionStageId = "POWERED_DESCENT",
  smJettisoned = false
): PopupContent {
  const { popupCopy } = getStageUiMeta(stageId);
  if (kind === "ROD_MINUS" || kind === "ROD_PLUS") {
    const isMinus = kind === "ROD_MINUS";
    return {
      category: "CONTROL",
      title: isMinus ? "ROD −1 FT/S CLICK" : "ROD +1 FT/S CLICK",
      badge: { label: isMinus ? "FASTER SINK" : "SLOWER SINK", tone: "amber" },
      what: "Authentic Apollo LM Rate-of-Descent toggle switch sending a discrete ±1 ft/s (±0.305 m/s) vertical speed increment to AGC Program 66.",
      howToRead:
        "Click ROD +1 to arrest descent or hover; click ROD −1 to descend faster toward the surface.",
      now: `MODE: ${formatControlMode(currentMode)}`,
      means: isMinus
        ? "Decreases vertical target speed by 0.305 m/s (descend faster)."
        : "Increases vertical target speed by 0.305 m/s (slow descent / climb).",
      tone: "amber",
    };
  }
  if (kind === "ENGAGE_P66") {
    return {
      category: "CONTROL",
      title: "ENGAGE PROGRAM 66 (ROD)",
      badge: { label: "P66", tone: "amber" },
      what: "Transitions the AGC directly into P66 semi-manual landing mode — identical to Neil Armstrong taking over at 500 ft to fly past West Crater.",
      howToRead:
        "Tilt Eagle with the stick to translate horizontally while the AGC holds your commanded vertical sink rate.",
      now: `CURRENT MODE: ${formatControlMode(currentMode)}`,
      means: "Click to engage P66 Rate-of-Descent semi-manual landing control.",
      tone: "amber",
    };
  }
  if (kind === "SEPARATE_SM") {
    return {
      category: "CONTROL",
      title: "CM/SM SEPARATION SWITCHES",
      badge: { label: "PYRO", tone: "crimson" },
      what: "Fires the pyrotechnics that cut the Service Module loose. No computer can do this: it is a crew switch.",
      howToRead:
        "Select P62 on the DSKY and let the ship turn to the separation attitude, then throw the switches about 14 minutes before Entry Interface.",
      now: "ARMED",
      means:
        "Leaves CM-107 on its own batteries and 12 CM-RCS jets. The SPS main engine goes with the Service Module.",
      tone: "crimson",
    };
  }
  if (kind === "RELEASE_STOP") {
    return {
      category: "CONTROL",
      title: "RELEASE ENGINE STOP",
      badge: { label: "PRESSED", tone: "crimson" },
      what: "The ENGINE STOP button is latched in. While it is, the computer ends every burn at once, whether of the engine or of the jets.",
      howToRead: "Press it again to let it out before the next burn.",
      now: "PRESSED",
      means:
        "Letting it out does not light the engine again. The computer has to start a new burn.",
      tone: "crimson",
    };
  }
  if (kind === "ENGINE_STOP") {
    if (smJettisoned) {
      return {
        category: "CONTROL",
        title: "NO MAIN ENGINE (SM JETTISONED)",
        badge: { label: "CM-107 SOLO", tone: "muted" },
        what: "The Service Module and its AJ10-137 SPS main engine have been jettisoned prior to atmospheric Entry Interface.",
        howToRead:
          "CM-107 Columbia has no main propulsion engine left — steer hypersonic reentry exclusively by rolling the capsule's lifting bank angle (A/D or ACA stick) using the 12-jet CM-RCS.",
        now: "INACTIVE — SERVICE MODULE SEPARATED",
        means: "Engine cutoff is unavailable in CM-107 solo entry configuration.",
        tone: "muted",
      };
    }
    return {
      category: "CONTROL",
      title: popupCopy.engineStopTitle,
      badge: { label: "CUTOFF", tone: "crimson" },
      what: popupCopy.engineStopWhat,
      howToRead: popupCopy.engineStopRead,
      now: "ARMED",
      means: popupCopy.engineStopMeans,
      tone: "crimson",
    };
  }

  const modeDocs: Record<ControlMode, { title: string; what: string; read: string }> = {
    PGNS_AUTO: {
      title: "PGNS FULL AUTO",
      what: "Full closed-loop Primary Guidance and Navigation System authority.",
      read: "The computer turns the ship and works the engine. Eagle's computer lights the descent engine only with the switch here.",
    },
    P66_ROD: {
      title: "P66 MANUAL ROD",
      what: "Semi-manual Apollo landing mode: pilot commands attitude & ±1 ft/s descent clicks while AGC regulates DPS throttle.",
      read: "Easiest manual landing mode — tilt to translate laterally, use ROD ±1 for sink rate.",
    },
    PGNS_ATT_HOLD: {
      title: "PGNS ATTITUDE HOLD",
      what: "DAP holds whatever pitch/roll/yaw angle you release the stick at, damping all rotation rates to zero.",
      read: "Deflect stick to rotate, release to lock the new attitude.",
    },
    MANUAL_DIRECT: {
      title: "DIRECT RCS CONTROL",
      what: "Raw manual thruster authority — stick deflections command angular accelerations with minimal computer damping.",
      read: "Unforgiving raw spacecraft dynamics; counter-thrust to stop rotations.",
    },
  };
  const doc = modeDocs[kind];
  const active = kind === currentMode;
  return {
    category: "CONTROL",
    title: doc.title,
    badge: { label: active ? "ACTIVE" : "SELECT", tone: active ? "amber" : "muted" },
    what: doc.what,
    howToRead: doc.read,
    now: active
      ? `ACTIVE — ${formatControlMode(currentMode)}`
      : `CURRENT: ${formatControlMode(currentMode)}`,
    means: active
      ? "This manual flight control law is active."
      : `Click to switch flight control law to ${doc.title}.`,
    tone: active ? "amber" : "muted",
  };
}

const PERTURB_DOCS: Record<
  keyof PerturbationConfig,
  { title: string; what: string; read: string; onMeans: string; offMeans: string }
> = {
  j2Gravity: {
    title: "LUNAR J2 OBLATENESS GRAVITY",
    what: "Includes the Moon's equatorial bulge (J₂ zonal harmonic) on top of point-mass lunar gravity.",
    read: "Toggle off to compare pure spherical gravity against real lunar gravitational perturbation.",
    onMeans: "Real J₂ lunar gravity harmonics are acting on Eagle's trajectory.",
    offMeans: "Simplified spherical point-mass lunar gravity only.",
  },
  coriolisAndCentrifugal: {
    title: "CORIOLIS & CENTRIFUGAL FORCES",
    what: "Models fictitious accelerations from the Moon's 27.3-day sidereal rotation in the local Tranquility Base ENU frame.",
    read: "Essential over a 480 km descent — notice how AGC NAVINT compensates for these terms.",
    onMeans: "Rotating-Moon Coriolis and centrifugal accelerations are enabled.",
    offMeans: "Inertial non-rotating lunar frame simplification.",
  },
  sloshDamping: {
    title: "DPS PROPELLANT SLOSH DYNAMICS",
    what: "Simulates 2-axis pendulum slosh of liquid Aerozine-50 / N₂O₄ inside the four descent tanks generating disturbance torques.",
    read: "Watch the SLOSH reticle in VEHICLE react to pitchovers and RCS pulses.",
    onMeans: "Live propellant slosh torques are exciting the spacecraft and DAP.",
    offMeans: "Frozen rigid propellant mass (no slosh torque).",
  },
  cgShiftWithBurn: {
    title: "DYNAMIC CG & INERTIA SHIFT",
    what: "Recomputes Eagle's center of mass and full 3×3 inertia tensor every step as ~8 tons of descent propellant burn away.",
    read: "Watch the DPS slow trim gimbal track the shifting CG in VEHICLE.",
    onMeans: "Mass, CG offset, and inertia tensor evolve continuously as fuel burns.",
    offMeans: "Constant nominal CG offset (no burn-induced CG drift).",
  },
  radarNoise: {
    title: "LANDING RADAR NOISE & DROPOUT",
    what: "Adds realistic range/Doppler measurement noise and grazing-angle dropouts to the 4-beam Landing Radar.",
    read: "Disable for idealized noise-free radar locks during sensor studies.",
    onMeans: "Realistic RF noise and off-angle beam dropouts are active.",
    offMeans: "Idealized noiseless Landing Radar measurements.",
  },
  rrSlewAlarm1202: {
    title: "RENDEZVOUS RADAR SLEW (1202/1201)",
    what: "Reproduces Apollo 11's famous hardware snag: leaving the Rendezvous Radar in SLEW stole AGC memory cycles, causing 1202 & 1201 overflows. The real theft was ~15% on a nearly full computer; this lighter flight software needs a larger one.",
    read: "Turn off to fly a clean alarm-free descent and compare EXEC LOAD in AGC CORE.",
    onMeans:
      "Authentic RR cycle-stealing interrupts are enabled (triggers 1202/1201 alarms in P63/P64).",
    offMeans: "Rendezvous Radar quiet — no cycle-stealing executive overflows.",
  },
  boulderFieldAtLanding: {
    title: "WEST CRATER & BOULDER FIELD",
    what: "Includes the rugged West Crater depression and house-sized boulders just east of Tranquility Base.",
    read: "Toggle to compare rugged Tranquility topography against a smoother landing plain.",
    onMeans: "Authentic West Crater relief and boulder hazards are active.",
    offMeans: "Boulder hazard perturbations disabled.",
  },
};

const EARTH_PERTURB_OVERRIDES: Partial<
  Record<
    keyof PerturbationConfig,
    { title: string; what: string; read: string; onMeans: string; offMeans: string }
  >
> = {
  j2Gravity: {
    title: "EARTH J2 OBLATENESS GRAVITY",
    what: "Includes Earth's equatorial bulge (J₂ zonal harmonic) on top of point-mass Earth gravity.",
    read: "Toggle off to compare pure spherical gravity against real oblate Earth gravitational perturbation.",
    onMeans: "Real J₂ Earth gravity harmonics are acting on Saturn V's ascent trajectory.",
    offMeans: "Simplified spherical point-mass Earth gravity only.",
  },
  coriolisAndCentrifugal: {
    title: "EARTH ROTATION CORIOLIS & CENTRIFUGAL",
    what: "Models rotating-Earth Coriolis and centrifugal accelerations in the KSC LC-39A local ENU frame (+409 m/s eastward boost).",
    read: "Essential over a 1,800 km eastward ascent — accounts for Earth's 24-hour sidereal rotation.",
    onMeans: "Rotating-Earth Coriolis and centrifugal accelerations are enabled.",
    offMeans: "Inertial non-rotating Earth frame simplification.",
  },
  sloshDamping: {
    title: "CRYOGENIC PROPELLANT SLOSH DYNAMICS",
    what: "Simulates liquid RP-1/LOX and LH₂/LOX slosh disturbance torques inside the Saturn V stage propellant tanks.",
    read: "Toggle off to isolate pure aerodynamic and gimbal dynamics without liquid slosh coupling.",
    onMeans: "Live propellant slosh damping/disturbance terms are active.",
    offMeans: "Frozen rigid propellant mass (no slosh disturbance).",
  },
  cgShiftWithBurn: {
    title: "DYNAMIC STACK CG & INERTIA SHIFT",
    what: "Recomputes Saturn V's center of mass and inertia tensor continuously as thousands of tonnes of propellant burn and stages separate.",
    read: "Watch STACK MASS, CG & INERTIA in VEHICLE shift continuously up the vehicle centerline.",
    onMeans: "Mass, CG offset, and inertia tensor evolve continuously as fuel burns.",
    offMeans: "Constant nominal CG offset within each stage.",
  },
};

const CISLUNAR_PERTURB_OVERRIDES: Partial<
  Record<
    keyof PerturbationConfig,
    { title: string; what: string; read: string; onMeans: string; offMeans: string }
  >
> = {
  j2Gravity: {
    title: "EARTH & MOON J2 OBLATENESS GRAVITY",
    what: "Includes Earth and Moon equatorial oblateness harmonics (J₂) on top of point-mass 3-body Earth–Moon gravity.",
    read: "Toggle off to compare pure spherical 3-body gravity against oblate Earth–Moon perturbation.",
    onMeans: "Real J₂ gravitational harmonics are acting on CSM-107 Columbia's cislunar transfer.",
    offMeans: "Pure point-mass Earth–Moon 3-body gravity only.",
  },
  cgShiftWithBurn: {
    title: "DYNAMIC CSM / S-IVB CG & INERTIA SHIFT",
    what: "Recomputes the cislunar stack center of mass and inertia tensor as S-IVB TLI and CSM SPS propellants burn and the stack reconfigures at TD&E.",
    read: "Watch TVC gimbals track the composite CG during P15 TLI and P40 LOI-1.",
    onMeans: "Mass, CG offset, and inertia tensor evolve continuously across TLI, TD&E, and LOI-1.",
    offMeans: "Constant nominal CG offset within each stack configuration.",
  },
};

const ASCENT_PERTURB_OVERRIDES: Partial<
  Record<
    keyof PerturbationConfig,
    { title: string; what: string; read: string; onMeans: string; offMeans: string }
  >
> = {
  j2Gravity: {
    title: "LUNAR J2 OBLATENESS GRAVITY (ASCENT)",
    what: "Includes the Moon's equatorial bulge (J₂ zonal harmonic) on top of point-mass lunar gravity during P12 ascent and coelliptic rendezvous.",
    read: "Toggle off to compare pure spherical lunar gravity against oblate J₂ orbital perturbation.",
    onMeans: "Real J₂ lunar gravity harmonics are acting on LM-5 Ascent Stage's lunar orbit.",
    offMeans: "Simplified spherical point-mass lunar gravity only.",
  },
  coriolisAndCentrifugal: {
    title: "LUNAR ROTATION CORIOLIS & CENTRIFUGAL",
    what: "Models fictitious accelerations from the Moon's 27.3-day sidereal rotation during liftoff from Tranquility Base ENU prior to MCI insertion.",
    read: "Toggle off to compare rotating-Moon surface launch dynamics against an inertial frame.",
    onMeans: "Rotating-Moon Coriolis and centrifugal accelerations are enabled.",
    offMeans: "Inertial non-rotating lunar frame simplification.",
  },
  cgShiftWithBurn: {
    title: "ASCENT STAGE CG & INERTIA SHIFT (RS-18 APS)",
    what: "Recomputes LM-5 Ascent Stage's center of mass and inertia tensor continuously as ~2.3 tonnes of hypergolic RS-18 APS propellant burn from the asymmetric twin ascent tanks. Because the RS-18 engine bell is fixed (no gimbal), the 16-jet LM RCS actively trims the CG offset torque.",
    read: "Watch the 16-jet RCS pulses in VEHICLE compensate for asymmetric APS tank burn-down throughout P12 powered ascent.",
    onMeans: "Asymmetric RS-18 APS burn CG shift is active and compensated by the 16-jet LM RCS.",
    offMeans: "Constant nominal Ascent Stage CG offset (no burn-induced CG drift).",
  },
};

const REENTRY_PERTURB_OVERRIDES: Partial<
  Record<
    keyof PerturbationConfig,
    { title: string; what: string; read: string; onMeans: string; offMeans: string }
  >
> = {
  j2Gravity: {
    title: "EARTH J2 OBLATENESS GRAVITY (RETURN)",
    what: "Includes Earth's equatorial bulge (J₂ zonal harmonic) on top of point-mass gravity during Transearth return and atmospheric entry into the Pacific Recovery Zone.",
    read: "Toggle off to compare pure spherical Earth gravity against oblate J₂ perturbation along the -6.48° entry corridor.",
    onMeans:
      "Real J₂ Earth gravity harmonics are acting on CM-107 Columbia's return & entry trajectory.",
    offMeans: "Simplified spherical point-mass Earth gravity only.",
  },
  coriolisAndCentrifugal: {
    title: "EARTH ROTATION CORIOLIS & CENTRIFUGAL",
    what: "Models rotating-Earth Coriolis and centrifugal accelerations in the Pacific Recovery Zone ENU frame anchored near USS Hornet (CV-12).",
    read: "Essential over a 2,400 km hypersonic atmospheric entry arc — Earth rotates beneath CM-107 during the ~15-minute descent.",
    onMeans:
      "Rotating-Earth Coriolis and centrifugal accelerations are enabled in Pacific Recovery ENU.",
    offMeans: "Inertial non-rotating Pacific frame simplification.",
  },
};

export function buildPerturbationPopup(
  key: keyof PerturbationConfig,
  active: boolean,
  stageId: MissionStageId = "POWERED_DESCENT"
): PopupContent {
  const stageMeta = getStageUiMeta(stageId);
  const isCislunar = stageMeta.capabilities.hasCislunar;
  const isAscent = stageMeta.capabilities.hasAscent;
  const isReentry = stageMeta.capabilities.hasReentry;
  const isEarth = stageMeta.descriptor.primaryBody === "EARTH";
  const doc =
    (isReentry
      ? REENTRY_PERTURB_OVERRIDES[key]
      : isAscent
        ? ASCENT_PERTURB_OVERRIDES[key]
        : isCislunar
          ? CISLUNAR_PERTURB_OVERRIDES[key]
          : isEarth
            ? EARTH_PERTURB_OVERRIDES[key]
            : undefined) ?? PERTURB_DOCS[key];
  const tone: PopupTone = key === "rrSlewAlarm1202" && active ? "amber" : active ? "cyan" : "muted";
  return {
    category: "PHYSICS LAB",
    title: doc.title,
    badge: { label: active ? "ENABLED" : "BYPASSED", tone },
    what: doc.what,
    howToRead: doc.read,
    now: active ? "ACTIVE IN 6-DOF MODEL" : "DISABLED",
    means: active ? doc.onMeans : doc.offMeans,
    tone,
  };
}
