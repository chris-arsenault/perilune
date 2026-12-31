import {
  EARTH_MOON_DISTANCE_M,
  SATURN_V_STAGES,
  type GuidancePhase,
  type ObservatorySnapshot,
} from "../../../contracts";
import { extractLiveWindowStatus } from "../launchWindowLab";
import { extractLiveRocketParams } from "../rocketEquationLab";

// The route's independent variable is maneuver order. Fractions are schematic
// progress within a maneuver, never a clock or a simulated position.
const stops = {
  PRE_LAUNCH: 0,
  S1C_BOOST: 0,
  S2_BOOST: 1,
  S4B_BOOST: 2,
  EARTH_ORBIT: 3,
  TLI_BURN: 4,
  TDE_DOCKING: 5,
  TRANSLUNAR_COAST: 6,
  MCC_BURN: 6,
  LOI_BURN: 7,
  LUNAR_ORBIT: 7.85,
  LM_UNDOCKING: 8,
  DOI_BURN: 8.1,
  PRE_PDI: 8.2,
  P63_BRAKING: 8.35,
  P64_APPROACH: 8.7,
  P65_AUTO_LAND: 8.85,
  P66_TERMINAL: 8.95,
  ABORT: 8.5,
  P68_LANDED: 9,
  SURFACE_STAY: 9,
  ASCENT_BURN: 9.3,
  ASCENT_ORBIT: 9.55,
  CSI_BURN: 9.6,
  CDH_BURN: 9.65,
  TPI_BURN: 9.75,
  TPF_BRAKING: 9.85,
  LUNAR_DOCKING: 9.95,
  DOCKED_LUNAR_ORBIT: 10,
  LM_JETTISON: 10.6,
  TEI_BURN: 11,
  TRANSEARTH_COAST: 12,
  MCC_RETURN_BURN: 12,
  SM_JETTISON: 13.9,
  ENTRY_INTERFACE: 14,
  ENTRY_PLASMA: 14.3,
  DROGUE_DEPLOY: 14.65,
  MAIN_CHUTES: 14.8,
  SPLASHDOWN: 15,
} satisfies Record<GuidancePhase, number>;

export function flightPosition(s: ObservatorySnapshot) {
  const { phase, launch, cislunar, reentry } = s;
  const stop = stops[phase];
  if (launch && launch.stagePropellantInitialKg > 0 && stop < 3 && phase !== "PRE_LAUNCH") {
    const spent = 1 - launch.stagePropellantKg / launch.stagePropellantInitialKg;
    return stop + Math.min(0.99, Math.max(0, spent));
  }
  if (phase === "TDE_DOCKING" && cislunar)
    return cislunar.lmDocked ? 5.85 : cislunar.stackConfig === "CSM_FREE_TDE" ? 5.45 : 5;
  if (stop === 6 && cislunar)
    return 6 + Math.min(0.99, cislunar.earthDistanceM / EARTH_MOON_DISTANCE_M);
  if (stop === 12 && reentry)
    return 12 + 1.88 * Math.max(0, 1 - reentry.earthDistanceM / EARTH_MOON_DISTANCE_M);
  return stop;
}

export function missionTelemetry(s: ObservatorySnapshot | null) {
  if (!s) return undefined;
  const position = flightPosition(s);
  const windows = extractLiveWindowStatus(s);
  const rocket = extractLiveRocketParams(s);
  const tree = s.mission?.propellants;
  const tanks = [tree?.s1cPropKg, tree?.s2PropKg, tree?.s4bPropKg].map((mass, i) => {
    const stage = SATURN_V_STAGES[i];
    if (mass !== undefined) return mass / stage.propellantMassKg;
    if (s.launch?.activeStage === i + 1) return s.launch.stagePropellantKg / stage.propellantMassKg;
    if (i === 2 && s.cislunar) return s.cislunar.s4bPropellantKg / stage.propellantMassKg;
    return position <= i ? 1 : 0;
  });
  return {
    position,
    phase: s.phase.replaceAll("_", " "),
    clock: windows.missionGetLabel,
    tank1: tanks[0],
    tank2: tanks[1],
    tank3: tanks[2],
    mass: rocket.totalMassKg,
    propellant: rocket.propellantKg,
    deltaV: rocket.remainingDeltaVMps,
    windows: windows.windows.map((w) => ({
      label: w.id.toUpperCase(),
      countdown: w.countdownLabel,
    })),
    launch: position < 4 ? position : 0,
    dock: position >= 4 && position < 7 ? position : 5.45,
    lunar: position >= 7 && position < 11 ? position : 9,
    homeward: position >= 11 ? position : 14.3,
  };
}

export type MissionTelemetry = ReturnType<typeof missionTelemetry>;

export function flightChapter(position: number) {
  if (position < 3) return "staging";
  if (position < 4) return "timing";
  if (position < 5) return "aim";
  if (position < 7) return "docking";
  if (position < 11) return "moon";
  return "home";
}
