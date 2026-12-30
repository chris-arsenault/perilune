/**
 * Lunar ascent and rendezvous mathematics for the LGC, as interpretive listings.
 *
 * Everything is on platform axes from the Moon's centre, in metres and seconds. Eagle's state is
 * `LR`, `LV` at `LT` and Columbia's is `CR`, `CV` at `CT`.
 */

import {
  LM_ASCENT_SPEC,
  MOON_J2,
  MOON_MU,
  MOON_OMEGA,
  MOON_RADIUS,
  TRANQUILITY_LAT_DEG,
} from "../contracts";
import {
  assembleInterpretive,
  COMPILER_TEMPS,
  layOutCells,
  type CellType,
  type InterpretiveCells,
} from "./interpretive";
import { ASCENT_ERASABLE, RENDEZVOUS_RADAR_SCALES } from "./ascentSource";
import { ORBIT_NAV_ERASABLE } from "./orbitNavSource";

const DEG = Math.PI / 180;
const LAT = TRANQUILITY_LAT_DEG * DEG;
const J2_TERM = 1.5 * MOON_J2 * MOON_RADIUS ** 2;
const APS_EXHAUST_MPS = LM_ASCENT_SPEC.apsIspVacSec * 9.80665;

/** Longest integration step in coasting flight (s). */
const COAST_STEP_SEC = 240;
/** Central angle Columbia covers between TPI and intercept. */
const TRANSFER_ANGLE_RAD = 130 * DEG;
/** Vertical rise before pitchover (s). */
const VERTICAL_RISE_SEC = 10;

/** Ascent-stage mass at liftoff that the thrust estimate starts from (kg): 280 kg of RCS propellant aboard. */
const LIFTOFF_MASS_KG = LM_ASCENT_SPEC.dryMassKg + LM_ASCENT_SPEC.apsPropellantLoadedKg + 280;
/** Thrust that still comes after the engine-off signal, as seconds of full thrust. */
const APS_TAIL_OFF_SEC = 0.04;
const APS_FLOW_KG_PER_SEC = LM_ASCENT_SPEC.apsThrustVacN / APS_EXHAUST_MPS;
/** Four RCS jets push along body Z, two along X or Y (N). */
const RCS_Z_N = 4 * LM_ASCENT_SPEC.rcsJetThrustN;
const RCS_XY_N = 2 * LM_ASCENT_SPEC.rcsJetThrustN;
/** Unit of the autopilot's translation times (s). */
const JET_TIME_UNIT_SEC = 0.0025;
const PIPA_MPS = 0.0585;
/** Columbia stands this high above Eagle's horizon at TPI. */
const TPI_ELEVATION_RAD = LM_ASCENT_SPEC.tpiElevationDeg * DEG;
/** Midcourse corrections after TPI (s). */
const MIDCOURSE_SEC = [900, 1800] as const;

/** Attitude deadbands: 0.3 degrees for burns and close in, 2 degrees while coasting (CDU units). */
const FINE_DEADBAND_CDU = 27;
const WIDE_DEADBAND_CDU = 182;

/** Between radar marks (s). */
const MARK_INTERVAL_SEC = 60;
/** Inside this range P20 follows the radar alone (m). */
const CLOSE_RANGE_M = 10_000;
/** It goes back to the state beyond this range (m), or after this long without a reading (s). */
const FAR_AGAIN_M = 12_000;
const LOCK_LOST_SEC = 10;
/** Eagle stands beside Columbia before docking within this range (m). */
const BESIDE_M = 200;
/** Time over which it works out how Columbia moves across the line of sight (s). */
const NEAR_SPEED_SEC = 10;
/** Burns at least this big are made with the four Z jets, after a turn (m/s). */
const TURN_FOR_BURN_MPS = 2;
const RCS_EXHAUST_MPS = LM_ASCENT_SPEC.rcsIspVacSec * 9.80665;

const COLUMNS = [1, 2, 3, 4, 5, 6] as const;
const AIM_COLUMNS = [7, 8, 9] as const;

export const RENDEZVOUS_CELLS = {
  vector: `${COMPILER_TEMPS.vector} LR LV CR CV PR PV GR GA K1 K2 K3 POLE SITEP LG DV UR UH UF PN DIR
    ${[...COLUMNS, ...AIM_COLUMNS].map((c) => `W${c}R W${c}V`).join(" ")}
    UM UX BR BV DR DVEL XR XV AIM VG LOS CDR CDV AIMT XB YB ZB SHV
    NEARR NEARV NEARA`,
  scalar: `${COMPILER_TEMPS.scalar} NOW LT CT PT PTE H G1 G2 G3 GM RM SN CN AN A2
    VR VH VY YP GE TGO TAU DVM TRE X S0 S1 Q0 Q1 DET AR BRR AY BY FR FY VRT VHT RT TIG TALIGN
    RHO RD Q VAR S ALPH Z1 Z2 Z3 Z4 Z5 Z6 WR WV
    XT XT2 TCSI TCDH TTPI TTPF DVX DVX0 F F0 DH AC AL PHI CDT
    RNG RDOT ELV TMARK MASSA TBURN TRM TNEAR TNEARA`,
  double: "",
  word: "COLS TERM ST HAVC HAVT HAVCSI HAVTPI UP99 VGOK NEAR SETTLE READY BDX BDY BDZ",
} as const;

/** Orbit propagation, average-G navigation and the landing site. */
export const NAVIGATION_LISTING = `
# ---- Lunar gravity at GR, with the Moon's flattening -> GA. Leaves GM = mu / r^3 ----
GRAV:
  G2 = 1 / dot(GR, GR)
  G1 = sqrt(G2)
  GM = ${MOON_MU} * G1 * G2
  G3 = G1 * dot(GR, POLE)
  G2 = ${J2_TERM} * G2
  GA = (-GM * (1 + G2 * (1 - 5 * G3 * G3))) * GR - (2 * GM * G2 * G3 / G1) * POLE
  return

# ---- Coast PR, PV from PT to PTE, with COLS error columns (0, 3 or 6) alongside ----
COAST:
  H = min(PTE - PT, ${COAST_STEP_SEC})
  X = abs(H)
  if X < 0.005 goto COASTX
  H = max(H, ${-COAST_STEP_SEC})
  GR = PR
  call GRAV
  K1 = GA
  GR = PR + (0.5 * H) * (PV + (0.25 * H) * K1)
  call GRAV
  K2 = GA
  if COLS is 0 goto COASTK
  UM = G1 * GR
  if COLS is 3 goto COAST3
${COLUMNS.map((c) => column(c)).join("")}  goto COASTK
COAST3:
${AIM_COLUMNS.map((c) => column(c)).join("")}COASTK:
  GR = PR + H * (PV + (0.5 * H) * K2)
  call GRAV
  PR = PR + H * (PV + (H / 6) * (K1 + 2 * K2))
  PV = PV + (H / 6) * (K1 + 4 * K2 + GA)
  PT = PT + H
  goto COAST
COASTX:
  return
`;

/** One error column through the midpoint gravity gradient. */
function column(c: number): string {
  return `  UX = W${c}R + (0.5 * H) * W${c}V
  W${c}V = W${c}V - (H * GM) * (UX - (3 * dot(UM, UX)) * UM)
  W${c}R = UX + (0.5 * H) * W${c}V
`;
}

/** P12: its sequence from selection to insertion. */
export const ASCENT_CONTROL_LISTING = `
# ---- P12, once each pass ----
P12RUN:
  if ST is 1 goto P12CNT
  if ST is 2 goto P12FLY
  if ST is 3 goto P12END
  # Wait for Columbia's state, the landing site, the liftoff time and the insertion target
  TGO = 0
  if HAVC is 0 goto P12OUT
  X = float(LS_Z, 21)
  if X < 1 goto P12OUT
  if HAVT is 0 goto P12OUT
  if HAVE_76 is 0 goto P12OUT
  X = TIG - NOW
  if X < 20 goto P12BAD
  TALIGN = 0.01 * float(LS_T, 28)
  # Where Eagle stands, on the platform's axes when they matched the landing site's
  SITEP.X = float(LS_X, 21) - float(NAV_RX, 19)
  SITEP.Y = float(LS_Y, 21) - float(NAV_RY, 19)
  SITEP.Z = float(LS_Z, 21) + float(NAV_RZ, 19)
  VHT = 10 * float(N76_1H, 14) + 0.1 * float(N76_1L, 14)
  VRT = 10 * float(N76_2H, 14) + 0.1 * float(N76_2L, 14)
  RT = ${MOON_RADIUS + LM_ASCENT_SPEC.targetInsertionAltM}
  TAU = ${LIFTOFF_MASS_KG / APS_FLOW_KG_PER_SEC}
  call SITE
  call P12INIT
  UP99 := 0
  ST := 1
P12OUT:
  return
P12BAD:
  call REFUSE
  return

P12CNT:
  TGO = TIG - NOW
  if TGO < -10 goto P12BAD
  if TGO > 10 goto P12OUT
  if UP99 is 1 goto P12ARM
  UP99 := 1
  AVGON := 1
  call ASK99
  return
P12ARM:
  if PRO_KEY is 0 goto P12OUT
  if TGO > 0.1 goto P12OUT
  native TAKEDV
  native HOLDATT
  native STARTDAP
  native ENGON
  NOW = 0.01 * float(NOWD, 28)
  TIG = NOW
  call SITE
  TGO = 435
  UR = unit(LR)
  ST := 2
  return

P12FLY:
  X = NOW - LT
  if X < 1.9 goto P12OUT
  call SENSE
  if ENG_BIT is 0 goto P12OFF
  TAU = TAU - H
  A2 = mag(DV) / H
  X = NOW - TIG
  if X < 5 goto P12GDE
  if A2 < 2.5 goto P12GDE
  TAU = TAU + 0.2 * (${APS_EXHAUST_MPS} / A2 - 0.5 * H - TAU)
P12GDE:
  call P12GUID
  if CUT_ON is 1 goto P12OUT
  X = NOW - TIG
  if X > ${VERTICAL_RISE_SEC} goto P12TRN
  DIR = UR
P12TRN:
  if TGO < 4 goto P12CUT
  call POINTZ
  return
P12CUT:
  # The valves take a moment to close
  CUT_T = fix(100 * (NOW + TGO - ${APS_TAIL_OFF_SEC}), 28)
  CUT_ON := 1
  return

P12OFF:
  # One more reading takes in the last of the thrust
  if SETTLE is 1 goto P12INS
  SETTLE := 1
  native HOLDATT
  return
P12INS:
  AVGON := 0
  TGO = 0
  MASSA = ${APS_FLOW_KG_PER_SEC} * TAU
  call WINIT
  call MARKCM
  ST := 3
  return
P12END:
  XT = NOW
  call BOTHAT
  RM = mag(XR)
  UR = (1 / RM) * XR
  VR = dot(XV, UR)
  VH = sqrt(dot(XV, XV) - VR * VR)
  return
`;

/** P12: powered ascent guidance. */
export const ASCENT_LISTING = `
# ---- Eagle on the surface at NOW: turn the landing site with the Moon -> LR, LV ----
SITE:
  POLE.X = 0
  POLE.Y = ${-Math.cos(LAT)}
  POLE.Z = ${Math.sin(LAT)}
  AN = ${MOON_OMEGA} * (NOW - TALIGN)
  A2 = AN * AN
  SN = AN * (1 - A2 / 6 * (1 - A2 / 20 * (1 - A2 / 42)))
  CN = 0.5 * A2 * (1 - A2 / 12 * (1 - A2 / 30))
  K1 = cross(POLE, SITEP)
  LR = SITEP + SN * K1 + CN * cross(POLE, K1)
  LV = ${MOON_OMEGA} * cross(POLE, LR)
  LT = NOW
  GR = LR
  call GRAV
  LG = GA
  return

# ---- Average-G: the velocity DV was felt between LT and NOW ----
AVGG:
  H = NOW - LT
  LR = LR + H * (LV + 0.5 * (DV + H * LG))
  GR = LR
  call GRAV
  LV = LV + DV + (0.5 * H) * (LG + GA)
  LG = GA
  LT = NOW
  return

# ---- Before ignition: the target plane is Columbia's orbit, and the mass gives the burn time ----
P12INIT:
  PN = unit(cross(CR, CV))
  TGO = 435
  AR = 0.5
  BRR = 0
  AY = 0
  BY = 0
  TERM := 0
  return

# ---- Linear steering to a height, a radial and a horizontal speed in Columbia's plane ----
P12GUID:
  RM = mag(LR)
  UR = (1 / RM) * LR
  UH = cross(PN, UR)
  VR = dot(LV, UR)
  VH = dot(LV, UH)
  VY = dot(LV, PN)
  YP = dot(LR, PN)
  GE = 0.5 * ((VH * VH - ${MOON_MU} / RM) / RM + (VHT * VHT - ${MOON_MU} / RT) / RT)
  PASS := 2
P12TGO:
  TRE = VRT - VR - GE * TGO
  X = VHT - VH
  DVM = sqrt(X * X + TRE * TRE + VY * VY)
  X = DVM / ${APS_EXHAUST_MPS}
  TGO = TAU * X * (1 - X / 2 * (1 - X / 3 * (1 - X / 4 * (1 - X / 5 * (1 - X / 6)))))
  if PASS is 1 goto P12LIN
  PASS := 1
  goto P12TGO
P12LIN:
  if TGO < 12 goto P12TERM
  # The straight line in time is for what the thrust does beyond holding Eagle up, and the pull of
  # the moment is added to it. Its mean over the burn is far too little in the first minutes.
  TRE = VRT - VR
  GE = (VH * VH - ${MOON_MU} / RM) / RM
  S0 = DVM
  S1 = S0 * TAU - ${APS_EXHAUST_MPS} * TGO
  Q0 = S0 * TGO - S1
  Q1 = Q0 * TAU - ${APS_EXHAUST_MPS / 2} * TGO * TGO
  DET = S0 * Q1 - S1 * Q0
  X = RT - RM - VR * TGO
  BRR = (S0 * X - Q0 * TRE) / DET
  AR = (TRE - S1 * BRR) / S0
  X = -YP - VY * TGO
  BY = (S0 * X + Q0 * VY) / DET
  AY = (-VY - S1 * BY) / S0
  FR = AR + BRR - GE * TAU / ${APS_EXHAUST_MPS}
  FY = AY + BY
  goto P12DIR
P12TERM:
  # Too late to move the height: null the velocities alone
  TERM := 1
  FR = TRE / DVM
  FY = -VY / DVM
P12DIR:
  FR = max(min(FR, 0.95), -0.95)
  FY = max(min(FY, 0.3), -0.3)
  DIR = FR * UR + sqrt(max(1 - FR * FR - FY * FY, 0)) * UH + FY * PN
  return
`;

/** P20: the state and its error matrix, corrected with each rendezvous-radar reading. */
export const TRACKING_LISTING = `
# ---- Start the error matrix: position (m) and velocity (m/s) uncertainties ----
WINIT:
  RHO = 1000
  RD = 1
${COLUMNS.map((c) =>
  ["X", "Y", "Z"]
    .map(
      (axis, i) =>
        `  W${c}R.${axis} = ${c - 1 === i ? "RHO" : "0"}\n  W${c}V.${axis} = ${c - 4 === i ? "RD" : "0"}\n`
    )
    .join("")
).join("")}  return

# ---- Bring both ships and the error matrix to NOW ----
MARKUP:
  COLS := 6
  PR = LR
  PV = LV
  PT = LT
  PTE = NOW
  call COAST
  LR = PR
  LV = PV
  LT = PT
MARKCM:
  COLS := 0
  PR = CR
  PV = CV
  PT = CT
  PTE = NOW
  call COAST
  CR = PR
  CV = PV
  CT = PT
  return

# ---- One reading: BR, BV are its slopes with Eagle's state, Q the surprise, VAR its variance ----
UPDATE:
${COLUMNS.map((c) => `  Z${c} = dot(BR, W${c}R) + dot(BV, W${c}V)\n`).join("")}  S = VAR
${COLUMNS.map((c) => `  S = S + Z${c} * Z${c}\n`).join("")}  # Throw out a reading more than five deviations off
  X = 25 * S
  A2 = Q * Q
  if A2 > X goto UPDATEX
  DR = Z1 * W1R
  DVEL = Z1 * W1V
${COLUMNS.slice(1)
  .map((c) => `  DR = DR + Z${c} * W${c}R\n  DVEL = DVEL + Z${c} * W${c}V\n`)
  .join("")}  ALPH = 1 / S
  DR = ALPH * DR
  DVEL = ALPH * DVEL
  LR = LR + Q * DR
  LV = LV + Q * DVEL
  ALPH = 1 / (1 + sqrt(VAR * ALPH))
${COLUMNS.map((c) => `  X = ALPH * Z${c}\n  W${c}R = W${c}R - X * DR\n  W${c}V = W${c}V - X * DVEL\n`).join("")}UPDATEX:
  return

# ---- Range RHO, range rate RD and the line of sight LOS, all at NOW ----
MARK:
  call MARKUP
  DR = CR - LR
  X = mag(DR)
  UX = (1 / X) * DR
  BR = -1 * UX
  BV = 0 * UX
  Q = RHO - X
  VAR = 400 + 1e-6 * X * X
  call UPDATE
  DR = CR - LR
  X = 1 / mag(DR)
  UX = X * DR
  DVEL = CV - LV
  A2 = dot(DVEL, UX)
  BV = -1 * UX
  BR = -X * (DVEL - A2 * UX)
  Q = RD - A2
  VAR = 0.01
  call UPDATE
  # Two angles, as offsets across the line of sight
  PASS := 2
  PN = unit(cross(CR, CV))
MARKAN:
  DR = CR - LR
  RM = mag(DR)
  UX = (1 / RM) * DR
  UH = unit(cross(PN, UX))
  if PASS is 2 goto MARKIN
  UH = cross(UX, UH)
MARKIN:
  Q = RM * dot(LOS, UH)
  BR = -1 * UH
  BV = 0 * UH
  VAR = 100 + 4e-6 * RM * RM
  call UPDATE
  if PASS is 1 goto MARKX
  PASS := 1
  goto MARKAN
MARKX:
  return
`;

/** Shared targeting, and P32, the burn that sets up the coelliptic orbit. */
export const TARGETING_LISTING = `
# ---- Velocity at XR, XT that arrives at AIM at XT2 -> XV, starting from a guess in XV ----
SHOOT:
  PASS := 4
SHOOT1:
  W7R = 0 * XR
  W8R = W7R
  W9R = W7R
  W7V = W7R
  W8V = W7R
  W9V = W7R
  W7V.X = 1
  W8V.Y = 1
  W9V.Z = 1
  COLS := 3
  PR = XR
  PV = XV
  PT = XT
  PTE = XT2
  call COAST
  DR = AIM - PR
  UX = cross(W8R, W9R)
  X = 1 / dot(W7R, UX)
  DVEL.X = X * dot(DR, UX)
  DVEL.Y = X * dot(DR, cross(W9R, W7R))
  DVEL.Z = X * dot(DR, cross(W7R, W8R))
  XV = XV + DVEL
  A2 = dot(DR, DR)
  if A2 < 400 goto SHOOTX
  native COUNTP
  if PASS is 0 goto SHOOTX
  goto SHOOT1
SHOOTX:
  return

# ---- Eagle -> XR, XV and Columbia -> AIM, UM at XT ----
BOTHAT:
  COLS := 0
  PR = CR
  PV = CV
  PT = CT
  PTE = XT
  call COAST
  AIM = PR
  UM = PV
  PR = LR
  PV = LV
  PT = LT
  call COAST
  XR = PR
  XV = PV
  return

# ---- Coelliptic velocity at XR, XT below Columbia (AIM, UM at XT) -> DIR, height difference DH ----
COELL:
  UR = unit(XR)
  PN = unit(cross(AIM, UM))
  UH = cross(PN, UR)
  # Fly Columbia to where it stands on Eagle's vertical
  RM = mag(AIM)
  PHI = dot(AIM, UH) / dot(AIM, UR)
  PHI = PHI * (1 - PHI * PHI / 3)
  PR = AIM
  PV = UM
  PT = XT
  PTE = XT - PHI * RM / mag(UM)
  COLS := 0
  call COAST
  RM = mag(PR)
  DH = RM - mag(XR)
  AC = 1 / (2 / RM - dot(PV, PV) / ${MOON_MU})
  AL = AC - DH
  X = AC / AL
  VR = dot(PV, UR) * X * sqrt(X)
  VH = sqrt(max(${MOON_MU} * (2 / mag(XR) - 1 / AL) - VR * VR, 0))
  DIR = VR * UR + VH * UH
  return

# ---- How far Columbia is above the line of sight wanted at TPI -> F (m) ----
ELEV:
  UX = AIM - XR
  UR = unit(XR)
  F = ${Math.cos(TPI_ELEVATION_RAD)} * dot(UX, UR)
  F = F - ${Math.sin(TPI_ELEVATION_RAD)} * dot(UX, cross(unit(cross(CR, CV)), UR))
  return

# ---- P32: the horizontal burn at TCSI that puts Columbia EL up at TTPI -> VG ----
P32CSI:
  # Columbia at TPI does not depend on the burn
  COLS := 0
  PR = CR
  PV = CV
  PT = CT
  PTE = TTPI
  call COAST
  AIMT = PR
  XT = TCSI
  call BOTHAT
  CDR = AIM
  CDV = UM
  CDT = TCSI
  UF = cross(cross(XR, XV), XR)
  UF = unit(UF)
  BR = XR
  BV = XV
  DVX = 15
  DVX0 = 0
  F0 = 0
  PASS := 6
P32TRY:
  # Half a revolution later comes CDH
  UX = BV + DVX * UF
  AL = 1 / (2 / mag(BR) - dot(UX, UX) / ${MOON_MU})
  TCDH = TCSI + ${Math.PI / Math.sqrt(MOON_MU)} * AL * sqrt(AL)
  PR = BR
  PV = UX
  PT = TCSI
  PTE = TCDH
  COLS := 0
  call COAST
  XR = PR
  XT = TCDH
  # Columbia, from where the last try left it
  PR = CDR
  PV = CDV
  PT = CDT
  call COAST
  CDR = PR
  CDV = PV
  CDT = PT
  AIM = PR
  UM = PV
  call COELL
  PR = XR
  PV = DIR
  PT = TCDH
  PTE = TTPI
  call COAST
  XR = PR
  AIM = AIMT
  call ELEV
  X = abs(F)
  if X < 50 goto P32OK
  # Secant on the size of the burn
  X = DVX
  A2 = F - F0
  if DVX0 > 0 goto P32SEC
  DVX = DVX + 1
  goto P32NXT
P32SEC:
  DVX = DVX - max(min(F * (DVX - DVX0) / A2, 5), -5)
P32NXT:
  DVX0 = X
  F0 = F
  native COUNTP
  if PASS is 0 goto P32OK
  goto P32TRY
P32OK:
  VG = DVX * UF
  XR = BR
  TIG = TCSI
  return
`;

/** P33 to P35: the coelliptic burn, the intercept and its corrections. */
export const INTERCEPT_LISTING = `
# ---- P33: the coelliptic burn at TCDH -> VG ----
P33CDH:
  XT = TCDH
  call BOTHAT
  call COELL
  VG = DIR - XV
  TIG = TCDH
  return

# ---- P34: find when Columbia is EL up, then the intercept -> TTPI, TTPF, VG ----
P34TPI:
  DVX0 = 0
  F0 = 0
  PASS := 6
P34TRY:
  XT = TTPI
  call BOTHAT
  call ELEV
  X = abs(F)
  if X < 10 goto P34OK
  X = TTPI
  if DVX0 > 0 goto P34SEC
  TTPI = TTPI - max(min(F / 16, 300), -300)
  goto P34NXT
P34SEC:
  TTPI = TTPI - max(min(F * (TTPI - DVX0) / (F - F0), 300), -300)
P34NXT:
  DVX0 = X
  F0 = F
  native COUNTP
  if PASS is 0 goto P34OK
  goto P34TRY
P34OK:
  AC = 1 / (2 / mag(AIM) - dot(UM, UM) / ${MOON_MU})
  TTPF = TTPI + ${TRANSFER_ANGLE_RAD / Math.sqrt(MOON_MU)} * AC * sqrt(AC)
  XT = TTPI
  # Fall through to the intercept

# ---- P35: the burn at XT that meets Columbia at TTPF -> VG ----
P35MCC:
  TIG = XT
  call BOTHAT
  BV = XV
  PR = AIM
  PV = UM
  PT = XT
  PTE = TTPF
  call COAST
  AIM = PR
  XT2 = TTPF
  call SHOOT
  VG = XV - BV
  return
`;

/** The rendezvous programs' sequence: tracking, solving and the RCS burns. */
export const RENDEZVOUS_LISTING = `
# ---- P20 and P32 to P35: point the radar, take marks and show the relative state ----
TRACKS:
  if PNEW is 0 goto TRACK1
  AVGON := 0
  RR_NEW := 0
  TMARK = NOW
  if NEAR is 0 goto TRACK1
  # P20 was left with a lock. Beside Columbia that was to dock: she is still where she was
  A2 = dot(NEARR, NEARR)
  if A2 > ${BESIDE_M ** 2} goto TRACK0
  NEARV = 0 * NEARV
  TNEAR = NOW
TRACK0:
  call ADRIFT
TRACK1:
  if RR_NEW is 1 goto TRACKR
  if NEAR is 0 goto TRACKA
  X = NOW - TNEAR
  if X < ${LOCK_LOST_SEC} goto TRACKA
  call ADRIFT
TRACKA:
  if NOW < TMARK goto TRACKP
  native RRASK
TRACKP:
  if NEAR is 1 goto TRACKN
  XT = NOW
  call BOTHAT
  DR = AIM - XR
  RNG = mag(DR)
  DIR = (1 / RNG) * DR
  RDOT = dot(UM - XV, DIR)
  call POINTX
  ELV = 360 * arctan(dot(DIR, unit(XR)), sqrt(max(1 - dot(DIR, unit(XR)) * dot(DIR, unit(XR)), 0)))
TRACKX:
  return
TRACKN:
  DBAND := ${FINE_DEADBAND_CDU}
  return

# A reading: the antenna's angles turn through the gimbal angles onto platform axes
TRACKR:
  RR_NEW := 0
  NOW = 0.01 * float(RR_TIME, 28)
  RHO = ${RENDEZVOUS_RADAR_SCALES.RANGE_LOW_M} * float(RR_R, 28)
  if RR_HI is 0 goto TRACKS1
  RHO = ${RENDEZVOUS_RADAR_SCALES.RANGE_HIGH_M} * float(RR_R, 28)
TRACKS1:
  RD = ${-RENDEZVOUS_RADAR_SCALES.RATE_MPS} * (float(RR_D, 28) - ${RENDEZVOUS_RADAR_SCALES.RATE_ZERO})
  BDX = copy(RR_CX, 3)
  call AXES
  LOS = (coscdu(RR_T) * coscdu(RR_S)) * XB + sincdu(RR_T) * YB
  LOS = LOS + (coscdu(RR_T) * sincdu(RR_S)) * ZB
  if PROG_ID is 20 goto TRACK2
  goto TRACKM
TRACK2:
  # Close in, the crew are thrusting by hand: follow the radar and leave the state alone
  DR = RHO * LOS
  if NEAR is 1 goto TRACK3
  if RHO > ${CLOSE_RANGE_M} goto TRACKM
  NEAR := 1
  NEARV = RD * LOS
  goto TRACK4
TRACK3:
  X = NOW - TNEARA
  if X < ${NEAR_SPEED_SEC} goto TRACK5
  NEARV = (1 / X) * (DR - NEARA)
TRACK4:
  NEARA = DR
  TNEARA = NOW
TRACK5:
  NEARR = DR
  TNEAR = NOW
  if RHO > ${FAR_AGAIN_M} goto ADRIFT
  RNG = RHO
  RDOT = RD
  DIR = LOS
  TMARK = NOW
  call POINTX
  return
# ---- No longer close, or the lock is lost: the state again, from where the radar last had Columbia
ADRIFT:
  NEAR := 0
  TMARK = NOW
  COLS := 0
  PR = CR
  PV = CV
  PT = CT
  PTE = TNEAR
  call COAST
  LR = PR - NEARR
  LV = PV - NEARV
  LT = TNEAR
  call WINIT
  return
TRACKM:
  TMARK = NOW + ${MARK_INTERVAL_SEC}
  call MARK
  return

# ---- P32 to P35: a first answer at once, and the one to burn after PROCEED ----
SOLVE:
  if ST is 2 goto SOLVE1
  if ST is 1 goto SOLVE1
  VGOK := 0
  if PROG_ID is 32 goto SOLVEC
SOLVET:
  if HAVTPI is 0 goto SOLVEX
SOLVE0:
  PRO_KEY := 0
  call BURNS
  ST := 1
  return
SOLVEC:
  if HAVCSI is 0 goto SOLVEX
  goto SOLVET
SOLVE1:
  # Each PROCEED asks for a new answer, whoever pressed the one before
  if PRO_KEY is 0 goto SOLVEX
  PRO_KEY := 0
  DSKY_FLASH := 0
  READY := 0
  VGOK := 0
  call BURNS
  ST := 2
  if PRO_KEY is 1 goto SOLVE1
  VGOK := 1
SOLVEX:
  TGO = TIG - NOW
  return
BURNS:
  SOLVING := 1
  if PROG_ID is 32 goto BURN32
  if PROG_ID is 33 goto BURN33
  if PROG_ID is 34 goto BURN34
  XT = TTPI + ${MIDCOURSE_SEC[0]}
  X = XT - NOW
  if X > 60 goto BURN35
  XT = TTPI + ${MIDCOURSE_SEC[1]}
BURN35:
  call P35MCC
  goto BURNSH
BURN32:
  call P32CSI
  goto BURNSH
BURN33:
  call P33CDH
  goto BURNSH
BURN34:
  call P34TPI
BURNSH:
  # The burn on local axes at ignition, for N81
  SOLVING := 0
  UR = unit(XR)
  PN = unit(cross(CR, CV))
  SHV.X = dot(VG, cross(PN, UR))
  SHV.Y = -dot(VG, PN)
  SHV.Z = -dot(VG, UR)
  READY := 2
  return
`;

/** P41: a burn with the RCS jets. */
export const RCS_BURN_LISTING = `
# ---- P41: an RCS burn of VG, centred on TIG ----
P41RUN:
  if ST is 1 goto P41CNT
  if ST is 2 goto P41FLY
  if ST is 3 goto P41OUT
  X = TIG - NOW
  if VGOK is 0 goto P41BAD
  if X < 40 goto P41BAD
  VGOK := 0
  UP99 := 0
  DSKY_FLASH := 0
  X = mag(VG)
  TBURN = X * MASSA / ${RCS_Z_N}
  if X < ${TURN_FOR_BURN_MPS} goto P41STY
  DIR = (1 / X) * VG
  call POINTZ
  goto P41SET
P41STY:
  native HOLDATT
P41SET:
  ST := 1
P41OUT:
  return
P41BAD:
  call REFUSE
  return

P41CNT:
  TGO = TIG - 0.5 * TBURN - NOW
  if TGO < -10 goto P41BAD
  if TGO > 10 goto P41OUT
  if UP99 is 1 goto P41ARM
  UP99 := 1
  AVGON := 1
  call MARKUP
  call ASK99
  return
P41ARM:
  if PRO_KEY is 0 goto P41OUT
  if TGO > 0.3 goto P41OUT
  native TAKEDV
  NOW = 0.01 * float(NOWD, 28)
  call MARKUP
  GR = LR
  call GRAV
  LG = GA
  TRM = 4
  call PUSH
  ST := 2
  return

P41FLY:
  X = NOW - LT
  if X < 1.9 goto P41OUT
  call SENSE
  VG = VG - DV
  # A whole reading without thrust, then trim what is left
  if TRX is 0 goto P41FY
  goto P41ON
P41FY:
  if TRY is 0 goto P41FZ
  goto P41ON
P41FZ:
  if TRZ is 0 goto P41QT
P41ON:
  SETTLE := 0
  return
P41QT:
  if SETTLE is 1 goto P41TRM
  SETTLE := 1
  return
P41TRM:
  X = mag(VG)
  if X < 0.03 goto P41END
  TRM = TRM - 1
  if TRM < 0.5 goto P41END
  call PUSH
  return
P41END:
  AVGON := 0
  MASSA = MASSA * (1 - TBURN * ${RCS_Z_N / RCS_EXHAUST_MPS} / MASSA)
  call MARKCM
  ST := 3
  return

# Jet times on each body axis for VG
PUSH:
  SETTLE := 0
  BDX = copy(CDUX, 3)
  call AXES
  X = ${1 / (RCS_XY_N * JET_TIME_UNIT_SEC)} * MASSA
  PUX = fix(X * dot(VG, XB), 14)
  PUY = fix(X * dot(VG, YB), 14)
  PUZ = fix(${RCS_XY_N / RCS_Z_N} * X * dot(VG, ZB), 14)
  native PUSHJ
  return
`;

/** What the interpreter runs each time it is woken, and what the other listings share. */
export const CONTROL_LISTING = `
MAIN:
  native CLOCK
  NOW = 0.01 * float(NOWD, 28)
  if CM_NEW is 0 goto MAINK
  # Columbia's state vector has come up
  CM_NEW := 0
  CT = 0.01 * float(CM_T, 28)
  CR.X = float(CM_RX, 21)
  CR.Y = float(CM_RY, 21)
  CR.Z = float(CM_RZ, 21)
  CV.X = float(CM_VX, 11)
  CV.Y = float(CM_VY, 11)
  CV.Z = float(CM_VZ, 11)
  HAVC := 1
MAINK:
  # A keyed time: N33 liftoff, N11 CSI, N37 TPI
  if N_OFF is 0 goto MAINC
  N_OFF := 0
  TIG = 0.01 * float(T_OFF, 28)
  HAVT := 1
MAINC:
  if N_CSI is 0 goto MAINT
  N_CSI := 0
  TCSI = 0.01 * float(T_CSI, 28)
  HAVCSI := 1
MAINT:
  if N_TPI is 0 goto MAINP
  N_TPI := 0
  TTPI = 0.01 * float(T_TPI, 28)
  HAVTPI := 1
MAINP:
  if PNEW is 0 goto MAINQ
  ST := 0
  TGO = 0
  PRO_KEY := 0
  SETTLE := 0
  READY := 0
MAINQ:
  # A wide deadband saves propellant while nothing is under way
  DBAND := ${WIDE_DEADBAND_CDU}
  if PROG_ID is 0 goto MAIND
  if PROG_ID is 12 goto MAIN12
  if HAVC is 0 goto MAINNO
  if PROG_ID is 41 goto MAIN41
  call TRACKS
  if PROG_ID is 20 goto MAIND
  call SOLVE
  goto MAIND
MAINNO:
  call REFUSE
  goto MAIND
MAIN41:
  DBAND := ${FINE_DEADBAND_CDU}
  call P41RUN
  goto MAIND
MAIN12:
  DBAND := ${FINE_DEADBAND_CDU}
  call P12RUN
MAIND:
  PNEW := 0
  call SHOW
  # Flash for a solution once the numbers that go with it are on display
  if READY is 0 goto MAINZ
  if READY is 2 goto MAINY
  DSKY_FLASH := 1
  READY := 0
  goto MAINZ
MAINY:
  READY := 1
MAINZ:
  yield

# ---- Too late, or something is missing: alarm 1703 and P00 ----
REFUSE:
  native REJECT
  HAVT := 0
  AVGON := 0
  return

# ---- Flash V99: the engine waits for PROCEED ----
ASK99:
  PRO_KEY := 0
  DSKY_VERB := 99
  DSKY_FLASH := 1
  return

# ---- Take over the velocity felt since the last time and fly the state through it ----
SENSE:
  native TAKEDV
  NOW = 0.01 * float(NOWD, 28)
  DV.X = ${PIPA_MPS} * float(DVT, 14)
  DV.Y = ${PIPA_MPS} * float(DVTY, 14)
  DV.Z = ${PIPA_MPS} * float(DVTZ, 14)
  call AVGG
  return

# ---- Gimbal angles that point body Z, or body X, along DIR ----
POINTZ:
  CDUY_CMD = cdu(arctan(DIR.X, DIR.Z))
  CDUX_CMD = cdu(arctan(-1 * DIR.Y, sqrt(DIR.X * DIR.X + DIR.Z * DIR.Z)))
  CDUZ_CMD := 0
  return
POINTX:
  CDUY_CMD = cdu(arctan(-1 * DIR.Z, DIR.X))
  CDUZ_CMD = cdu(arctan(DIR.Y, sqrt(DIR.X * DIR.X + DIR.Z * DIR.Z)))
  CDUX_CMD := 0
  return

# ---- Body axes on platform axes, from the gimbal angles in BDX, BDY and BDZ ----
AXES:
  XB.X = coscdu(BDY) * coscdu(BDZ)
  XB.Y = sincdu(BDZ)
  XB.Z = -1 * sincdu(BDY) * coscdu(BDZ)
  YB.X = sincdu(BDY) * sincdu(BDX) - coscdu(BDY) * sincdu(BDZ) * coscdu(BDX)
  YB.Y = coscdu(BDZ) * coscdu(BDX)
  YB.Z = sincdu(BDY) * sincdu(BDZ) * coscdu(BDX) + coscdu(BDY) * sincdu(BDX)
  ZB = cross(XB, YB)
  return

# ---- The noun on display, unless an alarm or a data load has the registers ----
SHOW:
  if KEY_MODE is 4 goto SHOWX
  if LAST_ALARM is 0 goto SHOWN
SHOWX:
  return
SHOWN:
  # A noun keyed while this runs sets BLANKS again
  if BLANKS is 0 goto SHOWD
  BLANKS := 2
  call SHOWD
  if BLANKS is 1 goto SHOWX
  BLANKS := 0
  return
SHOWD:
  if DISP_NOUN is 74 goto SHOW74
  if DISP_NOUN is 76 goto SHOW76
  if DISP_NOUN is 81 goto SHOW81
  if DISP_NOUN is 54 goto SHOW54
  DSKY_R1 := 0
  DSKY_R2 := 0
  DSKY_R3 := 0
  return
SHOW74:
  # Time to go (s) and what is left to gain (0.1 m/s)
  DSKY_R1 = fix(TGO, 14)
  DSKY_R2 = fix(10 * mag(VG), 14)
  DSKY_R3 := 0
  return
SHOW76:
  # Horizontal speed (m/s), radial speed (0.1 m/s), height (10 m)
  DSKY_R1 = fix(VH, 14)
  DSKY_R2 = fix(10 * VR, 14)
  DSKY_R3 = fix(0.1 * (RM - ${MOON_RADIUS}), 14)
  return
SHOW81:
  # The next burn: forward, right and down (0.1 m/s)
  DSKY_R1 = fix(10 * SHV.X, 14)
  DSKY_R2 = fix(10 * SHV.Y, 14)
  DSKY_R3 = fix(10 * SHV.Z, 14)
  return
SHOW54:
  # Range (100 m), range rate (0.1 m/s), Columbia's elevation (0.1 deg)
  DSKY_R1 = fix(0.01 * RNG, 14)
  DSKY_R2 = fix(10 * RDOT, 14)
  DSKY_R3 = fix(10 * ELV, 14)
  return
`;

/** Where the listings' own cells start and must end. */
const FIRST_CELL = 0o1130;
const LAST_CELL = 0o3777;

const at = (type: CellType, cells: Readonly<Record<string, number>>): InterpretiveCells =>
  Object.fromEntries(Object.entries(cells).map(([name, addr]) => [name, { addr, type }]));

const A = ASCENT_ERASABLE;
const N = ORBIT_NAV_ERASABLE;

/** Lay out the listings' cells beside the ones they share with the basic opcodes. */
export function rendezvousCells(luminary: Readonly<Record<string, number>>): InterpretiveCells {
  const from = (names: string): Record<string, number> =>
    Object.fromEntries(names.split(/\s+/).map((name) => [name, luminary[name]]));
  return {
    ...own,
    ...at("word", {
      ...from(`PROG_ID KEY_MODE LAST_ALARM DISP_NOUN DSKY_VERB DSKY_FLASH DSKY_R1 DSKY_R2 DSKY_R3
        CDUX_CMD CDUY_CMD CDUZ_CMD`),
      CDUX: 0o32,
      PNEW: A.PNEW,
      AVGON: A.AVGON,
      PRO_KEY: A.PRO_KEY,
      PASS: A.PASS,
      ENG_BIT: A.ENG_BIT,
      CUT_ON: A.CUT_ON,
      PUX: A.PUX,
      PUY: A.PUY,
      PUZ: A.PUZ,
      SOLVING: A.SOLVING,
      TRX: A.TRX,
      TRY: A.TRY,
      TRZ: A.TRZ,
      RR_NEW: A.RR_NEW,
      RR_S: A.RR_S,
      RR_T: A.RR_T,
      RR_CX: A.RR_CX,
      RR_HI: A.RR_HI,
      DBAND: A.DBAND,
      BLANKS: A.BLANKS,
      N_OFF: A.N_OFF,
      N_CSI: A.N_CSI,
      N_TPI: A.N_TPI,
      HAVE_76: A.HAVE_76,
      N76_1H: A.N76_1H,
      N76_1L: A.N76_1L,
      N76_2H: A.N76_2H,
      N76_2L: A.N76_2L,
      CM_NEW: A.CM_NEW,
    }),
    ...at("double", {
      ...from("NAV_RX NAV_RY NAV_RZ"),
      LS_T: N.LS_T,
      LS_X: N.LS_X,
      LS_Y: N.LS_Y,
      LS_Z: N.LS_Z,
      CUT_T: A.CUT_T,
      T_OFF: A.T_OFF,
      T_CSI: A.T_CSI,
      T_TPI: A.T_TPI,
      DVT: A.DVT,
      DVTY: A.DVTY,
      DVTZ: A.DVTZ,
      NOWD: A.NOWD,
      RR_R: A.RR_R,
      RR_D: A.RR_D,
      RR_TIME: A.RR_TIME,
      CM_T: A.CM_BUF,
      CM_RX: A.CM_BUF + 2,
      CM_RY: A.CM_BUF + 4,
      CM_RZ: A.CM_BUF + 6,
      CM_VX: A.CM_BUF + 8,
      CM_VY: A.CM_BUF + 10,
      CM_VZ: A.CM_BUF + 12,
    }),
  };
}

const own = layOutCells(FIRST_CELL, LAST_CELL, RENDEZVOUS_CELLS);

/** Where the listings keep Eagle's state, for a checkpoint to fill in and the downlink to read. */
export const RENDEZVOUS_ERASABLE = {
  LR: own.LR,
  LV: own.LV,
  LT: own.LT,
  CR: own.CR,
  CV: own.CV,
  CT: own.CT,
  POLE: own.POLE,
  MASSA: own.MASSA,
  VG: own.VG,
  TGO: own.TGO,
  DVM: own.DVM,
  TIG: own.TIG,
  ERRORS: COLUMNS.map((c) => [own[`W${c}R`], own[`W${c}V`]] as const),
} as const;

const LISTINGS = [
  [0o17, "RVCTRL", CONTROL_LISTING, "what runs when"],
  [0o20, "COASTING", NAVIGATION_LISTING, "orbit propagation and average-G"],
  [0o21, "P12GUIDE", ASCENT_LISTING, "P12, powered ascent"],
  [0o25, "P12SEQ", ASCENT_CONTROL_LISTING, "P12, its sequence"],
  [0o22, "RVTRACK", TRACKING_LISTING, "P20, radar navigation"],
  [0o23, "RVTARGET", TARGETING_LISTING, "P32 and shared targeting"],
  [
    0o26,
    "RVINTCPT",
    INTERCEPT_LISTING + RCS_BURN_LISTING,
    "P33 to P35, intercept targeting, and P41",
  ],
  [0o24, "RVBURNS", RENDEZVOUS_LISTING, "tracking and solving"],
] as const;

/** Every listing in its own switched bank. */
export const rendezvousSource = (cells: InterpretiveCells): string =>
  LISTINGS.map(
    ([bank, routine, listing, what]) => `
# ==============================================================================
# BANK ${bank.toString(8)}: INTERPRETIVE, ${what}
# ==============================================================================
        BANK    ${bank.toString(8)}
        SETLOC  2000
${assembleInterpretive(routine, listing, cells)}
`
  ).join("");
