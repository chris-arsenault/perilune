/**
 * Block II assembly for Eagle's ascent stage (banks 15 and 16 of LUMINARY): what has to happen on
 * time while the interpretive listings work out where to go.
 *
 * - `ASCSERV`, every 200 ms once P12 has been selected: reads the accelerometers and gimbal
 *   angles, turns the velocity felt onto platform axes, obeys ENGINE STOP and wakes the listings.
 * - `RADAR` reads the rendezvous radar through `RNRAD` and `RADARRUPT`.
 * - `ASCDAP`, every 100 ms: attitude control and translation for the light ascent stage. Jets are
 *   timed to 0.625 ms by `T6RUPT`, which also cuts off the ascent engine.
 */

/** Unswitched cells of the ascent programs. */
export const ASCENT_ERASABLE = {
  ASC_ON: 0o0654, // 1 from the first selection of P12
  PNEW: 0o0655, // 1 when the program has changed
  PLAST: 0o0656,
  AVGON: 0o0657, // 1 while velocity felt is being kept
  DAPON: 0o0660, // 1 once the ship is off the ground
  ENG_BIT: 0o0661, // Channel 11 bit that holds the ascent engine on
  CUT_ON: 0o0662, // 1 when CUT_T is the cutoff time
  CUT_T: 0o0663, // DP, cs
  AS_T: 0o0665, // Time of this reading (DP, cs)
  DVA: 0o0667, // Velocity felt on platform axes (3 DP, pulses)
  DVT: 0o0675, // The same, taken over by the listing
  DVTY: 0o0677,
  DVTZ: 0o0701,
  NOWD: 0o0703, // Time it was taken (DP)
  TRX: 0o0705, // Translation still to do on each body axis (2.5 ms of thrust)
  TRY: 0o0706,
  TRZ: 0o0707,
  AS_RET: 0o0710,

  // Autopilot (T5RUPT): one word per axis
  WHX: 0o0711, // Estimated rate (CDU units per 100 ms, x 16)
  DHX: 0o0714, // Estimated disturbance (the same per 100 ms)
  APX: 0o0717, // Change of rate just commanded
  ONX: 0o0722, // Jet on-time (0.625 ms)
  AD_I: 0o0725,
  AD_LEFT: 0o0726,
  AD_THC: 0o0727,
  // Jet timeline: up to three words for each channel, with their durations
  S5T: 0o0730, // 4 words
  S5W: 0o0734, // 4 words
  S6T: 0o0740,
  S6W: 0o0744,
  T6_SET: 0o0750, // What TIME6 was last set to
  E_CUT: 0o0751, // Time to engine cutoff within this 100 ms

  // Rendezvous radar
  RR_ST: 0o0752, // 0 idle, 1 waiting for range, 2 waiting for range rate
  RR_NEW: 0o0753,
  RR_R: 0o0754, // DP counts
  RR_D: 0o0756, // DP counts
  RR_S: 0o0760, // Shaft and trunnion angles
  RR_T: 0o0761,
  RR_CX: 0o0762, // Gimbal angles at the reading
  RR_CY: 0o0763,
  RR_CZ: 0o0764,
  RR_TIME: 0o0765, // DP, cs
  RR_HI: 0o0767, // 1 when the range is on the high scale

  // Keyed and uplinked data
  LD_NOUN: 0o0770, // Noun of the last load
  HAVE_76: 0o0771,
  N76_1H: 0o0772, // First three and last two digits of each register
  N76_1L: 0o0773,
  N76_2H: 0o0774,
  N76_2L: 0o0775,
  CM_NEW: 0o0776, // Columbia's state vector has come up
  CM_BUF: 0o1000, // 14 words
  PRO_KEY: 0o1016, // Set by the PROCEED key
  PASS: 0o1017, // Loop counter of the listings
  PUX: 0o1020, // Translation worked out for the jets, before it becomes TRX to TRZ
  PUY: 0o1021,
  PUZ: 0o1022,
  SOLVING: 0o1023, // 1 during a long solution, which a change of program cuts short
  // Keyed times (DP, cs), each followed by a flag for the listings
  T_OFF: 0o1024,
  N_OFF: 0o1026,
  T_CSI: 0o1027,
  N_CSI: 0o1031,
  T_TPI: 0o1032,
  N_TPI: 0o1034,
  RR_LATE: 0o1035, // Requests made while a reading was still to come
  DBAND: 0o1036, // Attitude deadband (CDU units)
  BLANKS: 0o1037, // The registers stay blank until the listings have the new noun's numbers
} as const;

/** Rendezvous-radar bits on channel 0o13 (out) and 0o33 (in, active low), beside the landing radar's. */
export const RENDEZVOUS_RADAR_BITS = {
  READ_RANGE: 0o00100,
  READ_RATE: 0o00200,
  DATA_GOOD: 0o00020,
  HIGH_SCALE: 0o00040,
} as const;

/** Rendezvous-radar counts, as the real radar scaled them. */
export const RENDEZVOUS_RADAR_SCALES = {
  /** 9.38 ft per count, up to 50.6 nautical miles. */
  RANGE_LOW_M: 9.38 * 0.3048,
  /** 75.04 ft per count beyond that. */
  RANGE_HIGH_M: 75.04 * 0.3048,
  RATE_ZERO: 17_000,
  /** 0.6278 ft/s per count, more counts closing faster. */
  RATE_MPS: 0.6278 * 0.3048,
} as const;

/** Beyond 50.6 nautical miles the range comes on the high scale (m). */
export const RR_LOW_SCALE_MAX_M = 50.6 * 1_852;

/** Translation-controller bits on channel 0o31, active low, above the landing switches. */
export const TRANSLATION_BITS = {
  PLUS_X: 0o00100,
  MINUS_X: 0o00200,
  PLUS_Y: 0o00400,
  MINUS_Y: 0o01000,
  PLUS_Z: 0o02000,
  MINUS_Z: 0o04000,
} as const;

/** Channel 0o11: engine on. */
export const ENGINE_ON_BIT = 0o10000;

/** The ascent stage's DAP: jet table entries, as channel words. */
const JETS = {
  ROLL: { plus2: 0o201, minus2: 0o102, plus4: 0o245, minus4: 0o132 },
  PITCH: { plus2: 0o006, minus2: 0o011, plus4: 0o226, minus4: 0o151 },
  YAW: { plus2: 0o021, minus2: 0o104, plus4: 0o231, minus4: 0o146 },
} as const;

const octal = (value: number): string =>
  `OCT     ${(value & 0o77777).toString(8).padStart(5, "0")}`;

/** One row of body-to-platform rotation, applied to this cycle's accelerometer pulses. */
const turnPulses = (row: number): string =>
  [0, 1, 2]
    .map(
      (c) => `        CA      M_P${"XYZ"[c]}
        MP      M_R${row}${c}
        DAS     DVA + ${2 * row}
`
    )
    .join("");

const matrixProduct = (a: string, b: string, to: string): string => `        CA      ${a}
        MP      ${b}
        TS      ${to}
`;

/** Move the timeline of one jet channel on by the time in I_TMP0. */
const stepTimeline = (channel: 5 | 6): string => `        CA      S${channel}T
        SU      I_TMP0
        TS      S${channel}T
        BZMF    T6_NEXT${channel}
        TCF     T6_KEEP${channel}
T6_NEXT${channel}:
        CA      S${channel}T + 1
        TS      S${channel}T
        CA      S${channel}T + 2
        TS      S${channel}T + 1
        CA      A_FOREVER
        TS      S${channel}T + 2
        CA      S${channel}W + 1
        TS      S${channel}W
        WRITE   ${channel === 5 ? "CHAN_PYJETS" : "CHAN_ROLLJETS"}
        CA      S${channel}W + 2
        TS      S${channel}W + 1
        CA      ZERO
        TS      S${channel}W + 2
T6_KEEP${channel}:
`;

/** Add a stretch of jets, I_TMP3 long and with channel word I_TMP4, to a timeline. */
const addStretch = (channel: 5 | 6): string => `AD_ADD${channel}:
        CA      I_TMP3
        BZF     AD_ADD${channel}X
        INDEX   AD_LEFT
        TS      S${channel}T
        CA      I_TMP4
        INDEX   AD_LEFT
        TS      S${channel}W
        INCR    AD_LEFT
        CS      I_TMP3
        ADS     I_TMP5
AD_ADD${channel}X:
        RETURN
`;

const clearTimeline = (channel: 5 | 6): string => `        CA      ZERO
        TS      AD_LEFT
        TS      S${channel}W
        TS      S${channel}W + 1
        TS      S${channel}W + 2
        CA      A_FOREVER
        TS      S${channel}T
        TS      S${channel}T + 1
        TS      S${channel}T + 2
        CA      A_TICK
        TS      I_TMP5                  # Time left in this 100 ms
`;

/** Jets for a turn about one axis: ONX is the on-time with two jets, signed. */
const turnStretch = (
  axis: 0 | 1 | 2,
  channel: 5 | 6,
  table: { plus2: number; minus2: number; plus4: number; minus4: number }
): { code: string; constants: string } => {
  const n = `AD_R${axis}`;
  return {
    code: `        CA      ONX + ${axis}
        BZF     ${n}_X
        BZMF    ${n}_N
        TS      I_TMP3
        AD      AM_TICK
        BZMF    ${n}_P2
        CA      I_TMP3                  # More than two jets can do: four for half as long
        MP      A_HALF                  # SR belongs to the work interrupted
        TS      I_TMP3
        CA      ${n}_K1
        TCF     ${n}_GO
${n}_P2:
        CA      ${n}_K0
        TCF     ${n}_GO
${n}_N: COM
        TS      I_TMP3
        AD      AM_TICK
        BZMF    ${n}_N2
        CA      I_TMP3
        MP      A_HALF                  # SR belongs to the work interrupted
        TS      I_TMP3
        CA      ${n}_K3
        TCF     ${n}_GO
${n}_N2:
        CA      ${n}_K2
${n}_GO:
        TS      I_TMP4
        CA      I_TMP5                  # No longer than is left
        SU      I_TMP3
        BZMF    ${n}_CUT
        TCF     ${n}_ADD
${n}_CUT:
        CA      I_TMP5
        TS      I_TMP3
${n}_ADD:
        TC      AD_ADD${channel}
${n}_X:
`,
    constants: `${n}_K0:        ${octal(table.plus2)}
${n}_K1:        ${octal(table.plus4)}
${n}_K2:        ${octal(table.minus2)}
${n}_K3:        ${octal(table.minus4)}
`,
  };
};

const TURNS = [
  turnStretch(0, 5, JETS.ROLL),
  turnStretch(1, 5, JETS.PITCH),
  turnStretch(2, 6, JETS.YAW),
] as const;

/** Jets for translation on one axis: the hand controller, else what the listing asked for. */
const moveStretch = (
  axis: "X" | "Y" | "Z",
  channel: 5 | 6,
  plusJets: number,
  minusJets: number
): { code: string; constants: string } => {
  const n = `AD_T${axis}`;
  const plus = TRANSLATION_BITS[`PLUS_${axis}`];
  const minus = TRANSLATION_BITS[`MINUS_${axis}`];
  return {
    code: `        CA      I_TMP5
        BZMF    ${n}_X
        TS      I_TMP3
        CA      AD_THC
        MASK    ${n}_BP
        BZF     ${n}_HP
        CA      AD_THC
        MASK    ${n}_BM
        BZF     ${n}_HM
        CA      TR${axis}
        BZF     ${n}_X
        BZMF    ${n}_M
        # Plus: the time wanted, or all that is left
        TS      I_TMP2
        AD      AM_LONG
        BZMF    ${n}_PS
        TCF     ${n}_PF
${n}_PS:
        CA      I_TMP2
        MP      A_FOUR
        CA      L
        TS      I_TMP4
        SU      I_TMP5
        BZMF    ${n}_PL
        TCF     ${n}_PF
${n}_PL:
        CA      I_TMP4
        TS      I_TMP3
        CA      ZERO
        TS      TR${axis}
        TCF     ${n}_HP
${n}_PF:
        CA      I_TMP3
        MP      A_QUARTER
        COM
        ADS     TR${axis}
${n}_HP:
        CA      ${n}_JP
        TCF     ${n}_GO
${n}_M: COM
        TS      I_TMP2
        AD      AM_LONG
        BZMF    ${n}_MS
        TCF     ${n}_MF
${n}_MS:
        CA      I_TMP2
        MP      A_FOUR
        CA      L
        TS      I_TMP4
        SU      I_TMP5
        BZMF    ${n}_ML
        TCF     ${n}_MF
${n}_ML:
        CA      I_TMP4
        TS      I_TMP3
        CA      ZERO
        TS      TR${axis}
        TCF     ${n}_HM
${n}_MF:
        CA      I_TMP3
        MP      A_QUARTER
        ADS     TR${axis}
${n}_HM:
        CA      ${n}_JM
${n}_GO:
        TS      I_TMP4
        TC      AD_ADD${channel}
${n}_X:
`,
    constants: `${n}_BP:        ${octal(plus)}
${n}_BM:        ${octal(minus)}
${n}_JP:        ${octal(plusJets)}
${n}_JM:        ${octal(minusJets)}
`,
  };
};

const MOVES = {
  X: moveStretch("X", 6, 0o024, 0o101),
  Y: moveStretch("Y", 6, 0o240, 0o012),
  Z: moveStretch("Z", 5, 0o125, 0o252),
} as const;

export const ASCENT_SOURCE = `
# ==============================================================================
# BANK 15 (SWITCHED 0o2000..0o3777): ASCENT STAGE, EVERY 200 ms, AND THE RENDEZVOUS RADAR
# ==============================================================================
        BANK    15
        SETLOC  2000

        ROUTINE ASCSERV
ASCSERV_ENTRY:
        QXCH    AS_RET
        INHINT
        CA      ZERO
        TS      NAV_CATCHUP
        XCH     PIPAX
        TS      M_PX
        CA      ZERO
        XCH     PIPAY
        TS      M_PY
        CA      ZERO
        XCH     PIPAZ
        TS      M_PZ
        CA      CDUX
        TS      M_TMP9
        CA      CDUY
        TS      M_TMP8
        CA      CDUZ
        TS      M_TMP7
        DCA     TIME2
        DXCH    AS_T
        RELINT

        CA      AVGON
        BZF     AS_COAST
        # Body axes to platform axes: turns about the inner, middle and outer gimbals
        CA      M_TMP9
        TS      M_ARG0
        TC      SINCOS
        CA      M_SIN
        TS      M_SX
        CA      M_COS
        TS      M_CX
        CA      M_TMP8
        TS      M_ARG0
        TC      SINCOS
        CA      M_SIN
        TS      M_SY
        CA      M_COS
        TS      M_CY
        CA      M_TMP7
        TS      M_ARG0
        TC      SINCOS
        CA      M_SIN
        TS      M_SZ
        CA      M_COS
        TS      M_CZ
${matrixProduct("M_CY", "M_CZ", "M_R00")}        CA      M_SZ
        TS      M_R10
        CA      M_SY
        MP      M_CZ
        COM
        TS      M_R20
${matrixProduct("M_SZ", "M_CX", "M_TMP4")}${matrixProduct("M_SZ", "M_SX", "M_TMP5")}${matrixProduct(
  "M_CY",
  "M_TMP4",
  "M_TMP6"
)}        CA      M_SY
        MP      M_SX
        SU      M_TMP6
        TS      M_R01
${matrixProduct("M_CZ", "M_CX", "M_R11")}${matrixProduct("M_SY", "M_TMP4", "M_TMP6")}        CA      M_CY
        MP      M_SX
        AD      M_TMP6
        TS      M_R21
${matrixProduct("M_CY", "M_TMP5", "M_TMP6")}        CA      M_SY
        MP      M_CX
        AD      M_TMP6
        TS      M_R02
        CA      M_CZ
        MP      M_SX
        COM
        TS      M_R12
${matrixProduct("M_SY", "M_TMP5", "M_TMP6")}        CA      M_CY
        MP      M_CX
        SU      M_TMP6
        TS      M_R22
${turnPulses(0)}${turnPulses(1)}${turnPulses(2)}        TCF     AS_STOP
AS_COAST:
        CA      ZERO
        TS      DVA
        TS      DVA + 1
        TS      DVA + 2
        TS      DVA + 3
        TS      DVA + 4
        TS      DVA + 5

AS_STOP:
        # ENGINE STOP ends any burn
        READ    CHAN_MODE_FLAGS
        MASK    A_BIT_STOP
        BZF     AS_STOPS
        TCF     AS_WAKE
AS_STOPS:
        TC      ENGOFF
        CA      ZERO
        TS      TRX
        TS      TRY
        TS      TRZ

AS_WAKE:
        # Put a keyed time where it belongs before the next one can be keyed
        INHINT
        CA      HAVE_TIG
        BZF     AS_TIMED
        CA      ZERO
        TS      HAVE_TIG
        CA      LD_NOUN
        AD      AM_N33
        BZF     AS_T33
        CA      LD_NOUN
        AD      AM_N11
        BZF     AS_T11
        DCA     EXT_TIG_HI
        DXCH    T_TPI
        CA      A_ONE
        TS      N_TPI
        TCF     AS_TIMED
AS_T33: DCA     EXT_TIG_HI
        DXCH    T_OFF
        CA      A_ONE
        TS      N_OFF
        TCF     AS_TIMED
AS_T11: DCA     EXT_TIG_HI
        DXCH    T_CSI
        CA      A_ONE
        TS      N_CSI
AS_TIMED:
        RELINT
        # Start the listings again unless they are still at work
        CA      IP_ON
        BZF     AS_START
        # A solution takes minutes: drop it when the crew selects another program
        CA      SOLVING
        BZF     AS_DONE
        CA      PROG_ID
        SU      PLAST
        BZF     AS_DONE
AS_START:
        CA      ZERO
        TS      SOLVING
        TS      IT_SP
        CA      A_MAIN
        TS      IP_PC
        CA      A_MAIN_BB
        TS      IP_BB
        CA      A_ONE
        TS      IP_ON
AS_DONE:
        QXCH    AS_RET
        RETURN

# ---- Called from the listings ----
CLOCK:  # The time of the last reading, and whether the program has changed
        DCA     AS_T
        DXCH    NOWD
        CA      PROG_ID
        SU      PLAST
        BZF     CK_SAME
        CA      A_ONE
        TS      PNEW
        CA      PROG_ID
        TS      PLAST
        # Whatever the last program was thrusting for is over
        CA      ZERO
        TS      TRX
        TS      TRY
        TS      TRZ
CK_SAME:
        RETURN

REJECT: # Give up the program, unless the crew has already chosen another
        INHINT
        CA      PROG_ID
        SU      PLAST
        BZF     RJ_GO
        RELINT
        RETURN
RJ_GO:  CA      A_ALARM
        TS      LAST_ALARM
        CA      ZERO
        TS      PROG_ID
        RELINT
        RETURN

PUSHJ:  # Start the jets for the translation worked out, if the program is still selected
        INHINT
        CA      PROG_ID
        SU      PLAST
        BZF     PJ_GO
        RELINT
        RETURN
PJ_GO:  CA      PUX
        TS      TRX
        CA      PUY
        TS      TRY
        CA      PUZ
        TS      TRZ
        RELINT
        RETURN

TAKEDV: # Take over the velocity felt up to the last reading
        CA      ZERO
        ZL
        DXCH    DVA
        DXCH    DVT
        CA      ZERO
        ZL
        DXCH    DVA + 2
        DXCH    DVT + 2
        CA      ZERO
        ZL
        DXCH    DVA + 4
        DXCH    DVT + 4
        DCA     AS_T
        DXCH    NOWD
        RETURN

COUNTP: CA      PASS
        AD      AM_ONE
        TS      PASS
        RETURN

HOLDATT:
        CA      CDUX
        TS      CDUX_CMD
        CA      CDUY
        TS      CDUY_CMD
        CA      CDUZ
        TS      CDUZ_CMD
        RETURN

ENGON:  # Light the engine only if P12 is still the program and ENGINE STOP is not pressed
        INHINT
        CA      PROG_ID
        AD      AM_P12
        BZF     EN_STOP
        RELINT
        RETURN
EN_STOP:
        READ    CHAN_MODE_FLAGS
        MASK    A_BIT_STOP
        BZF     EN_NOT
        CA      A_ENG_ON
        TS      ENG_BIT
        WOR     CHAN_DSALMOUT
EN_NOT: RELINT
        RETURN
ENGOFF: CA      ZERO
        TS      ENG_BIT
        TS      CUT_ON
        CS      A_ENG_ON
        WAND    CHAN_DSALMOUT
        RETURN

STARTDAP:
        # The autopilot starts from rest
        CA      DAPON
        BZF     SD_GO
        RETURN
SD_GO:  CA      ZERO
        TS      WHX
        TS      WHX + 1
        TS      WHX + 2
        TS      DHX
        TS      DHX + 1
        TS      DHX + 2
        TS      APX
        TS      APX + 1
        TS      APX + 2
        CA      CDUX
        TS      CDUX_PREV
        CA      CDUY
        TS      CDUY_PREV
        CA      CDUZ
        TS      CDUZ_PREV
        CA      A_ONE
        TS      DAPON
        RETURN

# ---- Rendezvous radar: ask for the range; RADARRUPT brings it and the range rate follows ----
        ROUTINE RADAR
RRASK:  READ    CHAN_RADAR_DATA
        MASK    A_RR_GOOD
        BZF     RR_GO
        CA      ZERO
        TS      RR_ST
        RETURN
RR_GO:  INHINT
        CA      RR_ST
        BZF     RR_ASK
        # The last reading is still coming, unless it has been lost
        INCR    RR_LATE
        CA      RR_LATE
        AD      AM_FIVE
        BZMF    RR_BUSY
RR_ASK: CS      A_RR_BOTH
        WAND    CHAN_RADAR_CTRL
        CA      ZERO
        TS      RR_LATE
        CA      A_ONE
        TS      RR_ST
        CA      A_RR_RANGE
        WOR     CHAN_RADAR_CTRL
RR_BUSY:
        RELINT
        RETURN

RADRUPT_ENTRY:
        QXCH    I_RET1
        CA      RR_ST
        BZF     RP_DONE
        AD      AM_ONE
        BZF     RP_RANGE
        # Range rate
        CS      A_RR_RATE
        WAND    CHAN_RADAR_CTRL
        CA      RNRAD
        MASK    A_LO14
        TS      RR_D + 1
        CA      RNRAD
        TC      TOPBIT
        TS      RR_D
        CA      ZERO
        TS      RR_ST
        CA      A_ONE
        TS      RR_NEW
        TCF     RP_DONE
RP_RANGE:
        CS      A_RR_RANGE
        WAND    CHAN_RADAR_CTRL
        CA      RNRAD
        MASK    A_LO14
        TS      RR_R + 1
        CA      CDUX
        TS      RR_CX
        CA      CDUY
        TS      RR_CY
        CA      CDUZ
        TS      RR_CZ
        CA      OPTY
        TS      RR_S
        CA      OPTX
        TS      RR_T
        DCA     TIME2
        DXCH    RR_TIME
        READ    CHAN_RADAR_DATA
        MASK    A_RR_HIGH
        BZF     RP_HIGH
        CA      ZERO
        TCF     RP_SCALE
RP_HIGH:
        CA      A_ONE
RP_SCALE:
        TS      RR_HI
        CA      RNRAD
        TC      TOPBIT
        TS      RR_R
        CA      A_TWO
        TS      RR_ST
        CA      A_RR_RATE
        WOR     CHAN_RADAR_CTRL
RP_DONE:
        QXCH    I_RET1
        RETURN
TOPBIT: # The counter runs to fifteen bits without a sign
        MASK    A_BIT15
        BZF     TB_NONE
        CA      A_ONE
        RETURN
TB_NONE:
        CA      ZERO
        RETURN

A_ONE:          DEC     1
AM_P12:         DEC     -12
AM_N11:         DEC     -11
AM_N33:         DEC     -33
A_ALARM:        OCT     01703
AM_ONE:         DEC     -1
AM_FIVE:        DEC     -5
A_TWO:          DEC     2
A_BIT_STOP:     OCT     00002
A_BIT15:        OCT     40000
A_LO14:         OCT     37777
A_RR_GOOD:      ${octal(RENDEZVOUS_RADAR_BITS.DATA_GOOD)}
A_RR_HIGH:      ${octal(RENDEZVOUS_RADAR_BITS.HIGH_SCALE)}
A_RR_RANGE:     ${octal(RENDEZVOUS_RADAR_BITS.READ_RANGE)}
A_RR_BOTH:      ${octal(RENDEZVOUS_RADAR_BITS.READ_RANGE | RENDEZVOUS_RADAR_BITS.READ_RATE)}
A_RR_RATE:      ${octal(RENDEZVOUS_RADAR_BITS.READ_RATE)}
A_ENG_ON:       ${octal(ENGINE_ON_BIT)}
A_MAIN:         GENADR  MAIN
A_MAIN_BB:      BBCON   MAIN

# ==============================================================================
# BANK 16 (SWITCHED 0o2000..0o3777): AUTOPILOT OF THE ASCENT STAGE
# ==============================================================================
        BANK    16
        SETLOC  2000

        ROUTINE ASCDAP
ASCDAP_ENTRY:
        QXCH    I_RET0
        CA      A_NOT_T6
        WAND    CHAN_RADAR_CTRL
        CA      DAPON
        BZF     AD_OFF
        READ    CHAN_HAND_CTRL
        TS      AD_THC
        READ    CHAN_MODE_FLAGS
        MASK    A_MODE_MASK
        TS      I_TMP7                  # 0 AUTO, 4 attitude hold, 14 octal manual
        BZF     AD_AXES
        # While the stick is out of detent on any axis, the attitude to hold is wherever the ship is.
        # One turn of the ship moves all three gimbals
        CA      P_RHC
        TC      AD_DETENT
        BZMF    AD_STK_Q
        TCF     AD_FOLLOW
AD_STK_Q:
        CA      Q_RHC
        TC      AD_DETENT
        BZMF    AD_STK_R
        TCF     AD_FOLLOW
AD_STK_R:
        CA      R_RHC
        TC      AD_DETENT
        BZMF    AD_AXES
AD_FOLLOW:
        CA      CDUX
        TS      CDUX_CMD
        CA      CDUY
        TS      CDUY_CMD
        CA      CDUZ
        TS      CDUZ_CMD
        CA      ZERO
        TS      DAP_ERR_X
        TS      DAP_ERR_Y
        TS      DAP_ERR_Z
AD_AXES:
        CA      A_AXIS2
AD_AXIS:
        TS      AD_I
        # Rate over the last 100 ms about this axis of the ship, in sixteenths of a CDU unit
        INDEX   AD_I
        CA      DAP_RATE_X
        TC      AD_LIM1000
        MP      A_16
        LXCH    I_TMP2
        # What it should be by now: the jets and the disturbance have worked on it
        INDEX   AD_I
        CA      APX
        INDEX   AD_I
        AD      DHX
        TS      I_TMP3
        INDEX   AD_I
        ADS     WHX
        # The reading is the mean over the interval, so half of that change is not in it yet
        CA      I_TMP3
        MP      A_HALF                  # SR belongs to the work interrupted
        AD      I_TMP2
        EXTEND
        INDEX   AD_I
        SU      WHX
        TS      I_TMP2                  # Surprise
        MP      A_3TENTHS
        INDEX   AD_I
        ADS     WHX
        CA      I_TMP2
        MP      A_TWENTIETH
        INDEX   AD_I
        ADS     DHX

        INDEX   AD_I
        CA      DAP_ERR_X
        TS      I_TMP4
        # The rotation controller, except in AUTO
        CA      I_TMP7
        BZF     AD_AUTO
        INDEX   AD_I
        CA      AD_STICK
        TS      I_TMP5
        INDEX   I_TMP5
        CA      0
        TS      I_TMP5
        TC      AD_DETENT
        BZMF    AD_AUTO                 # In detent: hold this attitude
        CA      I_TMP5
        MP      A_STICK_RATE
        TCF     AD_WANT
AD_AUTO:
        # Close the error in a second, at no more than 6 deg/s
        CA      I_TMP4
        TC      AD_LIM550
        TS      I_TMP5
        MP      A_ERR_GAIN
        AD      I_TMP5
        TS      I_TMP5
        # On the way to a new attitude the deadband waits: the errors passed on are cut short, and
        # may each be smaller than it
        CA      ATT_OFF
        AD      AM_TURNING
        BZMF    AD_STEADY
        TCF     AD_FINE
AD_STEADY:
        # Inside the deadband, only stop the rate
        CA      I_TMP4
        BZMF    AD_E_N
        TCF     AD_E_P
AD_E_N: COM
AD_E_P: SU      DBAND
        BZMF    AD_QUIET
        TC      AD_LIM550
        AD      A_RETURN
        TS      I_TMP2
        CA      DBAND
        AD      AM_FINE
        BZMF    AD_FINE
        # Coasting: drift back inside, for as little propellant as that takes
        CA      I_TMP4
        BZMF    AD_BACK_N
        CA      I_TMP2
        TCF     AD_WANT
AD_BACK_N:
        CS      I_TMP2
        TCF     AD_WANT
AD_FINE:
        CA      I_TMP5
        TCF     AD_WANT
AD_QUIET:
        CA      ZERO
AD_WANT:
        EXTEND
        INDEX   AD_I
        SU      WHX
        EXTEND
        INDEX   AD_I
        SU      DHX
        # Change of rate -> two-jet on-time
        MP      A_ON_GAIN
        TC      AD_LIM320
        TS      I_TMP5
        BZMF    AD_ON_N
        TCF     AD_ON_P
AD_ON_N:
        COM
AD_ON_P:
        AD      AM_MIN_ON
        BZMF    AD_NOT_ON               # Shorter than the jets can manage
        CA      I_TMP5
        TCF     AD_SET_ON
AD_NOT_ON:
        CA      ZERO
AD_SET_ON:
        INDEX   AD_I
        TS      ONX
        TS      I_TMP5
        MP      A_JET_RATE
        DOUBLE
        DOUBLE
        INDEX   AD_I
        TS      APX
        CCS     AD_I
        TCF     AD_AXIS
        TCF     AD_JETS

AD_JETS:
${clearTimeline(5)}${TURNS[0].code}${TURNS[1].code}${MOVES.Z.code}${clearTimeline(6)}${TURNS[2].code}${MOVES.X.code}${MOVES.Y.code}        # Engine cutoff within these 100 ms?
        CA      A_FOREVER
        TS      E_CUT
        CA      CUT_ON
        BZF     AD_START
        DCA     CUT_T
        DXCH    I_D0
        DCS     TIME2
        DAS     I_D0
        CCS     I_D0                    # The two words can differ in sign
        TCF     AD_CUT_P
        TCF     AD_CUT_LO
        TCF     AD_CUT_M
        TCF     AD_CUT_LO
AD_CUT_P:
        BZF     AD_CUT_P1
        TCF     AD_START
AD_CUT_P1:
        CA      I_D1
        AD      A_8192
        AD      A_8192
        TS      I_D1
        TCF     AD_CUT_LO
        TCF     AD_START                # A whole low word away
AD_CUT_M:
        BZF     AD_CUT_M1
        TCF     AD_CUT_NOW
AD_CUT_M1:
        CA      I_D1
        AD      AM_8192
        AD      AM_8192
        TS      I_D1
        TCF     AD_CUT_LO
        TCF     AD_CUT_NOW
AD_CUT_LO:
        CA      I_D1
        BZMF    AD_CUT_NOW
        AD      AM_NINE
        BZMF    AD_CUT_IN
        TCF     AD_START
AD_CUT_IN:
        CA      I_D1
        MP      A_16
        LXCH    E_CUT
        TCF     AD_START
AD_CUT_NOW:
        CA      A_ONE16
        TS      E_CUT

AD_START:
        CA      S5W
        WRITE   CHAN_PYJETS
        CA      S6W
        WRITE   CHAN_ROLLJETS
        TC      AD_ARM
        QXCH    I_RET0
        RETURN

AD_OFF: CA      ZERO
        WRITE   CHAN_PYJETS
        WRITE   CHAN_ROLLJETS
        QXCH    I_RET0
        RETURN

# ---- Set TIME6 to the next change on either channel or the engine ----
AD_ARM: CA      S5T
        TS      T6_SET
        SU      S6T
        BZMF    AA_1
        CA      S6T
        TS      T6_SET
AA_1:   CA      T6_SET
        SU      E_CUT
        BZMF    AA_2
        CA      E_CUT
        TS      T6_SET
AA_2:   CA      T6_SET
        TS      TIME6
        CA      A_T6_ON
        WOR     CHAN_RADAR_CTRL
        RETURN

# ---- T6RUPT: the next jets, or the end of the ascent burn ----
        ROUTINE ASCT6
ASCT6_ENTRY:
        # A timer that ran out while the autopilot worked is answered after it has set a new one. That
        # one still has time on it: taking this for its end would run out the engine's time too
        CA      TIME6
        BZF     T6_DUE
        RETURN
T6_DUE:
        QXCH    I_RET1
        CA      T6_SET
        TS      I_TMP0
${stepTimeline(5)}${stepTimeline(6)}        CA      E_CUT
        SU      I_TMP0
        TS      E_CUT
        BZMF    T6_ENGINE
        TCF     T6_ARM
T6_ENGINE:
        CA      ZERO
        TS      ENG_BIT
        TS      CUT_ON
        CS      A_ENGINE
        WAND    CHAN_DSALMOUT
        CA      A_FOREVER
        TS      E_CUT
T6_ARM: TC      AD_ARM
        QXCH    I_RET1
        RETURN

${addStretch(5)}${addStretch(6)}
# ---- A = |A| less the stick's detent ----
AD_DETENT:
        BZMF    AT_NEG
        TCF     AT_POS
AT_NEG: COM
AT_POS: AD      AM_DETENT
        RETURN

# ---- Limiters ----
AD_LIM1000:
        TS      I_D2
        CA      A_1000
        TCF     AD_LIMIT
AD_LIM550:
        TS      I_D2
        CA      A_550
        TCF     AD_LIMIT
AD_LIM320:
        TS      I_D2
        CA      A_320
AD_LIMIT:
        TS      I_D3
        CA      I_D2
        SU      I_D3
        BZMF    AL_LOW
        CA      I_D3
        RETURN
AL_LOW: CA      I_D2
        AD      I_D3
        BZMF    AL_MINUS
        CA      I_D2
        RETURN
AL_MINUS:
        CS      I_D3
        RETURN

A_NOT_T6:       OCT     37777
A_T6_ON:        OCT     40000
A_MODE_MASK:    OCT     00014
A_AXIS2:        DEC     2
A_16:           DEC     16
A_ONE16:        DEC     1
A_FOUR:         DEC     4
A_QUARTER:      DEC     4096
AM_LONG:        DEC     -39             # A whole 100 ms, in units of 2.5 ms
A_TICK:         DEC     155             # Just under 100 ms, so that T5 always finds T6 idle
AM_TICK:        DEC     -155
A_FOREVER:      DEC     400
A_HALF:         OCT     20000
A_3TENTHS:      DEC     4915
A_TWENTIETH:    DEC     819
A_1000:         DEC     1000
A_550:          DEC     550
A_320:          DEC     310
AM_DETENT:      DEC     -150
AM_TURNING:     DEC     -364            # 4 deg
AM_FINE:        DEC     -100            # Deadbands above this are for coasting
A_RETURN:       DEC     16              # 0.05 deg/s
A_STICK_RATE:   DEC     9324            # 4 deg/s at full deflection
AM_MIN_ON:      DEC     -21             # 14 ms
A_ERR_GAIN:     DEC     9830            # 1.6 sixteenths per unit of error, less the 1
A_ON_GAIN:      DEC     7000            # 0.43 of a T6 tick per sixteenth
A_JET_RATE:     DEC     9626            # 2.35 sixteenths per T6 tick, over 4
A_8192:         DEC     8192
AM_8192:        DEC     -8192
AM_NINE:        DEC     -9
A_ENGINE:       ${octal(ENGINE_ON_BIT)}
AD_STICK:       GENADR  P_RHC           # Roll, pitch, yaw
                GENADR  Q_RHC
                GENADR  R_RHC
${TURNS.map((t) => t.constants).join("")}${Object.values(MOVES)
  .map((m) => m.constants)
  .join("")}`;

/** V25 nouns of the ascent and rendezvous, checked before the common ones. */
export const ASCENT_LOAD_TESTS = `        CA      DSKY_NOUN
        TS      LD_NOUN
        AD      LCM_N76
        BZF     LC_ASCENT
        CA      DSKY_NOUN
        AD      LCM_N11
        BZF     LC_TIG                  # CSI and TPI times are keyed like an ignition time
        CA      DSKY_NOUN
        AD      LCM_N37
        BZF     LC_TIG
`;

/** N76: horizontal and radial speed at insertion (0.1 m/s), crossrange (not used: the plane is Columbia's). */
export const ASCENT_LOAD_COMMITS = `LC_ASCENT:
        CA      LD_VH1
        TS      N76_1H
        CA      LD_VL1
        TS      N76_1L
        CA      LD_VH2
        TS      N76_2H
        CA      LD_VL2
        TS      N76_2L
        CA      P_ONE
        TS      HAVE_76
        TCF     LD_FINISH
LCM_N76:        DEC     -76
LCM_N11:        DEC     -11
LCM_N37:        DEC     -37

`;
