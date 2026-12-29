/**
 * Block II assembly shared by the CMC and the LGC: loading decimal data with `V25`, and counting
 * down to a keyed ignition time. Both assemble into a switched bank with their own exits.
 */

/** Erasable cells for each keyed gimbal angle, in the order `N22` takes them. */
export type KeyedAttitudeCells = readonly [string, string, string];

/**
 * `LOADPROC_ENTRY`: takes the keys while `V25` is up. `extraTests` branch to further nouns that
 * `extraCommits` handle. Needs `LOAD_BREAK_SOURCE` in the same bank, and `KEY1_KEYS` in fixed-fixed
 * memory, which hands the key to `KEYPROC`.
 */
export const loadProcSource = (
  [roll, pitch, yaw]: KeyedAttitudeCells,
  extraTests = "",
  extraCommits = ""
): string => `# ---- LOADPROC: takes the keys during V25 (KEYRUPT1). Three registers, each sign + 5 digits ----
        ROUTINE LOADPROC
LOADPROC_ENTRY:
        QXCH    I_RET0
        READ    CHAN_DSKY_IN
        MASK    P_LO5
        TS      I_TMP0
        AD      PM_KEY_PLUS
        BZF     LD_PLUS
        CA      I_TMP0
        AD      PM_KEY_MINUS
        BZF     LD_MINUS
        CA      I_TMP0
        AD      PM_KEY_ENTR
        BZF     LD_ENTER
        CA      I_TMP0
        AD      PM_KEY_CLR
        BZF     LD_CLEAR
        CA      I_TMP0
        AD      PM_KEY_ZERO
        BZF     LD_ZERO
        CA      I_TMP0
        AD      PM_NINE
        BZMF    LD_DIGIT
        TCF     LD_BREAK

LD_PLUS:
        CA      P_ONE
        TS      LD_SIGN
        TCF     LD_DONE

LD_MINUS:
        CA      P_TWO
        TS      LD_SIGN
        TCF     LD_DONE

LD_CLEAR:
        CA      ZERO
        TS      LD_CNT
        TS      LD_SIGN
        TS      LD_HI
        TS      LD_LO
        TS      DSKY_OPRERR
        TCF     LD_SHOW

LD_ZERO:
        CA      ZERO
        TS      I_TMP0
LD_DIGIT:
        CA      LD_SIGN
        BZF     LD_ERROR                # Decimal data needs its sign first
        CA      LD_CNT
        AD      PM_FIVE
        BZF     LD_ERROR
        CA      LD_CNT
        AD      PM_TWO
        BZMF    LD_DIG_HI
        CA      LD_LO
        MP      P_TEN
        LXCH    LD_LO
        CA      I_TMP0
        ADS     LD_LO
        TCF     LD_DIG_CNT
LD_DIG_HI:
        CA      LD_HI
        MP      P_TEN
        LXCH    LD_HI
        CA      I_TMP0
        ADS     LD_HI
LD_DIG_CNT:
        INCR    LD_CNT

LD_SHOW:
        # Show the number keyed so far in the register being loaded
        CA      ZERO
        TS      LD_DPH
        CA      LD_HI
        TS      LD_DPL
        CA      LD_CNT
        AD      PM_THREE
        BZMF    LD_SHOW_OUT
        AD      PM_ONE
        BZF     LD_SHOW_4
        CA      LD_HI
        MP      P_HUND
        TCF     LD_SHOW_ADD
LD_SHOW_4:
        CA      LD_HI
        MP      P_TEN
LD_SHOW_ADD:
        DXCH    LD_DPH
        CA      LD_LO
        TS      I_TMP2
        CA      ZERO
        LXCH    I_TMP2
        DAS     LD_DPH
LD_SHOW_OUT:
        CA      LD_DPH
        INDEX   LD_IDX
        TS      DSKY_R1H
        CA      LD_SIGN
        AD      PM_TWO
        BZF     LD_SHOW_NEG
        CA      LD_DPL
        TCF     LD_SHOW_LO
LD_SHOW_NEG:
        CS      LD_DPL                  # The display routine takes the sign from this word
LD_SHOW_LO:
        INDEX   LD_IDX
        TS      DSKY_R1
        TCF     LD_DONE

LD_ENTER:
        CA      LD_CNT
        AD      PM_FIVE
        BZF     LD_STORE
        TCF     LD_ERROR
LD_STORE:
        CA      LD_HI
        INDEX   LD_IDX
        TS      LD_VH1
        CA      LD_LO
        INDEX   LD_IDX
        TS      LD_VL1
        CA      LD_SIGN
        INDEX   LD_IDX
        TS      LD_VS1
        CA      ZERO
        TS      LD_CNT
        TS      LD_SIGN
        TS      LD_HI
        TS      LD_LO
        INCR    LD_IDX
        CA      LD_IDX
        AD      PM_THREE
        BZF     LD_COMMIT
        TCF     LD_DONE

LD_COMMIT:
${extraTests}        # The other nouns take no negative data
        CA      LD_VS1
        AD      LD_VS2
        AD      LD_VS3
        AD      PM_THREE
        BZF     LD_COMMIT_POS
        TCF     LD_ABANDON
LD_COMMIT_POS:
        CA      DSKY_NOUN
        AD      PM_N33
        BZF     LC_TIG
        CA      DSKY_NOUN
        AD      PM_N22
        BZF     LC_ATT
        CA      DSKY_NOUN
        AD      PM_N81
        BZF     LC_VG
        TCF     LD_ABANDON

# N33: ignition time as hours, minutes, seconds x 100 -> centiseconds (DP)
LC_TIG:
        CA      LD_VH1
        AD      PM_SEVEN
        BZMF    LC_TIG_MIN
        TCF     LD_ABANDON
LC_TIG_MIN:
        CA      LD_VH2
        BZF     LC_TIG_OK
        TCF     LD_ABANDON
LC_TIG_OK:
        CA      LD_VH1
        MP      P_HUND
        LXCH    I_TMP2
        CA      LD_VL1
        ADS     I_TMP2                  # Hours
        # 360000 cs per hour = 21 x 16384 + 15936
        CA      I_TMP2
        MP      P_21
        LXCH    EXT_TIG_HI
        CA      ZERO
        TS      EXT_TIG_LO
        CA      I_TMP2
        MP      P_15936
        DAS     EXT_TIG_HI
        CA      LD_VL2
        MP      P_6000
        DAS     EXT_TIG_HI
        CA      LD_VH3
        MP      P_HUND
        DAS     EXT_TIG_HI
        CA      LD_VL3
        TS      I_TMP2
        CA      ZERO
        LXCH    I_TMP2
        DAS     EXT_TIG_HI
        CA      P_ONE
        TS      HAVE_TIG
        TCF     LD_FINISH

# N22: gimbal angles in 0.01 deg, roll, pitch, yaw -> CDU words
LC_ATT:
        CA      LD_VH1
        TS      I_TMP2
        CA      LD_VL1
        TS      I_TMP3
        TC      LD_ANGLE
        TS      ${roll}
        CA      LD_VH2
        TS      I_TMP2
        CA      LD_VL2
        TS      I_TMP3
        TC      LD_ANGLE
        TS      ${pitch}
        CA      LD_VH3
        TS      I_TMP2
        CA      LD_VL3
        TS      I_TMP3
        TC      LD_ANGLE
        TS      ${yaw}
        CA      P_ONE
        TS      HAVE_ATT
        TCF     LD_FINISH

# N81: velocity to be gained along the thrust axis in 0.1 ft/s -> PIPA pulses (x 0.521026)
LC_VG:
        CA      LD_VH1
        MP      P_52
        DXCH    EXT_VG_HI
        CA      LD_VH1
        MP      P_K1026
        DXCH    LD_DPH
        CA      LD_VL1
        MP      P_K5210
        DAS     LD_DPH                  # Fractions kept in the low word until the sum is whole
        CA      ZERO
        TS      I_TMP2
        CA      P_8192                  # Half a pulse: round to the nearest
        TS      I_TMP3
        DCA     I_TMP2
        DAS     LD_DPH
        CA      LD_DPH
        TS      I_TMP2
        CA      ZERO
        LXCH    I_TMP2
        DAS     EXT_VG_HI
        CA      P_ONE
        TS      HAVE_VG
        TCF     LD_FINISH

${extraCommits}LD_ABANDON:
        CA      P_ONE
        TS      DSKY_OPRERR
LD_FINISH:
        CA      ZERO
        TS      KEY_MODE
        TS      DSKY_FLASH
        TS      DSKY_R1H
        TS      DSKY_R2H
        TS      DSKY_R3H
        CA      DISP_VERB
        TS      DSKY_VERB
        CA      DISP_NOUN
        TS      DSKY_NOUN
        TCF     LD_DONE

LD_ERROR:
        CA      P_ONE
        TS      DSKY_OPRERR
LD_DONE:
        QXCH    I_RET0
        RETURN

# ---- LD_ANGLE: I_TMP2 = whole degrees (0..359), I_TMP3 = hundredths -> A = CDU word ----
LD_ANGLE:
        CA      I_TMP2
        AD      PM_180
        BZF     LA_NEG
        BZMF    LA_POS
LA_NEG: CA      I_TMP2
        AD      PM_360
        TS      I_TMP2
        CA      P_ONE                   # 1's comp -> 2's comp
        TS      I_TMP4
        TCF     LA_SCALE
LA_POS: CA      ZERO
        TS      I_TMP4
LA_SCALE:
        # 32768 / 360 = 91 + 364 / 16384 per degree
        CA      I_TMP2
        MP      P_91
        LXCH    I_TMP5
        CA      I_TMP2
        MP      P_364
        AD      I_TMP4
        ADS     I_TMP5
        CA      I_TMP3
        MP      P_K9102
        AD      I_TMP5
        RETURN

`;

/**
 * Puts the time to the keyed ignition in `TGO_SEC` and leaves by `PX_EXIT`. Falls into
 * `PX_IGNITE` at the keyed time if the thrust axis is on target, or goes to `PX_REFUSE`.
 */
export const IGNITION_COUNTDOWN_SOURCE = `        # Time to ignition = keyed time - CMC clock
        DCA     EXT_TIG_HI
        DXCH    PX_T_HI
        DCS     TIME2
        DAS     PX_T_HI
        # The words can differ in sign: -1 high with a positive low word is just past ignition
        CA      PX_T_HI
        AD      P_ONE
        BZF     PX_T_CARRY
        CA      PX_T_HI
        BZF     PX_T_SHORT
        BZMF    PX_REFUSE               # Ignition time went by long ago
        CA      PX_T_LO
        BZF     PX_T_EVEN               # Borrowing for a zero would overflow
        BZMF    PX_T_BORROW
        TCF     PX_T_DIV
PX_T_EVEN:
        CA      ZERO
        TS      PX_T_LO
        TCF     PX_T_DIV
PX_T_BORROW:
        CA      PX_T_HI
        AD      PM_ONE
        TS      PX_T_HI
        CA      PX_T_LO
        AD      P_8192
        AD      P_8192
        TS      PX_T_LO
        TCF     PX_T_DIV
PX_T_CARRY:
        CA      PX_T_LO
        BZMF    PX_REFUSE               # A whole low word late
        CA      PX_T_LO
        AD      PM_8192
        AD      PM_8192
        TS      PX_T_LO
        CA      ZERO
        TS      PX_T_HI
PX_T_SHORT:
        CA      PX_T_LO
        BZMF    PX_AT_TIG
PX_T_DIV:
        CA      PX_T_HI
        AD      PM_99
        BZMF    PX_T_SEC
        CA      P_MAX
        TS      TGO_SEC
        TCF     PX_EXIT
PX_T_SEC:
        CA      PX_T_LO
        TS      M_TMP0
        CA      PX_T_HI
        LXCH    M_TMP0
        DV      E_HUND
        TS      TGO_SEC
        TCF     PX_EXIT

PX_AT_TIG:
        # Ignite within 3 s of the keyed time, once pointed within 5 deg
        CA      ZERO
        TS      TGO_SEC
        CA      PX_T_LO
        AD      P_300
        BZMF    PX_REFUSE
`;

/**
 * The CMC's pointing check: every gimbal within 5 degrees of its keyed angle. The autopilot's own
 * error will not do: it is cut short during a turn, and may be from before the angles were set.
 * Follows the countdown.
 */
export const CMC_POINTING_SOURCE = `        CA      P_TWO
PX_AIM: TS      M_TMP0
        INDEX   M_TMP0
        CA      EXT_CDUX
        EXTEND
        INDEX   M_TMP0
        MSU     CDUX
        TC      PX_ABS
        AD      PM_455
        BZMF    PX_AIMED
        TCF     PX_EXIT
PX_AIMED:
        CCS     M_TMP0
        TCF     PX_AIM
`;

/** `PX_ABS`: A = |A|. */
export const KEYED_BURN_ABS_SOURCE = `PX_ABS: BZMF    PX_ABS_NEG
        RETURN
PX_ABS_NEG:
        COM
        RETURN

`;

/**
 * The keys that are no part of the data. `VERB`, `NOUN` and `KEY REL` end the load, whose noun is
 * then not taken, and act as they always do. `RSET` puts out `OPR ERR` and the load stays open.
 */
export const LOAD_BREAK_SOURCE = `LD_BREAK:
        CA      I_TMP0
        AD      PM_KEY_RSET
        BZF     LD_RSET
LD_BREAK_OFF:
        CA      ZERO
        TS      KEY_MODE
        TS      DSKY_FLASH
        TS      DSKY_OPRERR
        TS      DSKY_R1H
        TS      DSKY_R2H
        TS      DSKY_R3H
        CA      P_KEY1_KEYS             # Go back by way of KEYPROC
        TS      I_RET0
        TCF     LD_DONE
LD_RSET:
        CA      LAST_ALARM
        BZF     LD_RSET_ERR
        TCF     LD_BREAK_OFF            # An alarm has taken the load's display
LD_RSET_ERR:
        CA      ZERO
        TS      DSKY_OPRERR
        TCF     LD_DONE
P_KEY1_KEYS:    GENADR  KEY1_KEYS
`;

/** Constants for everything above. */
export const KEYED_BURN_CONSTANTS_SOURCE = `P_ONE:          DEC     1
PM_ONE:         DEC     -1
P_TWO:          DEC     2
PM_TWO:         DEC     -2
PM_THREE:       DEC     -3
PM_FIVE:        DEC     -5
PM_SEVEN:       DEC     -7
PM_NINE:        DEC     -9
P_TEN:          DEC     10
P_21:           DEC     21
PM_N22:         DEC     -22
PM_N33:         DEC     -33
P_52:           DEC     52
PM_N81:         DEC     -81
P_91:           DEC     91
PM_99:          DEC     -99
P_HUND:         DEC     100
PM_180:         DEC     -180
P_300:          DEC     300
PM_360:         DEC     -360
P_364:          DEC     364
PM_455:         DEC     -455
P_K1026:        DEC     1681            # 0.1026 x 16384
P_6000:         DEC     6000
P_8192:         DEC     8192
PM_8192:        DEC     -8192
P_K5210:        DEC     8536            # 0.521026 x 16384
P_K9102:        DEC     14913           # 0.910222 x 16384
P_15936:        DEC     15936
P_MAX:          DEC     16383
P_LO5:          OCT     00037
PM_KEY_ZERO:    DEC     -16
PM_KEY_PLUS:    DEC     -26
PM_KEY_MINUS:   DEC     -27
PM_KEY_ENTR:    DEC     -28
PM_KEY_CLR:     DEC     -30
PM_KEY_RSET:    DEC     -18
`;
