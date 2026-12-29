/**
 * Translunar injection and docking programs of the Command Module Computer's ROM
 * (`COLOSSUS-249`), in switched bank `0o23`. The executive runs `INJ_ENTRY` at 10 Hz.
 *
 * - `P15`: counts down on the CMC clock to the keyed ignition time, then measures the velocity
 *   gained. The Saturn's own computer flies the burn. If the crew has given the CMC the booster,
 *   the same program ignites, steers and cuts off the J-2 from the keyed data.
 * - `P20`: passes the crew's translation controller to the jets. The autopilot turns the stick
 *   into rates and holds attitude with it centred. The program itself steers nowhere.
 *
 * It uses the keyed-burn cells (`EXT_*`, `HAVE_*`, `PX_T_*`) and adds none of its own.
 */
export const COLOSSUS_INJECTION_SOURCE = `
# ==============================================================================
# BANK 23 (SWITCHED 0o2000..0o3777): P15 TLI & P20 TRANSPOSITION AND DOCKING
# ==============================================================================
        BANK    23
        SETLOC  2000

        ROUTINE P15TLI
INJ_ENTRY:
        QXCH    M_RET1
        CA      SUBPHASE
        BZF     IJ_COUNT                # 0: P15, counting down
        AD      JM_ONE
        BZF     IJ_BURN                 # 1: P15, burning
        AD      JM_ONE
        BZF     IJ_DOCK                 # 2: P20
        AD      JM_ONE
        BZF     IJ_IDLE                 # 3: P15, burn over
        TCF     IJ_EXIT

IJ_COUNT:
        CA      ZERO
        TS      ENG_IGN_FLG
        TS      ENG_ID
        TS      ENG_THROT
        TS      TRANS_CMD
        TS      PTC_FLG
        TS      TGO_SEC
        TS      DV_HI
        TS      DV_LO
        CA      HAVE_ATT
        BZF     IJ_CNT_VG
        CA      EXT_CDUX
        TS      CDUX_CMD
        CA      EXT_CDUY
        TS      CDUY_CMD
        CA      EXT_CDUZ
        TS      CDUZ_CMD
IJ_CNT_VG:
        CA      HAVE_VG
        BZF     IJ_CNT_TIG
        CA      EXT_VG_HI
        TS      VG_HI
        CA      EXT_VG_LO
        TS      VG_LO
IJ_CNT_TIG:
        CA      HAVE_TIG
        BZF     IJ_EXIT                 # Nothing keyed: nothing to count to

        # Time to ignition = keyed time - CMC clock
        DCA     EXT_TIG_HI
        DXCH    PX_T_HI
        DCS     TIME2
        DAS     PX_T_HI
        CA      PX_T_HI
        BZF     IJ_T_SHORT
        BZMF    IJ_T_PAST
        AD      JM_99
        BZMF    IJ_T_NEAR
        CA      J_MAX                   # Hours away: show the limit
        TS      TGO_SEC
        TCF     IJ_EXIT
IJ_T_NEAR:
        CA      PX_T_LO
        BZMF    IJ_T_BORROW
        TCF     IJ_T_DIV
IJ_T_BORROW:
        BZF     IJ_T_EVEN
        CA      PX_T_HI
        AD      JM_ONE
        TS      PX_T_HI
        CA      PX_T_LO
        AD      J_8192
        AD      J_8192
        TS      PX_T_LO
        TCF     IJ_T_DIV
IJ_T_EVEN:
        CA      ZERO
        TS      PX_T_LO
        TCF     IJ_T_DIV
IJ_T_SHORT:
        CA      PX_T_LO
        BZMF    IJ_T_LATE
        CA      ZERO
        TS      PX_T_HI
IJ_T_DIV:
        CA      PX_T_LO
        TS      M_TMP0
        CA      PX_T_HI
        LXCH    M_TMP0
        DV      E_HUND
        TS      TGO_SEC
        TCF     IJ_EXIT
IJ_T_PAST:
        AD      J_ONE
        BZF     IJ_T_PAST1
        TCF     IJ_REFUSE               # Went by long ago
IJ_T_PAST1:
        CA      PX_T_LO
        BZMF    IJ_REFUSE
        AD      JM_8192
        AD      JM_8192
        TS      PX_T_LO
IJ_T_LATE:
        AD      J_300                   # Within 3 s of the keyed time?
        BZMF    IJ_REFUSE
        CA      HAVE_VG
        BZF     IJ_REFUSE
        CA      J_ONE
        TS      SUBPHASE
        CA      ZERO
        TS      PHASE_TICKS
        TS      GIMB_P_ACC
        TS      GIMB_Y_ACC

IJ_BURN:
        CA      SENS_CH30
        MASK    J_BIT_STOP
        BZF     IJ_CUTOFF               # Crew stopped it
        CA      SENS_CH33
        MASK    J_BIT_S4BLOW
        BZF     IJ_CUTOFF
        CA      J_ONE
        TS      ENG_ID                  # J-2
        TS      ENG_IGN_FLG
        CA      J_FULL
        TS      ENG_THROT
        # Follow the keyed attitude, pitching over with the orbit at 0.0575 deg/s
        CA      HAVE_ATT
        BZF     IJ_CHK_THRUST
        CA      PHASE_TICKS
        MP      J_PITCH_RATE
        TS      M_TMP2
        CA      EXT_CDUY
        MSU     ZERO
        AD      M_TMP2
        TC      TO_CDU2S
        TS      CDUY_CMD
        NOOP
IJ_CHK_THRUST:
        # Ten seconds in, no thrust on the PIPAs means the engine is out
        CA      PHASE_TICKS
        AD      JM_100
        BZMF    IJ_CHK_VG
        CA      M_PZ
        AD      JM_ONE
        BZMF    IJ_CUTOFF
IJ_CHK_VG:
        CA      VG_HI
        BZMF    IJ_VG_LOW
        TCF     IJ_TGO
IJ_VG_LOW:
        CA      VG_LO
        AD      JM_11                   # Half of what one more 0.1 s adds
        BZMF    IJ_CUTOFF
IJ_TGO:
        CA      VG_MPS
        MP      J_INV11
        TS      TGO_SEC
        TCF     IJ_EXIT

IJ_REFUSE:
        CA      J_ALM_1703              # Ignition time passed, or no velocity to gain
        TS      LAST_ALARM
IJ_CUTOFF:
        CA      ZERO
        TS      HAVE_TIG
        TS      HAVE_ATT
        TS      HAVE_VG
        TS      GIMB_P_ACC
        TS      GIMB_Y_ACC
        TS      TGO_SEC
        CA      J_THREE
        TS      SUBPHASE
IJ_IDLE:
        CA      ZERO
        TS      ENG_IGN_FLG
        TS      ENG_ID
        TS      ENG_THROT
        TS      TRANS_CMD
        TCF     IJ_EXIT

# ---- P20: the crew's translation controller (Channel 0o31, active-low) to the jets ----
        ROUTINE P20TDE
IJ_DOCK:
        CA      ZERO
        TS      ENG_IGN_FLG
        TS      ENG_ID
        TS      ENG_THROT
        TS      PTC_FLG
        TS      TGO_SEC
        TS      M_TMP1
        READ    CHAN_HAND_CTRL
        COM
        TS      M_TMP0                  # 1 = pushed that way
        MASK    J_THC_PZ
        BZF     IJ_CHK_AFT
        CA      J_63
        TS      M_TMP1
IJ_CHK_AFT:
        CA      M_TMP0
        MASK    J_THC_MZ
        BZF     IJ_SET_Z
        CS      J_63
        TS      M_TMP1
IJ_SET_Z:
        CA      M_TMP1
        TS      TRANS_CMD
        # Sideways: Channel 0o31 bits 7..10 -> Channel 0o14 bits 11..14
        CA      M_TMP0
        MASK    J_THC_XY
        MP      J_16
        LXCH    PYRO_CH14
        CA      PYRO_CH14
        WRITE   CHAN_DPS_THROTTLE
IJ_EXIT:
        QXCH    M_RET1
        RETURN

J_ONE:          DEC     1
JM_ONE:         DEC     -1
J_THREE:        DEC     3
JM_11:          DEC     -11
J_16:           DEC     16
J_63:           DEC     63
JM_99:          DEC     -99
JM_100:         DEC     -100
J_300:          DEC     300
J_FULL:         DEC     127
J_INV11:        DEC     1489            # (1/11) x 16384
J_PITCH_RATE:   DEC     8576            # 0.0575 deg/s in CDU counts per 0.1 s, x 16384
J_8192:         DEC     8192
JM_8192:        DEC     -8192
J_MAX:          DEC     16383
J_BIT_STOP:     OCT     00002
J_BIT_S4BLOW:   OCT     00002
J_THC_PZ:       OCT     02000
J_THC_MZ:       OCT     04000
J_THC_XY:       OCT     01700
J_ALM_1703:     OCT     01703
`;
