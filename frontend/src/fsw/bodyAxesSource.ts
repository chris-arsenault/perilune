/**
 * Block II assembly for the LGC autopilot (bank 06): attitude errors and rates about the ship's own
 * axes, worked out from the three gimbal angles.
 *
 * The gimbals turn in the order inner Y, middle Z, outer X, so a gimbal turn (dX, dY, dZ) is a turn
 * about the body axes of
 *   roll  = dX + dY sin Z
 *   pitch = dY cos Z cos X + dZ sin X
 *   yaw   = dZ cos X - dY cos Z sin X
 * Used as they are, the gimbal differences are right only with X and Z near zero, and with X beyond
 * 90 degrees they push pitch and yaw the wrong way.
 */

const SIN_STEPS = 64;

/** Quarter sine wave x 2^14, one entry per 128 CDU units, with one more for interpolation. */
const sineTable = Array.from({ length: SIN_STEPS + 2 }, (_, i) => {
  const value = Math.min(16_383, Math.round(16_384 * Math.sin((i * Math.PI) / (2 * SIN_STEPS))));
  return `        DEC     ${value}`;
}).join("\n");

/** A = I_TMP0 = the double-length number in I_TMP0, rounded to one word. */
const rounded = (label: string): string => `        CA      I_TMP1
        DOUBLE
        TS      I_TMP3                  # Skips on overflow, with A = +1 or -1
        TCF     ${label}
        ADS     I_TMP0
${label}:
        CA      I_TMP0
`;

export const BODY_AXES_SOURCE = `
# ---- BODYAXES: DAP_ERR and DAP_RATE about the body axes, from CDU, CDU_CMD and CDU_PREV ----
#      ATT_OFF = the largest gimbal angle still to turn through. Runs in T5RUPT.
        ROUTINE BODYAXES
BODYAXES:
        QXCH    I_RET1
        CA      CDUZ
        MSU     ZERO                    # Two's complement -> signed
        TS      I_TMP5
        TC      BA_SIN
        TS      I_D0                    # sin Z
        CA      I_TMP5
        TC      BA_COS
        TS      I_D1                    # cos Z
        CA      CDUX
        MSU     ZERO
        TS      I_TMP5
        TC      BA_SIN
        TS      I_D2                    # sin X
        MP      I_D1
        TS      I_D3                    # cos Z sin X
        CA      I_TMP5
        TC      BA_COS
        TS      I_D4                    # cos X
        MP      I_D1
        TS      I_D1                    # cos Z cos X

        # Before powered flight the ship turns at about 2 deg/s: the error is cut to what gives that
        # rate. Each gimbal then heads straight for its angle, so the middle one never swings towards
        # gimbal lock on the way.
        CA      BA_SLEW
        TS      I_SIGN
        CA      P63_PH
        BZF     BA_CHK_PROG
        TCF     BA_ERRORS
BA_CHK_PROG:
        CA      PROG_ID
        AD      BAM_62
        BZMF    BA_ERRORS
        CA      BA_FULL
        TS      I_SIGN
BA_ERRORS:
        CA      ZERO
        TS      ATT_OFF
        CA      BA_TWO
BA_ERR_AXIS:
        TS      I_TMP0
        INDEX   I_TMP0
        CA      CDUX_CMD
        EXTEND
        INDEX   I_TMP0
        MSU     CDUX
        TS      I_TMP1
        BZMF    BA_NEG
        TCF     BA_POS
BA_NEG: COM
BA_POS: TS      I_TMP2
        SU      ATT_OFF
        BZMF    BA_NOT_MAX
        CA      I_TMP2
        TS      ATT_OFF
BA_NOT_MAX:
        CA      I_TMP2
        SU      I_SIGN
        BZMF    BA_IN_LIMIT
        CA      I_TMP1
        BZMF    BA_CUT_NEG
        CA      I_SIGN
        TCF     BA_KEEP
BA_CUT_NEG:
        CS      I_SIGN
        TCF     BA_KEEP
BA_IN_LIMIT:
        CA      I_TMP1
BA_KEEP:
        INDEX   I_TMP0
        TS      I_TMP4
        CCS     I_TMP0
        TCF     BA_ERR_AXIS
        TC      BA_TURN
        CA      I_TMP4
        TS      DAP_ERR_X
        CA      I_TMP5
        TS      DAP_ERR_Y
        CA      I_TMP6
        TS      DAP_ERR_Z

        CA      BA_TWO
BA_RATE_AXIS:
        TS      I_TMP0
        INDEX   I_TMP0
        CA      CDUX
        TS      I_TMP1
        EXTEND
        INDEX   I_TMP0
        MSU     CDUX_PREV
        INDEX   I_TMP0
        TS      I_TMP4
        CA      I_TMP1
        INDEX   I_TMP0
        TS      CDUX_PREV
        CCS     I_TMP0
        TCF     BA_RATE_AXIS
        TC      BA_TURN
        CA      I_TMP4
        TS      DAP_RATE_X
        CA      I_TMP5
        TS      DAP_RATE_Y
        CA      I_TMP6
        TS      DAP_RATE_Z
        QXCH    I_RET1
        RETURN

# ---- (I_TMP4, I_TMP5, I_TMP6): gimbal turn -> body turn ----
BA_TURN:
        CA      I_TMP5
        MP      I_D0
        DXCH    I_TMP0
${rounded("BA_R1")}        ADS     I_TMP4
        CA      I_TMP5
        MP      I_D1
        DXCH    I_TMP0
        CA      I_TMP6
        MP      I_D2
        DAS     I_TMP0
${rounded("BA_R2")}        TS      I_TMP2
        CA      I_TMP6
        MP      I_D4
        DXCH    I_TMP0
        CS      I_TMP5
        MP      I_D3
        DAS     I_TMP0
${rounded("BA_R3")}        TS      I_TMP6
        CA      I_TMP2
        TS      I_TMP5
        RETURN

# ---- Sine and cosine of the signed angle in A (CDU units), x 2^14 ----
BA_COS: BZMF    BA_COS_NEG
        COM
BA_COS_NEG:
        AD      BA_90DEG                # cos a = sin(90 deg - |a|)
BA_SIN: TS      I_TMP0
        BZMF    BA_SIN_NEG
        CA      ZERO
        TCF     BA_FOLD
BA_SIN_NEG:
        COM
        TS      I_TMP0
        CA      BA_ONE
BA_FOLD:
        TS      I_TMP1                  # 1 for a negative sine
        CA      I_TMP0
        AD      BAM_90DEG
        BZMF    BA_LOOK
        COM                             # Beyond 90 deg: sin(180 deg - a)
        AD      BA_90DEG
        TS      I_TMP0
BA_LOOK:
        CA      I_TMP0
        MP      BA_128
        TS      I_TMP2                  # Table entry
        LXCH    I_TMP3                  # Fraction to the next
        INDEX   I_TMP2
        CA      BA_TABLE
        TS      I_TMP4
        INDEX   I_TMP2
        CA      BA_TABLE + 1
        SU      I_TMP4
        MP      I_TMP3
        AD      I_TMP4
        TS      I_TMP4
        CA      I_TMP1
        BZF     BA_PLUS
        CS      I_TMP4
        RETURN
BA_PLUS:
        CA      I_TMP4
        RETURN

BA_ONE:         DEC     1
BA_TWO:         DEC     2
BA_128:         DEC     128
BA_90DEG:       DEC     8192
BAM_90DEG:      DEC     -8192
BAM_62:         DEC     -62
BA_SLEW:        DEC     198             # 2.2 deg
BA_FULL:        DEC     4096            # 45 deg, so that no sum overflows
BA_TABLE:
${sineTable}
`;
