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

/** A = `value`, limited to +-I_SIGN, and kept in `to`. */
const limitedError = (axis: string, to: string): string => `        CA      CDU${axis}_CMD
        MSU     CDU${axis}
        TS      ${to}
        BZMF    BA_NEG_${axis}
        SU      I_SIGN
        BZMF    BA_KEEP_${axis}
        CA      I_SIGN
        TS      ${to}
        TCF     BA_KEEP_${axis}
BA_NEG_${axis}:
        AD      I_SIGN
        BZMF    BA_CUT_${axis}
        TCF     BA_KEEP_${axis}
BA_CUT_${axis}:
        CS      I_SIGN
        TS      ${to}
BA_KEEP_${axis}:
`;

/** Gimbal turn since the last pass. */
const gimbalRate = (axis: string, to: string): string => `        CA      CDU${axis}
        MSU     CDU${axis}_PREV
        TS      ${to}
        CA      CDU${axis}
        TS      CDU${axis}_PREV
`;

export const BODY_AXES_SOURCE = `
# ---- BODYAXES: DAP_ERR and DAP_RATE about the body axes, from CDU, CDU_CMD and CDU_PREV ----
#      Runs in T5RUPT. While the rendezvous radar steals cycles this has to stay short.
        ROUTINE BODYAXES
BODYAXES:
        QXCH    I_RET1
        # One of the four sines and cosines is worked out afresh in each pass, and all on the first
        CCS     BA_NEXT
        TCF     BA_ONE_OF
        TC      BA_SIN_Z
        TC      BA_COS_Z
        TC      BA_SIN_X
        TC      BA_COS_X
        CA      BA_FOUR
        TS      BA_NEXT
        TCF     BA_PHASE
BA_ONE_OF:
        TS      I_TMP5                  # BA_NEXT - 1 = 3, 2, 1, 0
        BZF     BA_LAST
        TS      BA_NEXT
        TCF     BA_PICK
BA_LAST:
        CA      BA_FOUR
        TS      BA_NEXT
BA_PICK:
        INDEX   I_TMP5
        TC      BA_JUMP
        TCF     BA_PHASE
BA_JUMP:
        TCF     BA_SIN_Z
        TCF     BA_COS_Z
        TCF     BA_SIN_X
        TCF     BA_COS_X

BA_PHASE:
        CA      BA_FULL
        TS      I_SIGN                  # Largest error passed on
        CA      P63_PH
        BZF     BA_CHK_PROG
        TCF     BA_BEFORE
BA_CHK_PROG:
        CA      PROG_ID
        AD      BAM_12
        BZF     BA_ASCENT               # Powered ascent turns as fast as its guidance asks
        CA      PROG_ID
        AD      BAM_62
        BZMF    BA_BEFORE
        TCF     BA_ERRORS
BA_ASCENT:
        TS      ATT_OFF
        TCF     BA_ERRORS
        # Before powered flight the ship turns at about 2 deg/s: the error is cut to what gives that
        # rate. Each gimbal then heads straight for its angle, so the middle one never swings towards
        # gimbal lock on the way. ATT_OFF = the largest gimbal angle still to turn through.
BA_BEFORE:
        CA      BA_SLEW
        TS      I_SIGN
        CA      ZERO
        TS      ATT_OFF
        CA      BA_TWO
BA_OFF_AXIS:
        TS      I_TMP0
        INDEX   I_TMP0
        CA      CDUX_CMD
        EXTEND
        INDEX   I_TMP0
        MSU     CDUX
        BZMF    BA_OFF_ABS
        TCF     BA_OFF_CMP
BA_OFF_ABS:
        COM
BA_OFF_CMP:
        TS      I_TMP2
        SU      ATT_OFF
        BZMF    BA_OFF_NEXT
        CA      I_TMP2
        TS      ATT_OFF
BA_OFF_NEXT:
        CCS     I_TMP0
        TCF     BA_OFF_AXIS

BA_ERRORS:
        CA      BA_CZ
        MP      BA_CX
        TS      I_D1                    # cos Z cos X
        CA      BA_CZ
        MP      BA_SX
        TS      I_D3                    # cos Z sin X
${limitedError("X", "I_TMP4")}${limitedError("Y", "I_TMP5")}${limitedError("Z", "I_TMP6")}        TC      BA_TURN
        CA      I_TMP4
        TS      DAP_ERR_X
        CA      I_TMP5
        TS      DAP_ERR_Y
        CA      I_TMP6
        TS      DAP_ERR_Z

${gimbalRate("X", "I_TMP4")}${gimbalRate("Y", "I_TMP5")}${gimbalRate("Z", "I_TMP6")}        TC      BA_TURN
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
        MP      BA_SZ
        DXCH    I_TMP0
${rounded("BA_R1")}        ADS     I_TMP4
        CA      I_TMP5
        MP      I_D1
        DXCH    I_TMP0
        CA      I_TMP6
        MP      BA_SX
        DAS     I_TMP0
${rounded("BA_R2")}        TS      I_TMP2
        CA      I_TMP6
        MP      BA_CX
        DXCH    I_TMP0
        CS      I_TMP5
        MP      I_D3
        DAS     I_TMP0
${rounded("BA_R3")}        TS      I_TMP6
        CA      I_TMP2
        TS      I_TMP5
        RETURN

# ---- Sines and cosines of the middle (Z) and outer (X) gimbal angles ----
BA_SIN_Z:
        QXCH    I_D0
        CA      CDUZ
        MSU     ZERO                    # Two's complement -> signed
        TC      BA_SIN
        TS      BA_SZ
        TCF     BA_TRIG_END
BA_COS_Z:
        QXCH    I_D0
        CA      CDUZ
        MSU     ZERO
        TC      BA_COS
        TS      BA_CZ
        TCF     BA_TRIG_END
BA_SIN_X:
        QXCH    I_D0
        CA      CDUX
        MSU     ZERO
        TC      BA_SIN
        TS      BA_SX
        TCF     BA_TRIG_END
BA_COS_X:
        QXCH    I_D0
        CA      CDUX
        MSU     ZERO
        TC      BA_COS
        TS      BA_CX
BA_TRIG_END:
        QXCH    I_D0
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
BA_FOUR:        DEC     4
BA_128:         DEC     128
BA_90DEG:       DEC     8192
BAM_90DEG:      DEC     -8192
BAM_12:         DEC     -12
BAM_62:         DEC     -62
BA_SLEW:        DEC     198             # 2.2 deg
BA_FULL:        DEC     4096            # 45 deg, so that no sum overflows
BA_TABLE:
${sineTable}
`;
