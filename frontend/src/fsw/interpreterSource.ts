/**
 * The LGC's interpreter, as Block II opcodes.
 *
 * It runs one floating-point instruction at a time whenever no job is waiting, so navigation,
 * guidance and the autopilot always come first. `IP_ON` is 1 while a listing is running. The
 * instruction formats are in `interpretive.ts`.
 *
 * `INTERP` (bank 02, fixed-fixed) fetches instructions and operands from any bank. `INTARITH`
 * (bank 14) does the arithmetic. A number is an exponent word and a double-precision mantissa.
 */

import { INTERPRETIVE_OPS } from "./interpretive";

/** Maximum nested `CALL` frames in `IT_STK` (2 words per frame). */
export const INTERPRETER_STACK_FRAMES = 10;

/** Unswitched cells of the interpreter. */
export const INTERPRETER_ERASABLE = {
  IP_ON: 0o1040,
  IP_PC: 0o1041, // Next instruction
  IP_BB: 0o1042, // and its bank
  IT_OP: 0o1043,
  IT_D: 0o1044,
  IT_A: 0o1045,
  IT_B: 0o1046,
  FA_E: 0o1047, // First number, and the result
  FA_H: 0o1050,
  FA_L: 0o1051,
  FB_E: 0o1052, // Second number
  FB_H: 0o1053,
  FB_L: 0o1054,
  IT_P: 0o1055,
  IT_SH: 0o1056,
  IT_T1: 0o1057,
  IT_T2: 0o1060,
  IT_D0: 0o1061, // 2 words
  IT_D1: 0o1063, // 2 words
  IT_N: 0o1065,
  IT_RET0: 0o1066,
  IT_RET1: 0o1067,
  IT_RET2: 0o1070,
  IT_SP: 0o1071, // Words in use on the return stack
  IT_STK: 0o0600, // 20 words (10 frames, unswitched E1: 0o0600..0o0623)
  IT_V: 0o1106, // Vector scratch, 9 words
  IT_ACC: 0o1117, // Running sum, 3 words
  IT_NEXT: 0o1122,
} as const;

/** Fixed-fixed part: placed at the end of bank 02. */
export const INTERPRETER_FIXED_SOURCE = `
# ---- INTERP: one instruction of the interpretive language (${INTERPRETIVE_OPS.length} operations) ----
        ROUTINE INTERP
INTERP: CA      IP_BB
        TS      FB
        EXTEND
        INDEX   IP_PC
        DCA     0
        DXCH    IT_OP
        EXTEND
        INDEX   IP_PC
        DCA     2
        DXCH    IT_A
        CA      IP_PC
        AD      K_FOUR
        TS      IP_PC
        CA      BB_BANK14
        TS      FB
        INDEX   IT_OP
        TCF     IT_TABLE

# A = operand -> IT_P, with its erasable bank selected. Leaves fixed operands' bank in FB
IT_POINT:
        TS      IT_P
        MASK    K_BIT14
        BZF     IP_ERAS
        CA      IP_BB
        TS      FB
        CA      IT_P
        MASK    K_LO13
        TS      IT_P
        RETURN
IP_ERAS:
        CA      IT_P
        TS      EB
        MASK    K_LO8
        AD      K_WINDOW
        TS      IT_P
        RETURN

# A = operand -> number in FA, or in FB
IT_LDA: QXCH    IT_RET2
        TC      IT_POINT
        INDEX   IT_P
        CA      0
        TS      FA_E
        EXTEND
        INDEX   IT_P
        DCA     1
        DXCH    FA_H
        TCF     IT_LDX
IT_LDB: QXCH    IT_RET2
        TC      IT_POINT
        INDEX   IT_P
        CA      0
        TS      FB_E
        EXTEND
        INDEX   IT_P
        DCA     1
        DXCH    FB_H
IT_LDX: CA      BB_BANK14
        TS      FB
        QXCH    IT_RET2
        RETURN

# FA -> the number at operand A
IT_STO: QXCH    IT_RET2
        TC      IT_POINT
        CA      FA_E
        INDEX   IT_P
        TS      0
        DCA     FA_H
        INDEX   IT_P
        DXCH    1
        QXCH    IT_RET2
        RETURN

# Basic opcodes called from a listing. They come back here with TC Q
IT_NATIVE:
        CA      IT_A
        TS      FB
        INDEX   IT_D
        TC      0
        TCF     EXEC_LOOP

K_FOUR:         DEC     4
K_LO8:          OCT     00377
K_LO13:         OCT     17777
K_WINDOW:       OCT     01400
`;

/** Load, operate on and store three components: `body` works on FA and FB. */
const threeTimes = (name: string, body: string): string => `${name}:
        CA      IS_TWO
${name}_L:
        TS      IT_N
${body}        CA      IT_D
        TC      IT_STO
        CA      IS_THREE
        ADS     IT_D
        CA      IS_THREE
        ADS     IT_B
        CCS     IT_N
        TCF     ${name}_L
        TCF     EXEC_LOOP
`;

const nextA = `        CA      IS_THREE
        ADS     IT_A
`;

const loadBoth = `        CA      IT_A
        TC      IT_LDA
        CA      IT_B
        TC      IT_LDB
`;

/** `IT_V[slot] = a[i] b[j] - a[j] b[i]` for a cross product. */
const crossComponent = (i: number, j: number, slot: number): string => `        CA      IT_A
        AD      IS_K${3 * i}
        TC      IT_LDA
        CA      IT_B
        AD      IS_K${3 * j}
        TC      IT_LDB
        TC      FMUL
        CA      FA_E
        TS      IT_ACC
        DCA     FA_H
        DXCH    IT_ACC + 1
        CA      IT_A
        AD      IS_K${3 * j}
        TC      IT_LDA
        CA      IT_B
        AD      IS_K${3 * i}
        TC      IT_LDB
        TC      FMUL
        CS      FA_H
        TS      FB_H
        CS      FA_L
        TS      FB_L
        CA      FA_E
        TS      FB_E
        TC      IT_TAKE
        TC      FADD
        CA      FA_E
        TS      IT_V + ${slot}
        DCA     FA_H
        DXCH    IT_V + ${slot + 1}
`;

const powersOfTwo = Array.from(
  { length: 14 },
  (_, n) => `        DEC     ${2 ** (14 - n) - (n === 0 ? 1 : 0)}`
).join("\n");

export const INTERPRETER_SOURCE = `
# ==============================================================================
# BANK 14 (SWITCHED 0o2000..0o3777): FLOATING-POINT ARITHMETIC OF THE INTERPRETER
# ==============================================================================
        BANK    14
        SETLOC  2000

        ROUTINE INTARITH
IT_TABLE:
${INTERPRETIVE_OPS.map((op) => `        TCF     OP_${op}`).join("\n")}

OP_MOV: CA      IT_A
        TC      IT_LDA
OP_PUT: CA      IT_D
        TC      IT_STO
        TCF     EXEC_LOOP

OP_ADD:
${loadBoth}        TC      FADD
        TCF     OP_PUT
OP_SUB:
${loadBoth}        TC      FBNEG
        TC      FADD
        TCF     OP_PUT
OP_MUL:
${loadBoth}        TC      FMUL
        TCF     OP_PUT
OP_DIV:
${loadBoth}        TC      FDIV
        TCF     OP_PUT
OP_ABS: CA      IT_A
        TC      IT_LDA
        CA      FA_H
        BZMF    OP_ABS_N
        TCF     OP_PUT
OP_ABS_N:
        CS      FA_H
        TS      FA_H
        CS      FA_L
        TS      FA_L
        TCF     OP_PUT
OP_SQRT:
        CA      IT_A
        TC      IT_LDA
        TC      FSQRT
        TCF     OP_PUT
OP_MAX: TC      FCOMP
        BZMF    OP_USE_B
        TCF     OP_USE_A
OP_MIN: TC      FCOMP
        BZMF    OP_USE_A
OP_USE_B:
        CA      IT_B
        TC      IT_LDA
        TCF     OP_PUT
OP_USE_A:
        CA      IT_A
        TC      IT_LDA
        TCF     OP_PUT

${threeTimes("OP_VMOV", `        CA      IT_A\n        TC      IT_LDA\n${nextA}`)}
${threeTimes("OP_VADD", `${loadBoth}        TC      FADD\n${nextA}`)}
${threeTimes("OP_VSUB", `${loadBoth}        TC      FBNEG\n        TC      FADD\n${nextA}`)}
${threeTimes("OP_VSCL", `${loadBoth}        TC      FMUL\n`)}
OP_DOT: CA      ZERO
        TS      IT_ACC
        TS      IT_ACC + 1
        TS      IT_ACC + 2
        CA      IS_TWO
OP_DOT_L:
        TS      IT_N
${loadBoth}        TC      FMUL
        CA      IT_ACC
        TS      FB_E
        DCA     IT_ACC + 1
        DXCH    FB_H
        TC      FADD
        CA      FA_E
        TS      IT_ACC
        DCA     FA_H
        DXCH    IT_ACC + 1
${nextA}        CA      IS_THREE
        ADS     IT_B
        CCS     IT_N
        TCF     OP_DOT_L
        TCF     OP_PUT

OP_CROSS:
${crossComponent(1, 2, 0)}${crossComponent(2, 0, 3)}${crossComponent(0, 1, 6)}        CA      IS_V
        TS      IT_A
        TCF     OP_VMOV

OP_IFLT:
        TC      FCOMP
        BZMF    OP_LT_1
        TCF     EXEC_LOOP
OP_LT_1:
        BZF     EXEC_LOOP
OP_GOTO:
        CA      IT_D
        TS      IP_PC
        TCF     EXEC_LOOP
OP_IFIS:
        CA      IT_A
        TC      IT_POINT
        INDEX   IT_P
        CA      0
        SU      IT_B
        BZF     OP_GOTO
        TCF     EXEC_LOOP
OP_SETI:
        CA      IT_D
        TC      IT_POINT
        CA      IT_A
        INDEX   IT_P
        TS      0
        TCF     EXEC_LOOP
OP_CALL:
        CA      IT_SP
        AD      ISM_STK
        BZMF    OP_CALL_OK
        CA      IS_ALARM                # Return stack full: raise PROG 01302 and yield safely
        TS      LAST_ALARM
        TCF     OP_YIELD
OP_CALL_OK:
        CA      IP_PC
        INDEX   IT_SP
        TS      IT_STK
        CA      IP_BB
        INDEX   IT_SP
        TS      IT_STK + 1
        CA      IS_TWO
        ADS     IT_SP
        CA      IT_A
        TS      IP_BB
        TCF     OP_GOTO
OP_RET: CS      IS_TWO
        ADS     IT_SP
        INDEX   IT_SP
        CA      IT_STK
        TS      IP_PC
        INDEX   IT_SP
        CA      IT_STK + 1
        TS      IP_BB
        TCF     EXEC_LOOP
OP_YIELD:
        CA      ZERO
        TS      IP_ON
        TCF     EXEC_LOOP
OP_NATIVE:
        TCF     IT_NATIVE

# ---- Fixed point <-> floating point ----
OP_FLTDP:
        CA      IT_A
        TC      IT_POINT
        EXTEND
        INDEX   IT_P
        DCA     0
        DXCH    FA_H
        CA      IT_B
        TS      FA_E
        TC      FNORM
        TCF     OP_PUT
OP_FLTSP:
        CA      IT_A
        TC      IT_POINT
        INDEX   IT_P
        CA      0
        TS      FA_H
        CA      ZERO
        TS      FA_L
        CA      IT_B
        TS      FA_E
        TC      FNORM
        TCF     OP_PUT
OP_FIXDP:
        TC      FFIX
        CA      IT_D
        TC      IT_POINT
        DCA     FB_H
        INDEX   IT_P
        DXCH    0
        TCF     EXEC_LOOP
OP_FIXSP:
        TC      FFIX
        TC      FROUND
        CA      IT_D
        TC      IT_POINT
        CA      FB_H
        INDEX   IT_P
        TS      0
        TCF     EXEC_LOOP
OP_FIXCDU:
        # Turns -> two's-complement gimbal angle. One turn is 2^15 units, half a turn overflows
        CA      IT_A
        TC      IT_LDA
        CA      IS_ONE
        ADS     FA_E
        TC      FFIX1
        TC      FROUND
        CA      FB_H
        BZF     OP_CDU_0
        BZMF    OP_CDU_N
        TCF     OP_CDU_P
OP_CDU_0:
        CA      ZERO
        TCF     OP_CDU_P
OP_CDU_N:
        AD      IS_ONE
OP_CDU_P:
        TS      IT_T1
        CA      IT_D
        TC      IT_POINT
        CA      IT_T1
        INDEX   IT_P
        TS      0
        TCF     EXEC_LOOP

# ---- Table look-ups shared with the landing guidance ----
OP_SINCDU:
        TC      IT_TRIG
        CA      M_SIN
        TCF     OP_TRIG
OP_COSCDU:
        TC      IT_TRIG
        CA      M_COS
OP_TRIG:
        TS      FA_H
        CA      ZERO
        TS      FA_L
        TS      FA_E
        TC      FNORM
        TCF     OP_PUT
IT_TRIG:
        QXCH    IT_RET0
        CA      IT_A
        TC      IT_POINT
        INDEX   IT_P
        CA      0
        TS      M_ARG0
        TC      SINCOS
        QXCH    IT_RET0
        RETURN
OP_ARCTAN:
        # Bring both to the larger exponent, halved so that neither is a full word
${loadBoth}        CA      FA_H
        BZF     OP_ATN_B                # Zero has no size: use the other's
        CA      FB_H
        BZF     OP_ATN_A
        CA      FA_E
        SU      FB_E
        BZMF    OP_ATN_B
OP_ATN_A:
        CA      FA_E
        TCF     OP_ATN_E
OP_ATN_B:
        CA      FB_E
OP_ATN_E:
        AD      IS_ONE
        TS      IT_B
        DCA     FB_H
        DXCH    IT_ACC + 1
        CA      FB_E
        TS      IT_ACC
        TC      FFIX1
        CA      FB_H
        TS      M_ARG0
        CA      IT_ACC
        TS      FA_E
        DCA     IT_ACC + 1
        DXCH    FA_H
        TC      FFIX1
        CA      FB_H
        TS      M_ARG1
        TC      ATAN2
        # Two's complement, half turns either way -> turns
        TS      FA_H
        BZMF    OP_ATN_N
        TCF     OP_ATN_P
OP_ATN_N:
        AD      ISM_ONE
        TS      FA_H
OP_ATN_P:
        CA      ZERO
        TS      FA_L
        CA      ISM_ONE
        TS      FA_E
        TC      FNORM
        TCF     OP_PUT

OP_COPY:
        # IT_B words, last first. Both blocks lie within one erasable bank each
        CA      IT_B
OP_COPY_L:
        AD      ISM_ONE
        TS      IT_N
        CA      IT_A
        AD      IT_N
        TC      IT_POINT
        INDEX   IT_P
        CA      0
        TS      IT_T1
        CA      IT_D
        AD      IT_N
        TC      IT_POINT
        CA      IT_T1
        INDEX   IT_P
        TS      0
        CA      IT_N
        BZF     EXEC_LOOP
        TCF     OP_COPY_L

# ---- FA - FB for a comparison: A = its sign ----
FCOMP:  QXCH    IT_RET0
${loadBoth}        TC      FBNEG
        TC      FADD
        CA      FA_H
        QXCH    IT_RET0
        RETURN

IT_TAKE:
        CA      IT_ACC
        TS      FA_E
        DCA     IT_ACC + 1
        DXCH    FA_H
        RETURN

FBNEG:  CS      FB_H
        TS      FB_H
        CS      FB_L
        TS      FB_L
        RETURN

# ---- FA = FA + FB ----
FADD:   QXCH    IT_RET1
        CA      FB_H
        BZF     FA_DONE
        CA      FA_H
        BZF     FA_COPYB
        CA      FA_E
        SU      FB_E
        TS      IT_SH
        BZMF    FA_SWAP
        TCF     FA_SHIFT
FA_SWAP:
        # The larger exponent goes in FA
        CS      IT_SH
        TS      IT_SH
        CA      FA_E
        XCH     FB_E
        TS      FA_E
        DCA     FA_H
        DXCH    FB_H
        DXCH    FA_H
FA_SHIFT:
        TC      FB_RIGHT
        DCA     FB_H
        DAS     FA_H
        BZF     FA_NORM
        # Overflow: halve, and put the lost bit back on top
        TS      IT_T1
        INCR    FA_E
        CA      FA_L
        MP      IS_HALF
        TS      IT_T2
        CA      FA_H
        MP      IS_HALF
        DXCH    FA_H
        CA      ZERO
        LXCH    IT_T2
        DAS     FA_H
        CA      IT_T1
        BZMF    FA_OV_N
        CA      IS_HALF
        TCF     FA_OV
FA_OV_N:
        CS      IS_HALF
FA_OV:  ADS     FA_H
        TCF     FA_DONE
FA_COPYB:
        CA      FB_E
        TS      FA_E
        DCA     FB_H
        DXCH    FA_H
        TCF     FA_DONE
FA_NORM:
        TC      FNORM
FA_DONE:
        QXCH    IT_RET1
        RETURN

# ---- Shift FB's mantissa right by IT_SH places ----
FB_RIGHT:
        CA      IT_SH
        AD      ISM_14
        BZMF    FR_FINE
        TS      IT_SH
        CA      ZERO
        XCH     FB_H
        TS      FB_L
        CA      IT_SH
        AD      ISM_14
        BZMF    FR_FINE
        CA      ZERO
        TS      FB_L
        RETURN
FR_FINE:
        CA      IT_SH
        BZF     FR_DONE
        AD      ISM_14
        BZF     FR_WORD
        CA      FB_L
        EXTEND
        INDEX   IT_SH
        MP      IS_POW2
        TS      IT_T2
        CA      FB_H
        EXTEND
        INDEX   IT_SH
        MP      IS_POW2
        DXCH    FB_H
        CA      ZERO
        LXCH    IT_T2
        DAS     FB_H
FR_DONE:
        RETURN
FR_WORD:
        CA      ZERO
        XCH     FB_H
        TS      FB_L
        RETURN

# ---- Shift FA's mantissa left until it is at least one half ----
FNORM:  CA      FA_H
        BZF     FN_LOW
FN_TEST:
        BZMF    FN_NEG
        TCF     FN_POS
FN_NEG: COM
FN_POS: AD      ISM_8191
        BZMF    FN_LEFT
        RETURN
FN_LEFT:
        DCA     FA_H
        DDOUBL
        DXCH    FA_H
        CA      FA_E
        AD      ISM_ONE
        TS      FA_E
        CA      FA_H
        BZF     FN_LOW
        TCF     FN_TEST
FN_LOW: CA      FA_L
        BZF     FN_ZERO
        TS      FA_H
        CA      ZERO
        TS      FA_L
        CA      FA_E
        AD      ISM_14
        TS      FA_E
        CA      FA_H
        TCF     FN_TEST
FN_ZERO:
        CA      ZERO
        TS      FA_E
        TS      FA_H
        TS      FA_L
        RETURN

# ---- FA = FA x FB ----
FMUL:   QXCH    IT_RET1
        CA      FB_E
        ADS     FA_E
        CA      ZERO
        TS      IT_D0
        CA      FA_L
        MP      FB_H
        TS      IT_D0 + 1
        CA      FA_H
        MP      FB_L
        TS      IT_T1
        CA      ZERO
        LXCH    IT_T1
        DAS     IT_D0
        CA      FA_H
        MP      FB_H
        DAS     IT_D0
        DCA     IT_D0
        DXCH    FA_H
        TC      FNORM
        QXCH    IT_RET1
        RETURN

# ---- FA = FA / FB: a quarter of the quotient in two divisions ----
FDIV:   QXCH    IT_RET1
        CA      FB_H
        BZF     FD_BY_0
        CA      FA_H
        BZF     FD_ZERO
        CS      FB_E
        AD      FA_E
        AD      IS_TWO
        TS      FA_E
        CA      FA_L
        MP      IS_QUARTER
        TS      IT_T1
        CA      FA_H
        MP      IS_QUARTER
        DXCH    IT_D0
        CA      ZERO
        LXCH    IT_T1
        DAS     IT_D0
        DCA     IT_D0
        DV      FB_H
        TS      IT_T1                   # First quotient
        CA      ZERO
        TS      IT_D1
        TS      IT_D1 + 1
        CA      L
        MP      IS_QUARTER              # Remainder
        DXCH    IT_D1
        CA      IT_T1
        MP      FB_L
        TS      IT_T2
        CS      IT_T2
        MP      IS_QUARTER
        DAS     IT_D1
        DCA     IT_D1
        DV      FB_H
        TS      IT_T2
        CA      IT_T1
        TS      FA_H
        CA      ZERO
        TS      FA_L
        CA      IT_T2
        MP      IS_FOUR
        DAS     FA_H
        TC      FNORM
        QXCH    IT_RET1
        RETURN
FD_BY_0:
        # There is no answer. Light PROG, and go on with zero rather than a number out of nowhere
        CA      IS_ALARM
        TS      LAST_ALARM
        CA      ZERO
        TS      FA_H
        TS      FA_L
FD_ZERO:
        TC      FNORM
        QXCH    IT_RET1
        RETURN

# ---- FA = square root of FA (0 if negative) ----
FSQRT:  QXCH    IT_RET1
        CA      FA_H
        BZMF    FS_ZERO
        CA      FA_E
        MP      IS_HALF
        TS      IT_SH                   # Half the exponent
        CA      L
        BZF     FS_EVEN
        BZMF    FS_ODD_N
        INCR    IT_SH                   # Odd: halve the mantissa and round the exponent up
        TCF     FS_ODD
FS_ODD_N:
FS_ODD: CA      FA_L
        MP      IS_HALF
        TS      IT_T1
        CA      FA_H
        MP      IS_HALF
        DXCH    FA_H
        CA      ZERO
        LXCH    IT_T1
        DAS     FA_H
FS_EVEN:
        CA      FA_H
        TC      SQRT15
        TS      IT_T1
        # One Newton step in double precision: y/2 + (m/2)/y
        CA      FA_L
        MP      IS_HALF
        TS      IT_T2
        CA      FA_H
        MP      IS_HALF
        DXCH    IT_D0
        CA      ZERO
        LXCH    IT_T2
        DAS     IT_D0
        CA      IT_T1
        MP      IS_HALF
        DXCH    FA_H
        DCA     IT_D0
        DV      IT_T1
        TS      IT_D1
        CA      L
        ZL
        DV      IT_T1
        TS      IT_D1 + 1
        DCA     IT_D1
        DAS     FA_H
        BZF     FS_FIT
        # Just below a power of four the last place rounds up to a whole one
        CA      IS_MAX
        TS      FA_H
        TS      FA_L
FS_FIT: CA      IT_SH
        TS      FA_E
        TC      FNORM
        QXCH    IT_RET1
        RETURN
FS_ZERO:
        CA      ZERO
        TS      FA_E
        TS      FA_H
        TS      FA_L
        QXCH    IT_RET1
        RETURN

# ---- Number at operand IT_A -> FB_H as fixed point with 2^IT_B as full scale, saturated ----
FFIX:   QXCH    IT_RET0
        CA      IT_A
        TC      IT_LDA
        QXCH    IT_RET0
FFIX1:  QXCH    IT_RET1
        DCA     FA_H
        DXCH    FB_H
        CA      IT_B
        SU      FA_E
        TS      IT_SH
        BZF     FX_DONE
        BZMF    FX_BIG
        TC      FB_RIGHT
FX_DONE:
        QXCH    IT_RET1
        RETURN
FX_BIG: CA      FB_H
        BZF     FX_DONE
        BZMF    FX_BIG_N
        CA      IS_MAX
        TCF     FX_SAT
FX_BIG_N:
        CS      IS_MAX
FX_SAT: TS      FB_H
        TS      FB_L
        TCF     FX_DONE

# ---- Round FB_H by its low word ----
FROUND: CA      FB_L
        DOUBLE
        TS      IT_T1                   # Skips on overflow, with A = +1 or -1
        RETURN
        AD      FB_H
        TS      IT_T1
        TCF     FROUND_K
        RETURN                          # Full scale already
FROUND_K:
        CA      IT_T1
        TS      FB_H
        RETURN

IS_K0:          DEC     0
IS_ONE:         DEC     1
ISM_ONE:        DEC     -1
IS_TWO:         DEC     2
IS_THREE:       DEC     3
IS_K3:          DEC     3
IS_K6:          DEC     6
IS_FOUR:        DEC     4
ISM_14:         DEC     -14
ISM_8191:       DEC     -8191
IS_HALF:        DEC     8192
IS_QUARTER:     DEC     4096
IS_MAX:         DEC     16383
ISM_STK:        DEC     ${-(INTERPRETER_STACK_FRAMES - 1) * 2}
IS_ALARM:       OCT     01302
IS_V:           GENADR  IT_V
IS_POW2:
${powersOfTwo}
`;
