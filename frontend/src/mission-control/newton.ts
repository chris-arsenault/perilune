/**
 * Newton targeting with Levenberg–Marquardt damping: find controls that drive every residual to
 * zero.
 *
 * With more controls than residuals each step is the smallest one, measured in units of
 * `scale`, that satisfies the linearised targets. Residuals should be scaled so that 1 means
 * "acceptable error".
 */

export interface NewtonProblem {
  /** Residuals at `x`, or `null` where the trajectory never reaches the target. */
  readonly residuals: (x: readonly number[]) => readonly number[] | null;
  readonly start: readonly number[];
  /** Typical size of a change in each control; also sets the finite-difference step. */
  readonly scale: readonly number[];
  readonly maxIterations?: number;
}

export interface NewtonResult {
  readonly x: readonly number[];
  readonly residuals: readonly number[];
  readonly converged: boolean;
}

function solveLinear(a: number[][], b: number[]): number[] | null {
  const n = b.length;
  const m = a.map((row, i) => [...row, b[i]]);
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let r = col + 1; r < n; r++) {
      if (Math.abs(m[r][col]) > Math.abs(m[pivot][col])) pivot = r;
    }
    if (Math.abs(m[pivot][col]) < 1e-14) return null;
    [m[col], m[pivot]] = [m[pivot], m[col]];
    for (let r = 0; r < n; r++) {
      if (r === col) continue;
      const f = m[r][col] / m[col][col];
      for (let c = col; c <= n; c++) m[r][c] -= f * m[col][c];
    }
  }
  return m.map((row, i) => row[n] / row[i]);
}

/** Finite-difference step, as a fraction of each control's scale. */
const FD_FRACTION = 1e-2;

const size = (r: readonly number[]): number => Math.hypot(...r);
const worst = (r: readonly number[]): number => Math.max(...r.map(Math.abs));

/** Solve `problem`, or return `null` when even the starting point has no defined residuals. */
export function solveNewton(problem: NewtonProblem): NewtonResult | null {
  const { residuals, scale } = problem;
  let x = [...problem.start];
  let r = residuals(x);
  if (!r) return null;

  let damping = 1e-6;
  for (let iter = 0; iter < (problem.maxIterations ?? 20) && worst(r) > 1; iter++) {
    const base = r;
    // Columns of the Jacobian in scaled controls.
    const columns = x.map((xi, j) => {
      const h = FD_FRACTION * scale[j];
      const moved = [...x];
      moved[j] = xi + h;
      const rj = residuals(moved);
      return rj ? rj.map((v, i) => (v - base[i]) / FD_FRACTION) : base.map(() => 0);
    });
    const m = base.length;
    const normal = Array.from({ length: m }, (_, p) =>
      Array.from({ length: m }, (_, q) => columns.reduce((sum, c) => sum + c[p] * c[q], 0))
    );
    const trace = normal.reduce((sum, row, i) => sum + row[i], 0);

    let accepted = false;
    for (let attempt = 0; attempt < 14 && !accepted; attempt++) {
      const damped = normal.map((row, i) => row.map((v, j) => (i === j ? v + damping * trace : v)));
      const w = solveLinear(
        damped,
        base.map((v) => -v)
      );
      if (w) {
        const candidate = x.map(
          (xi, j) => xi + scale[j] * columns[j].reduce((sum, v, i) => sum + v * w[i], 0)
        );
        const rc = residuals(candidate);
        if (rc && size(rc) < size(base)) {
          x = candidate;
          r = rc;
          accepted = true;
          damping = Math.max(1e-12, damping * 0.1);
          break;
        }
      }
      damping = Math.max(damping, 1e-9) * 8;
    }
    if (!accepted) break;
  }
  return { x, residuals: r, converged: worst(r) <= 1 };
}
