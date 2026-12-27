/**
 * The only host API available to the pure simulation modules beyond ES2022: a monotonic
 * clock present in browsers, workers and Node. Included by `tsconfig.pure.json` alone.
 */
declare const performance: { now(): number };
