/**
 * The little linear algebra the filters need, on plain arrays: a vector is a
 * number[], a matrix a number[][] of rows. The matrices here are at most a few
 * dozen across, so clarity beats speed.
 */
export type Vector = number[];
export type Matrix = number[][];

export function zeros(rows: number, cols = rows): Matrix {
  return Array.from({ length: rows }, () => new Array<number>(cols).fill(0));
}

export function identity(n: number): Matrix {
  const m = zeros(n);
  for (let i = 0; i < n; i++) m[i][i] = 1;
  return m;
}

export function diag(values: number[]): Matrix {
  const m = zeros(values.length);
  values.forEach((v, i) => (m[i][i] = v));
  return m;
}

export function transpose(a: Matrix): Matrix {
  return a[0].map((_, j) => a.map((row) => row[j]));
}

export function mul(a: Matrix, b: Matrix): Matrix {
  const n = a.length, m = b[0].length, k = b.length;
  const out = zeros(n, m);
  for (let i = 0; i < n; i++) {
    for (let j = 0; j < m; j++) {
      let s = 0;
      for (let q = 0; q < k; q++) s += a[i][q] * b[q][j];
      out[i][j] = s;
    }
  }
  return out;
}

export function add(a: Matrix, b: Matrix): Matrix {
  return a.map((row, i) => row.map((v, j) => v + b[i][j]));
}

/** A · B · Aᵀ: how a covariance B looks after the linear map A. */
export function sandwich(a: Matrix, b: Matrix): Matrix {
  return mul(mul(a, b), transpose(a));
}

/** (A + Aᵀ) / 2: removes the asymmetry rounding errors creep into a covariance. */
export function symmetrize(a: Matrix): Matrix {
  return a.map((row, i) => row.map((v, j) => (v + a[j][i]) / 2));
}

/**
 * Cholesky factor of a symmetric positive definite A: the lower triangular L
 * with L Lᵀ = A. A matrix square root: for a covariance, its columns are
 * directions that, taken one standard deviation each, rebuild the covariance.
 */
export function cholesky(a: Matrix): Matrix {
  const n = a.length;
  const l = zeros(n);
  for (let i = 0; i < n; i++) {
    for (let j = 0; j <= i; j++) {
      let s = a[i][j];
      for (let k = 0; k < j; k++) s -= l[i][k] * l[j][k];
      if (i === j) {
        if (s <= 0) throw new Error("matrix is not positive definite");
        l[i][i] = Math.sqrt(s);
      } else {
        l[i][j] = s / l[j][j];
      }
    }
  }
  return l;
}

/**
 * Cholesky factor of a covariance, nudging the diagonal up if rounding has
 * made it lose its positiveness (a covariance with a direction of zero spread
 * is fine in principle, but has no factor).
 */
export function squareRoot(cov: Matrix): Matrix {
  for (let jitter = 0; ; jitter = jitter === 0 ? 1e-15 : jitter * 100) {
    try {
      return cholesky(jitter === 0 ? cov : cov.map((row, i) => row.map((v, j) => (i === j ? v + jitter * (1 + v) : v))));
    } catch (e) {
      if (jitter > 1e-6) throw e;
    }
  }
}

/** Solves A x = b for symmetric positive definite A (Cholesky). */
export function solveSpd(a: Matrix, b: Vector): Vector {
  return choleskySolve(cholesky(a), b);
}

/** Solves L Lᵀ x = b, given the Cholesky factor L. */
export function choleskySolve(l: Matrix, b: Vector): Vector {
  const n = l.length;
  const y = new Array<number>(n);
  for (let i = 0; i < n; i++) {
    let s = b[i];
    for (let k = 0; k < i; k++) s -= l[i][k] * y[k];
    y[i] = s / l[i][i];
  }
  const x = new Array<number>(n);
  for (let i = n - 1; i >= 0; i--) {
    let s = y[i];
    for (let k = i + 1; k < n; k++) s -= l[k][i] * x[k];
    x[i] = s / l[i][i];
  }
  return x;
}
