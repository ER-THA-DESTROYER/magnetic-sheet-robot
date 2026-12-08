// Magnetic sheet robot: rigid-link statics solver (JavaScript port).
//
// Port of the Python reference model in sim/model/ (rod.py, field.py,
// magnetization.py). The Python model is the reference; this file must match
// it on the cases in data/reference_cases.json (see tests/reference.test.mjs).
//
// Model: N rigid links joined by torsional springs (discretized elastica) in a
// vertical plane, x = travel direction, y = up. SI units throughout.
// Coordinates q = [x0, y0, theta_0 .. theta_{N-1}] (base node and link angles).
// Energy = bending + magnetic (-m.B at each deformed link) + gravity + ground
// penalty. The equilibrium is found by minimizing the energy with a damped
// Newton method (finite-difference Hessian of the analytic gradient).

export const MU0 = 4e-7 * Math.PI;

// ---------------------------------------------------------------- profiles
// phi(s): magnetization angle in the sheet's own frame at arc length s [m].
export function makeProfile(spec) {
  if (spec.type === "harmonic") {
    const turns = spec.turns ?? 1;
    return (s, L) => (2 * Math.PI * turns * s) / L + spec.beta;
  }
  if (spec.type === "uniform") return () => spec.angle;
  if (spec.type === "two-segment") {
    // angle a over the first fraction of the length, angle b over the rest
    return (s, L) => (s < spec.split * L ? spec.a : spec.b);
  }
  throw new Error(`unknown profile ${spec.type}`);
}

export function makeSheet({ L, w, t, E, rho, M, N, phi }) {
  const ds = L / N;
  const A = w * t;
  const I = (w * t ** 3) / 12;
  const phiMid = new Float64Array(N);
  for (let i = 0; i < N; i++) phiMid[i] = phi((i + 0.5) * ds, L);
  return { L, w, t, E, rho, M, N, ds, A, I, EI: E * I, phiMid };
}

// ------------------------------------------------------------------ fields
// A field returns [Bx, By, dBx/dx, dBx/dy, dBy/dx, dBy/dy] at (x, y).
export function cubeMoment(Br, side) {
  return (Br * side ** 3) / MU0;
}

export function makeField(spec) {
  if (spec.type === "uniform") {
    const out = [spec.Bx, spec.By, 0, 0, 0, 0];
    return () => out;
  }
  if (spec.type === "dipole") {
    // point dipole in the bending plane at (x, y), moment [A m^2] at angle [rad]
    const mx = spec.moment * Math.cos(spec.angle);
    const my = spec.moment * Math.sin(spec.angle);
    const c = MU0 / (4 * Math.PI);
    return (x, y) => {
      const rx = x - spec.x;
      const ry = y - spec.y;
      const r = Math.hypot(rx, ry);
      const ux = rx / r;
      const uy = ry / r;
      const mu = mx * ux + my * uy;
      const b = c / r ** 3;
      const g = (3 * c) / r ** 4;
      return [
        b * (3 * mu * ux - mx),
        b * (3 * mu * uy - my),
        g * (2 * mx * ux + mu * (1 - 5 * ux * ux)),
        g * (mx * uy + my * ux - 5 * mu * ux * uy),
        g * (my * ux + mx * uy - 5 * mu * ux * uy),
        g * (2 * my * uy + mu * (1 - 5 * uy * uy)),
      ];
    };
  }
  throw new Error(`unknown field ${spec.type}`);
}

// -------------------------------------------------------------- kinematics
export function nodePositions(sheet, q) {
  const nodes = [[q[0], q[1]]];
  let x = q[0];
  let y = q[1];
  for (let i = 0; i < sheet.N; i++) {
    x += sheet.ds * Math.cos(q[2 + i]);
    y += sheet.ds * Math.sin(q[2 + i]);
    nodes.push([x, y]);
  }
  return nodes;
}

// ------------------------------------------------------ energy and gradient
export function energyAndGrad(sheet, q, field, { g = 9.81, groundK = null, clampAngle = null } = {}) {
  const { N, ds } = sheet;
  const k = sheet.EI / ds;
  const V = sheet.A * ds;
  const grad = new Float64Array(N + 2);
  let U = 0;

  // elastic
  for (let i = 0; i < N - 1; i++) {
    const d = q[3 + i] - q[2 + i];
    U += 0.5 * k * d * d;
    grad[2 + i] -= k * d;
    grad[3 + i] += k * d;
  }
  if (clampAngle !== null) {
    const d = q[2] - clampAngle;
    U += k * d * d;
    grad[2] += 2 * k * d;
  }

  // per-link magnetic + gravity loads, per-node ground loads
  const Fx = new Float64Array(N);
  const Fy = new Float64Array(N);
  const fy = new Float64Array(N + 1);
  const torque = new Float64Array(N);
  const weight = g ? sheet.rho * V * g : 0;
  let nx = q[0];
  let ny = q[1];
  const nodeY = new Float64Array(N + 1);
  nodeY[0] = ny;
  for (let i = 0; i < N; i++) {
    const th = q[2 + i];
    const c = Math.cos(th);
    const s = Math.sin(th);
    const cx = nx + 0.5 * ds * c;
    const cy = ny + 0.5 * ds * s;
    const a = sheet.phiMid[i] + th;
    const mx = sheet.M * Math.cos(a);
    const my = sheet.M * Math.sin(a);
    const [Bx, By, Gxx, Gxy, Gyx, Gyy] = field(cx, cy);
    U -= V * (mx * Bx + my * By);
    torque[i] = V * (mx * By - my * Bx);
    Fx[i] = V * (mx * Gxx + my * Gyx);
    Fy[i] = V * (mx * Gxy + my * Gyy) - weight;
    U += weight * cy;
    nx += ds * c;
    ny += ds * s;
    nodeY[i + 1] = ny;
  }
  if (groundK) {
    for (let j = 0; j <= N; j++) {
      const trib = j === 0 || j === N ? ds / 2 : ds;
      const pen = sheet.t / 2 - nodeY[j];
      if (pen > 0) {
        U += 0.5 * groundK * trib * pen * pen;
        fy[j] = groundK * trib * pen;
      }
    }
  }

  // chain rule: loads downstream of link k act through ds * n_k
  let accFx = 0;
  let accFy = 0;
  let accfy = 0;
  for (let i = N - 1; i >= 0; i--) {
    accfy += fy[i + 1];
    const lx = 0.5 * Fx[i] + accFx;
    const ly = 0.5 * Fy[i] + accFy + accfy;
    const th = q[2 + i];
    grad[2 + i] -= torque[i] + ds * (-Math.sin(th) * lx + Math.cos(th) * ly);
    accFx += Fx[i];
    accFy += Fy[i];
  }
  grad[0] = -accFx;
  grad[1] = -(accFy + accfy + fy[0]);
  return { U, grad };
}

// -------------------------------------------------------------- linear algebra
function cholesky(H, n, shift) {
  // lower-triangular factor of H + shift*I, or null if not positive definite
  const Lm = new Float64Array(n * n);
  for (let i = 0; i < n; i++) {
    for (let j = 0; j <= i; j++) {
      let sum = H[i * n + j] + (i === j ? shift : 0);
      for (let m = 0; m < j; m++) sum -= Lm[i * n + m] * Lm[j * n + m];
      if (i === j) {
        if (!(sum > 0)) return null;
        Lm[i * n + i] = Math.sqrt(sum);
      } else {
        Lm[i * n + j] = sum / Lm[j * n + j];
      }
    }
  }
  return Lm;
}

function choleskySolve(Lm, n, b) {
  const y = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    let sum = b[i];
    for (let m = 0; m < i; m++) sum -= Lm[i * n + m] * y[m];
    y[i] = sum / Lm[i * n + i];
  }
  const x = new Float64Array(n);
  for (let i = n - 1; i >= 0; i--) {
    let sum = y[i];
    for (let m = i + 1; m < n; m++) sum -= Lm[m * n + i] * x[m];
    x[i] = sum / Lm[i * n + i];
  }
  return x;
}

// ------------------------------------------------------------------ solver
// options: fixBase (hold node 0), holdCentroidX (hold the mean node x, stands
// in for static friction on the frictionless ground), g, groundK, clampAngle.
export function solveStatics(sheet, field, q0, options = {}) {
  const { fixBase = false, holdCentroidX = null, tol = 1e-9, maxIter = 200 } = options;
  const { N, L, ds } = sheet;
  const Uref = sheet.EI / L;
  const hold = holdCentroidX !== null && holdCentroidX !== undefined;
  const freeIdx = [];
  for (let i = 0; i < N + 2; i++) {
    if (i < 2 && fixBase) continue;
    if (i === 0 && hold) continue;
    freeIdx.push(i);
  }
  const n = freeIdx.length;
  const scale = (i) => (i < 2 ? L : 1);

  const assemble = (z) => {
    const q = Float64Array.from(q0);
    for (let a = 0; a < n; a++) q[freeIdx[a]] = z[a] * scale(freeIdx[a]);
    if (hold) {
      let rel = 0;
      let sum = 0;
      for (let i = 0; i < N; i++) {
        rel += ds * Math.cos(q[2 + i]);
        sum += rel;
      }
      q[0] = holdCentroidX - sum / (N + 1);
    }
    return q;
  };
  const fun = (z) => {
    const q = assemble(z);
    const { U, grad } = energyAndGrad(sheet, q, field, options);
    if (hold) {
      for (let i = 0; i < N; i++) {
        grad[2 + i] += (grad[0] * ds * Math.sin(q[2 + i]) * (N - i)) / (N + 1);
      }
    }
    const g = new Float64Array(n);
    for (let a = 0; a < n; a++) g[a] = (grad[freeIdx[a]] * scale(freeIdx[a])) / Uref;
    return { U: U / Uref, g };
  };
  const hessian = (z) => {
    const h = 1e-6;
    const H = new Float64Array(n * n);
    const zp = Float64Array.from(z);
    for (let j = 0; j < n; j++) {
      zp[j] = z[j] + h;
      const gp = fun(zp).g;
      zp[j] = z[j] - h;
      const gm = fun(zp).g;
      zp[j] = z[j];
      for (let i = 0; i < n; i++) H[i * n + j] = (gp[i] - gm[i]) / (2 * h);
    }
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < i; j++) {
        const avg = 0.5 * (H[i * n + j] + H[j * n + i]);
        H[i * n + j] = avg;
        H[j * n + i] = avg;
      }
    }
    return H;
  };
  const maxAbs = (v) => v.reduce((m, x) => Math.max(m, Math.abs(x)), 0);
  const diagScale = (H) => {
    let m = 1e-300;
    for (let i = 0; i < n; i++) m = Math.max(m, Math.abs(H[i * n + i]));
    return m;
  };

  let z = new Float64Array(n);
  for (let a = 0; a < n; a++) z[a] = q0[freeIdx[a]] / scale(freeIdx[a]);
  let { U, g } = fun(z);
  let lambda = 0;
  for (let iter = 0; iter < maxIter && maxAbs(g) >= tol; iter++) {
    const H = hessian(z);
    const hs = diagScale(H);
    let accepted = false;
    for (let attempt = 0; attempt < 40 && !accepted; attempt++) {
      const Lm = cholesky(H, n, lambda);
      if (Lm) {
        const p = choleskySolve(Lm, n, g.map((x) => -x));
        const zn = z.map((x, a) => x + p[a]);
        const next = fun(zn);
        let slope = 0;
        for (let a = 0; a < n; a++) slope += g[a] * p[a];
        const descent = next.U <= U + 1e-4 * slope;
        const flat = next.U <= U + 1e-12 * (1 + Math.abs(U)) && maxAbs(next.g) < maxAbs(g);
        if (Number.isFinite(next.U) && (descent || flat)) {
          z = zn;
          U = next.U;
          g = next.g;
          accepted = true;
          lambda = lambda > 1e-10 * hs ? lambda / 10 : 0;
          break;
        }
      }
      lambda = Math.max(10 * lambda, 1e-6 * hs);
    }
    if (!accepted) break;
  }

  const q = assemble(z);
  const Hfinal = hessian(z);
  const stable = cholesky(Hfinal, n, 1e-7 * Math.max(1, diagScale(Hfinal))) !== null;
  const gradNorm = maxAbs(g);
  let minY = Infinity;
  let finite = true;
  for (const [x, y] of nodePositions(sheet, q)) {
    minY = Math.min(minY, y);
    if (!Number.isFinite(x) || !Number.isFinite(y)) finite = false;
  }
  const airborne = Boolean(options.groundK) && (!finite || minY > sheet.t / 2);
  return { q, energy: U * Uref, gradNorm, converged: gradNorm < 1e-6, stable, airborne };
}

// -------------------------------------------------------------- diagnostics
export function diagnose(sheet, q, field, { g = 9.81, groundK = null } = {}) {
  const nodes = nodePositions(sheet, q);
  const V = sheet.A * sheet.ds;
  const Fmag = [0, 0];
  const Mnet = [0, 0];
  for (let i = 0; i < sheet.N; i++) {
    const cx = 0.5 * (nodes[i][0] + nodes[i + 1][0]);
    const cy = 0.5 * (nodes[i][1] + nodes[i + 1][1]);
    const a = sheet.phiMid[i] + q[2 + i];
    const mx = sheet.M * Math.cos(a);
    const my = sheet.M * Math.sin(a);
    const [, , Gxx, Gxy, Gyx, Gyy] = field(cx, cy);
    Fmag[0] += V * (mx * Gxx + my * Gyx);
    Fmag[1] += V * (mx * Gxy + my * Gyy);
    Mnet[0] += V * mx;
    Mnet[1] += V * my;
  }
  let reactionY = 0;
  let nContact = 0;
  if (groundK) {
    nodes.forEach(([, y], j) => {
      const trib = j === 0 || j === sheet.N ? sheet.ds / 2 : sheet.ds;
      const pen = sheet.t / 2 - y;
      if (pen > 0) {
        reactionY += groundK * trib * pen;
        nContact += 1;
      }
    });
  }
  let muRequired = 0;
  if (Fmag[0] !== 0) muRequired = reactionY > 0 ? Math.abs(Fmag[0]) / reactionY : Infinity;
  const weight = sheet.rho * sheet.A * sheet.L * g;
  return { Fmag, Mnet, weight, reactionY, nContact, muRequired };
}

// ================================================================= dynamics
// Port of sim/model/dynamics.py: the same chain with inertia.
//   M(q) q'' = Q - m Jc^T a_bias,  M = m Jc^T Jc + diag(J),  J = m (ds^2 + t^2) / 12
// Q holds -dU/dq (elastic, magnetic, gravity), joint damping (taken implicitly)
// and contact on every node (disc of radius t/2): normal penalty + dashpot,
// Coulomb friction regularized by tanh(v_t / vSlip) and limited so it cannot
// reverse the sliding in one step. Self-contact keeps the sheet from passing
// through itself: every node is pushed away from every link that is not one of
// its neighbours once their centrelines are closer than the thickness t
// (penalty selfK * ds * overlap with a dashpot, frictionless; the reaction is
// shared between the two ends of the link). Time stepping: semi-implicit Euler.

// Number of pairs of non-neighbouring links of the polyline `nodes` that cross.
export function selfCrossings(nodes) {
  const side = (p, q, r) => Math.sign((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]));
  let count = 0;
  for (let i = 0; i < nodes.length - 1; i++) {
    for (let j = i + 2; j < nodes.length - 1; j++) {
      const [a, b, c, d] = [nodes[i], nodes[i + 1], nodes[j], nodes[j + 1]];
      if (side(a, b, c) * side(a, b, d) < 0 && side(c, d, a) * side(c, d, b) < 0) count += 1;
    }
  }
  return count;
}

// Flat ground at y = 0 plus rectangular walls [xLeft, xRight, height] (m).
export function makeTerrain({ mu = 0.5, K = 1e6, zeta = 0.5, vSlip = 1e-3, walls = [] } = {}) {
  const DEEP = 1.0; // walls continue below the ground
  // signed distance to the solid, unit normal, and whether a wall is the nearest surface
  const distance = (x, y) => {
    let d = y;
    let nx = 0;
    let ny = 1;
    let wall = false;
    for (const [x0, x1, h] of walls) {
      const rx = x - 0.5 * (x0 + x1);
      const ry = y - 0.5 * (h - DEEP);
      const ax = Math.abs(rx) - 0.5 * (x1 - x0);
      const ay = Math.abs(ry) - 0.5 * (h + DEEP);
      const ox = Math.max(ax, 0);
      const oy = Math.max(ay, 0);
      const out = Math.hypot(ox, oy);
      let db;
      let bx = 0;
      let by = 0;
      if (out === 0) {
        if (ax >= ay) { db = ax; bx = 1; } else { db = ay; by = 1; }
      } else {
        db = out;
        bx = ox / out;
        by = oy / out;
      }
      if (rx < 0) bx = -bx;
      if (ry < 0) by = -by;
      if (db < d) { d = db; nx = bx; ny = by; wall = true; }
    }
    return [d, nx, ny, wall];
  };
  return { mu, K, zeta, vSlip, walls, distance };
}

// weights: wMid[i][k] share of link k in midpoint i (1 below the diagonal, 1/2 on it)
function chainConstants(N) {
  const S = new Float64Array(N * N); // S[a,b] = sum_i wMid[i,a] wMid[i,b]
  const colSum = new Float64Array(N); // sum_i wMid[i,a]
  const w = (i, k) => (k < i ? 1 : k === i ? 0.5 : 0);
  for (let a = 0; a < N; a++) {
    for (let i = 0; i < N; i++) colSum[a] += w(i, a);
    for (let b = 0; b < N; b++) {
      let sum = 0;
      for (let i = 0; i < N; i++) sum += w(i, a) * w(i, b);
      S[a * N + b] = sum;
    }
  }
  return { S, colSum };
}

function fillMass(sheet, q, consts, M) {
  const { N, ds } = sheet;
  const n = N + 2;
  const m = sheet.rho * sheet.A * ds;
  const Jrot = (m * (ds * ds + sheet.t * sheet.t)) / 12;
  M.fill(0);
  M[0] = m * N;
  M[n + 1] = m * N;
  for (let a = 0; a < N; a++) {
    const sa = Math.sin(q[2 + a]);
    const ca = Math.cos(q[2 + a]);
    const mx = -m * ds * sa * consts.colSum[a];
    const my = m * ds * ca * consts.colSum[a];
    M[2 + a] = mx;
    M[(2 + a) * n] = mx;
    M[n + 2 + a] = my;
    M[(2 + a) * n + 1] = my;
    for (let b = 0; b <= a; b++) {
      const val = m * ds * ds * consts.S[a * N + b] * Math.cos(q[2 + a] - q[2 + b]);
      M[(2 + a) * n + 2 + b] = val;
      M[(2 + b) * n + 2 + a] = val;
    }
    M[(2 + a) * n + 2 + a] += Jrot;
  }
}

export function massMatrix(sheet, q) {
  const M = new Float64Array((sheet.N + 2) ** 2);
  fillMass(sheet, q, chainConstants(sheet.N), M);
  return M;
}

// Time step [s] from the highest bending and contact frequencies.
export function stableStep(sheet, q0, terrain = null, safety = 0.4, selfK = null) {
  const { N, ds } = sheet;
  const n = N + 2;
  const k = sheet.EI / ds;
  const Lm = cholesky(massMatrix(sheet, q0), n, 0);
  // largest eigenvalue of M^-1 K by power iteration (K = k D^T D on the angles)
  let x = Float64Array.from({ length: n }, (_, i) => (i % 2 ? -1 : 1) * (1 + 0.01 * i));
  let w2 = 0;
  for (let it = 0; it < 400; it++) {
    const Kx = new Float64Array(n);
    for (let i = 0; i < N - 1; i++) {
      const d = k * (x[3 + i] - x[2 + i]);
      Kx[2 + i] -= d;
      Kx[3 + i] += d;
    }
    const y = choleskySolve(Lm, n, Kx);
    let norm = 0;
    for (let i = 0; i < n; i++) norm += y[i] * y[i];
    norm = Math.sqrt(norm);
    w2 = norm;
    for (let i = 0; i < n; i++) x[i] = y[i] / norm;
    if (it === 0) {
      let nx = 0;
      for (let i = 0; i < n; i++) nx += x[i] * x[i];
      for (let i = 0; i < n; i++) x[i] /= Math.sqrt(nx);
    }
  }
  if (terrain) w2 = Math.max(w2, (2 * terrain.K) / (sheet.rho * sheet.A));
  if (selfK) w2 = Math.max(w2, (4 * selfK) / (sheet.rho * sheet.A));
  return safety / Math.sqrt(w2);
}

// Stepper for animation. step(q, v, field, dt) advances q and v in place by one
// step and returns the state it started from: { U, T, pen, penWall, cx, cy, minSelf }.
// selfK: self-contact stiffness per unit length [N/m^2]; null lets the sheet pass through itself.
export function makeDynamics(sheet, { terrain = null, g = 9.81, jointDamping = 1e-4, selfK = 1e6, selfZeta = 0.5 } = {}) {
  const { N, ds } = sheet;
  const n = N + 2;
  const m = sheet.rho * sheet.A * ds;
  const Jrot = (m * (ds * ds + sheet.t * sheet.t)) / 12;
  const consts = chainConstants(N);
  const c = jointDamping * (sheet.EI / ds);
  const radius = sheet.t / 2;
  const M = new Float64Array(n * n);
  const A = new Float64Array(n * n);
  const rhs = new Float64Array(n);
  const nodeX = new Float64Array(N + 1);
  const nodeY = new Float64Array(N + 1);
  const velX = new Float64Array(N + 1);
  const velY = new Float64Array(N + 1);
  const fx = new Float64Array(N + 1);
  const fy = new Float64Array(N + 1);
  const ax = new Float64Array(N);
  const ay = new Float64Array(N);

  function step(q, v, field, dt) {
    const { U: U0, grad } = energyAndGrad(sheet, q, field, { g });
    let U = U0;
    fillMass(sheet, q, consts, M);
    for (let i = 0; i < n; i++) rhs[i] = -grad[i];

    // node positions and velocities; midpoint velocities for the kinetic energy
    let T = 0;
    let cx = 0;
    let cy = 0;
    nodeX[0] = q[0];
    nodeY[0] = q[1];
    velX[0] = v[0];
    velY[0] = v[1];
    for (let i = 0; i < N; i++) {
      const s = Math.sin(q[2 + i]);
      const co = Math.cos(q[2 + i]);
      const w = v[2 + i];
      nodeX[i + 1] = nodeX[i] + ds * co;
      nodeY[i + 1] = nodeY[i] + ds * s;
      velX[i + 1] = velX[i] - ds * s * w;
      velY[i + 1] = velY[i] + ds * co * w;
      const mvx = 0.5 * (velX[i] + velX[i + 1]);
      const mvy = 0.5 * (velY[i] + velY[i + 1]);
      T += 0.5 * m * (mvx * mvx + mvy * mvy) + 0.5 * Jrot * w * w;
      cx += 0.5 * (nodeX[i] + nodeX[i + 1]) / N;
      cy += 0.5 * (nodeY[i] + nodeY[i + 1]) / N;
    }

    let pen = 0;
    let penWall = 0;
    let any = false;
    let minSelf = Infinity;
    fx.fill(0);
    fy.fill(0);
    if (selfK) {
      const thick = sheet.t;
      const cs = 2 * selfZeta * Math.sqrt(selfK * ds * sheet.rho * sheet.A * ds);
      for (let i = 0; i <= N; i++) {
        for (let j = 0; j < N; j++) {
          if (j >= i - 2 && j <= i + 1) continue;          // neighbouring links
          const ex = nodeX[j + 1] - nodeX[j];
          const ey = nodeY[j + 1] - nodeY[j];
          const rx = nodeX[i] - nodeX[j];
          const ry = nodeY[i] - nodeY[j];
          const s = Math.min(1, Math.max(0, (rx * ex + ry * ey) / (ds * ds)));
          const gx = rx - s * ex;
          const gy = ry - s * ey;
          const d = Math.hypot(gx, gy);
          if (d < minSelf) minSelf = d;
          if (!(d < thick) || !(d > 1e-12)) continue;
          const nx = gx / d;
          const ny = gy / d;
          const vn = (velX[i] - (1 - s) * velX[j] - s * velX[j + 1]) * nx
            + (velY[i] - (1 - s) * velY[j] - s * velY[j + 1]) * ny;
          const mag = Math.max(0, selfK * ds * (thick - d) - cs * vn);
          fx[i] += mag * nx;
          fy[i] += mag * ny;
          fx[j] -= (1 - s) * mag * nx;
          fy[j] -= (1 - s) * mag * ny;
          fx[j + 1] -= s * mag * nx;
          fy[j + 1] -= s * mag * ny;
          U += 0.5 * selfK * ds * (thick - d) * (thick - d);
          any = true;
        }
      }
    }
    if (terrain) {
      for (let j = 0; j <= N; j++) {
        const [d, nx, ny, wall] = terrain.distance(nodeX[j], nodeY[j]);
        const p = radius - d;
        if (!(p > 0)) continue;
        any = true;
        const trib = j === 0 || j === N ? ds / 2 : ds;
        const cn = 2 * terrain.zeta * Math.sqrt(terrain.K * trib * sheet.rho * sheet.A * trib);
        const vn = velX[j] * nx + velY[j] * ny;
        const fn = Math.max(0, terrain.K * trib * p - cn * vn);
        const tx = ny;
        const ty = -nx;
        const vt = velX[j] * tx + velY[j] * ty;
        const ft = -Math.min(terrain.mu * fn * Math.tanh(Math.abs(vt) / terrain.vSlip),
          (sheet.rho * sheet.A * trib * Math.abs(vt)) / dt) * Math.sign(vt);
        fx[j] += fn * nx + ft * tx;
        fy[j] += fn * ny + ft * ty;
        U += 0.5 * terrain.K * trib * p * p;
        pen = Math.max(pen, p);
        if (wall) penWall = Math.max(penWall, p);
      }
    }
    if (any) {
      let accX = 0;
      let accY = 0;
      for (let k = N - 1; k >= 0; k--) {
        accX += fx[k + 1];
        accY += fy[k + 1];
        rhs[2 + k] += ds * (-Math.sin(q[2 + k]) * accX + Math.cos(q[2 + k]) * accY);
      }
      rhs[0] += accX + fx[0];
      rhs[1] += accY + fy[0];
    }

    // centripetal terms: a_i = -ds sum_k wMid[i,k] e_k w_k^2
    let runX = 0;
    let runY = 0;
    let sumAx = 0;
    let sumAy = 0;
    for (let i = 0; i < N; i++) {
      const w2 = v[2 + i] * v[2 + i];
      const ex = Math.cos(q[2 + i]) * w2;
      const ey = Math.sin(q[2 + i]) * w2;
      ax[i] = -ds * (runX + 0.5 * ex);
      ay[i] = -ds * (runY + 0.5 * ey);
      runX += ex;
      runY += ey;
      sumAx += ax[i];
      sumAy += ay[i];
    }
    rhs[0] -= m * sumAx;
    rhs[1] -= m * sumAy;
    let tailX = 0; // sum of a over midpoints i > k
    let tailY = 0;
    for (let k = N - 1; k >= 0; k--) {
      const lx = tailX + 0.5 * ax[k];
      const ly = tailY + 0.5 * ay[k];
      rhs[2 + k] -= m * ds * (-Math.sin(q[2 + k]) * lx + Math.cos(q[2 + k]) * ly);
      tailX += ax[k];
      tailY += ay[k];
    }

    // (M + dt C) v_new = M v + dt rhs,  C = c D^T D on the angles
    for (let i = 0; i < n; i++) {
      let sum = dt * rhs[i];
      for (let jj = 0; jj < n; jj++) sum += M[i * n + jj] * v[jj];
      rhs[i] = sum;
    }
    A.set(M);
    for (let i = 0; i < N - 1; i++) {
      const a = 2 + i;
      A[a * n + a] += dt * c;
      A[(a + 1) * n + a + 1] += dt * c;
      A[a * n + a + 1] -= dt * c;
      A[(a + 1) * n + a] -= dt * c;
    }
    const vNew = choleskySolve(cholesky(A, n, 0), n, rhs);
    for (let i = 0; i < n; i++) {
      v[i] = vNew[i];
      q[i] += dt * vNew[i];
    }
    return { U, T, pen, penWall, cx, cy, minSelf };
  }
  return { step };
}

// Integrate from q0 (and v0) to tEnd, recording every recordDt. fieldAt(t)
// returns the field function at time t. Mirrors dynamics.simulate in Python.
export function simulate(sheet, fieldAt, q0, tEnd, options = {}) {
  const { v0 = null, terrain = null, g = 9.81, jointDamping = 1e-4, recordDt = 1e-4, selfK = 1e6 } = options;
  const q = Float64Array.from(q0);
  const v = v0 ? Float64Array.from(v0) : new Float64Array(sheet.N + 2);
  let dt = options.dt ?? stableStep(sheet, q, terrain, 0.4, selfK);
  const steps = Math.ceil(tEnd / dt - 1e-9);
  dt = tEnd / steps;
  const every = Math.max(1, Math.round(recordDt / dt));
  const dyn = makeDynamics(sheet, { terrain, g, jointDamping, selfK });
  const out = { t: [], q: [], v: [], kinetic: [], potential: [], centroid: [], maxPenetration: 0, maxPenetrationWall: 0, minSelfDistance: Infinity, dt };
  for (let step = 0; step <= steps; step++) {
    const qBefore = Float64Array.from(q);
    const vBefore = Float64Array.from(v);
    const s = dyn.step(q, v, fieldAt(step * dt), dt);
    out.maxPenetration = Math.max(out.maxPenetration, s.pen);
    out.minSelfDistance = Math.min(out.minSelfDistance, s.minSelf);
    out.maxPenetrationWall = Math.max(out.maxPenetrationWall, s.penWall);
    if (step % every === 0 || step === steps) {
      out.t.push(step * dt);
      out.q.push(qBefore);
      out.v.push(vBefore);
      out.kinetic.push(s.T);
      out.potential.push(s.U);
      out.centroid.push([s.cx, s.cy]);
    }
  }
  return out;
}

// move an angle toward a target by at most maxStep (same units; used to turn the field at a limited rate)
export function turnToward(angle, target, maxStep) {
  const d = target - angle;
  return Math.abs(d) <= maxStep ? target : angle + Math.sign(d) * maxStep;
}

// The rig ties the stage's slide to the magnet's spin: stage position [mm] after the magnet has turned
// from angle0 to angle [deg], at mmPerTurn of slide per turn (positive turn = positive x).
export function slideWithSpin(offset0, angle0, angle, mmPerTurn) {
  return offset0 + (mmPerTurn * (angle - angle0)) / 360;
}
