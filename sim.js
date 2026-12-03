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
