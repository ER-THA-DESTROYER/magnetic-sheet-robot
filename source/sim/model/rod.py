"""Planar sheet model: N rigid links joined by torsional springs (statics).

Reduced-order model of the magnetic sheet as a discretized Kirchhoff elastica
(the project spec allows "rigid links connected by compliant joints").

Geometry (all SI): link i (i = 0..N-1) has length ds = L / N and absolute
angle theta_i from the +x axis; y is up. Node 0 is at (x0, y0), and
node j = node 0 + ds * sum_{i<j} (cos theta_i, sin theta_i).
The generalized coordinates are q = [x0, y0, theta_0, ..., theta_{N-1}].

Total potential energy
    U = sum_joints 1/2 k (theta_{i+1} - theta_i)^2          k = E I / ds
      - sum_links V m_i . B(c_i)                             V = A ds
      + sum_links rho V g y(c_i)
      + 1/2 K sum_nodes l_j max(0, t/2 - y_j)^2              (ground penalty)
with m_i = M [cos, sin](phi_i + theta_i) evaluated at the link midpoint c_i.
Because B is evaluated at the deformed position, the gradient of the magnetic
term gives both the couple m x B and the force (m . grad) B.
"""
from dataclasses import dataclass
from typing import Callable

import numpy as np
from scipy.optimize import minimize


@dataclass
class Sheet:
    L: float      # length [m]
    w: float      # width [m]
    t: float      # thickness [m]
    E: float      # Young's modulus [Pa]
    rho: float    # density [kg/m^3]
    M: float      # magnetization magnitude [A/m]
    phi: Callable  # magnetization angle profile phi(s) [rad]
    N: int = 40   # number of links

    @property
    def ds(self):
        return self.L / self.N

    @property
    def A(self):
        return self.w * self.t

    @property
    def I(self):  # noqa: E743
        return self.w * self.t**3 / 12

    @property
    def EI(self):
        return self.E * self.I

    @property
    def s_mid(self):
        return (np.arange(self.N) + 0.5) * self.ds


@dataclass
class StaticsResult:
    x0: float
    y0: float
    theta: np.ndarray   # (N,) link angles [rad]
    nodes: np.ndarray   # (N+1, 2) node positions [m]
    energy: float       # total potential energy [J]
    converged: bool
    grad_norm: float    # max |dU/dq| in units of EI/L (dimensionless)
    stable: bool = True  # False if the energy Hessian has a negative eigenvalue


def node_positions(sheet, x0, y0, theta):
    e = np.column_stack([np.cos(theta), np.sin(theta)])
    nodes = np.empty((sheet.N + 1, 2))
    nodes[0] = (x0, y0)
    nodes[1:] = nodes[0] + sheet.ds * np.cumsum(e, axis=0)
    return nodes


def energy_and_grad(sheet, q, field, g=9.81, ground_K=None, clamp_angle=None):
    """Total potential energy U [J] and its gradient dU/dq.

    ground_K: ground penalty stiffness per unit length [N/m^2], None = no ground.
    clamp_angle: if given, the s = 0 end is held at this angle by a half-length
    spring (stiffness 2k), which models a clamped end to second order.
    """
    N, ds = sheet.N, sheet.ds
    x0, y0, theta = q[0], q[1], np.asarray(q[2:], dtype=float)
    k = sheet.EI / ds
    V = sheet.A * ds

    cos_t, sin_t = np.cos(theta), np.sin(theta)
    e = np.column_stack([cos_t, sin_t])
    n = np.column_stack([-sin_t, cos_t])
    nodes = node_positions(sheet, x0, y0, theta)
    mid = nodes[:-1] + 0.5 * ds * e

    # elastic
    dtheta = np.diff(theta)
    U = 0.5 * k * np.sum(dtheta**2)
    g_theta = np.zeros(N)
    g_theta[:-1] -= k * dtheta
    g_theta[1:] += k * dtheta
    if clamp_angle is not None:
        U += 0.5 * (2 * k) * (theta[0] - clamp_angle) ** 2
        g_theta[0] += 2 * k * (theta[0] - clamp_angle)

    # magnetic: energy, couple on each link, force on each link midpoint
    ang = sheet.phi(sheet.s_mid) + theta
    m = sheet.M * np.column_stack([np.cos(ang), np.sin(ang)])
    B = field.B(mid)
    G = field.gradB(mid)
    U -= V * np.sum(m * B)
    torque = V * (m[:, 0] * B[:, 1] - m[:, 1] * B[:, 0])
    F = V * np.einsum("nji,nj->ni", G, m)  # F_k = V m_j dB_j/dx_k

    # gravity
    if g:
        weight = sheet.rho * V * g
        U += weight * np.sum(mid[:, 1])
        F[:, 1] -= weight

    # ground penalty on nodes (centerline rests at y = t/2)
    f = np.zeros((N + 1, 2))
    if ground_K:
        trib = np.full(N + 1, ds)
        trib[[0, -1]] = ds / 2
        pen = np.maximum(0.0, sheet.t / 2 - nodes[:, 1])
        U += 0.5 * ground_K * np.sum(trib * pen**2)
        f[:, 1] = ground_K * trib * pen

    # chain rule: forces on everything downstream of link k act through ds * n_k
    F_after = np.cumsum(F[::-1], axis=0)[::-1] - F          # sum_{i>k} F_i
    f_after = np.cumsum(f[::-1], axis=0)[::-1][1:]          # sum_{j>k} f_j
    lever = 0.5 * F + F_after + f_after
    g_theta -= torque + ds * np.sum(n * lever, axis=1)
    g_base = -(F.sum(axis=0) + f.sum(axis=0))

    return U, np.concatenate([g_base, g_theta])


def _hessian(fun, z, h=1e-6):
    """Symmetric finite-difference Hessian from the analytic gradient."""
    n = z.size
    H = np.empty((n, n))
    for i in range(n):
        dz = np.zeros(n)
        dz[i] = h
        H[:, i] = (fun(z + dz)[1] - fun(z - dz)[1]) / (2 * h)
    return 0.5 * (H + H.T)


def _newton_polish(fun, z, tol, max_iter=60):
    """Damped Newton iterations to drive the gradient to tol.

    Negative or tiny Hessian eigenvalues are replaced by their magnitude (or a
    small floor) so the step is always a descent direction. Returns the
    solution, its gradient norm, and whether the Hessian there is positive
    semi-definite (a stable equilibrium).
    """
    U, g = fun(z)
    for _ in range(max_iter):
        if np.abs(g).max() < tol:
            break
        w, Q = np.linalg.eigh(_hessian(fun, z))
        w_mod = np.maximum(np.abs(w), 1e-8 * np.abs(w).max())
        p = -Q @ ((Q.T @ g) / w_mod)
        step, accepted = 1.0, False
        for _ in range(40):
            U_new, g_new = fun(z + step * p)
            descent = U_new <= U + 1e-4 * step * (g @ p)
            flat = (U_new <= U + 1e-12 * (1 + abs(U))
                    and np.abs(g_new).max() < np.abs(g).max())
            if descent or flat:
                accepted = True
                break
            step *= 0.5
        if not accepted:
            break
        z, U, g = z + step * p, U_new, g_new
    w = np.linalg.eigvalsh(_hessian(fun, z))
    stable = bool(w.min() > -1e-7 * max(1.0, np.abs(w).max()))
    return z, float(np.abs(g).max()), stable


def solve_statics(sheet, field, q0=None, fix_base=False, clamp_angle=None,
                  g=9.81, ground_K=None, hold_centroid_x=None, gtol=1e-9,
                  maxiter=50000):
    """Equilibrium shape by minimizing the total potential energy.

    fix_base: hold node 0 at its initial position (removes rigid translation;
    required whenever nothing else, such as the ground or a field gradient,
    fixes the position).
    hold_centroid_x: if given, the mean x of the nodes is held at this value
    while the sheet is otherwise free. The contact itself is frictionless, so
    this stands in for static friction keeping the sheet where it was placed;
    diagnose() reports the friction coefficient that would be needed.
    The problem is solved in dimensionless form (lengths / L, energy / (EI/L)):
    BFGS to reach the basin, then damped Newton to a tight gradient tolerance.
    Large loads can have several equilibria; the one found depends on q0.
    result.stable tells whether the state found is a minimum (stable) or a
    saddle (an equilibrium that a small disturbance would leave).
    """
    N, L = sheet.N, sheet.L
    U_ref = sheet.EI / L
    if q0 is None:
        q0 = np.zeros(N + 2)
    q0 = np.asarray(q0, dtype=float)
    scale = np.concatenate([[L, L], np.ones(N)])   # q = scale * z
    free = np.ones(N + 2, dtype=bool)
    if fix_base and hold_centroid_x is not None:
        raise ValueError("use either fix_base or hold_centroid_x, not both")
    if fix_base:
        free[:2] = False
    if hold_centroid_x is not None:
        free[0] = False   # x0 follows from the angles
    # number of nodes downstream of each link, as a fraction of all nodes
    downstream = (N - np.arange(N)) / (N + 1)

    def assemble(z_free):
        q = q0.copy()
        q[free] = z_free * scale[free]
        if hold_centroid_x is not None:
            rel_x = sheet.ds * np.cumsum(np.cos(q[2:]))
            q[0] = hold_centroid_x - rel_x.sum() / (N + 1)
        return q

    def fun(z_free):
        q = assemble(z_free)
        U, grad = energy_and_grad(sheet, q, field, g=g, ground_K=ground_K,
                                  clamp_angle=clamp_angle)
        if hold_centroid_x is not None:
            # chain rule through x0(theta)
            grad[2:] += grad[0] * sheet.ds * np.sin(q[2:]) * downstream
        return U / U_ref, grad[free] * scale[free] / U_ref

    res = minimize(fun, q0[free] / scale[free], jac=True, method="BFGS",
                   options={"gtol": gtol, "maxiter": maxiter})
    z, grad_norm, stable = _newton_polish(fun, res.x, tol=gtol)
    q = assemble(z)
    energy = fun(z)[0] * U_ref
    theta = q[2:].copy()
    return StaticsResult(
        x0=q[0], y0=q[1], theta=theta,
        nodes=node_positions(sheet, q[0], q[1], theta),
        energy=float(energy),
        converged=bool(grad_norm < 1e-6),
        grad_norm=grad_norm,
        stable=stable,
    )


@dataclass
class RampResult:
    results: list            # StaticsResult for each step that rests on the ground
    fractions: np.ndarray    # load fractions of those steps
    lifted_off: bool         # True if the sheet left the ground during the ramp
    liftoff_fraction: float  # first fraction with no resting state (nan if none)


def ramp_statics(sheet, field_at, fractions, q0=None, **solve_kw):
    """Follow the equilibrium while the field is ramped up (continuation).

    field_at(f) returns the field at load fraction f; each step starts from
    the previous solution. With a ground, the ramp stops at the first step
    where no node touches it: under a permanent magnet a free-floating
    equilibrium is not stable, so that step is reported as lift-off.
    """
    ground = bool(solve_kw.get("ground_K"))
    results, done = [], []
    q = q0
    for f in fractions:
        res = solve_statics(sheet, field_at(f), q0=q, **solve_kw)
        finite = bool(np.all(np.isfinite(res.nodes)))
        airborne = ground and (not finite or res.nodes[:, 1].min() > sheet.t / 2)
        if airborne:
            return RampResult(results, np.array(done), True, float(f))
        results.append(res)
        done.append(f)
        q = np.concatenate([[res.x0, res.y0], res.theta])
    return RampResult(results, np.array(done), False, float("nan"))


def diagnose(sheet, res, field, g=9.81, ground_K=None):
    """Force summary of a solved state (all SI).

    F_mag: net magnetic force on the sheet [N] (x, y).
    weight: sheet weight [N]. reaction_y: total ground normal force [N].
    n_contact: number of nodes touching the ground.
    mu_required: |F_mag_x| / reaction_y, the friction coefficient needed to
    hold the sheet against the lateral magnetic pull (inf if not in contact).
    M_net: net magnetic moment of the deformed sheet [A m^2] (x, y).
    """
    V = sheet.A * sheet.ds
    mid = 0.5 * (res.nodes[:-1] + res.nodes[1:])
    ang = sheet.phi(sheet.s_mid) + res.theta
    m = sheet.M * np.column_stack([np.cos(ang), np.sin(ang)])
    F_mag = V * np.einsum("nji,nj->i", field.gradB(mid), m)
    reaction_y, n_contact = 0.0, 0
    if ground_K:
        trib = np.full(sheet.N + 1, sheet.ds)
        trib[[0, -1]] = sheet.ds / 2
        pen = np.maximum(0.0, sheet.t / 2 - res.nodes[:, 1])
        reaction_y = float(ground_K * np.sum(trib * pen))
        n_contact = int(np.count_nonzero(pen))
    if F_mag[0] == 0.0:
        mu_required = 0.0
    elif reaction_y > 0.0:
        mu_required = float(abs(F_mag[0]) / reaction_y)
    else:
        mu_required = float("inf")
    return {
        "F_mag": F_mag,
        "weight": sheet.rho * sheet.A * sheet.L * g,
        "reaction_y": reaction_y,
        "n_contact": n_contact,
        "mu_required": mu_required,
        "M_net": V * m.sum(axis=0),
    }
