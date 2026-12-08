"""Planar sheet model in motion: the rigid-link chain of rod.py with inertia.

Same coordinates as rod.py: q = [x0, y0, theta_0 .. theta_{N-1}], y up, SI units.

Mass: each link is a rigid bar of mass m = rho A ds at its midpoint c_i with
rotary inertia m (ds^2 + t^2) / 12, so
    T = 1/2 sum m |c_i'|^2 + 1/2 sum J theta_i'^2 ,   c' = Jc(q) q'
and the equations of motion are
    M(q) q'' = Q(q, q', t) - m Jc^T a_bias ,          M = m Jc^T Jc + diag(J)
where a_bias holds the centripetal terms of c''.

Generalized force Q:
  * elastic joints, magnetic couple and gradient force, gravity: -dU/dq from
    rod.energy_and_grad (the field may change in time);
  * joint damping, torque c (theta_{i+1}' - theta_i') with c = joint_damping * k
    (stiffness-proportional; joint_damping is a time in seconds);
  * contact with the terrain on every node, treated as a disc of radius t/2:
    normal penalty K * tributary length * penetration plus a dashpot (no
    adhesion), and Coulomb friction mu * normal force, regularized by
    tanh(v_t / v_slip) and limited so it cannot reverse the sliding in one step.

  * self-contact, so the sheet cannot pass through itself: every node is
    pushed away from every link that is not one of its neighbours once their
    centrelines are closer than the thickness t (penalty self_K * ds * overlap
    with a dashpot, frictionless). The reaction is shared between the two ends
    of the link.

Time stepping: semi-implicit (symplectic) Euler with the joint damping taken
implicitly. The step is set from the stiffest of the bending and contact
frequencies unless given.
"""
from dataclasses import dataclass, field as dc_field

import numpy as np
from scipy.linalg import eigh

from .rod import energy_and_grad, node_positions


@dataclass
class Terrain:
    """Flat ground at y = 0 with optional rectangular walls standing on it.

    walls: list of (x_left, x_right, height) [m]. mu: Coulomb friction.
    K: penalty stiffness per unit sheet length [N/m^2]. zeta: damping ratio of
    the contact dashpot (1 = no bounce). v_slip: sliding speed below which the
    friction force ramps down to zero [m/s].
    """
    mu: float = 0.5
    K: float = 1.0e6
    zeta: float = 0.5
    v_slip: float = 1.0e-3
    walls: list = dc_field(default_factory=list)

    def distance(self, p):
        """Signed distance [m] from points p (n, 2) to the solid, and its unit normal."""
        d = p[:, 1].copy()
        n = np.tile([0.0, 1.0], (len(p), 1))
        for x0, x1, h in self.walls:
            deep = 1.0                                           # box continues below the ground
            c = np.array([0.5 * (x0 + x1), 0.5 * (h - deep)])
            b = np.array([0.5 * (x1 - x0), 0.5 * (h + deep)])
            rel = p - c
            a = np.abs(rel) - b
            out = np.maximum(a, 0.0)
            dist_out = np.hypot(out[:, 0], out[:, 1])
            inside = dist_out == 0.0
            axis = np.argmax(a, axis=1)
            d_box = np.where(inside, a[np.arange(len(p)), axis], dist_out)
            n_box = np.zeros_like(p)
            n_box[inside, axis[inside]] = 1.0
            n_box[~inside] = out[~inside] / dist_out[~inside, None]
            n_box *= np.where(rel >= 0, 1.0, -1.0)
            closer = d_box < d
            d = np.where(closer, d_box, d)
            n[closer] = n_box[closer]
        return d, n


@dataclass
class Motion:
    t: np.ndarray            # (n,) recorded times [s]
    q: np.ndarray            # (n, N+2)
    v: np.ndarray            # (n, N+2)
    kinetic: np.ndarray      # (n,) [J]
    potential: np.ndarray    # (n,) elastic + magnetic + gravity + contact penalty [J]
    centroid: np.ndarray     # (n, 2) centre of mass [m]
    max_penetration: float   # deepest contact penetration seen [m]
    min_self_distance: float = np.inf   # closest approach of a node to a non-neighbouring link [m]
    sheet: object = None

    def nodes(self, i):
        return node_positions(self.sheet, self.q[i, 0], self.q[i, 1], self.q[i, 2:])


def self_crossings(nodes):
    """Number of pairs of non-neighbouring links of the polyline `nodes` (n, 2) that cross."""
    a, b = nodes[:-1], nodes[1:]

    def side(p, q, r):   # which side of the line p -> q the point r is on
        return np.sign((q[:, None, 0] - p[:, None, 0]) * (r[None, :, 1] - p[:, None, 1])
                       - (q[:, None, 1] - p[:, None, 1]) * (r[None, :, 0] - p[:, None, 0]))

    cross = (side(a, b, a) * side(a, b, b) < 0) & (side(a, b, a).T * side(a, b, b).T < 0)
    i, j = np.nonzero(cross)
    return int(np.count_nonzero(j > i + 1))


def _weights(N):
    """W_mid[i, k]: share of link k's vector in midpoint i; W_node[j, k]: in node j."""
    idx = np.arange(N)
    w_mid = (idx[None, :] < idx[:, None]) * 1.0 + 0.5 * np.eye(N)
    w_node = (idx[None, :] < np.arange(N + 1)[:, None]) * 1.0
    return w_mid, w_node


def _jacobians(sheet, theta, w):
    """Jx, Jy with (points)' = J q' for the point set described by weights w."""
    n_pts = w.shape[0]
    Jx = np.zeros((n_pts, sheet.N + 2))
    Jy = np.zeros((n_pts, sheet.N + 2))
    Jx[:, 0] = 1.0
    Jy[:, 1] = 1.0
    Jx[:, 2:] = -sheet.ds * w * np.sin(theta)
    Jy[:, 2:] = sheet.ds * w * np.cos(theta)
    return Jx, Jy


def mass_matrix(sheet, theta):
    w_mid, _ = _weights(sheet.N)
    Jx, Jy = _jacobians(sheet, theta, w_mid)
    m = sheet.rho * sheet.A * sheet.ds
    M = m * (Jx.T @ Jx + Jy.T @ Jy)
    M[np.arange(2, sheet.N + 2), np.arange(2, sheet.N + 2)] += m * (sheet.ds**2 + sheet.t**2) / 12
    return M


def self_contact(sheet, nodes, vel, K, zeta=0.5):
    """Forces on the nodes (n, 2) that keep the sheet from passing through itself.

    Returns the forces, the penalty energy and the smallest node-to-link distance.
    """
    N, ds, t = sheet.N, sheet.ds, sheet.t
    a, b = nodes[:-1], nodes[1:]
    rel = nodes[:, None, :] - a[None, :, :]                       # node i relative to the start of link j
    along = np.clip(np.sum(rel * (b - a)[None, :, :], axis=2) / ds**2, 0.0, 1.0)
    gap = rel - along[:, :, None] * (b - a)[None, :, :]           # from the closest point on the link to the node
    dist = np.hypot(gap[:, :, 0], gap[:, :, 1])
    i, j = np.indices(dist.shape)
    far = (j < i - 2) | (j > i + 1)                               # not a neighbouring link
    closest = float(dist[far].min()) if far.any() else np.inf
    hit = far & (dist < t) & (dist > 1e-12)
    f = np.zeros_like(nodes)
    if not hit.any():
        return f, 0.0, closest
    ii, jj = i[hit], j[hit]
    s, d = along[hit], dist[hit]
    n = gap[hit] / d[:, None]
    v_rel = vel[ii] - (1 - s)[:, None] * vel[jj] - s[:, None] * vel[jj + 1]
    c = 2.0 * zeta * np.sqrt(K * ds * sheet.rho * sheet.A * ds)
    mag = np.maximum(0.0, K * ds * (t - d) - c * np.sum(v_rel * n, axis=1))
    push = mag[:, None] * n
    np.add.at(f, ii, push)
    np.add.at(f, jj, -(1 - s)[:, None] * push)
    np.add.at(f, jj + 1, -s[:, None] * push)
    return f, float(0.5 * K * ds * np.sum((t - d) ** 2)), closest


def stable_step(sheet, q0, terrain=None, safety=0.4, self_K=None):
    """Time step [s] from the highest bending and contact frequencies."""
    N = sheet.N
    k = sheet.EI / sheet.ds
    D = np.diff(np.eye(N), axis=0)
    Kq = np.zeros((N + 2, N + 2))
    Kq[2:, 2:] = k * D.T @ D
    w2 = eigh(Kq, mass_matrix(sheet, np.asarray(q0[2:], float)), eigvals_only=True)[-1]
    if terrain is not None:
        w2 = max(w2, 2.0 * terrain.K / (sheet.rho * sheet.A))    # end node: half the mass
    if self_K:
        w2 = max(w2, 4.0 * self_K / (sheet.rho * sheet.A))       # end node against a link, both move
    return safety / np.sqrt(w2)


def simulate(sheet, field_at, q0, t_end, v0=None, dt=None, terrain=None, g=9.81,
             joint_damping=1.0e-4, record_dt=1.0e-4, stop=None, self_K=1.0e6):
    """Integrate the motion from q0 (and v0) to t_end.

    field_at(t) returns the field object at time t. terrain: Terrain or None
    (free flight). stop(t, q, v), if given, ends the run early when it returns True.
    self_K: self-contact stiffness per unit length [N/m^2]; None lets the sheet
    pass through itself.
    """
    N, ds = sheet.N, sheet.ds
    q = np.array(q0, dtype=float)
    v = np.zeros(N + 2) if v0 is None else np.array(v0, dtype=float)
    if dt is None:
        dt = stable_step(sheet, q, terrain, self_K=self_K)
    steps = int(np.ceil(t_end / dt))
    dt = t_end / steps
    every = max(1, int(round(record_dt / dt)))

    m = sheet.rho * sheet.A * ds
    J_rot = m * (ds**2 + sheet.t**2) / 12
    diag = np.arange(2, N + 2)
    w_mid, w_node = _weights(N)
    D = np.diff(np.eye(N), axis=0)
    C = np.zeros((N + 2, N + 2))
    C[2:, 2:] = joint_damping * (sheet.EI / ds) * D.T @ D
    trib = np.full(N + 1, ds)
    trib[[0, -1]] = ds / 2
    radius = sheet.t / 2
    if terrain is not None:
        c_n = 2.0 * terrain.zeta * np.sqrt(terrain.K * trib * sheet.rho * sheet.A * trib)
    rec = {key: [] for key in ("t", "q", "v", "T", "U", "c")}
    worst = 0.0
    closest = np.inf

    for step in range(steps + 1):
        t = step * dt
        theta = q[2:]
        U, grad = energy_and_grad(sheet, q, field_at(t), g=g)
        Q = -grad
        Jx, Jy = _jacobians(sheet, theta, w_mid)
        M = m * (Jx.T @ Jx + Jy.T @ Jy)
        M[diag, diag] += J_rot

        nodes = node_positions(sheet, q[0], q[1], theta)
        Nx = None
        if self_K:
            Nx, Ny = _jacobians(sheet, theta, w_node)
            f_self, U_self, near = self_contact(sheet, nodes, np.column_stack([Nx @ v, Ny @ v]), self_K)
            closest = min(closest, near)
            if U_self > 0.0:
                Q += Nx.T @ f_self[:, 0] + Ny.T @ f_self[:, 1]
                U += U_self
        if terrain is not None:
            dist, normal = terrain.distance(nodes)
            pen = radius - dist
            touching = pen > 0
            if touching.any():
                if Nx is None:
                    Nx, Ny = _jacobians(sheet, theta, w_node)
                vel = np.column_stack([Nx @ v, Ny @ v])
                v_n = np.sum(vel * normal, axis=1)
                f_n = np.where(touching, np.maximum(0.0, terrain.K * trib * pen - c_n * v_n), 0.0)
                tangent = np.column_stack([normal[:, 1], -normal[:, 0]])
                v_t = np.sum(vel * tangent, axis=1)
                f_t = -np.minimum(terrain.mu * f_n * np.tanh(np.abs(v_t) / terrain.v_slip),
                                  sheet.rho * sheet.A * trib * np.abs(v_t) / dt) * np.sign(v_t)
                f = f_n[:, None] * normal + f_t[:, None] * tangent
                Q += Nx.T @ f[:, 0] + Ny.T @ f[:, 1]
                U += 0.5 * terrain.K * np.sum(trib[touching] * pen[touching] ** 2)
                worst = max(worst, float(pen.max()))

        if step % every == 0 or step == steps:
            mid_v = np.column_stack([Jx @ v, Jy @ v])
            rec["t"].append(t)
            rec["q"].append(q.copy())
            rec["v"].append(v.copy())
            rec["T"].append(0.5 * m * np.sum(mid_v**2) + 0.5 * J_rot * np.sum(v[2:] ** 2))
            rec["U"].append(U)
            rec["c"].append([q[0] + ds * np.sum(w_mid @ np.cos(theta)) / N,
                             q[1] + ds * np.sum(w_mid @ np.sin(theta)) / N])
            if stop is not None and stop(t, q, v):
                break
        if step == steps:
            break

        w2 = v[2:] ** 2
        a_x = -ds * (w_mid @ (np.cos(theta) * w2))
        a_y = -ds * (w_mid @ (np.sin(theta) * w2))
        rhs = Q - m * (Jx.T @ a_x + Jy.T @ a_y)
        v = np.linalg.solve(M + dt * C, M @ v + dt * rhs)
        q = q + dt * v

    return Motion(np.array(rec["t"]), np.array(rec["q"]), np.array(rec["v"]), np.array(rec["T"]),
                  np.array(rec["U"]), np.array(rec["c"]), worst, closest, sheet)
