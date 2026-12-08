"""Helpers for tracking the actuation magnet in a side-view video and lining the
result up with the controller's serial log."""
import numpy as np


def read_serial_log(path):
    """Read the serial monitor log (time_ms, x_mm, y_mm, spin_rpm, spin_dir).

    The controller restarts its clock on reboot; only the last boot is returned.
    Returns t [s], x_mm, y_mm, rpm (signed: CW positive, CCW negative) and
    resets: the time of the last row before each "#" marker line (for example
    "# position reset to center"), where x_mm is re-zeroed.
    """
    rows, marks = [], []
    for line in open(path):
        if line.replace("\\", "").strip().startswith("#"):
            marks.append(len(rows))
        parts = line.replace("\\", "").strip().split(",")
        if len(parts) == 5 and parts[0].isdigit():
            sign = {"CW": 1.0, "CCW": -1.0}.get(parts[4].strip(), 0.0)
            rows.append((int(parts[0]) / 1e3, float(parts[1]), float(parts[2]), sign * float(parts[3])))
    rows = np.array(rows)
    restarts = np.nonzero(np.diff(rows[:, 0]) < 0)[0]
    first = restarts[-1] + 1 if len(restarts) else 0
    resets = [float(rows[k - 1, 0]) for k in marks if first < k < len(rows)]
    rows = rows[first:]
    return {"t": rows[:, 0], "x_mm": rows[:, 1], "y_mm": rows[:, 2], "rpm": rows[:, 3], "resets": resets}


def unwrap_periodic(t, angle, period):
    """Unwrap an angle known only modulo `period` into a continuous one.

    Each sample is placed on the branch closest to a constant-rate prediction
    from the previous samples, so short gaps (NaN) during a steady spin are
    bridged. NaN inputs stay NaN.
    """
    t = np.asarray(t, float)
    a = np.asarray(angle, float) % period
    out = np.full(len(a), np.nan)
    seen = []
    for i in np.nonzero(~np.isnan(a))[0]:
        if not seen:
            out[i] = a[i]
        else:
            j = seen[-1]
            rate = 0.0
            if len(seen) >= 4:
                k = seen[-4]
                rate = (out[j] - out[k]) / (t[j] - t[k])
            predicted = out[j] + rate * (t[i] - t[j])
            out[i] = a[i] + period * np.round((predicted - a[i]) / period)
        seen.append(i)
    return out


def fit_time_offset(t_a, a, t_b, b, offsets, min_overlap=200):
    """Find the offset with a(t) ~ scale * b(t + offset) + intercept.

    Scans `offsets`, fitting scale and intercept by least squares at each, and
    returns the best as a dict: offset, scale, intercept, rms (units of a).
    """
    t_a, a = np.asarray(t_a, float), np.asarray(a, float)
    best = None
    for offset in offsets:
        bi = np.interp(t_a + offset, t_b, b, left=np.nan, right=np.nan)
        m = ~np.isnan(bi) & ~np.isnan(a)
        if m.sum() < min_overlap:
            continue
        A = np.column_stack([bi[m], np.ones(m.sum())])
        sol, *_ = np.linalg.lstsq(A, a[m], rcond=None)
        rms = float(np.sqrt(np.mean((A @ sol - a[m]) ** 2)))
        if best is None or rms < best["rms"]:
            best = {"offset": float(offset), "scale": float(sol[0]), "intercept": float(sol[1]), "rms": rms}
    return best
