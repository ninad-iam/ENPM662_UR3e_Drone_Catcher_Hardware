"""Shared UR3e helpers: joint names, forward kinematics, the CSV format and the safety checks.

Used by bag_to_csv, preview_trajectory and play_trajectory, so all three agree on everything.
Needs only NumPy (no ROS).
"""

import csv

import numpy as np

# The 6 arm joints, in the order of the CSV columns and of every trajectory point.
JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']

# UR3e: every joint can turn from -360 to +360 degrees.
LIMIT = 2 * np.pi

# UR3e DH parameters (standard DH), frame `base` -> `tool0`. Same as ur3e_curve_tracer.
D = [0.15185, 0, 0, 0.13105, 0.08535, 0.0921]        # d_i     [m]
A = [0, -0.24355, -0.2132, 0, 0, 0]                  # a_i     [m]
ALPHA = [np.pi / 2, 0, 0, np.pi / 2, -np.pi / 2, 0]  # alpha_i [rad]


def fk(q):
    """Forward kinematics: 6 joint angles -> 4x4 pose of the tool (tool0) in the `base` frame."""
    T = np.eye(4)
    for qi, d, a, al in zip(q, D, A, ALPHA):
        ct, st, ca, sa = np.cos(qi), np.sin(qi), np.cos(al), np.sin(al)
        T = T @ np.array([[ct, -st * ca, st * sa, a * ct],
                          [st, ct * ca, -ct * sa, a * st],
                          [0, sa, ca, d],
                          [0, 0, 0, 1]])
    return T


def match_joints(names):
    """Find the 6 arm joints in a list of joint names. Returns 6 indexes, or None.

    Names may carry a prefix, e.g. 'ur3e_shoulder_pan_joint' or 'arm/shoulder_pan_joint':
    a name matches if it ends with the standard name. Extra joints (a gripper) are ignored.
    """
    idx = []
    for j in JOINTS:
        hits = [i for i, n in enumerate(names) if n == j or n.endswith('_' + j) or n.endswith('/' + j)]
        if len(hits) != 1:
            return None                      # missing, or ambiguous
        idx.append(hits[0])
    return idx


# ---------------------------------------------------------------- CSV

def write_csv(file, times, q):
    """times (N,) [s], q (N, 6) [rad] -> CSV with header: time + the 6 joint names."""
    with open(file, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['time'] + JOINTS)
        for t, row in zip(times, q):
            w.writerow([f'{t:.3f}'] + [f'{a:.6f}' for a in row])


def read_csv(file):
    """CSV -> times (N,) [s] and q (N, 6) [rad]. Columns are found by name."""
    with open(file, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f'{file} has no rows')
    missing = [c for c in ['time'] + JOINTS if c not in rows[0]]
    if missing:
        raise ValueError(f'{file} is missing the column(s) {missing}')
    times = np.array([float(r['time']) for r in rows])
    q = np.array([[float(r[j]) for j in JOINTS] for r in rows])
    return times, q


# ---------------------------------------------------------------- cleaning a recording

def resample(times, q, rate):
    """Samples at uneven times -> samples every 1/rate s (linear interpolation), time from 0."""
    times, keep = np.unique(times, return_index=True)    # sorted, no duplicate times
    q = q[keep]
    t = np.arange(times[0], times[-1] + 1e-9, 1.0 / rate)
    return t - t[0], np.column_stack([np.interp(t, times, q[:, j]) for j in range(6)])


def trim(times, q, still=1e-4):
    """Cut the rows at the start and end where the robot stands still. Time restarts at 0.

    Keeps one still row before the motion (where it starts) and one after (where it stops).
    """
    moved = np.abs(np.diff(q, axis=0)).max(axis=1) > still
    if not moved.any():
        return times[:1] - times[0], q[:1]
    first, last = np.argmax(moved), len(moved) - np.argmax(moved[::-1])
    return times[first:last + 1] - times[first], q[first:last + 1]


# ---------------------------------------------------------------- safety checks

def joint_speeds(times, q):
    """Speed of every joint between rows [rad/s], shape (N-1, 6)."""
    return np.abs(np.diff(q, axis=0)) / np.diff(times)[:, None]


def check(times, q, max_speed, min_z):
    """Return a list of problems (empty = OK)."""
    problems = []
    if len(times) < 2:
        problems.append('fewer than 2 rows: nothing to play')
        return problems
    if np.any(np.diff(times) <= 0):
        problems.append('time does not increase on every row')
        return problems
    if np.any(np.abs(q) > LIMIT):
        problems.append(f'a joint angle is beyond +-{LIMIT:.2f} rad (+-360 deg)')
    v = joint_speeds(times, q)
    i, j = np.unravel_index(np.argmax(v), v.shape)
    if v[i, j] > max_speed:
        problems.append(f'{JOINTS[j]} moves at {v[i, j]:.2f} rad/s near t = {times[i]:.1f} s '
                        f'(limit {max_speed:g} rad/s). Play it at speed {max_speed / v[i, j]:.2f} '
                        f'or slower, or make your motion slower')
    z = np.array([fk(qi)[2, 3] for qi in q])
    if z.min() < min_z:
        problems.append(f'the tool goes down to z = {z.min():.3f} m at t = {times[np.argmin(z)]:.1f} s '
                        f'(limit {min_z:g} m above the robot base)')
    return problems


def summary(times, q):
    """One line describing a trajectory."""
    z = [fk(qi)[2, 3] for qi in q]
    v = joint_speeds(times, q).max() if len(q) > 1 else 0.0
    return (f'{len(q)} rows, {times[-1]:.1f} s, max joint speed {v:.2f} rad/s, '
            f'tool height {min(z):.3f} to {max(z):.3f} m')
