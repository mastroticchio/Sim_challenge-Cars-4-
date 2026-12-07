#!/usr/bin/env python3
"""
Quasi-steady-state minimum-time race line + speed profile for the SimChallenge 2026 car (Yas Marina).

Input : inner / outer track boundary CSV (row format: row0 = s, row1 = x, row2 = y, ... or just x,y rows).
Output: reference_line.csv          3 rows  x, y, v                      (controller format)
        trajectory_extended.csv     7 rows  s, x, y, psi, kappa, v, ax   (same row format)
        trajectory_table.csv        columns with header (analysis / MATLAB)
        summary.json, trajectory.png

Pipeline
  1. Centre line + left/right widths from the two boundaries (periodic smoothing spline, ray casting).
  2. Minimum-time NLP (CasADi + IPOPT) in the centre-line arc length s_c, states [n, xi, v, kappa],
     controls [dkappa/ds, F_drive, F_brake_front, F_brake_rear]. Two-axle quasi-steady model:
     aero load, longitudinal load transfer, load-sensitive identified Pacejka peak per axle,
     friction ellipse per axle, yaw-acceleration load (Iz * v^2 * |dkappa/ds| / L), engine envelope
     over the 6 gears, brake-pressure caps, drag.
  3. Path smoothed with a periodic quintic spline, resampled at 0.5 m, analytic psi / kappa / dkappa.
  4. Final speed profile by a forward-backward pass with the SAME model on the final geometry
     (guarantees the exported v is feasible for that model on the exported path).
  5. Wheel check: the 4 tyre contact patches (+ tyre half width) must stay >= wheel_clear_min inside
     the borders. Where they do not, the margin is raised locally and the NLP is solved again.

Usage
  python3 mintime_qss.py --inner inner_track_line.csv --outer outer_track_line.csv --out out_dir
  python3 mintime_qss.py --help        (all model / margin parameters)
"""
import argparse
import json
import os
import sys
import time
from dataclasses import dataclass, asdict, field

import numpy as np
from scipy import interpolate
from scipy.spatial import cKDTree

try:
    import casadi as ca
except ImportError:  # pragma: no cover
    sys.exit("CasADi missing: pip install casadi")


# =============================================================================================
#                                   PARAMETERS
# =============================================================================================
@dataclass
class Vehicle:
    # Official vehicle parameters (PoliMOVE SimChallenge26 Vehicle Parameters)
    m: float = 720.0
    lf: float = 1.760
    lr: float = 1.355
    h: float = 0.358
    tw_f: float = 1.6059
    tw_r: float = 1.5105
    CdA: float = 1.194
    ClfA: float = 2.0412
    ClrA: float = 1.7388
    rho: float = 1.225
    g: float = 9.81
    # Identified (VEHICLE_MODEL_YAS_MARINA.md / technical report v4.4)
    Iz: float = 1326.3
    Bf: float = 13.013
    Cf: float = 1.623
    df0: float = 1.770
    df1: float = -0.306
    Br: float = 11.081
    Cr: float = 1.817
    dr0: float = 1.620
    dr1: float = -0.242
    mu0_f: float = 1.80
    mu1_f: float = -0.10
    mu0_r: float = 1.66
    mu1_r: float = -0.11
    K_brake_f: float = 1.51e-4      # Nm/Pa per wheel (cold)
    K_brake_r: float = 1.38e-4
    p_brake_f_max: float = 90.0     # bar
    p_brake_r_max: float = 50.0
    Rw_f: float = 0.3103
    Rw_r: float = 0.3109
    gears: tuple = (8.6894, 6.4416, 4.9733, 4.0048, 3.3550, 2.9188)
    rpm_max_env: float = 7950.0
    delta_max: float = 0.32

    @property
    def L(self):
        return self.lf + self.lr

    @property
    def c2(self):
        return 0.5 * self.rho * self.CdA

    @property
    def Fz0f(self):
        return self.m * self.g * self.lr / self.L

    @property
    def Fz0r(self):
        return self.m * self.g * self.lf / self.L


# Full-throttle engine torque [Nm] at 2500..8000 rpm, step 250 (racing_controller.cpp, pedal = 1.0)
RPM_TAB = np.arange(2500.0, 8000.1, 250.0)
TQ_TAB = np.array([153.8, 167.4, 198.6, 245.8, 308.6, 376.9, 421.9, 448.1, 468.3, 485.5, 502.7, 520.0,
                   537.2, 532.0, 525.9, 522.6, 520.6, 518.7, 516.8, 517.1, 518.0, 518.8, 518.8])


@dataclass
class Settings:
    # --- grip usage (1.0 = identified limit). No lap-to-lap adaptation in the final controller,
    #     so these set how close to the limit laps 1-3 are driven.
    grip_lat: float = 0.92          # lateral (both axles), on the identified Pacejka peak D(Fz)
    grip_brake: float = 0.92        # longitudinal braking tyre capacity (mu0/mu1)
    grip_drive: float = 0.92        # rear traction tyre capacity (dr0/dr1, as AxDriveMax)
    rear_brake_factor: float = 0.85  # rear axle braking capacity factor (as AxBrakeTrailMax)
    brake_cap_factor: float = 1.18   # brake torque gain vs cold nominal (controller: 1.18 "warm" cap)
    drive_scale: float = 0.95        # engine force envelope scale (shift losses, ~0.2 s per shift)
    yaw_k: float = 0.65              # weight of yaw-acceleration axle load Iz v^2 |dk/ds| / L (controller: 0.65)
    v_max: float = 95.0
    v_min: float = 8.0
    kappa_max: float = 0.095         # 1/m  (L*kappa <= 0.296 rad < 0.32 rad steering limit)
    dkappa_max: float = 0.02         # 1/m^2 hard bound on dkappa/ds
    # --- geometry / track limits
    tyre_half_width: float = 0.15    # m, added to the half track for the wheel check
    wheel_clear_min: float = 0.35    # m, min distance tyre edge -> border on the planned line (tracking budget)
    cog_margin: float = 1.30         # m, initial CoG margin from each border (tw_f/2 + tyre + clearance)
    # --- discretisation / solver
    ds_opt: float = 2.5              # m, NLP step along the centre line
    ds_out: float = 0.5              # m, output step along the race line
    w_dkappa: float = 20.0           # regularisation on (dkappa/ds)^2  [s / (1/m^2)^2 / m]
    w_force: float = 1e-7            # regularisation on forces^2 (kN), avoids drive+brake overlap
    max_wheel_iters: int = 4
    ipopt_max_iter: int = 3000
    reverse: bool = False            # reverse the driving direction w.r.t. boundary point order


# =============================================================================================
#                                   VEHICLE MODEL (numpy + casadi)
# =============================================================================================
def engine_force_env(veh: Vehicle, v):
    """Max wheel force from the engine (best gear, rpm <= rpm_max_env), as AxDriveMax."""
    v = np.atleast_1d(np.asarray(v, dtype=float))
    out = np.zeros_like(v)
    for G in veh.gears:
        rpm = v * G / veh.Rw_r * 30.0 / np.pi
        T = np.interp(np.maximum(rpm, 2500.0), RPM_TAB, TQ_TAB)
        F = np.where(rpm <= veh.rpm_max_env, T * G / veh.Rw_r, 0.0)
        out = np.maximum(out, F)
    return out


def brake_caps(veh: Vehicle, st: Settings):
    cf = 2.0 * st.brake_cap_factor * veh.K_brake_f * 1e5 * veh.p_brake_f_max / veh.Rw_f
    cr = 2.0 * st.brake_cap_factor * veh.K_brake_r * 1e5 * veh.p_brake_r_max / veh.Rw_r
    return cf, cr


def axle_loads(veh, v, ax, lib=np):
    qf = 0.5 * veh.rho * veh.ClfA
    qr = 0.5 * veh.rho * veh.ClrA
    dF = veh.m * ax * veh.h / veh.L
    Fzf = veh.Fz0f + qf * v ** 2 - dF
    Fzr = veh.Fz0r + qr * v ** 2 + dF
    if lib is np:
        return np.maximum(Fzf, 400.0), np.maximum(Fzr, 400.0)
    return ca.fmax(Fzf, 400.0), ca.fmax(Fzr, 400.0)


def lat_peak(veh, Fzf, Fzr, lib=np):
    mx = np.maximum if lib is np else ca.fmax
    Df = Fzf * mx(veh.df0 + veh.df1 * (Fzf - veh.Fz0f) / veh.Fz0f, 0.70)
    Dr = Fzr * mx(veh.dr0 + veh.dr1 * (Fzr - veh.Fz0r) / veh.Fz0r, 0.70)
    return Df, Dr


def lon_mu(veh, Fzf, Fzr, lib=np):
    mx = np.maximum if lib is np else ca.fmax
    muf = mx(veh.mu0_f * (1.0 + veh.mu1_f * (Fzf - veh.Fz0f) / veh.Fz0f), 0.5)
    mur = mx(veh.mu0_r * (1.0 + veh.mu1_r * (Fzr - veh.Fz0r) / veh.Fz0r), 0.5)
    mur_drv = mx(veh.dr0 + veh.dr1 * (Fzr - veh.Fz0r) / veh.Fz0r, 0.70)
    return muf, mur, mur_drv


def lat_demand(veh, st, v, kap, dkap, lib=np, absolute=False):
    """Axle lateral force magnitudes: steady-state split + yaw-acceleration load on both axles.
    absolute=True: kap, dkap are already |kappa|, |dkappa/ds| (NLP auxiliary variables)."""
    if absolute:
        ak, adk = kap, dkap
    else:
        ak, adk = np.abs(kap), np.abs(dkap)
    ay = v ** 2 * ak
    yaw = st.yaw_k * veh.Iz * v ** 2 * adk / veh.L
    Fyf = veh.m * ay * veh.lr / veh.L + yaw
    Fyr = veh.m * ay * veh.lf / veh.L + yaw
    return Fyf, Fyr


# ---------------------------------------------------------------------------------------------
#                          forward-backward speed profile (numpy, same model)
# ---------------------------------------------------------------------------------------------
def v_lat_limit(veh, st, kap, dkap):
    lo = np.full_like(kap, 1.0)
    hi = np.full_like(kap, st.v_max)
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        Fzf, Fzr = axle_loads(veh, mid, 0.0)
        Df, Dr = lat_peak(veh, Fzf, Fzr)
        Fyf, Fyr = lat_demand(veh, st, mid, kap, dkap)
        ok = (Fyf <= st.grip_lat * Df) & (Fyr <= st.grip_lat * Dr)
        lo = np.where(ok, mid, lo)
        hi = np.where(ok, hi, mid)
    return lo


def a_dec_avail(veh, st, v, kap, dkap, cf, cr):
    """Max deceleration [m/s^2, >0] at speed v on curvature kap (friction ellipses + brake caps)."""
    ad = 15.0
    Fyf, Fyr = lat_demand(veh, st, v, kap, dkap)
    for _ in range(8):
        Fzf, Fzr = axle_loads(veh, v, -ad)
        Df, Dr = lat_peak(veh, Fzf, Fzr)
        muf, mur, _ = lon_mu(veh, Fzf, Fzr)
        rf = min(Fyf / (st.grip_lat * Df), 1.0)
        rr = min(Fyr / (st.grip_lat * Dr), 1.0)
        Bf = min(cf, st.grip_brake * muf * Fzf * np.sqrt(1.0 - rf * rf))
        Bv = min(cr, st.grip_brake * st.rear_brake_factor * mur * Fzr * np.sqrt(1.0 - rr * rr))
        ad = 0.5 * ad + 0.5 * (Bf + Bv + veh.c2 * v * v) / veh.m
    return ad


def a_acc_avail(veh, st, v, kap, dkap):
    """Max longitudinal acceleration [m/s^2] (engine envelope, rear friction ellipse, drag)."""
    ax = 5.0
    Fyf, Fyr = lat_demand(veh, st, v, kap, dkap)
    Feng = st.drive_scale * engine_force_env(veh, v)[0]
    for _ in range(8):
        Fzf, Fzr = axle_loads(veh, v, max(ax, 0.0))
        Df, Dr = lat_peak(veh, Fzf, Fzr)
        _, _, murd = lon_mu(veh, Fzf, Fzr)
        rr = min(Fyr / (st.grip_lat * Dr), 1.0)
        Fd = min(Feng, st.grip_drive * murd * Fzr * np.sqrt(1.0 - rr * rr))
        ax = 0.5 * ax + 0.5 * (Fd - veh.c2 * v * v) / veh.m
    return ax


def smooth_periodic(a, ds, window_m):
    w = max(1, int(round(window_m / ds)))
    if w <= 1:
        return a
    k = np.ones(w) / w
    ap = np.r_[a[-w:], a, a[:w]]
    return np.convolve(ap, k, mode='same')[w:-w]


def fb_profile(veh, st, kap, dkap, ds):
    """Closed-loop forward-backward profile. kap, dkap on uniform grid with step ds."""
    n = len(kap)
    dkap = smooth_periodic(np.abs(dkap), ds, 5.0)
    cf, cr = brake_caps(veh, st)
    v = np.minimum(v_lat_limit(veh, st, kap, dkap), st.v_max)
    for _ in range(2):                         # backward (braking), two laps for the wrap
        for i in range(n - 1, -1, -1):
            j = (i + 1) % n
            a = a_dec_avail(veh, st, v[j], kap[j], dkap[j], cf, cr)
            v[i] = min(v[i], np.sqrt(v[j] ** 2 + 2.0 * a * ds))
    for _ in range(2):                         # forward (traction)
        for i in range(n):
            j = (i + 1) % n
            a = a_acc_avail(veh, st, v[i], kap[i], dkap[i])
            v[j] = min(v[j], np.sqrt(max(v[i] ** 2 + 2.0 * a * ds, 1.0)))
    return v


def lap_time(v, ds):
    vm = 0.5 * (v + np.roll(v, -1))
    return float(np.sum(ds / vm))


# =============================================================================================
#                                   TRACK GEOMETRY
# =============================================================================================
def load_boundary(path):
    rows = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line:
                rows.append(np.array([float(t) for t in line.split(',') if t.strip() != '']))
    if len(rows) >= 3 and np.all(np.diff(rows[0]) >= 0):     # row0 = s, rows 1,2 = x,y
        x, y = rows[1], rows[2]
    else:                                                    # rows 0,1 = x,y
        x, y = rows[0], rows[1]
    xy = np.c_[x, y]
    if np.hypot(*(xy[0] - xy[-1])) < 1e-6:                   # drop duplicated closing point
        xy = xy[:-1]
    return xy


def resample_closed(xy, step):
    seg = np.hypot(*np.diff(np.r_[xy, xy[:1]], axis=0).T)
    s = np.r_[0.0, np.cumsum(seg)]
    L = s[-1]
    n = int(np.round(L / step))
    sn = np.linspace(0.0, L, n, endpoint=False)
    xc = np.r_[xy[:, 0], xy[0, 0]]
    yc = np.r_[xy[:, 1], xy[0, 1]]
    return np.c_[np.interp(sn, s, xc), np.interp(sn, s, yc)]


def periodic_spline(xy, smooth_sigma, k=5):
    """Periodic smoothing spline through closed xy. Returns tck and total length."""
    x = np.r_[xy[:, 0], xy[0, 0]]
    y = np.r_[xy[:, 1], xy[0, 1]]
    seg = np.hypot(np.diff(x), np.diff(y))
    u = np.r_[0.0, np.cumsum(seg)]
    tck, _ = interpolate.splprep([x, y], u=u, s=len(x) * smooth_sigma ** 2, per=1, k=k)
    return tck, u[-1]


def spline_eval(tck, L_par, n_out):
    """Evaluate a parametric spline at n_out points equally spaced in ARC LENGTH."""
    uu = np.linspace(0.0, L_par, 20 * n_out, endpoint=False)
    dx, dy = interpolate.splev(uu, tck, der=1)
    sp = np.sqrt(dx * dx + dy * dy)
    s_arc = np.r_[0.0, np.cumsum(0.5 * (sp[1:] + sp[:-1]) * (uu[1] - uu[0]))]
    L_arc = s_arc[-1] + sp[-1] * (uu[1] - uu[0])
    s_out = np.linspace(0.0, L_arc, n_out, endpoint=False)
    u_out = np.interp(s_out, s_arc, uu)
    x, y = interpolate.splev(u_out, tck)
    d1x, d1y = interpolate.splev(u_out, tck, der=1)
    d2x, d2y = interpolate.splev(u_out, tck, der=2)
    d3x, d3y = interpolate.splev(u_out, tck, der=3)
    sp = np.sqrt(d1x ** 2 + d1y ** 2)
    psi = np.arctan2(d1y, d1x)
    cross = d1x * d2y - d1y * d2x
    kap = cross / sp ** 3
    # dkappa/ds analytically: d/du(kap) / |r'|
    dcross = d1x * d3y - d1y * d3x
    dsp = (d1x * d2x + d1y * d2y) / sp
    dkap_du = (dcross * sp ** 3 - cross * 3 * sp ** 2 * dsp) / sp ** 6
    dkap = dkap_du / sp
    return s_out, np.c_[x, y], psi, kap, dkap, L_arc


def ray_hit(p, d, poly, tree, max_r=40.0):
    """Distance along ray p + t d (t > 0) to the closed polyline poly (first hit)."""
    idx = tree.query_ball_point(p + d * 0.5 * max_r, max_r)
    best = np.inf
    n = len(poly)
    for i in idx:
        for j in (i - 1, i):
            a = poly[j % n]
            b = poly[(j + 1) % n]
            e = b - a
            den = d[0] * (-e[1]) - d[1] * (-e[0])
            if abs(den) < 1e-12:
                continue
            r = a - p
            t = (r[0] * (-e[1]) - r[1] * (-e[0])) / den
            u = (d[0] * r[1] - d[1] * r[0]) / den
            if 0.0 <= u <= 1.0 and 1e-6 < t < best:
                best = t
    return best


class Track:
    def __init__(self, inner, outer, ds, reverse=False):
        if reverse:
            inner, outer = inner[::-1], outer[::-1]
        self.inner, self.outer = inner, outer
        # centre line from nearest pairs, smoothed
        tree_o = cKDTree(outer)
        _, j = tree_o.query(inner)
        c = 0.5 * (inner + outer[j])
        c = resample_closed(c, 1.0)
        tck, Lp = periodic_spline(c, smooth_sigma=0.25, k=5)
        n_nodes = int(np.round(Lp / ds))
        s, P, psi, kap, dkap, Larc = spline_eval(tck, Lp, n_nodes)
        self.s, self.P, self.psi, self.kap = s, P, psi, kap
        self.ds = Larc / n_nodes
        self.N = np.c_[-np.sin(psi), np.cos(psi)]          # left normal
        # which boundary is on the left?
        side = np.mean(np.sum((inner[::50] - P[cKDTree(P).query(inner[::50])[1]]) *
                              self.N[cKDTree(P).query(inner[::50])[1]], axis=1))
        left, right = (inner, outer) if side > 0 else (outer, inner)
        self.left_poly, self.right_poly = left, right
        tl, tr = cKDTree(left), cKDTree(right)
        self.w_left = np.array([ray_hit(P[i], self.N[i], left, tl) for i in range(len(P))])
        self.w_right = np.array([ray_hit(P[i], -self.N[i], right, tr) for i in range(len(P))])
        bad = ~np.isfinite(self.w_left) | ~np.isfinite(self.w_right)
        if np.any(bad):  # fall back to nearest distance
            self.w_left[bad] = tl.query(P[bad])[0]
            self.w_right[bad] = tr.query(P[bad])[0]
        # start point: centre-line node closest to the first boundary points (start/finish)
        start = 0.5 * (inner[0] + outer[cKDTree(outer).query(inner[0])[1]])
        self.start_xy = start


# =============================================================================================
#                                   MINIMUM-TIME NLP
# =============================================================================================
def build_and_solve(veh, st, trk, marg_l, marg_r, warm=None, verbose=True):
    N = len(trk.s)
    h = trk.ds
    kc = trk.kap
    cf, cr = brake_caps(veh, st)
    KS, DS, FS = 0.01, 1e-3, 1000.0            # scaling: kappa, dkappa, forces (kN)

    # engine envelope as smooth B-spline interpolant
    vg = np.linspace(0.0, 100.0, 201)
    Fe = st.drive_scale * engine_force_env(veh, vg) / FS
    feng = ca.interpolant('feng', 'bspline', [vg], Fe)

    x = ca.SX.sym('x', 4)    # n, xi, v, K(kappa/KS)
    u = ca.SX.sym('u', 6)    # D(dkappa/DS), Fd, Bf, Br [kN], A >= |K|, B >= |D|
    kcs = ca.SX.sym('kc')
    n_, xi, v, K = x[0], x[1], x[2], x[3]
    D, Fd, Bf, Br, Aab, Bab = u[0], u[1], u[2], u[3], u[4], u[5]
    kap = KS * K
    dkap = DS * D
    sf = (1.0 - n_ * kcs) / ca.cos(xi)
    ax = (FS * (Fd - Bf - Br) - veh.c2 * v ** 2) / veh.m
    f = ca.vertcat((1.0 - n_ * kcs) * ca.tan(xi),
                   kap * sf - kcs,
                   ax / v * sf,
                   dkap * sf / KS)
    dt = sf / v
    F = ca.Function('F', [x, u, kcs], [f, dt])

    Fzf, Fzr = axle_loads(veh, v, ax, lib=ca)
    Df, Dr = lat_peak(veh, Fzf, Fzr, lib=ca)
    muf, mur, murd = lon_mu(veh, Fzf, Fzr, lib=ca)
    Fyf, Fyr = lat_demand(veh, st, v, KS * Aab, DS * Bab, lib=ca, absolute=True)
    e_f = (FS * Bf / (st.grip_brake * muf * Fzf)) ** 2 + (Fyf / (st.grip_lat * Df)) ** 2
    e_r = ((FS * Fd / (st.grip_drive * murd * Fzr)) ** 2 +
           (FS * Br / (st.grip_brake * st.rear_brake_factor * mur * Fzr)) ** 2 +
           (Fyr / (st.grip_lat * Dr)) ** 2)
    g_path = ca.vertcat(e_f, e_r, Fd - feng(v), 1.0 - n_ * kcs,
                        Aab - K, Aab + K, Bab - D, Bab + D)
    G = ca.Function('G', [x, u, kcs], [g_path])

    X = ca.MX.sym('X', 4, N)
    U = ca.MX.sym('U', 6, N)
    Kc = ca.DM(kc).T
    Fm = F.map(N)
    Gm = G.map(N)
    fX, dtX = Fm(X, U, Kc)
    Xn = ca.horzcat(X[:, 1:], X[:, :1])
    fXn, dtXn = Fm(Xn, U, ca.horzcat(Kc[:, 1:], Kc[:, :1]))
    g_dyn = Xn - X - 0.5 * h * (fX + fXn)
    J = ca.sum2(0.5 * h * (dtX + dtXn))
    J += st.w_dkappa * h * ca.sumsqr(DS * U[0, :])
    J += st.w_force * ca.sumsqr(U[1:4, :])
    g_p = Gm(X, U, Kc)
    w = ca.vertcat(ca.vec(X), ca.vec(U))
    g = ca.vertcat(ca.vec(g_dyn), ca.vec(g_p))

    # bounds
    lbX = np.zeros((4, N)); ubX = np.zeros((4, N))
    lbX[0] = -trk.w_right + marg_r; ubX[0] = trk.w_left - marg_l
    if np.any(lbX[0] > ubX[0]):
        mid = 0.5 * (lbX[0] + ubX[0]); bad = lbX[0] > ubX[0]
        lbX[0, bad] = mid[bad] - 0.05; ubX[0, bad] = mid[bad] + 0.05
    lbX[1], ubX[1] = -0.6, 0.6
    lbX[2], ubX[2] = st.v_min, st.v_max
    lbX[3], ubX[3] = -st.kappa_max / KS, st.kappa_max / KS
    lbU = np.zeros((6, N)); ubU = np.zeros((6, N))
    lbU[0], ubU[0] = -st.dkappa_max / DS, st.dkappa_max / DS
    lbU[1], ubU[1] = 0.0, 20.0
    lbU[2], ubU[2] = 0.0, cf / FS
    lbU[3], ubU[3] = 0.0, cr / FS
    lbU[4], ubU[4] = 0.0, st.kappa_max / KS
    lbU[5], ubU[5] = 0.0, st.dkappa_max / DS
    lbw = np.r_[lbX.flatten('F'), lbU.flatten('F')]
    ubw = np.r_[ubX.flatten('F'), ubU.flatten('F')]
    lbg = np.r_[np.zeros(4 * N), np.tile([-np.inf, -np.inf, -np.inf, 0.15, 0, 0, 0, 0], N)]
    ubg = np.r_[np.zeros(4 * N), np.tile([1.0, 1.0, 0.0, np.inf, np.inf, np.inf, np.inf, np.inf], N)]

    # initial guess
    if warm is None:
        v0 = fb_profile(veh, st, kc, np.gradient(kc, h), h)
        ax0 = (np.roll(v0, -1) ** 2 - v0 ** 2) / (2 * h)
        F0 = veh.m * ax0 + veh.c2 * v0 ** 2
        X0 = np.vstack([np.clip(np.zeros(N), lbX[0], ubX[0]), np.zeros(N), v0, kc / KS])
        dk0 = np.gradient(kc, h)
        U0 = np.vstack([dk0 / DS, np.maximum(F0, 0) / FS,
                        0.7 * np.maximum(-F0, 0) / FS, 0.3 * np.maximum(-F0, 0) / FS,
                        np.abs(kc) / KS, np.abs(dk0) / DS])
        w0 = np.r_[X0.flatten('F'), U0.flatten('F')]
    else:
        w0 = np.clip(warm, lbw, ubw)

    nlp = {'x': w, 'f': J, 'g': g}
    opts = {'expand': True,
            'ipopt': {'max_iter': st.ipopt_max_iter, 'tol': 1e-6, 'acceptable_tol': 1e-4,
                      'mu_strategy': 'adaptive', 'print_level': 5 if verbose else 0,
                      'linear_solver': 'mumps', 'print_frequency_iter': 50},
            'print_time': False}
    solver = ca.nlpsol('solver', 'ipopt', nlp, opts)
    t0 = time.time()
    sol = solver(x0=w0, lbx=lbw, ubx=ubw, lbg=lbg, ubg=ubg)
    stats = solver.stats()
    wopt = np.array(sol['x']).flatten()
    Xo = wopt[:4 * N].reshape((4, N), order='F')
    Uo = wopt[4 * N:].reshape((6, N), order='F')
    sfo = (1.0 - Xo[0] * kc) / np.cos(Xo[1])
    dto = sfo / Xo[2]
    T_pure = float(np.sum(0.5 * h * (dto + np.roll(dto, -1))))
    res = dict(n=Xo[0], xi=Xo[1], v=Xo[2], kappa=KS * Xo[3], dkappa=DS * Uo[0],
               Fd=FS * Uo[1], Bf=FS * Uo[2], Br=FS * Uo[3], T=T_pure, J=float(sol['f']),
               status=stats['return_status'], iters=stats['iter_count'],
               time_s=time.time() - t0, w=wopt)
    return res


# =============================================================================================
#                                   POST-PROCESSING
# =============================================================================================
def wheel_clearance(veh, st, xy, psi, kap, v, left_poly, right_poly):
    """Signed clearance [m] of the 4 tyre outer edges to the borders (negative = outside)."""
    from matplotlib.path import Path
    # dense boundaries for distance queries
    lp = resample_closed(left_poly, 0.1)
    rp = resample_closed(right_poly, 0.1)
    tl, tr = cKDTree(lp), cKDTree(rp)
    # steady-state sideslip (linear bicycle, rear cornering stiffness at current load)
    Fzf, Fzr = axle_loads(veh, v, 0.0)
    _, Dr = lat_peak(veh, Fzf, Fzr)
    Calpha_r = Dr * veh.Br * veh.Cr
    beta = veh.lr * kap - veh.m * veh.lf * v ** 2 * kap / (veh.L * Calpha_r)
    hb = psi - beta                                   # body heading
    ex, ey = np.cos(hb), np.sin(hb)
    nx, ny = -ey, ex
    pts, labels = [], []
    for ax_off, half in ((veh.lf, 0.5 * veh.tw_f), (-veh.lr, 0.5 * veh.tw_r)):
        for sgn in (+1, -1):
            lat = sgn * (half + st.tyre_half_width)
            pts.append(np.c_[xy[:, 0] + ax_off * ex + lat * nx, xy[:, 1] + ax_off * ey + lat * ny])
    # inside test: inside the outer polygon and outside the inner one (area decides which is outer)
    def area(p):
        return 0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1])
    outer_poly, inner_poly = (left_poly, right_poly) if abs(area(left_poly)) > abs(area(right_poly)) \
        else (right_poly, left_poly)
    Po, Pi = Path(outer_poly), Path(inner_poly)
    clear = np.full(len(xy), np.inf)
    side = np.zeros(len(xy), dtype=int)               # +1 left border is the closest, -1 right
    for p in pts:
        dl = tl.query(p)[0]
        dr = tr.query(p)[0]
        inside = Po.contains_points(p) & ~Pi.contains_points(p)
        d = np.minimum(dl, dr) * np.where(inside, 1.0, -1.0)
        upd = d < clear
        clear = np.where(upd, d, clear)
        side = np.where(upd, np.where(dl < dr, 1, -1), side)
    return clear, side, beta


def final_geometry(trk, res, st):
    P = trk.P + res['n'][:, None] * trk.N
    tck, Lp = periodic_spline(P, smooth_sigma=0.02, k=5)
    n_out = int(np.round(Lp / st.ds_out))
    s, xy, psi, kap, dkap, Larc = spline_eval(tck, Lp, n_out)
    # rotate so that index 0 is the node closest to the start/finish point
    i0 = int(np.argmin(np.hypot(*(xy - trk.start_xy).T)))
    roll = lambda a: np.roll(a, -i0, axis=0)
    xy, psi, kap, dkap = roll(xy), roll(psi), roll(kap), roll(dkap)
    ds = Larc / n_out
    s = np.arange(n_out) * ds
    return s, xy, psi, kap, dkap, ds


def write_outputs(out, s, xy, psi, kap, v, ax, ay, clear, beta, summary, trk, veh):
    os.makedirs(out, exist_ok=True)
    fmt = lambda a: ','.join(f'{q:.6f}' for q in a)
    with open(os.path.join(out, 'reference_line.csv'), 'w') as f:
        f.write(fmt(xy[:, 0]) + '\n' + fmt(xy[:, 1]) + '\n' + fmt(v) + '\n')
    with open(os.path.join(out, 'trajectory_extended.csv'), 'w') as f:
        for row in (s, xy[:, 0], xy[:, 1], psi, kap, v, ax):
            f.write(fmt(row) + '\n')
    hdr = 's_m,x_m,y_m,psi_rad,kappa_radpm,vx_mps,ax_mps2,ay_mps2,beta_ss_rad,wheel_clear_m'
    np.savetxt(os.path.join(out, 'trajectory_table.csv'),
               np.c_[s, xy, psi, kap, v, ax, ay, beta, clear], delimiter=',', header=hdr,
               comments='', fmt='%.6f')
    with open(os.path.join(out, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=2)
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig = plt.figure(figsize=(14, 10))
        a1 = fig.add_subplot(2, 1, 1)
        for p in (trk.left_poly, trk.right_poly):
            a1.plot(*np.r_[p, p[:1]].T, 'k-', lw=0.6)
        sc = a1.scatter(xy[:, 0], xy[:, 1], c=v * 3.6, s=1.5, cmap='turbo')
        a1.plot(*trk.start_xy, 'ko')
        a1.set_aspect('equal'); fig.colorbar(sc, ax=a1, label='v [km/h]')
        a1.set_title(f"Min-time QSS race line  |  lap {summary['lap_time_s']:.2f} s")
        a2 = fig.add_subplot(4, 1, 3)
        a2.plot(s, v * 3.6); a2.set_ylabel('v [km/h]'); a2.grid(alpha=.3)
        a3 = fig.add_subplot(4, 1, 4)
        a3.plot(s, ax, label='ax'); a3.plot(s, ay, label='ay')
        a3.set_ylabel('[m/s²]'); a3.set_xlabel('s [m]'); a3.legend(); a3.grid(alpha=.3)
        fig.tight_layout(); fig.savefig(os.path.join(out, 'trajectory.png'), dpi=130)
    except Exception as e:  # plotting is optional
        print('plot skipped:', e)


# =============================================================================================
#                                   MAIN
# =============================================================================================
def main(argv=None):
    st = Settings()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--inner', required=True)
    ap.add_argument('--outer', required=True)
    ap.add_argument('--out', default='out_mintime')
    for k, val in asdict(st).items():
        if isinstance(val, bool):
            ap.add_argument('--' + k.replace('_', '-'), action='store_true', default=val)
        else:
            ap.add_argument('--' + k.replace('_', '-'), type=type(val), default=val)
    ap.add_argument('--quiet', action='store_true')
    ap.add_argument('--grip-variants', default='0.86,0.89',
                    help='extra speed profiles on the same line, grip factors applied to grip_lat/brake/drive '
                         '(written as reference_line_g<f>.csv); empty string = none')
    a = ap.parse_args(argv)
    for k in asdict(st):
        setattr(st, k, getattr(a, k))
    veh = Vehicle()

    t_start = time.time()
    inner, outer = load_boundary(a.inner), load_boundary(a.outer)
    trk = Track(inner, outer, st.ds_opt, reverse=st.reverse)
    print(f'[track] centre line {trk.s[-1] + trk.ds:.1f} m, {len(trk.s)} nodes (ds {trk.ds:.2f} m), '
          f'width {np.min(trk.w_left + trk.w_right):.2f}-{np.max(trk.w_left + trk.w_right):.2f} m')

    marg_l = np.full(len(trk.s), st.cog_margin)
    marg_r = np.full(len(trk.s), st.cog_margin)
    tree_c = cKDTree(trk.P)
    warm = None
    for it in range(st.max_wheel_iters + 1):
        res = build_and_solve(veh, st, trk, marg_l, marg_r, warm=warm, verbose=not a.quiet)
        print(f'[nlp {it}] {res["status"]}, {res["iters"]} iters, {res["time_s"]:.0f} s, '
              f'NLP lap {res["T"]:.3f} s')
        warm = res['w']
        s, xy, psi, kap, dkap, ds = final_geometry(trk, res, st)
        v = fb_profile(veh, st, kap, dkap, ds)
        clear, side, beta = wheel_clearance(veh, st, xy, psi, kap, v, trk.left_poly, trk.right_poly)
        print(f'[check {it}] FB lap {lap_time(v, ds):.3f} s, min wheel clearance {clear.min():.3f} m, '
              f'|kappa| max {np.abs(kap).max():.4f}')
        bad = clear < st.wheel_clear_min - 0.005
        if not np.any(bad):
            break
        if it == st.max_wheel_iters:
            print('[warn] wheel clearance still below target after max iterations')
            break
        # raise the margin locally (+-8 m) on the side of the violated border
        idx = tree_c.query(xy[bad])[1]
        deficit = st.wheel_clear_min - clear[bad] + 0.03
        win = int(np.ceil(8.0 / trk.ds))
        ml0, mr0 = marg_l.copy(), marg_r.copy()          # snapshot: no cascading inside one pass
        for i, d_, sd in zip(idx, deficit, side[bad]):
            js = np.arange(i - win, i + win + 1) % len(trk.s)
            if sd > 0:
                marg_l[js] = np.maximum(marg_l[js], ml0[i] + d_)
            else:
                marg_r[js] = np.maximum(marg_r[js], mr0[i] + d_)

    ax = (np.roll(v, -1) ** 2 - np.roll(v, 1) ** 2) / (4.0 * ds)   # centred
    ay = v ** 2 * kap
    T = lap_time(v, ds)
    summary = dict(
        lap_time_s=round(T, 3), nlp_lap_time_s=round(res['T'], 3), nlp_status=res['status'],
        length_m=round(float(ds * len(v)), 2), n_points=int(len(v)), ds_m=round(float(ds), 4),
        v_max_mps=round(float(v.max()), 2), v_min_mps=round(float(v.min()), 2),
        kappa_abs_max=round(float(np.abs(kap).max()), 5),
        dkappa_abs_max=round(float(np.abs(dkap).max()), 5),
        wheel_clear_min_m=round(float(clear.min()), 3),
        steer_ff_max_rad=round(float(np.abs(veh.L * kap).max()), 4),
        ax_min=round(float(ax.min()), 2), ax_max=round(float(ax.max()), 2),
        ay_abs_max=round(float(np.abs(ay).max()), 2),
        runtime_s=round(time.time() - t_start, 1),
        settings=asdict(st), vehicle={k: v_ for k, v_ in asdict(veh).items()})
    # extra speed profiles on the same line (for testing the grip level in the simulator)
    variants = {}
    for tok in [t for t in a.grip_variants.split(',') if t.strip()]:
        f_ = float(tok)
        sv = Settings(**asdict(st))
        sv.grip_lat, sv.grip_brake, sv.grip_drive = f_, f_, f_
        vv = fb_profile(veh, sv, kap, dkap, ds)
        variants[f'{f_:.2f}'] = (vv, lap_time(vv, ds))
    summary['grip_variants_lap_time_s'] = {k: round(t_, 3) for k, (_, t_) in variants.items()}
    write_outputs(a.out, s, xy, psi, kap, v, ax, ay, clear, beta, summary, trk, veh)
    fmt = lambda arr: ','.join(f'{q:.6f}' for q in arr)
    for k, (vv, _) in variants.items():
        with open(os.path.join(a.out, f'reference_line_g{k}.csv'), 'w') as fh:
            fh.write(fmt(xy[:, 0]) + '\n' + fmt(xy[:, 1]) + '\n' + fmt(vv) + '\n')
    print(json.dumps({k: summary[k] for k in summary if k not in ('settings', 'vehicle')}, indent=1))


if __name__ == '__main__':
    main()
