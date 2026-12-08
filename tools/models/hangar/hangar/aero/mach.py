"""Compressibility: how the coefficients change with Mach number.

The tables are built for incompressible flow. A fighter flies from Mach 0.2
to 2, and its aerodynamics change a lot in between. This module works out
factors and increments on the low-speed tables, per Mach number:

- subsonic (to Mach 0.9): the model itself, its lattice under the
  Prandtl-Glauert transformation - lift slopes grow roughly as
  1/sqrt(1 - M^2) (less on a low aspect ratio), the neutral point moves;
- supersonic (from Mach 1.2): linear theory per lifting surface - Ackeret's
  4/sqrt(M^2 - 1) with the loss in the tips' Mach cones where the leading
  edge is supersonic, Stewart's delta-wing slope 2 pi cot(sweep)/E(k) where
  it is subsonic - each surface's lift acting at its area centroid (Ackeret:
  mid-chord), a trailing-edge flap as effective as its chord fraction (not
  Glauert's more); taken relative to the same estimate at Mach 0.9 - each
  surface's lift where the model's lattice puts it there - and applied to
  the model's own values there, so the two ends meet;
- transonic: faired between them;
- drag: skin friction falling with Mach (Raymer 12.27), the wave drag of the
  area distribution - Sears-Haack's D/q = 9 pi A_max^2 / (2 l^2) times
  Raymer's empirical E_WD (Raymer 12.46), from Korn's drag-divergence Mach
  number (Raymer 12.5.10; its airfoil technology factor 0.87 for
  conventional sections, 0.95 for supercritical ones - the calibration's
  korn_kappa for a subsonic jet) - and the loss of leading-edge suction once
  the leading edge is supersonic (induced drag CL^2 / CL_alpha).

The result, over Mach: K_L multiplies lift (and the damping), K_Y the
lateral coefficients, K_<channel> each channel's control power; dCm_dCL is
the pitching moment per unit of lift from the neutral point's move; dCD0 the
zero-lift drag's change; dK the change of the induced-drag factor.
"""
import math

import numpy as np

from .section import flap_tau

MACH_SUB = (0.0, 0.3, 0.5, 0.6, 0.7, 0.8, 0.85, 0.9)
MACH_SUP = (1.2, 1.4, 1.6, 1.8, 2.0, 2.3, 2.6, 3.0, 4.0, 5.0)
KORN_KAPPA = 0.87   # conventional (not supercritical) sections
KORN_SUPERCRITICAL = 0.95   # supercritical ones (Raymer 12.5.10)
E_WD = 2.0          # Raymer: 1.2 for a smooth Sears-Haack-like area distribution, 2-3 for poor ones


def korn_kappa(aircraft):
    """Korn's airfoil technology factor kappa_A in the drag-divergence Mach
    number (Raymer 12.5.10): the calibration's fit for a subsonic jet
    (calibration.toml korn_kappa), else the design's [analysis] korn_kappa,
    else conventional sections' 0.87."""
    cal = getattr(aircraft, "calibration", None) or {}
    return float(cal.get("korn_kappa", aircraft.spec.get("analysis", {}).get("korn_kappa", KORN_KAPPA)))


def drag_rise_mach(aircraft, kappa=None):
    """The wing's drag-divergence and critical Mach numbers, (M_dd, M_cr):
    Korn's relation at a lift coefficient of 0.2 (Raymer 12.5.10), the
    critical Mach number 0.108 below it, (0.1/80)^(1/3); kappa the airfoil
    technology factor (the design's, korn_kappa(), by default)."""
    w = aircraft.wing
    t = w.thickness_ratio
    lam = math.radians(w.sweep_deg(0.25))
    k = korn_kappa(aircraft) if kappa is None else kappa
    m_dd = k / math.cos(lam) - t / math.cos(lam) ** 2 - 0.2 / (10 * math.cos(lam) ** 3)
    return m_dd, m_dd - (0.1 / 80.0) ** (1.0 / 3.0)


def ellipe(k):
    """Complete elliptic integral of the second kind E(k) (modulus k)."""
    x, w = np.polynomial.legendre.leggauss(32)
    th = 0.25 * math.pi * (x + 1.0)
    return float(0.25 * math.pi * np.sum(w * np.sqrt(1.0 - (k * np.sin(th)) ** 2)))


def _surface_numbers(surf):
    """Aspect ratio (a fin's doubled by its reflection in the body, as
    DATCOM's end-plate effect roughly does), leading-edge and half-chord
    sweep, quarter-chord MAC point and area centroid (x) of a surface."""
    a, b = surf.sections[0], surf.sections[-1]
    ar = surf.aspect_ratio * (1.55 if surf.kind in ("fin", "vtail") and not surf.mirror else 1.0)
    le = math.radians(surf.sweep_deg(0.0))
    half = math.radians(surf.sweep_deg(0.5))
    mac, mac_le = surf.mac
    area = surf.area / (2 if surf.mirror else 1)
    xc = surf._integrate(lambda e: (surf.station(e)[0][0] + 0.5 * surf.station(e)[1]) * surf.station(e)[1]) / area
    del a, b
    return {"ar": ar, "sweep_le": le, "sweep_half": half, "x_quarter": float(mac_le[0] + 0.25 * mac),
            "x_centroid": float(xc), "area": surf.area}


def lift_slope(num, mach):
    """Lift slope (per rad, on the surface's own area) by linear theory:
    DATCOM's subsonic formula below Mach 1, Ackeret/Stewart above."""
    ar, le, half = num["ar"], num["sweep_le"], num["sweep_half"]
    if mach < 1.0:
        b = math.sqrt(1.0 - mach * mach)
        return 2 * math.pi * ar / (2 + math.sqrt(4 + (ar * b / 0.95) ** 2 * (1 + math.tan(half) ** 2 / (b * b))))
    b = math.sqrt(mach * mach - 1.0)
    m = b / max(math.tan(le), 1e-6)         # beta cot(sweep): the leading edge supersonic at m >= 1
    if m >= 1.0:
        # Supersonic leading edge: Ackeret/Bonney finite-span formula holds for
        # beta*AR >= 1; below beta*AR = 1 the tip Mach cones overlap across the
        # whole span and linear supersonic/slender-wing theory bounds C_L_alpha
        # at 2*AR (continuous at beta*AR = 1), preventing unphysical lift blow-up
        # on very low-aspect-ratio missile strakes.
        return 4.0 / b * (1.0 - 1.0 / (2.0 * ar * b)) if ar * b >= 1.0 else 2.0 * ar
    # a subsonic leading edge: Stewart's delta of the same sweep, scaled to the
    # surface's aspect ratio (that delta's is 4 cot(sweep))
    return 2 * math.pi / math.tan(le) / ellipe(math.sqrt(1.0 - m * m)) * min(1.0, ar * math.tan(le) / 4.0)


def _combine(nums, mach, downwash):
    """The aircraft's lift slope (per rad, on the reference area) and its
    neutral point's x from its horizontal surfaces by linear theory: each
    surface's lift at its area centroid supersonic, and subsonic where the
    model's lattice puts it (x_lattice; else the quarter chord of its MAC)."""
    cla = xs = 0.0
    for n, eps in zip(nums, downwash):
        a = lift_slope(n, mach) * n["share"] * (1.0 - eps)
        x = n.get("x_lattice", n["x_quarter"]) if mach < 1.0 else n["x_centroid"]
        cla += a
        xs += a * x
    return cla, xs / cla


def lattice_centres(model, alpha_deg=2.0):
    """Where each lifting surface's lift from angle of attack acts in a
    model's lattice, x in the design frame: the centroid of its panels'
    loading in an upward flow. At Mach 0.9 it is well behind a low aspect
    ratio surface's quarter chord already (its Prandtl-Glauert image is more
    slender), so the supersonic move is taken from there."""
    L, V = model.lat, model.vlm
    V.select(math.radians(alpha_deg))
    f = V.g_v[:, 2] * np.hypot(*(L.pb - L.pa)[:, 1:].T)
    x = 0.5 * (L.pa[:, 0] + L.pb[:, 0])
    out = {}
    for si, s in enumerate(L.surfaces):
        k = L.panel_surface == si
        if abs(f[k].sum()) > 1e-9:
            out[id(s)] = float((f[k] * x[k]).sum() / f[k].sum())
    return out


def _fair(xs, ys, x):
    """Monotone cubic (Fritsch-Carlson) through the points, at x."""
    xs, ys = np.asarray(xs, float), np.asarray(ys, float)
    d = np.diff(ys) / np.diff(xs)
    m = np.concatenate([[d[0]], 0.5 * (d[1:] + d[:-1]), [d[-1]]])
    for i in range(len(d)):
        if d[i] == 0.0:
            m[i] = m[i + 1] = 0.0
        else:
            a, b = m[i] / d[i], m[i + 1] / d[i]
            s = a * a + b * b
            if s > 9.0:
                t = 3.0 / math.sqrt(s)
                m[i], m[i + 1] = t * a * d[i], t * b * d[i]
    x = np.clip(np.asarray(x, float), xs[0], xs[-1])
    i = np.clip(np.searchsorted(xs, x) - 1, 0, len(xs) - 2)
    h = xs[i + 1] - xs[i]
    t = (x - xs[i]) / h
    return ((2 * t**3 - 3 * t**2 + 1) * ys[i] + (t**3 - 2 * t**2 + t) * h * m[i]
            + (-2 * t**3 + 3 * t**2) * ys[i + 1] + (t**3 - t**2) * h * m[i + 1])


def linear_numbers(model, alpha_deg=2.0):
    """The derivatives the Mach factors follow, from a model at its Mach
    number: CL_alpha, Cm_alpha, the sideslip derivatives and each channel's
    control power (per rad)."""
    a, h, hb = math.radians(alpha_deg), math.radians(1.0), math.radians(2.0)
    up, dn = model.evaluate(a + h), model.evaluate(a - h)
    out = {"CLa": (up["CL"] - dn["CL"]) / (2 * h), "Cma": (up["Cm"] - dn["Cm"]) / (2 * h)}
    bp, bm = model.evaluate(a, hb), model.evaluate(a, -hb)
    for k in ("CY", "Cl", "Cn"):
        out[k + "b"] = (bp[k] - bm[k]) / (2 * hb)
    main = {"elevator": "Cm", "aileron": "Cl", "rudder": "Cn", "flap": "CL"}
    for ch in model.aircraft.channels():
        cp = model.evaluate(a, controls={ch: hb})
        cm = model.evaluate(a, controls={ch: -hb})
        out["ctl_" + ch] = (cp[main[ch]] - cm[main[ch]]) / (2 * hb)
    return out


def mach_effects(aircraft, build_model, base, progress=None):
    """The Mach factors and increments (see the module's notes), over the
    Mach numbers the aircraft reaches. build_model(mach) makes an AeroModel
    at a Mach number; base: the low-speed tables (for the zero-lift and
    induced drag)."""
    a = aircraft
    top = float(a.spec.get("analysis", {}).get("max_mach", 0.9 if not any(e.type == "turbofan" for e in a.engines) else 2.6))
    if not a.surfaces:
        grid = np.array(sorted(set([0., top] + [m for m in MACH_SUB + MACH_SUP if m <= top])))
        cd0 = build_model(0.).evaluate(0.)['CD']
        return dict(mach=grid, K_L=np.ones_like(grid), K_Y=np.ones_like(grid),
                    dCm_dCL=np.zeros_like(grid), dK=np.zeros_like(grid),induced_factor=np.ones_like(grid),
                    dCD0=np.array([build_model(float(m)).evaluate(0.)['CD']-cd0 for m in grid]))
    sub = sorted(set([m for m in MACH_SUB if m <= top + 1e-9] + [min(top, 0.9)]))
    # subsonic: the model at each Mach number
    lin = {}
    centres = {}
    for m in sub:
        model = build_model(m)
        lin[m] = linear_numbers(model)
        if m == 0.9:
            centres = lattice_centres(model)
        if progress:
            progress("mach %.2f" % m, len(lin), len(sub))
    ref = lin[0.0]
    x_ref, c = float(a.aero_point[0]), a.c
    x_np = {m: x_ref - v["Cma"] / v["CLa"] * c for m, v in lin.items()}
    channels = a.channels()
    rows = {m: {"K_L": v["CLa"] / ref["CLa"], "K_Y": v["CYb"] / ref["CYb"] if abs(ref["CYb"]) > 1e-6 else 1.0,
                "x_np": x_np[m], **{"K_" + ch: v["ctl_" + ch] / ref["ctl_" + ch] if abs(ref["ctl_" + ch]) > 1e-9 else 1.0
                                   for ch in channels}}
            for m, v in lin.items()}
    mach = list(sub)
    # supersonic: linear theory, relative to the same estimate at Mach 0.9
    if top > 0.9 and 0.9 in rows:
        def horizontal_share(s):
            span = s.sections[-1].le[1:] - s.sections[0].le[1:]
            return float(span[0] ** 2 / np.dot(span, span))
        horiz = [s for s in a.surfaces if horizontal_share(s) > 1.e-12]
        nums = [dict(_surface_numbers(s), share=s.area * horizontal_share(s) / a.S) for s in horiz]
        for n, s in zip(nums, horiz):
            if id(s) in centres:
                n["x_lattice"] = centres[id(s)]
        eps0 = [_tail_downwash(a, s) for s in horiz]
        wing = next((i for i, s in enumerate(horiz) if s is a.wing),
                    max(range(len(horiz)), key=lambda i: nums[i]['share']))
        fins = [_surface_numbers(s) for s in a.surfaces if s.kind in ("fin", "vtail")]
        cla9, xnp9 = _combine(nums, 0.9, eps0)
        w9 = lift_slope(nums[wing], 0.9)
        fin9 = lift_slope(fins[0], 0.9) if fins else 1.0
        # Retain an engineering anchor beyond a transonic-only domain, and
        # evaluate the authored endpoint even when it is not a stock knot.
        sup = sorted(set([x for x in MACH_SUP if x <= top + 1e-9] + [max(top, 1.2)]))
        for m in sup:
            # the downwash behind the wing falls with the wing's lift slope
            eps = [e * lift_slope(nums[wing], m) / w9 for e in eps0]
            cla, xnp = _combine(nums, m, eps)
            row = {"K_L": rows[0.9]["K_L"] * cla / cla9, "x_np": rows[0.9]["x_np"] + (xnp - xnp9),
                   "K_Y": rows[0.9]["K_Y"] * (lift_slope(fins[0], m) / fin9 if fins else 1.0)}
            for ch in channels:
                surfs = [(s, cc) for s, cc in a.controls() if ch in cc.channels]
                s, cc = surfs[0]
                n = _surface_numbers(s)
                k = lift_slope(n, m) / lift_slope(n, 0.9)
                if not cc.all_moving:
                    cf = 0.5 * (cc.cf0 + cc.cf1)
                    k *= cf / flap_tau(cf)     # Ackeret: a flap's lift is its chord fraction of the whole
                row["K_" + ch] = rows[0.9]["K_" + ch] * k
            rows[m] = row
            mach.append(m)
        # transonic: fair through, with the values held flat at 0.9 and 1.2
        for m in (0.95, 1.0, 1.05, 1.1):
            rows[m] = None
        mach = sorted(set(mach) | {0.95, 1.0, 1.05, 1.1})
    known = [m for m in mach if rows[m] is not None]
    keys = [k for k in rows[0.0]]
    table = {"mach": np.array(mach)}
    for k in keys:
        table[k] = np.array([_fair(known, [rows[m][k] for m in known], m) for m in mach])
    # pitching moment per unit lift from the neutral point's move: at Mach M,
    # Cm = Cm0 + CL (x_ref - x_np(M))/c with CL = K_L CL_base, where the base
    # has CL_base (x_ref - x_np(0))/c: the increment per unit CL_base
    table["dCm_dCL"] = (table["K_L"] * (x_ref - table["x_np"]) - (x_ref - x_np[0.0])) / c
    table.update(_drag(a, base, table))
    return table


def _tail_downwash(aircraft, surf):
    """The downwash gradient at a surface from the wing ahead of it (DATCOM's
    2 CL_alpha,w / (pi A) at the tail, halved with the distance): 0 for the
    wing itself, a strake or a canard. The geometry's normalization fallback
    `wing` may be an arbitrary fin on a wingless airframe; it cannot define
    a physical wing wake. Those surfaces retain the coupled VLM interaction
    already present in their base tables, without a second aircraft-tail
    correction. A surface ahead of or abreast of a real wing is not its tail.
    """
    w = aircraft.wing
    if w is None or w.kind != "wing" or surf is w or surf.kind in ("strake", "canard"):
        return 0.0
    num = _surface_numbers(w)
    cla = lift_slope(num, 0.0)
    arm = _surface_numbers(surf)["x_quarter"] - num["x_quarter"]
    if arm <= 0.0:
        return 0.0
    return float(2.0 * cla / (math.pi * w.aspect_ratio) * (1.0 - 0.25 * min(arm / (0.5 * w.span), 1.0)))


def _missile_zero_lift_drag(a, cd0, mach):
    """First-principles supersonic/transonic zero-lift drag for rocket/ramjet
    missiles (Fleeman 'Tactical Missile Design' Ch. 3, Hoerner 'Fluid-Dynamic
    Drag', USAF Missile DATCOM, NASA TP-1078), derived purely from authored
    body and cruciform-surface geometry without per-missile tuning:
      1. Turbulent skin friction with compressibility decay.
      2. Truncated aft base pressure suction (power-off coasting).
      3. Forebody nose wave drag (tangent ogive radome or hemispherical IR
         seeker dome + conical shroud).
      4. Body diameter step wave drag and external ramjet intake cowl drag.
      5. Individual cruciform fin/wing/canard supersonic thickness wave drag
         (Ackeret biconvex with subsonic-LE relief, transonic peak, fin-body
         junction interference and leading-edge bluntness).
    Returns dCD0(M) = CD0_total(M) - cd0 relative to the low-speed VLM base."""
    s_ref = a.S
    body = next((b for b in a.bodies if b.kind == "fuselage"), None)
    if body is None or s_ref <= 0.0:
        return 0.85 * cd0 * ((1.0 + 0.144 * mach ** 2) ** -0.65 - 1.0)

    d_max = float(max(body.w))
    d_base = float(body.w[-1])
    base_area_ratio = (0.25 * math.pi * d_base * d_base) / s_ref

    # First full-cylinder station behind the nose (handles stepped bodies such
    # as R-27ER/ET where the forward section diameter is narrower than D_max).
    front_d = d_max
    x_cyl = float(body.x[-1])
    for idx in range(1, len(body.w)):
        wi = float(body.w[idx])
        if wi <= 0.5 * d_max:
            continue
        next_same = (idx + 1 < len(body.w) and abs(float(body.w[idx + 1]) - wi) <= 1e-3 * d_max)
        if next_same or wi >= 0.99 * d_max:
            front_d = wi
            x_cyl = float(body.x[idx])
            break
    front_area_ratio = (0.25 * math.pi * front_d * front_d) / s_ref

    dome_body = next((b for b in a.bodies if b.kind == "pod" and "dome" in b.name.lower()), None)
    if dome_body is not None:
        d_dome = float(max(dome_body.w))
        dome_area_ratio = (0.25 * math.pi * d_dome * d_dome) / s_ref
        l_cone = max(0.05 * front_d, x_cyl - 0.5 * d_dome)
        theta_cone_deg = math.degrees(math.atan2(max(0.0, 0.5 * (front_d - d_dome)), l_cone))
        annulus_ratio = max(0.0, front_area_ratio - dome_area_ratio)
        theta_ogive = 0.0
    else:
        dome_area_ratio = 0.0
        theta_cone_deg = 0.0
        annulus_ratio = 0.0
        l_nose = max(0.5 * front_d, x_cyl - float(body.x[0]))
        theta_ogive = math.atan(0.5 / (l_nose / max(front_d, 1e-6)))

    # Fuselage diameter step (e.g. wider booster/sustainer motor section)
    step_area_ratio = 0.0
    step_angle = 0.0
    for idx in range(1, len(body.w) - 1):
        if float(body.w[idx]) > float(body.w[idx - 1]) + 0.005 and float(body.x[idx - 1]) > 0.25 * body.length:
            d0, d1 = float(body.w[idx - 1]), float(body.w[idx])
            dx = max(0.01, float(body.x[idx] - body.x[idx - 1]))
            step_area_ratio += (0.25 * math.pi * (d1 * d1 - d0 * d0)) / s_ref
            step_angle = max(step_angle, math.atan2(0.5 * (d1 - d0), dx))

    # External ramjet intake cowls
    intake_area_ratio = 0.0
    for b in a.bodies:
        if b.kind == "intake":
            intake_area_ratio += len(b.copies()) * float(max(b.area_at(x) for x in b.x)) / s_ref

    fin_items = [(float(s.area), float(s.thickness_ratio), math.radians(s.sweep_deg(0.0))) for s in a.surfaces]

    cd_total = np.zeros_like(mach, dtype=float)
    for idx, mv in enumerate(mach):
        m = float(mv)
        # 1. Turbulent skin friction compressibility decay
        cd_fric = cd0 * (0.05 + 0.95 * (1.0 + 0.144 * m * m) ** -0.65)

        # 2. Power-off truncated aft base pressure drag (Fleeman eq. 3.16)
        cd_base = ((0.12 + 0.13 * m * m) if m <= 1.0 else (0.25 / m)) * base_area_ratio

        # 3. Forebody nose wave / blunt-dome pressure drag
        if dome_body is not None:
            if m <= 0.6:
                cd_hemi = 0.30
            elif m < 1.2:
                t = (m - 0.6) / 0.6
                cd_hemi = 0.30 + (0.92 - 0.30) * t * t * (3.0 - 2.0 * t)
            else:
                cd_hemi = 0.92
            cd_dome = cd_hemi * dome_area_ratio
            if m <= 0.80 or annulus_ratio <= 0.0:
                cd_cone = 0.0
            elif m < 1.15:
                t = (m - 0.80) / 0.35
                peak = (0.083 + 0.096 / (1.15 * 1.15)) * (theta_cone_deg / 10.0) ** 1.69
                cd_cone = peak * t * t * (3.0 - 2.0 * t) * annulus_ratio
            else:
                cd_cone = (0.083 + 0.096 / (m * m)) * (theta_cone_deg / 10.0) ** 1.69 * annulus_ratio
            cd_nose = cd_dome + cd_cone
        else:
            if m <= 0.85:
                cd_nose = 0.0
            elif m < 1.15:
                t = (m - 0.85) / 0.30
                peak = 0.85 * (1.586 + 1.834 / (1.15 * 1.15)) * (theta_ogive ** 1.69)
                cd_nose = peak * t * t * (3.0 - 2.0 * t) * front_area_ratio
            else:
                cd_nose = 0.85 * (1.586 + 1.834 / (m * m)) * (theta_ogive ** 1.69) * front_area_ratio

        # 4. Step wave drag & ramjet intake cowl external drag
        cd_extra = 0.0
        if step_area_ratio > 0.0 and m > 0.85:
            t_s = min(1.0, (m - 0.85) / 0.30)
            m_eff = max(m, 1.15)
            cd_extra += t_s * t_s * (3.0 - 2.0 * t_s) * (1.586 + 1.834 / (m_eff * m_eff)) * (step_angle ** 1.69) * step_area_ratio
        if intake_area_ratio > 0.0:
            cd_extra += (0.12 if m <= 0.85 else (0.12 + 0.25 / max(m, 1.1))) * intake_area_ratio

        # 5. Cruciform fin/wing/canard supersonic thickness wave drag + LE bluntness
        cd_fins = 0.0
        for s_area, tc, le_rad in fin_items:
            if m <= 0.82:
                continue
            cos_le = max(0.25, math.cos(le_rad))
            if m < 1.15:
                t_f = (m - 0.82) / 0.33
                c_w = t_f * t_f * (3.0 - 2.0 * t_f) * (16.0 / 3.0) * (tc * tc) / 0.57 * (0.65 + 0.35 * cos_le)
            else:
                beta = math.sqrt(m * m - 1.0)
                tan_le = math.tan(le_rad)
                le_factor = 1.0 if beta >= tan_le else (0.55 + 0.45 * beta / max(tan_le, 1e-6))
                c_w = (16.0 / 3.0) * (tc * tc) / max(beta, 0.57) * le_factor
            c_w = 1.20 * c_w + (0.0025 * cos_le * cos_le if m >= 1.0 else 0.0)
            cd_fins += c_w * (s_area / s_ref)

        cd_total[idx] = cd_fric + cd_base + cd_nose + cd_extra + cd_fins

    return cd_total - cd0


def _drag(a, base, table):
    """dCD0 (friction and wave drag) and dK (the induced-drag factor's
    change) over Mach."""
    mach = table["mach"]
    al = base["alpha"]
    j0 = int(np.argmin(np.abs(base["beta"])))
    k = (al >= -2.0) & (al <= 8.0)
    CL, CD = base["base"]["CL"][k, j0], base["base"]["CD"][k, j0]
    K0, CD0 = np.polyfit(CL ** 2, CD, 1)
    # a polar that is no parabola there has no fit worth the name: a wing set
    # at a large incidence on its fuselage (the B-52's 8 deg) puts the body's
    # crossflow drag at the low angles and the wing's sections past their
    # drag bucket at the high ones, and the fit's CD0 comes out negative, its
    # K0 eight times the wing's induced drag - which the Mach correction below
    # would then add at cruise. The wing's own induced-drag factor instead
    # (Oswald's e 0.85), the zero-lift drag the polar's least. Every fighter's
    # fit is 1.1-1.5 times that factor, the light aircraft's too.
    k_wing = 1.0 / (math.pi * a.b ** 2 / a.S * 0.85)
    if CD0 <= 0.0 or not 0.5 * k_wing < K0 < 2.5 * k_wing:
        K0, CD0 = k_wing, float(np.min(CD))
    # wave drag geometry descriptors (kept for all airframes)
    area, length = area_distribution(a)
    amax = float(area.max())
    ewd = float(getattr(a, "calibration", {}).get("wave_drag_efficiency",
                                                     a.spec.get("analysis", {}).get("wave_drag_efficiency", E_WD)))
    le = a.wing.sweep_deg(0.0)
    sh = 4.5 * math.pi * (amax / length) ** 2 / a.S
    kappa = korn_kappa(a)
    m_dd, m_cr = drag_rise_mach(a, kappa)

    is_rocket_missile = (a.category == "missile" and not any(e.type == "turbofan" for e in a.engines))
    if is_rocket_missile:
        dcd0 = _missile_zero_lift_drag(a, CD0, mach)
    else:
        # friction falls with Mach (most of the zero-lift drag is friction)
        friction = 0.85 * CD0 * ((1.0 + 0.144 * mach ** 2) ** -0.65 - 1.0)
        # wave drag: Sears-Haack from the area distribution, Raymer's E_WD
        def wave(m):
            if m >= 1.2:
                return ewd * (1.0 - 0.2 * (m - 1.2) ** 0.57 * (1.0 - math.pi * le ** 0.77 / 100.0)) * sh
            peak = ewd * sh
            if m <= m_cr:
                return 0.0
            pts_m = [m_cr, m_dd, 1.05, 1.2]
            pts_v = [0.0, 0.002, peak, peak]
            return float(_fair(pts_m, pts_v, m))
        dcd0 = friction + np.array([wave(float(m)) for m in mach])
        # a flat pod - a rotodome, a radar's slab - is a thick section of its own:
        # its drag diverges well before the wing's
        for b in flat_bodies(a):
            dcd0 = dcd0 + np.array([flat_body_rise(b, float(m)) for m in mach]) * b["planform_m2"] / a.S
    # induced drag: the base carries K0 CL_base^2; at Mach M, with the lift K_L
    # times the base's, the suction the leading edge keeps goes as it turns
    # supersonic (M cos(sweep) = 1): K(M) from K0 to 1/CL_alpha(M)
    le_r = math.radians(le)
    cla = table["K_L"] * base_cla(base)
    lost = np.clip((mach - 1.0) / max(1.0 / math.cos(le_r) - 1.0, 0.05), 0.0, 1.0)
    lost = lost * lost * (3.0 - 2.0 * lost)
    K = (1.0 - lost) * K0 + lost / cla
    dK = K - K0 / table["K_L"] ** 2
    return {"dCD0": dcd0, "dK": dK, 'induced_factor':K*table['K_L']**2/K0,
            "K0": float(K0), "CD0": float(CD0), "M_dd": float(m_dd), "M_cr": float(m_cr),
            "A_max_m2": amax, "length_m": float(length), "E_WD": ewd, "korn_kappa": kappa}


def ellipsoid_factor(a, b, c):
    """The demagnetizing factor n of an ellipsoid of semi-axes a (along the
    flow), b and c: in potential flow along a, the surface's fastest air
    moves at V / (1 - n) (Lamb, "Hydrodynamics", sec. 114; a sphere's n is
    1/3). n = b c integral_0^1 u^2 / sqrt((a^2 + (b^2 - a^2) u^2)
    (a^2 + (c^2 - a^2) u^2)) du."""
    x, w = np.polynomial.legendre.leggauss(64)
    u = 0.5 * (x + 1.0)
    f = u * u / np.sqrt((a * a + (b * b - a * a) * u * u) * (a * a + (c * c - a * a) * u * u))
    return float(b * c * 0.5 * np.sum(w * f))


def flat_bodies(aircraft):
    """The pods (bodies of kind "pod" in the aerodynamics) at least twice as
    wide as they are deep, or twice as deep as wide - a rotodome, a radar's
    slab. The air passes them as a thick section, over and under (or round
    the sides), not round a slender body: each is a section of its own, whose
    drag diverges at its own Mach number (flat_body_rise). Per body: its
    planform across its thin side (m2), its thickness ratio (thin side over
    length) and the thickness of the two-dimensional section that has the
    same fastest air - an ellipsoid of its length, width and depth (whose
    three-dimensional flow relieves it: 0.143 for a 5:1 disc against a 0.2
    ellipse's 0.2). A canopy is a blister on the fuselage, not one."""
    out = []
    for body in aircraft.bodies:
        if body.kind != "pod" or not body.aero or "canopy" in body.name.lower():
            continue
        xs = np.linspace(body.x[0], body.x[-1], 401)
        w, top, bot, _, _ = body.section(xs)
        h = np.maximum(top - bot, 0.0)
        W, H, L = float(w.max()), float(h.max()), body.length
        if min(W, H) <= 0.0 or max(W, H) < 2.0 * min(W, H):
            continue
        n = ellipsoid_factor(0.5 * L, 0.5 * W, 0.5 * H)
        for _ in body.copies():
            out.append({"name": body.name, "planform_m2": float(np.trapezoid(w if W > H else h, xs)),
                        "thickness": min(W, H) / L, "thickness_2d": n / (1.0 - n)})
    return out


def flat_body_rise(body, mach):
    """A flat pod's own drag rise (per unit of its planform, flat_bodies):
    Korn's drag-divergence Mach number for its (two-dimensional equivalent)
    section, conventional, unswept and lifting nothing, M_dd = 0.87 - t
    (Raymer 12.5.10), and Lock's fourth-power rise from M_cr = M_dd - 0.108
    (Raymer's (0.1/80)^(1/3)): 20 (M - M_cr)^4, 0.002 at M_dd - held below
    a biconvex section's supersonic wave drag, 8 t^2, and handed over by
    Mach 1.2 to the whole aircraft's wave drag, whose area distribution
    counts the pod already."""
    m_dd = KORN_KAPPA - body["thickness_2d"]
    m_cr = m_dd - (0.1 / 80.0) ** (1.0 / 3.0)
    if mach <= m_cr:
        return 0.0
    rise = min(20.0 * (mach - m_cr) ** 4, 8.0 * body["thickness"] ** 2)
    t = min(max((mach - 1.0) / 0.2, 0.0), 1.0)
    return rise * (1.0 - t * t * (3.0 - 2.0 * t))


def base_cla(base):
    al = base["alpha"]
    j0 = int(np.argmin(np.abs(base["beta"])))
    CL = base["base"]["CL"][:, j0]
    return float((np.interp(3.0, al, CL) - np.interp(-1.0, al, CL)) / math.radians(4.0))


def bodies_area(bodies, xs, cells=192):
    """The area (m^2) of the union of the bodies' sections at each x: where
    an intake stands against the fuselage or a boom on a nacelle, the
    overlap counts once. Each section is laid on a y-z grid."""
    area = np.zeros(len(xs))
    parts = [(b, side) for b in bodies for side in b.copies()]
    for i, x in enumerate(xs):
        secs = []
        for b, side in parts:
            if not b.x[0] <= x <= b.x[-1]:
                continue
            w, top, bot, yc, _ = b.section(x)
            zc, nt, nb = b.halves(x)
            if w <= 0.0 or top <= bot:
                continue
            secs.append((float(yc) * side, 0.5 * float(w), float(zc), float(top), float(bot), float(nt), float(nb)))
        if not secs:
            continue
        y0 = min(s[0] - s[1] for s in secs)
        y1 = max(s[0] + s[1] for s in secs)
        z0 = min(s[4] for s in secs)
        z1 = max(s[3] for s in secs)
        h = max(y1 - y0, z1 - z0) / cells
        ys = np.arange(y0 + 0.5 * h, y1, h)
        zs = np.arange(z0 + 0.5 * h, z1, h)
        Y, Z = np.meshgrid(ys, zs)
        covered = np.zeros(Y.shape, bool)
        for yc, a, zc, top, bot, nt, nb in secs:
            up = Z >= zc
            b_ = np.where(up, max(top - zc, 1e-9), max(zc - bot, 1e-9))
            n_ = np.where(up, nt, nb)
            covered |= np.abs((Y - yc) / a) ** n_ + np.abs((Z - zc) / b_) ** n_ <= 1.0
        area[i] = covered.sum() * h * h
    return area


def area_distribution(aircraft, n=160):
    """Cross-sectional area (m^2) of the whole aircraft over x, and its
    length (m): the bodies' sections, plus the surfaces' thickness where they
    stand outside the fuselage, less the air the engines swallow (their
    capture area, from the inlet to the nozzle: Raymer 12.5.10)."""
    lo = min([b.x[0] for b in aircraft.bodies] + [min(sec.le[0] for sec in s.sections) for s in aircraft.surfaces])
    hi = max([b.x[-1] for b in aircraft.bodies] + [max(sec.le[0] + sec.chord for sec in s.sections) for s in aircraft.surfaces])
    xs = np.linspace(lo, hi, n + 2)[1:-1]
    area = bodies_area(aircraft.bodies, xs)
    fuselage = [b for b in aircraft.bodies if b.kind == "fuselage"]
    for surf in aircraft.surfaces:
        etas = np.linspace(0.0, 1.0, 201)
        mids = 0.5 * (etas[1:] + etas[:-1])
        ds = np.diff(etas) * surf.half_arc
        for e, d in zip(mids, ds):
            le, chord, _, foil = surf.station(e)
            xi = (xs - le[0]) / chord
            on = (xi > 0.0) & (xi < 1.0)
            if not np.any(on):
                continue
            t = 2.0 * foil.half_thickness(xi[on]) * chord
            # not inside the fuselage's section there
            if fuselage:
                w, top, bot, yc, _ = fuselage[0].section(xs[on])
                hidden = (np.abs(le[1] - yc) < 0.5 * w) & (le[2] > bot) & (le[2] < top)
                t = np.where(hidden, 0.0, t)
            area[on] += t * d * (2 if surf.mirror else 1)
    for e in aircraft.engines:
        if e.type != "turbofan":
            continue
        _, diameter = e.jet_size()
        cap = 0.6 * math.pi * diameter ** 2 / 4.0 * len(e.copies())
        inlet = e.inlet_x if e.inlet_x is not None else lo + 0.3 * (hi - lo)
        area -= cap * ((xs >= inlet) & (xs <= e.prop_position[0]))
    return np.maximum(area, 0.0), hi - lo
