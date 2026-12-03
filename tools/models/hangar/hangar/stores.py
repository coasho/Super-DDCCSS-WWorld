"""The stores' shapes, one for each class (docs/hangar.md, Stores): what no card gives.

A store's published figures are its card's (assets/stores/<id>.json); its shape is its class's, entered here - the Mk 82's
profile and fins, a tank's ogive, cylinder and cone, a pod's two half-spheres - in the design frame (x aft from the nose,
y right, z up). storedesigns.py writes each store's design from them (aircraft/<name>/<name>.toml), and the pipeline
builds that as it builds an aircraft: its model is model3d's, its build-up reads its design. What no source gives is
marked as estimated.

A cargo store's picture alone is drawn here (write_cargo: its pallet, its load and its straps - a box the mesher has
nothing to add to), by its model stage.
"""
import math
import os

import numpy as np

from . import model3d, pipeline

INCH = 0.0254

STORES = {
    # Mk 82 low-drag general-purpose bomb with the MAU-93 conical fin: length 2.21 m, diameter 273 mm (Wikipedia,
    # "Mark 82 bomb", 2026-09-29). Its CG 31 in aft of the nose: JSBSim's mk82.xml, the flight model it is drawn for.
    # The ogive nose's length, the boattail and the fins' size are estimated from photographs.
    "mk82": {
        "length": 2.21, "diameter": 0.273, "cg": 31 * INCH,
        "profile": [(0.00, 0.00), (0.10, 0.25), (0.25, 0.55), (0.45, 0.82), (0.65, 0.97), (0.80, 1.00), (1.70, 1.00), (1.85, 0.93),
                    (2.00, 0.72), (2.21, 0.55)],  # (station m, radius / max radius) - estimated
        "fins": {"count": 4, "roll_deg": 45.0, "root_le": 1.78, "root_chord": 0.43, "tip_chord": 0.30, "span": 0.13,
                 "sweep_deg": 20.0, "thickness": 0.006},  # estimated
        "colour": (0.30, 0.33, 0.24), "band": (0.85, 0.75, 0.15), "band_at": (0.55, 0.62),
    },
    # CJ-10A land-attack cruise missile as an H-6K carries it: length 6.4 m without its boost motor, diameter 0.75 m (the
    # Hong Niao family's, CSIS Missile Threat: its card). A body on its pylon and, released, an inert one - its wings
    # folded under it, its turbofan and its guidance not modelled. Its ogive nose, its boattail, its cruciform tail fins
    # and its CG at 45 % of its length are estimated (a cruise missile of the Tomahawk's layout).
    "cj10a": {
        "length": 6.4, "diameter": 0.75, "cg": 0.45 * 6.4,
        "profile": [(0.00, 0.00), (0.15, 0.30), (0.40, 0.62), (0.75, 0.88), (1.10, 1.00), (5.40, 1.00), (5.90, 0.90),
                    (6.40, 0.62)],  # (station m, radius / max radius) - estimated
        "fins": {"count": 4, "roll_deg": 45.0, "root_le": 5.45, "root_chord": 0.75, "tip_chord": 0.40, "span": 0.45,
                 "sweep_deg": 30.0, "thickness": 0.012},  # estimated
        "colour": (0.62, 0.64, 0.66), "band": None, "band_at": None,
    },
}


# An external fuel tank's shape from its card (its length and diameter): an ogive nose over its first quarter, the
# cylinder to 0.65 of its length, a cone to a small tail - supersonic drop tank default (assumed from photographs);
# subsonic crashworthy / high-capacity tanks (UH-60 230 gal ERFS, A-10 600 gal) use a fuller elliptical nose and aft dome.
TANK_PROFILE = [(0.00, 0.08), (0.04, 0.45), (0.10, 0.75), (0.17, 0.93), (0.25, 1.00), (0.65, 1.00), (0.80, 0.85),
                (0.92, 0.55), (1.00, 0.20)]
SUBSONIC_TANK_PROFILE = [(0.00, 0.00), (0.025, 0.48), (0.07, 0.78), (0.13, 0.95), (0.20, 1.00), (0.76, 1.00),
                         (0.86, 0.92), (0.94, 0.68), (0.985, 0.36), (1.00, 0.00)]
SUBSONIC_TANKS = {"uh60-tank-230gal", "a10-tank-600gal"}
TANK_FINS = {"count": 3, "roll_deg": 90.0, "root_le": 0.80, "root_chord": 0.16, "tip_chord": 0.08, "span": 0.35,
             "sweep_deg": 40.0, "thickness": 0.01}  # (of its length, its span of its diameter: a finned tank's - assumed)


# A pod's shape from its card (its length and diameter - a boxy pod's width equals its card diameter):
# store-specific profiles and parts (B-39) replace the generic capsule wherever photographs distinguish a pod
# (ALQ-99 nose ram-air turbine + ventral antenna keel; LITENING / ATFLIR / Damocles spherical EO/IR gimbal turret,
# azimuth neck and glass optical aperture; ALQ-131 / ALQ-184 beveled modular ECM bodies and radomes).
POD_WAKE = 1.0


def pod_profile(L, D):
    R = 0.5 * D
    arc = [math.radians(a) for a in (0.0, 22.5, 45.0, 67.5, 90.0)]
    nose = [(R * (1.0 - math.cos(a)), math.sin(a)) for a in arc]
    return nose + [(L - x, r) for x, r in reversed(nose)]


def _alq99_spec(L, D):
    """AN/ALQ-99 tactical jamming pod: nose ram-air turbine (4 pitched blades + metallic hub collar),
    tapered generator/radome ramp, long transmitter barrel with ventral antenna keel, and tapered aft radome."""
    R = 0.5 * D
    # Stations: (x_m, w_m, top_m, bottom_m, n) - max radial extent stays <= R (diag at n=2.05 with h=0.968*D is 0.997*D)
    stations = [
        (0.00, 0.000, 0.000, 0.000, 2.0),
        (0.04, 0.120, 0.060, -0.060, 2.0),
        (0.10, 0.190, 0.095, -0.095, 2.0),
        (0.16, 0.210, 0.105, -0.105, 2.0),
        (0.24, 0.196, 0.098, -0.098, 2.0),
        (0.50, 0.440, 0.220, -0.220, 2.0),
        (1.00, D, 0.484 * D, -0.484 * D, 2.05),
        (L - 1.10, D, 0.484 * D, -0.484 * D, 2.05),
        (L - 0.52, 0.460, 0.230, -0.230, 2.0),
        (L - 0.18, 0.220, 0.110, -0.110, 2.0),
        (L, 0.000, 0.000, 0.000, 2.0),
    ]
    parts = [
        {"name": "RAT hub collar", "prim": "cylinder", "material": "metal", "fillet": 0.004,
         "a": [0.110, 0.0, 0.0], "b": [0.190, 0.0, 0.0], "r": 0.108, "round": 0.006},
    ]
    # Four-blade ram-air turbine (RAT) propeller at x = 0.145 m, tip radius 0.283 m < R = 0.310 m
    pitch = math.radians(26.0)
    axis = (-1.0, 0.0, 0.0)
    for k in range(4):
        th = math.radians(45.0 + 90.0 * k)
        sy, sz = math.cos(th), math.sin(th)
        span = (0.0, sy, sz)
        # tangent = axis x span = (0, sz, -sy)
        ty, tz = sz, -sy
        chord = (-math.sin(pitch), math.cos(pitch) * ty, math.cos(pitch) * tz)
        # normal = span x chord
        nx = span[1] * chord[2] - span[2] * chord[1]
        ny = span[2] * chord[0] - span[0] * chord[2]
        nz = span[0] * chord[1] - span[1] * chord[0]
        parts.append({
            "name": "RAT blade %d" % (k + 1), "prim": "ellipsoid", "material": "tyre", "fillet": 0.004,
            "centre": [0.145, 0.175 * sy, 0.175 * sz],
            "axes": [[span[0], span[1], span[2]], [chord[0], chord[1], chord[2]], [nx, ny, nz]],
            "radii": [0.108, 0.036, 0.011],
        })
    parts.append({
        "name": "ventral antenna radome keel", "prim": "box", "material": "dark", "fillet": 0.008,
        "centre": [0.49 * L, 0.0, -(R - 0.058)],
        "half": [0.24 * L, 0.088, 0.044],
        "round": 0.018,
    })
    return {
        "length": L, "diameter": D, "cg": 0.5 * L,
        "stations": stations, "parts": parts, "base": POD_WAKE,
        "colour": (0.50, 0.52, 0.54),
        "error_m": 0.006,
        "shape_note": "AN/ALQ-99 profile with 4-blade nose ram-air turbine and ventral antenna keel (assumed from photographs)",
    }


def _targeting_pod_spec(L, D, nose_scale=1.0, colour=(0.43, 0.45, 0.47), label="targeting pod"):
    """Electro-optical / infrared targeting pod (LITENING, ATFLIR, Damocles): spherical nose gimbal turret,
    recessed azimuth collar, cylindrical avionics barrel, tapered tailcone, glass optical window and ECS intake."""
    R = 0.5 * D
    ln = nose_scale * D
    arc = [math.radians(a) for a in (0.0, 22.5, 45.0, 67.5, 90.0)]
    stations = []
    for a in arc:
        r = R * math.sin(a)
        stations.append((0.5 * ln * (1.0 - math.cos(a)), 2.0 * r, r, -r, 2.0))
    stations += [
        (0.76 * ln, 2.0 * 0.96 * R, 0.96 * R, -0.96 * R, 2.0),
        (0.95 * ln, 2.0 * 0.87 * R, 0.87 * R, -0.87 * R, 2.0),
        (1.12 * ln, 2.0 * 0.87 * R, 0.87 * R, -0.87 * R, 2.0),
        (1.32 * ln, D, R, -R, 2.0),
        (L - 0.90 * D, D, R, -R, 2.0),
        (L - 0.42 * D, 0.72 * D, 0.36 * D, -0.36 * D, 2.0),
        (L - 0.14 * D, 0.36 * D, 0.18 * D, -0.18 * D, 2.0),
        (L, 0.0, 0.0, 0.0, 2.0),
    ]
    parts = [
        {"name": "EO/IR optical aperture", "prim": "ellipsoid", "material": "glass", "fillet": 0.003,
         "centre": [0.28 * ln, 0.0, -0.26 * R],
         "radii": [0.18 * ln, 0.46 * R, 0.38 * R]},
        {"name": "ECS cooling scoop", "prim": "box", "material": "dark", "fillet": 0.005,
         "centre": [0.66 * L, 0.0, 0.76 * R],
         "half": [0.10 * L, 0.33 * R, 0.13 * R],
         "round": 0.04 * R},
    ]
    return {
        "length": L, "diameter": D, "cg": 0.5 * L,
        "stations": stations, "parts": parts, "base": POD_WAKE,
        "colour": colour,
        "shape_note": "%s profile with gimbal turret, azimuth neck, glass aperture and cooling scoop (assumed from photographs)" % label,
    }


def _ecm_box_pod_spec(L, D, h_frac, n_exp, nose_frac, colour, label):
    """Beveled modular rectangular ECM jamming pod (AN/ALQ-131, AN/ALQ-184): superellipse section whose width
    equals the card diameter and diagonal stays inside D, with wedge forward and aft radomes."""
    R = 0.5 * D
    H = h_frac * D
    ln = nose_frac * L
    stations = [
        (0.0, 0.0, 0.0, 0.0, 2.0),
        (0.22 * ln, 0.48 * D, 0.24 * H, -0.24 * H, 2.4),
        (0.58 * ln, 0.84 * D, 0.42 * H, -0.42 * H, n_exp),
        (ln, D, 0.5 * H, -0.5 * H, n_exp),
        (L - ln, D, 0.5 * H, -0.5 * H, n_exp),
        (L - 0.58 * ln, 0.84 * D, 0.42 * H, -0.42 * H, n_exp),
        (L - 0.22 * ln, 0.48 * D, 0.24 * H, -0.24 * H, 2.4),
        (L, 0.0, 0.0, 0.0, 2.0),
    ]
    parts = [
        {"name": "forward radome panel", "prim": "box", "material": "dark", "fillet": 0.005,
         "centre": [0.55 * ln, 0.0, -0.34 * H],
         "half": [0.22 * ln, 0.28 * D, 0.10 * H], "round": 0.010},
        {"name": "aft radome panel", "prim": "box", "material": "dark", "fillet": 0.005,
         "centre": [L - 0.55 * ln, 0.0, -0.34 * H],
         "half": [0.22 * ln, 0.28 * D, 0.10 * H], "round": 0.010},
    ]
    return {
        "length": L, "diameter": D, "cg": 0.5 * L,
        "stations": stations, "parts": parts, "base": POD_WAKE,
        "colour": colour,
        "shape_note": "%s beveled modular ECM body with wedge forward/aft radomes (assumed from photographs)" % label,
    }


def _pod_spec(card, L, D):
    cid = card["id"]
    if cid == "an-alq-99":
        return _alq99_spec(L, D)
    if cid == "an-aaq-28":
        return _targeting_pod_spec(L, D, nose_scale=1.0, colour=(0.42, 0.44, 0.46), label="AN/AAQ-28 LITENING")
    if cid == "an-asq-228":
        return _targeting_pod_spec(L, D, nose_scale=0.98, colour=(0.45, 0.47, 0.50), label="AN/ASQ-228 ATFLIR")
    if cid == "damocles":
        return _targeting_pod_spec(L, D, nose_scale=1.18, colour=(0.44, 0.46, 0.48), label="Damocles")
    if cid == "an-alq-131":
        return _ecm_box_pod_spec(L, D, h_frac=0.56, n_exp=2.8, nose_frac=0.16, colour=(0.40, 0.42, 0.44), label="AN/ALQ-131(V)")
    if cid == "an-alq-184":
        return _ecm_box_pod_spec(L, D, h_frac=0.58, n_exp=2.6, nose_frac=0.18, colour=(0.43, 0.45, 0.47), label="AN/ALQ-184")
    return {"length": L, "diameter": D, "cg": 0.5 * L, "profile": pod_profile(L, D), "base": POD_WAKE, "colour": (0.42, 0.44, 0.46)}


def body_inertia(spec, mass_kg, *, solid=False, slices=200):
    """Integrate (Ixx, Iyy, Izz) kg m^2 about spec['cg'] from the lofted body profile (B-49).

    solid=False models a uniform-thickness thin shell (external fuel tanks and equipment pods, weighted
    by lateral surface area per axial frustum); solid=True models a uniform-density solid body (bombs).
    Handles both circular profiles [(x_m, r_frac)] and superellipse stations [(x_m, w_m, top_m, bottom_m, n)].
    """
    cg = float(spec["cg"])
    D = float(spec["diameter"])
    if "stations" in spec:
        pts = [(float(x), 0.5 * float(w), 0.5 * float(t - b)) for x, w, t, b, _ in spec["stations"]]
    else:
        pts = [(float(x), 0.5 * D * float(r), 0.5 * D * float(r)) for x, r in spec["profile"]]
    xs = [p[0] for p in pts]
    a_vals = [p[1] for p in pts]
    b_vals = [p[2] for p in pts]
    x0, x1 = xs[0], xs[-1]
    dx = (x1 - x0) / float(slices)

    def _interp_ab(x):
        if x <= xs[0]:
            return a_vals[0], b_vals[0]
        for i in range(1, len(xs)):
            if x <= xs[i]:
                span = xs[i] - xs[i - 1]
                t = (x - xs[i - 1]) / span if span > 0.0 else 0.0
                return a_vals[i - 1] + t * (a_vals[i] - a_vals[i - 1]), b_vals[i - 1] + t * (b_vals[i] - b_vals[i - 1])
        return a_vals[-1], b_vals[-1]

    weights, rows = [], []
    for i in range(slices):
        xa = x0 + i * dx
        xb = xa + dx
        xm = 0.5 * (xa + xb)
        a0, b0 = _interp_ab(xa)
        a1, b1 = _interp_ab(xb)
        a, b = 0.5 * (a0 + a1), 0.5 * (b0 + b1)
        if solid:
            w = math.pi * a * b * dx
        else:
            # Ramanujan ellipse perimeter (exact 2*pi*r when a == b) times frustum slant length
            ab = a + b
            if ab > 1e-12:
                perim = math.pi * (3.0 * ab - math.sqrt(max(0.0, (3.0 * a + b) * (a + 3.0 * b))))
            else:
                perim = 0.0
            dr = 0.5 * ((a1 - a0) + (b1 - b0))
            w = perim * math.hypot(dx, dr)
        weights.append(w)
        rows.append((xm, a, b))
    total = sum(weights)
    if total <= 0.0:
        r = 0.5 * D
        L = x1 - x0
        if solid:
            return 0.5 * mass_kg * r * r, mass_kg * (0.25 * r * r + L * L / 12.0), mass_kg * (0.25 * r * r + L * L / 12.0)
        return mass_kg * r * r, mass_kg * (0.5 * r * r + L * L / 12.0), mass_kg * (0.5 * r * r + L * L / 12.0)
    scale = float(mass_kg) / total
    ixx = iyy = izz = 0.0
    c_rad = 0.25 if solid else 0.5
    for w, (xm, a, b) in zip(weights, rows):
        dm = w * scale
        d2 = (xm - cg) ** 2 + dx * dx / 12.0
        ixx += dm * c_rad * (a * a + b * b)
        iyy += dm * (c_rad * b * b + d2)
        izz += dm * (c_rad * a * a + d2)
    return ixx, iyy, izz


def tank_cards():
    """Each tank's and pod's card (assets/stores), by the name it is drawn by (its id without hyphens)."""
    import json
    out = {}
    d = os.path.join(pipeline.repo_root(), "assets", "stores")
    for f in sorted(os.listdir(d)):
        if f.endswith(".json"):
            with open(os.path.join(d, f), encoding="utf-8") as h:
                c = json.load(h)
            if c.get("class") in ("tank", "pod"):
                out[c["id"].replace("-", "")] = c
    return out


def tank_spec(card):
    """A tank's or a pod's shape from its card."""
    L, D = card["parameters"]["length_m"]["value"], card["parameters"]["diameter_m"]["value"]
    if card.get("class") == "pod":
        return _pod_spec(card, L, D)
    prof = SUBSONIC_TANK_PROFILE if card["id"] in SUBSONIC_TANKS else TANK_PROFILE
    s = {"length": L, "diameter": D, "cg": 0.5 * L, "profile": [(x * L, r) for x, r in prof],
         "colour": (0.235, 0.259, 0.212) if card["id"] == "uh60-tank-230gal" else (0.62, 0.64, 0.65)}
    if card["id"] == "uh60-tank-230gal":
        s["gloss"] = 0.10
        s["wear"] = 0.05
    if card["id"] in SUBSONIC_TANKS:
        s["shape_note"] = "subsonic rounded-nose crashworthy/high-capacity external tank profile (assumed from photographs)"
    if card.get("fins"):
        f = dict(TANK_FINS)
        for k in ("root_le", "root_chord", "tip_chord"):
            f[k] *= L
        f["span"] *= D
        s["fins"] = f
    return s


def cargo_cards():
    """Each cargo store's card (assets/stores, class "cargo"), by the name it is drawn by (its id without hyphens)."""
    import json
    out = {}
    d = os.path.join(pipeline.repo_root(), "assets", "stores")
    for f in sorted(os.listdir(d)):
        if f.endswith(".json"):
            with open(os.path.join(d, f), encoding="utf-8") as h:
                c = json.load(h)
            if c.get("class") == "cargo":
                out[c["id"].replace("-", "")] = c
    return out


def _box(x0, x1, y0, y1, z0, z1):
    """A box's vertices and triangles (the design's frame: x aft, y right, z up), each face its own four vertices so
    that its edges stay sharp."""
    c = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    faces = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (1, 2, 6, 5), (3, 0, 4, 7)]  # outward, counter-clockwise
    v, t = [], []
    for f in faces:
        n = len(v)
        v += [c[i] for i in f]
        t += [(n, n + 1, n + 2), (n, n + 2, n + 3)]
    return np.array(v, float), np.array(t)


def write_cargo(name, card, path):
    """A cargo store for the viewer: its pallet or skid board, its load a block under it, and the straps of its net -
    a box of its card's size, as its flight model is, its origin at its middle."""
    p = card["parameters"]
    L, W, H = p["length_m"]["value"], p["width_m"]["value"], p["height_m"]["value"]
    B = model3d._Builder()
    base = B.material("pallet", (0.68, 0.69, 0.70), metallic=0.6, rough=0.45)   # aluminium skin, or a plywood skid board
    load = B.material("load", (0.36, 0.38, 0.26), metallic=0.0, rough=0.9)      # olive canvas
    strap = B.material("net", (0.16, 0.17, 0.13), metallic=0.0, rough=0.85)
    origin = np.array([0.5 * L, 0.0, 0.0])
    slab, inset, proud, band = 0.057, 0.04, 0.012, 0.05  # m: the pallet's thickness, the load's margin on it, the straps
    z0, z1 = -0.5 * H, 0.5 * H
    parts = []

    def add(box, material):
        v, t = box
        parts.append((model3d._to_gltf(v, origin), t, material))

    add(_box(0.0, L, -0.5 * W, 0.5 * W, z0, z0 + slab), base)
    add(_box(inset, L - inset, -0.5 * W + inset, 0.5 * W - inset, z0 + slab, z1 - proud), load)
    for f in (0.3, 0.7):  # two straps round it each way, standing proud of the load
        x = f * L
        add(_box(x - band / 2, x + band / 2, -0.5 * W + inset - proud, 0.5 * W - inset + proud, z0 + slab, z1), strap)
        y = (f - 0.5) * W
        add(_box(inset - proud, L - inset + proud, y - band / 2, y + band / 2, z0 + slab, z1), strap)
    mesh = B.mesh(name, parts)
    node = B.node(name + "-body", mesh=mesh)
    model3d.finish(B, [node], name, path)
    return path
