"""A design as signed-distance scenes for meshkit (native/meshkit.h).

The airframe is one solid: bodies and lifting surfaces joined by smooth
unions - the fillets real aircraft have where a wing, a fin or a nacelle
meets the fuselage - with the canopy set in hard, and every control surface
cut out of it with a small gap. Each control surface is a solid of its own,
cut from the same surface, so it can turn on its hinge.
"""
import math

import numpy as np

from ..geometry import airfoil as af

# materials: what the glTF writer paints each triangle with
MATERIALS = ("skin", "control", "glass", "dark", "metal", "tyre", "strut", "nozzle", "liner", "turbine")
SKIN, CONTROL, GLASS, DARK, METAL, TYRE, STRUT, NOZZLE, LINER, TURBINE = range(len(MATERIALS))
_MATERIAL_INDEX = {name: i for i, name in enumerate(MATERIALS)}

GAP = 0.012  # m: between a control surface and what it is cut from
DUCT_WALL = 0.05  # m: the skin an intake duct leaves round it, behind its mouth (2.5 mesh cells at least)
DUCT_MOUTH = 0.25  # m: behind the lip plane, the duct opens through whatever is there


def cell_size(aircraft):
    """The mesher's grid: some 1,500 cells along the aircraft (the design's own, when it
    sets one: Aircraft.shape)."""
    if getattr(aircraft, "cell", None):
        return float(aircraft.cell)
    lo, hi = aircraft.extent()
    return float(np.clip(np.max(hi - lo) / 1500.0, 0.002, 0.02))


class Foils:
    """The airfoil tables of one scene, each sent once."""

    def __init__(self):
        self.entries, self._index = [], {}

    def index(self, foil):
        key = foil.name
        if key not in self._index:
            x = af.cosine_spacing(90)
            self._index[key] = len(self.entries)
            self.entries.append({"x": x, "upper": foil.upper(x), "lower": foil.lower(x)})
        return self._index[key]


def loft(body, material=SKIN, samples_per_m=60):
    """A body's stations, sampled densely along x (the loft between them is
    linear)."""
    n = max(40, int(body.length * samples_per_m))
    xs = np.unique(np.concatenate([np.linspace(body.x[0], body.x[-1], n + 1), body.x]))
    w, top, bot, yc, _ = body.section(xs)
    zc, nu, nl = body.halves(xs)
    node = {"prim": "loft", "material": material, "mirror": bool(body.mirror), "x": xs, "yc": yc, "zc": zc,
            "hw": 0.5 * w, "hu": top - zc, "hl": zc - bot, "nu": nu, "nl": nl}
    k = body.slant(xs)
    if np.any(k != 0.0):
        node["lean"] = k
    return node


class _Root:
    """A section added inboard of a surface's root, so the root reaches into
    the body it stands on."""

    def __init__(self, section, shift):
        self.le = section.le - shift
        self.chord, self.twist, self.airfoil = section.chord, section.twist, section.airfoil


def rooted(surface, bodies_scene):
    """The surface's sections, with one more inboard of the root when the root
    stops short of the bodies (a fin standing off the fuselage would float):
    the root section carried along the span axis until it lies 4 cm inside."""
    secs = list(surface.sections)
    if bodies_scene is None:
        return secs
    from . import meshkit
    root = secs[0]
    c, u = surface.frame(0.0)
    d = secs[1].le - root.le
    span = np.array([0.0, d[1], d[2]])
    span /= np.linalg.norm(span)
    chordwise = [root.le + c * f * root.chord + u * root.airfoil.camber(f) * root.chord for f in (0.25, 0.5, 0.75)]
    steps = np.linspace(0.0, 2.0, 81)
    pts = np.array([p - span * t for t in steps for p in chordwise])
    dist, _ = meshkit.evaluate(bodies_scene, pts)
    inside = dist.reshape(len(steps), len(chordwise)).max(axis=1) < -0.04
    if inside[0] or not inside.any():
        return secs  # already in (or no body along the span axis to reach)
    shift = steps[int(np.argmax(inside))]
    return [_Root(root, span * shift)] + secs


_THIN_XS = np.linspace(0.0, 1.0, 21)


def _surface_inflate(surface, h):
    """Protect thin supersonic fins/wings (<= 7.5% t/c) from Marching Cubes sawtooth fringes
    without over-inflating thick subsonic transport wings."""
    min_tc = min(float(np.max(sec.airfoil.upper(_THIN_XS) - sec.airfoil.lower(_THIN_XS))) for sec in surface.sections)
    return (0.55 * h) if min_tc <= 0.075 else (0.35 * h)


def segments(surface, foils, material=SKIN, inflate=0.0, mirror=None, sections=None):
    """The surface's segments between its defined sections."""
    out = []
    secs = sections or surface.sections
    for i in range(len(secs) - 1):
        a, b = secs[i], secs[i + 1]
        d = b.le - a.le
        span = np.array([0.0, d[1], d[2]])
        out.append({"prim": "wing", "material": material, "mirror": surface.mirror if mirror is None else mirror,
                    "le": [a.le, b.le], "chord": [a.chord, b.chord], "twist": [a.twist, b.twist],
                    "span": span / np.linalg.norm(span), "foils": [foils.index(a.airfoil), foils.index(b.airfoil)],
                    "inflate": inflate})
    return out


def union(children, k=0.0):
    children = [c for c in children if c is not None]
    if len(children) == 1:
        return children[0]
    return {"op": "union", "k": k, "children": children}


def control_regions(surface, ctrl, mirror=None, grow=0.0):
    """Where a control surface lies: per segment it spans, the stations and
    the chord fractions ahead of and behind it (all-moving: all of it)."""
    etas = surface.eta_sections
    out = []
    for i in range(len(etas) - 1):
        e0, e1 = max(ctrl.eta0, etas[i]), min(ctrl.eta1, etas[i + 1])
        if e1 <= e0 + 1e-9:
            continue
        a, b = surface.sections[i], surface.sections[i + 1]
        d = b.le - a.le
        span = np.array([0.0, d[1], d[2]])
        t = [(e0 - etas[i]) / (etas[i + 1] - etas[i]), (e1 - etas[i]) / (etas[i + 1] - etas[i])]
        # across a section inside the control, into the next segment's region by
        # 2 cm: regions that only touch would leave the piece in two
        over = 0.02 / max(float(np.linalg.norm(span)), 1e-6)
        if e0 > ctrl.eta0 + 1e-9:
            t[0] -= over
        if e1 < ctrl.eta1 - 1e-9:
            t[1] += over
        back = [1.2, 1.2]
        if ctrl.channel == "lef":  # a leading-edge device: ahead of its hinge
            front, back = [-0.2, -0.2], [ctrl.chord_fraction(e0), ctrl.chord_fraction(e1)]
        elif ctrl.all_moving:
            front = [-0.2, -0.2]
        else:
            front = [1.0 - ctrl.chord_fraction(e0), 1.0 - ctrl.chord_fraction(e1)]
        out.append({"prim": "wingregion", "mirror": surface.mirror if mirror is None else mirror,
                    "le": [a.le, b.le], "chord": [a.chord, b.chord], "twist": [a.twist, b.twist],
                    "span": span / np.linalg.norm(span), "t": t, "front": front, "back": back})
    region = union(out)
    return {"op": "offset", "r": grow, "child": region} if grow else region


def nozzle_size(engine):
    """Exit diameter and visible length of a jet's nozzle: given in
    [engine.nozzle], else 0.85 and 0.8 times the engine's diameter (Raymer's
    size from its thrust)."""
    spec = engine.prop_spec or {}
    d = float(spec.get("diameter", 0.85 * engine.jet_size()[1]))
    return d, float(spec.get("length", 0.8 * d))


PETALS = 12        # a round nozzle's divergent petals
PETAL_FRONT = 0.4  # of the nozzle's visible length ahead of the exit: where they hinge
PETAL_OPEN_DEG = 12.0  # how far a petal opens when the design does not say (petal_open_deg)
FLAP_FRONT = 0.5   # of a two-dimensional nozzle's length ahead of the exit: its flaps' hinge
GIMBAL_MARGIN = 3.0  # deg a vectoring nozzle's seal reaches past its travel


def vectoring_hinge(engine):
    """Where a vectoring nozzle turns, in its frame (origin at the exit, x
    aft): a round one about the ring its petals hinge on, a two-dimensional
    one's flaps about their hinge. None for a nozzle that does not."""
    if not engine.vectoring:
        return None
    _, length = nozzle_size(engine)
    flat = (engine.prop_spec or {}).get("shape", "round") == "2d"
    return np.array([-(FLAP_FRONT if flat else PETAL_FRONT) * length, 0.0, 0.0])


def vectoring_parts(engine):
    """A round vectoring nozzle's gimbal seal, as a scene in its frame
    (origin at the exit, x aft): a ball about the gimbal from its travel
    (and a margin) ahead of the petals' hinge to just inside the petals,
    turning into itself, so no gap opens between the case and the petals at
    any deflection. None for any other nozzle (a two-dimensional one's
    flaps are cut from the airframe: flap_bays())."""
    pivot = vectoring_hinge(engine)
    if pivot is None or (engine.prop_spec or {}).get("shape", "round") != "round":
        return None
    d, _ = nozzle_size(engine)
    r = 0.5 * d
    R = 1.04 * r
    ahead = R * np.sin(np.radians(engine.vectoring + GIMBAL_MARGIN))
    behind = 0.15 * r
    ball = {"prim": "ellipsoid", "material": NOZZLE, "centre": pivot, "radii": [R, R, R]}
    slab = {"prim": "box", "material": DARK, "centre": pivot + [0.5 * (behind - ahead), 0.0, 0.0],
            "half": [0.5 * (behind + ahead), R + 0.1, R + 0.1]}
    bore = {"prim": "cylinder", "material": DARK, "a": pivot - [R + 0.1, 0.0, 0.0], "b": pivot + [R + 0.1, 0.0, 0.0],
            "r": 0.82 * r, "round": 0.0}
    return {"op": "subtract", "k": 0.0, "a": {"op": "intersect", "k": 0.0, "children": [ball, slab]}, "b": bore,
            "cut_material": DARK}


def flap_bays(aircraft, grow=0.0):
    """Each vectoring two-dimensional nozzle's flaps, per engine copy: all
    of the airframe behind their hinge across the nozzle's opening (its
    sidewalls stay), with a round nose about the hinge that turns in the
    socket it leaves - a region grown by grow, to cut from the airframe
    (+) and to mesh from it (-): [(engine copy name, region, pivot)]. The
    nose's radius, [engine.nozzle] flap_radius, reaches the skin above and
    below the hinge (1.05 times the nozzle's radius unless given)."""
    out = []
    for e in aircraft.engines:
        spec = e.prop_spec or {}
        if e.type != "turbofan" or not e.vectoring or spec.get("shape", "round") != "2d":
            continue
        d, length = nozzle_size(e)
        r = 0.5 * d
        # Keep the moving upper/lower vectoring paddles strictly inside the fixed AMNS sidewalls
        # (cavities half-width is 0.72*r, outer shroud is 0.86*r -> crisp 0.14*r solid side fairings stay fixed).
        w = 0.715 * r                                   # paddle half-width between fixed AMNS sidewalls
        R = float(spec.get("flap_radius", 1.05 * r))
        aft = FLAP_FRONT * length + 0.42                # cleanly past the 2-D paddle trailing edge (+0.34 m)
        for name, _, nozzle, _ in e.copies():
            pivot = np.asarray(nozzle, float) + [-FLAP_FRONT * length, 0.0, 0.0]
            box = {"prim": "box", "material": METAL, "centre": pivot + [0.5 * aft, 0.0, 0.0],
                   "half": [0.5 * aft + grow, w + grow, R + 0.1 + grow]}
            nose = {"prim": "cylinder", "material": METAL, "a": pivot - [0.0, w + grow, 0.0], "b": pivot + [0.0, w + grow, 0.0],
                    "r": R + grow, "round": 0.0}
            out.append((name, union([box, nose]), pivot))
    return out


def _round(engine):
    """A round nozzle's numbers: exit (the defined engine's), diameter,
    visible length, wall thickness and the petals' hinge station (m, ahead
    of the exit: negative)."""
    d, length = nozzle_size(engine)
    return np.asarray(engine.prop_position, float), d, length, max(0.02, 0.03 * d), -PETAL_FRONT * length


def nozzles(aircraft):
    """Each jet's nozzle as a solid of revolution along x, and the cavity
    inside it down to the turbine face: (solids, cavities). A round nozzle's
    case stops where its petals hinge (petals()). The cavity is lined with
    the hot section's oxidised metal (LINER) - the flaps, the augmentor
    liner, the flameholders and the turbine's exhaust cone at its bottom:
    lined in the near-black of an intake's depths, a nozzle seen from astern
    in daylight was a black hole, an engine that looked dead."""
    solids, cavities = [], []
    for e in aircraft.engines:
        if e.type != "turbofan":
            continue
        d, length = nozzle_size(e)
        r, wall = 0.5 * d, max(0.02, 0.03 * d)
        exit_ = np.asarray(e.prop_position, float)
        mirror = bool(e.mirror)
        shape = (e.prop_spec or {}).get("shape", "round")
        if shape == "2d":
            # Two-dimensional thrust-vectoring nozzle (Pratt & Whitney F119-PW-100 on F-22A):
            # thick watertight outer shroud/wedge paddles transitioning from round engine case to a
            # crisp rectangular exhaust slot framed by fixed AMNS sidewalls (>= 10 mesh cells thick
            # vertically on both upper/lower paddles so boolean cavity subtraction never punches through).
            xs = exit_[0] + np.array([-length - 0.40, -length, -0.5 * length, 0.0, 0.34])
            hw = np.array([1.02 * r, 0.98 * r, 0.90 * r, 0.86 * r, 0.84 * r])
            hh = np.array([0.96 * r, 0.92 * r, 0.76 * r, 0.62 * r, 0.50 * r])
            n = np.array([2.2, 2.6, 5.0, 8.0, 8.0])
            solids.append({"prim": "loft", "material": NOZZLE, "mirror": mirror, "x": xs, "yc": np.full(5, exit_[1]),
                           "zc": np.full(5, exit_[2]), "hw": hw, "hu": hh, "hl": hh, "nu": n, "nl": n})
            xi = exit_[0] + np.array([-1.2 * length, -0.5 * length, 0.0, 0.48])
            cavities.append({"prim": "loft", "material": LINER, "mirror": mirror, "x": xi, "yc": np.full(4, exit_[1]),
                             "zc": np.full(4, exit_[2]), "hw": np.array([0.62, 0.70, 0.72, 0.72]) * r,
                             "hu": np.array([0.52, 0.36, 0.28, 0.28]) * r,
                             "hl": np.array([0.52, 0.36, 0.28, 0.28]) * r,
                             "nu": np.array([2.2, 4.5, 8.0, 8.0]), "nl": np.array([2.2, 4.5, 8.0, 8.0])})
            continue
        # round: the case to the petals' hinge (the petals close the boattail)
        solids.append({"prim": "revolve", "material": METAL, "mirror": mirror, "origin": exit_, "axis": [1.0, 0.0, 0.0],
                       "s": [-length - 0.4, -length, -PETAL_FRONT * length],
                       "r": [1.08 * r, 1.1 * r, 1.05 * r]})
        # inside: the divergent flaps, the throat, the dark turbine face deep in
        cavities.append({"prim": "revolve", "material": LINER, "mirror": mirror, "origin": exit_, "axis": [1.0, 0.0, 0.0],
                         "s": [-1.3 * length, -1.2 * length, -0.45 * length, 0.0, 0.5],
                         "r": [0.72 * r, 0.72 * r, 0.8 * r, r - wall, r - wall]})
    return solids, cavities


def motor_cavity(aircraft):
    """A missile motor's nozzle (geometry.aircraft.Motor) as the cavity cut into the body's aft end: its exit cone in
    the hot section's metal (LINER) from the exit plane in to the throat, and the throat itself, dark, a short way on
    into the motor. None without a motor."""
    m = getattr(aircraft, "motor", None)
    if m is None:
        return None
    re, rt, L = 0.5 * m.exit_diameter, 0.5 * m.throat_diameter, m.cone_length
    cone = {"prim": "revolve", "material": LINER, "mirror": False, "origin": m.exit, "axis": [1.0, 0.0, 0.0],
            "s": [-L - 0.5 * rt, -L, 0.0, 0.3], "r": [rt, rt, re, re]}
    throat = {"prim": "revolve", "material": DARK, "mirror": False, "origin": m.exit, "axis": [1.0, 0.0, 0.0],
              "s": [-L - 1.5 * rt, -L - 0.4 * rt], "r": [0.9 * rt, 0.9 * rt]}
    return [cone, throat]


def engine_internals(aircraft, h):
    """What stands in each jet's nozzle cavity, seen from astern: the
    turbine's exhaust cone at the cavity's bottom and, behind an afterburning
    engine's turbine, its flameholders - two rings on four spokes - in the
    heat-tinted metal of the hot section (TURBINE). The cavity alone was an
    empty cup of liner, flat at the bottom: an engine that looked like a
    tube, and nothing in it for the heat haze to be seen moving over. Every
    part some three mesh cells thick at least (thinner meshes ragged)."""
    out = []
    t = max(0.03, 3.0 * h)
    for e in aircraft.engines:
        if e.type != "turbofan":
            continue
        d, length = nozzle_size(e)
        r = 0.5 * d
        exit_ = np.asarray(e.prop_position, float)
        mirror = bool(e.mirror)
        flat = (e.prop_spec or {}).get("shape", "round") == "2d"
        # the cavity's bottom and its radius there (nozzles(): the round one's 0.72 r at 1.3 lengths in, the
        # two-dimensional one's some 0.6 r at 1.2)
        bottom, rc = (-1.2 * length, 0.6 * r) if flat else (-1.3 * length, 0.72 * r)
        cone = 0.8 * rc
        if flat and e.vectoring:  # (ahead of the flaps' round nose, flap_bays(): none of it turning with them)
            nose = -FLAP_FRONT * length - float((e.prop_spec or {}).get("flap_radius", 1.05 * r)) - 2.0 * t
            cone = min(cone, nose - bottom)
        if cone > 0.25 * rc:
            out.append({"prim": "revolve", "material": TURBINE, "mirror": mirror, "origin": exit_,
                        "axis": [1.0, 0.0, 0.0],
                        "s": [bottom - 0.05, bottom + 0.02, bottom + (0.35 * rc if cone == 0.8 * rc else 0.4375 * cone), bottom + cone],
                        "r": [0.45 * rc, 0.45 * rc, 0.32 * rc, 0.03 * rc]})
        if not e.thrust_wet_kn or flat:
            continue
        at = bottom + 0.35 * length  # (the cavity some 0.73 r round there)
        ra = 0.73 * r
        for mid in (0.45, 0.75):
            ring = {"op": "subtract", "k": 0.0,
                    "a": {"prim": "revolve", "material": TURBINE, "mirror": mirror, "origin": exit_,
                          "axis": [1.0, 0.0, 0.0], "s": [at - t, at + t], "r": [mid * ra + 0.5 * t] * 2},
                    "b": {"prim": "revolve", "material": TURBINE, "mirror": mirror, "origin": exit_,
                          "axis": [1.0, 0.0, 0.0], "s": [at - t - 0.01, at + t + 0.01], "r": [mid * ra - 0.5 * t] * 2}}
            out.append(ring)
        for k in range(4):
            a = np.pi / 4.0 + k * np.pi / 2.0
            radial = np.array([0.0, np.cos(a), np.sin(a)])
            out.append({"prim": "box", "material": TURBINE, "mirror": mirror,
                        "centre": exit_ + [at, 0.0, 0.0] + radial * 0.5 * (0.3 * rc + ra),
                        "half": [t, 0.5 * (ra - 0.3 * rc), 0.5 * t],
                        "axes": [[1.0, 0.0, 0.0], radial.tolist(), np.cross([1.0, 0.0, 0.0], radial).tolist()]})
    return out


def petal_clearances(aircraft):
    """The space each round nozzle's petals sweep, from just ahead of their
    hinges aft and as wide as they open, as solids to cut out of the
    airframe. A fuselage or nacelle that runs on past the hinges at about the
    nozzle's own size puts its skin where the petals are - two surfaces a
    millimetre apart that flicker through each other, and petals that open
    through the skin; the petals alone are the nozzle there."""
    out = []
    for e in aircraft.engines:
        if e.type != "turbofan" or (e.prop_spec or {}).get("shape", "round") != "round":
            continue
        exit_, d, length, wall, hinge = _round(e)
        r = 0.5 * d
        opening = np.radians(float((e.prop_spec or {}).get("petal_open_deg", PETAL_OPEN_DEG)))
        # the petals' tips wide open, their thickness and a gap
        reach = r + abs(hinge) * np.sin(opening) + 1.5 * wall + 0.01
        out.append({"prim": "revolve", "material": METAL, "mirror": bool(e.mirror), "origin": exit_,
                    "axis": [1.0, 0.0, 0.0], "s": [hinge - 0.01, 1.0], "r": [reach, reach]})
    return out


def nozzle_paint(aircraft):
    """How the airframe is painted round each round nozzle, as (material,
    region) pairs: the nozzle's burnt metal over its visible length - the
    case and whatever skin is near it, from its length ahead of the exit
    back to the petals - and ahead of that the buried front of the case in
    the skin's paint. The case stands proud of a fuselage or nacelle by a
    centimetre or two, or runs along inside it, and where the two surfaces
    were that close each point took the paint of whichever was a hair nearer:
    metal and skin in ragged patches, which reads as parts cutting through
    each other. Painted by where it is, the line between them is a ring
    round the nozzle."""
    out = []
    for e in aircraft.engines:
        if e.type != "turbofan":
            continue
        shape = (e.prop_spec or {}).get("shape", "round")
        if shape == "2d":
            d, length = nozzle_size(e)
            r = 0.5 * d
            exit_ = np.asarray(e.prop_position, float)
            # Paint the exposed 2-D vectoring paddles and aft nozzle collar in burnt titanium NOZZLE
            # finish while leaving the surrounding fuselage skin, booms and central stinger clean.
            box = {"prim": "box", "material": NOZZLE, "mirror": bool(e.mirror),
                   "centre": exit_ + [-0.15 * length, 0.0, 0.0],
                   "half": [0.65 * length + 0.40, 0.86 * r, 0.82 * r]}
            out.append((NOZZLE, box))
            continue
        if shape != "round":
            continue
        exit_, d, length, _, hinge = _round(e)
        r = 0.5 * d
        ring = {"material": METAL, "mirror": bool(e.mirror), "origin": exit_, "axis": [1.0, 0.0, 0.0]}
        out.append((SKIN, dict(ring, prim="revolve", s=[-length - 0.45, -length], r=[1.1 * r + 0.015] * 2)))
        # (as far out as a nacelle hugging the case stands; a wider band painted
        # squares of metal on flat skin between twin nozzles)
        out.append((NOZZLE, dict(ring, prim="revolve", s=[-length, hinge + 0.02], r=[1.25 * r] * 2)))
    return out


def painted(solid, regions):
    """solid with its surface inside each region painted that region's
    material, its distance unchanged: the solid without the regions, and
    each part inside one painted - reaching 2 mm further, so the parts
    overlap and leave no face between them. regions: (material, node)."""
    rest = {"op": "subtract", "k": 0.0, "a": solid, "b": union([node for _, node in regions])}
    parts = [{"op": "paint", "material": m, "child": {"op": "intersect", "k": 0.0, "children": [
        solid, {"op": "offset", "r": 0.002, "child": node}]}} for m, node in regions]
    return {"op": "union", "k": 0.0, "children": [rest] + parts}


def petals(engine):
    """A round nozzle's petal - one of PETALS around its exit, the one on +y
    - as a scene in the nozzle's frame (origin at the exit, x aft), with its
    hinge: (scene, hinge point, hinge axis), the axis turned so a positive
    turn opens it. None for a two-dimensional nozzle."""
    if (engine.prop_spec or {}).get("shape", "round") != "round":
        return None
    _, d, length, wall, s0 = _round(engine)
    r = 0.5 * d

    def shell(r_out, r_in, material):
        """A shell of revolution from just ahead of the hinge to the exit,
        between two profiles (radii at the front, a little behind it and
        at the exit)."""
        s = [s0 - 0.02, -0.04, 0.0]
        return {"op": "subtract", "k": 0.0, "cut_material": DARK,
                "a": {"prim": "revolve", "material": material, "origin": [0.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0],
                      "s": s, "r": r_out},
                "b": {"prim": "revolve", "material": DARK, "origin": [0.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0],
                      "s": [s0 - 0.1] + s[1:] + [0.1], "r": [r_in[0]] + list(r_in[1:]) + [r_in[-1]]}}

    def slab(z0, z1):
        """Its sector's slice across the nozzle (z, the way round)."""
        return {"prim": "box", "material": NOZZLE, "centre": [0.5 * s0, r, 0.5 * (z0 + z1)],
                "half": [0.5 * abs(s0) + 0.05, 0.5 * r, 0.5 * (z1 - z0)]}

    # the petal: a plate that tucks in under the case's trailing edge (the
    # case ends at 1.05 r a centimetre ahead of the hinge, so the petal's
    # front, which dips as it opens, stays inside it), converging a little
    outer = np.array([1.0, 0.99, 0.98]) * r
    inner = outer - wall
    width = 2.0 * r * np.sin(np.pi / PETALS) * 0.97  # a thin gap between petals
    plate = {"op": "intersect", "k": 0.0, "children": [shell(outer, inner, NOZZLE), slab(-0.5 * width, 0.5 * width)]}
    # and a seal on its inside that reaches under the next petal round (+z),
    # joined to it by a step: without it the gaps the open petals leave
    # showed the sky through the nozzle. It clears the next petal's inside by
    # a few millimetres, closed or open (the next one swings out further).
    opening = np.radians(float((engine.prop_spec or {}).get("petal_open_deg", PETAL_OPEN_DEG)))
    gap = 2.0 * np.sin(np.pi / PETALS) * (r + abs(s0) * np.sin(opening)) - width + 0.01  # at the exit, wide open
    t = 0.5 * wall
    seal = {"op": "intersect", "k": 0.0, "children": [shell(inner - 0.004, inner - 0.004 - t, DARK),
                                                         slab(0.5 * width - 0.3 * gap, 0.5 * width + gap)]}
    step = {"op": "intersect", "k": 0.0, "children": [shell(inner + 0.5 * wall, inner - 0.004 - t, DARK),
                                                         slab(0.5 * width - 0.3 * gap, 0.5 * width)]}
    scene = {"op": "union", "k": 0.0, "children": [plate, seal, step]}
    # hinged across its front edge; a positive turn about +z swings its aft
    # end out (+y)
    return scene, np.array([s0, outer[0] - 0.5 * wall, 0.0]), np.array([0.0, 0.0, 1.0])


def strut(st):
    """A bracing strut as a bar of streamlined section between its ends: its
    chord along x as nearly as the strut's own direction allows, its edges
    rounded."""
    d = st.b - st.a
    length = float(np.linalg.norm(d))
    a = d / length
    c = np.array([1.0, 0.0, 0.0]) - a * a[0]
    if np.linalg.norm(c) < 1e-3:  # a strut along x: its chord across, level
        c = np.array([0.0, 1.0, 0.0]) - a * a[1]
    c /= np.linalg.norm(c)
    return {"prim": "box", "material": SKIN, "mirror": st.mirror, "centre": 0.5 * (st.a + st.b),
            "axes": [a, c, np.cross(a, c)], "half": [0.5 * length, 0.5 * st.chord, 0.5 * st.thickness],
            "round": 0.45 * st.thickness}


def fillet(surface, bodies):
    """Fillet radius where a surface meets the fuselage: half its root's
    thickness, for a fin a third; none for a surface that meets no body."""
    root = surface.sections[0]
    t = root.airfoil.thickness_ratio * root.chord
    if not any(b.x[0] - 0.2 <= root.le[0] <= b.x[-1] + 0.2 for b in bodies):
        return 0.0
    f = 0.35 if surface.kind in ("fin", "vtail") else 0.5
    if surface.kind == "strake":
        f = 1.5
    return float(np.clip(f * t, 0.02, 0.35))


def is_canopy(body):
    return body.kind == "pod" and "canopy" in body.name.lower()


def is_cockpit_canopy(body, aircraft=None):
    """A visual aircraft cockpit canopy (body or glass canopy fairing), excluding missile IR seeker domes."""
    if aircraft is not None and getattr(aircraft, "category", "") in ("missile", "store"):
        return False
    nm = body.name.lower()
    return "canopy" in nm and "seeker" not in nm and "dome" not in nm


def canopy_loft(body, fuselage=None, material=GLASS, samples_per_m=60):
    """Visual 3-D loft of a raised aircraft cockpit canopy seated cleanly into the fuselage cockpit sill.

    Authored canopy pods default to chine = 0.5 with bottom near the fuselage spine, which leaves an elliptical
    under-pinch hovering above the curved fuselage shoulder. This visual-only loft (leaving aerodynamic Body tables
    untouched) drops the canopy base into the fuselage, sets the widest chine low near the cockpit longeron sill,
    keeps a smooth arch above (n_top ~ 2.0-2.2) and sturdy embedded walls below (n_bottom >= 4.0) so the glass meets
    the fuselage smoothly with zero V-pinch and zero lateral bleed-through. Flush canopies (e.g. B-52) are unchanged.
    """
    if fuselage is None:
        return loft(body, material, samples_per_m=samples_per_m)
    n = max(40, int(body.length * samples_per_m))
    xs = np.unique(np.concatenate([np.linspace(body.x[0], body.x[-1], n + 1), body.x]))
    w, top, bot, yc, _ = body.section(xs)
    zc0, nu0, nl0 = body.halves(xs)
    fw, ftop, fbot, _, _ = fuselage.section(xs)
    fzc, fnu, fnl = fuselage.halves(xs)
    if float(np.max(top - ftop)) < 0.15:
        return loft(body, material, samples_per_m=samples_per_m)
    hw_ratio = np.clip(w / np.maximum(fw, 1e-6), 0.0, 0.995)
    z_sill = fzc + (ftop - fzc) * np.power(np.maximum(0.0, 1.0 - np.power(hw_ratio, fnu)), 1.0 / fnu)
    # Safe floor inside the fuselage lower half so embedded glass never protrudes through the fuselage flanks/belly.
    low_ratio = np.minimum(1.04 * hw_ratio, 0.99)
    u_low = np.power(np.maximum(0.0, 1.0 - np.power(low_ratio, fnl)), 1.0 / fnl)
    z_safe = fzc - (fzc - fbot) * u_low
    z_floor = np.maximum(z_safe + 0.04, fbot + 0.14)
    bot_target = np.minimum(bot, np.minimum(z_sill - 0.22, ftop - 0.26))
    bot_new = np.minimum(bot, np.maximum(z_floor, bot_target))
    bot_new = np.minimum(bot_new, top - 0.02)

    frameless = (not getattr(body, "frames", None)) or ("bubble" in body.name.lower())
    lift = 0.055 if frameless else 0.025
    rise_sill = np.maximum(top - z_sill, 0.0)
    zc_target = np.minimum(ftop + lift, z_sill + 0.40 * rise_sill)
    zc_target = np.maximum(zc_target, np.minimum(ftop - 0.02, z_sill + 0.62 * rise_sill))
    zc_new = np.clip(zc_target, bot_new + 0.25 * (top - bot_new), top - 0.38 * (top - bot_new))
    nu_new = np.clip(nu0, 2.0, 2.2)
    nl_new = np.maximum(nl0, 4.0)
    node = {"prim": "loft", "material": material, "mirror": bool(body.mirror), "x": xs, "yc": yc, "zc": zc_new,
            "hw": 0.5 * w, "hu": np.maximum(top - zc_new, 1e-4), "hl": np.maximum(zc_new - bot_new, 1e-4),
            "nu": nu_new, "nl": nl_new}
    k = body.slant(xs)
    if np.any(k != 0.0):
        node["lean"] = k
    return node


def frames(body, samples_per_m=60, fuselage=None):
    """A canopy's frames: bands 12 mm proud of the glass round it at each of
    its frames' stations."""
    out = []
    skin_loft = canopy_loft(body, fuselage=fuselage, material=SKIN, samples_per_m=samples_per_m) \
        if fuselage is not None else loft(body, SKIN, samples_per_m=samples_per_m)
    for x in body.frames:
        w, top, bot, yc, _ = body.section(x)
        if fuselage is not None:
            fw, ftop, _, _, _ = fuselage.section(x)
            fzc, fnu, _ = fuselage.halves(x)
            hw_r = float(np.clip(w / max(float(fw), 1e-6), 0.0, 0.995))
            z_sill = float(fzc) + float(ftop - fzc) * (max(0.0, 1.0 - hw_r ** float(fnu)) ** (1.0 / float(fnu)))
            bot = min(float(bot), z_sill - 0.04)
        out.append({"op": "intersect", "k": 0.0, "children": [
            {"op": "offset", "r": 0.012, "child": skin_loft},
            {"prim": "box", "material": SKIN, "mirror": bool(body.mirror), "round": 0.004,
             "centre": [x, float(yc), 0.5 * float(top + bot)],
             "half": [0.5 * body.frame_width, 0.5 * float(w) + 0.05, 0.5 * float(top - bot) + 0.05]}]})
    return out


def _extended(node, ahead):
    """A loft with its first section carried ahead by ahead (m)."""
    out = dict(node)
    for k in ("yc", "zc", "hw", "hu", "hl", "nu", "nl", "lean"):
        if k in node:
            out[k] = np.concatenate([[node[k][0]], node[k]])
    out["x"] = np.concatenate([[node["x"][0] - ahead], node["x"]])
    return out


def _behind(point, normal, length, mirror):
    """A box whose front face is the plane through point with the given
    forward normal, reaching length behind it - and as far across, so a
    steeply raked plane's box still holds a long cowl's far end."""
    a = -np.asarray(normal, float)
    u = np.cross(a, [0.0, 0.0, 1.0])
    u /= np.linalg.norm(u)
    v = np.cross(a, u)
    across = max(6.0, length)
    return {"prim": "box", "material": SKIN, "mirror": mirror, "centre": np.asarray(point, float) + a * 0.5 * length,
            "axes": [a, u, v], "half": [0.5 * length, across, across]}


def intake(body, samples_per_m=60):
    """An intake's cowl, cut off at its lip plane, and its duct: (cowl, duct)."""
    p, n = body.lip_plane()
    # how far ahead of its centre the lip plane reaches, at the opening's edge
    height = body.top[0] - body.bottom[0]
    ahead = (0.05 + abs(np.tan(np.radians(body.rake))) * height
             + abs(np.tan(np.radians(body.sweep))) * (body.w[0] + abs(float(body.slant(body.x[0]))) * height))
    cowl = {"op": "intersect", "k": 0.0,
            "children": [_extended(loft(body, samples_per_m=samples_per_m), ahead + 0.05),
                         _behind(p, n, body.length + ahead + 0.1, bool(body.mirror))]}
    # the duct: the opening less the lip, open ahead of the lip plane, then
    # climbing and narrowing towards the engine - along the cowl, as the cowl
    # moves sideways or leans
    f = np.linspace(0.0, 1.0, 24)
    xs = body.x[0] + body.duct * f
    w, top, bot, _, _ = body.section(body.x[0])
    zc, nu, nl = body.halves(body.x[0])
    t = body.lip
    k = 1.0 + (body.duct_taper - 1.0) * f
    duct = {"prim": "loft", "material": DARK, "mirror": bool(body.mirror), "x": xs, "yc": body.section(xs)[3],
            "zc": zc + body.duct_rise * f, "hw": np.maximum(0.5 * w - t, 0.01) * k,
            "hu": np.maximum(top - zc - t, 0.01) * k, "hl": np.maximum(zc - bot - t, 0.01) * k,
            "nu": np.full_like(f, nu), "nl": np.full_like(f, nl), "lean": body.slant(xs)}
    # open through the lip plane and no further: ahead of it may stand the
    # fuselage the intake hugs
    duct = {"op": "intersect", "k": 0.0,
            "children": [_extended(duct, ahead), _behind(p + 0.05 * n, n, body.duct + ahead + 0.2, bool(body.mirror))]}
    return cowl, duct


def airframe(aircraft, cell=None, error=None, gear=None, flaps=None, skin=None, free=None, stowed_boom=None):
    """The scene of the fixed airframe; gear, a list, gets the landing gear's
    bays and doors (shape/gear.py) - cut into it here; flaps, a list, gets
    the vectoring two-dimensional nozzles' flaps (flap_bays()), each (engine
    copy name, scene) - cut from it here; skin, a list, gets the scene of its
    skin before anything is cut (where the drag devices lie: shape/brakes.py);
    free, a list, gets the free-rolling surfaces (a missile's tail) of each
    rate with the bearing ring they turn on, as (surfaces, scene), left out
    of the airframe; stowed_boom, a list, gets a tanker's stowed flying boom
    + ruddevators as a standalone scene so the viewer hides it whenever the
    articulated live flying boom deploys."""
    h = cell or cell_size(aircraft)
    cat = getattr(aircraft, "category", "")
    is_missile = cat == "missile"
    is_small = cat in ("missile", "store")
    spm = 160 if is_small else 80
    foils = Foils()
    has_ruddevator = any("ruddevator" in st.name.lower() for st in aircraft.struts)
    split_boom = stowed_boom is not None and has_ruddevator
    boom_bodies = [
        b for b in aircraft.bodies
        if split_boom and b.name.lower() == "boom" and not b.mirror and not getattr(b, "aero", True)
    ]
    boom_body_ids = {id(b) for b in boom_bodies}
    boom_struts = [st for st in aircraft.struts if split_boom and "ruddevator" in st.name.lower()]
    boom_strut_ids = {id(st) for st in boom_struts}
    structure = [b for b in aircraft.bodies if not is_canopy(b) and b.kind != "intake" and id(b) not in boom_body_ids]
    canopies = [b for b in aircraft.bodies if is_canopy(b)]
    intake_bodies = [b for b in aircraft.bodies if b.kind == "intake"]
    intakes = [intake(b, samples_per_m=spm) for b in intake_bodies]
    solid = None
    for b in structure:
        node = loft(b, samples_per_m=spm)
        solid = node if solid is None else union([solid, node], 0.25 * min(b.max_width, b.max_height))
    # the intake cowls (a nacelle may be one) before the surfaces that stand on them;
    # scale the fillet to the cowl so slender ramjet intakes (Meteor) are not melted by a fighter's 12 cm radius
    for (cowl, _), b in zip(intakes, intake_bodies):
        r_cowl = min(0.12, 0.28 * min(b.max_width, b.max_height))
        solid = cowl if solid is None else union([solid, cowl], r_cowl)
    structure = structure + [b for b in aircraft.bodies if b.kind == "intake"]
    body_solid = solid
    bodies = {"root": solid} if solid is not None else None
    own = {}
    rolling = []
    from .lattice import lattice
    for s in aircraft.surfaces:
        if getattr(s, "lattice", None):  # a grid fin, its lattice in place of its plate
            node = lattice(s, SKIN)
        else:
            node = union(segments(s, foils, inflate=_surface_inflate(s, h), sections=rooted(s, bodies)))
        if getattr(s, "free_rolling", 0.0):
            # turning on its own about the body: not joined to it (model3d's fsim:freeroll node)
            rolling.append((s, node))
            continue
        own[id(s)] = node
        solid = node if solid is None else union([solid, node], fillet(s, structure))
    if rolling and free is not None:
        # the free-rolling surfaces of a rate together, on the bearing ring they turn on: a band round the body under
        # their roots, a few mm proud of it - one solid
        by_rate = {}
        for s, node in rolling:
            by_rate.setdefault(s.free_rolling, []).append((s, node))
        for rate, items in sorted(by_rate.items()):
            x0 = min(s.sections[0].le[0] for s, _ in items)
            x1 = max(s.sections[0].le[0] + s.sections[0].chord for s, _ in items)
            radius = max((float(np.interp(0.5 * (x0 + x1), b.x, 0.5 * (b.top - b.bottom))) for b in structure
                          if b.x[0] <= 0.5 * (x0 + x1) <= b.x[-1]), default=0.05)
            ring = {"prim": "revolve", "material": SKIN, "mirror": False, "origin": [x0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0],
                    "s": [0.0, x1 - x0], "r": [radius + 0.006, radius + 0.006]}
            spec_err = (getattr(aircraft, "spec", None) or {}).get("model", {}).get("error_m")
            free_err = error or (max(float(spec_err or 0.0), 0.35 * h) if is_missile else 0.25 * h)
            free_tris = 4000 if (is_missile and getattr(aircraft, "triangles", None)) else (12000 if is_missile else 20000)
            free.append(([s for s, _ in items], {"cell": h, "error": free_err,
                                                 "safety": 3.0, "sharp_deg": 48.0,
                                                 "max_triangles": free_tris, "foils": foils.entries,
                                                 "root": union([ring] + [nd for _, nd in items], 0.004)}))
    for st in aircraft.struts:
        if id(st) in boom_strut_ids:
            continue
        solid = union([solid, strut(st)], 0.03)
    if boom_bodies:
        boom_parts = [loft(b, samples_per_m=spm) for b in boom_bodies] + [strut(st) for st in boom_struts]
        stowed_boom.append({
            "cell": h,
            "error": error or 0.25 * h,
            "safety": 3.0,
            "sharp_deg": 48.0,
            "max_triangles": 8000,
            "foils": foils.entries,
            "root": union(boom_parts, 0.03),
        })
    fairing_objs = list(getattr(aircraft, "fairings", []))
    fairing_specs = list((getattr(aircraft, "spec", None) or {}).get("fairing", []))
    post_fairings = []
    for idx, f in enumerate(fairing_objs):  # drawn only: a blunt end, bump, sensor or detail faired into the skin
        fspec = fairing_specs[idx] if idx < len(fairing_specs) else {}
        mat = _MATERIAL_INDEX.get(str(fspec.get("material", "skin")), SKIN)
        fil = float(fspec["fillet"]) if "fillet" in fspec else 0.25 * min(f.max_width, f.max_height)
        if fspec.get("after_cavities", False):
            post_fairings.append((f, mat, fil))
        else:
            node = loft(f, mat, samples_per_m=spm)
            solid = union([solid, node], fil)
            # Structural body fairings are fixed airframe body, not cut through by adjacent control-surface gaps
            if body_solid is not None:
                body_solid = union([body_solid, node], fil)
    for p in getattr(aircraft, "parts", []):  # a shape's own primitives (Aircraft.shape: a rotorcraft's mast)
        q = dict(p)
        solid = union([solid, q], q.pop("fillet", 0.02))
    if not hasattr(aircraft, "parts"):
        for ps in (getattr(aircraft, "spec", None) or {}).get("part", []):
            q = dict(ps)
            q.pop("name", None)
            q["material"] = _MATERIAL_INDEX.get(str(q.get("material", "skin")), SKIN)
            solid = union([solid, q], float(q.pop("fillet", 0.02)))
    jets, linings = nozzles(aircraft)
    linings = linings + (motor_cavity(aircraft) or [])
    cavities = []
    if jets:
        solid = union([solid] + jets, 0.06)
    clear = petal_clearances(aircraft)
    if clear:  # nothing of the airframe where the petals are, or where they open to
        solid = {"op": "subtract", "k": 0.0, "a": solid, "b": union(clear), "cut_material": DARK}
    paint = nozzle_paint(aircraft)
    if paint:
        solid = painted(solid, paint)
    fuselages = [b for b in structure if b.kind == "fuselage"]
    primary_fuselage = fuselages[0] if fuselages else None
    if canopies:
        canopy_nodes = []
        frame_nodes = []
        for b in canopies:
            fus = primary_fuselage if is_cockpit_canopy(b, aircraft) else None
            canopy_nodes.append(canopy_loft(b, fuselage=fus, material=GLASS, samples_per_m=spm)
                                if fus is not None else loft(b, GLASS, samples_per_m=spm))
            frame_nodes.extend(frames(b, samples_per_m=spm, fuselage=fus))
        solid = union([solid] + canopy_nodes + frame_nodes, 0.0)
    from .gear import bays
    plan = bays(aircraft, solid, foils.entries)  # the skin before the ducts are cut: the doors
    if skin is not None:
        skin.append({"foils": foils.entries, "root": solid})
    if intakes:
        # each duct inside the airframe by a wall at least, but through its mouth: a duct that climbs or swells
        # towards the engine faster than its cowl (the F-15C's rises 0.15 m) would otherwise break out through the
        # skin above it - a ragged dark hole, the mesh still closed; scale wall & mouth to slender intakes (Meteor)
        for (_, duct), b in zip(intakes, intake_bodies):
            wall = max(min(DUCT_WALL, 1.6 * b.lip), 2.5 * h)
            mouth_d = min(DUCT_MOUTH, 0.35 * b.duct)
            inner = {"op": "offset", "r": -wall, "child": solid}
            p, n = b.lip_plane()
            mouth = _behind(p + 1.0 * n, n, 1.0 + mouth_d, bool(b.mirror))
            cavities.append({"op": "intersect", "k": 0.0, "children": [duct, union([inner, mouth])]})
    if cavities:
        solid = {"op": "subtract", "k": 0.01, "a": solid, "b": union(cavities), "cut_material": DARK}
    if linings:  # (the liner its own material, not the dark of a duct's cut)
        solid = {"op": "subtract", "k": 0.01, "a": solid, "b": union(linings)}
        solid = union([solid] + engine_internals(aircraft, h), 0.0)
    if gear is not None:
        gear.extend(plan)
    if plan:
        solid = {"op": "subtract", "k": 0.0, "a": solid, "b": union([p["cut"] for p in plan]), "cut_material": DARK}
    # the weapon bays (shape/bays.py): their cavities, dark; their doors are cut from the skin taken here (model3d)
    from .bays import cavities as weapon_bays
    weapon = weapon_bays(aircraft, DARK)
    if weapon:
        solid = {"op": "subtract", "k": 0.0, "a": solid, "b": union(weapon), "cut_material": DARK}
    # visual details placed inside or across intake mouths / canopies / nose sensors (DSI bumps, shock cones, EOTS, IRST)
    for f, mat, fil in post_fairings:
        fus = primary_fuselage if (mat == GLASS and is_cockpit_canopy(f, aircraft)) else None
        node = canopy_loft(f, fuselage=fus, material=mat, samples_per_m=spm) if fus is not None else loft(f, mat, samples_per_m=spm)
        solid = union([solid, node], fil)
    # each control's cut: its region of its own surface - near the surface
    # only (and its fillets), and never through a body (a boom through a flap)
    cuts = [{"op": "intersect", "k": 0.0, "children": [control_regions(s, c, grow=0.5 * GAP),
                                                       {"op": "offset", "r": 0.15, "child": own[id(s)]}]}
            for s in aircraft.surfaces for c in s.controls + s.leading]
    if cuts and body_solid is not None:
        cuts = [{"op": "subtract", "k": 0.0, "a": c, "b": body_solid} for c in cuts]
    if cuts:
        solid = {"op": "subtract", "k": 0.0, "a": solid, "b": union(cuts), "cut_material": SKIN}
    bays = flap_bays(aircraft, grow=0.5 * GAP)
    if bays:
        if flaps is not None:
            for name, region, _ in flap_bays(aircraft, grow=-0.5 * GAP):
                flaps.append((name, {"cell": h, "error": error or 0.25 * h, "safety": 3.0, "sharp_deg": 48.0,
                                     "max_triangles": 8000, "foils": foils.entries,
                                     "root": {"op": "intersect", "k": 0.0, "children": [solid, region]}}))
        solid = {"op": "subtract", "k": 0.0, "a": solid, "b": union([region for _, region, _ in bays]),
                 "cut_material": METAL}
    default_err = (0.04 * h) if is_missile else (0.25 * h)
    default_tris = 24000 if is_missile else 75000
    spec_err = (getattr(aircraft, "spec", None) or {}).get("model", {}).get("error_m")
    err = error or (float(spec_err) if spec_err is not None else default_err)
    return {"cell": h, "error": err, "safety": 3.0, "sharp_deg": 48.0,
            "max_triangles": int(getattr(aircraft, "triangles", None) or default_tris), "foils": foils.entries, "root": solid}


def control_pieces(aircraft, cell=None, error=None):
    """A scene per control surface and side: (surface, control, side, scene);
    side +1 the defined half (y >= 0), -1 its mirror, 0 a single surface."""
    h = cell or cell_size(aircraft)
    out = []
    for s in aircraft.surfaces:
        for c in s.controls + s.leading:
            foils = Foils()
            if getattr(s, "lattice", None):
                from .lattice import lattice
                wing = lattice(s, CONTROL, mirror=False)
            else:
                wing = union(segments(s, foils, CONTROL, inflate=_surface_inflate(s, h), mirror=False))
            piece = {"op": "intersect", "k": 0.0,
                     "children": [wing, control_regions(s, c, mirror=False, grow=-0.5 * GAP)]}
            sides = (1, -1) if s.mirror else (0,)
            is_missile = getattr(aircraft, "category", "") == "missile"
            has_budget = is_missile and bool(getattr(aircraft, "triangles", None))
            spec_err = (getattr(aircraft, "spec", None) or {}).get("model", {}).get("error_m")
            for side in sides:
                root = piece if side >= 0 else {"op": "reflect", "child": piece}
                if is_missile:
                    ctrl_tris = 2400 if getattr(s, "lattice", None) else (1000 if has_budget else 2000)
                    ctrl_err = error or (max(float(spec_err or 0.0), 0.45 * h) if has_budget else 0.12 * h)
                else:
                    ctrl_tris = 4000
                    ctrl_err = error or 0.12 * h
                out.append((s, c, side, {"cell": h * 0.68, "error": ctrl_err, "safety": 3.0,
                                         "sharp_deg": 48.0, "max_triangles": ctrl_tris, "foils": foils.entries,
                                         "root": root}))
    return out


def hinge_piece(surface, ctrl, side):
    """What model3d.hinge needs of a piece: its hinge line (root to tip, on
    the camber line), a trailing-edge point, its centre and the upper
    surface's normal - mirrored for the left one."""
    def point(eta, frac):
        le, chord, tw, foil = surface.station(eta)
        c, u = surface.frame(eta)
        return le + c * frac * chord + u * foil.camber(frac) * chord, c, u, le, chord
    leading = ctrl.channel == "lef"
    if leading:  # hinged behind the device, the leading edge the part that moves down
        frac0, frac1 = ctrl.chord_fraction(ctrl.eta0), ctrl.chord_fraction(ctrl.eta1)
    else:
        frac0 = ctrl.pivot if ctrl.all_moving else 1.0 - ctrl.chord_fraction(ctrl.eta0)
        frac1 = ctrl.pivot if ctrl.all_moving else 1.0 - ctrl.chord_fraction(ctrl.eta1)
    p0, _, _, _, _ = point(ctrl.eta0, frac0)
    p1, _, _, _, _ = point(ctrl.eta1, frac1)
    em = 0.5 * (ctrl.eta0 + ctrl.eta1)
    fm = 0.5 * (frac0 + frac1)
    centre, c, u, le, chord = point(em, fm)
    te = le if leading else le + c * chord
    piece = {"hinge": (p0, p1), "te": te, "centre": centre, "u": u, "leading": leading,
             "control": (surface.leading if leading else surface.controls).index(ctrl) + 1, "side": 1 if side >= 0 else -1}
    if side < 0:
        flip = np.array([1.0, -1.0, 1.0])
        piece["hinge"] = (p0 * flip, p1 * flip)
        piece["te"], piece["centre"], piece["u"] = te * flip, centre * flip, u * flip
    return piece
