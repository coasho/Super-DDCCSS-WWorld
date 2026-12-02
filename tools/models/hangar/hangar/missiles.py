"""The air-to-air missiles as hangar designs (ADR-30, MS-7e1), written by one rule for every one of them.

    python -m hangar missiles [<name> ...]    writes aircraft/<name>/<name>.toml (+ paint.toml) for each

Each missile's published figures come from its store card (assets/stores/<card>.json): length, diameter, span (tip to
tip across opposite fins) and mass; the design holds them. What no card gives - the nose's shape and length, each
surface's place, chords and sweep, the motor's nozzle and its burn's phases, the CG - is read off photographs and
estimated, the same way for every nation's missiles (docs/hangar.md, Missiles): those numbers are marked assumed in the
file written, with what they were estimated from. The written file is the design's record; this table is how it was
made, so a better source is entered here and the file written again.

A row: the card; the nose (`radome`: a tangent ogive `nose` calibres long; `dome`: an infrared seeker's glass dome on a
cone); an optional step in the body (`step`: where a wider motor section starts, and its diameter); the surface groups
front to back - each `canard`, `wing`, `strake` or `tail`, its root's leading edge `x` (m from the nose), root and tip
chords, and its control: `moving` (all-moving about its spindle), `aileron` (a trailing-edge aileron), `fixed`, or
`lattice` (a grid fin: drawn as a plate until hangar draws lattices); the one group whose tips set the card's span has
`span = true`, the others an exposed semi-span `s` (m); the motor's smoke and phases (s, kN).
"""
import json
import math
import os

from . import pipeline
from .files import open_write

R45 = math.sqrt(0.5)
# An AIM-9's rollerons: wheels some 8 cm across (assumed from photographs). A free-rolling tail's turns: two a kilometre
# (assumed - it is turned by its fins' small cant and the body's roll, not driven; no rate is published)
ROLLERON_RADIUS = 0.04
FREE_ROLL_PER_M = 0.002

US = {"bands": True, "colour": "#c4c8cc"}  # MIL-STD-1168's code: a yellow band (live warhead), a brown one (live motor)
NATO = {"bands": True, "colour": "#c4c8cc"}  # STANAG 2953 follows the same code (assumed for every NATO maker's round)
OTHER = {"bands": False, "colour": "#c4c8cc"}  # no published colour code found: no bands, the same light grey

# name: (card, maker's colours, nose, nose calibres, body extras, surfaces, motor, optional cg_frac / fin_limit_deg)
MISSILES = {
    "aim120c": dict(card="aim-120c", paint=US, nose="radome", cal=2.6, fin_limit_deg=25,
                    surfaces=[dict(role="wing", x=1.52, root=0.42, tip=0.12, s=None, span=True, control="fixed"),
                              dict(role="tail", x=3.30, root=0.30, tip=0.13, s=None, span=True, control="moving")],
                    motor=dict(smoke="reduced", phases=[(3.0, 26.0), (7.5, 7.2)], note="boost-sustain (the card: reduced-smoke HTPB)")),
    "aim120d": dict(card="aim-120d", paint=US, nose="radome", cal=2.6, fin_limit_deg=25,
                    surfaces=[dict(role="wing", x=1.52, root=0.42, tip=0.12, span=True, control="fixed"),
                              dict(role="tail", x=3.30, root=0.30, tip=0.13, span=True, control="moving")],
                    motor=dict(smoke="reduced", phases=[(2.8, 25.0), (15.0, 5.2)], note="the C-7's airframe; extended boost-sustain burn assumed")),
    "aim7m": dict(card="aim-7m", paint=US, nose="radome", cal=3.0, fin_limit_deg=22,
                  surfaces=[dict(role="wing", x=1.30, root=0.62, tip=0.10, span=True, control="moving", pivot=0.5),
                            dict(role="tail", x=3.05, root=0.50, tip=0.18, s=0.30, control="fixed")],
                  motor=dict(smoke="aluminised", phases=[(3.0, 34.0), (9.0, 9.0)], note="the Mk 58's boost and sustain; aluminised (its dense trail in photographs)")),
    "aim9m": dict(card="aim-9m", paint=US, nose="dome", dome=0.36, cg_frac=0.54, fin_limit_deg=25,
                  surfaces=[dict(role="canard", x=0.38, root=0.27, tip=0.03, s=0.13, control="moving", pivot=0.5),
                            dict(role="tail", x=2.38, root=0.40, tip=0.12, span=True, control="fixed", rollerons=True)],
                  motor=dict(smoke="reduced", phases=[(5.0, 8.2)], note="the Mk 36 Mod 11, reduced smoke (the card)")),
    "aim9x": dict(card="aim-9x", paint=US, nose="dome", dome=0.36, cg_frac=0.51, fin_limit_deg=30,
                  surfaces=[dict(role="canard", x=0.42, root=0.12, tip=0.06, s=0.036, control="fixed"),
                            dict(role="tail", x=2.70, root=0.22, tip=0.10, span=True, control="moving")],
                  motor=dict(smoke="reduced", phases=[(5.0, 8.2)], note="the AIM-9M's Mk 36 (the card)")),
    "asraam": dict(card="asraam", paint=NATO, nose="dome", dome=0.40, cg_frac=0.51, fin_limit_deg=30,
                   surfaces=[dict(role="tail", x=2.55, root=0.30, tip=0.15, span=True, control="moving")],
                   motor=dict(smoke="reduced", phases=[(2.0, 16.5), (4.5, 4.2)], note="dual burn (the card); low smoke assumed")),
    "irist": dict(card="iris-t", paint=NATO, nose="dome", dome=0.36, cg_frac=0.52, fin_limit_deg=30,
                  surfaces=[dict(role="strake", x=0.70, root=1.20, tip=1.10, s=0.025, control="fixed"),
                            dict(role="tail", x=2.62, root=0.28, tip=0.15, span=True, control="moving")],
                  motor=dict(smoke="reduced", phases=[(2.5, 13.5), (3.5, 4.5)], note="HTPB boost-sustain (the card); its nozzle's thrust vanes not drawn")),
    "magic2": dict(card="magic-2", paint=NATO, nose="dome", dome=0.36, cg_frac=0.52, fin_limit_deg=25,
                   surfaces=[dict(role="canard", x=0.30, root=0.12, tip=0.04, s=0.07, control="fixed"),
                             dict(role="canard", x=0.45, root=0.20, tip=0.05, s=0.13, control="moving", pivot=0.5),
                             dict(role="tail", x=2.30, root=0.35, tip=0.14, span=True, control="fixed", free_rolling=True)],
                   motor=dict(smoke="reduced", phases=[(2.2, 14.5)], note="single stage (the card); its smoke assumed")),
    "meteor": dict(card="meteor", paint=NATO, nose="radome", cal=2.8, span_m=0.46, cg_frac=0.54, fin_limit_deg=28,
                   surfaces=[dict(role="strake", x=1.35, root=1.75, tip=1.65, s=0.05, control="fixed"),
                             dict(role="tail", x=3.18, root=0.38, tip=0.21, span=True, control="moving")],
                   intakes=dict(x=2.05, end=3.10, w=0.085, h=0.070),
                   motor=dict(smoke="reduced", phases=[(2.5, 29.0), (40.0, 3.3)], exit=0.80,
                              note="the integrated booster, then the ducted rocket throttled (the card); its smoke assumed")),
    "micaem": dict(card="mica-em", paint=NATO, nose="radome", cal=2.6, cg_frac=0.52, fin_limit_deg=28,
                   surfaces=[dict(role="strake", x=0.95, root=1.40, tip=1.30, s=0.06, control="fixed"),
                             dict(role="tail", x=2.75, root=0.28, tip=0.14, span=True, control="moving")],
                   motor=dict(smoke="reduced", phases=[(3.0, 18.0), (6.0, 5.5)], note="boost-sustain solid (the card); its smoke assumed")),
    "micair": dict(card="mica-ir", paint=NATO, nose="dome", dome=0.40, cg_frac=0.52, fin_limit_deg=28,
                   surfaces=[dict(role="strake", x=0.95, root=1.40, tip=1.30, s=0.06, control="fixed"),
                             dict(role="tail", x=2.75, root=0.28, tip=0.14, span=True, control="moving")],
                   motor=dict(smoke="reduced", phases=[(3.0, 18.0), (6.0, 5.5)], note="the MICA EM's airframe and motor")),
    "pl10": dict(card="pl-10", paint=OTHER, nose="dome", dome=0.40, span_m=0.44, cg_frac=0.53, fin_limit_deg=30,
                 surfaces=[dict(role="strake", x=0.75, root=1.55, tip=1.45, s=0.05, control="fixed"),
                           dict(role="tail", x=2.66, root=0.26, tip=0.12, span=True, control="moving")],
                 motor=dict(smoke="reduced", phases=[(2.5, 14.0), (3.5, 4.5)], note="boost-sustain solid (the card); its smoke assumed")),
    "pl12": dict(card="pl-12", paint=OTHER, nose="radome", cal=2.6, cg_frac=0.51, fin_limit_deg=25,
                 surfaces=[dict(role="wing", x=1.70, root=0.45, tip=0.12, span=True, control="fixed"),
                           dict(role="tail", x=3.50, root=0.34, tip=0.15, span=True, control="moving")],
                 motor=dict(smoke="reduced", phases=[(3.0, 29.0), (8.0, 7.8)], note="dual thrust (the card); its smoke assumed")),
    "pl15": dict(card="pl-15", paint=OTHER, nose="radome", cal=2.8, span_m=0.45, cg_frac=0.48, fin_limit_deg=28,
                 surfaces=[dict(role="tail", x=3.58, root=0.38, tip=0.18, span=True, control="moving")],
                 parts=[
                     dict(name="mid-body wing upper", prim="plate", mirror=True, fillet=0.008,
                          note="cropped cruciform mid-body wings (photographs; visual plate only)",
                          origin=[1.66, 0.0, 0.0],
                          axes=[[1.0, 0.0, 0.0], [0.0, R45, R45]],
                          outline=[[0.0, 0.045], [0.32, 0.218], [0.70, 0.218], [0.70, 0.045]],
                          thickness=0.012, round=0.003),
                     dict(name="mid-body wing lower", prim="plate", mirror=True, fillet=0.008,
                          origin=[1.66, 0.0, 0.0],
                          axes=[[1.0, 0.0, 0.0], [0.0, R45, -R45]],
                          outline=[[0.0, 0.045], [0.32, 0.218], [0.70, 0.218], [0.70, 0.045]],
                          thickness=0.012, round=0.003),
                 ],
                 motor=dict(smoke="reduced", phases=[(4.5, 32.0), (14.0, 0.0), (6.0, 14.5)], note="dual pulse (the card): a coast between")),
    "pl8": dict(card="pl-8", paint=OTHER, nose="dome", dome=0.36, cg_frac=0.55, fin_limit_deg=28,
                surfaces=[dict(role="canard", x=0.30, root=0.12, tip=0.04, s=0.06, control="fixed"),
                          dict(role="canard", x=0.45, root=0.30, tip=0.06, s=0.13, control="moving", pivot=0.5),
                          dict(role="tail", x=2.20, root=0.62, tip=0.20, span=True, control="aileron")],
                motor=dict(smoke="reduced", phases=[(3.0, 22.0), (2.5, 5.0)], note="boost-sustain solid (the card); its smoke assumed")),
    "r27r": dict(card="r-27r", paint=OTHER, nose="radome", cal=2.4, cg_frac=0.46, fin_limit_deg=24,
                 surfaces=[dict(role="canard", x=0.70, root=0.20, tip=0.08, s=0.085, control="fixed"),
                           dict(role="wing", x=1.70, root=0.25, tip=0.55, tip_x=1.55, span=True, control="moving", pivot=0.5),
                           dict(role="tail", x=3.55, root=0.48, tip=0.20, s=0.235, control="aileron")],
                 motor=dict(smoke="aluminised", phases=[(3.5, 42.0), (6.5, 12.0)], note="boost-sustain solid; aluminised assumed from its trail in photographs")),
    "r27t": dict(card="r-27t", paint=OTHER, nose="dome", dome=0.45, cg_frac=0.45, fin_limit_deg=24,
                 surfaces=[dict(role="canard", x=0.42, root=0.20, tip=0.08, s=0.085, control="fixed"),
                           dict(role="wing", x=1.42, root=0.25, tip=0.55, tip_x=1.27, span=True, control="moving", pivot=0.5),
                           dict(role="tail", x=3.27, root=0.48, tip=0.20, s=0.235, control="aileron")],
                 motor=dict(smoke="aluminised", phases=[(3.5, 42.0), (6.5, 12.0)], note="the R-27R's motor")),
    "r27er": dict(card="r-27er", paint=OTHER, nose="radome", cal=2.4, step=dict(x=1.95, d=0.26), front_d=0.23, cg_frac=0.45, fin_limit_deg=24,
                  surfaces=[dict(role="canard", x=0.70, root=0.20, tip=0.08, s=0.085, control="fixed"),
                            dict(role="wing", x=1.70, root=0.25, tip=0.55, tip_x=1.55, span=True, control="moving", pivot=0.5),
                            dict(role="tail", x=4.15, root=0.58, tip=0.26, s=0.27, control="aileron")],
                  motor=dict(smoke="aluminised", phases=[(3.5, 52.0), (9.5, 14.5)], note="dual mode, 260 mm (the card)")),
    "r27et": dict(card="r-27et", paint=OTHER, nose="dome", dome=0.45, step=dict(x=1.67, d=0.26), front_d=0.23, cg_frac=0.44, fin_limit_deg=24,
                  surfaces=[dict(role="canard", x=0.42, root=0.20, tip=0.08, s=0.085, control="fixed"),
                            dict(role="wing", x=1.42, root=0.25, tip=0.55, tip_x=1.27, span=True, control="moving", pivot=0.5),
                            dict(role="tail", x=3.86, root=0.58, tip=0.26, s=0.27, control="aileron")],
                  motor=dict(smoke="aluminised", phases=[(3.5, 52.0), (9.5, 14.5)], note="the R-27ER's motor")),
    "r37m": dict(card="r-37m", paint=OTHER, nose="radome", cal=3.6, cg_frac=0.52, fin_limit_deg=26,
                 surfaces=[dict(role="strake", x=1.55, root=1.70, tip=1.60, s=0.03, control="fixed"),
                           dict(role="tail", x=3.40, root=0.58, tip=0.28, span=True, control="moving")],
                 motor=dict(smoke="aluminised", phases=[(7.0, 74.0), (18.0, 0.0), (11.5, 23.0)], note="dual pulse (the card); aluminised composite assumed")),
    "r60m": dict(card="r-60m", paint=OTHER, nose="dome", dome=0.40, fin_limit_deg=25,
                 surfaces=[dict(role="canard", x=0.20, root=0.08, tip=0.03, s=0.03, control="fixed"),
                           dict(role="canard", x=0.33, root=0.15, tip=0.04, s=0.065, control="moving", pivot=0.5),
                           dict(role="tail", x=1.75, root=0.30, tip=0.10, span=True, control="fixed")],
                 motor=dict(smoke="reduced", phases=[(2.8, 7.0)], note="solid (the card); its smoke assumed")),
    "r73": dict(card="r-73", paint=OTHER, nose="dome", dome=0.40, cg_frac=0.43, fin_limit_deg=28,
                surfaces=[dict(role="canard", x=0.25, root=0.10, tip=0.04, s=0.04, control="fixed"),
                          dict(role="canard", x=0.40, root=0.19, tip=0.06, s=0.11, control="moving", pivot=0.5),
                          dict(role="tail", x=2.40, root=0.45, tip=0.15, span=True, control="aileron")],
                motor=dict(smoke="aluminised", phases=[(3.0, 11.5), (3.5, 4.0)], note="boost-sustain solid (the card); aluminised assumed from its trail in photographs")),
    # K-77M/Izd.180 conventional fins: https://odin.t2com.army.mil/WEG/Asset/70822f0f2e8de125f5a54a9c42a022ba
    "r77m": dict(card="r-77m", paint=OTHER, nose="radome", cal=2.6, span_m=0.58, cg_frac=0.51, fin_limit_deg=26,
                 surfaces=[dict(role="strake", x=1.40, root=1.35, tip=1.25, s=0.04, control="fixed"),
                           dict(role="tail", x=3.32, root=0.34, tip=0.16, span=True, control="moving")],
                 motor=dict(smoke="reduced", phases=[(3.8, 25.0), (14.0, 0.0), (8.0, 11.5)], note="dual pulse (the card); its smoke assumed")),
    # (its wings' root 0.95 m: a 1.10 m root swept 77 deg met the body in an edge the mesher left open)
    "super530d": dict(card="super-530d", paint=NATO, nose="radome", cal=2.4, cg_frac=0.47, fin_limit_deg=25,
                      surfaces=[dict(role="wing", x=1.70, root=0.95, tip=0.35, span=True, control="fixed"),
                                dict(role="tail", x=3.22, root=0.40, tip=0.20, s=0.17, control="moving")],
                      motor=dict(smoke="aluminised", phases=[(2.5, 65.0), (5.0, 16.0)], note="boost-sustain assumed; aluminised assumed from its trail in photographs")),
}


# Per-design visual mesh budgets (B-48): body triangle target and decimation tolerance (m) in [model].
# Keeps every missile crisp on its fins, seeker dome and intakes while cutting redundant 32k-89k tessellation.
MODEL_BUDGETS = {
    "aim120c":   (10000, 0.0014),
    "aim120d":   (10000, 0.0014),
    "aim7m":     (10000, 0.0014),
    "aim9m":     (10000, 0.0014),
    "aim9x":     (8000,  0.0012),
    "asraam":    (8000,  0.0012),
    "irist":     (8000,  0.0012),
    "magic2":    (10000, 0.0014),
    "meteor":    (12000, 0.0016),
    "micaem":    (8000,  0.0012),
    "micair":    (8000,  0.0012),
    "pl10":      (8000,  0.0012),
    "pl12":      (10000, 0.0014),
    "pl15":      (8000,  0.0012),
    "pl8":       (12000, 0.0018),
    "r27er":     (12000, 0.0016),
    "r27et":     (12000, 0.0016),
    "r27r":      (12000, 0.0016),
    "r27t":      (12000, 0.0016),
    "r37m":      (8000,  0.0012),
    "r60m":      (8000,  0.0012),
    "r73":       (12000, 0.0016),
    "r77m":      (8000,  0.0012),
    "super530d": (10000, 0.0014),
}


def _card(card_id):
    with open(os.path.join(pipeline.repo_root(), "assets", "stores", card_id + ".json"), encoding="utf-8") as f:
        return json.load(f)


def _f(v):
    return ("%.4f" % v).rstrip("0").rstrip(".") if abs(v) > 1e-12 else "0.0"


def _station(x, r, n=2.0):
    return "  { x = %s, w = %s, top = %s, bottom = %s, n = %s }," % (_f(x), _f(2 * r), _f(r), _f(-r), _f(n))


def _body(row, L, D):
    """The body's stations: the nose (an ogive radome, or a cone under an infrared dome), the cylinder (and a wider
    motor section where the row has a step), the boattail over the nozzle."""
    R = 0.5 * (row.get("front_d") or D)
    rows = []
    if row["nose"] == "radome":
        ln = row["cal"] * 2.0 * R
        rho = (R * R + ln * ln) / (2.0 * R)  # a tangent ogive
        for f in (0.0, 0.03, 0.08, 0.16, 0.28, 0.42, 0.6, 0.8, 1.0):
            x = f * ln
            rows.append((x, max(0.0, math.sqrt(max(rho * rho - (ln - x) ** 2, 0.0)) + R - rho)))
    else:
        rd = row["dome"] * R
        lc = 2.2 * R  # the seeker's cone behind the dome
        rows += [(0.45 * rd, 0.80 * rd), (rd, 0.97 * rd)]
        for f in (0.0, 0.5, 1.0):
            x = rd + f * lc
            rows.append((x, rd + (R - rd) * (f if f < 1.0 else 1.0) ** 0.8))
    step = row.get("step")
    tail_r = 0.5 * D
    if step:
        rows += [(step["x"] - 0.12, R), (step["x"], 0.5 * step["d"])]
    end = L - 0.6 * D
    rows += [(end, tail_r), (L, 0.80 * tail_r)]
    out, last = [], -1.0
    for x, r in rows:
        if x > last + 1e-4:
            out.append((x, r))
            last = x
    return out


def _radius(body, x):
    xs = [p[0] for p in body]
    rs = [p[1] for p in body]
    if x <= xs[0]:
        return rs[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            return rs[i - 1] + (rs[i] - rs[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1])
    return rs[-1]


def design(name):
    row = MISSILES[name]
    card = _card(row["card"])
    par = card["parameters"]
    L, D, M = par["length_m"]["value"], par["diameter_m"]["value"], par["mass_kg"]["value"]
    span = par["span_m"]["value"] if "span_m" in par else row["span_m"]
    span_src = "the card" if "span_m" in par else "assumed from photographs (the card has none)"
    body = _body(row, L, D)
    lines = ["# %s, built by hangar from public data (ADR-30, MS-7e1) - written by `python -m hangar missiles %s`" % (card["designation"], name),
             "# (tools/hangar/hangar/missiles.py), one rule for every missile: edit the table there and write it again.",
             "#",
             "# Frame: metres, x aft from the nose's tip, y right, z up from the body's axis. The card (assets/stores/%s.json)" % row["card"],
             "# holds the published figures: length %s m, diameter %s m, mass %s kg; span %s m (%s), tip to tip across" % (_f(L), _f(D), _f(M), _f(span), span_src),
             "# opposite fins. Its surfaces fly in an X, 45 deg from the vertical, as it hangs on its launcher (assumed for all).",
             "# Assumed from photographs, the same way for every missile: the nose's shape and length, each surface's place,",
             "# chords and sweep, the motor's nozzle and burn, the CG. They only shape the picture until the aero stage runs.",
             "",
             "[aircraft]",
             'name = "%s"' % name,
             'description = "%s (hangar build)"' % card["designation"],
             'category = "missile"',
             'card = "%s"             # its store card: the published figures this design holds' % row["card"],
             "",
             "[analysis]",
             "max_mach = 5.0 # Retains the former store table Mach domain.",
             "speed = 900.0                # m/s: the Reynolds numbers (Mach 3 at altitude) - assumed",
             ""]
    model_lines = ["[model]"]
    if row.get("cell"):
        model_lines.append("cell_m = %s               # the mesher's cell: its lattice fins' walls a few of them thick" % _f(row["cell"]))
    budget_tris, budget_err = MODEL_BUDGETS[name]
    model_lines.append("triangles = %d             # per-design body triangle budget (B-48)" % budget_tris)
    model_lines.append("error_m = %s               # decimation tolerance (m) preserving fin and dome profiles" % _f(budget_err))
    lines += model_lines + [""]
    if row["nose"] == "dome":
        R = 0.5 * (row.get("front_d") or D)
        rd = row["dome"] * R
        lines += ["# The infrared seeker's glass dome (%.0f %% of the body's radius - assumed), on its cone" % (100 * row["dome"]),
                  "[[body]]", 'name = "canopy seeker dome"', 'kind = "pod"', "stations = [",
                  _station(0.0, 0.0), _station(0.25 * rd, 0.66 * rd), _station(0.6 * rd, 0.92 * rd), _station(rd, rd), _station(1.4 * rd, rd),
                  "]", ""]
    lines += ["# The body: %s, the cylinder%s, a boattail over the nozzle (assumed)" % (
        "an ogive radome %.1f calibres long" % row["cal"] if row["nose"] == "radome" else "the seeker's cone",
        ", a wider motor section from x %.2f m (the card's diameter is the motor's)" % row["step"]["x"] if row.get("step") else ""),
              "[[body]]", 'name = "body"', 'kind = "fuselage"', "stations = ["]
    lines += [_station(x, r) for x, r in body] + ["]", ""]
    if row.get("intakes"):
        it = row["intakes"]
        r = _radius(body, it["x"])
        yc, zc = (r + 0.2 * it["w"]) * R45, -(r + 0.2 * it["w"]) * R45
        lines += ["# The ducted rocket's two air intakes, low on either side (their place and size assumed from photographs)",
                  "[[intake]]", 'name = "intake"', "mirror = true", "lip = 0.006", "duct = 0.4", "stations = ["]
        for x, f in ((it["x"], 1.0), (it["x"] + 0.25, 1.0), (it["end"] - 0.25, 0.9), (it["end"], 0.25)):
            lines.append("  { x = %s, y = %s, w = %s, top = %s, bottom = %s, n = 2.4 }," % (
                _f(x), _f(yc), _f(f * it["w"]), _f(zc + 0.5 * f * it["h"]), _f(zc - 0.5 * f * it["h"])))
        lines += ["]", ""]
    for k, g in enumerate(row["surfaces"]):
        r = _radius(body, g["x"] + 0.5 * g["root"])
        s = (0.5 * span - r) if g.get("span") else g["s"]
        tip_le = g.get("tip_x", g["x"] + g["root"] - g["tip"])  # the trailing edge straight across, unless given
        label = {"canard": "canards", "wing": "wings", "strake": "strakes", "tail": "tail fins"}[g["role"]]
        what = {"moving": "all-moving about their spindles", "aileron": "fixed, with ailerons along their trailing edges",
                "fixed": "fixed", "lattice": "lattice (grid) fins, all-moving, %s m wide, %d cells across" % (
                    _f(g.get("width", 0.0)), g.get("cells", 3))}[g["control"]]
        extra = []
        if g.get("rollerons"):
            extra.append("their tips' rollerons, %s m across, spun by the airstream" % _f(2 * ROLLERON_RADIUS))
        if g.get("free_rolling"):
            extra.append("free to roll on their bearing ring, %s turns per km flown" % _f(1000 * FREE_ROLL_PER_M))
        lines.append("# The %s: %s%s; root chord %s m, tip %s m, %s m out from the body%s (assumed from photographs)" % (
            label, what, "; " + ", ".join(extra) if extra else "", _f(g["root"]), _f(g["tip"]), _f(s),
            ", their tips across the card's span" if g.get("span") else ""))
        for side, sz in (("upper", 1.0), ("lower", -1.0)):
            r0 = 0.97 * r
            lines += ["[[surface]]", 'name = "%s %s"' % (label[:-1] if label.endswith("s") else label, side), 'kind = "fin"', "mirror = true",
                      'airfoil = "%s"' % ("plate" if g["role"] == "strake" or g["control"] == "lattice" else "biconvex4"), "sections = [",
                      "  { le = [%s, %s, %s], chord = %s }," % (_f(g["x"]), _f(r0 * R45), _f(sz * r0 * R45), _f(g["root"])),
                      "  { le = [%s, %s, %s], chord = %s }," % (_f(tip_le), _f((r + s) * R45), _f(sz * (r + s) * R45), _f(g["tip"])),
                      "]"]
            if g["control"] == "lattice":
                lines.append("lattice = { width = %s, cells = %d }" % (_f(g["width"]), g.get("cells", 3)))
            if g.get("rollerons"):
                lines.append("rolleron = { radius = %s, version = 1, capture-area-m2 = 0.0008, wheel-inertia-kg-m2 = 0.00002, wheel-drive-coefficient = 0.2, free-spin-ratio = 0.6, wheel-drag-coefficient = 0.08, bearing-damping-nms = 0.00002, hinge-inertia-kg-m2 = 0.0001, hinge-stiffness-nm-rad = 0.04, hinge-damping-nms-rad = 0.02, hinge-aerodynamic-method = 1, rate-rad-s = 10.0 }" % _f(ROLLERON_RADIUS))
                lines += ["# Passive physical patch; generic uncertain mechanics, not measured AIM-9M constants.",
                          'controls = [{ name = "passive rolleron %s", channel = "aileron", span = [0.72, 1.0], chord_fraction = 0.5, limits = [-12, 12] }]' % side]
            if g.get("free_rolling"):
                lines.append("free_rolling = { turns_per_m = %s }" % _f(FREE_ROLL_PER_M))
            if g["control"] in ("moving", "lattice"):
                canard = g["role"] == "canard"
                mix = "{ rudder = -1.0 }" if canard else "{ rudder = 1.0, aileron = 1.0 }"
                flim = _f(row.get("fin_limit_deg", 20))
                lines += ["controls = [",
                          '  { name = "%s %s", channel = "elevator"%s, mix = %s, span = [0.0, 1.0], chord_fraction = 1.0, pivot = %s, limits = [-%s, %s] },' % (
                              label[:-1], side, ", gain = -1.0" if canard else "", mix, _f(g.get("pivot", 0.45)), flim, flim),
                          "]"]
            elif g["control"] == "aileron":
                lines += ["controls = [",
                          '  { name = "aileron %s", channel = "aileron", span = [0.05, 0.95], chord_fraction = 0.3, limits = [-20, 20] },' % side,
                          "]"]
            lines.append("")
    for fl in row.get("fairings", ()):
        if fl.get("note"):
            lines.append("# " + fl["note"])
        lines += ["[[fairing]]", 'name = "%s"' % fl["name"], 'kind = "%s"' % fl.get("kind", "pod")]
        if fl.get("mirror"):
            lines.append("mirror = true")
        if "fillet" in fl:
            lines.append("fillet = %s" % _f(fl["fillet"]))
        if fl.get("material"):
            lines.append('material = "%s"' % fl["material"])
        if fl.get("after_cavities"):
            lines.append("after_cavities = true")
        lines.append("stations = [")
        for st in fl["stations"]:
            parts = ["x = %s" % _f(st["x"])]
            if "y" in st:
                parts.append("y = %s" % _f(st["y"]))
            parts += ["w = %s" % _f(st["w"]), "top = %s" % _f(st["top"]), "bottom = %s" % _f(st["bottom"])]
            if "n" in st:
                parts.append("n = %s" % _f(st["n"]))
            if "lean" in st:
                parts.append("lean = %s" % _f(st["lean"]))
            lines.append("  { %s }," % ", ".join(parts))
        lines += ["]", ""]
    for pt in row.get("parts", ()):
        if pt.get("note"):
            lines.append("# " + pt["note"])
        lines += ["[[part]]", 'name = "%s"' % pt["name"], 'prim = "%s"' % pt["prim"]]
        if pt.get("mirror"):
            lines.append("mirror = true")
        if "fillet" in pt:
            lines.append("fillet = %s" % _f(pt["fillet"]))
        if pt.get("material"):
            lines.append('material = "%s"' % pt["material"])
        if "origin" in pt:
            lines.append("origin = [%s]" % ", ".join(_f(v) for v in pt["origin"]))
        if "axes" in pt:
            lines.append("axes = [%s]" % ", ".join("[" + ", ".join(_f(v) for v in ax) + "]" for ax in pt["axes"]))
        if "outline" in pt:
            lines.append("outline = [%s]" % ", ".join("[" + ", ".join(_f(v) for v in q) + "]" for q in pt["outline"]))
        if "thickness" in pt:
            lines.append("thickness = %s" % _f(pt["thickness"]))
        if "round" in pt:
            lines.append("round = %s" % _f(pt["round"]))
        lines.append("")
    m = row["motor"]
    re = 0.5 * m.get("exit", 0.65) * 0.80 * D
    from . import components
    legacy_motor = {"exit": [float(_f(L)), 0.0, 0.0], "exit_diameter": float(_f(2*re)),
        "throat_diameter": float(_f(.9*re)), "cone_length": float(_f(1.1*re*2)), "smoke": m["smoke"],
        "phase": [{"duration_s": float(_f(d)), "thrust_kn": float(_f(t))} for d,t in m["phases"]]}
    selected_motor, _ = components.motor(card, {"motor": legacy_motor})
    chosen = selected_motor["motor"]
    def configured_number(value):
        rounded = _f(value)
        return rounded if float(rounded)==value else "%.17g" % value
    lines += ["# The rocket motor: %s. Its nozzle in the boattail, its exit %.0f %% of the base and its burn's phases assumed" % (m["note"], 100 * m.get("exit", 0.65)),
              "# (none published): only what a replay shows the plume with until a flight model burns it.",
              "[motor]", "exit = [%s]" % ", ".join(configured_number(v) for v in chosen["exit"]),
              "exit_diameter = %s" % configured_number(chosen["exit_diameter"]),
              "throat_diameter = %s" % configured_number(chosen["throat_diameter"]),
              "cone_length = %s" % configured_number(chosen["cone_length"]), 'smoke = "%s"' % chosen["smoke"]]
    if chosen.get('kind')=='ducted_rocket':lines.append('kind = "ducted_rocket"')
    for phase in chosen["phase"]:
        lines += ["[[motor.phase]]", "duration_s = %s" % configured_number(phase["duration_s"]),
                  "thrust_kn = %s" % configured_number(phase["thrust_kn"])]
    cg_frac = row.get("cg_frac", 0.5)
    cg_x = cg_frac * L
    lines += ["",
              "[mass]",
              "empty = %s                 # kg, the card, motor full" % _f(M),
              "empty_cg = [%s, 0.0, 0.0]  # assumed: %.0f %% along" % (_f(cg_x), 100.0 * cg_frac),
              'gyration_reference = "body-length-v1"',
              "gyration = [%s, 0.289, 0.289]  # radii of gyration over length - assumed (a slender rod's: L/sqrt(12))" % _f(0.35 * D / L),
              "",
              "[dimensions]                  # the card: the span tip to tip across opposite fins",
              "length = %s" % _f(L)]
    if "span_m" in par:
        lines.append("span = %s" % _f(span))
    lines += ['', '# Derived normalization only; this does not add a physical wing.',
              '[reference]', 'area = %.17g'%(math.pi*(D/2)**2),
              'span = %.17g'%D, 'chord = %.17g'%D,
              'aero_point = [%s, 0.0, 0.0]'%str(float(_f(cg_x)))]
    from .integration import source_options
    options=source_options(os.path.join(pipeline.repo_root(),'aircraft',name,name+'.toml'))
    return "\n".join(lines) + "\n"+options, _paint(row, card, body, L)


def _paint(row, card, body, L):
    p = row["paint"]
    lines = ["# %s's paint, by one rule for every missile (tools/hangar/hangar/missiles.py): light grey overall; %s" % (
        card["designation"], "a radar seeker's radome a lighter grey" if row["nose"] == "radome" else "the seeker's dome glass"),
             "# %s" % ("a yellow band on the warhead (a live round) and a brown one on the motor - the maker's colour code"
                       " (MIL-STD-1168, STANAG 2953); the bands' places assumed" if p["bands"] else
                       "no bands: no published colour code for its maker's munitions was found"),
             "[paint]", 'scheme = "single"', 'colours = ["%s"]' % p["colour"]]
    if row["nose"] == "radome":
        lines += ['radome = "#d8dadc"', "radome_x = %s" % _f(row["cal"] * (row.get("front_d") or card["parameters"]["diameter_m"]["value"]))]
    if p["bands"]:
        x1 = 0.34 * L
        x2 = 0.63 * L
        lines += ["bands = [", '  { x = [%s, %s], colour = "#c8a020" },' % (_f(x1), _f(x1 + 0.05)),
                  '  { x = [%s, %s], colour = "#6b4a2b" },' % (_f(x2), _f(x2 + 0.05)), "]"]
    lines += ["panel_lines = 0.0", "wear = 0.03", "gloss = 0.3"]
    return "\n".join(lines) + "\n"


def write(name):
    toml, paint = design(name)
    d = os.path.join(pipeline.repo_root(), "aircraft", name)
    os.makedirs(d, exist_ok=True)
    for fn, text in ((name + ".toml", toml), ("paint.toml", paint)):
        with open_write(os.path.join(d, fn), "w", encoding="utf-8", newline="\n") as f:
            f.write(text)
    return os.path.join(d, name + ".toml")


def main(argv):
    for name in argv or sorted(MISSILES):
        if name not in MISSILES:
            raise SystemExit("%s: not a missile in hangar/missiles.py (%s)" % (name, ", ".join(sorted(MISSILES))))
        print(write(name))
    return 0
