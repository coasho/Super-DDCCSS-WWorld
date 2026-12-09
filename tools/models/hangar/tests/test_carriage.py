"""The carriage on the stations (hangar/carriage.py): the stations read from the store-station card, sized for what the
loadouts put there; a pylon reaching up to the skin, a rack filling a tight gap, nothing under a wingtip's own launcher
or in a bay; the stations' lines in the manifest."""
import os
import unittest

import numpy as np

from hangar import carriage, pipeline
from hangar.geometry.aircraft import Aircraft


def _design(name):
    return Aircraft.load(os.path.join(pipeline.repo_root(), "aircraft", name, name + ".toml"))


def _plate(z, half=50.0):
    """A horizontal square of skin at height z (two triangles)."""
    p = np.array([[-half, -half, z], [half, -half, z], [half, half, z], [-half, half, z]], float)
    return p, np.array([[0, 1, 2], [0, 2, 3]])


class Carriage(unittest.TestCase):
    def test_stations_from_the_card(self):
        st = {s["number"]: s for s in carriage.stations(_design("f16c"))}
        self.assertEqual(sorted(st), list(range(1, 10)))
        # the loadouts put AIM-120Cs on the wingtips and stations 3 and 7, AIM-9Xs on 2 and 8: rails sized for them
        self.assertEqual(st[9]["kind"], "rail")
        self.assertAlmostEqual(st[9]["length"], 3.66, places=2)
        self.assertAlmostEqual(st[2]["length"], 3.018, places=3)
        self.assertEqual(st[5]["kind"], "ejector")  # the centreline's rack (a Mk 82's, the loadouts')
        self.assertFalse(any(s["bay"] for s in st.values()))
        # body axes from the CG into the design frame: x aft, z up
        self.assertAlmostEqual(st[9]["at"][1], 4.75)
        bays = [s for s in carriage.stations(_design("f22a")) if s["bay"]]
        self.assertEqual(len(bays), 8)  # the F-22A's main and side bays

    def test_directional_load(self):
        # what its stores take from an aircraft's weathercock stability at the most (the control law is sized for it:
        # fcs.design_point). A Gripen's three 1,100 l tanks alone: -2 x 1.111 m^3 each of Munk's couple, and their small
        # fins' side force about the CG; with its pod and missiles some -7.5 m^3 - 0.03 /rad of Cn_beta on its 30 m^2
        # and 8.4 m, what the law's stiffness is. An F-22A's missiles are in its bays (none of them counted): its two
        # 600 gal tanks under its wings are. No loadouts: none.
        gripen = carriage.directional_load(_design("gripen"))
        self.assertLess(gripen, -6.5)
        self.assertGreater(gripen, -9.0)
        a = _design("gripen")
        self.assertAlmostEqual(gripen / (a.S * a.b), -0.03, delta=0.008)
        f22 = carriage.directional_load(_design("f22a"))
        self.assertLess(f22, -10.0)
        self.assertGreater(f22, -25.0)
        self.assertEqual(carriage.directional_load(_design("c172")), 0.0)
        # nothing that steadies it is counted (a store it may not be carrying): never positive
        for name in ("f16c", "mig29a", "a10c", "c17a"):
            self.assertLessEqual(carriage.directional_load(_design(name)), 0.0, name)

    def test_common_store_yaw_load_uses_force_arm_and_ignores_legacy_scalars(self):
        import copy
        store=carriage._store_card('aim-120c')
        base=carriage._yaw_gradient(store,[0.,0.,0.],.3,0.)
        forward=carriage._yaw_gradient(store,[2.,0.,0.],.3,0.)
        self.assertNotEqual(base,0.)
        self.assertNotEqual(forward,base)
        changed=copy.deepcopy(store)
        for key in ('munk_volume_m3','side_slope_m2','side_arm_m'):
            changed['parameters'][key]={'value':1.e12}
        self.assertEqual(carriage._yaw_gradient(changed,[2.,0.,0.],.3,0.),forward)

    def test_skin_above(self):
        p, t = _plate(2.0)
        self.assertAlmostEqual(carriage._skin_above(p, t, 0.0, 0.0, 1.0), 2.0)
        self.assertIsNone(carriage._skin_above(p, t, 0.0, 0.0, 2.5))  # above it
        self.assertIsNone(carriage._skin_above(p, t, 80.0, 0.0, 1.0))  # beside it

    def test_parts_reach_the_skin(self):
        a = _design("f16c")
        st = {s["number"]: s for s in carriage.stations(a)}
        # the wing's underside 0.6 m above station 3's missile's top: a rail and a pylon up into it
        top = st[3]["at"][2] + 0.5 * st[3]["diameter"]
        p, t = _plate(top + 0.6)
        pieces = dict(carriage.parts(a, p, t))
        self.assertEqual(len(pieces[3]), 2)
        pylon = pieces[3][1][0]
        self.assertAlmostEqual(pylon[:, 2].max(), top + 0.6 + carriage.EMBED, places=6)
        self.assertAlmostEqual(pieces[3][0][0][:, 2].min(), top, places=6)  # the rail on the missile's top
        # close above: a wingtip's rail is the airframe's own (nothing), a rack fills the gap
        p, t = _plate(top + 0.05)
        pieces = dict(carriage.parts(a, p, t))
        self.assertNotIn(3, pieces)  # station 3 sized for an AIM-120C: a rail
        top5 = st[5]["at"][2] + 0.5 * st[5]["diameter"]
        p, t = _plate(top5 + 0.10)
        pieces = dict(carriage.parts(a, p, t))
        self.assertEqual(len(pieces[5]), 1)
        self.assertAlmostEqual(pieces[5][0][0][:, 2].max(), top5 + 0.10 + carriage.EMBED, places=6)

    def test_station_lines(self):
        a = _design("f16c")
        from hangar.mass import MassModel
        lines = carriage.station_lines(a, MassModel(a).empty()["cg"])
        rows = [ln.split() for ln in lines if ln.startswith("station ")]
        self.assertEqual(len(rows), 9)
        nine = next(r for r in rows if r[1] == "9")
        self.assertEqual([float(v) for v in nine[2:5]], [-1.758, 4.75, -0.0])  # the card's place, body axes
        self.assertEqual(nine[5], "0")

    def test_fixed_wing_wingtip_never_spawns_rotorcraft_esss(self):
        # Vertical fuselage wall inboard of the wingtip (no wing directly over the outboard missile):
        # fixed-wing aircraft must never fall back to the helicopter ESSS stub-wing + diagonal strut.
        wall_v = np.array([
            [5.0, 0.8, -1.5], [18.0, 0.8, -1.5], [18.0, 0.8, 1.5], [5.0, 0.8, 1.5],
            [5.0, -0.8, -1.5], [18.0, -0.8, -1.5], [18.0, -0.8, 1.5], [5.0, -0.8, 1.5],
        ], float)
        wall_t = np.array([[0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6]])
        for name, tips in (("f16c", (1, 9)), ("fa18c", (1, 9)), ("gripen", (1, 8)), ("rafale", (1, 14)), ("su27s", (1, 10))):
            pieces = dict(carriage.parts(_design(name), wall_v, wall_t))
            for tip in tips:
                self.assertNotIn(tip, pieces, f"{name} wingtip station {tip} wrongly generated ESSS carriage")

    def test_rotorcraft_outboard_station_preserves_esss_stub_wing(self):
        import tomllib
        uh60_path = os.path.join(pipeline.repo_root(), "aircraft", "uh60", "uh60.toml")
        with open(uh60_path, "rb") as f:
            spec = tomllib.load(f)
        uh60 = type("Rotorcraft", (), {"dir": os.path.dirname(uh60_path), "spec": spec, "name": "uh60"})()
        st = carriage.stations(uh60)
        z_lo = min(s["at"][2] for s in st) - 1.5
        z_hi = max(s["at"][2] for s in st) + 1.5
        wall_v = np.array([
            [4.0, 0.9, z_lo], [14.0, 0.9, z_lo], [14.0, 0.9, z_hi], [4.0, 0.9, z_hi],
            [4.0, -0.9, z_lo], [14.0, -0.9, z_lo], [14.0, -0.9, z_hi], [4.0, -0.9, z_hi],
        ], float)
        wall_t = np.array([[0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6]])
        pieces = dict(carriage.parts(uh60, wall_v, wall_t))
        for st_num in (1, 2, 3, 4):
            self.assertIn(st_num, pieces, f"UH-60 ESSS station {st_num} missing")
            self.assertGreaterEqual(len(pieces[st_num]), 3)

    def test_closed_belly_station_never_pierces_dorsal_roof(self):
        # Closed fuselage slab from z = -1.0 (belly, nz=-1) to z = +0.8 (dorsal roof, nz=+1).
        # F/A-18C station 5 sits at z_top ~ -0.918 (slightly inside belly z = -0.94):
        # carriage must emit a compact flush rack, never a pylon stabbing out the dorsal spine.
        a = _design("fa18c")
        st = {s["number"]: s for s in carriage.stations(a)}
        top5 = st[5]["at"][2] + 0.5 * st[5]["diameter"]
        z_bot, z_roof = top5 - 0.02, top5 + 1.80
        half = 50.0
        p = np.array([
            [-half, -half, z_bot], [half, -half, z_bot], [half, half, z_bot], [-half, half, z_bot],
            [-half, -half, z_roof], [half, -half, z_roof], [half, half, z_roof], [-half, half, z_roof],
        ], float)
        # Bottom face normal -z (CW viewed from +z), top face normal +z (CCW viewed from +z)
        t = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7]])
        pieces = dict(carriage.parts(a, p, t))
        self.assertIn(5, pieces)
        z_max = max(float(v[:, 2].max()) for v, _ in pieces[5])
        self.assertLess(z_max, z_roof - 0.10, f"Belly station 5 pierced toward dorsal roof: z_max={z_max:.3f}")

    def test_conformal_pylon_trims_swept_leading_edge_and_thin_airfoil_roof(self):
        # Swept thin wing plate covering x in [x_le, x_te] with only 40 mm airfoil thickness (thinner than EMBED=60mm):
        # forward portion of nominal pylon chord lies ahead of x_le over empty air.
        a = _design("f16c")
        st = {s["number"]: s for s in carriage.stations(a)}
        P = st[8]["at"]
        top = P[2] + 0.5 * st[8]["diameter"]
        x_le, x_te = P[0] - 0.45, P[0] + 0.70
        y0, y1 = P[1] - 0.5, P[1] + 0.5
        z_bot, z_roof = top + 0.50, top + 0.54  # 40 mm thin wing
        p = np.array([
            [x_le, y0, z_bot], [x_te, y0, z_bot], [x_te, y1, z_bot], [x_le, y1, z_bot],
            [x_le, y0, z_roof], [x_te, y0, z_roof], [x_te, y1, z_roof], [x_le, y1, z_roof],
        ], float)
        t = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7]])
        pieces = dict(carriage.parts(a, p, t))
        self.assertIn(8, pieces)
        self.assertEqual(len(pieces[8]), 2)
        pylon_v = pieces[8][1][0]
        top_v = pylon_v[pylon_v[:, 2] > pylon_v[:, 2].min() + 0.05]
        # Top root must not overhang the swept leading edge or trailing edge.
        self.assertGreaterEqual(float(top_v[:, 0].min()), x_le - 1e-6)
        self.assertLessEqual(float(top_v[:, 0].max()), x_te + 1e-6)
        # Top root must embed into underside without piercing the 40 mm upper skin.
        self.assertGreaterEqual(float(top_v[:, 2].min()), z_bot)
        self.assertLess(float(top_v[:, 2].max()), z_roof - 0.005)

    def test_missile_ejector_rack_clears_cruciform_fins(self):
        # Missile-sized fuselage ejector stations (e.g. F/A-18C station 4, AIM-120C d=0.178 m) must use a
        # slimmed rack narrower than the missile diameter so 45-deg cruciform fins never intersect the rack.
        a = _design("fa18c")
        st = {s["number"]: s for s in carriage.stations(a)}
        s4 = st[4]
        self.assertEqual(s4["kind"], "ejector")
        self.assertLess(s4["diameter"], 0.24)
        top = s4["at"][2] + 0.5 * s4["diameter"]
        p, t = _plate(top + 0.45)
        pieces = dict(carriage.parts(a, p, t))
        rack_v = pieces[4][0][0]
        rack_w = float(rack_v[:, 1].max() - rack_v[:, 1].min())
        self.assertLess(rack_w, 0.75 * s4["diameter"])


class Bays(unittest.TestCase):
    def test_bays_from_the_stations(self):
        from hangar.shape import bays
        b = {x["name"]: x for x in bays.bays(_design("f22a"))}
        self.assertEqual(sorted(b), ["left side bay", "main bay", "right side bay"])
        main = b["main bay"]
        self.assertEqual(main["stations"], [4, 5, 6, 7, 8, 9])
        # wide: two doors down its middle, each hinged on its outer edge; a side bay's one, hinged outboard
        self.assertEqual([d[2] for d in main["doors"]], [-1, +1])
        self.assertEqual(len(b["left side bay"]["doors"]), 1)
        self.assertEqual(b["left side bay"]["doors"][0][2], -1)
        self.assertEqual(b["right side bay"]["doors"][0][2], +1)
        # the cavity holds its stores: their length and fins, the margin round them
        x0, x1, y0, y1, z0, z1 = main["box"]
        a = _design("f22a")
        for s in carriage.stations(a):
            if s["number"] in main["stations"]:
                self.assertLess(x0, s["at"][0] - 0.5 * s["length"])
                self.assertGreater(x1, s["at"][0] + 0.5 * s["length"])
                self.assertLess(y0, s["at"][1] - 0.5 * s["span"])
                self.assertGreater(y1, s["at"][1] + 0.5 * s["span"])
                self.assertGreater(z1, s["at"][2])
        # the bays' numbers are the manifest's
        indices = {s["number"]: s["bay_index"] for s in carriage.stations(a)}
        self.assertEqual(indices[5], main["index"])
        self.assertEqual(indices[1], 0)
        self.assertEqual(bays.bays(_design("f16c")), [])  # no bays

    def test_doors_cut_from_the_skin(self):
        from hangar.shape import bays
        skin = {"foils": [], "root": {"prim": "box"}}
        scenes = bays.door_scenes(_design("f22a"), skin, 0)
        self.assertEqual(len(scenes), 4)  # the main bay's two, a side bay's one each
        for bay, edge, scene in scenes:
            self.assertIn(edge, (-1, +1))
            self.assertEqual(scene["root"]["op"], "subtract")  # the skin less its inside: a shell
            self.assertIs(scene["root"]["a"]["children"][0], skin["root"])

    def test_covers_over_the_whole_openings(self):
        # each bay shut, for the radar cross section: the skin's shell over its whole opening, no door gap
        from hangar.shape import bays
        a = _design("f22a")
        skin = {"foils": [], "root": {"prim": "box"}}
        covers = bays.cover_scenes(a, skin, 0)
        bs = {b["index"]: b for b in bays.bays(a)}
        self.assertEqual(sorted(k for k, _ in covers), sorted(bs))  # one a bay
        for k, scene in covers:
            self.assertEqual(scene["root"]["op"], "subtract")
            region = scene["root"]["a"]["children"][1]
            x0, x1, y0, y1, z0, z1 = bs[k]["box"]
            self.assertAlmostEqual(region["centre"][0] - region["half"][0], x0)  # the opening's own edges
            self.assertAlmostEqual(region["centre"][1] + region["half"][1], y1)
        self.assertEqual(bays.cover_scenes(_design("f16c"), skin, 0), [])


if __name__ == "__main__":
    unittest.main()
