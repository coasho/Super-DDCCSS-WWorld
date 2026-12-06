"""Regression tests for tight wing-root landing gear bay doors (Defect #5)."""
import json
import os
import struct
from types import SimpleNamespace
import unittest

import numpy as np

from hangar import pipeline
from hangar.geometry.aircraft import Gear
from hangar.shape import gear, meshkit


class GearBellyDoorsTest(unittest.TestCase):
    def test_belly_skin_masks_overhanging_wing_cliff_and_twin_nacelle_tunnel(self):
        xs = 0.025 * np.arange(0, 20)
        ys = 0.025 * np.arange(0, 60)  # 0.00 .. 1.475 m
        X, Y = np.meshgrid(xs, ys)
        H = np.full_like(X, -0.92)
        # Curved fuselage belly across y = 0.40..1.10, then cliff onto overhanging wing at y >= 1.15
        inboard_tunnel = Y < 0.375
        belly = (Y >= 0.375) & (Y <= 1.10)
        wing_overhang = Y > 1.10
        H[inboard_tunnel] = -0.45  # +0.47 m step into central tunnel (Su-27 pattern)
        H[belly] = -0.95 + 0.30 * np.maximum((Y[belly] - 0.70) / 0.40, 0.0) ** 2
        H[wing_overhang] = -0.08  # +0.57 m cliff up onto wing underside (F/A-18 pattern)

        masked = gear._belly_skin(H, X, Y, lo0=np.array([0.05, 0.35]), hi0=np.array([0.40, 1.25]))
        # Belly patch stays intact; overhanging wing root and stepped tunnel roof are masked to NaN
        self.assertTrue(np.isfinite(masked[(Y >= 0.40) & (Y <= 1.075)]).all())
        self.assertTrue(np.isnan(masked[Y > 1.125]).all())
        self.assertTrue(np.isnan(masked[Y < 0.35]).all())
        self.assertLess(float(np.nanmax(masked)), -0.60)

    def test_belly_skin_preserves_smooth_sloping_widebody_belly(self):
        xs = 0.025 * np.arange(0, 40)
        ys = 0.025 * np.arange(0, 40)
        X, Y = np.meshgrid(xs, ys)
        # Smooth 45-deg sloping nose/sponson (step = 0.025 m <= CLIFF_STEP)
        H = -1.0 + 0.7 * X + 0.4 * Y
        masked = gear._belly_skin(H, X, Y, lo0=np.array([0.2, 0.2]), hi0=np.array([0.7, 0.7]))
        np.testing.assert_allclose(masked, H)

    @unittest.skipIf(meshkit.library() is None, "hangar_meshkit native library not built")
    def test_tight_wing_root_canted_gear_stays_below_wing(self):
        # Synthetic mid-wing fighter: fuselage belly at z = -0.95 (half-width 1.15 m),
        # overhanging wing root at z = 0.00 (thickness 0.16 m -> underside z = -0.08),
        # and an outboard-canted aft-retracting main gear leg like F/A-18C.
        fuselage = {"prim": "box", "material": 0, "centre": [11.5, 0.0, -0.35],
                    "half": [4.0, 1.15, 0.60], "round": 0.12}
        wing = {"prim": "box", "material": 0, "centre": [11.2, 0.0, 0.0],
                "half": [2.2, 5.0, 0.08], "round": 0.02}
        solid = {"op": "union", "k": 0.05, "children": [fuselage, wing]}
        spec = {
            "name": "Main Gear",
            "mirror": True,
            "position": [11.10, 1.50, -2.25],
            "attach": [10.90, 0.95, -0.65],
            "wheel_diameter": 0.76,
            "wheel_width": 0.28,
            "retractable": True,
            "retract": "aft",
            "wheel_turn": "flat",
        }
        ac = SimpleNamespace(name="synthetic_wing_root", gear=[Gear(spec)])
        plan = gear.bays(ac, solid, [])
        self.assertEqual(len(plan), 2)
        for row in plan:
            leg = row["leg"]
            self.assertGreater(len(row["doors"]), 0)
            with leg.probes() as legp:
                for door in row["doors"]:
                    # Hinge must stay strictly on the fuselage belly, well below the wing root (z = -0.08)
                    self.assertLess(float(door["hinge"][2]), -0.30, f"{door['label']} hinge climbed into wing root")
                    m = meshkit.build(door["scene"])
                    self.assertEqual(m["boundary_edges"] + m["nonmanifold_edges"] + m["misoriented_edges"], 0)
                    self.assertEqual(m["components"], 1)
                    # No door mesh vertex may reach into the wing root underside (z = -0.08)
                    self.assertLess(float(m["positions"][:, 2].max()), -0.25,
                                    f"{door['label']} vertices cut into overhanging wing root")
                    self.assertTrue(gear._door_ok(leg, legp, door, mesh=m))

    def test_fa18c_glb_main_gear_doors_clear_of_wing_root(self):
        glb_path = os.path.join(pipeline.repo_root(), "aircraft", "fa18c", "fa18c.glb")
        if not os.path.isfile(glb_path):
            self.skipTest("aircraft/fa18c/fa18c.glb not present")
        with open(glb_path, "rb") as f:
            data = f.read()
        jlen, _ = struct.unpack_from("<II", data, 12)
        doc = json.loads(data[20:20 + jlen].decode("utf-8"))
        boff = 20 + jlen
        blen, _ = struct.unpack_from("<II", data, boff)
        buf = data[boff + 8:boff + 8 + blen]

        nodes = doc["nodes"]
        meshes = doc["meshes"]
        parent = [-1] * len(nodes)
        for i, nd in enumerate(nodes):
            for c in nd.get("children", []):
                parent[c] = i

        def qmat(q):
            x, y, z, w = q
            return np.array([
                [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
                [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
            ])

        def world(i):
            M = np.eye(4)
            if "rotation" in nodes[i]:
                M[:3, :3] = qmat(nodes[i]["rotation"])
            if "translation" in nodes[i]:
                M[:3, 3] = nodes[i]["translation"]
            return world(parent[i]) @ M if parent[i] >= 0 else M

        # fa18c empty_cg.z is -0.25 -> wing chord plane z=0 sits at glTF y = +0.25
        # Wing underside (z = -0.08) sits at glTF y = +0.17.
        # Gear door hinges and vertices must stay strictly below the wing root (glTF y < 0.0),
        # and the two clear inboard doors must carry the downlock sequenced close-back node (0.9..1.0).
        main_doors = 0
        sequenced_closed = 0
        for i, nd in enumerate(nodes):
            mi = nd.get("mesh")
            if mi is None:
                continue
            mname = meshes[mi].get("name", "")
            if "main gear door" not in mname.lower():
                continue
            main_doors += 1
            nname = nd.get("name", "")
            self.assertTrue(nname.startswith("fsim:gear:"), f"missing gear tag on {mname}")
            if ":0.9:1" in nname:
                sequenced_closed += 1
            M = world(i)
            hinge_y_gltf = float(M[1, 3])
            self.assertLess(hinge_y_gltf, -0.30, f"{mname} hinge too close to wing plane: y_gltf={hinge_y_gltf:.3f}")
            for prim in meshes[mi]["primitives"]:
                acc = doc["accessors"][prim["attributes"]["POSITION"]]
                bv = doc["bufferViews"][acc["bufferView"]]
                off = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
                pts = np.frombuffer(buf, dtype=np.float32, count=acc["count"] * 3, offset=off).reshape(-1, 3)
                wpts = pts @ M[:3, :3].T + M[:3, 3]
                self.assertLess(float(wpts[:, 1].max()), 0.0,
                                f"{mname} cuts into wing chord plane: max y_gltf={wpts[:, 1].max():.3f}")
        self.assertEqual(main_doors, 4)
        self.assertEqual(sequenced_closed, 2, "expected both inboard F/A-18C main gear doors to close flush when down-and-locked")


if __name__ == "__main__":
    unittest.main()
