"""Regression tests for Wave-9 3-D aircraft modeling & realism fixes (Defects #1, #3, #4).

Verifies:
- Defect #3: ZERO floating rotorcraft ESSS stub-wing rods on fixed-wing aircraft across all 35 GLBs (UH-60 preserved).
- Defect #4: Smooth flush-sill canopy cross-sections across all 18 fighter/attack/recce aircraft + canopy fairings,
  with missile IR seeker domes excluded and B-52 flush windshield unchanged.
- Defect #1: ZERO tire-through-uncut-skin and ZERO tire-through-door clipping across the full retraction sweep
  f in [0..1] on all 18 fighter GLBs.
"""
import json
import os
import struct
import tomllib
import unittest

import numpy as np

from hangar import pipeline
from hangar.geometry.aircraft import Aircraft
from hangar.mass import MassModel
from hangar.shape import airframe as sh, gear as sg, meshkit


FIGHTERS_18 = (
    "a10c", "ea18g", "f15c", "f16c", "f22a", "f35a", "fa18c", "gripen", "j10a",
    "j20a", "mig29a", "mirage2000", "rafale", "su25", "su27s", "su57", "typhoon", "u2s",
)


def _qmat(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _load_glb(path):
    with open(path, "rb") as f:
        data = f.read()
    jlen, _ = struct.unpack_from("<II", data, 12)
    doc = json.loads(data[20:20 + jlen].decode("utf-8"))
    boff = 20 + jlen
    blen, _ = struct.unpack_from("<II", data, boff)
    buf = data[boff + 8:boff + 8 + blen]
    nodes = doc["nodes"]
    parent = [-1] * len(nodes)
    for i, nd in enumerate(nodes):
        for c in nd.get("children", []):
            parent[c] = i
    return doc, buf, nodes, parent


def _sample_tris(v, t, step=0.035):
    out = [v]
    for tri in v[t]:
        L = max(np.linalg.norm(tri[1] - tri[0]), np.linalg.norm(tri[2] - tri[0]), np.linalg.norm(tri[2] - tri[1]))
        n = int(np.ceil(L / step))
        if n < 2:
            continue
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1))
        keep = i + j <= n
        a, b = i[keep] / n, j[keep] / n
        out.append(tri[0] + np.outer(a, tri[1] - tri[0]) + np.outer(b, tri[2] - tri[0]))
    return np.vstack(out)


def _loft_halfwidth(node, idx, z):
    zc, hw, hu, hl, nu, nl = (node[k][idx] for k in ("zc", "hw", "hu", "hl", "nu", "nl"))
    if z >= zc + hu or z <= zc - hl:
        return 0.0
    if z >= zc:
        u = (z - zc) / max(hu, 1e-9)
        return hw * (max(0.0, 1.0 - u ** nu) ** (1.0 / nu))
    u = (zc - z) / max(hl, 1e-9)
    return hw * (max(0.0, 1.0 - u ** nl) ** (1.0 / nl))


def _fuselage_halfwidth(fus, x, z):
    fw, ftop, fbot, _, _ = fus.section(x)
    fzc, fnu, fnl = fus.halves(x)
    if z >= ftop or z <= fbot:
        return 0.0
    if z >= fzc:
        u = (z - fzc) / max(ftop - fzc, 1e-9)
        return 0.5 * fw * (max(0.0, 1.0 - u ** fnu) ** (1.0 / fnu))
    u = (fzc - z) / max(fzc - fbot, 1e-9)
    return 0.5 * fw * (max(0.0, 1.0 - u ** fnl) ** (1.0 / fnl))


class Realism3DDefectsTest(unittest.TestCase):
    def test_all_35_glbs_have_zero_fixed_wing_esss_and_preserve_uh60(self):
        root = os.path.join(pipeline.repo_root(), "aircraft")
        checked = 0
        uh60_esss = 0
        for name in sorted(os.listdir(root)):
            if name.casefold() == ".codex":
                continue
            toml = os.path.join(root, name, name + ".toml")
            glb = os.path.join(root, name, name + ".glb")
            if not (os.path.isfile(toml) and os.path.isfile(glb)):
                continue
            with open(toml, "rb") as f:
                spec = tomllib.load(f)
            ac_spec = spec.get("aircraft", {})
            if ac_spec.get("category", "") in ("missile", "store") or "card" in ac_spec:
                continue
            checked += 1
            kind = ac_spec.get("kind", "fixed")
            doc, buf, nodes, parent = _load_glb(glb)

            def world(i):
                M = np.eye(4)
                if "rotation" in nodes[i]:
                    M[:3, :3] = _qmat(nodes[i]["rotation"])
                if "translation" in nodes[i]:
                    M[:3, 3] = nodes[i]["translation"]
                return world(parent[i]) @ M if parent[i] >= 0 else M

            for i, nd in enumerate(nodes):
                nm = nd.get("name", "")
                if not nm.startswith("fsim:station:"):
                    continue
                mi = nd.get("mesh")
                if mi is None:
                    continue
                prims = doc["meshes"][mi]["primitives"]
                M = world(i)
                vs = []
                for prim in prims:
                    acc = doc["accessors"][prim["attributes"]["POSITION"]]
                    bv = doc["bufferViews"][acc["bufferView"]]
                    off = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
                    pts = np.frombuffer(buf, dtype=np.float32, count=acc["count"] * 3, offset=off).reshape(-1, 3)
                    vs.append(pts @ M[:3, :3].T + M[:3, 3])
                pts_w = np.vstack(vs)
                lat_span = float(pts_w[:, 0].max() - pts_w[:, 0].min())
                if kind == "fixed":
                    self.assertLess(len(prims), 4, f"{name} {nm} has {len(prims)} primitives (rotorcraft ESSS leaked)")
                    self.assertLess(lat_span, 0.85, f"{name} {nm} lateral span {lat_span:.2f}m looks like ESSS rod")
                elif name == "uh60" and len(prims) >= 3:
                    uh60_esss += 1
        self.assertEqual(checked, 35)
        self.assertEqual(uh60_esss, 4)

    def test_all_18_fighter_canopies_have_flush_sill_and_exclude_missiles(self):
        root = os.path.join(pipeline.repo_root(), "aircraft")
        # 1. Missile seeker domes are never reshaped as cockpit canopies
        for m in ("aim9m", "aim9x", "r73", "pl10"):
            ac = Aircraft.load(os.path.join(root, m, m + ".toml"))
            for b in ac.bodies:
                if "canopy" in b.name.lower():
                    self.assertFalse(sh.is_cockpit_canopy(b, ac), f"missile {m} {b.name} must be excluded")
        # 2. B-52 flush cockpit windshield stays untouched
        b52 = Aircraft.load(os.path.join(root, "b52h", "b52h.toml"))
        b52_fus = [b for b in b52.bodies if b.kind == "fuselage"][0]
        b52_can = [b for b in b52.bodies if sh.is_canopy(b)][0]
        np.testing.assert_allclose(sh.canopy_loft(b52_can, fuselage=b52_fus)["zc"], sh.loft(b52_can, sh.GLASS)["zc"])

        # 3. All 18 fighter/attack/recce canopies + visual canopy fairings meet sill cleanly with zero V-pinch or side leak
        for name in FIGHTERS_18:
            ac = Aircraft.load(os.path.join(root, name, name + ".toml"))
            fus = [b for b in ac.bodies if b.kind == "fuselage"][0]
            cans = [b for b in ac.bodies if sh.is_canopy(b)]
            fcans = [f for f in getattr(ac, "fairings", []) if sh.is_cockpit_canopy(f, ac)]
            self.assertGreaterEqual(len(cans), 1, f"{name} missing canopy")
            for c in cans + fcans:
                node = sh.canopy_loft(c, fuselage=fus)
                xs = node["x"]
                fw, ftop, _, _, _ = fus.section(xs)
                fzc, fnu, _ = fus.halves(xs)
                top = node["zc"] + node["hu"]
                bot = node["zc"] - node["hl"]
                w = 2.0 * node["hw"]
                cockpit = (top - ftop >= 0.15) & (w >= 0.35)
                self.assertTrue(cockpit.any(), f"{name} {c.name} has no raised cockpit section")
                for i in np.flatnonzero(cockpit):
                    hw_r = min(w[i] / max(fw[i], 1e-6), 0.995)
                    zs = fzc[i] + (ftop[i] - fzc[i]) * (max(0.0, 1.0 - hw_r ** fnu[i]) ** (1.0 / fnu[i]))
                    sp_ratio = 2.0 * _loft_halfwidth(node, i, ftop[i]) / w[i]
                    sl_ratio = 2.0 * _loft_halfwidth(node, i, zs) / w[i]
                    self.assertGreaterEqual(sp_ratio, 0.88, f"{name} {c.name} spine ratio {sp_ratio:.3f} < 0.88")
                    self.assertGreaterEqual(sl_ratio, 0.94, f"{name} {c.name} sill ratio {sl_ratio:.3f} < 0.94")
                    for zq in np.linspace(bot[i] + 0.01, zs - 0.02, 6):
                        self.assertLessEqual(
                            _loft_halfwidth(node, i, zq),
                            _fuselage_halfwidth(fus, xs[i], zq) + 1e-4,
                            f"{name} {c.name} embedded glass protrudes through fuselage side at x={xs[i]:.2f}, z={zq:.2f}",
                        )

    @unittest.skipIf(meshkit.library() is None, "hangar_meshkit native library not built")
    def test_all_18_fighter_glbs_have_zero_tire_airframe_and_door_clipping(self):
        root = os.path.join(pipeline.repo_root(), "aircraft")
        for name in FIGHTERS_18:
            ac = Aircraft.load(os.path.join(root, name, name + ".toml"))
            cg = np.asarray(MassModel(ac).empty()["cg"], float)
            glb = os.path.join(root, name, name + ".glb")
            doc, buf, nodes, parent = _load_glb(glb)

            def world(i):
                M = np.eye(4)
                if "rotation" in nodes[i]:
                    M[:3, :3] = _qmat(nodes[i]["rotation"])
                if "translation" in nodes[i]:
                    M[:3, 3] = nodes[i]["translation"]
                return world(parent[i]) @ M if parent[i] >= 0 else M

            def chain_of(i):
                c, cur = [], i
                while cur >= 0:
                    c.append(cur)
                    cur = parent[cur]
                return list(reversed(c))

            def eval_world(chain, gp):
                M = np.eye(4)
                for idx in chain:
                    nd = nodes[idx]
                    nm = nd.get("name", "")
                    L = np.eye(4)
                    if "rotation" in nd:
                        L[:3, :3] = _qmat(nd["rotation"])
                    if "translation" in nd:
                        L[:3, 3] = nd["translation"]
                    if nm.startswith("fsim:gear:"):
                        parts = nm.split(":")
                        deg, f0, f1 = float(parts[2]), float(parts[3]), float(parts[4])
                        t = np.clip((gp - f0) / (f1 - f0), 0.0, 1.0)
                        ang = np.radians(deg * t)
                        c_, s_ = np.cos(ang), np.sin(ang)
                        L[:3, :3] = L[:3, :3] @ np.array([[1, 0, 0], [0, c_, -s_], [0, s_, c_]])
                    M = M @ L
                return M

            af_vs, af_ts, off_v = [], [], 0
            wheel_nodes = {}
            door_meshes = []
            for i, nd in enumerate(nodes):
                nm = nd.get("name", "")
                mi = nd.get("mesh")
                if mi is None:
                    continue
                mname = doc["meshes"][mi].get("name", "")
                if nm.startswith("fsim:section:") or nm == "airframe":
                    M = world(i)
                    for prim in doc["meshes"][mi]["primitives"]:
                        if doc["materials"][prim["material"]].get("name", "") == "break":
                            continue
                        acc = doc["accessors"][prim["attributes"]["POSITION"]]
                        bv = doc["bufferViews"][acc["bufferView"]]
                        off = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
                        pts = np.frombuffer(buf, dtype=np.float32, count=acc["count"] * 3, offset=off).reshape(-1, 3)
                        g = pts @ M[:3, :3].T + M[:3, 3]
                        af_vs.append(np.column_stack([cg[0] - g[:, 2], cg[1] - g[:, 0], cg[2] + g[:, 1]]))
                        iacc = doc["accessors"][prim["indices"]]
                        ibv = doc["bufferViews"][iacc["bufferView"]]
                        ioff = ibv.get("byteOffset", 0) + iacc.get("byteOffset", 0)
                        dtype = np.uint16 if iacc["componentType"] == 5123 else np.uint32
                        idx = np.frombuffer(buf, dtype=dtype, count=iacc["count"], offset=ioff).astype(np.int64).reshape(-1, 3)
                        af_ts.append(idx + off_v)
                        off_v += len(pts)
                elif nm.startswith("fsim:wheel:") and "left " not in mname.lower():
                    wheel_nodes[mname.rsplit(" wheel", 1)[0]] = i
                elif "gear door" in mname.lower() and "left " not in mname.lower():
                    dvs, dts, doff = [], [], 0
                    for prim in doc["meshes"][mi]["primitives"]:
                        acc = doc["accessors"][prim["attributes"]["POSITION"]]
                        bv = doc["bufferViews"][acc["bufferView"]]
                        off = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
                        pts = np.frombuffer(buf, dtype=np.float32, count=acc["count"] * 3, offset=off).reshape(-1, 3)
                        dvs.append(pts)
                        iacc = doc["accessors"][prim["indices"]]
                        ibv = doc["bufferViews"][iacc["bufferView"]]
                        ioff = ibv.get("byteOffset", 0) + iacc.get("byteOffset", 0)
                        dtype = np.uint16 if iacc["componentType"] == 5123 else np.uint32
                        idx = np.frombuffer(buf, dtype=dtype, count=iacc["count"], offset=ioff).astype(np.int64).reshape(-1, 3)
                        dts.append(idx + doff)
                        doff += len(pts)
                    door_meshes.append((mname, chain_of(i), _sample_tris(np.vstack(dvs), np.vstack(dts), step=0.04)))
            av, at = np.vstack(af_vs), np.vstack(af_ts)
            tv = av[at]
            tlo, thi = tv.min(axis=1), tv.max(axis=1)

            for leg in sg.legs(ac):
                if not leg.retractable or leg.side < 0 or leg.name not in wheel_nodes:
                    continue
                wchain = chain_of(wheel_nodes[leg.name])
                M_down = eval_world(wchain, 1.0)
                with meshkit.Probe({"root": leg.part_groups()["wheel"]}, cache_capacity=0) as wprobe:
                    wpts = sg._surface_points(leg.part_groups()["wheel"], 0.08)
                    wg_down = np.column_stack([cg[1] - wpts[:, 1], wpts[:, 2] - cg[2], cg[0] - wpts[:, 0]])
                    w_loc = (wg_down - M_down[:3, 3]) @ M_down[:3, :3]
                    sw = []
                    for gp in np.linspace(0.0, 1.0, 11):
                        Mg = eval_world(wchain, gp)
                        g = w_loc @ Mg[:3, :3].T + Mg[:3, 3]
                        sw.append(np.column_stack([cg[0] - g[:, 2], cg[1] - g[:, 0], cg[2] + g[:, 1]]))
                    sw = np.vstack(sw)
                    lo_b, hi_b = sw.min(axis=0) - 0.08, sw.max(axis=0) + 0.08
                    keep = np.all((thi >= lo_b) & (tlo <= hi_b), axis=1)
                    af_s = _sample_tris(av, at[keep], step=0.035)
                    af_s = af_s[np.all((af_s >= lo_b) & (af_s <= hi_b), axis=1)]
                    af_g = np.column_stack([cg[1] - af_s[:, 1], af_s[:, 2] - cg[2], cg[0] - af_s[:, 0]])

                    worst_af = 1.0
                    for gp in np.linspace(0.0, 1.0, 15):
                        Mg = eval_world(wchain, gp)
                        loc = (af_g - Mg[:3, 3]) @ Mg[:3, :3]
                        rest_g = loc @ M_down[:3, :3].T + M_down[:3, 3]
                        rest_d = np.column_stack([cg[0] - rest_g[:, 2], cg[1] - rest_g[:, 0], cg[2] + rest_g[:, 1]])
                        d, _ = wprobe(rest_d)
                        if len(d):
                            worst_af = min(worst_af, float(d.min()))
                    self.assertGreaterEqual(
                        worst_af, -0.005,
                        f"{name} {leg.name} tire clips solid airframe skin during retraction: {worst_af:+.4f} m",
                    )

                    worst_dr = 1.0
                    for _, dchain, ds in door_meshes:
                        for gp in np.linspace(0.0, 1.0, 15):
                            Md = eval_world(dchain, gp)
                            Mg = eval_world(wchain, gp)
                            dg = ds @ Md[:3, :3].T + Md[:3, 3]
                            loc = (dg - Mg[:3, 3]) @ Mg[:3, :3]
                            rest_g = loc @ M_down[:3, :3].T + M_down[:3, 3]
                            rest_d = np.column_stack([cg[0] - rest_g[:, 2], cg[1] - rest_g[:, 0], cg[2] + rest_g[:, 1]])
                            d, _ = wprobe(rest_d)
                            if len(d):
                                worst_dr = min(worst_dr, float(d.min()))
                    self.assertGreaterEqual(
                        worst_dr, -0.005,
                        f"{name} {leg.name} tire clips gear door during retraction: {worst_dr:+.4f} m",
                    )

    def test_all_35_glbs_have_zero_underground_or_overopened_gear_doors(self):
        root = os.path.join(pipeline.repo_root(), "aircraft")
        checked = 0
        for name in sorted(os.listdir(root)):
            if name.casefold() == ".codex":
                continue
            toml = os.path.join(root, name, name + ".toml")
            glb = os.path.join(root, name, name + ".glb")
            if not (os.path.isfile(toml) and os.path.isfile(glb)):
                continue
            with open(toml, "rb") as f:
                spec = tomllib.load(f)
            ac_spec = spec.get("aircraft", {})
            if ac_spec.get("category", "") in ("missile", "store", "munition") or "card" in ac_spec or "mass" not in spec:
                continue
            ac = Aircraft.load(toml)
            try:
                cg = np.asarray(MassModel(ac).empty()["cg"], float)
            except ValueError:
                continue
            checked += 1
            doc, buf, nodes, parent = _load_glb(glb)

            def eval_world(idx, gp):
                chain, cur = [], idx
                while cur >= 0:
                    chain.append(cur)
                    cur = parent[cur]
                chain.reverse()
                M = np.eye(4)
                for ci in chain:
                    nd = nodes[ci]
                    nm = nd.get("name", "")
                    L = np.eye(4)
                    if "rotation" in nd:
                        L[:3, :3] = _qmat(nd["rotation"])
                    if "translation" in nd:
                        L[:3, 3] = nd["translation"]
                    if nm.startswith("fsim:gear:"):
                        parts = nm.split(":")
                        deg, f0, f1 = float(parts[2]), float(parts[3]), float(parts[4])
                        t = np.clip((gp - f0) / (f1 - f0), 0.0, 1.0)
                        ang = np.radians(deg * t)
                        c_, s_ = np.cos(ang), np.sin(ang)
                        L[:3, :3] = L[:3, :3] @ np.array([[1, 0, 0], [0, c_, -s_], [0, s_, c_]])
                    M = M @ L
                return M

            def mesh_verts(mi):
                vs = []
                for prim in doc["meshes"][mi]["primitives"]:
                    acc = doc["accessors"][prim["attributes"]["POSITION"]]
                    bv = doc["bufferViews"][acc["bufferView"]]
                    off = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
                    vs.append(np.frombuffer(buf, dtype=np.float32, count=acc["count"] * 3, offset=off).reshape(-1, 3))
                return np.vstack(vs)

            wheel_min_z = {}
            all_tire_z = []
            for i, nd in enumerate(nodes):
                nm = nd.get("name", "")
                mi = nd.get("mesh")
                if mi is not None and nm.startswith("fsim:wheel:"):
                    M = eval_world(i, 1.0)
                    V = mesh_verts(mi)
                    dz = cg[2] + (V @ M[:3, :3].T + M[:3, 3])[:, 1]
                    leg_key = doc["meshes"][mi].get("name", "").rsplit(" wheel", 1)[0]
                    wheel_min_z[leg_key] = min(wheel_min_z.get(leg_key, 1e9), float(dz.min()))
                    all_tire_z.append(float(dz.min()))
            if not all_tire_z:
                continue
            gnd_z = min(all_tire_z)
            def_by_leg = {leg.name: float(leg.spec.get("static_deflection", 0.14)) for leg in sg.legs(ac)}
            hinge_h_by_leg = {leg.name: float(leg.hinge[2] - (leg.axle[2] - leg.r)) for leg in sg.legs(ac)}

            for i, nd in enumerate(nodes):
                mi = nd.get("mesh")
                if mi is None:
                    continue
                mname = doc["meshes"][mi].get("name", "")
                if "door" not in mname.lower() or mname.lower().startswith("bay "):
                    continue
                degs = []
                cur = i
                while cur >= 0:
                    cnm = nodes[cur].get("name", "")
                    if cnm.startswith("fsim:gear:"):
                        parts = cnm.split(":")
                        degs.append((float(parts[2]), float(parts[3]), float(parts[4])))
                    cur = parent[cur]
                V = mesh_verts(mi)
                M_rest = eval_world(i, 1.0)
                z_rest = float((cg[2] + (V @ M_rest[:3, :3].T + M_rest[:3, 3])[:, 1]).min())
                leg_key = mname.rsplit(" door", 1)[0]
                lgnd = wheel_min_z.get(leg_key, gnd_z)
                sdef = def_by_leg.get(leg_key, 0.14)
                leg_h = hinge_h_by_leg.get(leg_key, 1.2)
                min_req = min(sdef + 0.08, max(0.14, 0.45 * leg_h))
                clr_rest = z_rest - lgnd
                self.assertGreaterEqual(
                    clr_rest, min_req,
                    f"{name} {mname} sits too low at rest: clr={clr_rest:+.2f} m < req={min_req:.2f} m (def={sdef:.2f})",
                )
                # Hinged belly doors (f0 < 0.5) must never fold backwards > 125 deg into wings/nacelles
                is_hinged = any(d[1] < 0.5 for d in degs)
                if is_hinged:
                    open_deg = sum(d[0] for d in degs if d[1] < 0.5)
                    rest_deg = sum(d[0] for d in degs)
                    self.assertLessEqual(abs(open_deg), 125.0, f"{name} {mname} open angle {open_deg:.1f} deg > 125")
                    self.assertLessEqual(abs(rest_deg), 125.0, f"{name} {mname} rest angle {rest_deg:.1f} deg > 125")
        self.assertEqual(checked, 31)  # 31 fixed-wing aircraft (4 rotorcraft use skids/non-retractable gear)

    def test_all_35_glbs_have_zero_hard_landing_ground_and_door_clipping(self):
        """Guard against hard-landing ground-clip and compressed wheel/oleo-in-door penetration across all 35 GLBs."""
        root = os.path.join(pipeline.repo_root(), "aircraft")

        def points_inside_mesh(pts, v, tris):
            if len(pts) == 0 or len(tris) == 0:
                return 0
            lo, hi = v.min(axis=0) - 1e-4, v.max(axis=0) + 1e-4
            cand = pts[np.all((pts >= lo) & (pts <= hi), axis=1)]
            if len(cand) == 0:
                return 0
            v0, v1, v2 = v[tris[:, 0]], v[tris[:, 1]], v[tris[:, 2]]
            e1, e2 = v1 - v0, v2 - v0
            d = np.array([0.81373347, 0.48824008, 0.31750636], dtype=np.float64)
            pvec = np.cross(d[None, :], e2)
            det = np.einsum("ij,ij->i", e1, pvec)
            valid = np.abs(det) > 1e-10
            v0, e1, e2, pvec, inv_det = v0[valid], e1[valid], e2[valid], pvec[valid], 1.0 / det[valid]
            tvec = cand[:, None, :] - v0[None, :, :]
            u = np.einsum("ijk,jk->ij", tvec, pvec) * inv_det[None, :]
            qvec = np.cross(tvec, e1[None, :, :])
            w = np.einsum("ijk,k->ij", qvec, d) * inv_det[None, :]
            t = np.einsum("ijk,jk->ij", qvec, e2) * inv_det[None, :]
            hits = (u >= 0.0) & (w >= 0.0) & (u + w <= 1.0) & (t > 1e-6)
            return int(np.sum((hits.sum(axis=1) % 2) == 1))

        checked = 0
        for name in sorted(os.listdir(root)):
            if name.casefold() == ".codex":
                continue
            toml = os.path.join(root, name, name + ".toml")
            glb = os.path.join(root, name, name + ".glb")
            if not (os.path.isfile(toml) and os.path.isfile(glb)):
                continue
            with open(toml, "rb") as f:
                spec = tomllib.load(f)
            ac_spec = spec.get("aircraft", {})
            if ac_spec.get("category", "") in ("missile", "store", "munition") or "card" in ac_spec:
                continue
            checked += 1
            doc, buf, nodes, parent = _load_glb(glb)
            sdef_max = max((float(g.get("static_deflection", 0.05)) for g in spec.get("gear", [])), default=0.05)

            # Match VehicleVisuals.cpp physical oleo travel limits per wheel index
            wheel_r = {}
            for nd in nodes:
                nm = nd.get("name", "")
                if nm.startswith("fsim:wheel:"):
                    parts = nm.split(":")
                    wi = int(parts[2])
                    wheel_r[wi] = max(wheel_r.get(wi, 0.0), float(parts[3]) if len(parts) > 3 else 0.30)
            per_oleo = {}
            for nd in nodes:
                nm = nd.get("name", "")
                if nm.startswith("fsim:oleo:"):
                    parts = nm.split(":")
                    wi = int(parts[2])
                    gain = max(abs(float(parts[3])) if len(parts) > 3 else 1.0, 0.25)
                    r = wheel_r.get(wi, 0.30)
                    rad_cap = min(max(0.85 * r, 0.025), 0.45)
                    t_norm = float(np.linalg.norm(nd.get("translation", [0.0, 0.0, 0.0])))
                    phys_cap = min(max(0.36 * t_norm / gain, 0.005), 0.45) if t_norm > 0.02 else rad_cap
                    demand = min(0.45, max(2.0 * sdef_max, sdef_max + 0.08))
                    per_oleo[wi] = min(demand, rad_cap, phys_cap)

            def eval_world(idx, use_oleo=True):
                chain, cur = [], idx
                while cur >= 0:
                    chain.append(cur)
                    cur = parent[cur]
                chain.reverse()
                M = np.eye(4)
                for ci in chain:
                    nd = nodes[ci]
                    nm = nd.get("name", "")
                    L = np.eye(4)
                    if "rotation" in nd:
                        L[:3, :3] = _qmat(nd["rotation"])
                    if "translation" in nd:
                        L[:3, 3] = nd["translation"]
                    if nm.startswith("fsim:gear:"):
                        parts = nm.split(":")
                        deg, f0, f1 = float(parts[2]), float(parts[3]), float(parts[4])
                        t = 0.0 if f1 <= f0 else float(np.clip((1.0 - f0) / (f1 - f0), 0.0, 1.0))
                        ang = np.radians(deg * t)
                        c_, s_ = np.cos(ang), np.sin(ang)
                        L[:3, :3] = L[:3, :3] @ np.array([[1, 0, 0], [0, c_, -s_], [0, s_, c_]])
                    elif use_oleo and nm.startswith("fsim:oleo:"):
                        parts = nm.split(":")
                        wi = int(parts[2])
                        gain = float(parts[3]) if len(parts) > 3 else 1.0
                        L[:3, 3] = L[:3, 3] + L[:3, :3] @ np.array([gain * per_oleo.get(wi, 0.0), 0.0, 0.0])
                    M = M @ L
                return M

            def mesh_vt(mi):
                vs, ts, off_v = [], [], 0
                for prim in doc["meshes"][mi]["primitives"]:
                    acc = doc["accessors"][prim["attributes"]["POSITION"]]
                    bv = doc["bufferViews"][acc["bufferView"]]
                    off = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
                    pts = np.frombuffer(buf, dtype=np.float32, count=acc["count"] * 3, offset=off).reshape(-1, 3)
                    vs.append(pts)
                    if "indices" in prim:
                        iacc = doc["accessors"][prim["indices"]]
                        ibv = doc["bufferViews"][iacc["bufferView"]]
                        ioff = ibv.get("byteOffset", 0) + iacc.get("byteOffset", 0)
                        dtype = np.uint16 if iacc["componentType"] == 5123 else np.uint32
                        idx = np.frombuffer(buf, dtype=dtype, count=iacc["count"], offset=ioff).astype(np.int64).reshape(-1, 3)
                        ts.append(idx + off_v)
                    off_v += len(pts)
                return np.vstack(vs), (np.vstack(ts) if ts else np.zeros((0, 3), dtype=np.int64))

            wheel_y_hard = []
            doors = []
            sliding = []
            for i, nd in enumerate(nodes):
                mi = nd.get("mesh")
                if mi is None:
                    continue
                nm = nd.get("name", "")
                mname = doc["meshes"][mi].get("name", "")
                ml = mname.lower()
                if nm.startswith("fsim:wheel:") or ("oleo" in ml and "gear" in ml):
                    M = eval_world(i, use_oleo=True)
                    V, _ = mesh_vt(mi)
                    W = V @ M[:3, :3].T + M[:3, 3]
                    if nm.startswith("fsim:wheel:"):
                        wheel_y_hard.append(float(W[:, 1].min()))
                    # Downsample to <=260 points for fast ray-casting (<3s for all 35 aircraft)
                    step = max(1, len(W) // 260)
                    sliding.append((mname, W[::step]))
                elif "door" in ml and not ml.startswith("bay "):
                    M = eval_world(i, use_oleo=True)
                    V, T = mesh_vt(mi)
                    W = V @ M[:3, :3].T + M[:3, 3]
                    doors.append((mname, W, T))

            if wheel_y_hard and doors:
                gnd_hard = min(wheel_y_hard)
                for dname, dw, dt in doors:
                    clr = float(dw[:, 1].min()) - gnd_hard
                    self.assertGreaterEqual(
                        clr, -0.02,
                        f"{name} {dname} clips ground under hard-landing oleo compression: clr={clr:+.3f} m",
                    )
                    for sname, spts in sliding:
                        n_in = points_inside_mesh(spts, dw, dt)
                        self.assertEqual(
                            n_in, 0,
                            f"{name} compressed {sname} penetrates {dname} ({n_in}/{len(spts)} pts)",
                        )
        self.assertEqual(checked, 35)

    def test_all_35_glbs_have_zero_retracted_gear_inside_open_intakes(self):
        root = os.path.join(pipeline.repo_root(), "aircraft")
        checked = 0
        for name in sorted(os.listdir(root)):
            if name.casefold() == ".codex":
                continue
            toml = os.path.join(root, name, name + ".toml")
            glb = os.path.join(root, name, name + ".glb")
            if not (os.path.isfile(toml) and os.path.isfile(glb)):
                continue
            with open(toml, "rb") as f:
                spec = tomllib.load(f)
            ac_spec = spec.get("aircraft", {})
            if ac_spec.get("category", "") in ("missile", "store", "munition") or "card" in ac_spec or "mass" not in spec:
                continue
            intakes = spec.get("intake", [])
            if not intakes:
                continue
            ac = Aircraft.load(toml)
            try:
                cg = np.asarray(MassModel(ac).empty()["cg"], float)
            except ValueError:
                continue
            checked += 1
            doc, buf, nodes, parent = _load_glb(glb)

            def eval_world_retracted(idx):
                chain, cur = [], idx
                while cur >= 0:
                    chain.append(cur)
                    cur = parent[cur]
                chain.reverse()
                M = np.eye(4)
                for ci in chain:
                    nd = nodes[ci]
                    nm = nd.get("name", "")
                    L = np.eye(4)
                    if "rotation" in nd:
                        L[:3, :3] = _qmat(nd["rotation"])
                    if "translation" in nd:
                        L[:3, 3] = nd["translation"]
                    if nm.startswith("fsim:gear:"):
                        parts = nm.split(":")
                        deg, f0, f1 = float(parts[2]), float(parts[3]), float(parts[4])
                        t = np.clip((0.0 - f0) / (f1 - f0), 0.0, 1.0)
                        ang = np.radians(deg * t)
                        c_, s_ = np.cos(ang), np.sin(ang)
                        L[:3, :3] = L[:3, :3] @ np.array([[1, 0, 0], [0, c_, -s_], [0, s_, c_]])
                    M = M @ L
                return M

            for i, nd in enumerate(nodes):
                mi = nd.get("mesh")
                nm = nd.get("name", "")
                if mi is None:
                    continue
                mname = doc["meshes"][mi].get("name", "").lower()
                if not (nm.startswith("fsim:wheel:") or "strut" in mname or "oleo" in mname):
                    continue
                M0 = eval_world_retracted(i)
                vs = []
                for prim in doc["meshes"][mi]["primitives"]:
                    acc = doc["accessors"][prim["attributes"]["POSITION"]]
                    bv = doc["bufferViews"][acc["bufferView"]]
                    off = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
                    vs.append(np.frombuffer(buf, dtype=np.float32, count=acc["count"] * 3, offset=off).reshape(-1, 3))
                g = np.vstack(vs) @ M0[:3, :3].T + M0[:3, 3]
                D = np.column_stack([cg[0] - g[:, 2], cg[1] - g[:, 0], cg[2] + g[:, 1]])
                for ink in intakes:
                    st = ink["stations"]
                    x0 = float(st[0]["x"])
                    duct = float(ink.get("duct", 1.0))
                    x1 = x0 + duct
                    y0 = float(st[0].get("y", 0.0))
                    lip = float(ink.get("lip", 0.04))
                    w0 = float(st[0]["w"]) * 0.5 - lip
                    top0 = float(st[0]["top"]) - lip
                    bot0 = float(st[0]["bottom"]) + lip
                    rise = float(ink.get("duct_rise", 0.0))
                    for yc in ([y0, -y0] if ink.get("mirror", False) else [y0]):
                        frac_x = np.clip((D[:, 0] - x0) / max(duct, 0.1), 0.0, 1.0)
                        inside = (
                            (D[:, 0] >= x0 - 0.02) & (D[:, 0] <= x1 - 0.02) &
                            (np.abs(D[:, 1] - yc) <= max(w0, 0.04)) &
                            (D[:, 2] >= bot0 + frac_x * rise) & (D[:, 2] <= top0 + frac_x * rise)
                        )
                        self.assertEqual(
                            int(inside.sum()), 0,
                            f"{name} retracted {mname} sits inside open intake {ink['name']} ({int(inside.sum())} verts)",
                        )
        self.assertGreaterEqual(checked, 20)

    def test_boom_tankers_export_toggleable_stowed_boom_node(self):
        root = os.path.join(pipeline.repo_root(), "aircraft")
        for name in ("kc135r", "kc46a"):
            glb = os.path.join(root, name, name + ".glb")
            doc, _, nodes, _ = _load_glb(glb)
            boom_nodes = [nd for nd in nodes if nd.get("name") == "fsim:stowed_boom" and nd.get("mesh") is not None]
            self.assertEqual(len(boom_nodes), 1, f"{name}.glb must export exactly one fsim:stowed_boom mesh node")


if __name__ == "__main__":
    unittest.main()
