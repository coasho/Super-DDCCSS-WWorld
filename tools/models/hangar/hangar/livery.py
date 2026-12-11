"""The paint and PBR surface maps on a design's 3D model.

aircraft/<name>/paint.toml (optional; a plain light grey without it):

    [paint]
    scheme = "camo"            # single | two-tone | camo | stripes
    colours = ["#8c98a4", "#5f6d7c"]   # the base, then the pattern (camo, stripes) or
                               # the upper and lower tones (two-tone)
    underside = "#b9c3cd"      # the belly (optional; the base otherwise)
    scale = 3.0                # m: the camouflage's patch size (camo)
    boundary = -0.2            # z (m) where a two-tone side turns to the underside
    radome = "#6c7480"         # the nose cone, back to radome_x (m)
    radome_x = 1.6
    bands = [{ x = [0.9, 0.95], colour = "#c8a020" }]   # rings of colour round the body, from/to x (m):
                               # a missile's markings (a yellow band: a live warhead; brown: a live motor)
    anti_glare = "#3d4249"     # the panel ahead of the windscreen, from/to (m)
    anti_glare_x = [1.6, 2.9]
    windows = "#1b2127"        # painted cockpit windows (a transport's, no canopy):
    windows_x = [2.4, 4.4]     # the side windows from/to x (m),
    windows_z = [1.95, 2.35]   # between these heights (m),
    windscreen_x = [2.3, 2.7]  # and the windscreen across the nose (seen from above
    windscreen_y = 0.95        # and ahead: its half width, m)
    window_boxes = [[x0, x1, z0, z1], ...]   # more side windows (m): a helicopter's doors
    front_boxes = [[half_width, z0, z1], ...] # windows seen from ahead (m), about the centre line;
                               # [y0, y1, z0, z1]: a pair either side of it, y0 to y1 out
    front = "forward"          # only faces looking forward are painted as seen from ahead; those
                               # looking aft take the side's paint (default "both": ahead and astern
                               # alike - a windscreen then shows on a tail cone too)
    canopy = "gold"            # the glass: clear | gold | dark
    panel_lines = 0.12         # how much darker the panel lines are (0: none)
    wear = 0.04                # a slight unevenness of the paint (0: none)
    gloss = 0.35               # 0 matte .. 1 glossy
    seed = 7

The model's skin is textured by where each triangle faces: seen from above,
from below, from the side (both sides alike) or from ahead - so a scheme is
drawn as it is in the plan and profile views of a real one. Alongside the
base-colour JPEG atlas, Livery.textures() builds paired linear PBR maps:
  - ORM (1024x1024 PNG: R = ambient occlusion, G = roughness, B = metallic)
  - Normal (1024x1024 PNG: tangent-space beveled panel lines, hatches, rivets,
    and subtle stressed-skin micro-waviness).
"""
import io
import os
import tomllib

import numpy as np

TOP, BOTTOM, SIDE, FRONT, FUSELAGE = range(5)
_FUSELAGE_WRAP = 5
SIZE = 2048
PBR_SIZE = 1024

# Designs with smooth radar-absorbent metallic topcoats and low-observable RAM edge bands
# (Su-57 intentionally excluded: real Su-57 uses conventional visible flush panels & splinter camo, not smooth RAM tape)
_STEALTH_DESIGNS = frozenset({"f22a", "f35a", "j20a", "b2", "b21", "rq170", "x47b"})


def _rgb(c):
    if isinstance(c, str):
        c = c.lstrip("#")
        return np.array([int(c[i:i + 2], 16) for i in (0, 2, 4)], float) / 255.0
    return np.asarray(c, float)


def _smoothstep(edge0, edge1, x):
    t = np.clip((x - edge0) / np.maximum(edge1 - edge0, 1e-6), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def _box_mask(u, v, u0, u1, v0, v1, feather, corner=0.0):
    """Anti-aliased signed-distance mask (0..1) of a rectangle with optional rounded corners."""
    if u1 <= u0 or v1 <= v0:
        return np.zeros_like(u, dtype=np.float32)
    hu, hv = 0.5 * (u1 - u0), 0.5 * (v1 - v0)
    cu, cv = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
    r = min(corner, 0.35 * min(hu, hv))
    du = np.abs(u - cu) - (hu - r)
    dv = np.abs(v - cv) - (hv - r)
    outside = np.hypot(np.maximum(du, 0.0), np.maximum(dv, 0.0))
    inside = np.minimum(np.maximum(du, dv), 0.0)
    sdf = outside + inside - r
    return (1.0 - _smoothstep(-feather, feather, sdf)).astype(np.float32)


def _hash2(ix, iy, seed):
    """Deterministic float32 hash in [0, 1) per integer grid cell."""
    h = (ix.astype(np.uint32) * np.uint32(374761393)
         + iy.astype(np.uint32) * np.uint32(668265263)
         + np.uint32(seed * 2246822519 & 0xFFFFFFFF))
    h = (h ^ (h >> np.uint32(13))) * np.uint32(1274126177)
    h = h ^ (h >> np.uint32(16))
    return (h & np.uint32(0x00FFFFFF)).astype(np.float32) / float(0x01000000)


class Livery:
    def __init__(self, aircraft, bounds):
        """bounds: the model's extent (design frame): [[x0, y0, z0], [x1, y1, z1]]."""
        spec = {}
        path = os.path.join(aircraft.dir, "paint.toml")
        if os.path.isfile(path):
            with open(path, "rb") as f:
                spec = tomllib.load(f).get("paint", {})
        self.spec = spec
        self.aircraft = aircraft
        self.scheme = spec.get("scheme", "single")
        if self.scheme not in ("single", "two-tone", "camo", "stripes", "splinter"):
            raise ValueError("%s: paint scheme must be single, two-tone, camo, stripes or splinter" % path)
        cols = [_rgb(c) for c in spec.get("colours", ["#a4abb3"])]
        self.base = cols[0]
        self.pattern = cols[1] if len(cols) > 1 else cols[0] * 0.8
        self.under = _rgb(spec["underside"]) if "underside" in spec else self.base
        self.seed = int(spec.get("seed", sum(map(ord, aircraft.name))))
        self.gloss = float(spec.get("gloss", 0.35))
        lo, hi = np.asarray(bounds[0], float), np.asarray(bounds[1], float)
        pad = 0.05
        self.x0, self.x1 = lo[0] - pad, hi[0] + pad
        b = max(abs(lo[1]), abs(hi[1])) + pad
        self.y0, self.y1 = -b, b
        self.z0, self.z1 = lo[2] - pad, hi[2] + pad
        L, S, H = self.x1 - self.x0, self.y1 - self.y0, self.z1 - self.z0
        g = 0.2  # m between cells
        # Primary fuselage body for seamless cylindrical (X, theta) mapping on aircraft with
        # painted cockpit windows, fuselage cheatlines/stripes, or horizontal two-tone demarcations.
        self._fuse = None
        if not self._is_ordnance():
            self._fuse = next((b for b in getattr(aircraft, "bodies", []) if getattr(b, "kind", "") == "fuselage"), None)
        self._use_fuselage = (
            self._fuse is not None
            and (
                bool(spec.get("windows"))
                or bool(spec.get("cheatline"))
                or self.scheme in ("two-tone", "stripes")
            )
        )
        # the atlas: top and bottom (x across, y down), then the side (x, z)
        # and the front (y, z) side by side; when cylindrical fuselage mapping is active,
        # pack FUSELAGE into the unused right-hand column [L+g..L+g+S, 0..2S+g] at high texel density
        # (or horizontally below SIDE for narrow-span rotorcraft/UAVs).
        wm, hm = L + g + S, 2.0 * S + H + 2.0 * g
        self.cells = {TOP: (0.0, 0.0), BOTTOM: (0.0, S + g), SIDE: (0.0, 2.0 * S + 2.0 * g),
                      FRONT: (L + g, 2.0 * S + 2.0 * g)}
        self._fuse_x0 = 0.0
        self._fuse_x1 = 1.0
        self._fuse_th0 = -np.pi - 0.35
        self._fuse_th1 = np.pi + 0.35
        self._fuse_size = (0.0, 0.0)
        self._fuse_vertical = True
        if self._use_fuselage:
            fx0 = float(self._fuse.x[0]) - 0.05
            fx1 = float(self._fuse.x[-1]) + 0.05
            fL = max(fx1 - fx0, 0.2)
            th_span = self._fuse_th1 - self._fuse_th0
            f_perim = max(0.5 * np.pi * (self._fuse.max_width + self._fuse.max_height), 0.4) * (th_span / (2.0 * np.pi))
            self._fuse_x0, self._fuse_x1 = fx0, fx1
            if S >= 1.8 and (2.0 * S + g) >= 0.65 * fL:
                # Fit into unused right-hand column without expanding wm/hm -> zero loss to wings/tails
                # and 1.5x-2.5x higher texel density on the fuselage nose & cockpit!
                fw_m = min(S, max(f_perim * 1.8, 0.72 * S))
                fh_m = min(2.0 * S + g, max(fL * 1.65, fL))
                self._fuse_vertical = True
                self._fuse_size = (fw_m, fh_m)
                self.cells[FUSELAGE] = (L + g, 0.0)
            else:
                fw_m = max(fL, L)
                fh_m = max(f_perim * 1.4, 0.28 * fw_m)
                self._fuse_vertical = False
                self._fuse_size = (fw_m, fh_m)
                self.cells[FUSELAGE] = (0.0, 2.0 * S + H + 3.0 * g)
                wm = max(wm, fw_m)
                hm = 2.0 * S + H + fh_m + 3.0 * g
        self.ppm = SIZE / max(wm, hm)
        self.L, self.S, self.H = L, S, H

    def _fuse_theta(self, p):
        """Bijective superellipse azimuth theta in [-pi, +pi] (0=top crown, +-pi/2=flanks, +-pi=belly keel)."""
        x = np.clip(p[:, 0], self._fuse.x[0], self._fuse.x[-1])
        w, top, bot, yc, _ = self._fuse.section(x)
        zc, _, _ = self._fuse.halves(x)
        hw = np.maximum(0.5 * w, 1e-4)
        hu = np.maximum(top - zc, 1e-4)
        hl = np.maximum(zc - bot, 1e-4)
        ny = (p[:, 1] - yc) / hw
        dz = p[:, 2] - zc
        nz = np.where(dz >= 0.0, dz / hu, dz / hl)
        return np.arctan2(ny, nz)

    def _on_fuselage(self, pts):
        """Boolean mask of 3D design-frame points lying on or within the fuselage body fillet envelope."""
        cx, cy, cz = pts[:, 0], pts[:, 1], pts[:, 2]
        in_x = (cx >= self._fuse.x[0] - 0.08) & (cx <= self._fuse.x[-1] + 0.08)
        xc = np.clip(cx, self._fuse.x[0], self._fuse.x[-1])
        w, top, bot, yc, _ = self._fuse.section(xc)
        zc, nt, nb = self._fuse.halves(xc)
        r_local = 0.5 * np.maximum(w, top - bot)
        margin = np.minimum(0.14, np.maximum(0.015, 0.16 * r_local))
        hw_m = 0.5 * w + margin
        hu_m = np.maximum(top - zc, 0.0) + margin
        hl_m = np.maximum(zc - bot, 0.0) + margin
        n_e = np.where(cz >= zc, nt, nb)
        h_m = np.where(cz >= zc, hu_m, hl_m)
        se = (np.abs(cy - yc) / np.maximum(hw_m, 1e-4)) ** n_e + (np.abs(cz - zc) / np.maximum(h_m, 1e-4)) ** n_e
        return in_x & (se <= 1.0)

    # -- where a point of the skin is in the atlas ---------------------------------------------
    def regions(self, normals, centroids=None):
        """Which way each face (its normal, design frame) looks: TOP, BOTTOM, SIDE, FRONT or FUSELAGE."""
        a = np.abs(normals)
        r = np.full(len(normals), SIDE)
        if self._is_ordnance():
            # Missiles/stores have no cockpit windscreen; never route nose-cone faces to FRONT
            # (which has no X coordinate and would drop radome/ordnance-band transitions).
            r[(a[:, 2] >= a[:, 1]) & (normals[:, 2] > 0)] = TOP
            r[(a[:, 2] >= a[:, 1]) & (normals[:, 2] <= 0)] = BOTTOM
            return r
        if centroids is None:
            # Preserve exact normal-only classification contract for unit tests / legacy callers.
            r[(a[:, 2] >= a[:, 0]) & (a[:, 2] >= a[:, 1]) & (normals[:, 2] > 0)] = TOP
            r[(a[:, 2] >= a[:, 0]) & (a[:, 2] >= a[:, 1]) & (normals[:, 2] <= 0)] = BOTTOM
            ahead = (a[:, 0] > a[:, 1]) & (a[:, 0] > a[:, 2])
            if self.spec.get("front", "both") == "forward":
                ahead &= normals[:, 0] < 0.0  # the design frame's x is aft
            r[ahead] = FRONT
            return r

        # For real 3D meshes (centroids available): NEVER route nose radomes, wing leading edges,
        # or engine cowlings to FRONT (which discards X and drops radome/wing-crown boundaries!).
        r[(a[:, 2] >= a[:, 1]) & (normals[:, 2] > 0)] = TOP
        r[(a[:, 2] >= a[:, 1]) & (normals[:, 2] <= 0)] = BOTTOM
        on_fuse = self._on_fuselage(centroids) if self._use_fuselage else np.zeros(len(normals), bool)
        if self._use_fuselage:
            r[on_fuse] = FUSELAGE

        overrides = self.spec.get("region_overrides", [])
        if overrides:
            reg_map = {"top": TOP, "bottom": BOTTOM, "side": SIDE, "front": FRONT, "fuselage": FUSELAGE}
            cx, cy, cz = centroids[:, 0], centroids[:, 1], centroids[:, 2]
            for ov in overrides:
                box = ov["box"]
                x0, x1, y0, y1, z0, z1 = (float(v) for v in box)
                yy = np.abs(cy) if ov.get("mirror_y", True) else cy
                m = (cx >= x0) & (cx <= x1) & (yy >= y0) & (yy <= y1) & (cz >= z0) & (cz <= z1)
                if "nx_max" in ov:
                    m &= normals[:, 0] <= float(ov["nx_max"])
                if "ny_min" in ov:
                    m &= np.abs(normals[:, 1]) >= float(ov["ny_min"])
                if "nz_min" in ov:
                    m &= normals[:, 2] >= float(ov["nz_min"])
                # Fuselage faces already live on one seamless cylindrical 3D chart; keep external
                # overrides (e.g. UH-60 T700 nacelle inlets above the fuselage roof) intact.
                if self._use_fuselage:
                    m &= ~on_fuse
                r[m] = reg_map[str(ov["region"]).lower()]
        return r

    def _fuse_uv_from_x_theta(self, x, theta):
        cu, cv = self.cells[FUSELAGE]
        fw_m, fh_m = self._fuse_size
        fx = np.clip((x - self._fuse_x0) / max(self._fuse_x1 - self._fuse_x0, 1e-6), 0.0, 1.0)
        ft = np.clip((theta - self._fuse_th0) / max(self._fuse_th1 - self._fuse_th0, 1e-6), 0.0, 1.0)
        if self._fuse_vertical:
            a, b = ft * fw_m, fx * fh_m
        else:
            a, b = fx * fw_m, ft * fh_m
        u = np.clip((cu + a) * self.ppm / SIZE, 0.0, 1.0)
        v = np.clip((cv + b) * self.ppm / SIZE, 0.0, 1.0)
        return u, v

    def uv(self, p, region):
        """Texture coordinates (0..1, v down) of points p (design frame) drawn in their region."""
        p = np.asarray(p, float)
        u = np.empty(len(p))
        v = np.empty(len(p))
        for reg, (cu, cv) in self.cells.items():
            if reg == FUSELAGE:
                continue
            k = region == reg
            if not np.any(k):
                continue
            if reg in (TOP, BOTTOM):
                a, b = p[k, 0] - self.x0, p[k, 1] - self.y0
            elif reg == SIDE:
                a, b = p[k, 0] - self.x0, self.z1 - p[k, 2]
            else:
                a, b = p[k, 1] - self.y0, self.z1 - p[k, 2]
            u[k] = np.clip((cu + a) * self.ppm / SIZE, 0.0, 1.0)
            v[k] = np.clip((cv + b) * self.ppm / SIZE, 0.0, 1.0)
        if FUSELAGE in self.cells:
            kf = (region == FUSELAGE) | (region == _FUSELAGE_WRAP)
            if np.any(kf):
                th = self._fuse_theta(p[kf])
                wrap = region[kf] == _FUSELAGE_WRAP
                th = np.where(wrap & (th < 0.0), th + 2.0 * np.pi, th)
                u[kf], v[kf] = self._fuse_uv_from_x_theta(p[kf, 0], th)
        return np.stack([u, v], axis=1)

    def split(self, v, n, t, face_normals=None):
        """The mesh (vertices v, normals n, triangles t; design frame) with its
        vertices split where its faces look different ways; returns (v, n, t, uv)."""
        if face_normals is None:
            e1, e2 = v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]]
            face_normals = np.cross(e1, e2)
            face_normals /= np.maximum(np.linalg.norm(face_normals, axis=1), 1e-12)[:, None]
        centroids = v[t].mean(axis=1)
        reg = self.regions(face_normals, centroids=centroids)
        corner_reg = np.broadcast_to(reg[:, None], t.shape).copy()

        pole_corners = None
        if self._use_fuselage and np.any(reg == FUSELAGE):
            f_idx = np.flatnonzero(reg == FUSELAGE)
            f_tris = t[f_idx]
            all_th = self._fuse_theta(v)
            xc = np.clip(v[:, 0], self._fuse.x[0], self._fuse.x[-1])
            w_v, top_v, bot_v, _, _ = self._fuse.section(xc)
            is_pole_v = (w_v < 0.025) | ((top_v - bot_v) < 0.025)

            tri_th = all_th[f_tris]
            tri_pole = is_pole_v[f_tris]
            # Handle bottom-keel +-pi wrap seam on non-pole vertices
            valid_th = np.where(tri_pole, np.nan, tri_th)
            with np.errstate(all="ignore"):
                span_th = np.nanmax(valid_th, axis=1) - np.nanmin(valid_th, axis=1)
            wraps = np.isfinite(span_th) & (span_th > np.pi)
            if np.any(wraps):
                w_rows = f_idx[wraps]
                neg = (tri_th[wraps] < 0.0) & (~tri_pole[wraps])
                cr = corner_reg[w_rows]
                cr[neg] = _FUSELAGE_WRAP
                corner_reg[w_rows] = cr
                tri_th[wraps] = np.where(neg, tri_th[wraps] + 2.0 * np.pi, tri_th[wraps])

            # Pole vertices (nose/tail tip): assign each touching triangle its own pole corner
            # at the non-pole corners' mean theta so the tip never smears across theta=0.
            has_pole = np.any(tri_pole, axis=1)
            if np.any(has_pole):
                pole_corners = {}
                for loc_i in np.flatnonzero(has_pole):
                    tri_i = int(f_idx[loc_i])
                    ths = tri_th[loc_i]
                    pmask = tri_pole[loc_i]
                    mean_th = float(np.mean(ths[~pmask])) if np.any(~pmask) else 0.0
                    for c_j in np.flatnonzero(pmask):
                        pole_corners[(tri_i, int(c_j))] = mean_th

        key = (t.astype(np.int64) * 8 + corner_reg.astype(np.int64)).ravel()
        uniq, inv = np.unique(key, return_inverse=True)
        vi, ri = uniq // 8, uniq % 8
        out_v = v[vi]
        out_n = n[vi]
        out_t = inv.reshape(-1, 3)
        out_uv = self.uv(out_v, ri)

        if pole_corners:
            extra_v, extra_n, extra_uv = [], [], []
            base_idx = len(out_v)
            for (tri_i, c_j), mean_th in pole_corners.items():
                orig_vi = int(t[tri_i, c_j])
                extra_v.append(v[orig_vi])
                extra_n.append(n[orig_vi])
                u_p, v_p = self._fuse_uv_from_x_theta(np.array([v[orig_vi, 0]]), np.array([mean_th]))
                extra_uv.append([float(u_p[0]), float(v_p[0])])
                out_t[tri_i, c_j] = base_idx
                base_idx += 1
            out_v = np.vstack([out_v, np.asarray(extra_v, float)])
            out_n = np.vstack([out_n, np.asarray(extra_n, float)])
            out_uv = np.vstack([out_uv, np.asarray(extra_uv, float)])

        return out_v, out_n, out_t, out_uv

    # -- noise and surface helpers -------------------------------------------------------------
    def _noise(self, shape, cells, rng):
        """A smooth random field over an image shape, about cells blotches across."""
        from PIL import Image
        h, w = shape
        cw, ch = max(2, int(round(cells[0]))), max(2, int(round(cells[1])))
        a = rng.random((ch, cw)).astype(np.float32)
        im = Image.fromarray(a).resize((w, h), Image.BICUBIC)
        return np.asarray(im)

    def _is_stealth(self):
        return getattr(self.aircraft, "name", "").lower() in _STEALTH_DESIGNS

    def _is_ordnance(self):
        return getattr(self.aircraft, "category", "") in ("missile", "store")

    def _afterburner_decks(self):
        """Aft titanium deck envelopes [(x_start, x_end, y_abs_max, z_lo, z_hi)] around
        afterburning turbofan nozzles (F-15C, Su-27, MiG-29, F-22A, Su-57, F/A-18, etc.)."""
        from .shape.airframe import nozzle_size
        out = []
        for e in getattr(self.aircraft, "engines", []):
            if getattr(e, "type", "") != "turbofan" or not getattr(e, "thrust_wet_kn", 0.0):
                continue
            d, length = nozzle_size(e)
            ex = np.asarray(e.prop_position, float)
            r = 0.5 * d
            # Heat-tempered titanium deck stretches ~1.5-2.1 nozzle diameters forward of exit
            x_end = float(ex[0]) - 0.15 * length
            x_start = float(ex[0]) - max(1.55 * d, 1.30 * length)
            y_outer = abs(float(ex[1])) + 1.15 * r
            y_inner = max(0.0, abs(float(ex[1])) - 1.15 * r)
            out.append((x_start, x_end, y_inner, y_outer, float(ex[2]) - 1.10 * r, float(ex[2]) + 1.10 * r))
        return out

    # -- subtle hairline panel joints, leading edges, and root AO ------------------------------
    WIDTH = 0.005  # m, hairline half-width (scaled to crisp ~1 px at 2048px atlas)

    def _surface_details(self, reg, X, Y, Z, px_m):
        """Continuous anti-aliased surface masks over a cell:
        (groove, rivet, hatch_edge, leading_edge, root_ao, panel_id_u, panel_id_v)."""
        a = self.aircraft
        shape = X.shape
        groove = np.zeros(shape, np.float32)
        rivet = np.zeros(shape, np.float32)
        hatch_edge = np.zeros(shape, np.float32)
        leading_edge = np.zeros(shape, np.float32)
        root_ao = np.ones(shape, np.float32)
        covered = np.zeros(shape, bool)

        # True hairline seams: ~0.65 px half-width at 2048px (never thick graph-paper bars)
        hw = max(self.WIDTH, 0.55 * px_m)
        aa = max(0.55 * px_m, 0.002)
        # Wide realistic fuselage production sections (not dense 0.8 m sausage rings)
        frame_step = float(np.clip(self.L / 6.0, 2.2, 4.8))
        rib_step = float(np.clip(self.S / 8.0, 1.35, 3.2))

        panel_u = np.floor((X - self.x0) / frame_step).astype(np.int32)
        panel_v = np.floor(((Y if Y is not None else Z) - (self.y0 if Y is not None else self.z0)) / rib_step).astype(np.int32)

        def line_profile(dist, half_w=hw):
            return (1.0 - _smoothstep(max(0.0, half_w - aa), half_w + aa, np.abs(dist))).astype(np.float32)

        for surf in getattr(a, "surfaces", []):
            is_fin = surf.kind in ("fin", "vtail")
            # Single vertical fin lives in SIDE; twin canted fins project onto both SIDE and TOP
            if is_fin and not surf.mirror:
                if reg != SIDE:
                    continue
                use_z = True
            elif is_fin and surf.mirror:
                if reg == BOTTOM:
                    continue
                use_z = (reg == SIDE)
            else:
                if reg == SIDE:
                    continue
                use_z = False

            span = Z if use_z else np.abs(Y)
            secs = surf.sections
            for s0, s1 in zip(secs[:-1], secs[1:]):
                k0, k1 = (s0.le[2], s1.le[2]) if use_z else (abs(s0.le[1]), abs(s1.le[1]))
                if abs(k1 - k0) < 0.05:
                    continue
                t = (span - k0) / (k1 - k0)
                inside_span = (t >= 0.0) & (t <= 1.0)
                x_le = s0.le[0] + t * (s1.le[0] - s0.le[0])
                chord = np.maximum(s0.chord + t * (s1.chord - s0.chord), 1e-6)
                f = (X - x_le) / chord
                inside = inside_span & (f >= 0.0) & (f <= 1.0)
                if not np.any(inside):
                    continue
                covered |= inside

                # Leading-edge anti-erosion strip (and trailing-edge + sawtooth RAM bands on 5th-gen stealth)
                saw = 0.0
                if self._is_stealth() and bool(self.spec.get("ram_sawtooth", True)):
                    # Authentic sawtooth zig-zag RAM edge tape along wing/tail leading & trailing edges
                    saw_period = max(0.35, 0.14 * abs(k1 - k0))
                    tri = np.abs(((span - k0) / saw_period) % 1.0 - 0.5) * 2.0
                    saw = 0.032 * tri
                le_frac = 0.085 if bool(self.spec.get("deice_boots", False)) else 0.055
                le_strip = inside & (f < (le_frac + saw))
                leading_edge = np.maximum(leading_edge, np.where(le_strip, 1.0 - _smoothstep(0.55 * le_frac + saw, le_frac + saw, f), 0.0))
                if self._is_stealth():
                    te_strip = inside & (f > (0.945 - saw))
                    leading_edge = np.maximum(leading_edge, np.where(te_strip, _smoothstep(0.945 - saw, 0.970 - saw, f), 0.0))

                # Only authentic aerodynamic control hinge/spar lines (leading-edge flap/slat & trailing-edge control hinge)
                spar_specs = ((0.16, 0.50), (0.70, 0.80)) if self._is_stealth() else ((0.16, 0.80), (0.68, 0.95))
                for c, strength in spar_specs:
                    d_spar = (f - c) * chord
                    g = line_profile(d_spar, hw * 0.85) * strength
                    groove = np.maximum(groove, np.where(inside, g, 0.0))

                # Wing/tail root crease occlusion (soft realistic darkening where surface meets fuselage)
                if not use_z and k0 < 2.2:
                    dist_root = np.abs(span - k0)
                    root_ao = np.minimum(root_ao, np.where(inside, 0.84 + 0.16 * _smoothstep(0.0, 0.38, dist_root), 1.0))

                # Large-scale wing panel IDs for subtle tonal modulation
                wi = np.floor(f * 2.0).astype(np.int32)
                wj = np.floor((span - k0) / rib_step).astype(np.int32)
                panel_u = np.where(inside, wi + 100, panel_u)
                panel_v = np.where(inside, wj + 100, panel_v)

        body_mask = np.zeros(shape, bool)
        if reg in (TOP, BOTTOM):
            for b in getattr(a, "bodies", []):
                if b.kind not in ("fuselage", "nacelle", "intake", "boom"):
                    continue
                hw_b = np.interp(X, b.x, 0.5 * b.w, left=0.0, right=0.0)
                yc = np.interp(X, b.x, b.y)
                body_mask |= np.abs(Y - yc) < hw_b
                if b.mirror:
                    body_mask |= np.abs(Y + yc) < hw_b
                # Subtle fuselage-wing junction AO outside fuselage flanks
                edge_dist = np.abs(np.abs(Y - yc) - hw_b)
                near_flank = (hw_b > 0.05) & (edge_dist < 0.30)
                root_ao = np.minimum(root_ao, np.where(near_flank, 0.86 + 0.14 * _smoothstep(0.0, 0.30, edge_dist), 1.0))
        elif reg == SIDE:
            body_mask = ~covered

        # Zero arbitrary fuselage/wing grid cuts: real aircraft skins only show authentic control hinges,
        # radome seams, and root creases (never invented uniform sausage rings or graph-paper ribs).
        # Mask leading/trailing-edge RAM tapes and rubber de-icing boots strictly outside fuselage/nacelle bodies
        # so internal aerodynamic lift-carrythrough root sections (y = 0) NEVER paint stripes across fuselage bellies/spines!
        if reg in (TOP, BOTTOM):
            leading_edge = np.where(body_mask, 0.0, leading_edge)

        return groove, rivet, hatch_edge, leading_edge, root_ao, panel_u, panel_v

    def _ordnance_details(self, reg, X, Y, Z, px_m):
        """Crisp structural section rings, seeker collar, and umbilical raceway for missiles & stores."""
        shape = X.shape
        groove = np.zeros(shape, np.float32)
        raceway = np.zeros(shape, np.float32)
        metal_band = np.zeros(shape, np.float32)
        hw = max(0.0045, 1.15 * px_m)
        aa = max(0.65 * px_m, 0.0018)

        if X is not None:
            L = max(self.x1 - self.x0 - 0.1, 0.5)
            # Authentic missile section joints: seeker/guidance/warhead/motor/tail-actuator bulkheads
            fracs = (0.18, 0.30, 0.45, 0.60, 0.78, 0.90)
            for f in fracs:
                xj = self.x0 + 0.05 + f * L
                d = np.abs(X - xj)
                groove = np.maximum(groove, 1.0 - _smoothstep(hw - aa, hw + aa, d))
            # Metallic tail actuator / nozzle collar at the rear 12% of the missile
            x_tail = self.x0 + 0.05 + 0.88 * L
            metal_band = _smoothstep(x_tail - 2.0 * aa, x_tail + 2.0 * aa, X)
            # Dorsal umbilical cable raceway strip (visible in TOP view along y=0)
            if reg == TOP and Y is not None:
                in_x = _smoothstep(self.x0 + 0.25 * L, self.x0 + 0.28 * L, X) * (
                    1.0 - _smoothstep(self.x0 + 0.86 * L, self.x0 + 0.89 * L, X))
                raceway = in_x * (1.0 - _smoothstep(0.012, 0.018, np.abs(Y)))
        return groove.astype(np.float32), raceway.astype(np.float32), metal_band.astype(np.float32)

    def _render_maps(self, want_pbr=True):
        """Render the 2048x2048 sRGB baseColor plus optional paired 1024x1024 ORM & Normal maps."""
        from PIL import Image
        rng = np.random.default_rng(self.seed)
        img = np.zeros((SIZE, SIZE, 3), np.float32)
        img[:] = self.under

        if want_pbr:
            orm = np.zeros((SIZE, SIZE, 3), np.float32)
            base_rough = float(np.clip(1.0 - 0.62 * self.gloss, 0.22, 0.85))
            base_metal = 0.26 if self._is_stealth() else (0.14 if self._is_ordnance() else 0.12)
            orm[:, :, 0] = 1.0
            orm[:, :, 1] = base_rough
            orm[:, :, 2] = base_metal
            height_atlas = np.zeros((SIZE, SIZE), np.float32)
        else:
            orm = None
            height_atlas = None

        spec = self.spec
        scale = float(spec.get("scale", 3.0))
        radome, radome_x = spec.get("radome"), float(spec.get("radome_x", 0.0))
        glare, glare_x = spec.get("anti_glare"), spec.get("anti_glare_x", [0.0, 0.0])
        win = spec.get("windows")
        win_x, win_z = spec.get("windows_x", [0.0, 0.0]), spec.get("windows_z", [0.0, 0.0])
        screen_x, screen_y = spec.get("windscreen_x", [0.0, 0.0]), float(spec.get("windscreen_y", 0.95))
        lines = float(spec.get("panel_lines", 0.12))
        wear = float(spec.get("wear", 0.04))
        boundary = float(spec.get("boundary", 0.0))

        is_stealth = self._is_stealth()
        is_ordnance = self._is_ordnance()
        decks = self._afterburner_decks() if not is_ordnance else []
        px_m = 1.0 / self.ppm

        base_rough = float(np.clip(1.0 - 0.62 * self.gloss, 0.22, 0.85))
        if is_stealth:
            # Have Glass / RAM satin-metallic sheen (real F-22A / F-35A / J-20A)
            base_rough = float(np.clip(base_rough * 0.78, 0.36, 0.56))
            base_metal = 0.28
        elif is_ordnance:
            if self.gloss < 0.25:
                base_rough = float(np.clip(1.0 - 0.62 * self.gloss, 0.36, 0.88))
                base_metal = 0.08
            else:
                base_rough = 0.36
                base_metal = 0.12
        else:
            base_metal = 0.03 if self.gloss < 0.15 else (0.14 if self.gloss >= 0.45 else 0.10)

        for reg, (cu, cv) in self.cells.items():
            if reg == FUSELAGE:
                w_m, h_m = self._fuse_size
            else:
                w_m = self.L if reg != FRONT else self.S
                h_m = self.S if reg in (TOP, BOTTOM) else self.H
            c0, r0 = int(cu * self.ppm), int(cv * self.ppm)
            w, h = int(np.ceil(w_m * self.ppm)) + 1, int(np.ceil(h_m * self.ppm)) + 1
            w, h = min(w, SIZE - c0), min(h, SIZE - r0)
            a = np.arange(w, dtype=np.float32) / self.ppm
            b = np.arange(h, dtype=np.float32) / self.ppm
            A, B = np.meshgrid(a, b)
            Th = None
            c_th = None
            s_th = None
            px_cell_m = px_m
            if reg in (TOP, BOTTOM):
                X, Y, Z = self.x0 + A, self.y0 + B, None
            elif reg == SIDE:
                X, Y, Z = self.x0 + A, None, self.z1 - B
            elif reg == FRONT:
                X, Y, Z = None, self.y0 + A, self.z1 - B
            else:
                # Seamless bijective cylindrical superellipse fuselage chart: exact 3D (X, Y, Z) per pixel!
                fx0, fx1 = self._fuse_x0, self._fuse_x1
                th0, th1 = self._fuse_th0, self._fuse_th1
                if self._fuse_vertical:
                    X = (fx0 + (B / max(h_m, 1e-6)) * (fx1 - fx0)).astype(np.float32)
                    Th_raw = (th0 + (A / max(w_m, 1e-6)) * (th1 - th0)).astype(np.float32)
                    px_cell_m = max(fx1 - fx0, 0.1) / max(float(h), 1.0)
                else:
                    X = (fx0 + (A / max(w_m, 1e-6)) * (fx1 - fx0)).astype(np.float32)
                    Th_raw = (th0 + (B / max(h_m, 1e-6)) * (th1 - th0)).astype(np.float32)
                    px_cell_m = max(fx1 - fx0, 0.1) / max(float(w), 1.0)
                # Periodic wrap into [-pi, +pi] so keel wrap pad is pixel-exact across +-pi
                Th = ((Th_raw + np.pi) % (2.0 * np.pi) - np.pi).astype(np.float32)
                xc = np.clip(X, self._fuse.x[0], self._fuse.x[-1])
                w_x, top_x, bot_x, yc_x, _ = self._fuse.section(xc)
                zc_x, nt_x, nb_x = self._fuse.halves(xc)
                s_th = np.sin(Th)
                c_th = np.cos(Th)
                n_exp = np.where(c_th >= 0.0, nt_x, nb_x)
                h_rad = np.where(c_th >= 0.0, top_x - zc_x, zc_x - bot_x)
                r_se = np.power(
                    np.maximum(np.power(np.abs(s_th), n_exp) + np.power(np.abs(c_th), n_exp), 1e-12),
                    -1.0 / n_exp,
                )
                Y = (yc_x + 0.5 * w_x * r_se * s_th).astype(np.float32)
                Z = (zc_x + h_rad * r_se * c_th).astype(np.float32)

            cell = np.zeros((h, w, 3), np.float32)
            c_ao = np.ones((h, w), np.float32)
            c_rough = np.full((h, w), base_rough, np.float32)
            c_metal = np.full((h, w), base_metal, np.float32)
            c_height = np.zeros((h, w), np.float32)

            lower = self.under if "underside" in spec else self.pattern
            below = Z < boundary if Z is not None else None
            if reg == BOTTOM:
                cell[:] = self.under if self.scheme != "two-tone" else lower
            elif self.scheme == "two-tone":
                cell[:] = self.base
                if reg == TOP and Y is not None and "crown_half_w" in spec:
                    # Airliner / AWACS white upper fuselage crown over Aircraft Gray wings & tailplanes (E-3G, RC-135W)
                    chw = float(spec["crown_half_w"])
                    fe_c = max(0.06, 2.0 * px_m)
                    m_wing = _smoothstep(chw - fe_c, chw + fe_c, np.abs(Y))
                    for ccx, ccy, ccr in spec.get("crown_keep_circles", []):
                        in_c = 1.0 - _smoothstep(float(ccr) - fe_c, float(ccr) + fe_c, np.hypot(X - float(ccx), Y - float(ccy)))
                        m_wing = m_wing * (1.0 - in_c)
                    m_wing3 = m_wing[:, :, None]
                    cell = cell * (1.0 - m_wing3) + lower * m_wing3
                if reg == SIDE and X is not None and Z is not None and "crown_half_w" in spec and self._use_fuselage:
                    # With the fuselage on its own cylindrical chart, SIDE holds non-fuselage surfaces
                    # (vertical fin, wingtips, engine nacelles, rotodome edge/struts): paint ADC Gray
                    # cleanly everywhere except high rotodome/struts kept white above crown_keep_circles.
                    cell[:] = lower
                    if spec.get("crown_keep_circles"):
                        fe_c = max(0.06, 2.0 * px_m)
                        m_dome = np.zeros((h, w), np.float32)
                        for ccx, _ccy, ccr in spec.get("crown_keep_circles", []):
                            in_x_d = 1.0 - _smoothstep(float(ccr) - fe_c, float(ccr) + fe_c, np.abs(X - float(ccx)))
                            in_z_d = _smoothstep(float(spec.get("crown_z_max", 2.0)) - fe_c, float(spec.get("crown_z_max", 2.0)) + fe_c, Z)
                            m_dome = np.maximum(m_dome, in_x_d * in_z_d)
                        cell = cell * (1.0 - m_dome[:, :, None]) + self.base * m_dome[:, :, None]
                elif reg == SIDE and X is not None and Z is not None and "crown_z_max" in spec:
                    # Keep vertical tail fin above fuselage crown in Aircraft Gray (E-3G, RC-135W) while tailcone spine stays white
                    fe_c = max(0.06, 2.0 * px_m)
                    m_fin = _smoothstep(float(spec["crown_z_max"]) - fe_c, float(spec["crown_z_max"]) + fe_c, Z)
                    if "crown_x_end" in spec:
                        m_fin = m_fin * _smoothstep(float(spec["crown_x_end"]) - fe_c, float(spec["crown_x_end"]) + fe_c, X)
                    cell = cell * (1.0 - m_fin[:, :, None]) + lower * m_fin[:, :, None]
                if "upper_x_start" in spec and X is not None and reg in (TOP, SIDE, FUSELAGE):
                    # USAF Hill Gray II stepped forward nose cheeks (F-16C: lighter FS 36270 ahead of windscreen)
                    ux0 = float(spec["upper_x_start"])
                    fe_u = max(0.05, 1.8 * px_cell_m)
                    m_fwd = (1.0 - _smoothstep(ux0 - fe_u, ux0 + fe_u, X))[:, :, None]
                    cell = cell * (1.0 - m_fwd) + self.pattern * m_fwd
                if below is not None and not (reg == SIDE and "crown_half_w" in spec and self._use_fuselage):
                    # Crisp feathered paint line instead of jagged 1-px stairsteps
                    fe_b = max(1.5 * px_cell_m, 0.008)
                    m_low = (1.0 - _smoothstep(boundary - fe_b, boundary + fe_b, Z))[:, :, None]
                    cell = cell * (1.0 - m_low) + lower * m_low
                # Draw fuselage cheatline strictly on the cylindrical FUSELAGE chart (or legacy SIDE if no fuselage chart),
                # never bleeding onto outboard engine nacelles or wings!
                if ((reg == FUSELAGE) or (reg == SIDE and not self._use_fuselage)) and X is not None and Z is not None and spec.get("cheatline"):
                    cl = spec["cheatline"]
                    cz = float(cl["z"])
                    ch = float(cl.get("half_h", 0.12))
                    cx1 = float(cl.get("x_end", self.x1))
                    cx0 = float(cl.get("x_start", radome_x if radome is not None else self.x0))
                    ccol = _rgb(cl.get("colour", "#1d2b3e")).astype(np.float32)
                    m_cl = _box_mask(X, Z, cx0, cx1, cz - ch, cz + ch, max(1.3 * px_cell_m, 0.008), corner=0.0)
                    cell = cell * (1.0 - m_cl[:, :, None]) + ccol * m_cl[:, :, None]
            else:
                cell[:] = self.base
                if self.scheme == "camo":
                    f = (self._noise((h, w), (w_m / scale, h_m / scale), rng)
                         + 0.35 * self._noise((h, w), (2.5 * w_m / scale, 2.5 * h_m / scale), rng))
                    if bool(spec.get("symmetric", False)) and reg in (TOP, BOTTOM):
                        f = 0.5 * (f + f[::-1, :])
                    m_pat = _smoothstep(0.67, 0.71, f)[:, :, None]
                    cell = cell * (1.0 - m_pat) + self.pattern * m_pat
                    c_rough += 0.04 * m_pat[:, :, 0]
                    if len(spec.get("colours", [])) >= 3:
                        c3 = _rgb(spec["colours"][2]).astype(np.float32)
                        m3 = _smoothstep(0.84, 0.88, f)[:, :, None]
                        cell = cell * (1.0 - m3) + c3 * m3
                elif self.scheme == "splinter":
                    if bool(spec.get("pixel_core", False)):
                        # Production Russian VKS Su-57 digital pixel scheme: dark slate core + pale ice-blue outer edges
                        u_c = X if X is not None else Y
                        v_c = Y if Y is not None else Z
                        q_step = max(0.16, float(scale) * 0.18)
                        qu = np.floor(u_c / q_step) * q_step
                        qv = np.floor(v_c / q_step) * q_step
                        if reg in (TOP, BOTTOM):
                            cx_core = self.x0 + 0.54 * self.L
                            dx_n = np.abs(qu - cx_core) / max(0.36 * self.L, 1.0)
                            dy_n = np.abs(qv) / max(0.30 * self.S, 1.0)
                            core_r = np.hypot(dx_n, dy_n)
                        else:
                            cx_core = self.x0 + 0.54 * self.L
                            dx_n = np.abs(qu - cx_core) / max(0.42 * self.L, 1.0)
                            dz_n = np.maximum(0.0, (qv - (self.z0 + 0.45 * self.H)) / max(0.50 * self.H, 0.5))
                            core_r = np.hypot(dx_n, dz_n)
                        h_pix = _hash2(np.floor(qu / q_step).astype(np.int32),
                                       np.floor(qv / q_step).astype(np.int32), self.seed + 37)
                        # Pixelated transition zone: dark core inside core_r < 0.85, fragmented blocks 0.72..1.18
                        m_pat = ((core_r + 0.34 * (h_pix - 0.5)) < 0.92).astype(np.float32)[:, :, None]
                        cell = cell * (1.0 - m_pat) + self.pattern * m_pat
                        c_rough += 0.03 * m_pat[:, :, 0]
                    else:
                        # Crisp asymmetric hard-edged geometric stealth splinter (PLAAF J-20A)
                        u_c = X if X is not None else Y
                        v_c = Y if Y is not None else Z
                        ang = np.radians(float(spec.get("splinter_deg", 32.0)))
                        ca, sa = np.cos(ang), np.sin(ang)
                        ru = u_c * ca + v_c * sa
                        rv = -u_c * sa + v_c * ca
                        step_u = max(0.35, float(scale))
                        step_v = max(0.28, float(scale) * 0.65)
                        q_step = max(0.18, step_u * 0.22)
                        qu = np.floor(ru / q_step) * q_step
                        qv = np.floor(rv / q_step) * q_step
                        iu = np.floor(qu / step_u).astype(np.int32)
                        iv = np.floor(qv / step_v).astype(np.int32)
                        h_blk = _hash2(iu, iv, self.seed + 17)
                        iu2 = np.floor((u_c * 0.82 - v_c * 0.57) / (step_u * 1.45)).astype(np.int32)
                        iv2 = np.floor((u_c * 0.57 + v_c * 0.82) / (step_v * 1.35)).astype(np.int32)
                        h_blk2 = _hash2(iu2, iv2, self.seed + 91)
                        m_pat = (((h_blk > 0.54) | (h_blk2 > 0.68)).astype(np.float32))[:, :, None]
                        cell = cell * (1.0 - m_pat) + self.pattern * m_pat
                        c_rough += 0.03 * m_pat[:, :, 0]
                elif self.scheme == "stripes" and Z is not None and ((reg == FUSELAGE) or (not self._use_fuselage)):
                    fe_s = max(px_cell_m, 0.005)
                    m_st = (_smoothstep(boundary - 0.12 - fe_s, boundary - 0.12 + fe_s, Z)
                            * (1.0 - _smoothstep(boundary - fe_s, boundary + fe_s, Z)))[:, :, None]
                    cell = cell * (1.0 - m_st) + self.pattern * m_st
                if below is not None and "underside" in spec and self.scheme != "stripes":
                    fe_b = max(1.5 * px_cell_m, 0.008)
                    m_low = (1.0 - _smoothstep(boundary - fe_b, boundary + fe_b, Z))[:, :, None]
                    cell = cell * (1.0 - m_low) + self.under * m_low

            # -- Oxidized bare-titanium aft engine decks on afterburning jets -------------------
            # On twin-engine jets, SIDE projection shares (X, Z) with outboard tail booms and
            # ventral fins, so restrict titanium decks on multi-engine jets to TOP/BOTTOM/FUSELAGE.
            ti_mask = np.zeros((h, w), np.float32)
            if decks and X is not None and reg != FRONT and (reg != SIDE or len(decks) == 1):
                heat_grad = np.zeros((h, w), np.float32)
                for x_s, x_e, y_in, y_out, z_lo, z_hi in decks:
                    mx = _smoothstep(x_s - 0.06, x_s + 0.06, X) * (1.0 - _smoothstep(x_e - 0.04, x_e + 0.04, X))
                    if reg == FUSELAGE:
                        ay = np.abs(Y)
                        my = _smoothstep(y_in - 0.05, y_in + 0.05, ay) * (1.0 - _smoothstep(y_out - 0.05, y_out + 0.05, ay))
                        mz = _smoothstep(z_lo - 0.05, z_lo + 0.05, Z) * (1.0 - _smoothstep(z_hi - 0.05, z_hi + 0.05, Z))
                        ml = my * mz
                    elif reg in (TOP, BOTTOM):
                        ay = np.abs(Y)
                        ml = _smoothstep(y_in - 0.05, y_in + 0.05, ay) * (1.0 - _smoothstep(y_out - 0.05, y_out + 0.05, ay))
                    else:
                        ml = _smoothstep(z_lo - 0.05, z_lo + 0.05, Z) * (1.0 - _smoothstep(z_hi - 0.05, z_hi + 0.05, Z))
                    m = mx * ml
                    ti_mask = np.maximum(ti_mask, m)
                    g = np.clip((X - x_s) / max(x_e - x_s, 0.1), 0.0, 1.0)
                    heat_grad = np.maximum(heat_grad, m * g)
                if np.any(ti_mask > 0.01):
                    # Cool satin titanium forward -> warm straw/blued heat-temper near nozzle
                    ti_cool = np.array([0.40, 0.41, 0.43], np.float32)
                    ti_warm = np.array([0.33, 0.30, 0.28], np.float32)
                    ti_blue = np.array([0.26, 0.28, 0.34], np.float32)
                    t_col = (ti_cool * (1.0 - heat_grad[:, :, None]) + ti_warm * heat_grad[:, :, None])
                    blue_band = np.exp(-((heat_grad - 0.65) / 0.22) ** 2)[:, :, None]
                    t_col = t_col * (1.0 - 0.32 * blue_band) + ti_blue * (0.32 * blue_band)
                    # Subtle longitudinal brushed titanium tone without sharp reflective normal cliffs
                    lat_c = Y if Y is not None else Z
                    ti_seam = (1.0 - _smoothstep(0.004, 0.010, np.abs(((lat_c / 0.34) % 1.0 - 0.5) * 0.34)))
                    t_col *= (1.0 - 0.07 * ti_seam)[:, :, None]
                    m3 = ti_mask[:, :, None]
                    cell = cell * (1.0 - m3) + t_col * m3
                    c_metal = c_metal * (1.0 - ti_mask) + 0.78 * ti_mask
                    c_rough = c_rough * (1.0 - ti_mask) + (0.35 + 0.09 * heat_grad) * ti_mask

            # -- Dielectric radome & rain-erosion tip cap ---------------------------------------
            radome_mask = np.zeros((h, w), np.float32)
            if radome is not None and X is not None:
                fe = max(1.4 * px_cell_m, 0.004)
                radome_mask = (1.0 - _smoothstep(radome_x - fe, radome_x + fe, X)).astype(np.float32)
                rcol = _rgb(radome).astype(np.float32)
                # Subtle dark rain-erosion cap at the very nose tip on aircraft radomes
                if not is_ordnance and radome_x > 0.6:
                    x_tip0 = float(self._fuse.x[0]) if self._fuse is not None else (self.x0 + 0.05)
                    tip_m = (1.0 - _smoothstep(0.06 * radome_x, 0.11 * radome_x, X - x_tip0))
                    rcol_field = rcol * (1.0 - 0.18 * tip_m[:, :, None])
                else:
                    rcol_field = rcol
                cell = cell * (1.0 - radome_mask[:, :, None]) + rcol_field * radome_mask[:, :, None]
                c_metal = c_metal * (1.0 - radome_mask) + 0.02 * radome_mask
                c_rough = c_rough * (1.0 - radome_mask) + (0.36 if is_ordnance else 0.42) * radome_mask
                # Subtle hairline bulkhead seam at radome_x (no bright Sobel halo)
                rad_seam = 1.0 - _smoothstep(0.4 * px_cell_m, 1.3 * px_cell_m, np.abs(X - radome_x))
                cell *= (1.0 - 0.09 * rad_seam)[:, :, None]
                c_ao = np.minimum(c_ao, 1.0 - 0.10 * rad_seam)
                c_height -= 0.14 * rad_seam

            # -- Anti-aliased ordnance / missile marking bands ----------------------------------
            if X is not None:
                fe_b = max(1.3 * px_cell_m, 0.002)
                for band in spec.get("bands", []):
                    x0, x1 = band["x"]
                    mb = (_smoothstep(x0 - fe_b, x0 + fe_b, X) * (1.0 - _smoothstep(x1 - fe_b, x1 + fe_b, X)))
                    bcol = _rgb(band["colour"]).astype(np.float32)
                    cell = cell * (1.0 - mb[:, :, None]) + bcol * mb[:, :, None]
                    c_rough = c_rough * (1.0 - mb) + 0.34 * mb

            # -- Anti-glare matte panel ahead of windscreen -------------------------------------
            if glare is not None and X is not None and (reg == TOP or (reg == FUSELAGE and c_th is not None)):
                ag_hw = float(spec.get("anti_glare_y", 0.35))
                mg = _box_mask(X, Y, glare_x[0], glare_x[1], -ag_hw, ag_hw, max(1.6 * px_cell_m, 0.012), corner=0.08)
                if reg == FUSELAGE:
                    mg *= _smoothstep(0.15, 0.35, c_th)
                cell = cell * (1.0 - mg[:, :, None]) + _rgb(glare).astype(np.float32) * mg[:, :, None]
                c_metal = c_metal * (1.0 - mg) + 0.02 * mg
                c_rough = c_rough * (1.0 - mg) + 0.84 * mg

            # -- Authentic aircraft-specific surface markings (opt-in via paint.toml) -----------
            # 1. Dark non-skid LEX/wing-root walkways (F/A-18C, EA-18G)
            if reg == TOP and X is not None and Y is not None and spec.get("walkways"):
                wcol = _rgb(spec.get("walkway_colour", "#34393e")).astype(np.float32)
                for x0w, x1w, y0w, y1w in spec["walkways"]:
                    mw = _box_mask(X, np.abs(Y), x0w, x1w, y0w, y1w, max(1.8 * px_m, 0.015), corner=0.04)
                    cell = cell * (1.0 - mw[:, :, None]) + wcol * mw[:, :, None]
                    c_rough = c_rough * (1.0 - mw) + 0.88 * mw
                    c_metal = c_metal * (1.0 - mw) + 0.04 * mw

            # 2. Tactical underside false canopy (A-10C Thunderbolt II)
            if (reg == BOTTOM or (reg == FUSELAGE and c_th is not None)) and X is not None and Y is not None and spec.get("false_canopy"):
                fc = spec["false_canopy"]
                fx0, fx1 = float(fc["x"][0]), float(fc["x"][1])
                fy = float(fc.get("y", 0.42))
                fcol = _rgb(fc.get("colour", "#454a50")).astype(np.float32)
                dx = (X - 0.5 * (fx0 + fx1)) / max(0.5 * (fx1 - fx0), 0.1)
                dy = Y / max(fy, 0.05)
                m_fc = (1.0 - _smoothstep(0.92, 1.04, np.hypot(dx, dy))).astype(np.float32)
                if reg == FUSELAGE:
                    m_fc *= _smoothstep(-0.15, -0.35, c_th)
                cell = cell * (1.0 - m_fc[:, :, None]) + fcol * m_fc[:, :, None]
                c_rough = c_rough * (1.0 - m_fc) + 0.78 * m_fc

            # 3. AWACS rotodome black identification stripe (E-3G Sentry)
            if reg in (TOP, BOTTOM) and X is not None and Y is not None and spec.get("rotodome_stripe"):
                rs = spec["rotodome_stripe"]
                rcx = float(rs["cx"])
                rr = float(rs["radius"])
                rsw = float(rs.get("half_width", 1.35))
                rcol = _rgb(rs.get("colour", "#1b1f24")).astype(np.float32)
                in_dome = 1.0 - _smoothstep(rr - 0.12, rr + 0.08, np.hypot(X - rcx, Y))
                in_bar = 1.0 - _smoothstep(rsw - 0.06, rsw + 0.06, np.abs(X - rcx))
                m_rd = (in_dome * in_bar).astype(np.float32)
                cell = cell * (1.0 - m_rd[:, :, None]) + rcol * m_rd[:, :, None]
                c_rough = c_rough * (1.0 - m_rd) + 0.52 * m_rd

            # 4. E-7A MESA phased-array contrasting antenna face panels
            if reg == SIDE and X is not None and Z is not None and spec.get("mesa_face"):
                mf = spec["mesa_face"]
                mcol = _rgb(mf.get("colour", "#586066")).astype(np.float32)
                mm = _box_mask(X, Z, float(mf["x"][0]), float(mf["x"][1]),
                               float(mf["z"][0]), float(mf["z"][1]), max(1.8 * px_m, 0.02), corner=0.05)
                cell = cell * (1.0 - mm[:, :, None]) + mcol * mm[:, :, None]
                c_rough = c_rough * (1.0 - mm) + 0.55 * mm

            # 5. Over-wing turboprop exhaust carbon soot trails (C-130J, EC-130H)
            if reg == TOP and X is not None and Y is not None and spec.get("exhaust_soot"):
                scol = np.array([0.11, 0.115, 0.12], np.float32)
                for sx0, sx1, sy_c, sy_hw in spec["exhaust_soot"]:
                    t_x = np.clip((X - sx0) / max(sx1 - sx0, 0.1), 0.0, 1.0)
                    in_x = _smoothstep(sx0 - 0.15, sx0 + 0.25, X) * (1.0 - _smoothstep(sx1 - 0.6, sx1 + 0.2, X))
                    lat = np.exp(-0.5 * ((np.abs(Y) - sy_c) / np.maximum(sy_hw * (0.75 + 0.55 * t_x), 0.1)) ** 2)
                    m_soot = (in_x * lat * (1.0 - 0.65 * t_x) * 0.42).astype(np.float32)
                    cell = cell * (1.0 - m_soot[:, :, None]) + scol * m_soot[:, :, None]
                    c_rough = np.clip(c_rough + 0.22 * m_soot, 0.15, 0.96)

            # 6. Authentic dielectric vertical-fin tip antenna caps (Su-27S, MiG-29A, J-10A, Typhoon, Rafale)
            if reg == SIDE and X is not None and Z is not None and spec.get("fin_tip"):
                ft = spec["fin_tip"]
                fcol = _rgb(ft["colour"]).astype(np.float32)
                fe_f = max(1.5 * px_m, 0.012)
                mf = _smoothstep(float(ft["x_min"]) - fe_f, float(ft["x_min"]) + fe_f, X) * _smoothstep(
                    float(ft["z_min"]) - fe_f, float(ft["z_min"]) + fe_f, Z
                )
                cell = cell * (1.0 - mf[:, :, None]) + fcol * mf[:, :, None]
                c_metal = c_metal * (1.0 - mf) + 0.04 * mf
                c_rough = c_rough * (1.0 - mf) + 0.44 * mf

            # -- Subtle hairline panel joints, RAM edge bands, and structural root AO -----------
            if is_ordnance and reg != FRONT:
                groove, raceway, metal_band = self._ordnance_details(reg, X, Y, Z, px_m)
                if getattr(self.aircraft, "category", "") == "store" and self.gloss < 0.25:
                    # Matte tactical external fuel tanks have no missile nozzle collar or umbilical raceway
                    raceway = np.zeros_like(raceway)
                    metal_band = np.zeros_like(metal_band)
                no_rad = 1.0 - radome_mask
                cell *= (1.0 - 0.07 * groove * no_rad)[:, :, None]
                c_ao *= (1.0 - 0.12 * groove * no_rad)
                c_height -= 0.18 * groove * no_rad
                # Subtle raised dorsal umbilical raceway
                cell = cell * (1.0 - 0.08 * raceway)[:, :, None] + (cell * 0.90) * (0.08 * raceway)[:, :, None]
                c_height += 0.22 * raceway
                c_rough = c_rough * (1.0 - raceway) + 0.44 * raceway
                # Metallic tail actuator collar
                cell = cell * (1.0 - 0.26 * metal_band)[:, :, None] + np.array([0.46, 0.48, 0.50], np.float32) * (0.26 * metal_band)[:, :, None]
                c_metal = c_metal * (1.0 - metal_band) + 0.52 * metal_band
                c_rough = c_rough * (1.0 - metal_band) + 0.32 * metal_band
            elif lines > 0.0 and reg not in (FRONT, FUSELAGE):
                groove, rivet, hatch_edge, le_mask, root_ao, p_u, p_v = self._surface_details(reg, X, Y, Z, px_m)
                no_rad = (1.0 - radome_mask) * (1.0 - ti_mask)

                # Stealth 5th-gen refined pale-gray RAM leading/trailing-edge strips
                if is_stealth:
                    ram_tape = np.clip(le_mask * 0.85, 0.0, 1.0) * no_rad
                    tape_col = np.clip(cell * 1.24 + 0.045, 0.0, 1.0)
                    cell = cell * (1.0 - 0.52 * ram_tape[:, :, None]) + tape_col * (0.52 * ram_tape[:, :, None])
                    c_rough = c_rough * (1.0 - ram_tape) + 0.56 * ram_tape
                    c_metal = c_metal * (1.0 - ram_tape) + 0.08 * ram_tape
                elif bool(spec.get("deice_boots", False)):
                    # Authentic matte black rubber leading-edge pneumatic de-icing boots (C-130J, EC-130H)
                    boot_m = np.clip(le_mask * 0.95, 0.0, 1.0) * no_rad
                    boot_col = np.array([0.095, 0.105, 0.118], np.float32)
                    cell = cell * (1.0 - boot_m[:, :, None]) + boot_col * boot_m[:, :, None]
                    c_metal = c_metal * (1.0 - boot_m) + 0.03 * boot_m
                    c_rough = c_rough * (1.0 - boot_m) + 0.80 * boot_m
                else:
                    # Metallic leading-edge anti-erosion strips on conventional aircraft
                    le_m = le_mask * no_rad
                    c_metal = c_metal * (1.0 - 0.55 * le_m) + 0.52 * (0.55 * le_m)
                    c_rough = c_rough * (1.0 - 0.55 * le_m) + 0.30 * (0.55 * le_m)

                # Whisper-fine hairline joints and soft structural root AO (zero thick dark bars)
                g_eff = groove * no_rad
                line_gain = 0.30 if is_stealth else 0.42
                ao_gain = 0.07 if is_stealth else 0.11
                h_gain = 0.07 if is_stealth else 0.15
                cell *= (1.0 - (lines * line_gain) * g_eff)[:, :, None]
                c_ao *= root_ao * (1.0 - ao_gain * g_eff)
                c_rough = np.clip(c_rough + 0.06 * g_eff, 0.15, 0.94)
                c_height -= h_gain * g_eff

                # Stressed-skin thin-aluminum structural waviness ("beauty wrinkles") only when opted-in (B-52H)
                if bool(spec.get("oil_canning", False)):
                    oil = (self._noise((h, w), (w_m / 0.85, h_m / 0.55), rng) - 0.5) * 0.22 * no_rad
                    c_height += oil

            # -- Multi-scale paint weathering & organic Have Glass / airflow patina -------------
            if wear > 0.0:
                f_broad = self._noise((h, w), (max(2.0, w_m / 2.6), max(2.0, h_m / 2.6)), rng)
                f_med = self._noise((h, w), (w_m / 0.95, h_m / 0.95), rng)
                f_fine = self._noise((h, w), (w_m / 0.28, h_m / 0.28), rng)
                # Anisotropic streamwise streaking (higher frequency cross-flow than along x)
                f_streak = self._noise((h, w), (max(2.0, w_m / 2.4), max(4.0, h_m / 0.22)), rng) if reg not in (FRONT, FUSELAGE) else f_med
                patina = 0.32 * (f_broad - 0.5) + 0.33 * (f_med - 0.5) + 0.17 * (f_fine - 0.5) + 0.18 * (f_streak - 0.5)
                cell *= (1.0 - wear * 1.45 * patina)[:, :, None]
                c_rough = np.clip(c_rough + wear * 2.1 * patina, 0.14, 0.92)
                c_ao = np.clip(c_ao - max(0.0, wear * 0.65) * np.maximum(patina, 0.0), 0.62, 1.0)

            # -- Crisp anti-aliased framed glass cockpit & cabin windows (drawn last over paint) --
            if win is not None:
                win_col = _rgb(win).astype(np.float32)
                frame_col = np.clip(self.base * 0.42, 0.04, 0.28).astype(np.float32)
                fe_w = max(1.1 * px_cell_m, 0.005)
                fm_w = max(1.8 * px_cell_m, 0.016)
                win_mask = np.zeros((h, w), np.float32)
                frame_mask = np.zeros((h, w), np.float32)

                def add_window(u_arr, v_arr, u0, u1, v0, v1, corner=0.04, gate=None):
                    nonlocal win_mask, frame_mask
                    if u1 <= u0 or v1 <= v0:
                        return
                    outer = _box_mask(u_arr, v_arr, u0, u1, v0, v1, fe_w, corner=corner)
                    inner = _box_mask(u_arr, v_arr, u0 + fm_w, u1 - fm_w, v0 + fm_w, v1 - fm_w, fe_w, corner=max(0.0, corner - fm_w))
                    if gate is not None:
                        outer = outer * gate
                        inner = inner * gate
                    win_mask = np.maximum(win_mask, inner)
                    frame_mask = np.maximum(frame_mask, np.clip(outer - inner, 0.0, 1.0))

                boxes_only = bool(spec.get("windows_from_boxes_only", False))
                if reg == FUSELAGE:
                    ay = np.abs(Y)
                    fboxes = spec.get("front_boxes", [])
                    wboxes = spec.get("window_boxes", [])
                    ws_x0, ws_x1 = float(screen_x[0]), float(screen_x[1])
                    wx0, wx1 = float(win_x[0]), float(win_x[1])
                    wz0, wz1 = float(win_z[0]), float(win_z[1])
                    x_min_clear = (radome_x + 0.06) if radome is not None else (self._fuse_x0 - 0.1)

                    # Detect standard airliner/AWACS/tanker/transport wraparound flight deck
                    # (single front windshield pair + single matching side cockpit band -> crisp 6-8 pane flight deck)
                    is_wraparound_flightdeck = (
                        len(fboxes) == 1
                        and len(wboxes) == 1
                        and abs(float(wboxes[0][2]) - wz0) < 0.08
                        and abs(float(wboxes[0][3]) - wz1) < 0.08
                        and wx1 > ws_x1
                    )
                    if is_wraparound_flightdeck:
                        fb = fboxes[0]
                        fy0, fy1, fz0, fz1 = fb if len(fb) == 4 else (0.0, *fb)
                        x_front_lo = max(x_min_clear, ws_x0 - 0.45)
                        # Continuous smooth 3D flight-deck glass band wrapping from center pillar to aft side window
                        g_fwd = _smoothstep(x_front_lo - fe_w, x_front_lo + fe_w, X) * (1.0 - _smoothstep(wx1 - fe_w, wx1 + fe_w, X))
                        # Restrict to front brow (X <= ws_x1 + 0.15) OR lateral flanks (|sin(theta)| > 0.48) so windows never spill onto the crown roof
                        g_brow = 1.0 - _smoothstep(ws_x1 + 0.05, ws_x1 + 0.25, X)
                        g_flank = _smoothstep(0.42, 0.56, np.abs(s_th))
                        g_band = g_fwd * np.maximum(g_brow, g_flank)
                        # Outer continuous glass band with top/bottom metallic frame
                        outer_z = _box_mask(X, Z, x_front_lo, wx1, fz0, fz1, fe_w, corner=0.05) * g_band
                        inner_z = _box_mask(X, Z, x_front_lo + fm_w, wx1 - fm_w, fz0 + fm_w, fz1 - fm_w, fe_w, corner=0.03) * g_band
                        # Carve authentic vertical structural mullions:
                        #   1) Center windshield post (|Y| < fy0)
                        #   2) Main-windshield to angled-quarter-pane pillar (~62% of windscreen_y on front brow)
                        #   3) Quarter-pane to side-window pillar (at wx0)
                        #   4) Side-window midpoint mullion (between sliding window and aft flight-deck window)
                        post_hw = max(0.035, 1.7 * fm_w)
                        m_center = (1.0 - _smoothstep(max(fy0, post_hw) - fe_w, max(fy0, post_hw) + fe_w, ay)) * g_brow
                        y_p2 = 0.62 * max(float(fy1), screen_y)
                        m_p2 = (1.0 - _smoothstep(post_hw - fe_w, post_hw + fe_w, np.abs(ay - y_p2))) * g_brow
                        m_p3 = (1.0 - _smoothstep(post_hw - fe_w, post_hw + fe_w, np.abs(X - wx0))) * g_flank
                        x_mid_side = 0.5 * (wx0 + wx1)
                        m_p4 = (1.0 - _smoothstep(post_hw - fe_w, post_hw + fe_w, np.abs(X - x_mid_side))) * g_flank
                        mullions = np.clip(np.maximum.reduce([m_center, m_p2, m_p3, m_p4]), 0.0, 1.0)
                        # Keep outer frame around mullions; cut inner glass at mullions
                        win_mask = np.maximum(win_mask, inner_z * (1.0 - mullions))
                        frame_mask = np.maximum(frame_mask, np.clip(outer_z - win_mask, 0.0, 1.0))
                        # Clear paint completely over center post outside glass so fuselage paint shows cleanly on center nose rib
                        nose_rib = (1.0 - _smoothstep(max(fy0 - fm_w, 0.01) - fe_w, max(fy0 - fm_w, 0.01) + fe_w, ay)) * g_brow
                        frame_mask *= (1.0 - nose_rib)
                    else:
                        # Multi-box aircraft (C-172, UH-1H, UH-60): draw each front and side pane in exact 3D coordinates
                        g_flank = _smoothstep(0.36, 0.50, np.abs(s_th))
                        g_upper = _smoothstep(-0.15, 0.10, c_th)
                        for box in fboxes:
                            fy0, fy1, fz0, fz1 = box if len(box) == 4 else (0.0, *box)
                            # Upper windscreen vs lower nose chin/cowling intake box
                            if fz1 < wz0 - 0.05:
                                # Lower nose chin panes (UH-1H) or nose cowling cooling intakes (C-172)
                                x_chin_hi = min(ws_x0 + 0.45, self._fuse.x[0] + 0.90)
                                g_x = _smoothstep(self._fuse.x[0] - 0.05, self._fuse.x[0] + 0.02, X) * (
                                    1.0 - _smoothstep(x_chin_hi - 0.05, x_chin_hi + 0.05, X))
                                add_window(ay, Z, fy0, fy1, fz0, fz1, corner=0.04, gate=g_x)
                            elif fz0 <= float(self._fuse.top.max()) + 0.05:
                                x_lo = max(x_min_clear, ws_x0 - 0.35)
                                x_hi = ws_x1 + 0.20
                                g_x = _smoothstep(x_lo - fe_w, x_lo + fe_w, X) * (1.0 - _smoothstep(x_hi - fe_w, x_hi + fe_w, X))
                                add_window(ay, Z, fy0, fy1, fz0, fz1, corner=0.04, gate=g_x * g_upper)
                        for x0w, x1w, z0w, z1w in wboxes:
                            add_window(X, Z, x0w, x1w, z0w, z1w, corner=0.05, gate=g_flank)
                elif reg == SIDE:
                    if not boxes_only:
                        add_window(X, Z, win_x[0], win_x[1], win_z[0], win_z[1], corner=0.05)
                    if not self._use_fuselage:
                        for x0, x1, z0, z1 in spec.get("window_boxes", []):
                            add_window(X, Z, x0, x1, z0, z1, corner=0.05)
                elif reg == TOP:
                    if not boxes_only:
                        add_window(X, Y, screen_x[0], screen_x[1], -screen_y, screen_y, corner=0.04)
                elif reg == FRONT:
                    if not boxes_only:
                        add_window(Y, Z, -screen_y, screen_y, win_z[0], win_z[1], corner=0.05)
                    for box in spec.get("front_boxes", []):
                        y0, y1, z0, z1 = box if len(box) == 4 else (0.0, *box)
                        add_window(np.abs(Y), Z, y0, y1, z0, z1, corner=0.04)

                # Apply subtle mullion frame first, then glossy reflective glass interior
                if np.any(frame_mask > 0.01):
                    fm3 = frame_mask[:, :, None]
                    cell = cell * (1.0 - fm3) + frame_col * fm3
                    c_rough = c_rough * (1.0 - frame_mask) + 0.45 * frame_mask
                    c_metal = c_metal * (1.0 - frame_mask) + 0.35 * frame_mask
                    c_height += 0.40 * frame_mask
                if np.any(win_mask > 0.01):
                    wm3 = win_mask[:, :, None]
                    cell = cell * (1.0 - wm3) + win_col * wm3
                    c_rough = c_rough * (1.0 - win_mask) + 0.07 * win_mask
                    c_metal = c_metal * (1.0 - win_mask) + 0.42 * win_mask
                    c_ao = c_ao * (1.0 - win_mask) + 0.96 * win_mask
                    c_height -= 0.25 * win_mask

            img[r0:r0 + h, c0:c0 + w] = cell
            if want_pbr:
                orm[r0:r0 + h, c0:c0 + w, 0] = np.clip(c_ao, 0.35, 1.0)
                orm[r0:r0 + h, c0:c0 + w, 1] = np.clip(c_rough, 0.05, 0.96)
                orm[r0:r0 + h, c0:c0 + w, 2] = np.clip(c_metal, 0.0, 0.95)
                height_atlas[r0:r0 + h, c0:c0 + w] = c_height

        # Encode baseColor JPEG (2048x2048)
        base_out = io.BytesIO()
        Image.fromarray((np.clip(img, 0.0, 1.0) * 255.0).astype(np.uint8)).save(base_out, format="JPEG", quality=90)
        base_bytes = base_out.getvalue()
        if not want_pbr:
            return base_bytes, None, None

        # Downsample ORM and Height smoothly to 1024x1024 for crisp mip-friendly PBR maps
        orm_img = Image.fromarray((np.clip(orm, 0.0, 1.0) * 255.0).astype(np.uint8)).resize(
            (PBR_SIZE, PBR_SIZE), Image.BILINEAR)
        orm_out = io.BytesIO()
        orm_img.save(orm_out, format="PNG", optimize=True)

        # Compute tangent-space normal map from anti-aliased 1024x1024 heightfield via Sobel filter
        h_small = np.asarray(Image.fromarray(height_atlas).resize((PBR_SIZE, PBR_SIZE), Image.BILINEAR), np.float32)
        p = np.pad(h_small, 1, mode="edge")
        gx = (p[0:-2, 2:] + 2.0 * p[1:-1, 2:] + p[2:, 2:]) - (p[0:-2, 0:-2] + 2.0 * p[1:-1, 0:-2] + p[2:, 0:-2])
        gy = (p[2:, 0:-2] + 2.0 * p[2:, 1:-1] + p[2:, 2:]) - (p[0:-2, 0:-2] + 2.0 * p[0:-2, 1:-1] + p[0:-2, 2:])
        strength = 0.13
        nx = -gx * strength
        ny = -gy * strength
        nz = np.ones_like(nx)
        inv_l = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz)
        n_rgb = np.stack([0.5 * (nx * inv_l + 1.0), 0.5 * (ny * inv_l + 1.0), 0.5 * (nz * inv_l + 1.0)], axis=-1)
        n_out = io.BytesIO()
        Image.fromarray((np.clip(n_rgb, 0.0, 1.0) * 255.0).astype(np.uint8)).save(n_out, format="PNG", optimize=True)

        return base_bytes, orm_out.getvalue(), n_out.getvalue()

    def image(self):
        """The base-colour atlas as JPEG bytes."""
        base_bytes, _, _ = self._render_maps(want_pbr=False)
        return base_bytes

    def textures(self):
        """Paired PBR textures: (baseColor JPEG, ORM PNG [R=AO, G=Rough, B=Metal], Normal PNG)."""
        return self._render_maps(want_pbr=True)

    # -- legacy helper kept for direct callers/tests -------------------------------------------
    def _joints(self, reg, X, Y, Z):
        groove, _, _, _, _, _, _ = self._surface_details(reg, X, Y, Z, 1.0 / self.ppm)
        return groove > 0.35

    def canopy(self):
        """The glass's colour, metallic and roughness (tuned for outdoor sky/horizon IBL)."""
        tint = self.spec.get("canopy", "dark")
        return {"clear": ((0.42, 0.48, 0.54), 0.88, 0.05),
                "gold": ((0.46, 0.37, 0.16), 0.92, 0.05),
                "dark": ((0.14, 0.17, 0.21), 0.88, 0.06)}.get(tint, ((0.14, 0.17, 0.21), 0.88, 0.06))
