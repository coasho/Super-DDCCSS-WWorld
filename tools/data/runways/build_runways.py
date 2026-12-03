#!/usr/bin/env python3
"""Build assets/config/runways.bin from public-domain OurAirports CSVs + local Terrarium DEM.

Usage:
    python tools/data/runways/build_runways.py \
        --runways D:/ENV/tmp/runways.csv \
        --airports D:/ENV/tmp/airports.csv \
        --maps assets/maps \
        --out assets/config/runways.bin

Every runway with verified threshold coordinates is anchored to the local
Terrarium elevation pyramid via connected-component airport plane/grade fitting
so:
  - Intersecting runways at the same airport share identical elevation at crossings.
  - Raw DEM bumps (0.4 m .. 27.5 m) are smoothed into realistic <= 2.0% grades.
  - Geoid offsets (e.g. Iceland BIKF) never create vertical canyons or plateaus.
  - Coastal / reclaimed runways stay >= 2.0 m above sea level so ocean water never floods pavement.
"""
from __future__ import annotations

import argparse
import collections
import csv
import math
import pathlib
import struct
import sys

from PIL import Image

MAGIC = b"FSIMRWY1"
VERSION = 1
EARTH_R_M = 6371008.8
FT_TO_M = 0.3048

SURFACE_ASPHALT = 0
SURFACE_CONCRETE = 1
SURFACE_BITUMEN = 2
SURFACE_GRASS = 3
SURFACE_GRAVEL = 4

RECORD_STRUCT = struct.Struct("<iiii fffff BBBB 8s 4s 4s")
assert RECORD_STRUCT.size == 56


def classify_surface(raw: str) -> tuple[int, bool]:
    s = (raw or "").strip().upper()
    if any(k in s for k in ("WATER", "ICE", "SNOW")):
        return -1, False
    if any(k in s for k in ("CON", "PEM", "PCC")):
        return SURFACE_CONCRETE, True
    if any(k in s for k in ("ASP", "MAC", "TAR", "PAV", "BRK", "COP", "HARD")):
        return SURFACE_ASPHALT, True
    if "BIT" in s:
        return SURFACE_BITUMEN, True
    if any(k in s for k in ("GRS", "TURF", "GRASS", "SOD")):
        return SURFACE_GRASS, False
    if any(k in s for k in ("GVL", "GRV", "DIRT", "SAND", "CLAY", "EARTH", "LAT", "CORAL", "SOIL", "UNP")):
        return SURFACE_GRAVEL, False
    return SURFACE_ASPHALT, False


def is_helipad_ident(le: str, he: str) -> bool:
    for ident in (le, he):
        s = (ident or "").strip().upper()
        if s.startswith("H") or s.endswith("H"):
            return True
    return False


def haversine_m(lat1_deg: float, lon1_deg: float, lat2_deg: float, lon2_deg: float) -> float:
    lat1, lon1, lat2, lon2 = map(math.radians, (lat1_deg, lon1_deg, lat2_deg, lon2_deg))
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    a = math.sin(0.5 * dlat) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(0.5 * dlon) ** 2
    return 2.0 * EARTH_R_M * math.asin(min(1.0, math.sqrt(max(0.0, a))))


class TerrariumSampler:
    def __init__(self, maps_root: pathlib.Path, max_z: int = 12):
        self.root = maps_root / "s3.amazonaws.com" / "elevation-tiles-prod" / "terrarium"
        self.max_z = max_z
        self.cache: collections.OrderedDict[tuple[int, int, int], tuple[int, bytes] | None] = collections.OrderedDict()
        self.max_cache = 2048

    @staticmethod
    def mercator(lat_deg: float, lon_deg: float, z: int) -> tuple[float, float]:
        n = float(1 << z)
        lat = math.radians(max(-85.0511, min(85.0511, lat_deg)))
        lon = math.radians(lon_deg)
        tx = (lon / math.pi + 1.0) * 0.5 * n
        ty = (1.0 - math.log(math.tan(lat) + 1.0 / math.cos(lat)) / math.pi) * 0.5 * n
        tx = tx % n
        ty = max(0.0, min(n - 1e-9, ty))
        return tx, ty

    def _load(self, z: int, ix: int, iy: int):
        key = (z, ix, iy)
        if key in self.cache:
            self.cache.move_to_end(key)
            return self.cache[key]
        p = self.root / str(z) / str(ix) / f"{iy}.png"
        val = None
        if p.exists():
            im = Image.open(p).convert("RGB")
            val = (im.size[0], im.tobytes())
        self.cache[key] = val
        if len(self.cache) > self.max_cache:
            self.cache.popitem(last=False)
        return val

    def sample(self, lat_deg: float, lon_deg: float) -> float | None:
        if not self.root.is_dir():
            return None
        for z in range(self.max_z, 5, -1):
            tx, ty = self.mercator(lat_deg, lon_deg, z)
            ix, iy = int(math.floor(tx)), int(math.floor(ty))
            tile = self._load(z, ix, iy)
            if tile is None:
                continue
            w, buf = tile
            fx = max(0.0, min(w - 1.0, (tx - ix) * w - 0.5))
            fy = max(0.0, min(w - 1.0, (ty - iy) * w - 0.5))
            x0, y0 = min(int(fx), w - 2), min(int(fy), w - 2)
            ax, ay = fx - x0, fy - y0

            def at(px: int, py: int) -> float:
                o = (py * w + px) * 3
                return max(0.0, buf[o] * 256.0 + buf[o + 1] + buf[o + 2] / 256.0 - 32768.0)

            return (at(x0, y0) * (1.0 - ax) + at(x0 + 1, y0) * ax) * (1.0 - ay) + (
                at(x0, y0 + 1) * (1.0 - ax) + at(x0 + 1, y0 + 1) * ax
            ) * ay
        return None


def segments_close(a0, a1, b0, b1, margin_m: float = 160.0) -> bool:
    """True if two runway segments in local (x, y) metres pass within margin_m."""
    # Fast bbox check
    if max(a0[0], a1[0]) + margin_m < min(b0[0], b1[0]) or max(b0[0], b1[0]) + margin_m < min(a0[0], a1[0]):
        return False
    if max(a0[1], a1[1]) + margin_m < min(b0[1], b1[1]) or max(b0[1], b1[1]) + margin_m < min(a0[1], a1[1]):
        return False

    def pt_seg_dist2(p, s0, s1) -> float:
        vx, vy = s1[0] - s0[0], s1[1] - s0[1]
        l2 = vx * vx + vy * vy
        t = 0.0 if l2 < 1e-6 else max(0.0, min(1.0, ((p[0] - s0[0]) * vx + (p[1] - s0[1]) * vy) / l2))
        dx, dy = p[0] - (s0[0] + t * vx), p[1] - (s0[1] + t * vy)
        return dx * dx + dy * dy

    # Check crossing via orientation
    def orient(p, q, r) -> float:
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    o1, o2 = orient(a0, a1, b0), orient(a0, a1, b1)
    o3, o4 = orient(b0, b1, a0), orient(b0, b1, a1)
    if (o1 * o2 <= 0.0) and (o3 * o4 <= 0.0):
        return True
    m2 = margin_m * margin_m
    return min(pt_seg_dist2(a0, b0, b1), pt_seg_dist2(a1, b0, b1), pt_seg_dist2(b0, a0, a1), pt_seg_dist2(b1, a0, a1)) <= m2


def solve_3x3(A, b):
    """Gaussian elimination with partial pivoting for 3x3 linear system."""
    M = [list(A[i]) + [b[i]] for i in range(3)]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(M[r][col]))
        if abs(M[piv][col]) < 1e-12:
            return None
        M[col], M[piv] = M[piv], M[col]
        inv = 1.0 / M[col][col]
        for j in range(col, 4):
            M[col][j] *= inv
        for r in range(3):
            if r == col:
                continue
            f = M[r][col]
            for j in range(col, 4):
                M[r][j] -= f * M[col][j]
    return [M[0][3], M[1][3], M[2][3]]


def fit_airport_elevations(group: list[dict], sampler: TerrariumSampler) -> None:
    """Fit smooth, coherent DEM-anchored threshold elevations for all runways at one airport."""
    lat0 = sum(0.5 * (r["le_lat"] + r["he_lat"]) for r in group) / len(group)
    lon0 = sum(0.5 * (r["le_lon"] + r["he_lon"]) for r in group) / len(group)
    cos_lat = max(0.05, math.cos(math.radians(lat0)))
    m_per_lat = math.radians(1.0) * EARTH_R_M
    m_per_lon = m_per_lat * cos_lat

    segs = []
    for r in group:
        p0 = ((r["le_lon"] - lon0) * m_per_lon, (r["le_lat"] - lat0) * m_per_lat)
        p1 = ((r["he_lon"] - lon0) * m_per_lon, (r["he_lat"] - lat0) * m_per_lat)
        segs.append((p0, p1))

    # Connected components of intersecting/close runways
    n = len(group)
    adj = [[] for _ in range(n)]
    for i in range(n):
        for j in range(i + 1, n):
            if segments_close(segs[i][0], segs[i][1], segs[j][0], segs[j][1], 180.0):
                adj[i].append(j)
                adj[j].append(i)

    visited = [False] * n
    for start in range(n):
        if visited[start]:
            continue
        comp = []
        q = collections.deque([start])
        visited[start] = True
        while q:
            u = q.popleft()
            comp.append(u)
            for v in adj[u]:
                if not visited[v]:
                    visited[v] = True
                    q.append(v)

        # Sample Terrarium DEM along every runway in this connected component
        samples = []  # (x, y, h)
        for idx in comp:
            r = group[idx]
            steps = 11
            for k in range(steps):
                t = k / float(steps - 1)
                lat = r["le_lat"] + (r["he_lat"] - r["le_lat"]) * t
                lon = r["le_lon"] + (r["he_lon"] - r["le_lon"]) * t
                h = sampler.sample(lat, lon)
                if h is not None and math.isfinite(h):
                    x = (lon - lon0) * m_per_lon
                    y = (lat - lat0) * m_per_lat
                    samples.append((x, y, h))

        if not samples:
            # Fallback to OurAirports elevation
            for idx in comp:
                r = group[idx]
                h0 = r["oa_le_m"] if r["oa_le_m"] is not None else (r["oa_he_m"] if r["oa_he_m"] is not None else 2.0)
                h1 = r["oa_he_m"] if r["oa_he_m"] is not None else h0
                r["le_elev_m"] = max(2.0, h0)
                r["he_elev_m"] = max(2.0, h1)
            continue

        # Robust trim against outlier DEM spikes (buildings/cliffs near threshold): median +/- 15 m clamp
        hs = sorted(s[2] for s in samples)
        med_h = hs[len(hs) // 2]
        min_coastal_floor = 2.0 if med_h < 18.0 else 0.0

        # Single runway: 1D weighted linear least squares along centerline
        if len(comp) == 1:
            idx = comp[0]
            r = group[idx]
            p0, p1 = segs[idx]
            vx, vy = p1[0] - p0[0], p1[1] - p0[1]
            L = max(1.0, math.hypot(vx, vy))
            ux, uy = vx / L, vy / L
            s_sum = sh_sum = ss_sum = h_sum = w_sum = 0.0
            for x, y, h in samples:
                hc = max(med_h - 12.0, min(med_h + 12.0, h))
                s = ((x - p0[0]) * ux + (y - p0[1]) * uy) / L
                w = 1.0
                w_sum += w
                s_sum += w * s
                ss_sum += w * s * s
                h_sum += w * hc
                sh_sum += w * s * hc
            det = w_sum * ss_sum - s_sum * s_sum
            if abs(det) > 1e-9:
                a = (ss_sum * h_sum - s_sum * sh_sum) / det
                b = (w_sum * sh_sum - s_sum * h_sum) / det
            else:
                a, b = med_h, 0.0
            # Clamp longitudinal slope to realistic max 2.0%
            max_dh = 0.02 * L
            b = max(-max_dh, min(max_dh, b))
            h0 = a
            h1 = a + b
            # If OurAirports has valid elevation diff and DEM is flat sea/reclaimed (<1.5m), preserve clean positive elevation
            if h0 < min_coastal_floor or h1 < min_coastal_floor:
                lift = min_coastal_floor - min(h0, h1)
                h0 += lift
                h1 += lift
            r["le_elev_m"] = h0
            r["he_elev_m"] = h1
        else:
            # Connected multi-runway group: fit one coherent 2D tilted plane h(x, y) = c0 + cx*x + cy*y
            # Scale coordinates to km for numerical stability + ridge regularization keeping slope gentle
            A = [[0.0, 0.0, 0.0] for _ in range(3)]
            rhs = [0.0, 0.0, 0.0]
            for x, y, h in samples:
                hc = max(med_h - 12.0, min(med_h + 12.0, h))
                xk, yk = x * 1e-3, y * 1e-3
                row = (1.0, xk, yk)
                for i in range(3):
                    rhs[i] += row[i] * hc
                    for j in range(3):
                        A[i][j] += row[i] * row[j]
            # Slight slope regularization
            A[1][1] += 1e-3
            A[2][2] += 1e-3
            sol = solve_3x3(A, rhs)
            if sol is None:
                c0, cx, cy = med_h, 0.0, 0.0
            else:
                c0, cx, cy = sol
                # Clamp plane gradient to <= 1.5% (15 m/km)
                grad = math.hypot(cx, cy)
                if grad > 15.0:
                    s = 15.0 / grad
                    cx *= s
                    cy *= s
            vals = []
            for idx in comp:
                p0, p1 = segs[idx]
                h0 = c0 + cx * (p0[0] * 1e-3) + cy * (p0[1] * 1e-3)
                h1 = c0 + cx * (p1[0] * 1e-3) + cy * (p1[1] * 1e-3)
                vals.append((idx, h0, h1))
            lo = min(min(v[1], v[2]) for v in vals)
            lift = max(0.0, min_coastal_floor - lo)
            for idx, h0, h1 in vals:
                group[idx]["le_elev_m"] = h0 + lift
                group[idx]["he_elev_m"] = h1 + lift


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--runways", type=pathlib.Path, required=True)
    ap.add_argument("--airports", type=pathlib.Path, required=True)
    ap.add_argument("--maps", type=pathlib.Path, default=pathlib.Path("assets/maps"))
    ap.add_argument("--out", type=pathlib.Path, default=pathlib.Path("assets/config/runways.bin"))
    args = ap.parse_args()

    airport_types = {}
    airport_elev_m = {}
    with args.airports.open(encoding="utf-8") as f:
        for row in csv.DictReader(f):
            ident = (row.get("ident") or "").strip().upper()
            airport_types[ident] = row.get("type", "")
            try:
                airport_elev_m[ident] = float(row["elevation_ft"]) * FT_TO_M
            except (ValueError, TypeError, KeyError):
                pass

    by_airport: dict[str, list[dict]] = collections.defaultdict(list)
    skipped_surface = 0
    skipped_coords = 0
    skipped_small = 0
    with args.runways.open(encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if row.get("closed") == "1":
                continue
            ident = (row.get("airport_ident") or "").strip().upper()
            le_id = (row.get("le_ident") or "").strip().upper()[:4]
            he_id = (row.get("he_ident") or "").strip().upper()[:4]
            if is_helipad_ident(le_id, he_id):
                skipped_small += 1
                continue
            surf, is_paved = classify_surface(row.get("surface", ""))
            if surf < 0:
                skipped_surface += 1
                continue
            try:
                le_lat = float(row["le_latitude_deg"])
                le_lon = float(row["le_longitude_deg"])
                he_lat = float(row["he_latitude_deg"])
                he_lon = float(row["he_longitude_deg"])
            except (ValueError, TypeError, KeyError):
                skipped_coords += 1
                continue
            if not all(math.isfinite(v) for v in (le_lat, le_lon, he_lat, he_lon)):
                skipped_coords += 1
                continue
            if abs(le_lat) > 85.0 or abs(he_lat) > 85.0 or (abs(le_lat) < 1e-5 and abs(le_lon) < 1e-5):
                skipped_coords += 1
                continue
            length_m = haversine_m(le_lat, le_lon, he_lat, he_lon)
            if length_m < 250.0 or length_m > 6500.0:
                skipped_small += 1
                continue
            try:
                width_m = float(row["width_ft"]) * FT_TO_M
            except (ValueError, TypeError, KeyError):
                width_m = 45.0 if is_paved else 23.0
            if not math.isfinite(width_m) or width_m < 8.0 or width_m > 120.0:
                width_m = max(12.0, min(90.0, width_m if math.isfinite(width_m) and width_m > 0 else (30.0 if is_paved else 20.0)))

            def opt_ft_m(col: str) -> float | None:
                try:
                    v = float(row[col])
                    return v * FT_TO_M if math.isfinite(v) else None
                except (ValueError, TypeError, KeyError):
                    return None

            le_disp = max(0.0, min(0.4 * length_m, opt_ft_m("le_displaced_threshold_ft") or 0.0))
            he_disp = max(0.0, min(0.4 * length_m, opt_ft_m("he_displaced_threshold_ft") or 0.0))
            oa_le_m = opt_ft_m("le_elevation_ft")
            oa_he_m = opt_ft_m("he_elevation_ft")
            if oa_le_m is None:
                oa_le_m = airport_elev_m.get(ident)
            if oa_he_m is None:
                oa_he_m = airport_elev_m.get(ident)
            lighted = 1 if row.get("lighted") == "1" else 0
            atype = airport_types.get(ident, "")
            priority = 1 if atype in ("large_airport", "medium_airport") else 0
            flags = (1 if is_paved else 0) | (2 if priority else 0)
            by_airport[ident].append(
                {
                    "icao": ident,
                    "le_ident": le_id or "00",
                    "he_ident": he_id or "18",
                    "le_lat": le_lat,
                    "le_lon": le_lon,
                    "he_lat": he_lat,
                    "he_lon": he_lon,
                    "width_m": width_m,
                    "length_m": length_m,
                    "le_disp_m": le_disp,
                    "he_disp_m": he_disp,
                    "oa_le_m": oa_le_m,
                    "oa_he_m": oa_he_m,
                    "surface": surf,
                    "lighted": lighted,
                    "flags": flags,
                }
            )

    sampler = TerrariumSampler(args.maps, max_z=12)
    records = []
    for ident in sorted(by_airport.keys()):
        group = by_airport[ident]
        fit_airport_elevations(group, sampler)
        # Sort longest/paved first within airport so primary runway renders cleanly on top at crossings
        group.sort(key=lambda r: (-(r["flags"] & 1), -r["length_m"], r["le_ident"]))
        records.extend(group)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("wb") as out:
        out.write(struct.pack("<8sII", MAGIC, VERSION, len(records)))
        for r in records:
            out.write(
                RECORD_STRUCT.pack(
                    int(round(r["le_lat"] * 1e7)),
                    int(round(r["le_lon"] * 1e7)),
                    int(round(r["he_lat"] * 1e7)),
                    int(round(r["he_lon"] * 1e7)),
                    float(r["le_elev_m"]),
                    float(r["he_elev_m"]),
                    float(r["width_m"]),
                    float(r["le_disp_m"]),
                    float(r["he_disp_m"]),
                    int(r["surface"]),
                    int(r["lighted"]),
                    int(r["flags"]),
                    0,
                    r["icao"].encode("ascii", errors="ignore")[:8].ljust(8, b"\x00"),
                    r["le_ident"].encode("ascii", errors="ignore")[:4].ljust(4, b"\x00"),
                    r["he_ident"].encode("ascii", errors="ignore")[:4].ljust(4, b"\x00"),
                )
            )

    size_kb = args.out.stat().st_size / 1024.0
    print(
        f"Wrote {len(records)} runways across {len(by_airport)} airports to {args.out} ({size_kb:.1f} KiB) "
        f"[skipped: coords={skipped_coords}, surface={skipped_surface}, small/heli={skipped_small}]"
    )
    for sample in ("KSFO", "LOWI", "NZQN", "BIKF", "YSSY", "ZBAA", "EGLL", "MMMX"):
        if sample in by_airport:
            desc = ", ".join(
                f"{r['le_ident']}/{r['he_ident']}({r['le_elev_m']:.1f}..{r['he_elev_m']:.1f}m,{r['width_m']:.0f}m,s={r['surface']})"
                for r in by_airport[sample]
            )
            print(f"  {sample}: {desc}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
