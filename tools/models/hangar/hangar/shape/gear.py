"""Landing gear for the 3D model.

Each leg is a strut with its oleo and wheel(s), built with the wheel on the
ground and the strut up to its attachment, where it hinges: as the gear
retracts the viewer swings it up about its trunnion and, at once, twists it
about the strut (two nested fsim:gear nodes), as real legs fold. A
retractable leg folds into a bay cut into the airframe, and doors - the skin
cut out over the bay - open before it comes down and close after it has gone
up. The opening is as wide as the leg needs to pass: its two doors, hinged
along the edges either side of the leg's swing, hang clear of it all the way
(model3d measures that).

Per gear in the design ([[gear]]):
    retract = "aft"         the way the leg swings up: forward, aft, inward or outward
                            (default: a steerable nose gear aft, main gear forward)
    retract_deg = 90        how far, and
    wheel_turn = 0          degrees the wheel twists about the strut on the way up
                            ("flat": lying flat); hangar fits what is not given - the
                            angle, the twist, and a hinge canted up to 40 deg, as real
                            trunnions are - to stow the leg inside the airframe through
                            as small an opening as it can, as near a plain 90 deg swing
                            as it can
    retract_axis = [x, y, z] the trunnion's axis, when it is known (the leg at the
                            gear's own position; its mirror image turns about the
                            mirror image): a positive turn about it folds the leg
    wheels = 1              side by side on one axle
    axles = 1               a bogie: axles one behind the other on a beam under the
                            strut, axle_spacing (m) apart (a transport's four-wheel
                            truck: wheels = 2, axles = 2); its wheels in pairs, the
                            strut coming down between them
    bogie_deg = 0           degrees a bogie turns on its pivot as the leg folds, nose
                            up positive; "level": the smaller turn that leaves it lying
                            level, stowed; "over": the one that leaves it level on its
                            back (the Tu-16's somersault into a slim gondola)
    door_deg = 90           how far the doors open (default: each until it hangs straight down from its hinge)
    door_reach = 0.8        how far out (m) a door's hinge may move to clear the leg: more
                            for a wide multi-wheel truck (the B-52's)
    doors = false           an open well, without doors: the stowed wheel may stand out
                            of the skin up to its radius (the A-10's main wheels, half
                            out of their pods; the B-52's outriggers in its thin wingtips)
    doors = "leg"           one door carried on the leg: the skin over the opening, fixed to
                            the strut, closing the well flush as the leg stows and hanging
                            from it when it is down - where no pair of hinged doors clears
                            the leg (an inward-swinging bogie's ends, a sponson, a nacelle
                            or a wing root too tight for them), as real strut doors do
    fairing = true          (fixed gear) a spat over the wheel

A single leg (not mirrored) is a centre leg - a fork round its wheel, free to
fold across the centre line - also where it stands beside it (the A-10's and
the Su-25's nose wheels, clear of the gun).
"""
from collections import OrderedDict, deque
import contextlib
from contextvars import ContextVar
import copy
import hashlib
import math
import os
from pathlib import Path
import struct
import sys
import threading

import numpy as np

from .airframe import GAP, METAL, SKIN, STRUT, TYRE, union

DOORS = 0.2  # the doors move while the gear position runs 0..0.2, the legs 0.2..LEG_DONE
DOOR = 0.02  # a door's thickness (m)
DOOR_GAP = 0.002  # m: closed gear door panel seam (tight enough to seal the well, still separate solids)
DOOR_ROUND = 0.005  # m: door/opening corner rounding (avoids clipped corners exposing the bay interior)
CLEAR = 0.04  # the open doors' clearance from the moving leg, and the stowed leg's from the closed doors (m)
GROUND_CLEAR = 0.15  # legacy floor; per-leg minimum uses static_deflection + 0.16 m (_min_ground_clear)
MAX_DOOR_DEG = 120.0  # hard realism cap: doors never fold 140-175 deg backwards into wings/nacelles
SETTLE = 0.9  # a door that closes back once its leg is down does so while the gear position runs 0.9..1
LEG_DONE = SETTLE  # leg finishes down-and-locked at 0.9 so sequenced bay doors close cleanly during 0.9..1.0
DOOR_REACH = 0.8  # how far out a door's hinge may move to clear the leg (m; door_reach for a wide truck)
CLIFF_STEP = 0.17  # max skin height jump per 2.5 cm lattice step: keeps curved lower chines, stops doors climbing overhanging wing roots/tunnels


def _rotation(axis, deg):
    k = np.asarray(axis, float)
    k = k / np.linalg.norm(k)
    th = np.radians(deg)
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + np.sin(th) * K + (1.0 - np.cos(th)) * K @ K


def _axis_angle(R):
    """The unit axis and angle (degrees) of the rotation R."""
    th = float(np.arccos(np.clip(0.5 * (np.trace(R) - 1.0), -1.0, 1.0)))
    if th < 1e-9:
        return np.array([1.0, 0.0, 0.0]), 0.0
    if np.pi - th < 1e-6:
        w, v = np.linalg.eigh(0.5 * (R + R.T))
        return v[:, int(np.argmax(w))], float(np.degrees(th))
    k = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2.0 * np.sin(th))
    return k / np.linalg.norm(k), float(np.degrees(th))


def _level(R, over=False):
    """The turn (degrees, nose up positive) about a bogie's pivot that leaves
    it lying level once the leg's turn R has stowed it: the smaller one
    (within +-90), or the one that leaves it on its back."""
    b = float(np.degrees(np.arctan2(R[2, 0], R[2, 2])))  # level and upright
    if over:
        return b - 180.0 if b > 0.0 else b + 180.0
    return b - 180.0 if b > 90.0 else b + 180.0 if b <= -90.0 else b


def _children(node):
    return node["children"] if node.get("op") == "union" else [node]


def _swing(direction, side):
    """The axis about which a positive turn swings a hanging leg that way
    (design frame: x aft, y right, z up)."""
    if direction == "forward":
        return np.array([0.0, 1.0, 0.0])
    if direction == "aft":
        return np.array([0.0, -1.0, 0.0])
    s = -1.0 if side > 0 else 1.0   # inward: the right leg about -x
    return np.array([s if direction == "inward" else -s, 0.0, 0.0])


class Leg:
    """One leg: where it hinges, the turn that stows it, and its parts."""

    def __init__(self, gear, name, contact, side):
        spec = gear.spec
        self.name, self.side = name, side
        self.retractable = gear.retractable
        self.steerable = gear.steerable
        self.fairing = gear.fairing
        self.direction = spec.get("retract", "aft" if gear.steerable else "forward")
        if self.direction not in ("forward", "aft", "inward", "outward"):
            raise ValueError("gear %r: retract must be forward, aft, inward or outward" % gear.name)
        self.spec = spec
        self.static_deflection = float(spec.get("static_deflection", 0.14))
        self.wheels = int(spec.get("wheels", 1))
        self.door_deg = float(spec["door_deg"]) if "door_deg" in spec else None  # (None: each door hangs down open)
        self.door_reach = float(spec.get("door_reach", DOOR_REACH))
        doors = spec.get("doors", True)
        if doors not in (True, False, "leg"):
            raise ValueError("gear %r: doors is true, false or \"leg\"" % gear.name)
        self.leg_door = doors == "leg"  # the well closed by a door on the leg (a well without hinged doors)
        self.doors = doors is True
        # Real NATOPS / flight-manual hydraulic door sequencing: most fighters & transports close wheel-well
        # bay doors back flush (0 deg) once the leg is down-and-locked; set false on types whose doors stay open
        # on the ground (F-16C, MiG-29A, J-10A, Su-25, RQ-4B, U-2S).
        self.close_doors_when_down = bool(spec.get("close_doors_when_down", True))
        self.r = 0.5 * gear.wheel_diameter
        self.w = gear.wheel_width
        self.axle = contact + np.array([0.0, 0.0, self.r])
        self.axles = int(spec.get("axles", 1))
        self.axle_spacing = float(spec.get("axle_spacing", 2.5 * self.r))
        if self.axles < 1 or (self.axles > 1 and (self.wheels < 2 or self.axle_spacing < 2.0 * self.r + 0.05)):
            raise ValueError("gear %r: a bogie (axles > 1) carries its wheels in pairs (wheels >= 2), "
                             "its axles more than a wheel's diameter apart" % gear.name)
        bogie = spec.get("bogie_deg", 0.0)
        if isinstance(bogie, str) and bogie not in ("level", "over"):
            raise ValueError("gear %r: bogie_deg is degrees, \"level\" or \"over\"" % gear.name)
        if bogie != 0.0 and self.axles < 2:
            raise ValueError("gear %r: bogie_deg turns a bogie (axles > 1)" % gear.name)
        self.bogie_level = bogie if bogie in ("level", "over") else None
        self.bogie_deg = 0.0 if self.bogie_level else float(bogie)
        top = gear.attach.copy() if gear.attach is not None else contact + np.array([0.0, 0.0, 2.0 * self.r + 0.8])
        if side < 0 < top[1] or side > 0 > top[1]:
            top[1] = -top[1]
        self.hinge = top
        self.strut_r = 0.035 + 0.06 * gear.wheel_diameter
        # the stowing turn: the swing about the trunnion and the twist about
        # the strut, together
        self.strut = (self.hinge - self.axle) / np.linalg.norm(self.hinge - self.axle)
        axis = _swing(self.direction, side)
        if "retract_axis" in spec:
            axis = np.asarray(spec["retract_axis"], float)
            if axis.shape != (3,) or np.linalg.norm(axis) < 1e-9:
                raise ValueError("gear %r: retract_axis = [x, y, z], not zero" % gear.name)
            if side < 0 < gear.position[1] or side > 0 > gear.position[1]:
                axis = -np.diag([1.0, -1.0, 1.0]) @ axis  # the mirror image's
        angle = float(spec.get("retract_deg", 90.0))
        turn = spec.get("wheel_turn", 0.0)
        if turn == "flat":
            # the twist that leaves the stowed axle nearest vertical
            y = np.array([0.0, 1.0, 0.0])
            swing = _rotation(axis, angle)
            turn = float(max(range(-90, 91), key=lambda a: (abs((swing @ _rotation(self.strut, a) @ y)[2]), -abs(a))))
        self.set_stow(axis, angle, float(turn) * (1.0 if side >= 0 else -1.0))  # the mirror image twists the other way
        self.fitted = False

    def set_stow(self, axis, angle, twist):
        """The swing (unit axis through the hinge, degrees) and the twist
        about the strut (degrees) that stow the leg."""
        self.swing_axis = np.asarray(axis, float) / np.linalg.norm(axis)
        self.swing_deg, self.twist_deg = float(angle), float(twist)
        self.R = _rotation(self.swing_axis, self.swing_deg) @ _rotation(self.strut, self.twist_deg)
        if self.bogie_level:
            self.bogie_deg = _level(self.R, self.bogie_level == "over")

    @property
    def bogie_turns(self):
        """Whether the bogie turns on its pivot as the leg folds."""
        return self.bogie_level is not None or self.bogie_deg != 0.0

    def bogie_turn(self, frac=1.0):
        """The bogie's own turn frac of the way up, about the axles' direction
        through its pivot (the foot)."""
        return _rotation([0.0, 1.0, 0.0], frac * self.bogie_deg)

    def _moved(self, pts, on, axis, angle, twist, frac):
        """Points pts (on: those on a turning bogie) with the leg turned frac of
        the way through the swing about axis and the twist (a candidate's)."""
        q = pts
        if self.bogie_turns:
            beta = (_level(_rotation(axis, angle) @ _rotation(self.strut, twist), self.bogie_level == "over")
                    if self.bogie_level else self.bogie_deg)
            foot = self.foot()
            q = pts.copy()
            q[on] = foot + (pts[on] - foot) @ _rotation([0.0, 1.0, 0.0], frac * beta).T
        return self.hinge + (q - self.hinge) @ (_rotation(axis, frac * angle) @ _rotation(self.strut, frac * twist)).T

    def fit(self, probe):
        """Fits the stowing turn to the airframe (a meshkit.Probe): the swing's
        angle, its hinge axis canted - leaned about z, tilted towards z - and
        the wheel's twist: one that stows the leg inside, clear of the closed
        doors, and of those the one that needs the smallest opening on its
        way, as plain as it can. A main leg stays on its own side of the
        centre line all the way. Returns how far the stowed leg stands out of
        the skin (m)."""
        pts, on = self.points()
        given = [k for k in ("retract_axis", "retract_deg", "wheel_turn") if k in self.spec]
        if len(given) == 3 or (len(given) == 2 and "retract_axis" not in given):
            return float(max(probe(self.turned(pts, bogie=on))[0].max(), 0.0))
        base = self.swing_axis if "retract_axis" in self.spec else _swing(self.direction, self.side)
        sign = 1.0 if self.side >= 0 else -1.0
        tilt_axis = np.cross(base, [0.0, 0.0, 1.0])  # turns the hinge axis towards z
        cants = [(0.0, 0.0)] if "retract_axis" in self.spec else \
            [(lean, tilt) for lean in (0.0, -15.0, 15.0, -30.0, 30.0) for tilt in (0.0, 20.0, -20.0, 40.0, -40.0)]
        angles = [float(self.spec["retract_deg"])] if "retract_deg" in self.spec else [90.0, 80.0, 100.0, 110.0, 70.0, 120.0]
        turn = self.spec.get("wheel_turn")
        cands = []
        for lean, tilt in cants:
            axis = _rotation([0.0, 0.0, 1.0], lean * sign) @ _rotation(tilt_axis, tilt) @ base
            for angle in angles:
                swing = _rotation(axis, angle)
                if turn == "flat":  # the twist that leaves the stowed axle nearest vertical
                    y = np.array([0.0, 1.0, 0.0])
                    twists = [float(max(range(-90, 91), key=lambda a: (abs((swing @ _rotation(self.strut, a) @ y)[2]), -abs(a))))]
                    signed = True
                elif turn is not None:
                    twists, signed = [float(turn) * sign], True
                else:
                    twists, signed = [0.0, 15.0, -15.0, 30.0, -30.0, 45.0, -45.0, 60.0, -60.0, 75.0, -75.0, 90.0, -90.0], False
                for twist in twists:
                    t = twist if signed else twist * sign
                    cands.append(((abs(lean) + abs(tilt)) / 30.0 + abs(angle - 90.0) / 30.0 + abs(twist) / 90.0,
                                  (axis, angle, t)))
        stowed = np.array([self._moved(pts, on, a, g, t, 1.0) for _, (a, g, t) in cands])
        d, _ = probe(stowed.reshape(-1, 3))
        # inside, clear of the closed doors
        out = np.maximum(d.reshape(len(cands), -1).max(axis=1) + DOOR + 0.5 * CLEAR, 0.0)
        # on its way: five mid-sweep frames across the retraction arc
        mids = np.array([[self._moved(pts, on, a, g, t, f) for f in (0.20, 0.35, 0.50, 0.65, 0.80)]
                         for _, (a, g, t) in cands]).reshape(len(cands), -1, 3)
        dm, _ = probe(mids.reshape(-1, 3))
        dm = dm.reshape(len(cands), -1)
        if self.side != 0:  # not across the centre line, into the other leg's bay
            y = np.concatenate([stowed[:, :, 1], mids[:, :, 1]], axis=1)
            out += np.maximum(0.05 - self.side * y, 0.0).max(axis=1)
        # the opening it needs: the leg's extent where it passes the skin or
        # hangs below it, near it (m2)
        z_skin = skin_below(probe, self.hinge[0], self.hinge[1], self.hinge[2] + 0.3)
        z_skin = self.axle[2] + self.r if z_skin is None else z_skin
        near = (dm > -0.05) & (mids[:, :, 2] > z_skin - 0.4)
        big = 1e9
        ext = [np.where(near, mids[:, :, i], -big).max(axis=1) - np.where(near, mids[:, :, i], big).min(axis=1)
               for i in (0, 1)]
        area = np.where(near.any(axis=1), np.clip(ext[0], 0.0, None) * np.clip(ext[1], 0.0, None), 0.0)
        # Among clean-stowing candidates, strongly prefer paths that enter through the flat belly rather than
        # slicing vertically through intake/nacelle sidewalls or fuselage chines.
        side_pen = np.zeros(len(cands))
        feas = np.flatnonzero(out <= float(out.min()) + 0.025)
        if len(feas):
            q_pts, q_slices = [], []
            off = 0
            for idx in feas:
                cross = mids[idx][np.abs(dm[idx]) < 0.06]
                if len(cross):
                    q_pts.append(cross)
                    q_slices.append((idx, off, off + len(cross), cross))
                    off += len(cross)
            if q_pts:
                all_q = np.vstack(q_pts)
                du, _ = probe(all_q + [0.0, 0.0, 0.01])
                dd, _ = probe(all_q - [0.0, 0.0, 0.01])
                nz_all = (du - dd) / 0.02
                for idx, s0, s1, cross in q_slices:
                    nz = nz_all[s0:s1]
                    side_frac = float(np.mean(nz > -0.45))
                    z_climb = max(0.0, float(cross[:, 2].max() - cross[:, 2].min()) - 0.28)
                    side_pen[idx] = 4.0 * side_frac + 2.5 * z_climb
        # inside (to a centimetre) first, then clean belly entry, smallest opening and plainest turn
        score = 100.0 * np.maximum(out - 0.01, 0.0) + side_pen + area / 0.25 + np.array([p for p, _ in cands])
        k = int(np.argmin(score))
        self.set_stow(*cands[k][1])
        self.fitted = True
        return float(out[k])

    def mirrored(self, other):
        """Takes the mirror image of other's stowing turn (the pair's other
        leg): M R(a, t) M = R(-M a, t) for the reflection M."""
        M = np.diag([1.0, -1.0, 1.0])
        self.set_stow(-M @ other.swing_axis, other.swing_deg, -other.twist_deg)
        self.fitted = other.fitted

    def axle_points(self):
        """The axles' centres: the leg's own, or a bogie's one behind the other."""
        n = self.axles
        return [self.axle + np.array([(k - 0.5 * (n - 1)) * self.axle_spacing, 0.0, 0.0]) for k in range(n)]

    def wheel_centres(self, axle=None):
        """The wheels' centres, on every axle or on one, and how wide they span."""
        n, w = self.wheels, self.w
        gap = 0.04 if self.axles == 1 else 1.6 * self.strut_r + 0.06  # a bogie's strut comes down between
        span = n * w + (n - 1) * gap
        on = self.axle_points() if axle is None else [self.axle_points()[axle]]
        return [a + np.array([0.0, -0.5 * span + 0.5 * w + k * (w + gap), 0.0]) for a in on for k in range(n)], span

    def wheel_parts(self):
        """The names of the leg's wheel groups (part_groups): one per axle,
        each rolling about its own."""
        return ["wheel"] + ["wheel %d" % (k + 1) for k in range(1, self.axles)]

    def parts(self):
        """The leg's solids, all in one (part_groups)."""
        return union([n for g in self.part_groups().values() for n in _children(g)])

    def fixed_parts(self):
        """The solids that turn with the leg alone: all of them, or all but a
        turning bogie's."""
        if not self.bogie_turns:
            return self.parts()
        g = self.part_groups()
        return union([n for k in ("strut", "oleo") for n in _children(g[k])])

    def bogie_parts(self):
        """A turning bogie's solids: its beam and wheels."""
        g = self.part_groups()
        return union([n for k in ["bogie"] + self.wheel_parts() for n in _children(g[k])])

    def sliding_parts(self):
        """Oleo piston, fork/bogie and wheel(s) that translate up the strut under compression (excluding fixed strut)."""
        g = self.part_groups()
        return union([n for k, v in g.items() if k != "strut" for n in _children(v)])

    def hard_oleo(self):
        """Maximum vertical oleo travel (m) under hard landing, matching VehicleVisuals physical piston limits."""
        _, gain = self.slide()
        strut_len = float(np.linalg.norm(self.hinge - self.foot()))
        strut_vert = strut_len / max(abs(gain), 0.25)
        phys = float(np.clip(0.36 * strut_vert, 0.005, 0.45))
        rad_cap = float(np.clip(0.85 * self.r, 0.025, 0.45))
        demand = min(0.45, max(2.0 * self.static_deflection, self.static_deflection + 0.08))
        return min(demand, phys, rad_cap)

    def part_groups(self):
        """The leg's solids in the three pieces that move apart: the strut
        (the cylinder, down from the hinge), the oleo (its piston, and a fork
        - a nose wheel, a pair - or a stub axle - a single main wheel, from
        inboard - with a fixed gear's spat), which slides up the strut as it
        compresses and turns with the steering, and the wheel(s) on their
        axle, which roll."""
        r, w, rs = self.r, self.w, self.strut_r
        y = np.array([0.0, 1.0, 0.0])
        if self.axles > 1:
            return self._bogie_groups()
        centres, span = self.wheel_centres()
        wheel, oleo = [], []
        rim_ratio = float(np.clip(self.spec.get("rim_ratio", 0.54 if r < 0.45 and w / max(2.0 * r, 1e-3) < 0.34 else 0.46), 0.38, 0.62))
        for c in centres:
            # Contoured aircraft tire carcass with rounded shoulder & recessed forged rim + hub boss
            wheel.append({"prim": "cylinder", "material": TYRE, "a": c - 0.5 * w * y, "b": c + 0.5 * w * y, "r": r,
                          "round": min(0.46 * w, 0.34 * r)})
            wheel.append({"prim": "cylinder", "material": METAL, "a": c - (0.44 * w + 0.004) * y,
                          "b": c + (0.44 * w + 0.004) * y, "r": rim_ratio * r, "round": 0.006})
            wheel.append({"prim": "cylinder", "material": METAL, "a": c - (0.48 * w + 0.006) * y,
                          "b": c + (0.48 * w + 0.006) * y, "r": 0.36 * rim_ratio * r, "round": 0.005})
        foot = self.foot()
        if self.side == 0 or self.wheels > 1:
            half = 0.5 * span + 0.7 * rs
            for s in (-1.0, 1.0):
                oleo.append({"prim": "capsule", "material": STRUT, "a": foot + s * half * y, "b": self.axle + s * half * y,
                             "r": 0.45 * rs})
            oleo.append({"prim": "capsule", "material": STRUT, "a": foot - half * y, "b": foot + half * y, "r": 0.5 * rs})
            # the axle through the fork, turning with the wheels it joins
            wheel.append({"prim": "cylinder", "material": METAL, "a": self.axle - half * y, "b": self.axle + half * y,
                          "r": 0.3 * rs, "round": 0.004})
        else:
            oleo.append({"prim": "cylinder", "material": METAL, "a": self.axle, "b": foot, "r": 0.4 * rs, "round": 0.004})
        mid = foot + 0.45 * (self.hinge - foot)
        oleo.append({"prim": "capsule", "material": METAL, "a": foot, "b": mid, "r": 0.72 * rs})  # the piston
        if self.fairing and not self.retractable:
            oleo.append(self._spat(span))
        return {"strut": union([{"prim": "capsule", "material": STRUT, "a": mid, "b": self.hinge, "r": rs}]),
                "oleo": union(oleo), "wheel": union(wheel)}

    def _bogie_groups(self):
        """A bogie's solids: the strut; the oleo - its piston down between the
        wheels to the beam, the beam along under it from the first axle to the
        last (a part of its own, the bogie, where it turns on its pivot); and
        each axle's wheels, with the axle through them."""
        r, w, rs = self.r, self.w, self.strut_r
        y = np.array([0.0, 1.0, 0.0])
        foot = self.foot()
        axles = self.axle_points()
        lift = foot - self.axle
        groups = {}
        rim_ratio = float(np.clip(self.spec.get("rim_ratio", 0.48), 0.38, 0.62))
        for name, (k, a) in zip(self.wheel_parts(), enumerate(axles)):
            centres, span = self.wheel_centres(k)
            parts = []
            for c in centres:
                parts.append({"prim": "cylinder", "material": TYRE, "a": c - 0.5 * w * y, "b": c + 0.5 * w * y, "r": r,
                              "round": min(0.46 * w, 0.34 * r)})
                parts.append({"prim": "cylinder", "material": METAL, "a": c - (0.44 * w + 0.004) * y,
                              "b": c + (0.44 * w + 0.004) * y, "r": rim_ratio * r, "round": 0.006})
                parts.append({"prim": "cylinder", "material": METAL, "a": c - (0.48 * w + 0.006) * y,
                              "b": c + (0.48 * w + 0.006) * y, "r": 0.36 * rim_ratio * r, "round": 0.005})
            parts.append({"prim": "cylinder", "material": METAL, "a": a - 0.5 * span * y, "b": a + 0.5 * span * y,
                          "r": 0.3 * rs, "round": 0.004})
            groups[name] = union(parts)
        mid = foot + 0.45 * (self.hinge - foot)
        piston = {"prim": "capsule", "material": METAL, "a": foot, "b": mid, "r": 0.72 * rs}
        beam = [{"prim": "capsule", "material": STRUT, "a": axles[0] + lift, "b": axles[-1] + lift, "r": 0.55 * rs}]
        for a in axles:  # the beam's ends round the axles
            beam.append({"prim": "capsule", "material": STRUT, "a": a, "b": a + lift, "r": 0.5 * rs})
        strut = union([{"prim": "capsule", "material": STRUT, "a": mid, "b": self.hinge, "r": rs}])
        if self.bogie_turns:
            return dict({"strut": strut, "oleo": union([piston]), "bogie": union(beam)}, **groups)
        return dict({"strut": strut, "oleo": union([beam[0], piston] + beam[1:])}, **groups)

    def foot(self):
        """The bottom of the oleo: above a fork, inboard of a single wheel,
        or on a bogie's beam."""
        rs, y = self.strut_r, np.array([0.0, 1.0, 0.0])
        if self.axles > 1:
            return self.axle + np.array([0.0, 0.0, 0.6 * rs])
        if self.side == 0 or self.wheels > 1:
            return self.axle + np.array([0.0, 0.0, self.r + 0.08 + 0.6 * rs])
        _, span = self.wheel_centres()
        return self.axle - np.sign(self.side) * (0.5 * span + 1.3 * rs) * y

    def slide(self):
        """The way the oleo slides as it compresses (up the strut), and how far
        along it per metre JSBSim compresses the unit (vertically)."""
        k = self.hinge - self.foot()
        k = k / np.linalg.norm(k)
        return k, 1.0 / max(abs(float(k[2])), 0.2)

    def _spat(self, span):
        """A wheel spat: a streamlined shell over the wheel, open underneath."""
        r = self.r
        c = self.axle + np.array([0.1 * r, 0.0, 0.1 * r])
        shell = {"prim": "ellipsoid", "material": SKIN, "centre": c, "radii": [1.75 * r, 0.5 * span + 0.06, 1.05 * r]}
        return {"op": "subtract", "k": 0.0, "a": shell, "cut_material": SKIN,
                "b": {"prim": "box", "material": SKIN, "centre": self.axle - np.array([0.0, 0.0, 1.35 * r]),
                      "half": [3.0 * r, 0.5 * span + 0.2, 0.6 * r]}}

    def points(self):
        """Points on the leg as built - its tyres' rims and its strut - and
        which of them turn with a bogie."""
        th = np.linspace(0.0, 2.0 * np.pi, 24, endpoint=False)
        ring = np.stack([np.cos(th), np.zeros_like(th), np.sin(th)], axis=1) * self.r
        centres, _ = self.wheel_centres()
        pts = [c + np.array([0.0, s * 0.5 * self.w, 0.0]) + ring for c in centres for s in (-1.0, 1.0)]
        rims = sum(len(p) for p in pts)
        pts.append(np.array([self.hinge + t * (self.axle - self.hinge) for t in np.linspace(0.0, 1.0, 12)]))
        pts = np.vstack(pts)
        return pts, (np.arange(len(pts)) < rims) & self.bogie_turns

    def surface(self, step=0.03):
        """Points all over the leg's skin (its parts' surfaces, about step
        apart) - what must stay clear of the doors - and which of them turn
        with a bogie."""
        if not self.bogie_turns:
            pts = _surface_points(self.parts(), step)
            return pts, np.zeros(len(pts), bool)
        fixed, bogie = _surface_points(self.fixed_parts(), step), _surface_points(self.bogie_parts(), step)
        return np.vstack([fixed, bogie]), np.arange(len(fixed) + len(bogie)) >= len(fixed)

    def turned(self, p, frac=1.0, bogie=None):
        """Points p with the leg turned frac of the way up (bogie: which of
        them turn with a bogie, on its pivot as well)."""
        p = np.asarray(p, float)
        if bogie is not None and self.bogie_turns:
            foot = self.foot()
            p = p.copy()
            p[bogie] = foot + (p[bogie] - foot) @ self.bogie_turn(frac).T
        R = _rotation(self.swing_axis, frac * self.swing_deg) @ _rotation(self.strut, frac * self.twist_deg)
        return self.hinge + (p - self.hinge) @ R.T

    def unturned(self, q, frac, bogie=False):
        """Points q in the frame of the leg as built, the leg frac of the way
        up - in its turning bogie's, if bogie: what turned() undoes."""
        R = _rotation(self.swing_axis, frac * self.swing_deg) @ _rotation(self.strut, frac * self.twist_deg)
        p = self.hinge + (np.asarray(q, float) - self.hinge) @ R
        if bogie:
            foot = self.foot()
            p = foot + (p - foot) @ self.bogie_turn(frac)
        return p

    @contextlib.contextmanager
    def probes(self):
        """Probes of the leg's solids as built, each with whether it is its
        turning bogie's: [(probe, bogie)]."""
        from . import meshkit
        with contextlib.ExitStack() as stack:
            out = [(stack.enter_context(meshkit.Probe({"root": self.fixed_parts()})), False)]
            if self.bogie_turns:
                out.append((stack.enter_context(meshkit.Probe({"root": self.bogie_parts()})), True))
            yield out

    @contextlib.contextmanager
    def sliding_probe(self):
        """Probe of only the oleo + bogie + wheel(s) that translate along the strut under landing compression."""
        from . import meshkit
        with meshkit.Probe({"root": self.sliding_parts()}) as p:
            yield p

    def distance(self, probes, q, frac):
        """How far points q (design frame) stay from the leg frac of the way
        up (m; negative: inside it)."""
        return np.min([p(self.unturned(q, frac, bogie))[0] for p, bogie in probes], axis=0)

    def distance_down(self, probes, q, sprobe=None, fast=False):
        """Minimum distance from points q to the deployed leg across uncompressed, static, and hard-landing compression."""
        d = self.distance(probes, q, 0.0)
        if sprobe is not None:
            ho = self.hard_oleo()
            if ho > 1e-4:
                # Microsecond Z-overlap guard: skip sliding probe if q is well above compressed wheel/oleo reach
                if float(q[:, 2].min()) <= float(self.hinge[2]) + 0.08:
                    k, gain = self.slide()
                    if fast:
                        d = np.minimum(d, sprobe(q - (ho * gain) * k)[0])
                    else:
                        n = len(q)
                        both = np.vstack([q - (0.5 * ho * gain) * k, q - (ho * gain) * k])
                        ds = sprobe(both)[0]
                        d = np.minimum(d, np.minimum(ds[:n], ds[n:]))
        return d


def _surface_points(node, step):
    """Points on the surfaces of a union of capsules and cylinders (a leg's
    parts), about step apart; other shapes are left out."""
    if node.get("op") == "union":
        return np.vstack([_surface_points(c, step) for c in node["children"]] or [np.zeros((0, 3))])
    if node.get("prim") not in ("capsule", "cylinder"):
        return np.zeros((0, 3))
    a, b, r = np.asarray(node["a"], float), np.asarray(node["b"], float), float(node["r"])
    k = b - a
    L = float(np.linalg.norm(k))
    k = k / L if L > 1e-9 else np.array([0.0, 0.0, 1.0])
    e1 = np.cross(k, [1.0, 0.0, 0.0] if abs(k[0]) < 0.9 else [0.0, 1.0, 0.0])
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(k, e1)
    th = np.linspace(0.0, 2.0 * np.pi, max(8, int(np.ceil(2.0 * np.pi * r / step))), endpoint=False)
    ring = np.outer(np.cos(th), e1) + np.outer(np.sin(th), e2)
    pts = [a + t * k + r * ring for t in np.linspace(0.0, L, max(2, int(np.ceil(L / step)) + 1))]
    for end, s in ((a, -1.0), (b, 1.0)):  # the ends: a cap, or a flat face
        for f in np.linspace(0.0, 1.0, max(2, int(np.ceil(r / step)) + 1))[:-1]:
            if node["prim"] == "capsule":
                pts.append(end + s * r * np.sqrt(1.0 - f * f) * k + r * f * ring)
            else:
                pts.append(end + r * f * ring)
    return np.vstack(pts)


def legs(aircraft):
    out = []
    for g in aircraft.gear:
        for name, pos in g.positions():
            side = 0 if abs(pos[1]) < 1e-6 or not g.mirror else (1 if pos[1] > 0 else -1)
            out.append(Leg(g, name, np.asarray(pos, float), side))
    return out


def leg_scene(leg, part=None):
    """The mesher's scene of the leg, or of one of its part_groups."""
    cell = float(np.clip(leg.r / 40.0, 0.002, 0.01))
    return {"cell": cell, "error": 0.1 * cell, "safety": 2.0, "sharp_deg": 45.0, "max_triangles": 4000 if part is None else 2000,
            "root": leg.parts() if part is None else leg.part_groups()[part]}


def skin_below(probe, x, y, z_top, depth=4.0):
    """The height where a vertical line down through (x, y) from z_top last
    leaves the solid (a meshkit.Probe) - the lowest skin there - or None when
    it misses."""
    h = skin_heights(probe, [x], [y], z_top, depth)[0, 0]
    return None if np.isnan(h) else float(h)


def skin_heights(probe, xs, ys, z_top, depth=4.0, step=0.01):
    """The lowest skin's height over the grid xs x ys ([iy, ix]; nan where a
    vertical line down from z_top misses the solid)."""
    zs = np.arange(z_top, z_top - depth, -step)
    X, Y = np.meshgrid(np.asarray(xs, float), np.asarray(ys, float))
    n = X.size
    d, _ = probe(np.stack([np.repeat(X.ravel(), len(zs)), np.repeat(Y.ravel(), len(zs)), np.tile(zs, n)], axis=1))
    d = d.reshape(n, len(zs))
    leave = (d[:, :-1] < 0.0) & (d[:, 1:] >= 0.0)  # out of the solid, going down
    out = np.full(n, np.nan)
    for k in np.flatnonzero(leave.any(axis=1)):
        i = np.flatnonzero(leave[k])[-1]
        out[k] = zs[i] + (zs[i + 1] - zs[i]) * d[k, i] / (d[k, i] - d[k, i + 1])
    return out.reshape(X.shape)


def swept(leg, pts, steps=30, bogie=None):
    """Points pts of the leg (bogie: those on a turning bogie) at every step
    of its swing, down to stowed."""
    return np.vstack([leg.turned(pts, f, bogie) for f in np.linspace(0.0, 1.0, steps + 1)])


_BAY_PLAN_CACHE = ContextVar('hangar_request_bay_plans', default=None)


class _UnsupportedPlan(ValueError):
    """Reuse is optional for graphs outside the explicitly supported types."""


def _plan_bytes(value):
    """Exact typed content and object-alias topology; cycles are unsupported.

    Only builtin containers/scalars, finite numeric NumPy arrays/scalars and
    exact Leg instances are accepted. No user conversion, pickle or disk cache
    is involved. Array object aliases survive deepcopy; overlapping distinct
    array views are unsupported because deepcopy does not retain their views.
    """
    memo, active, arrays, anchors, output = {}, set(), [], [], bytearray()

    def blob(tag, raw):
        output.extend(tag + struct.pack('>Q', len(raw)) + raw)

    def emit(item):
        kind = type(item)
        if item is None:
            output.extend(b'N')
        elif kind is bool:
            output.extend(b'T' if item else b'F')
        elif kind is int:
            blob(b'I', str(item).encode('ascii'))
        elif kind is float:
            if not math.isfinite(item):
                raise _UnsupportedPlan('Nonfinite scalar')
            output.extend(b'D' + struct.pack('>d', item))
        elif kind is str:
            blob(b'S', item.encode('utf-8'))
        elif kind is bytes:
            blob(b'B', item)
        elif isinstance(item, np.generic) and item.dtype.kind in 'biuf':
            if not bool(np.isfinite(item)):
                raise _UnsupportedPlan('Nonfinite NumPy scalar')
            blob(b'G', item.dtype.str.encode('ascii'))
            blob(b'V', item.tobytes())
        elif kind in (list, tuple, dict, np.ndarray, Leg):
            identity = id(item)
            if identity in active:
                raise _UnsupportedPlan('Cyclic graph')
            if identity in memo:
                output.extend(b'R' + struct.pack('>Q', memo[identity]))
                return
            memo[identity] = len(memo)
            # Shape tuples and other temporary containers must stay alive:
            # otherwise CPython may recycle an id during this one traversal.
            anchors.append(item)
            active.add(identity)
            if kind is np.ndarray:
                if item.dtype.kind not in 'biuf' or not np.isfinite(item).all():
                    raise _UnsupportedPlan('Unsupported array')
                if any(np.shares_memory(item, previous) for previous in arrays):
                    raise _UnsupportedPlan('Overlapping distinct array views')
                arrays.append(item)
                blob(b'A', item.dtype.str.encode('ascii'))
                emit(tuple(item.shape))
                blob(b'V', item.tobytes(order='C'))
            elif kind is Leg:
                output.extend(b'L')
                emit(vars(item))
            elif kind is dict:
                output.extend(b'M' + struct.pack('>Q', len(item)))
                for key, child in item.items():
                    if type(key) is not str:
                        raise _UnsupportedPlan('Dictionary keys must be strings')
                    emit(key)
                    emit(child)
            else:
                output.extend((b'[' if kind is list else b'(') + struct.pack('>Q', len(item)))
                for child in item:
                    emit(child)
            active.remove(identity)
        else:
            raise _UnsupportedPlan('Unsupported graph type')

    emit(value)
    return bytes(output)


def _cache_dependencies():
    """Pin the actual loaded native code, Python implementation and thread mode."""
    from . import airframe, meshkit
    library = meshkit.library()
    if library is None:
        raise _UnsupportedPlan('No native library')
    native = Path(library._name).resolve(strict=True)
    paths = [Path(__file__), Path(airframe.__file__), Path(meshkit.__file__), native]
    return dict(files=[(str(path.resolve()), hashlib.sha256(path.read_bytes()).digest()) for path in paths],
                numpy=np.__version__, errors=np.geterr(), thread=threading.get_ident(),
                environment={key: os.environ.get(key) for key in
                             ('FSIM_HANGAR_THREADS', 'OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS')},
                constants=[DOORS, DOOR, DOOR_GAP, DOOR_ROUND, CLEAR, GROUND_CLEAR, MAX_DOOR_DEG, SETTLE, DOOR_REACH, CLIFF_STEP,
                           GAP, METAL, SKIN, STRUT, TYRE])


def _plan_key(todo, solid, foils):
    from . import meshkit
    inputs = dict(solid=solid, foils=foils, legs=[vars(leg) for leg in todo])
    # Reject unsupported/cyclic graphs before JSON or any native dependency load.
    raw = _plan_bytes(inputs)
    return _plan_bytes((b'hangar.request-gear-plan.v1', raw,
                        meshkit._dump({'root': solid, 'foils': foils}), _cache_dependencies()))


def _plan_size(value, seen=None):
    """Conservative retained Python graph accounting, including owned array data."""
    seen = set() if seen is None else seen
    if id(value) in seen:
        return 0
    seen.add(id(value))
    size = sys.getsizeof(value)
    if type(value) is np.ndarray:
        return size + value.nbytes  # Deliberately conservative for owned arrays.
    if type(value) is Leg:
        return size + _plan_size(vars(value), seen)
    if type(value) is dict:
        return size + sum(_plan_size(k, seen) + _plan_size(v, seen) for k, v in value.items())
    if type(value) in (list, tuple):
        return size + sum(_plan_size(child, seen) for child in value)
    return size


class _BayPlanCache:
    def __init__(self, max_entries, max_bytes):
        self.max_entries, self.max_bytes = max_entries, max_bytes
        self.entries, self.retained_bytes = OrderedDict(), 0
        self.lock = threading.RLock()
        self.closed = False

    def get(self, key):
        with self.lock:
            if self.closed or key not in self.entries:
                return None
            snapshot, _ = self.entries[key]
            result = copy.deepcopy(snapshot)
            self.entries.move_to_end(key)
            return result

    def put(self, key, snapshot):
        # Entry allowance covers tuple/OrderedDict bookkeeping as well as the
        # complete key and graph. Active return copies are outside this bound.
        size = _plan_size(snapshot) + sys.getsizeof(key) + 1024
        if size > self.max_bytes:
            return
        with self.lock:
            if self.closed or key in self.entries:
                return
            while self.entries and (len(self.entries) >= self.max_entries
                                    or self.retained_bytes + size > self.max_bytes):
                _, (_, removed) = self.entries.popitem(last=False)
                self.retained_bytes -= removed
            self.entries[key] = (snapshot, size)
            self.retained_bytes += size

    def clear(self):
        with self.lock:
            self.entries.clear()
            self.retained_bytes = 0
            self.closed = True


@contextlib.contextmanager
def _bay_plan_reuse(*, max_entries=4, max_bytes=64*1024*1024):
    """One authored request, at most four plans/64 MiB retained graph and keys.

    Ordinary callers remain uncached. Context-local state does not implicitly
    cross worker threads; nested requests restore the previous request. Every
    supported cold/warm result is a detached whole-graph copy, including fitted
    and mirrored Leg state and internal aliases. No native handles are retained.
    """
    if (type(max_entries) is not int or not 1 <= max_entries <= 4
            or type(max_bytes) is not int or not 1 <= max_bytes <= 64*1024*1024):
        raise ValueError('Gear reuse limits must be within four entries and 64 MiB')
    cache = _BayPlanCache(max_entries, max_bytes)
    token = _BAY_PLAN_CACHE.set(cache)
    try:
        yield cache
    finally:
        cache.clear()
        _BAY_PLAN_CACHE.reset(token)


def _complete_plan(plan, count):
    if type(plan) is not list or len(plan) != count:
        return False
    return all(type(row) is dict and {'leg', 'cut', 'doors', 'cover', 'protrusion', 'allowed'} <= row.keys()
               and type(row['leg']) is Leg and type(row['cut']) is dict and type(row['doors']) is list
               and (row['cover'] is None or type(row['cover']) is dict)
               and type(row['protrusion']) in (int, float) and math.isfinite(row['protrusion'])
               and type(row['allowed']) in (int, float) and math.isfinite(row['allowed']) for row in plan)


def bays(aircraft, solid, foils):
    """Per retractable leg: bay, doors and stowed protrusion, before its cut.

    Reuse is explicitly request-scoped; unsupported graphs use the original
    uncached algorithm. Cached plans never alias caller inputs or other results.
    """
    todo = [leg for leg in legs(aircraft) if leg.retractable]
    cache = _BAY_PLAN_CACHE.get()
    if cache is None or cache.closed or not todo:
        return _bays_uncached(todo, solid, foils)
    try:
        key = _plan_key(todo, solid, foils)
        hit = cache.get(key)
    except (OSError, TypeError, ValueError, RecursionError):
        return _bays_uncached(todo, solid, foils)
    if hit is not None:
        return hit
    plan = _bays_uncached(todo, solid, foils)
    if not _complete_plan(plan, len(todo)):
        return plan
    try:
        _plan_bytes(plan)
        snapshot = copy.deepcopy(plan)
        result = copy.deepcopy(snapshot)
        # A caller/dependency mutation during the cold computation cannot seed
        # an entry under a key describing a different input.
        fresh = [leg for leg in legs(aircraft) if leg.retractable]
        if key == _plan_key(fresh, solid, foils):
            cache.put(key, snapshot)
        return result
    except (OSError, TypeError, ValueError, RecursionError):
        return plan


def _bays_uncached(todo, solid, foils):
    """Original cold algorithm and candidate order; no native state escapes."""
    from . import meshkit
    if not todo:
        return []
    with meshkit.Probe({"foils": foils, "root": solid}) as probe:
        fitted = {}
        for leg in sorted(todo, key=lambda l: l.side < 0):
            twin = fitted.get(leg.name.replace("Left ", "Right ", 1))
            if leg.side < 0 and twin is not None:
                leg.mirrored(twin)
            else:
                leg.fit(probe)
                fitted[leg.name] = leg
        return [_bay(leg, probe, solid, foils, all_legs=todo) for leg in todo]


def _belly_skin(H, X, Y, lo0, hi0, max_step=CLIFF_STEP):
    """Mask out overhanging wings, vertical sidewalls and adjacent nacelles from H by keeping only the continuous skin
    component (adjacent 2.5 cm lattice jumps <= max_step) that dominates the bay opening lo0..hi0."""
    ny, nx = H.shape
    valid = ~np.isnan(H)
    within0 = valid & (X >= lo0[0]) & (X <= hi0[0]) & (Y >= lo0[1]) & (Y <= hi0[1])
    if not within0.any():
        return H.copy()
    comp = np.full((ny, nx), -1, dtype=int)
    cid, best_cid, best_count = 0, -1, -1
    for iy in range(ny):
        for ix in range(nx):
            if not within0[iy, ix] or comp[iy, ix] >= 0:
                continue
            q = deque([(iy, ix)])
            comp[iy, ix] = cid
            in_cnt = 1
            while q:
                cy, cx = q.popleft()
                hc = H[cy, cx]
                for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    ny_, nx_ = cy + dy, cx + dx
                    if 0 <= ny_ < ny and 0 <= nx_ < nx and valid[ny_, nx_] and comp[ny_, nx_] < 0:
                        if abs(H[ny_, nx_] - hc) <= max_step:
                            comp[ny_, nx_] = cid
                            if within0[ny_, nx_]:
                                in_cnt += 1
                            q.append((ny_, nx_))
            if in_cnt > best_count:
                best_count, best_cid = in_cnt, cid
            cid += 1
    out = H.copy()
    out[comp != best_cid] = np.nan
    return out


def _bay(leg, probe, solid, foils, all_legs=None):
    """One leg's bay, doors and protrusion (bays)."""
    from . import meshkit
    pts, on = leg.surface()
    stowed = leg.turned(pts, bogie=on)
    d, _ = probe(stowed)
    protrusion = float(max(d.max(), 0.0))
    # the leg on its way down: where it is inside the airframe (the bay's
    # space) and where it passes through the skin (the opening)
    moving = swept(leg, pts, bogie=on)
    dm, _ = probe(moving)
    inside = moving[dm < 0.0] if (dm < 0.0).any() else stowed
    near = moving[np.abs(dm) < 0.05]
    # Also include vertically compressed deployed wheel/oleo points (hard landing) so the wheel-well pocket clears
    # upward tire travel into belly/sponson fairings (e.g. C-130J, B-52H, MiG-29A).
    ho = leg.hard_oleo()
    if ho > 1e-4:
        spts = _surface_points(leg.sliding_parts(), 0.04)
        if len(spts):
            k_sl, g_sl = leg.slide()
            comp_pts = np.vstack([spts + (s_z * g_sl) * k_sl for s_z in (0.5 * ho, ho)])
            dc, _ = probe(comp_pts)
            if (dc < 0.0).any():
                inside = np.vstack([inside, comp_pts[dc < 0.0]])
            near_c = comp_pts[np.abs(dc) < 0.05]
            if len(near_c):
                near = np.vstack([near, near_c]) if len(near) else near_c
    if len(near):
        # Filter out points where the stowed wheel merely approaches upper fuselage/wing skin (nz > 0)
        du, _ = probe(near + [0.0, 0.0, 0.01])
        dd, _ = probe(near - [0.0, 0.0, 0.01])
        nz = (du - dd) / 0.02
        bot = near[nz < -0.25]
        if not len(bot):
            bot = near[nz < 0.1]
        through_bot = bot if len(bot) else near
    else:
        through_bot = stowed
        nz = np.empty(0)
    # Keep the ray start below any overhanging mid/high wing root on side-mounted main bays
    z_top = float(inside[:, 2].max()) + 0.3
    if leg.side != 0:
        z_top = min(z_top, float(through_bot[:, 2].max()) + 0.20)
    # Include lower-chine skin crossings strictly below z_top so the opening never clips rounded lower chines
    if len(near):
        lower = near[(nz < 0.05) & (near[:, 2] < z_top - 0.06)]
        through = lower if len(lower) else through_bot
    else:
        through = through_bot
    lo0, hi0 = through[:, :2].min(axis=0) - CLEAR, through[:, :2].max(axis=0) + CLEAR
    # (on one lattice for every bay, even about the centre line: a bay and its mirror image get mirror-image doors)
    def lattice(a, b):
        return 0.025 * np.arange(np.floor(a / 0.025), np.ceil(b / 0.025) + 1.0)
    xs = lattice(lo0[0] - leg.door_reach, hi0[0] + leg.door_reach)
    ys = lattice(lo0[1] - leg.door_reach, hi0[1] + leg.door_reach)
    H = skin_heights(probe, xs, ys, z_top)
    X, Y = np.meshgrid(xs, ys)
    H = _belly_skin(H, X, Y, lo0, hi0)
    within0 = (X >= lo0[0]) & (X <= hi0[0]) & (Y >= lo0[1]) & (Y <= hi0[1]) & ~np.isnan(H)
    if within0.any():
        raw_lo, raw_hi = lo0.copy(), hi0.copy()
        lo0 = np.array([float(X[within0].min()), float(Y[within0].min())])
        hi0 = np.array([float(X[within0].max()), float(Y[within0].max())])
        # When a rounded nacelle/chine edge lies inside the final 2.5 cm half-cell before a cliff (e.g. Su-27S nacelle
        # wall at y=1.71 between lattice 1.70 and wing cliff 1.725), keep half a cell of margin toward raw_lo/raw_hi
        # so the bay cutout does not leave a razor-thin uncut wall sliver clipping the sweeping tire.
        for ax in (0, 1):
            if lo0[ax] > raw_lo[ax] + 1e-6:
                lo0[ax] = max(raw_lo[ax], lo0[ax] - 0.015)
            if hi0[ax] < raw_hi[ax] - 1e-6:
                hi0[ax] = min(raw_hi[ax], hi0[ax] + 0.015)
    # the doors: a pair either side of the middle of the opening, each hinged on its outer edge and hanging down
    # open, each edge moved out until its open door clears the leg all the way. Hinged along x (a pair side by side)
    # or along y (one ahead of the other): the one whose open doors stay out of the airframe and clear the leg - the
    # swing's own first (a leg swinging fore and aft between doors hinged along x, a sideways one along y)
    base = _swing(leg.direction, leg.side)
    first = (1, 0) if abs(base[1]) >= abs(base[0]) else (0, 1)
    layouts = [first, first[::-1]] if leg.doors else [first]
    with leg.probes() as legp, leg.sliding_probe() as sprobe:
        tried = [_door_layout(leg, legp, probe, H, [X, Y], iu, iv, lo0.copy(), hi0.copy(), sprobe=sprobe) for iu, iv in layouts]
        if leg.doors and leg.door_deg is None:  # and opened 90 deg (a door that hangs opens little on a curved side,
            # and grows to clear the leg - up a side wall or across a seam, perhaps)
            for iu, iv in layouts:
                tried.append(_door_layout(leg, legp, probe, H, [X, Y], iu, iv, lo0.copy(), hi0.copy(), fixed=90.0, sprobe=sprobe))
        # the swing's own unless another is clearly better or avoids climbing a steep side/chine;
        # one whose doors, meshed, are not closed, whole solids clear of the leg gives way to the next
        order = sorted(range(len(tried)), key=lambda k: (tried[k]["score"] - (0.02 if k == 0 else 0.0), k))
        out = None
        best_fallback = None  # (score_tuple, got) preferring highest ground clearance if every layout is tight

        def evaluate(cand):
            got = _bay_with(leg, cand, X, Y, H, inside, through, solid, foils, protrusion,
                            all_legs=all_legs, sprobe=sprobe)
            ok = True
            leg_clear_all = True
            topo_ok_all = True
            worst_gnd = 1e9
            max_deg = 0.0
            for d in got["doors"]:
                m = meshkit.build(d["scene"])
                topo_ok = (m["boundary_edges"] + m["nonmanifold_edges"] + m["misoriented_edges"] == 0 and m["components"] == 1)
                if not topo_ok:
                    topo_ok_all = False
                    ok = False
                _gooseneck(probe, d, leg=leg, legp=legp, mesh=m)
                _settle(leg, legp, probe, d, mesh=m, sprobe=sprobe)
                d_ok, l_ok, _ = _door_check(leg, legp, d, mesh=m, sprobe=sprobe)
                if not d_ok:
                    ok = False
                if not l_ok:
                    leg_clear_all = False
                g_clr = _door_ground_clearance(leg, d, mesh=m)
                worst_gnd = min(worst_gnd, g_clr)
                max_deg = max(max_deg, abs(float(d.get("deg", 0.0))), abs(float(d.get("rest", d.get("deg", 0.0)))))
            return got, ok, (int(leg_clear_all), int(topo_ok_all), worst_gnd, -max_deg)

        def record_fallback(got, metrics):
            nonlocal out, best_fallback
            if out is None:
                out = got
            if best_fallback is None or metrics > best_fallback[0]:
                best_fallback = (metrics, got)

        for k in order:
            if tried[k]["fails"]:
                continue
            got, ok, metrics = evaluate(tried[k])
            record_fallback(got, metrics)
            if ok:
                return got
        # Asymmetric bay splits along the long axis: short strut-side door well above ground +
        # larger wheel-well door that closes flush to 0 deg once gear is down (as on real F/A-18, EA-18G, Su-27).
        if leg.doors:
            long_axis = (0, 1) if (hi0[0] - lo0[0]) >= (hi0[1] - lo0[1]) else (1, 0)
            asym = []
            for sp in (0.30, 0.70, 0.14, 0.86):
                asym.append(_door_layout(leg, legp, probe, H, [X, Y], long_axis[0], long_axis[1], lo0.copy(), hi0.copy(), split=sp, sprobe=sprobe))
                if leg.door_deg is None:
                    asym.append(_door_layout(leg, legp, probe, H, [X, Y], long_axis[0], long_axis[1], lo0.copy(), hi0.copy(), fixed=90.0, split=sp, sprobe=sprobe))
            asym_valid = [idx for idx in sorted(range(len(asym)), key=lambda idx: (asym[idx]["score"], idx)) if not asym[idx]["fails"]]
            for k in asym_valid[:4]:
                got, ok, metrics = evaluate(asym[k])
                record_fallback(got, metrics)
                if ok:
                    return got
        # Curved belly edges can make the actual meshed door a few millimetres closer to the leg than the 2.5 cm H grid;
        # retry with wider grid clearance on each layout before falling back to failing layouts.
        if leg.doors and (best_fallback is None or not (best_fallback[0][0] and best_fallback[0][1] and best_fallback[0][2] >= leg.hard_oleo() + 0.015)):
            for req in (0.075, 0.10):
                extras = [_door_layout(leg, legp, probe, H, [X, Y], iu, iv, lo0.copy(), hi0.copy(), clear_req=req, sprobe=sprobe)
                          for iu, iv in layouts]
                if leg.door_deg is None:
                    extras += [_door_layout(leg, legp, probe, H, [X, Y], iu, iv, lo0.copy(), hi0.copy(), fixed=90.0, clear_req=req, sprobe=sprobe)
                               for iu, iv in layouts]
                ext_valid = [idx for idx in sorted(range(len(extras)), key=lambda idx: (extras[idx]["score"], idx)) if not extras[idx]["fails"]]
                for k in ext_valid[:2]:
                    got, ok, metrics = evaluate(extras[k])
                    record_fallback(got, metrics)
                    if ok:
                        return got
        for k in order:
            if not tried[k]["fails"]:
                continue
            got, ok, metrics = evaluate(tried[k])
            record_fallback(got, metrics)
            if ok:
                return got
    return best_fallback[1] if best_fallback is not None else out


def _mesh_samples(m, step=0.035, limit=2500):
    """Points over a mesh's triangles (about step apart, capped at limit) so decimated flat door plates cannot
    pass their triangle interiors through a leg between corner vertices."""
    v, t = m["positions"], m["triangles"]
    out = [v]
    for tri in v[t]:
        n = int(np.ceil(max(np.linalg.norm(tri[1] - tri[0]), np.linalg.norm(tri[2] - tri[0]),
                            np.linalg.norm(tri[2] - tri[1])) / step))
        if n < 2:
            continue
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1))
        keep = i + j <= n
        a, b = i[keep] / n, j[keep] / n
        out.append(tri[0] + np.outer(a, tri[1] - tri[0]) + np.outer(b, tri[2] - tri[0]))
    pts = np.vstack(out)
    return pts[:: max(1, len(pts) // limit)]


def _min_ground_clear(leg):
    """Minimum door clearance above the uncompressed tire bottom (m) so open/settled doors
    stay clear of runways and carrier decks even at full hard-landing oleo compression."""
    leg_h = max(float(leg.hinge[2] - (leg.axle[2] - leg.r)), 0.25)
    return min(max(0.28, leg.hard_oleo() + 0.04, leg.static_deflection + 0.14), max(0.20, 0.58 * leg_h))


def _door_ground_clearance(leg, door, mesh=None):
    """Lowest settled height of a hinged door above the leg's uncompressed tire bottom (m)."""
    from . import meshkit
    m = meshkit.build(door["scene"]) if mesh is None else mesh
    # Linear triangles attain their extreme Z strictly at vertices (zero resampling needed).
    P = m["positions"]
    hinge = np.asarray(door["hinge"], float)
    rest = door.get("rest", door["deg"])
    settled = hinge + (P - hinge) @ _rotation(door["axis"], rest).T
    return float(settled[:, 2].min()) - float(leg.axle[2] - leg.r)


def _door_check(leg, legp, door, steps=20, mesh=None, sprobe=None):
    """Single-pass door verification returning (full_ok, leg_clear_ok, topo_ok)."""
    from . import meshkit
    m = meshkit.build(door["scene"]) if mesh is None else mesh
    topo_ok = (m["boundary_edges"] + m["nonmanifold_edges"] + m["misoriented_edges"] == 0 and m["components"] == 1)
    deg = float(door["deg"])
    rest = float(door.get("rest", deg))
    P = _mesh_samples(m, step=0.04, limit=1400)
    hinge = np.asarray(door["hinge"], float)
    R = _rotation(door["axis"], deg)
    opened = hinge + (P - hinge) @ R.T
    leg_ok = all(leg.distance(legp, opened, f).min() >= 0.003 for f in np.linspace(0.0, 1.0, steps + 1))
    if leg_ok and abs(rest - deg) <= 0.5 and leg.distance_down(legp, opened, sprobe).min() < 0.005:
        leg_ok = False
    Rr = _rotation(door["axis"], rest)
    settled = hinge + (P - hinge) @ Rr.T
    if leg_ok and abs(rest - deg) > 0.5 and leg.distance_down(legp, settled, sprobe).min() < 0.005:
        leg_ok = False
    if leg_ok and float(leg.distance(legp, P, 1.0).min()) < 0.002:
        leg_ok = False
    ground = float(leg.axle[2] - leg.r)
    gnd_ok = (float(settled[:, 2].min()) - ground >= _min_ground_clear(leg) - 0.04)
    ang_ok = (deg <= MAX_DOOR_DEG + 0.5 and rest <= MAX_DOOR_DEG + 0.5)
    return (topo_ok and leg_ok and gnd_ok and ang_ok), leg_ok, topo_ok


def _door_ok(leg, legp, door, steps=20, mesh=None, sprobe=None):
    """Whether a door meshes as one closed solid, stays clear of the leg open, at rest and closed,
    keeps realistic opening angles (<= MAX_DOOR_DEG), and stays clear of compressed ground at rest."""
    return _door_check(leg, legp, door, steps=steps, mesh=mesh, sprobe=sprobe)[0]


def _bay_with(leg, best, X, Y, H, inside, through, solid, foils, protrusion, all_legs=None, sprobe=None):
    """The bay, its doors and its cut for one layout of the doors (_door_layout)."""
    doors_at, lo, hi = best["doors"], best["lo"], best["hi"]
    within = (X >= lo[0]) & (X <= hi[0]) & (Y >= lo[1]) & (Y <= hi[1]) & ~np.isnan(H)
    z_lo = float(H[within].min()) if within.any() else float(through[:, 2].min())
    top = float(inside[:, 2].max()) + 0.06
    # each door is the skin over its pane, from its lowest point up to its
    # highest - its hinge, on a side that curves up - and no skin above that
    panes = []
    for door in doors_at:
        if door is None:
            continue
        r = door["rect"]
        cell = (X >= r[0]) & (X <= r[2]) & (Y >= r[1]) & (Y <= r[3]) & ~np.isnan(H)
        z_top = max(float(door["hinge"][2]), float(H[cell].max()) if cell.any() else z_lo) + 0.05
        panes.append((door, z_top))
    if not leg.doors:
        # an open well: the opening is just where the leg passes the skin
        cell = within
        panes.append(({"rect": np.array([lo[0], lo[1], hi[0], hi[1]])},
                      (float(H[cell].max()) if cell.any() else z_lo) + 0.05))
    # the bay: the opening through the skin under the doors, and above it the
    # space the leg passes through and stows in - hollowed only where the
    # airframe is at least 3 cm thick, so it never breaks through another skin
    ilo = np.minimum(inside[:, :2].min(axis=0) - CLEAR, lo)
    ihi = np.maximum(inside[:, :2].max(axis=0) + CLEAR, hi)
    opening = union([{"prim": "box", "material": SKIN,
                      "centre": [0.5 * (d["rect"][0] + d["rect"][2]), 0.5 * (d["rect"][1] + d["rect"][3]),
                                 0.5 * (z_lo - 0.1 + zt + 0.03)],
                      "half": [0.5 * (d["rect"][2] - d["rect"][0]) + 0.5 * DOOR_GAP, 0.5 * (d["rect"][3] - d["rect"][1]) + 0.5 * DOOR_GAP,
                               0.5 * (zt + 0.03 - z_lo + 0.1)], "round": DOOR_ROUND} for d, zt in panes])
    space = {"op": "intersect", "k": 0.0, "children": [
        {"prim": "box", "material": SKIN, "centre": [0.5 * (ilo[0] + ihi[0]), 0.5 * (ilo[1] + ihi[1]), 0.5 * (z_lo - 0.1 + top)],
         "half": [0.5 * (ihi[0] - ilo[0]) + 0.5 * GAP, 0.5 * (ihi[1] - ilo[1]) + 0.5 * GAP, 0.5 * (top - z_lo + 0.1)],
         "round": 0.03 + 0.5 * GAP},
        {"op": "offset", "r": -0.03, "child": solid}]}
    cut = {"op": "union", "k": 0.0, "children": [opening, space]}
    doors = [_door(solid, foils, d["rect"][:2], d["rect"][2:], z_lo - 0.1, zt, d["hinge"], d["axis"], d["deg"],
                   "%s door %d" % (leg.name, k + 1)) for k, (d, zt) in enumerate(panes)] if leg.doors else []
    for door, (d, _) in zip(doors, panes):
        door["buried"] = d.get("buried", 0.0)
    # a door on the leg: the skin over the well's opening, as it lies with the leg stowed (model3d carries it into
    # the leg's own frame, so it closes the well as the leg comes up). Trim its bottom edge in the extended pose so a
    # strut-mounted cover NEVER plunges into the runway/deck past the tire bottom (real aircraft split the strut door
    # from the belly wheel-well cover; the trimmed-off wheel end stays sealed by a flush-reclosing bay door).
    cover = None
    if leg.leg_door:
        from . import meshkit
        d, zt = panes[0]
        cover = _door(solid, foils, d["rect"][:2], d["rect"][2:], z_lo - 0.1, zt, leg.hinge, leg.strut, 0.0, "%s door" % leg.name)
        n_up = leg.R[:, 2]
        n_up = n_up / max(float(np.linalg.norm(n_up)), 1e-9)
        z_min = float(leg.axle[2] - leg.r) + _min_ground_clear(leg)
        # Also trim the strut-mounted cover strictly above any compressed wheel/oleo encroachment (both this leg and
        # any same-side tandem neighbor leg, e.g. C-130J/EC-130H) so hard landings NEVER shove a tire/oleo through a leg cover.
        cm_raw = meshkit.build(cover["scene"])
        down_v = leg.unturned(_mesh_samples(cm_raw, step=0.03, limit=3500), 1.0)
        z_top_cov = float(down_v[:, 2].max())
        neighbors = [leg]
        if all_legs:
            for other in all_legs:
                if other is not leg and other.side == leg.side and abs(float(other.axle[1] - leg.axle[1])) < 1.0 and abs(float(other.axle[0] - leg.axle[0])) < 3.0:
                    neighbors.append(other)
        with contextlib.ExitStack() as st_cov:
            chk_list = []
            for ol in neighbors:
                sp = sprobe if (ol is leg and sprobe is not None) else st_cov.enter_context(ol.sliding_probe())
                chk_list.append((ol, sp))
            worst_bad_z = -1e9
            for ol, sp in chk_list:
                ho_o = ol.hard_oleo()
                k_o, g_o = ol.slide()
                for s_z in (0.0, 0.5 * ho_o, ho_o):
                    dist_o = sp(down_v - (s_z * g_o) * k_o)[0]
                    hit = dist_o < 0.055
                    if np.any(hit):
                        worst_bad_z = max(worst_bad_z, float(down_v[hit, 2].max()))
            if worst_bad_z > -1e8:
                z_min = max(z_min, min(worst_bad_z + 0.075, z_top_cov - 0.10))
        # In stowed frame, points p with (p - p_cut) . n_up >= 0 have z_down >= z_min when extended!
        p_cut = leg.hinge + (z_min - float(leg.hinge[2])) * n_up
        if float(down_v[:, 2].min()) < z_min - 0.005:
            e1 = np.cross(n_up, [1.0, 0.0, 0.0] if abs(n_up[0]) < 0.9 else [0.0, 1.0, 0.0])
            e1 /= np.linalg.norm(e1)
            e2 = np.cross(n_up, e1)
            rect_w = float(d["rect"][2] - d["rect"][0])
            rect_l = float(d["rect"][3] - d["rect"][1])
            rect_h = float(zt - (z_lo - 0.1))
            span_h = max(rect_w, rect_l, rect_h, 0.6) + 0.35
            orig_root = copy.deepcopy(cover["scene"]["root"])
            keep_box = {"prim": "box", "material": SKIN,
                        "centre": (p_cut + (span_h + 0.5 * DOOR_GAP) * n_up).tolist(),
                        "axes": [n_up.tolist(), e1.tolist(), e2.tolist()],
                        "half": [span_h, span_h, span_h], "round": DOOR_ROUND}
            bay_box = {"prim": "box", "material": SKIN,
                       "centre": (p_cut - (span_h + 0.5 * DOOR_GAP) * n_up).tolist(),
                       "axes": [n_up.tolist(), e1.tolist(), e2.tolist()],
                       "half": [span_h, span_h, span_h], "round": DOOR_ROUND}
            cover["scene"]["root"] = {"op": "intersect", "k": 0.0, "children": [orig_root, keep_box]}
            # Generate complementary flush-closing hinged wheel-well bay door(s) for the trimmed-off wheel end
            # so retracted cruise flight NEVER exposes tires in an open belly bay (real B707/E-3G/KC-135/C-17/B-52/
            # C-130J/H-6K/Su-27S/Su-25 sequenced wheel-well doors). Evaluate single-panel and swing-normal 2-panel
            # clamshell layouts using fast coarse probing, then keep crisp final door scenes for model3d.
            bay_scene = copy.deepcopy(cover["scene"])
            bay_scene["root"] = {"op": "intersect", "k": 0.0, "children": [copy.deepcopy(orig_root), bay_box]}
            def _probe_build(sc_in):
                sc_p = copy.deepcopy(sc_in)
                sc_p["cell"] = max(float(sc_p.get("cell", 0.005)), 0.022)
                sc_p["error"] = max(float(sc_p.get("error", 0.002)), 0.008)
                return meshkit.build(sc_p)
            bm = _probe_build(bay_scene)
            bv = bm["positions"]
            if len(bv) >= 4 and len(bm["triangles"]) >= 2:
                z_gnd_bay = float(leg.axle[2] - leg.r)
                lateral_swing = abs(float(n_up[1])) >= abs(float(n_up[0]))
                bm_pts = _mesh_samples(bm, step=0.065, limit=320)
                bv_lo = bv.min(axis=0)
                bv_hi = bv.max(axis=0)
                bv_mid = 0.5 * (bv_lo + bv_hi)
                bv_half = 0.5 * (bv_hi - bv_lo) + 0.12

                def _make_panel(scene_obj, mesh_obj, sample_pts, edge_axis, side_sign, deg_val, label_str):
                    pv = mesh_obj["positions"]
                    if len(pv) < 4 or len(mesh_obj["triangles"]) < 2:
                        return None
                    if edge_axis == 1:
                        val = float(pv[:, 1].min()) if side_sign < 0 else float(pv[:, 1].max())
                        ep = pv[np.abs(pv[:, 1] - val) <= 0.08]
                        if len(ep) == 0:
                            ep = pv
                        hpt = np.array([float(ep[:, 0].mean()), val, float(ep[:, 2].min())])
                        avec = np.array([float(side_sign), 0.0, 0.0])
                    else:
                        val = float(pv[:, 0].min()) if side_sign < 0 else float(pv[:, 0].max())
                        ep = pv[np.abs(pv[:, 0] - val) <= 0.08]
                        if len(ep) == 0:
                            ep = pv
                        hpt = np.array([val, float(ep[:, 1].mean()), float(ep[:, 2].min())])
                        avec = np.array([0.0, float(-side_sign), 0.0])
                    return {
                        "scene": scene_obj,
                        "mesh": mesh_obj,
                        "pts": sample_pts,
                        "hinge": hpt,
                        "axis": avec,
                        "deg": float(deg_val),
                        "rest": float(deg_val),
                        "buried": 0.0,
                        "label": label_str,
                    }

                def _split_scene(axis_idx, cut_val, keep_high):
                    sc_h = copy.deepcopy(bay_scene)
                    c_h = bv_mid.tolist()
                    h_h = bv_half.tolist()
                    h_ax = float(bv_half[axis_idx]) + 0.10
                    h_h[axis_idx] = h_ax
                    c_h[axis_idx] = (cut_val + h_ax + 0.5 * DOOR_GAP) if keep_high else (cut_val - h_ax - 0.5 * DOOR_GAP)
                    half_box = {"prim": "box", "material": SKIN, "centre": c_h,
                                "half": h_h, "round": DOOR_ROUND}
                    sc_h["root"] = {"op": "intersect", "k": 0.0, "children": [copy.deepcopy(bay_scene["root"]), half_box]}
                    m_h = _probe_build(sc_h)
                    pts_h = _mesh_samples(m_h, step=0.065, limit=240) if len(m_h["triangles"]) >= 2 else np.empty((0, 3))
                    return sc_h, m_h, pts_h

                cand_layouts = []
                # Layout 1: Swing-normal 2-panel clamshell (clears full swing arc + cuts ground drop in half!)
                norm_ax = 0 if lateral_swing else 1
                lo_n, hi_n = float(bv_lo[norm_ax]), float(bv_hi[norm_ax])
                if hi_n - lo_n >= 0.35:
                    mid_n = 0.5 * (lo_n + hi_n)
                    sc_lo, m_lo, pts_lo = _split_scene(norm_ax, mid_n, False)
                    sc_hi, m_hi, pts_hi = _split_scene(norm_ax, mid_n, True)
                    for deg_try in (95.0, 108.0, 118.0):
                        pa = _make_panel(sc_lo, m_lo, pts_lo, norm_ax, -1, deg_try, "%s bay door 1" % leg.name)
                        pb = _make_panel(sc_hi, m_hi, pts_hi, norm_ax, +1, deg_try, "%s bay door 2" % leg.name)
                        if pa is not None and pb is not None:
                            cand_layouts.append([pa, pb])
                # Layout 2: Single panel hinged on edge opposite n_up (inboard keel for lateral, far end for fore/aft)
                if lateral_swing:
                    s_opp = -1 if float(n_up[1]) >= 0.0 else 1
                    for deg_try in (95.0, 108.0, 118.0):
                        p1 = _make_panel(bay_scene, bm, bm_pts, 1, s_opp, deg_try, "%s bay door" % leg.name)
                        if p1 is not None:
                            cand_layouts.append([p1])
                else:
                    s_opp = -1 if float(n_up[0]) >= 0.0 else 1
                    for deg_try in (95.0, 108.0, 118.0):
                        p1 = _make_panel(bay_scene, bm, bm_pts, 0, s_opp, deg_try, "%s bay door" % leg.name)
                        if p1 is not None:
                            cand_layouts.append([p1])
                # Layout 3: Single swing-normal panel on either outer edge (helpful for narrow bays)
                for s_n in (-1, +1):
                    for deg_try in (100.0, 115.0):
                        pn = _make_panel(bay_scene, bm, bm_pts, norm_ax, s_n, deg_try, "%s bay door" % leg.name)
                        if pn is not None:
                            cand_layouts.append([pn])

                best_choice = None
                with leg.probes() as bay_legp:
                    for layout in cand_layouts:
                        worst_open = np.inf
                        worst_gnd = np.inf
                        topo_all = True
                        settled_list = []
                        for p in layout:
                            pm = p["mesh"]
                            if pm["boundary_edges"] + pm["nonmanifold_edges"] + pm["misoriented_edges"] != 0 or pm["components"] != 1:
                                topo_all = False
                            pts_s = p["pts"]
                            hp = p["hinge"]
                            R_op = _rotation(p["axis"], p["deg"])
                            op_pts = hp + (pts_s - hp) @ R_op.T
                            for frac in np.linspace(0.0, 1.0, 17):
                                d_f = float(leg.distance(bay_legp, op_pts, float(frac)).min())
                                if d_f < worst_open:
                                    worst_open = d_f
                            rest_val = p["deg"]
                            if getattr(leg, "close_doors_when_down", True):
                                d_shut_down = float(leg.distance_down(bay_legp, pts_s, sprobe).min())
                                if d_shut_down >= 0.008:
                                    sweep_ok = True
                                    for sdeg in np.linspace(0.0, p["deg"], 7):
                                        sw = hp + (pts_s - hp) @ _rotation(p["axis"], float(sdeg)).T
                                        if float(leg.distance(bay_legp, sw, 0.0).min()) < 0.006:
                                            sweep_ok = False
                                            break
                                    if sweep_ok:
                                        rest_val = 0.0
                            R_rs = _rotation(p["axis"], rest_val)
                            rs_pts = hp + (pts_s - hp) @ R_rs.T
                            d_rs = float(leg.distance_down(bay_legp, rs_pts, sprobe).min())
                            if d_rs < worst_open:
                                worst_open = d_rs
                            g_clr = min(float(op_pts[:, 2].min()), float(rs_pts[:, 2].min())) - z_gnd_bay
                            if g_clr < worst_gnd:
                                worst_gnd = g_clr
                            settled_list.append(rest_val)
                        # Require 40 mm coarse-probe margin so fine-mesh door_clearance stays strictly positive
                        open_ok = worst_open >= 0.040
                        gnd_ok = worst_gnd >= 0.05
                        key = (int(topo_all), int(open_ok), int(gnd_ok),
                               round(min(worst_open, 0.25), 4), round(min(worst_gnd, 0.5), 3),
                               -len(layout), -max(p["deg"] for p in layout))
                        if best_choice is None or key > best_choice[0]:
                            best_choice = (key, layout, settled_list)
                if best_choice is not None:
                    _, chosen_layout, chosen_rests = best_choice
                    for p, rval in zip(chosen_layout, chosen_rests):
                        p_out = {k: v for k, v in p.items() if k not in ("mesh", "pts")}
                        p_out["rest"] = float(rval)
                        doors.append(p_out)
            cm_keep = _probe_build(cover["scene"])
            if len(cm_keep["positions"]) < 4 or len(cm_keep["triangles"]) < 2:
                cover = None
    # how far out the stowed leg may stand: an open well's wheel up to its radius
    return {"leg": leg, "cut": cut, "doors": doors, "cover": cover, "protrusion": protrusion,
            "allowed": 0.0 if leg.doors else leg.r}


def _door_layout(leg, legp, probe, H, UV, iu, iv, lo, hi, fixed=None, clear_req=CLEAR, split=0.5, sprobe=None):
    """The pair of doors across u (iu: 0 x, 1 y), hinged along v, either side of the opening's split: each edge moved
    out until its door, hanging open, clears the leg (staying within the continuous belly skin H). Its score: the most
    of an open door inside the airframe (a share of its points), a penalty for climbing high off the belly onto a
    chine/sidewall, a strong penalty for doors whose hanging/settled bottom drops below compressed ground clearance,
    and 1 for each door that has no skin or cannot clear the leg."""
    um = lo[iu] + float(split) * (hi[iu] - lo[iu])
    edges = [lo[iu], hi[iu]]
    limit = leg.door_reach + max(um - lo[iu], hi[iu] - um)
    U, V = UV[iu], UV[iv]
    in_v = (V >= lo[iv]) & (V <= hi[iv]) & ~np.isnan(H)
    u_min = float(U[in_v].min()) if in_v.any() else lo[iu]
    u_max = float(U[in_v].max()) if in_v.any() else hi[iu]
    in_bay = in_v & (U >= lo[iu]) & (U <= hi[iu])
    z_floor = float(H[in_bay].min()) if in_bay.any() else None
    ground = float(leg.axle[2] - leg.r)
    req_g = _min_ground_clear(leg)
    doors, fails, buried, climb, gnd_pen = [], 0, 0.0, 0.0, 0.0
    for k, sgn in ((0, -1.0), (1, 1.0)) if leg.doors else ():
        while True:
            door = _door_frame(H, UV, iu, iv, lo, hi, um, edges[k], sgn)
            if door is not None:
                door["deg"] = fixed if fixed is not None else _hang(door, leg)
            nxt = edges[k] + sgn * 0.025
            out_of_skin = (nxt < u_min - 1e-6) if sgn < 0 else (nxt > u_max + 1e-6)
            if door is None or _door_clear(leg, legp, door, sprobe=sprobe) >= clear_req or abs(edges[k] - um) > limit or out_of_skin:
                break
            edges[k] = nxt
        if door is None:
            fails += 1
        else:
            door["buried"] = _door_buried(probe, door)
            if door["buried"] > 0.02 and leg.door_deg is None and fixed is None:
                # (hanging, part of it lies inside the airframe - a fuselage widening along the hinge, a door on a
                # steep side: the angle, 20 to MAX_DOOR_DEG, that buries least and still clears the leg, nearest hanging)
                hang = door["deg"]
                tries = [(round(door["buried"], 2), 0.0, hang)]
                for deg in range(20, int(MAX_DOOR_DEG) + 1, 5):
                    door["deg"] = float(deg)
                    b = round(_door_buried(probe, door), 2)
                    if b < tries[0][0] and _door_clear(leg, legp, door, sprobe=sprobe) >= clear_req:
                        tries.append((b, abs(deg - hang), float(deg)))
                b, _, door["deg"] = min(tries)
                door["buried"] = _door_buried(probe, door)
            fails += int(_door_clear(leg, legp, door, sprobe=sprobe) < clear_req)
            buried = max(buried, door["buried"])
            if z_floor is not None:
                climb = max(climb, max(0.0, float(door["hinge"][2]) - z_floor - 0.35))
            # Check open/settled ground clearance so narrow longitudinal clamshell doors always beat giant
            # transverse barn doors that plunge underground into runways/carrier decks!
            P = door["points"][: len(door["points"]) // 2]
            hinge = np.asarray(door["hinge"], float)
            open_min_z = float((hinge + (P - hinge) @ _rotation(door["axis"], door["deg"]).T)[:, 2].min())
            if open_min_z < ground + req_g:
                # Check if settling (closing back 0..deg or slightly wider <= MAX_DOOR_DEG) clears both ground and standing/compressed leg
                can_settle = False
                best_z = open_min_z
                for cand_deg in [0.0] + list(np.arange(5.0, min(door["deg"], MAX_DOOR_DEG) + 0.1, 10.0)) + list(
                    np.arange(door["deg"] + 5.0, MAX_DOOR_DEG + 0.1, 10.0)
                ):
                    o = hinge + (P - hinge) @ _rotation(door["axis"], float(cand_deg)).T
                    mz = float(o[:, 2].min())
                    if mz > best_z:
                        best_z = mz
                    if mz >= ground + req_g and float(leg.distance_down(legp, o, sprobe).min()) >= CLEAR:
                        if float(np.mean(probe(o)[0] < -(DOOR + 0.01))) <= 0.03:
                            can_settle = True
                            break
                if can_settle:
                    # Prefer layouts that don't even dip near the ground during opening over ones requiring settle
                    if open_min_z < ground + 0.05:
                        gnd_pen += 0.25
                else:
                    gnd_pen += 2.0 + 4.0 * max(0.0, (ground + req_g) - best_z)
        doors.append(door)
    lo[iu], hi[iu] = edges
    return {"doors": doors, "lo": lo, "hi": hi, "fails": fails, "score": fails + buried + climb + gnd_pen}


def _hang(door, leg):
    """How far a door turns open (deg): the design's door_deg, or until it hangs straight down from its hinge - a
    flat door 90 deg, one curving round a fuselage's side less (turned further it would stand out sideways)."""
    if leg.door_deg is not None:
        return min(float(leg.door_deg), MAX_DOOR_DEG)
    a = door["axis"] / np.linalg.norm(door["axis"])
    P = door["points"][: len(door["points"]) // 2]  # (the skin's side)
    rel = P - door["hinge"]
    rel -= np.outer(rel @ a, a)
    far = np.linalg.norm(rel, axis=1)
    c = rel[far >= 0.9 * far.max()].mean(axis=0)
    t = np.array([0.0, 0.0, -1.0]) - a[2] * a
    c, t = c / np.linalg.norm(c), t / np.linalg.norm(t)
    return float(np.clip(np.degrees(np.arctan2(np.dot(a, np.cross(c, t)), np.dot(c, t))), 30.0, MAX_DOOR_DEG))


def _settle(leg, legp, probe, door, mesh=None, sprobe=None):
    """How far a door stays open once its leg is down (door["rest"], deg):
    - When leg.close_doors_when_down is True (real NATOPS / flight-manual sequenced wheel-well doors on
      F/A-18C, EA-18G, F-15C, F-22A, F-35A, Su-27S, J-20A, Su-57, Typhoon, Rafale, Gripen, Mirage 2000C,
      transports, etc.), close back flush to 0 deg whenever the closed door clears the standing & compressed leg!
    - Otherwise (strut-adjacent door or types whose doors stay open on the ground), stay at door["deg"]
      unless ground clearance or hard-landing oleo clearance requires settling to a safer angle (<= MAX_DOOR_DEG)."""
    from . import meshkit
    m = meshkit.build(door["scene"]) if mesh is None else mesh
    V = m["positions"]
    hinge = np.asarray(door["hinge"], float)
    ground = float(leg.axle[2] - leg.r)
    req_g = _min_ground_clear(leg)

    door["deg"] = min(float(door["deg"]), MAX_DOOR_DEG)
    door["rest"] = door["deg"]
    P = _mesh_samples(m, step=0.05, limit=500)

    def opened(deg):
        return hinge + (P - hinge) @ _rotation(door["axis"], deg).T

    a = door["axis"] / np.linalg.norm(door["axis"])
    rel = P - hinge
    far = np.linalg.norm(rel - np.outer(rel @ a, a), axis=1) > 0.08

    # 1. Sequenced down-and-locked flush re-closure (0 deg) for wheel-well bay doors clear of standing & compressed leg
    if getattr(leg, "close_doors_when_down", True):
        o0 = opened(0.0)
        if float(o0[:, 2].min()) - ground >= req_g:
            if float(leg.distance_down(legp, o0, sprobe).min()) >= CLEAR * 0.55:
                # Verify door sweeps cleanly from open (deg) -> closed (0 deg) around the locked-down leg
                sweep_ok = True
                for sdeg in np.linspace(0.0, door["deg"], 9):
                    osw = opened(float(sdeg))
                    if float(leg.distance(legp, osw, 0.0).min()) < 0.012:
                        sweep_ok = False
                        break
                if sweep_ok:
                    door["rest"] = 0.0
                    return

    o_deg = opened(door["deg"])
    if (float((hinge + (V - hinge) @ _rotation(door["axis"], door["deg"]).T)[:, 2].min()) - ground >= req_g
            and float(leg.distance_down(legp, o_deg, sprobe).min()) >= 0.015):
        return

    # 2. Ground- and compressed-leg-clearance fallback: try wider (<= MAX_DOOR_DEG) or closing angles
    closing = [0.0] + sorted(np.arange(5.0, door["deg"], 5.0), key=lambda g: abs(g - door["deg"]))
    wider = sorted(np.arange(door["deg"] + 5.0, MAX_DOOR_DEG + 0.1, 5.0), key=lambda g: abs(g - door["deg"]))
    for deg in closing:
        o = opened(deg)
        if float(o[:, 2].min()) - ground < req_g:
            continue
        if float(leg.distance_down(legp, o, sprobe).min()) < CLEAR:
            continue
        if np.mean((probe(o)[0] < -(DOOR + 0.01)) & far) <= 0.02:
            door["rest"] = float(deg)
            return
    for deg in wider:
        o = opened(deg)
        if float(o[:, 2].min()) - ground < req_g:
            continue
        if float(leg.distance_down(legp, o, sprobe).min()) < CLEAR:
            continue
        if np.mean((probe(o)[0] < -(DOOR + 0.01)) & far) <= 0.02:
            if all(leg.distance(legp, o, f).min() >= 0.0 for f in np.linspace(0.0, 1.0, 21)):
                door["deg"] = float(deg)
                door["rest"] = float(deg)
                return
            door["rest"] = float(deg)
            return
    # Soft fallback if req_g was slightly too strict for a tight fuselage: pick the highest-clearance legal angle
    # (clear of compressed leg and airframe) so a door never stays stuck underground or clipping the rising tire!
    best_deg, best_clr = None, (-1e9, -1e9)
    for deg in np.arange(0.0, MAX_DOOR_DEG + 0.1, 5.0):
        o = opened(float(deg))
        ld = float(leg.distance_down(legp, o, sprobe).min())
        if ld < 0.012:
            continue
        if np.mean((probe(o)[0] < -(DOOR + 0.01)) & far) > 0.03:
            continue
        clr = float(o[:, 2].min()) - ground
        score = (int(clr >= req_g - 0.02), clr + 0.25 * min(ld, 0.08))
        if score > best_clr:
            best_clr, best_deg = score, float(deg)
    if best_deg is not None:
        door["rest"] = best_deg


def _mesh_buried(probe, door, P):
    """The share of a meshed door's points (P) inside the airframe open, beyond the strip along its hinge (there its
    own thickness dips into the skin beside it as it turns)."""
    a = door["axis"] / np.linalg.norm(door["axis"])
    rel = P - door["hinge"]
    far = np.linalg.norm(rel - np.outer(rel @ a, a), axis=1) > 0.08
    d, _ = probe(door["hinge"] + rel @ _rotation(door["axis"], door["deg"]).T)
    return float(np.mean((d < -(DOOR + 0.01)) & far))


def _gooseneck(probe, door, leg=None, legp=None, mesh=None):
    """A door wrapping round a curved side - a nacelle's, a fuselage's - that buries the strip along its hinge as it
    turns, hinged out from the skin as a real one is on gooseneck arms, as little as lets it swing clear (by its
    mesh: the skin's heights straight down miss a steep side), without shifting the open door into the leg."""
    from . import meshkit
    m = meshkit.build(door["scene"]) if mesh is None else mesh
    P = _mesh_samples(m, step=0.04, limit=1200)
    buried = _mesh_buried(probe, door, P)
    if buried <= 0.02:
        return
    out, base = _outward(probe, door), np.asarray(door["hinge"], float).copy()
    R = _rotation(door["axis"], door["deg"])
    best = (buried, 0.0)
    for off in np.arange(0.03, 0.301, 0.03):
        door["hinge"] = base + off * out
        if leg is not None and legp is not None:
            opened = door["hinge"] + (P - door["hinge"]) @ R.T
            if not all(leg.distance(legp, opened, f).min() >= 0.0 for f in np.linspace(0.0, 1.0, 25)):
                continue
        b = _mesh_buried(probe, door, P)
        if b < best[0] - 0.005:
            best = (b, off)
        if b <= 0.02:
            break
    # (only where it does swing clear: arms that leave it buried are no better than none)
    door["hinge"] = base + (best[1] if best[0] <= 0.03 else 0.0) * out


def _outward(probe, door):
    """Out of the airframe at a door's hinge, square to its axis: where gooseneck arms set the hinge."""
    h, a = door["hinge"], door["axis"] / np.linalg.norm(door["axis"])
    e = 0.02
    d, _ = probe(np.array([h + [e, 0, 0], h - [e, 0, 0], h + [0, e, 0], h - [0, e, 0], h + [0, 0, e], h - [0, 0, e]]))
    g = np.array([d[0] - d[1], d[2] - d[3], d[4] - d[5]])
    g -= np.dot(g, a) * a
    n = np.linalg.norm(g)
    return g / n if n > 1e-9 else np.array([0.0, 0.0, -1.0])


def _door_buried(probe, door):
    """The share of an open door's skin inside the airframe (deeper than its own thickness and a little)."""
    P = door["points"][: len(door["points"]) // 2]
    R = _rotation(door["axis"], door["deg"])
    d, _ = probe(door["hinge"] + (P - door["hinge"]) @ R.T)
    return float(np.mean(d < -(DOOR + 0.01)))


def _door(solid, foils, lo, hi, z_lo, z_hi, hinge, axis, deg, label):
    """A door: the skin inside the box (lo..hi in x-y, z_lo..z_hi), shrunk by
    half the door seam gap, as a shell DOOR thick."""
    c = np.array([0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1]), 0.5 * (z_lo + z_hi)])
    half = np.array([0.5 * (hi[0] - lo[0]) - 0.5 * DOOR_GAP, 0.5 * (hi[1] - lo[1]) - 0.5 * DOOR_GAP, 0.5 * (z_hi - z_lo)])
    box = {"prim": "box", "material": SKIN, "centre": c, "half": half, "round": DOOR_ROUND}
    shell = {"op": "subtract", "k": 0.0, "cut_material": SKIN,
             "a": {"op": "intersect", "k": 0.0, "children": [solid, box]},
             "b": {"op": "offset", "r": -DOOR, "child": solid}}
    return {"scene": {"cell": 0.005, "error": 0.002, "safety": 3.0, "sharp_deg": 40.0, "max_triangles": 1500,
                      "foils": foils, "root": shell},
            "hinge": np.asarray(hinge, float), "axis": np.asarray(axis, float), "deg": deg, "label": label}


def _door_frame(H, UV, iu, iv, lo, hi, um, edge, sgn):
    """A door from um out to edge (sgn: the side, -1 towards lower u): its
    rect, hinge (on the skin at the edge's middle), axis and points on it -
    or None where there is no skin."""
    U, V = UV[iu], UV[iv]
    a, b = (edge, um) if sgn < 0 else (um, edge)
    inpane = (U >= a) & (U <= b) & (V >= lo[iv]) & (V <= hi[iv]) & ~np.isnan(H)
    if not inpane.any():
        return None
    rect = np.zeros(4)
    rect[iu], rect[2 + iu], rect[iv], rect[2 + iv] = a, b, lo[iv], hi[iv]
    # the hinge: along the door's own outer edge on the skin - the outermost skin across each row of it - the line
    # that fits it best: on a belly that slopes, or a nose that tapers and curves, the edge does not run level along v,
    # and a level hinge would turn the door partly in its own plane, or about one corner of it
    edge = []
    for v in np.unique(V[inpane]):
        cand = np.flatnonzero((inpane & (V == v)).ravel())
        k = cand[np.argmax(sgn * U.ravel()[cand])]
        edge.append([UV[0].ravel()[k], UV[1].ravel()[k], H.ravel()[k]])
    edge = np.asarray(edge)
    hinge = edge.mean(axis=0)
    # the turn that takes the door's free edge (towards um) down
    axis = np.zeros(3)
    axis[iv] = sgn if iu == 1 else -sgn
    if len(edge) >= 3:
        along = np.linalg.svd(edge - hinge)[2][0]
        if np.dot(along, axis) < 0.0:
            along = -along
        # (no more than 35 deg off level along v: a few cells of skin are not an edge)
        if np.dot(along, axis) > np.cos(np.radians(35.0)):
            axis = along / np.linalg.norm(along)
    P = np.stack([UV[0][inpane], UV[1][inpane], H[inpane]], axis=1)
    # Include the upper rim of steeply curved chine/nacelle edges (up to the pane's z_top = max(H, hinge_z) + 0.05)
    # so _door_clear accounts for the actual meshed vertical lip before moving on to meshing.
    z_rim = max(float(hinge[2]), float(H[inpane].max())) + 0.05
    v_vals = V[inpane]
    rim_mask = (np.abs(v_vals - lo[iv]) < 0.03) | (np.abs(v_vals - hi[iv]) < 0.03)
    pts_list = [P, P + [0.0, 0.0, DOOR]]
    if rim_mask.any():
        Pr = P[rim_mask].copy()
        steep = Pr[:, 2] > float(H[inpane].min()) + 0.08
        if steep.any():
            Pr = Pr[steep]
            Pr[:, 2] = np.maximum(Pr[:, 2] + DOOR, z_rim)
            pts_list.append(Pr)
    P = np.vstack(pts_list)
    return {"rect": rect, "hinge": hinge, "axis": axis, "points": P}


def _door_clear(leg, probes, door, steps=24, sprobe=None):
    """How far the door, open, stays from the leg as it swings and compresses on hard landing (m)."""
    R = _rotation(door["axis"], door["deg"])
    opened = door["hinge"] + (door["points"] - door["hinge"]) @ R.T
    fs = np.linspace(0.0, 1.0, steps + 1)
    d = float(min(p(np.vstack([leg.unturned(opened, f, bogie) for f in fs]))[0].min() for p, bogie in probes))
    if sprobe is not None and d >= 0.0:
        ho = leg.hard_oleo()
        if ho > 1e-4:
            k, gain = leg.slide()
            d = min(d, float(sprobe(opened - (ho * gain) * k)[0].min()))
    return d


def _box_sdf(pts, centre, half, radius=0.0):
    q = np.abs(pts - np.asarray(centre, float)) - (np.asarray(half, float) - float(radius))
    return np.linalg.norm(np.maximum(q, 0.0), axis=1) + np.minimum(np.max(q, axis=1), 0.0) - float(radius)


def sweep_opening_margin(leg, probe, cut, steps=25, wheel_only=True):
    """Worst margin (m; negative = inside the bay opening, positive = clipping uncut skin outside the opening)
    of the leg's sweeping skin crossings across f in [0..1] against cut's opening cutout boxes."""
    if wheel_only:
        pts = _surface_points(leg.part_groups()["wheel"], 0.04)
        on = np.ones(len(pts), bool) if leg.bogie_turns else np.zeros(len(pts), bool)
    else:
        pts, on = leg.surface(step=0.04)
        keep = np.linalg.norm(pts - leg.hinge, axis=1) > 0.25
        pts, on = pts[keep], on[keep]
    moving = swept(leg, pts, steps=steps, bogie=on)
    dm, _ = probe(moving)
    near = moving[np.abs(dm) < 0.02]
    if not len(near):
        return -1.0
    du, _ = probe(near + [0.0, 0.0, 0.01])
    dd, _ = probe(near - [0.0, 0.0, 0.01])
    cross = near[((du - dd) / 0.02) < 0.25]
    if not len(cross):
        return -1.0
    opening = cut["children"][0] if cut.get("op") == "union" else cut
    boxes = opening["children"] if opening.get("op") == "union" else [opening]
    ds = np.min([_box_sdf(cross, b["centre"], b["half"], b.get("round", 0.0)) for b in boxes], axis=0)
    return float(ds.max())
