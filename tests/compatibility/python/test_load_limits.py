"""The limits that follow the load, and an activity's abnormal states (docs/architecture/modules/simulation/vehicle-interface.md, 7.3): a wing's least
airspeed rises with what it carries, and its profile is given at that weight; commanded slower than it can hold level, it
keeps its height on the speed floor and says so; a turn at a low airspeed is flown within the bank that speed leaves; an
aircraft pulled from the altitude it commands says that it deviates."""
import math
import types
import unittest

import fsim
from fsim import agra


def make_world():
    return fsim.World("py-load", publish=False, workers=1, pin_workers=False, seed=5, terrain=False)


def seconds(w, s):
    w.step(int(round(s / w.step_seconds)))


def loaded_f16c(w, altitude_m=3000.0):
    v = w.create_vehicle("viper", "jsbsim:f16c", latitude_deg=40.0, longitude_deg=0.0, altitude_msl_m=altitude_m, airspeed_ms=165.0, heading_deg=90.0)
    w.step()
    spawned = types.SimpleNamespace(mass_kg=v.mass_kg, min_cas_ms=v.performance.min_cas_ms, revision=v.control_revision,
                                    load_speed_ratio=v.performance.load_speed_ratio, load_kg=v.performance.load_kg)
    v.load_loadout("air superiority")
    v.load_loadout("external tanks")
    w.step(2)
    return v, spawned


class LoadLimits(unittest.TestCase):
    def test_the_flags(self):
        self.assertEqual((int(fsim.ActivityFlag.LOW_ENERGY), int(fsim.ActivityFlag.DEVIATING), int(fsim.ActivityFlag.UPSET)), (64, 128, 256))
        active = lambda flags: types.SimpleNamespace(state=fsim.ActivityState.ACTIVE, constraints=int(flags))  # noqa: E731
        self.assertEqual(agra.activity_state(active(fsim.ActivityFlag.LOW_ENERGY)), "ACTIVE_PARTIALLY_CONSTRAINED")
        self.assertEqual(agra.activity_state(active(fsim.ActivityFlag.DEVIATING)), "ACTIVE_FULLY_CONSTRAINED")
        self.assertEqual(agra.activity_state(active(fsim.ActivityFlag.UPSET)), "ACTIVE_FULLY_CONSTRAINED")

    def test_the_least_airspeed_follows_the_load(self):
        w = make_world()
        v, spawned = loaded_f16c(w)
        ratio = math.sqrt(v.mass_kg / spawned.mass_kg)
        self.assertGreater(ratio, 1.15)
        self.assertAlmostEqual(v.performance.min_cas_ms, spawned.min_cas_ms * ratio, delta=0.003 * spawned.min_cas_ms)
        self.assertGreater(v.control_revision, spawned.revision)
        # the least a command may ask keeps its margin over that: one below is refused under REJECT, one at it flown
        least = v.performance.least_cas_ms
        self.assertAlmostEqual(least, 1.1 * v.performance.min_cas_ms, places=9)
        # the platform's own figures for its load, through the C ABI (1.68): the ratio its least airspeeds are multiplied
        # by (in steps of half a percent), and what it weighs beyond its tables' weight
        self.assertAlmostEqual(v.performance.load_speed_ratio, ratio, delta=0.006)
        self.assertEqual(spawned.load_speed_ratio, 1.0)
        self.assertAlmostEqual(v.performance.load_kg - spawned.load_kg, v.mass_kg - spawned.mass_kg, delta=5.0)
        for below in (spawned.min_cas_ms, v.performance.min_cas_ms, least - 0.5):
            with self.assertRaises(fsim.Rejected) as refused:
                v.submit_hsa(speed=below, speed_reference="calibrated_airspeed", range=fsim.RangePolicy.REJECT)
            self.assertEqual(refused.exception.reason, "performance_limit")
            self.assertEqual(refused.exception.constraint, "min_airspeed")
        v.submit_hsa(speed=least + 0.01, speed_reference="calibrated_airspeed", range=fsim.RangePolicy.REJECT)
        # its profile at the weight it has: none was given beyond its tables' heaviest row
        profile = v.performance_profile("hsa_csa")
        self.assertAlmostEqual(profile.weight_kg, v.mass_kg, delta=5.0)
        self.assertTrue(profile.min_airspeed)
        self.assertTrue(profile.max_airspeed)
        # unloaded: as it spawned
        for station in sorted({s.station for s in v.stores}):
            v.load_store(station, None)
        w.step(2)
        self.assertAlmostEqual(v.performance.min_cas_ms, spawned.min_cas_ms, delta=1e-9)

    def test_slower_than_it_can_hold_level_it_keeps_its_height_and_says_so(self):
        # a Mirage 2000 with its tanks and missiles: it cannot hold its height at the least airspeed it may be commanded
        w = make_world()
        v = w.create_vehicle("mirage", "jsbsim:mirage2000", latitude_deg=40.0, longitude_deg=0.0, altitude_msl_m=3000.0, airspeed_ms=165.0,
                             heading_deg=90.0)
        w.step()
        v.load_loadout("air defence")
        v.load_loadout("external tanks")
        w.step(2)
        asked = v.performance.least_cas_ms
        a = v.submit_hsa(heading_rad=math.pi / 2, altitude_m=3000.0, speed=asked, speed_reference="calibrated_airspeed")
        lowest, peak, seen, dev_up, over15 = 3000.0, 3000.0, 0, False, []
        for sec in range(1, 301):
            seconds(w, 1.0)
            alt = v.state.altitude_msl_m
            lowest = min(lowest, alt)
            peak = max(peak, alt)
            if alt > 3015.0:
                over15.append(sec)
            flags = int(a.info.constraints)
            seen |= flags
            if alt > 3005.0 and (flags & int(fsim.ActivityFlag.DEVIATING)):
                dev_up = True
        s = v.state
        self.assertFalse(s.crashed)
        self.assertGreater(lowest, 2940.0)
        self.assertLess(abs(s.altitude_msl_m - 3000.0), 60.0)
        # B-24 / B-44: speed-floor recovery does not wind up vertical-speed integral into a sustained climb or DEVIATING
        self.assertLess(peak, 3035.0)
        if over15:
            self.assertLessEqual(over15[-1] - over15[0] + 1, 30)
        self.assertFalse(dev_up)
        self.assertEqual(a.info.state, fsim.ActivityState.ACTIVE)
        if s.airspeed_calibrated_ms > asked + 2.0:  # (faster than asked: on its speed floor, and said)
            self.assertTrue(a.info.constraints & fsim.ActivityFlag.LOW_ENERGY)
            self.assertIn(agra.activity_state(a.info), ("ACTIVE_PARTIALLY_CONSTRAINED", "ACTIVE_FULLY_CONSTRAINED"))
        else:
            self.assertFalse(a.info.constraints & fsim.ActivityFlag.LOW_ENERGY)
        self.assertFalse(seen & fsim.ActivityFlag.UPSET)

    def test_a_slow_turn_is_flown_within_the_bank_its_speed_leaves(self):
        w = make_world()
        v, _ = loaded_f16c(w)
        least = v.performance.min_cas_ms
        a = v.submit_hsa(heading_rad=math.pi / 2, altitude_m=3000.0, speed=1.3 * least, speed_reference="calibrated_airspeed")
        seconds(w, 150.0)
        self.assertLess(abs(v.state.airspeed_calibrated_ms - 1.3 * least), 4.0)
        # (its profile and its performance say the bank that speed leaves: 39.7 deg at 1.3 times its least)
        self.assertAlmostEqual(math.degrees(v.performance_profile("hsa_csa").max_orientation[0].roll_rad), 39.7, delta=3.0)
        self.assertAlmostEqual(math.degrees(v.performance.turn_bank_rad(1.3 * least)), 39.7, delta=0.1)
        a.update(heading_rad=math.pi / 2 + math.radians(60.0))
        bank, lowest, over = 0.0, 3000.0, 0
        for _ in range(600):
            seconds(w, 0.1)
            bank = max(bank, abs(v.state.euler_rad[0]))
            over += abs(v.state.euler_rad[0]) > math.radians(45.0)
            lowest = min(lowest, v.state.altitude_msl_m)
        # B-22: roll loop scheduled with store inertia stays within 5 deg of the bank limit (39.7 deg)
        self.assertLess(math.degrees(bank), 45.0)
        self.assertEqual(over, 0)
        self.assertGreater(lowest, 2940.0)
        self.assertLess(abs(math.degrees(v.state.euler_rad[2]) - 150.0), 3.0)
        self.assertFalse(a.info.constraints_seen & fsim.ActivityFlag.UPSET)

    def test_its_engine_out_it_says_that_it_deviates_and_is_low_on_energy(self):
        # its tanks run dry, slow: its hsa sinks from the altitude it commands, trading altitude for speed to hold the floor (B-25)
        w = make_world()
        v = w.create_vehicle("skyhawk", "jsbsim:c172", latitude_deg=40.0, longitude_deg=0.0, altitude_msl_m=2000.0, airspeed_ms=45.0, heading_deg=90.0)
        w.step()
        stall = v.performance.min_cas_ms
        asked = v.performance.least_cas_ms
        a = v.submit_hsa(heading_rad=math.pi / 2, altitude_m=2000.0, speed=asked, speed_reference="calibrated_airspeed")
        seconds(w, 60.0)
        self.assertFalse(a.info.constraints_seen & (fsim.ActivityFlag.DEVIATING | fsim.ActivityFlag.UPSET))
        for tank in range(2):
            v.set_property("propulsion/tank[%d]/contents-lbs" % tank, 0.0)
        seen, min_cas = 0, float("inf")
        for _ in range(120):
            seconds(w, 1.0)
            seen |= int(a.info.constraints)
            min_cas = min(min_cas, v.state.airspeed_calibrated_ms)
        self.assertLess(v.state.altitude_msl_m, 1950.0)
        self.assertFalse(v.state.crashed)
        self.assertGreater(min_cas, stall)
        self.assertGreaterEqual(v.state.airspeed_calibrated_ms, asked)
        self.assertTrue(seen & fsim.ActivityFlag.DEVIATING)
        self.assertTrue(seen & fsim.ActivityFlag.LOW_ENERGY)  # (asked for more speed than its command: it has no thrust to make it)
        self.assertEqual(a.info.state, fsim.ActivityState.ACTIVE)
        self.assertEqual(agra.activity_state(a.info), "ACTIVE_FULLY_CONSTRAINED")

    def test_heavy_direct_control_low_speed_hold_stays_steady(self):
        # B-20: B-52H at 221 t MTOW holds altitude steadily at low post-launch airspeed without undamped pitch-altitude swings
        w = make_world()
        v = w.create_vehicle("buff", "jsbsim:b52h", latitude_deg=37.6, longitude_deg=-122.4, altitude_msl_m=600.0, airspeed_ms=105.0, heading_deg=270.0)
        w.step()
        v.load_loadout("mk82 x20")
        for i, cap_kg in enumerate((4530.0, 29000.0, 29000.0, 18500.0, 18500.0, 14500.0, 14500.0, 14500.0)):
            try:
                v.set_property("propulsion/tank[%d]/contents-lbs" % i, 0.90 * cap_kg / 0.45359237)
            except Exception:
                break
        w.step(2)
        v.submit_hsa(heading_rad=math.radians(270.0), altitude_m=600.0, speed=105.0, speed_reference="true_airspeed")
        alts = []
        for k in range(0, 241, 2):
            if k >= 120:
                alts.append(v.state.altitude_msl_m)
            seconds(w, 2.0)
        self.assertFalse(v.state.crashed)
        self.assertLess(max(alts) - min(alts), 5.0)

    def test_uh60_esss_erfs_tanks_and_mtow_limit(self):
        # B-32: UH-60 carries 2x230 gal ERFS tanks at full internal fuel, rejects a 4th tank past 9,979 kg MTOW,
        # and carries the full 4x230 gal ferry loadout at reduced internal fuel with clean emergency jettison
        w = make_world()
        v = w.create_vehicle("hawk-aux", "jsbsim:uh60", latitude_deg=40.0, longitude_deg=0.0, altitude_msl_m=500.0, airspeed_ms=40.0, heading_deg=90.0)
        w.step()
        m0 = v.mass_kg
        v.load_loadout("auxiliary fuel")
        w.step(2)
        self.assertAlmostEqual(v.mass_kg - m0, 2.0 * (87.0645 + 696.5158), delta=2.0)
        v.load_store(1, "uh60-tank-230gal")
        with self.assertRaisesRegex(Exception, "over_max_weight|weight"):
            v.load_store(4, "uh60-tank-230gal")
        v2 = w.create_vehicle("hawk-ferry", "jsbsim:uh60", latitude_deg=40.0, longitude_deg=0.05, altitude_msl_m=1500.0, airspeed_ms=50.0,
                              heading_deg=90.0, fuel_fraction=0.30)
        w.step()
        m20 = v2.mass_kg
        v2.load_loadout("ferry")
        w.step(2)
        self.assertAlmostEqual(v2.mass_kg - m20, 4.0 * (87.0645 + 696.5158), delta=3.0)
        self.assertLessEqual(v2.mass_kg, 9980.0)
        v2.jettison(emergency=True)
        seconds(w, 1.0)
        self.assertEqual(len([x for x in w.weapons if x.store == "uh60-tank-230gal"]), 4)
        self.assertFalse(v2.state.diverged)

    def test_cargo_configurable_mass_and_staged_parachute(self):
        # B-34: cargo load mass is configurable within [empty_mass_kg, max_mass_kg], rejected outside bounds,
        # and drops under staged drogue + main parachute canopies to steady terminal descent with zero fire
        w = make_world()
        v = w.create_vehicle("herc", "jsbsim:c130j", latitude_deg=37.6, longitude_deg=-122.4, altitude_msl_m=600.0, airspeed_ms=75.0, heading_deg=90.0)
        w.step()
        clean = v.mass_kg
        for bad in (50.0, 5000.0):
            with self.assertRaises(fsim.MissionRejected):
                v.load_store(1, "463l-pallet", mass_kg=bad)
        with self.assertRaises(fsim.MissionRejected):
            v.load_store(1, "cds-a22", mass_kg=1200.0)
        v.load_store(1, "463l-pallet", mass_kg=3500.0)
        v.load_store(2, "cds-a22", mass_kg=600.0)
        w.step(2)
        self.assertAlmostEqual(v.mass_kg - clean, 4100.0, delta=2.0)
        v.jettison(emergency=True)
        released = {}
        for _ in range(int(4.0 / w.step_seconds)):
            w.step()
            for s in v.stores:
                if s.weapon and s.station not in released:
                    released[s.station] = w.vehicle(s.weapon)
            if len(released) == 2:
                break
        self.assertEqual(len(released), 2)
        p463, pcds = released[1], released[2]
        self.assertAlmostEqual(p463.mass_kg, 3500.0, delta=0.5)
        self.assertAlmostEqual(pcds.mass_kg, 600.0, delta=0.5)
        seconds(w, 2.0)
        # Drogue deployed, main not yet inflated
        self.assertGreater(p463.get_property("fsim/parachute/cds-sqft") * 0.092903, 12.0)
        self.assertLess(p463.get_property("fsim/parachute/cds-sqft") * 0.092903, 40.0)
        seconds(w, 18.0)
        sp463 = math.sqrt(sum(c * c for c in p463.state.velocity_ned_ms))
        spcds = math.sqrt(sum(c * c for c in pcds.state.velocity_ned_ms))
        self.assertGreater(sp463, 6.0)
        self.assertLess(sp463, 11.0)
        self.assertGreater(spcds, 4.0)
        self.assertLess(spcds, 8.5)
        self.assertEqual([e for e in w.engagement_events() if e.kind == "fire"], [])


if __name__ == "__main__":
    unittest.main()
