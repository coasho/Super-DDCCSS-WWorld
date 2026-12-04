"""Mission Systems through Python (ADR-30, docs/sdk/mission-systems.md): the payloads an F-16C carries from its fit,
their capabilities discovered honestly, a payload powered, tested and failed, and its grants through the control calls."""
import unittest

import fsim


def make_world():
    return fsim.World("py-mission-systems", publish=False, workers=1, pin_workers=False, seed=3, terrain=False)


def viper(w, name="viper"):
    return w.create_vehicle(name, "jsbsim:f16c", latitude_deg=40.0, longitude_deg=0.0, altitude_msl_m=3000.0, airspeed_ms=160.0,
                            heading_deg=90.0)


class MissionSystemsTest(unittest.TestCase):
    def test_payloads_and_discovery(self):
        w = make_world()
        v = viper(w)
        names = [p.name for p in v.payloads]
        self.assertEqual(names, ["radar", "rwr", "cmds", "gun", "stations", "ews"])
        self.assertEqual(v.payload("ews").designation, "AN/ALQ-213")
        radar = v.payload("radar")
        self.assertEqual(radar.designation, "AN/APG-68(V)9")
        self.assertEqual(radar.family, "air_radar")
        self.assertEqual(radar.state, fsim.PayloadState.OFF)
        self.assertTrue(radar.source)
        self.assertEqual(v.payload("stations").count, 9)
        caps = {c.id: c for c in v.mission_capabilities}
        self.assertEqual(caps["fsim.ms.status:radar"].support, "supported")
        self.assertEqual(caps["fsim.ms.amti:radar"].support, "supported")  # (its card describes the radar: MS-4)
        self.assertEqual(caps["fsim.ms.esm:rwr"].support, "supported")  # (its warning receiver: MS-9a)
        self.assertEqual(caps["fsim.ms.ea:cmds"].support, "supported")  # (countermeasures EA/CMDS: SIM-M06)
        availability, reason, _ = v.mission_capability_status("fsim.ms.amti:radar")
        self.assertEqual(availability, fsim.Availability.TEMPORARILY_UNAVAILABLE)
        self.assertEqual(reason, "payload_off")
        availability, reason, _ = v.mission_capability_status("fsim.ms.ea:cmds")
        self.assertEqual(availability, fsim.Availability.TEMPORARILY_UNAVAILABLE)
        self.assertEqual(reason, "payload_off")
        self.assertEqual(v.mission_capability_status("fsim.ms.sar:radar")[1], "not_supported")

    def test_state_bit_and_failure(self):
        w = make_world()
        v = viper(w)
        a = v.set_payload_state("radar", "operate", command_id=42)
        info = v.mission_activity(a)
        self.assertEqual(info.command_id, 42)
        self.assertEqual(v.payload("radar").state, fsim.PayloadState.OPERATE)  # (its card gives no warm-up yet: at once)
        self.assertEqual(info.state, fsim.ActivityState.COMPLETED)
        with self.assertRaises(fsim.MissionRejected) as again:
            v.set_payload_state("radar", fsim.PayloadState.OPERATE)
        self.assertEqual(again.exception.reason, "already_in_state")
        b = v.payload_bit("radar")
        self.assertEqual(v.mission_activity(b).reason, "goal_reached")
        v.fail_payload("radar")
        self.assertEqual(v.payload("radar").state, fsim.PayloadState.FAILED)
        with self.assertRaises(fsim.MissionRejected) as failed:
            v.set_payload_state("radar", "standby")
        self.assertEqual(failed.exception.reason, "payload_failed")
        v.fail_payload("radar", failed=False)
        self.assertEqual(v.payload("radar").state, fsim.PayloadState.OFF)
        self.assertGreaterEqual(len(v.mission_activities), 2)
        with self.assertRaises(fsim.MissionRejected) as unknown:
            v.set_payload_state("nose", "standby")
        self.assertEqual(unknown.exception.reason, "unknown_payload")

    def test_grants(self):
        w = make_world()
        v = viper(w)
        v.set_control_mode("granted")
        with self.assertRaises(fsim.MissionRejected) as refused:
            v.set_payload_state("rwr", "operate")
        self.assertEqual(refused.exception.reason, "not_granted")
        v.request_control("fsim.ms.status:rwr", controller=5)
        v.set_payload_state("rwr", "operate", controller=5)
        self.assertEqual(v.payload("rwr").state, fsim.PayloadState.OPERATE)
        # (a capability the platform lacks: the authority calls say why, as for a flight capability the vehicle lacks)
        with self.assertRaises(fsim.Error) as later:
            v.request_control("fsim.ms.sar:radar", controller=5)
        self.assertIn("not_supported", str(later.exception))

    def test_drfm_deception_and_agent_isolation(self):
        w = fsim.World("py-drfm-test", publish=False, workers=1, pin_workers=False, seed=77, terrain=False)
        viper_v = w.create_vehicle("viper-1", "jsbsim:f16c", latitude_deg=37.64, longitude_deg=-122.40,
                                   altitude_msl_m=6000.0, heading_deg=90.0, airspeed_ms=220.0)
        growler_v = w.create_vehicle("growler-red", "jsbsim:ea18g", latitude_deg=37.64, longitude_deg=-122.12,
                                     altitude_msl_m=6000.0, heading_deg=270.0, airspeed_ms=220.0)
        jammer = next(p.index for p in growler_v.payloads if p.family == "electronic_attack")
        radar = next(p.index for p in viper_v.payloads if p.family == "air_radar")

        self.assertEqual(int(fsim.EaDeceptionMode.NOISE), 0)
        self.assertEqual(int(fsim.EaDeceptionMode.RGPO), 1)
        self.assertEqual(int(fsim.EaDeceptionMode.VGPO), 2)
        self.assertEqual(int(fsim.EaDeceptionMode.RGPO_VGPO), 3)
        self.assertEqual(int(fsim.EaDeceptionMode.FALSE_TARGETS), 4)

        growler_agent = w.create_agent(growler_v, "growler-agent")
        viper_agent = w.create_agent(viper_v, "viper-agent")

        # Agent permission isolation: viper_agent's native handle cannot drive growler's jammer
        with self.assertRaises(fsim.Error) as ctx:
            fsim.Vehicle(viper_agent._world, growler_v.id).jam_deception(jammer, fsim.EaDeceptionMode.FALSE_TARGETS)
        self.assertIn("not", str(ctx.exception).lower())
        # Invalid mode must be rejected cleanly
        with self.assertRaises((fsim.Error, ValueError)):
            growler_v.jam_deception(jammer, 99)

        growler_v.set_payload_state(jammer, fsim.PayloadState.OPERATE)
        viper_v.set_payload_state(radar, fsim.PayloadState.OPERATE)
        w.step(200)

        act = growler_agent.jam_deception(
            jammer,
            fsim.EaDeceptionMode.FALSE_TARGETS,
            false_target_count=4,
            frequency_hz=9.86e9,
            bandwidth_hz=40.0e6,
            range_offset_m=1800.0,
        )
        self.assertGreater(act, 0)

        viper_v.amti_search(radar, mode=fsim.AmtiMode.TRACK_WHILE_SCAN, range_scale_m=60000.0, azimuth_half_width_rad=0.5)
        w.step(90)

        agent_tracks = viper_agent.amti_tracks(radar)
        self.assertGreaterEqual(len(agent_tracks), 2)  # real EA-18G + DRFM false targets
        for t in agent_tracks:
            self.assertEqual(t.truth, 0)

        # Also verify Vehicle.jam_deception directly with RGPO_VGPO mode
        act2 = growler_v.jam_deception(
            jammer,
            fsim.EaDeceptionMode.RGPO_VGPO,
            frequency_hz=9.86e9,
            bandwidth_hz=40.0e6,
            range_pull_rate_ms=200.0,
            velocity_pull_rate_ms2=40.0,
        )
        self.assertGreater(act2, 0)
        w.close()


if __name__ == "__main__":
    unittest.main()
