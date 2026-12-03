"""Guard build-specific waveform and Web profile assignments across v12–v19."""
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "cyclone"))
from inspect_recording import (HOVER_SLOPE_BUILD, OPENMV_HOVER_BUILD, OPENMV_YAW_BUILD, OPENMV_YAW_MONITOR_BUILD,
                               SG_VISION_LOCK_BUILD, STICK_TARGET_BUILD, OPENMV_HOVER_CHANNELS,
                               LASER_30RPM_BUILD, SPIN_DAMPING_BUILD, GYRO_PHASE_BUILD, LASER_PHASE_BUILD, LASER_POSE_BUILD, NO_TRACKING_ABORT_BUILD, SPIN_DIAGNOSTICS_BUILD,
                               TRANSVERSE_AB_BUILD, TRANSVERSE_LEAD_AB_BUILD,
                               TRANSVERSE_LEAD_CHANNELS, XY_TRIM_BUILDS, read_recording, summarize)
from profile import PROFILE_DIR, PROFILE_FILES, load_profiles, validate


V12 = "drehm-cyclone-rotor-v12-dshot-resolution-20261119"


def sample_boot(build):
    hello = json.dumps({"build_id": build}).encode()
    values = [0.] * 32
    values[3] = 123.
    values[11:15] = [1.125, 700.5, .25, -.25]
    values[22] = .875
    values[26:28] = [1200., 1800.]
    sample = struct.pack("<IIHBB32f", 1, 4, 10000, 1, 32, *values)
    log = bytearray(b"RMPLOG1\n")
    for seq, (kind, payload) in enumerate(((1, hello), (16, sample))):
        frame = struct.pack("<4sBBHHHIIQ", b"RMP1", 1, kind, 0, len(payload), 0, 10, seq, 50000)
        frame += payload
        frame += struct.pack("<I", zlib.crc32(frame))
        log.extend(struct.pack("<QI", 80000, len(frame)) + frame)
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "synthetic.rmplog"
        path.write_bytes(log)
        sessions, _, _ = read_recording(path)
    return sessions[10]


class CycloneRecordingLayoutTest(unittest.TestCase):
    def test_spin_diagnostics_do_not_mix_hover_and_spin_units(self):
        for build, version in ((SPIN_DIAGNOSTICS_BUILD, "v27"), (NO_TRACKING_ABORT_BUILD, "v28"),
                               (LASER_POSE_BUILD, "v29"), (LASER_PHASE_BUILD, "v30"),
                               (LASER_30RPM_BUILD, "v31"), (SPIN_DAMPING_BUILD, "v32"),
                               (GYRO_PHASE_BUILD, "v33")):
            with self.subTest(build=build):
                session = sample_boot(build)
                seq, (time_us, normal) = next(iter(session["rows"].items()))
                spin = list(normal)
                spin[2] = 2
                spin[11:15] = [.07, .06, .25, 1.]
                spin[28:32] = [1., .6875, 6., 8.]
                session["rows"][seq + 1] = (time_us + 10000, spin)
                stats = summarize(session, 0, 1)["channels"]
                self.assertAlmostEqual(stats["requested_torque_Nm"]["mean"], .07)
                self.assertAlmostEqual(stats["world_up_specific_force_filtered_g"]["mean"], 1.125)
                self.assertEqual(stats["abort_bits"]["counts"], {"8": 1})
                self.assertEqual(stats["effective_attitude_scale"]["min"], .6875)
                validate(load_profiles(version), version)

    def test_channel_names_follow_the_firmware(self):
        force_layout = ["world_up_specific_force_filtered_g", "mean_wire_dshot_filtered_code",
                        "sensor_acc_x_g", "sensor_acc_y_g"]
        builds = [(V12, ["requested_torque_Nm", "predicted_torque_Nm",
                         "feedforward_torque_Nm", "integral_rad_s2"]),
                  (HOVER_SLOPE_BUILD, force_layout),
                  (OPENMV_HOVER_BUILD, force_layout), (OPENMV_YAW_BUILD, force_layout),
                  (OPENMV_YAW_MONITOR_BUILD, force_layout), (SG_VISION_LOCK_BUILD, force_layout),
                  (STICK_TARGET_BUILD, force_layout)]
        builds.extend((build, force_layout) for build in XY_TRIM_BUILDS)
        for build, expected in builds:
            with self.subTest(build=build):
                channels = summarize(sample_boot(build), 0, 1, build)["channels"]
                self.assertEqual(list(channels)[11:15], expected)
                self.assertEqual([channels[name]["mean"] for name in expected], [1.125, 700.5, .25, -.25])
                self.assertEqual(channels["phase_deg"]["first"], 123.)
                self.assertEqual(channels["sensor_acc_z_g"]["mean"], .875)
                if build == TRANSVERSE_LEAD_AB_BUILD:
                    slots = ["normal_or_spin_nominal_transverse_x",
                             "normal_or_spin_nominal_transverse_y"]
                elif build in XY_TRIM_BUILDS:
                    slots = ["ch7_x_trim_input_us", "ch8_y_trim_input_us"]
                else:
                    slots = ["roll_torque_Nm", "pitch_torque_Nm"]
                self.assertEqual(list(channels)[26:28], slots)
                self.assertEqual([channels[name]["mean"] for name in slots], [1200., 1800.])

                if build in (OPENMV_HOVER_BUILD, OPENMV_YAW_BUILD, OPENMV_YAW_MONITOR_BUILD, SG_VISION_LOCK_BUILD, STICK_TARGET_BUILD):
                    self.assertEqual(list(channels)[28:31], list(OPENMV_HOVER_CHANNELS[28:31]))
                    if build in (OPENMV_YAW_MONITOR_BUILD, SG_VISION_LOCK_BUILD, STICK_TARGET_BUILD):
                        self.assertEqual(list(channels)[31], "openmv_image_yaw_deg")
                    else:
                        self.assertEqual(list(channels)[31], "openmv_confidence")

    def test_openmv_channels_are_named_as_raw_pose_values(self):
        for build in (OPENMV_HOVER_BUILD, OPENMV_YAW_BUILD, OPENMV_YAW_MONITOR_BUILD, SG_VISION_LOCK_BUILD, STICK_TARGET_BUILD):
            channels = summarize(sample_boot(build), 0, 1, build)["channels"]
            self.assertEqual(list(channels)[28:31], list(OPENMV_HOVER_CHANNELS[28:31]))
            self.assertEqual([channels[name]["mean"] for name in OPENMV_HOVER_CHANNELS[28:31]],
                             [0., 0., 0.])
            if build in (OPENMV_YAW_MONITOR_BUILD, SG_VISION_LOCK_BUILD, STICK_TARGET_BUILD):
                self.assertEqual(channels["openmv_image_yaw_deg"]["counts"], {"0": 1})
            else:
                self.assertEqual(channels[OPENMV_HOVER_CHANNELS[31]]["counts"], {"0": 1})

    def test_v21_spin_slots_are_named_as_mode_dependent_transverse_demand(self):
        channels = summarize(sample_boot(TRANSVERSE_LEAD_AB_BUILD), 0, 1, TRANSVERSE_LEAD_AB_BUILD)["channels"]
        self.assertEqual(list(channels)[26:28], list(TRANSVERSE_LEAD_CHANNELS[26:28]))
        self.assertIn("nominal_transverse", list(channels)[26])
        self.assertIn("nominal_transverse", list(channels)[27])

    def test_v21_profile_marks_mixed_transverse_units_and_preserves_precision(self):
        profile = json.loads((PROFILE_DIR / PROFILE_FILES['v21'][0]).read_text())
        channels = {c['id']: c for c in profile['data']['channels']}
        for channel in (26, 27):
            self.assertEqual(channels[channel]['unit'], 'µs / N·m')
            self.assertEqual(channels[channel]['precision'], 3)

    def test_trim_states_match_the_selected_web_profile(self):
        profile_dir = Path(__file__).resolve().parents[1] / "docs/remote-mcu"
        for filename, units in (("cyclone-v13-hover-slope-flight.json", ["°", "N·m"]),
                                ("cyclone-v14-xy-trim-flight.json", ["°", "°"]),
                                ("cyclone-v15-xy-trim-5deg-flight.json", ["°", "°"])):
            app = json.loads((profile_dir / filename).read_text())
            cards = {c["id"]: c for c in app["data"]["cards"]}
            self.assertEqual([cards[k]["unit"] for k in (43, 44)], units)
            if app["id"].endswith(("v14", "v15")):
                self.assertIn("CH7", cards[43]["name"])
                self.assertIn("CH8", cards[44]["name"])

    def test_mismatched_recording_metadata_rejected(self):
        with self.assertRaisesRegex(ValueError, "firmware differs"):
            summarize(sample_boot(V12), 0, 1, HOVER_SLOPE_BUILD)

    def test_hover_and_spin_entry_builds_reuse_the_five_degree_profile(self):
        profiles = [json.loads((PROFILE_DIR / name).read_text()) for name in PROFILE_FILES['v15']]
        for version in ('v16', 'v17'):
            with self.subTest(version=version):
                self.assertEqual(PROFILE_FILES[version], PROFILE_FILES['v15'])
                validate(profiles, version)

    def test_v21_transverse_ab_preset_is_explicit_and_safe(self):
        preset = json.loads((PROFILE_DIR / 'cyclone-v21-transverse-lead-ab-parameters.json').read_text())
        self.assertEqual(preset['expected_build'], TRANSVERSE_LEAD_AB_BUILD)
        self.assertEqual(preset['parameter_count'], 114)
        baseline = {row['id']: row['value'] for row in preset['baseline_values']}
        self.assertEqual((baseline[118], baseline[119]), (1, 1))
        self.assertEqual([trial['id'] for trial in preset['trials']], ['A0', 'B1', 'B2', 'C1', 'C2', 'D0'])
        for trial in preset['trials']:
            self.assertIn(str(trial['values']['118']), {'0.0', '0.5', '1.0'})
            self.assertIn(str(trial['values']['119']), {'0.0', '0.5', '1.0'})
            self.assertGreaterEqual(trial['values']['82'], 90)
            self.assertLessEqual(trial['values']['82'], 360)

    def test_direct_s1_profile_distinguishes_selector_status_from_flight_mode(self):
        for version in ('v18', 'v19', 'v20', 'v21'):
            with self.subTest(version=version):
                profiles = [json.loads((PROFILE_DIR / name).read_text())
                            for name in PROFILE_FILES[version]]
                if version in ('v20', 'v21'):
                    self.assertNotEqual(PROFILE_FILES[version], PROFILE_FILES['v18'])
                else:
                    self.assertEqual(PROFILE_FILES[version], PROFILE_FILES['v18'])
                validate(profiles, version)
        old_app = json.loads((PROFILE_DIR / PROFILE_FILES['v17'][0]).read_text())
        cards = {c['id']: c['name'] for c in profiles[0]['data']['cards']}
        old_cards = {c['id']: c['name'] for c in old_app['data']['cards']}
        self.assertIn('3普通可直切', cards[59])
        v21 = json.loads((PROFILE_DIR / PROFILE_FILES['v21'][0]).read_text())
        self.assertEqual(len(v21['data']['parameters']), 114)
        self.assertEqual(v21['data']['parameters'][-1]['id'], 119)
        self.assertIn('反馈相位', v21['data']['parameters'][-1]['name'])
        self.assertIn('3归并', cards[11])
        self.assertIn('3就绪', old_cards[59])


if __name__ == "__main__":
    unittest.main()
