import json
import re
import unittest
from pathlib import Path

from tools.cyclone.profile import PROFILE_FILES, V26_PARAMETER_IDS, validate

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "Versions/dRehmFlight_Teensy_BETA_1.3"
TELEMETRY = FIRMWARE / "RemoteMcuTelemetry.h"
PARAMETERS = FIRMWARE / "FlightParameters.h"
PROFILE_DIR = ROOT / "docs/remote-mcu"
BUILD = "drehm-cyclone-rotor-v26-stick-target-20261203"


class CycloneV26OpenMVConsistencyTest(unittest.TestCase):
    def test_firmware_identity_and_openmv_contract(self):
        telemetry = TELEMETRY.read_text()
        parameters = PARAMETERS.read_text()
        self.assertIn('buildId = "drehm-cyclone-rotor-v33-gyro-phase-20261203"', telemetry)
        self.assertRegex(telemetry, r"channelCount = 32")
        self.assertRegex(telemetry, r"stateCount = 59")
        self.assertIn("static constexpr unsigned count=128;", parameters)
        for line in (
            'add(120,"vision_hover_enable",RMP_PARAM_BOOL,0,1,0);',
            'add(123,"vision_max_age_ms",RMP_PARAM_F32,40,500,120);',
            'add(131,"vision_command_slew_1_s",RMP_PARAM_F32,.01,10,1.5f);',
            'c.vision.enabled=v[114];',
            'c.vision.maxAgeSeconds=number(v,117)/1000.0f;',
            'add(129,"vision_max_tilt_deg",RMP_PARAM_F32,1,45,45);',
            '{82,RMP_PARAM_F32,90}',
            '{83,RMP_PARAM_F32,10}',
            '{97,RMP_PARAM_F32,10}',
            '{108,RMP_PARAM_F32,12}',
            '{110,RMP_PARAM_F32,.90f}',
            '{120,RMP_PARAM_BOOL,1}',
        ):
            self.assertIn(line, parameters)

    def test_v26_profile_and_preset_are_cross_consistent(self):
        app = json.loads((PROFILE_DIR / PROFILE_FILES["v26"][0]).read_text())
        device = json.loads((PROFILE_DIR / PROFILE_FILES["v26"][1]).read_text())
        preset = json.loads((PROFILE_DIR / "cyclone-v26-stick-target-parameters.json").read_text())
        validate((app, device), "v26")
        self.assertEqual(app["id"], preset["profile"])
        self.assertEqual(preset["expected_build"], BUILD)
        self.assertEqual(preset["parameter_count"], 126)
        self.assertEqual({row["id"] for row in app["data"]["parameters"]}, V26_PARAMETER_IDS)
        self.assertEqual(len(app["data"]["channels"]), 32)
        channels = {row["id"]: row for row in app["data"]["channels"]}
        self.assertEqual([channels[i]["unit"] for i in (28, 29, 30)], ["m", "m", "m"])
        self.assertEqual(channels[31]["unit"], "°")
        self.assertTrue(any(set((28, 29, 30, 31)).issubset(set(w["channels"]))
                            for w in app["data"]["wave_windows"]))
        cards = {row["id"]: row for row in app["data"]["cards"]}
        self.assertIn("SG", cards[43]["name"])
        self.assertIn("中自稳", cards[43]["name"])
        self.assertIn("捕获高度", cards[44]["name"])
        self.assertIn("目标 X", cards[54]["name"])
        self.assertIn("目标 Y", cards[55]["name"])


if __name__ == "__main__":
    unittest.main()
