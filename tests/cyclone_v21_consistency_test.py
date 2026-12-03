import json
import unittest
from pathlib import Path

from tools.cyclone.profile import PROFILE_FILES, V21_PARAMETER_IDS, validate
from tools.cyclone.validate_v21_preflight import PARAMETER_COUNT, PRESET

ROOT = Path(__file__).resolve().parents[1]
PROFILE_DIR = ROOT / "docs/remote-mcu"


class CycloneV21ArchiveConsistencyTest(unittest.TestCase):
    """Keep the archived v21 UI/profile contract test independent of v22 source."""

    def test_archived_profile_and_preset_remain_consistent(self):
        app = json.loads((PROFILE_DIR / PROFILE_FILES["v21"][0]).read_text())
        device = json.loads((PROFILE_DIR / PROFILE_FILES["v21"][1]).read_text())
        preset = json.loads(PRESET.read_text())
        validate((app, device), "v21")
        self.assertEqual(app["id"], preset["profile"])
        self.assertEqual(preset["parameter_count"], PARAMETER_COUNT)
        self.assertEqual({row["id"] for row in app["data"]["parameters"]}, V21_PARAMETER_IDS)
        self.assertEqual(len(app["data"]["channels"]), 32)
        self.assertEqual(len(app["data"]["cards"]), 59)


if __name__ == "__main__":
    unittest.main()
