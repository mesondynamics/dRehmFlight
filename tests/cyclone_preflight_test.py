import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import tools.cyclone.validate_v21_preflight as preflight
from tools.cyclone.validate_v21_preflight import BUILD, PARAMETER_COUNT, verify


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "build/cyclone-v18-s1-direct-20261119/preflight-parameters.json"


class V21PreflightTest(unittest.TestCase):
    def synthetic_snapshot(self):
        snapshot = json.loads(SOURCE.read_text())
        snapshot["saved_revision"] = 0
        snapshot["schema"].extend([
            {"id": 118, "name": "spin_transverse_gyro_scale", "type": 1,
             "min": 0.0, "max": 1.0},
            {"id": 119, "name": "spin_feedback_lead_scale", "type": 1,
             "min": 0.0, "max": 1.0},
        ])
        snapshot["values"].extend([
            {"id": 118, "type": 1, "value": 1.0},
            {"id": 119, "type": 1, "value": 1.0},
        ])
        by_id = {row["id"]: row for row in snapshot["values"]}
        by_id[82]["value"] = 90.0
        by_id[83]["value"] = 30.0
        by_id[84]["value"] = 1.0
        by_id[87]["value"] = 1.0
        by_id[97]["value"] = 5.0
        by_id[115]["value"] = 1.0
        by_id[116]["value"] = 4.5
        by_id[117]["value"] = -0.5
        return snapshot

    def test_baseline_and_hello_pass(self):
        snapshot = self.synthetic_snapshot()
        hello = {"build_id": BUILD, "parameter_count": PARAMETER_COUNT, "channels": 32,
                 "schema_id": 1, "state_count": 59}
        result = verify(snapshot, hello, trial="A0")
        self.assertTrue(result["ok"])
        self.assertEqual(result["checked_ids"], 114)
        preset = json.loads(preflight.PRESET.read_text())
        baseline = {row["id"]: row["value"] for row in preset["baseline_values"]}
        self.assertEqual((baseline[14], baseline[75]), (0, 1))

    def test_saved_revision_is_rejected(self):
        snapshot = self.synthetic_snapshot()
        snapshot["saved_revision"] = 1
        with self.assertRaisesRegex(ValueError, "saved/persistent"):
            verify(snapshot, trial="A0")

    def test_wrong_trial_value_is_rejected(self):
        snapshot = self.synthetic_snapshot()
        snapshot["values"][-1]["value"] = 0.5
        with self.assertRaisesRegex(ValueError, "trial A0"):
            verify(snapshot, trial="A0")

    def test_non_trial_baseline_value_is_rejected(self):
        snapshot = self.synthetic_snapshot()
        values = {row["id"]: row for row in snapshot["values"]}
        values[115]["value"] = 0.5
        with self.assertRaisesRegex(ValueError, "parameter ID 115"):
            verify(snapshot, trial="A0")

    def test_duplicate_schema_id_is_rejected(self):
        snapshot = self.synthetic_snapshot()
        snapshot["schema"][-1]["id"] = snapshot["schema"][-2]["id"]
        with self.assertRaisesRegex(ValueError, "duplicate ID"):
            verify(snapshot, trial="A0")

    def test_missing_revision_is_rejected(self):
        snapshot = self.synthetic_snapshot()
        del snapshot["revision"]
        with self.assertRaisesRegex(ValueError, "missing revision"):
            verify(snapshot, trial="A0")

    def test_non_integer_schema_type_is_rejected(self):
        snapshot = self.synthetic_snapshot()
        snapshot["schema"][0]["type"] = 1.0
        with self.assertRaisesRegex(ValueError, "unsupported type"):
            verify(snapshot, trial="A0")

    def test_non_integer_value_type_is_rejected(self):
        snapshot = self.synthetic_snapshot()
        snapshot["values"][0]["type"] = 3.0
        with self.assertRaisesRegex(ValueError, "type differs"):
            verify(snapshot, trial="A0")

    def test_wrong_optional_hello_state_count_is_rejected(self):
        snapshot = self.synthetic_snapshot()
        hello = {"build_id": BUILD, "parameter_count": PARAMETER_COUNT,
                 "channels": 32, "schema_id": 1, "state_count": 58}
        with self.assertRaisesRegex(ValueError, "state_count"):
            verify(snapshot, hello=hello, trial="A0")

    def test_complete_reference_allows_only_trial_ids_to_differ(self):
        reference = self.synthetic_snapshot()
        snapshot = self.synthetic_snapshot()
        values = {row["id"]: row for row in snapshot["values"]}
        values[118]["value"] = 0.5
        self.assertTrue(verify(snapshot, trial="B1", reference=reference)["ok"])

    def test_complete_reference_rejects_unlisted_parameter_change(self):
        reference = self.synthetic_snapshot()
        snapshot = self.synthetic_snapshot()
        values = {row["id"]: row for row in snapshot["values"]}
        values[3]["value"] = 0.1
        with self.assertRaisesRegex(ValueError, "reference parameter ID 3"):
            verify(snapshot, trial="A0", reference=reference)

    def test_firmware_hex_hash_is_checked_when_requested(self):
        snapshot = self.synthetic_snapshot()
        payload = b"validated firmware"
        expected = hashlib.sha256(payload).hexdigest()
        with tempfile.NamedTemporaryFile() as firmware:
            firmware.write(payload)
            firmware.flush()
            with patch.object(preflight, "HEX_SHA256", expected):
                result = verify(snapshot, trial="A0", hex_path=Path(firmware.name))
                self.assertEqual(result["firmware_sha256"], expected)
                firmware.seek(0)
                firmware.truncate()
                firmware.write(b"stale firmware")
                firmware.flush()
                with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
                    verify(snapshot, trial="A0", hex_path=Path(firmware.name))


if __name__ == "__main__":
    unittest.main()
