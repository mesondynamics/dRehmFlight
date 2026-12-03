import copy
import json
import unittest

import tools.cyclone.validate_v26_preflight as preflight
from tools.cyclone.validate_v26_preflight import BUILD, PARAMETER_COUNT, V26_PARAMETER_IDS


class V26PreflightTest(unittest.TestCase):
    def synthetic_snapshot(self):
        preset = json.loads(preflight.PRESET.read_text())
        baseline = {row["id"]: row for row in preset["baseline_values"]}
        bool_ids = {key for key, row in baseline.items() if row["type"] == 3}
        schema = []
        values = []
        for key in sorted(V26_PARAMETER_IDS):
            parameter_type = 3 if key in bool_ids else 1
            default = baseline[key]["value"] if key in baseline else 0.0
            if parameter_type == 3:
                minimum, maximum = 0.0, 1.0
            else:
                minimum, maximum = -10000.0, 10000.0
            schema.append({"id": key, "name": f"p{key}", "type": parameter_type,
                           "min": minimum, "max": maximum})
            values.append({"id": key, "type": parameter_type, "value": default})
        return {"ok": True, "revision": 4, "saved_revision": 0,
                "schema": schema, "values": values}

    def hello(self):
        return {"build_id": BUILD, "parameter_count": PARAMETER_COUNT,
                "channels": 32, "schema_id": 1, "state_count": 59}

    def test_baseline_and_local_contract_pass(self):
        result = preflight.verify(self.synthetic_snapshot(), self.hello(), check_source=True)
        self.assertTrue(result["ok"])
        self.assertEqual(result["checked_ids"], 126)
        self.assertEqual(result["source_contract"]["serial"],
                         {"port": "Serial4", "rx_pin": 16, "tx_pin": 17,
                          "baud": 460800, "format": "8N1"})
        self.assertEqual(result["source_contract"]["mode_switch"]["crsf_channel"], 7)
        self.assertEqual(result["source_contract"]["mode_switch"]["middle"],
                         "self-stabilize/manual (same as down)")
        self.assertEqual(result["source_contract"]["stick_target"]["xy_mps"], .20)

    def test_enable_trial_requires_only_id_120_to_change(self):
        snapshot = self.synthetic_snapshot()
        values = {row["id"]: row for row in snapshot["values"]}
        values[120]["value"] = 1.0
        result = preflight.verify(snapshot, self.hello(), vision_enabled=True, check_source=False)
        self.assertTrue(result["ok"])
        self.assertTrue(result["vision_enabled_check"])

    def test_wrong_enable_value_is_rejected(self):
        snapshot = self.synthetic_snapshot()
        {row["id"]: row for row in snapshot["values"]}[120]["value"] = 0.5
        with self.assertRaisesRegex(ValueError, "vision_enable|parameter ID 120"):
            preflight.verify(snapshot, check_source=False)

    def test_incomplete_readback_is_rejected(self):
        snapshot = self.synthetic_snapshot()
        snapshot["values"].pop()
        with self.assertRaisesRegex(ValueError, "126"):
            preflight.verify(snapshot, check_source=False)

    def test_hello_identity_is_fail_closed(self):
        snapshot = self.synthetic_snapshot()
        hello = self.hello()
        hello["parameter_count"] = 114
        with self.assertRaisesRegex(ValueError, "parameter_count"):
            preflight.verify(snapshot, hello, check_source=False)

    def test_reference_allows_only_enable_trial_change(self):
        reference = self.synthetic_snapshot()
        snapshot = copy.deepcopy(reference)
        {row["id"]: row for row in snapshot["values"]}[120]["value"] = 1.0
        self.assertTrue(preflight.verify(snapshot, self.hello(), vision_enabled=True,
                                         reference=reference, check_source=False)["ok"])


if __name__ == "__main__":
    unittest.main()
