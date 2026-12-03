import json
import struct
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "cyclone"))
import numpy as np

from inspect_recording import TRANSVERSE_LEAD_AB_BUILD
from spin_transverse_work import analyze, cyclic_motor_lead


ROOT = Path(__file__).resolve().parents[1]
PARAMETERS = ROOT / "build/cyclone-v18-s1-direct-20261119/preflight-parameters.json"


def frame(kind, payload, sequence, timestamp):
    header = struct.pack("<4sBBHHHIIQ", b"RMP1", 1, kind, 0, len(payload), 0, 10, sequence, timestamp)
    body = header + payload
    return body + struct.pack("<I", zlib.crc32(body))


def synthetic_recording():
    frames = [frame(1, json.dumps({"build_id": TRANSVERSE_LEAD_AB_BUILD}).encode(), 1, 0)]
    sequence = 0
    for index in range(131):
        values = np.zeros(32, dtype=float)
        values[1] = 1504.0
        values[2] = 1.0 if 65 <= index < 130 else 0.0
        values[9] = 90.0 if values[2] else 0.0
        values[17] = 90.0 if values[2] else 0.0
        values[20] = 25.0 * np.sin(index / 5.0) if values[2] else 0.0
        values[21] = 25.0 * np.cos(index / 7.0) if values[2] else 0.0
        values[23:26] = 1000.0
        values[26] = 0.01 * np.sin(index / 4.0) if values[2] else 1500.0
        values[27] = 0.02 * np.cos(index / 6.0) if values[2] else 1500.0
        payload = struct.pack("<IIHBB32f", 1, sequence, 10000, 1, 32, *values)
        frames.append(frame(16, payload, sequence + 2, 10000 + index * 10000))
        sequence += 1
    content = bytearray(b"RMPLOG1\n")
    for index, item in enumerate(frames):
        content.extend(struct.pack("<QI", 80000 + index * 10000, len(item)))
        content.extend(item)
    return bytes(content)


def v21_parameters():
    snapshot = json.loads(PARAMETERS.read_text())
    snapshot["values"].extend([
        {"id": 118, "type": 1, "value": 1.0},
        {"id": 119, "type": 1, "value": 1.0},
    ])
    return snapshot


class SpinTransverseWorkTest(unittest.TestCase):
    def test_cyclic_lead_matches_firmware_rotation(self):
        torque = np.array([[1.0, 2.0], [-1.0, 0.5]])
        result = cyclic_motor_lead(torque, np.array([10.0, -10.0]), 0.04, 0.5)
        expected = np.array([[1.4, 1.8], [-1.1, 0.3]])
        np.testing.assert_allclose(result, expected, rtol=0, atol=1e-12)

    def test_cyclic_lead_clamps_and_zero_scale_is_identity(self):
        torque = np.array([[2.0, -3.0]])
        np.testing.assert_allclose(
            cyclic_motor_lead(torque, np.array([100.0]), 0.04, 0.5),
            np.array([[-1.0, -5.0]]), rtol=0, atol=1e-12)
        np.testing.assert_allclose(
            cyclic_motor_lead(torque, np.array([100.0]), 0.04, 0.0),
            torque, rtol=0, atol=1e-12)

    def test_v21_analysis_uses_recorded_feedback_path_and_parameter_119(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            recording = root / "synthetic.rmplog"
            recording.write_bytes(synthetic_recording())
            first = v21_parameters()
            first_file = root / "parameters-1.json"
            first_file.write_text(json.dumps(first))
            result_one = analyze(recording, first_file)
            self.assertTrue(result_one["feedback_nominal_channel_available"])
            prediction_one = result_one["spins"][0]["predictions"]["right_40.0ms"]

            second = v21_parameters()
            for row in second["values"]:
                if row["id"] == 119:
                    row["value"] = 0.0
            second_file = root / "parameters-0.json"
            second_file.write_text(json.dumps(second))
            result_zero = analyze(recording, second_file)
            prediction_zero = result_zero["spins"][0]["predictions"]["right_40.0ms"]

            self.assertIn("feedback_plus_lead_mW", prediction_one)
            self.assertIn("combined_transverse_mW", prediction_one)
            self.assertNotEqual(prediction_one["feedback_plus_lead_mW"],
                                prediction_zero["feedback_plus_lead_mW"])


if __name__ == "__main__":
    unittest.main()
