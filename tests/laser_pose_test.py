import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'tools' / 'cyclone'))
from laser_pose import PREFIX, PREFIX_V2, WIRE, WIRE_V2, decode, summarize


def event(pulse, edge, rx, yaw, flags, confidence=.4):
    pose = (0, 0, 1, 1, 0, 0, 0, yaw, 1, 0, confidence, 10, 1)
    return PREFIX + WIRE.pack(pulse, edge % (1 << 32), rx % (1 << 32), 980, 0, 20, 0, flags, *pose).hex()


def telemetry(heading):
    values = [0.] * 32
    values[6] = heading
    return values


class LaserPoseTest(unittest.TestCase):
    def test_circular_bracket_and_quality(self):
        session = {'rows': {7: (95000, telemetry(178)), 8: (105000, telemetry(-180)),
                            40: (295000, telemetry(178)), 41: (305000, telemetry(-180))},
                   'laser_pose_logs': [
                       (110000, event(1, 100000, 90000, 178, 12)),
                       (124000, event(1, 100000, 110000, -178, 15)),
                       (310000, event(2, 300000, 290000, 157, 12)),
                       (324000, event(2, 300000, 310000, 161, 15)),
                   ]}
        result = summarize(session, min_confidence=.1, max_age_us=120000)
        self.assertEqual(result['usable_brackets'], 2)
        self.assertEqual(result['pulses'][0]['tag_yaw_at_uart_edge_deg'], -180)
        self.assertEqual(result['heading_drift_deg'], 21)
        self.assertEqual(summarize(session, min_confidence=.5, max_age_us=120000)['usable_brackets'], 0)

    def test_wrap_and_missing_after(self):
        edge = (1 << 32) - 100
        result = decode(event(19, edge, edge + 1000, -90, 15), edge + 2500)
        self.assertEqual(result['pulse_us'], edge)
        self.assertEqual(result['pose']['rx_minus_pulse_us'], 1000)
        self.assertIsNone(decode(event(19, edge, 0, 0, 1), edge + 2500)['pose'])

    def test_v2_reports_ground_referenced_direction_and_applied_correction(self):
        def v2(pulse, edge, side, yaw, correction, count):
            half = math.radians(yaw - 90) / 2
            pose = (0, 0, 1, math.cos(half), 0, 0, math.sin(half), 0, 1, 0, .085, 10, 1)
            rx = edge + side * 10000
            flags = 12 if side < 0 else 15
            return PREFIX_V2 + WIRE_V2.pack(pulse, edge, rx, 980, 0, 20, 0, flags,
                                            *pose, correction, 1.375, count).hex()

        logs = [(120000, v2(1, 100000, -1, 179, 5.5, 1)),
                (130000, v2(1, 100000, +1, -179, 5.5, 1)),
                (4120000, v2(2, 4100000, -1, -178, 11, 2)),
                (4130000, v2(2, 4100000, +1, -176, 11, 2))]
        result = summarize({'rows': {}, 'laser_pose_logs': logs},
                           min_confidence=.075, max_age_us=120000)
        self.assertAlmostEqual(result['tag_raw_yaw_change_deg'], 3, places=4)
        first, second = result['pulses']
        self.assertEqual(first['phase_correction_deg'], 5.5)
        self.assertEqual(first['phase_correction_rate_dps'], 1.375)
        self.assertEqual(second['vision_updates'], 2)
