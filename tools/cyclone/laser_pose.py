#!/usr/bin/env python3
"""Pair each laser pulse with its OpenMV UART observations in a Cyclone recording."""
import argparse
from bisect import bisect_left
import json
import math
from pathlib import Path
import struct

from inspect_recording import LASER_POSE_BUILDS, LASER_POSE_PREFIXES, read_recording


PREFIX, PREFIX_V2 = LASER_POSE_PREFIXES
WIRE = struct.Struct("<IIIIIHBB13f")
WIRE_V2 = struct.Struct("<IIIIIHBB15fI")
FIELDS = ("x_m", "y_m", "z_m", "qw", "qx", "qy", "qz", "image_yaw_deg", "tilt_deg",
          "tilt_direction_deg", "confidence", "fps", "height_m")


def signed_us(a, b):
    return ((a - b + (1 << 31)) % (1 << 32)) - (1 << 31)


def wrap(angle):
    return (angle + 180) % 360 - 180


def decode(message, dispatch_us):
    if message.startswith(PREFIX_V2):
        prefix, wire = PREFIX_V2, WIRE_V2
    elif message.startswith(PREFIX):
        prefix, wire = PREFIX, WIRE
    else:
        raise ValueError("Unsupported laser pose log prefix")
    payload = bytes.fromhex(message.removeprefix(prefix))
    pulse, edge, rx, board, overwritten, sequence, tag, flags, *values = wire.unpack(payload)
    if flags & ~0x1f or (flags & 8 and not flags & 4) or not all(map(math.isfinite, values)):
        raise ValueError("Malformed laser pose event")
    after = bool(flags & 1)
    accepted = bool(flags & 8)
    offset = signed_us(rx, edge) if accepted else None
    if accepted and ((after and not 0 < offset <= 200_000) or (not after and offset > 0)):
        raise ValueError("Laser pulse and OpenMV receipt are out of order")
    correction = (dict(zip(("phase_correction_deg", "phase_correction_rate_dps", "vision_updates"),
                           values[len(FIELDS):])) if wire is WIRE_V2 else {})
    return {"pulse": pulse, "pulse_us": dispatch_us + signed_us(edge, dispatch_us),
            **correction,
            "after": after, "latest_valid": bool(flags & 2), "overwritten": overwritten,
            "pose": ({"rx_minus_pulse_us": offset, "board_time_ms": board, "sequence": sequence,
                      "tag_id": tag, "filtered": bool(flags & 16),
                      **dict(zip(FIELDS, values))} if accepted else None)}


def heading_at(rows, times, edge):
    index = bisect_left(times, edge)
    if index < len(rows) and times[index] == edge:
        return rows[index][2][6]
    if 0 < index < len(rows):
        first_seq, first_t, first = rows[index - 1]
        last_seq, last_t, last = rows[index]
        # An edge may occur between the last normal frame and the first spin frame.
        if last_seq == first_seq + 1 and 0 < last_t - first_t <= 20_000:
            fraction = (edge - first_t) / (last_t - first_t)
            return wrap(first[6] + fraction * wrap(last[6] - first[6]))
    return None


def yaw_from_quaternion(pose):
    w, x, y, z = (pose[key] for key in ("qw", "qx", "qy", "qz"))
    return math.degrees(math.atan2(1 - 2 * (x*x + z*z), 2 * (x*y - w*z)))


def angular_change(angles):
    return sum(wrap(last - first) for first, last in zip(angles, angles[1:])) if len(angles) >= 2 else None


def summarize(session, *, min_confidence, max_age_us):
    rows = [(seq, t, v) for seq, (t, v) in sorted(session["rows"].items())]
    times = [row[1] for row in rows]
    events = [decode(text, dispatch) for dispatch, text in session.get("laser_pose_logs", [])]
    pulses = {}
    for event in events:
        pulse = pulses.setdefault((event["pulse_us"], event["pulse"]), {})
        side = "after" if event["after"] else "before"
        if side in pulse:
            raise ValueError("Duplicate laser pose event")
        pulse[side] = event
    result = []
    for (edge, count), pair in sorted(pulses.items()):
        heading = heading_at(rows, times, edge)
        before, after = (pair.get(side, {}).get("pose") for side in ("before", "after"))
        yaw = raw_yaw = None
        if before and after and before["tag_id"] == after["tag_id"] and all(
            p["confidence"] >= min_confidence and abs(p["rx_minus_pulse_us"]) <= max_age_us
            for p in (before, after)
        ):
            a, b = (p["rx_minus_pulse_us"] for p in (before, after))
            yaw = wrap(before["image_yaw_deg"] - a / (b - a) *
                       wrap(after["image_yaw_deg"] - before["image_yaw_deg"]))
            yaw_a, yaw_b = yaw_from_quaternion(before), yaw_from_quaternion(after)
            raw_yaw = wrap(yaw_a - a / (b - a) * wrap(yaw_b - yaw_a))
        edge_log = pair.get("before", pair.get("after"))
        correction = {key: edge_log[key] for key in
                      ("phase_correction_deg", "phase_correction_rate_dps", "vision_updates") if key in edge_log}
        result.append({"pulse": count, "pulse_s": edge / 1e6, "heading_deg": heading,
                       "tag_yaw_at_uart_edge_deg": yaw, "tag_raw_yaw_at_uart_edge_deg": raw_yaw,
                       "before": before, "after": after, **correction,
                       "received_sides": sorted(pair),
                       "heading_minus_tag_deg": wrap(heading - yaw)
                       if heading is not None and yaw is not None else None})
    usable = [item for item in result if item["heading_minus_tag_deg"] is not None]
    raw_yaws = [item["tag_raw_yaw_at_uart_edge_deg"] for item in result
                if item["tag_raw_yaw_at_uart_edge_deg"] is not None]
    return {"pulse_count": len(result), "usable_brackets": len(usable),
            "overwritten_logs": max((event["overwritten"] for event in events), default=0),
            "heading_drift_deg": angular_change([item["heading_minus_tag_deg"] for item in usable]),
            "tag_raw_yaw_change_deg": angular_change(raw_yaws),
            "drift_duration_s": usable[-1]["pulse_s"] - usable[0]["pulse_s"] if len(usable) >= 2 else None,
            "timing": "Interpolated by UART receipt time. Camera capture/processing delay is not calibrated.",
            "pulses": result}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--boot", type=int, required=True)
    parser.add_argument("--min-confidence", type=float, default=.1)
    parser.add_argument("--max-age-ms", type=int, default=120)
    args = parser.parse_args()
    if not 0 <= args.min_confidence <= 1 or not 0 < args.max_age_ms <= 200:
        parser.error("Invalid confidence or maximum age")
    sessions, frames, digest = read_recording(args.recording)
    session = sessions[args.boot]
    if session.get("build_id") not in (None, *LASER_POSE_BUILDS):
        raise ValueError("Selected boot does not support laser pose events")
    print(json.dumps({"boot": args.boot, "sha256": digest, "validated_frames": frames,
                      **summarize(session, min_confidence=args.min_confidence,
                                  max_age_us=1000 * args.max_age_ms)}, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
