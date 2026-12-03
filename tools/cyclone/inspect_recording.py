#!/usr/bin/env python3
"""Inspect finalized Cyclone level-build RMPLOGs without replaying plant dynamics.

Use the recording metadata to verify the build; schema 1 alone is insufficient.
JSON goes to stdout. This tool never accesses hardware or writes parameters.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics
import struct
import zlib


BUILD = "drehm-cyclone-rotor-v2-level-20261105"
HOVER_SLOPE_BUILD = "drehm-cyclone-rotor-v13-hover-slope-20261119"
XY_TRIM_BUILD = "drehm-cyclone-rotor-v14-xy-trim-20261119"
XY_TRIM_5DEG_BUILD = "drehm-cyclone-rotor-v15-xy-trim-5deg-20261119"
HOVER_STARTUP_BUILD = "drehm-cyclone-rotor-v16-hover-startup-20261119"
SPIN_ENTRY_16_BUILD = "drehm-cyclone-rotor-v17-spin-entry-16-20261119"
S1_DIRECT_BUILD = "drehm-cyclone-rotor-v18-s1-direct-20261119"
SPIN_RAMP_LASER_BUILD = "drehm-cyclone-rotor-v19-spin-ramp-laser-20261119"
TRANSVERSE_AB_BUILD = "drehm-cyclone-rotor-v20-transverse-ab-20261202"
TRANSVERSE_LEAD_AB_BUILD = "drehm-cyclone-rotor-v21-transverse-lead-ab-20261203"
OPENMV_HOVER_BUILD = "drehm-cyclone-rotor-v22-openmv-hover-20261203"
OPENMV_YAW_BUILD = "drehm-cyclone-rotor-v23-openmv-yaw-20261203"
OPENMV_YAW_MONITOR_BUILD = "drehm-cyclone-rotor-v24-openmv-yaw-monitor-20261203"
SG_VISION_LOCK_BUILD = "drehm-cyclone-rotor-v25-sg-vision-lock-20261203"
STICK_TARGET_BUILD = "drehm-cyclone-rotor-v26-stick-target-20261203"
SPIN_DIAGNOSTICS_BUILD = "drehm-cyclone-rotor-v27-spin-diagnostics-20261203"
NO_TRACKING_ABORT_BUILD = "drehm-cyclone-rotor-v28-no-tracking-abort-20261203"
LASER_POSE_BUILD = "drehm-cyclone-rotor-v29-laser-pose-20261203"
LASER_PHASE_BUILD = "drehm-cyclone-rotor-v30-laser-phase-20261203"
LASER_30RPM_BUILD = "drehm-cyclone-rotor-v31-laser-30rpm-20261203"
SPIN_DAMPING_BUILD = "drehm-cyclone-rotor-v32-spin-damping-20261203"
GYRO_PHASE_BUILD = "drehm-cyclone-rotor-v33-gyro-phase-20261203"
LASER_POSE_BUILDS = (LASER_POSE_BUILD, LASER_PHASE_BUILD, LASER_30RPM_BUILD, SPIN_DAMPING_BUILD, GYRO_PHASE_BUILD)
LASER_POSE_PREFIXES = ("laser_pose_v1 ", "laser_pose_v2 ")
SPIN_DIAGNOSTICS_BUILDS = (SPIN_DIAGNOSTICS_BUILD, NO_TRACKING_ABORT_BUILD, *LASER_POSE_BUILDS)
XY_TRIM_BUILDS = (XY_TRIM_BUILD, XY_TRIM_5DEG_BUILD, HOVER_STARTUP_BUILD, SPIN_ENTRY_16_BUILD,
                  S1_DIRECT_BUILD, SPIN_RAMP_LASER_BUILD, TRANSVERSE_AB_BUILD,
                  TRANSVERSE_LEAD_AB_BUILD)
SUPPORTED_BUILDS = (BUILD, "drehm-cyclone-rotor-v3-entry-20261105",
                    "drehm-cyclone-rotor-v4-entry-hys-20261105",
                    "drehm-cyclone-rotor-v5-laser-20261105",
                    "drehm-cyclone-rotor-v6-60rpm-20261105",
                    "drehm-cyclone-rotor-v7-stop-20261105",
                    "drehm-cyclone-rotor-v8-imu-20261119",
                    "drehm-cyclone-rotor-v9-pitch-trim-20261119",
                    "drehm-cyclone-rotor-v10-arm-guard-20261119",
                    "drehm-cyclone-rotor-v11-entry-888-20261119",
                    "drehm-cyclone-rotor-v12-dshot-resolution-20261119", HOVER_SLOPE_BUILD,
                    *XY_TRIM_BUILDS, OPENMV_HOVER_BUILD, OPENMV_YAW_BUILD, OPENMV_YAW_MONITOR_BUILD, SG_VISION_LOCK_BUILD, STICK_TARGET_BUILD, *SPIN_DIAGNOSTICS_BUILDS)
CHANNELS = (
    "S1_us", "servo_us", "mode", "phase_deg", "roll_input_us",
    "pitch_input_us", "heading_deg", "reference_deg", "target_rate_dps",
    "heading_rate_dps", "filtered_rate_dps", "requested_torque_Nm",
    "predicted_torque_Nm", "feedforward_torque_Nm", "integral_rad_s2",
    "roll_deg", "pitch_deg", "gyro_z_dps", "throttle_us", "yaw_input_us",
    "gyro_x_dps", "gyro_y_dps", "sensor_acc_z_g", "M2_dshot", "M4_dshot",
    "M3_dshot", "roll_torque_Nm", "pitch_torque_Nm", "period_us", "work_us",
    "tilt_error_deg", "abort_bits",
)
HOVER_SLOPE_CHANNELS = CHANNELS[:11] + (
    "world_up_specific_force_filtered_g", "mean_wire_dshot_filtered_code",
    "sensor_acc_x_g", "sensor_acc_y_g",
) + CHANNELS[15:]
XY_TRIM_CHANNELS = HOVER_SLOPE_CHANNELS[:26] + (
    "ch7_x_trim_input_us", "ch8_y_trim_input_us"
) + HOVER_SLOPE_CHANNELS[28:]
# v21 keeps the same two waveform slots in normal mode, but records the
# exact pre-lead transverse attitude demand in spin/braking/aligning. The
# analyzer selects the meaning from the mode column; this label prevents a
# post-flight reader from mistaking Nm values for RC microseconds.
TRANSVERSE_LEAD_CHANNELS = HOVER_SLOPE_CHANNELS[:26] + (
    "normal_or_spin_nominal_transverse_x", "normal_or_spin_nominal_transverse_y"
) + HOVER_SLOPE_CHANNELS[28:]
# v22 replaces the timing/tilt/abort waveform slots with raw OpenMV pose
# values so hover position errors can be fit against the same motor/IMU frame.
OPENMV_HOVER_CHANNELS = HOVER_SLOPE_CHANNELS[:28] + (
    "openmv_x_m", "openmv_y_m", "openmv_height_m", "openmv_confidence"
)
# v24 exposes raw imageYaw on the fourth OpenMV waveform slot for coordinate
# and polarity checks; confidence moves to state 52.
OPENMV_YAW_MONITOR_CHANNELS = HOVER_SLOPE_CHANNELS[:28] + (
    "openmv_x_m", "openmv_y_m", "openmv_height_m", "openmv_image_yaw_deg"
)

# v27 multiplexes these eight slots by flight mode. Never aggregate the two
# physical quantities carried by a slot into a single set of statistics.
SPIN_DIAGNOSTIC_CHANNELS = {
    11: "requested_torque_Nm", 12: "predicted_torque_Nm", 13: "integral_rad_s2",
    14: "allocator_flags", 28: "lift_scale", 29: "effective_attitude_scale",
    30: "tilt_error_deg", 31: "abort_bits",
}


def read_recording(path, *, include_parameter_pages=False):
    data = path.read_bytes()
    if data[:8] != b"RMPLOG1\n":
        raise ValueError("Not an RMPLOG1 recording")
    sessions = {}
    offset = 8
    frames = 0
    while offset < len(data):
        if len(data) - offset < 12:
            raise ValueError("Unfinished record header; stop recording first")
        _, size = struct.unpack_from("<QI", data, offset)
        offset += 12
        if size < 32 or size > len(data) - offset:
            raise ValueError("Truncated/invalid frame; stop recording first")
        frame = data[offset:offset + size]
        offset += size
        frames += 1
        if zlib.crc32(frame[:-4]) != struct.unpack_from("<I", frame, size - 4)[0]:
            raise ValueError(f"CRC mismatch at frame {frames}")
        boot = struct.unpack_from("<I", frame, 12)[0]
        timestamp = struct.unpack_from("<Q", frame, 20)[0]
        payload = frame[28:-4]
        session = sessions.setdefault(boot, {"rows": {}, "states": {}, "duplicates": 0, "motor_events": []})
        if frame[5] == 1:
            hello = json.loads(payload)
            firmware = hello["build_id"]
            if not isinstance(firmware, str) or session.setdefault("build_id", firmware) != firmware:
                raise ValueError("Inconsistent firmware identity within a boot")
        elif frame[5] == 16:
            if len(payload) < 12:
                raise ValueError("Truncated telemetry header")
            schema, first, period, count, channels = struct.unpack_from("<IIHBB", payload)
            if schema != 1 or channels != len(CHANNELS) or period == 0:
                raise ValueError("Unexpected telemetry layout/rate")
            if len(payload) != 12 + count * channels * 4:
                raise ValueError("Unexpected telemetry payload size")
            for sample in range(count):
                sequence = first + sample
                values = struct.unpack_from("<32f", payload, 12 + sample * 128)
                if not all(math.isfinite(v) for v in values):
                    raise ValueError("Nonfinite telemetry")
                row = (timestamp + sample * period, values)
                if sequence in session["rows"]:
                    if session["rows"][sequence] != row:
                        raise ValueError("Conflicting samples with the same boot/sequence")
                    session["duplicates"] += 1
                session["rows"][sequence] = row
        elif frame[5] == 17:
            if len(payload) < 8 or len(payload) != 8 + payload[4] * 8:
                raise ValueError("Unexpected state payload size")
            state = {}
            for index in range(payload[4]):
                key, kind, _, bits = struct.unpack_from("<HBBI", payload, 8 + index * 8)
                if kind not in (1, 2, 3) or key in state:
                    raise ValueError("Invalid state entry")
                state[key] = struct.unpack("<f", struct.pack("<I", bits))[0] if kind == 1 else bits
            session["states"][timestamp] = state
        elif include_parameter_pages and frame[5] == 71:
            if len(payload) < 24:
                raise ValueError("Truncated parameter readback")
            status, request, count, reserved, revision, _, total, start = struct.unpack_from(
                "<BBBBIIHH", payload, 8)
            if status != 0:
                continue
            if (request != 70 or reserved or not 0 < count <= 16 or
                    start + count > total or len(payload) != 24 + 8 * count):
                raise ValueError("Malformed parameter readback")
            page = []
            for index in range(count):
                key, kind, reserved, bits = struct.unpack_from("<HBBI", payload, 24 + 8 * index)
                if reserved or kind not in (1, 2, 3) or (kind == 3 and bits > 1):
                    raise ValueError("Invalid parameter type or value")
                value = struct.unpack("<f", struct.pack("<I", bits))[0] if kind == 1 else bits
                if not math.isfinite(value):
                    raise ValueError("Nonfinite parameter readback")
                page.append((key, kind, value))
            session.setdefault("parameter_pages", []).append((timestamp, revision, total, start, page))
        elif frame[5] == 18:
            if len(payload) < 4:
                raise ValueError("Truncated LOG")
            level, reserved, length = struct.unpack_from("<BBH", payload)
            if level not in (1, 2, 3, 4) or reserved or not 1 <= length <= 240 or len(payload) != 4 + length:
                raise ValueError("Invalid LOG")
            message = payload[4:].decode("utf-8")
            if message.startswith("motor "):
                session["motor_events"].append({"dispatch_s": timestamp / 1e6, "level": level, "text": message})
            elif message.startswith(LASER_POSE_PREFIXES):
                session.setdefault("laser_pose_logs", []).append((timestamp, message))
    return sessions, frames, hashlib.sha256(data).hexdigest()


def summarize(session, start, end, build=None):
    recorded_build = session.get("build_id")
    if build is not None and recorded_build is not None and recorded_build != build:
        raise ValueError("Selected boot's firmware differs from recording metadata")
    layout_build = recorded_build or build
    if layout_build not in SUPPORTED_BUILDS:
        raise ValueError("Unknown firmware identity for waveform decoding")
    channels = CHANNELS
    if layout_build in (OPENMV_YAW_MONITOR_BUILD, SG_VISION_LOCK_BUILD, STICK_TARGET_BUILD, *SPIN_DIAGNOSTICS_BUILDS):
        channels = OPENMV_YAW_MONITOR_CHANNELS
    elif layout_build in (OPENMV_HOVER_BUILD, OPENMV_YAW_BUILD):
        channels = OPENMV_HOVER_CHANNELS
    elif layout_build == TRANSVERSE_LEAD_AB_BUILD:
        channels = TRANSVERSE_LEAD_CHANNELS
    elif layout_build in XY_TRIM_BUILDS:
        channels = XY_TRIM_CHANNELS
    elif layout_build == HOVER_SLOPE_BUILD:
        channels = HOVER_SLOPE_CHANNELS
    ordered = sorted(session["rows"].items())
    if any(b[1][0] <= a[1][0] for a, b in zip(ordered, ordered[1:])):
        raise ValueError("Source time is not monotonic within this boot")
    rows = [(seq, t, v) for seq, (t, v) in ordered if start <= t / 1e6 <= end]
    if not rows:
        raise ValueError("No telemetry in requested window")
    gaps = [(b[1] - a[1]) / 1e6 for a, b in zip(rows, rows[1:]) if b[0] != a[0] + 1]
    changes = []
    for seq, t, values in rows:
        if not changes or values[2] != changes[-1]["mode"]:
            changes.append({"time_s": t / 1e6, "mode": int(values[2])})
    state = [(t, v) for t, v in sorted(session["states"].items()) if start <= t / 1e6 <= end]
    expected = rows[-1][0] - rows[0][0] + 1
    # Wrapped heading change is an estimator output, not an independent measurement.
    delta = sum((b[2][6] - a[2][6] + 180) % 360 - 180 for a, b in zip(rows, rows[1:]))
    stats = {}
    spin_diagnostics = layout_build in SPIN_DIAGNOSTICS_BUILDS
    column_data = []
    for index, name in enumerate(channels):
        if spin_diagnostics and index in SPIN_DIAGNOSTIC_CHANNELS:
            column_data.append((index, name, [v[index] for _, _, v in rows if v[2] == 0]))
            column_data.append((index, SPIN_DIAGNOSTIC_CHANNELS[index],
                                [v[index] for _, _, v in rows if v[2] != 0]))
        else:
            column_data.append((index, name, [v[index] for _, _, v in rows]))
    for index, name, values in column_data:
        if not values:
            continue
        item = {"first": values[0], "last": values[-1], "min": min(values), "max": max(values)}
        if index in (3, 6, 7):
            sine = statistics.mean(math.sin(math.radians(v)) for v in values)
            cosine = statistics.mean(math.cos(math.radians(v)) for v in values)
            item.update(circular_mean_deg=math.degrees(math.atan2(sine, cosine)),
                        circular_resultant=math.hypot(sine, cosine))
        elif index == 2 or name in ("abort_bits", "allocator_flags") or (index == 31 and not spin_diagnostics):
            item["counts"] = {str(int(v)): values.count(v) for v in sorted(set(values))}
        else:
            item.update(mean=statistics.mean(values), stddev=statistics.pstdev(values))
        stats[name] = item
    return {"samples": len(rows), "first_s": rows[0][1] / 1e6, "last_s": rows[-1][1] / 1e6,
            "first_sequence": rows[0][0], "last_sequence": rows[-1][0],
            "missing_samples": expected - len(rows), "gap_count": len(gaps),
            "max_gap_s": max(gaps, default=0),
            "recording_duplicates_in_boot": session["duplicates"],
            "statistics_warning": "Statistics weight received samples equally; missing intervals are not interpolated",
            "mode_changes": changes, "estimated_heading_change_deg": delta,
            "heading_change_warning": "Estimator output; gaps may hide turns; not independent ground truth",
            "last_state": state[-1][1] if state else None, "channels": stats}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--metadata", type=Path, required=True)
    parser.add_argument("--boot", type=int, required=True)
    parser.add_argument("--start", type=float, default=0)
    parser.add_argument("--end", type=float, default=math.inf)
    args = parser.parse_args()
    metadata = json.loads(args.metadata.read_text())
    metadata = metadata.get("recording", metadata)
    if metadata.get("state") != "complete":
        raise ValueError("Recording metadata must indicate a finalized recording")
    build = metadata.get("target", {}).get("build_id")
    if build not in SUPPORTED_BUILDS:
        raise ValueError("Unsupported build; inspect its channel mapping before analysis")
    if not math.isfinite(args.start) or args.end < args.start or math.isnan(args.end):
        raise ValueError("Invalid time window")
    sessions, frames, digest = read_recording(args.recording)
    if args.boot not in sessions:
        raise ValueError("Requested boot absent")
    result = {"recording_id": metadata["id"], "build_id": build, "boot": args.boot,
              "raw_sha256": digest, "validated_frames": frames, "crc_errors": 0,
              "boots": sorted(sessions), **summarize(sessions[args.boot], args.start, args.end, build)}
    result["motor_events_by_dispatch_time"] = [
        event for event in sessions[args.boot]["motor_events"] if args.start <= event["dispatch_s"] <= args.end
    ]
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
