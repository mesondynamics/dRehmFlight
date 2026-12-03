#!/usr/bin/env python3
"""Fail-closed offline verifier for the v26 CH7 stick-target preflight snapshot.

The verifier never contacts the Agent, gateway, receiver, OpenMV, or flight
controller. It checks a saved RemoteMCU hello, a complete 126-parameter
readback, the v26 baseline/enable gate, the local firmware wiring contract,
and (optionally) the exact v26 HEX hash before the operator arms the aircraft.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

try:
    from .profile import PROFILE_DIR, PROFILE_FILES, V26_PARAMETER_IDS, validate
except ImportError:  # CLI execution from tools/cyclone/validate_v26_preflight.py
    from profile import PROFILE_DIR, PROFILE_FILES, V26_PARAMETER_IDS, validate

ROOT = Path(__file__).resolve().parents[2]
FIRMWARE_DIR = ROOT / "Versions/dRehmFlight_Teensy_BETA_1.3"
FIRMWARE_SOURCE = FIRMWARE_DIR / "dRehmFlight_Teensy_BETA_1.3.ino"
OPENMV_SOURCE = FIRMWARE_DIR / "OpenMVVision.h"
VISION_HOVER_SOURCE = FIRMWARE_DIR / "VisionHover.h"
CRSF_SOURCE = FIRMWARE_DIR / "CrsfFlightReceiver.h"
BUILD = "drehm-cyclone-rotor-v26-stick-target-20261203"
HEX_SHA256 = "efe0da9f29fecd44847e296047924b74e7b6094f13deafc189dfbcdc0e64c068"
PARAMETER_COUNT = 126
CHANNEL_COUNT = 32
STATE_COUNT = 59
PRESET = PROFILE_DIR / "cyclone-v26-stick-target-parameters.json"
APP_PROFILE = PROFILE_DIR / PROFILE_FILES["v26"][0]
DEVICE_PROFILE = PROFILE_DIR / PROFILE_FILES["v26"][1]

# The baseline intentionally includes the safety-relevant parameters and all
# newly added OpenMV parameters. Other legacy parameters are still checked for
# completeness, type, bounds, and exact ID coverage in the live readback.
REQUIRED_BASELINE_IDS = {
    1, 2, 14, 75, 82, 83, 84, 87, 97, 115, 116, 117, 118, 119,
    120, 121, 122, 123, 124, 125, 126, 127, 128, 129, 130, 131,
}
VISION_ENABLE_ID = 120
VISION_PARAMETER_IDS = set(range(120, 132))


def fail(message):
    raise ValueError(message)


def finite_number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        fail(f"{label} is not a finite number")
    return float(value)


def nonnegative_integer(value, label):
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        fail(f"{label} is not a non-negative integer")
    return value


def object_value(value, label):
    if not isinstance(value, dict):
        fail(f"{label} must be a JSON object")
    return value


def indexed_rows(rows, label):
    if not isinstance(rows, list):
        fail(f"{label} must be an array")
    result = {}
    for index, row in enumerate(rows):
        if not isinstance(row, dict):
            fail(f"{label}[{index}] must be an object")
        key = row.get("id")
        if isinstance(key, bool) or not isinstance(key, int):
            fail(f"{label}[{index}] has a non-integer id")
        if key in result:
            fail(f"{label} contains duplicate ID {key}")
        result[key] = row
    return result


def compare_expected(actual, expected, label):
    number = finite_number(actual, label)
    target = finite_number(expected, f"expected {label}")
    if abs(number - target) > 1e-5:
        fail(f"{label} expects {target}, read back {number}")


def load_json(path, label):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, json.JSONDecodeError) as exc:
        fail(f"cannot read {label}: {exc}")


def validate_preset(preset):
    preset = object_value(preset, "v26 preset")
    if preset.get("expected_build") != BUILD:
        fail("preset expected_build does not match v26 firmware")
    if preset.get("parameter_count") != PARAMETER_COUNT:
        fail("preset parameter_count is not 126")
    if preset.get("profile") != "drehmflight-cyclone-rotor-v26":
        fail("preset profile does not match v26 application profile")
    if preset.get("scope") != "RAM only; never save to flash during flight work":
        fail("v26 preset is not marked RAM-only")

    baseline_by_id = indexed_rows(preset.get("baseline_values"), "preset baseline_values")
    if not REQUIRED_BASELINE_IDS <= set(baseline_by_id):
        missing = sorted(REQUIRED_BASELINE_IDS - set(baseline_by_id))
        fail(f"preset baseline_values is missing required IDs {missing}")
    if not set(baseline_by_id) <= V26_PARAMETER_IDS:
        extra = sorted(set(baseline_by_id) - V26_PARAMETER_IDS)
        fail(f"preset baseline_values contains unknown IDs {extra}")
    for key, row in baseline_by_id.items():
        finite_number(row.get("value"), f"preset baseline ID {key}")
        parameter_type = row.get("type")
        if isinstance(parameter_type, bool) or not isinstance(parameter_type, int) or parameter_type not in (1, 3):
            fail(f"preset baseline ID {key} has an unsupported type")
        if parameter_type == 3 and finite_number(row.get("value"), f"preset baseline ID {key}") not in (0.0, 1.0):
            fail(f"preset baseline boolean ID {key} is not 0 or 1")

    trial = object_value(preset.get("vision_enable_trial"), "preset vision_enable_trial")
    if trial.get("id") != VISION_ENABLE_ID or trial.get("value") != 1:
        fail("preset vision_enable_trial must set ID 120 to 1")
    if baseline_by_id[VISION_ENABLE_ID].get("value") != 1:
        fail("preset baseline must enable vision_hover_enable at boot")
    return baseline_by_id, trial


def verify_hex(path):
    try:
        digest = hashlib.sha256(Path(path).read_bytes()).hexdigest()
    except OSError as exc:
        fail(f"cannot read firmware HEX: {exc}")
    if digest != HEX_SHA256:
        fail(f"firmware HEX SHA-256 mismatch: expected {HEX_SHA256}, got {digest}")
    return digest


def _require(text, needle, label):
    if needle not in text:
        fail(f"local {label} contract is missing {needle!r}")


def validate_local_contract():
    try:
        source = FIRMWARE_SOURCE.read_text()
        openmv = OPENMV_SOURCE.read_text()
        vision_hover = VISION_HOVER_SOURCE.read_text()
        crsf = CRSF_SOURCE.read_text()
        app = load_json(APP_PROFILE, "v26 application profile")
        device = load_json(DEVICE_PROFILE, "v26 device profile")
    except OSError as exc:
        fail(f"cannot read local v26 contract: {exc}")

    try:
        validate((app, device), "v26")
    except (ValueError, KeyError) as exc:
        fail(f"v26 Web profile validation failed: {exc}")

    _require(source, 'openMvVisionRxPin = 16', "firmware")
    _require(source, 'openMvVisionTxPin = 17', "firmware")
    _require(source, 'openMvVisionBaud = 460800', "firmware")
    _require(source, 'openMvModeChannelIndex = 6', "firmware CH7 mode")
    _require(source, 'openMvModeUpMinUs = 1750', "firmware CH7 mode")
    _require(source, 'openMvModeDownMaxUs = 1250', "firmware CH7 mode")
    _require(source, 'openMvVisionRequested', "firmware CH7 vision request")
    _require(source, 'const float openMvModeValue', "firmware CH7 mode float encoding")
    _require(vision_hover, 'targetAdjustXYMps', "firmware stick target adjust")
    _require(vision_hover, 'targetAdjustHeightMps', "firmware stick target adjust")
    _require(vision_hover, 'baseThrottle', "firmware visual collective ownership")
    _require(vision_hover, 'leveledPose', "firmware tilt compensation")
    _require(vision_hover, 'velocityGain', "firmware vision velocity loop")
    _require(vision_hover, 'maxVelocityMps', "firmware vision velocity limit")
    _require(vision_hover, 'targetVelX', "firmware vision position-velocity cascade")
    _require(vision_hover, 'captureOnArm_', "firmware vision target hold")
    _require(vision_hover, 'targetYaw_', "firmware vision yaw-decoupled target")
    _require(vision_hover, 'errorHeight = pose.height - targetHeight_', "firmware height sign")
    _require(vision_hover, 'heightVelocity_', "firmware climb-rate loop")
    _require(vision_hover, 'targetClimb', "firmware climb-rate loop")
    _require(vision_hover, 'pitch = pitchDeg * degToRad', "firmware pitch projection sign")
    _require(vision_hover, 'recoverTime_', "firmware vision auto re-lock")
    _require(source, 'visionHoverOutput.baseThrottle', "firmware visual collective ownership")
    _require(source, 'visionTargetX', "firmware normal-mode target X diagnostic")
    _require(source, 'visionTargetY', "firmware normal-mode target Y diagnostic")
    _require(source, 'Serial4.begin(openMvVisionBaud)', "Serial4")
    _require(source, 'openMvVision.poll(Serial4', "Serial4 receive")
    _require(source, 'static_assert(openMvVisionRxPin', "Serial4 pin collision guard")
    _require(openmv, 'static constexpr unsigned frameSize = 68', "OpenMV frame")
    _require(openmv, 'static constexpr uint8_t header0 = 0xaa', "OpenMV frame")
    _require(openmv, 'static constexpr uint8_t header1 = 0x55', "OpenMV frame")
    _require(openmv, 'static constexpr uint8_t tail0 = 0x5a', "OpenMV frame")
    _require(openmv, 'static constexpr uint8_t tail1 = 0xa5', "OpenMV frame")
    _require(openmv, 'protocolVersion', "OpenMV frame")
    _require(openmv, 'controlPose', "OpenMV last-valid hold")
    _require(openmv, 'lastValid_', "OpenMV last-valid hold")
    _require(openmv, 'poseType', "OpenMV frame")
    _require(crsf, 'static constexpr unsigned channelCount = 16', "CRSF channel")

    channels = {row["id"]: row for row in app["data"]["channels"]}
    if [channels[i]["name"] for i in range(28, 32)] != [
        "OpenMV 标签 X（相机光学系，m）", "OpenMV 标签 Y（相机光学系，m）",
        "OpenMV 垂直高度 H（m）", "OpenMV imageYaw（图像右方向在 tag 平面，°）",
    ]:
        fail("v26 profile OpenMV channels do not match firmware layout")

    return {
        "serial": {"port": "Serial4", "rx_pin": 16, "tx_pin": 17, "baud": 460800,
                   "format": "8N1"},
        "mode_switch": {"crsf_channel": 7, "raw_index": 6,
                        "down_max_us": 1250, "up_min_us": 1750,
                        "middle": "self-stabilize/manual (same as down)"},
        "openmv_frame": {"bytes": 68, "header": "AA55", "tail": "5AA5",
                          "version": 1, "type": 1},
        "stick_target": {"xy_mps": .20, "height_mps": .12,
                         "max_offset_m": 1.0, "max_height_offset_m": .8},
        "profile": app["id"],
    }


def verify(snapshot, hello=None, preset=None, vision_enabled=False, reference=None,
           hex_path=None, check_source=True):
    snapshot = object_value(snapshot, "parameter snapshot")
    firmware_sha256 = verify_hex(hex_path) if hex_path is not None else None
    preset = preset or load_json(PRESET, "v26 preset")
    baseline_by_id, trial = validate_preset(preset)
    source_contract = validate_local_contract() if check_source else None

    if snapshot.get("ok") is not True:
        fail("parameter readback is not marked ok")
    if "revision" not in snapshot:
        fail("parameter snapshot is missing revision")
    revision = nonnegative_integer(snapshot["revision"], "parameter snapshot revision")
    if "saved_revision" not in snapshot:
        fail("parameter snapshot is missing saved_revision")
    saved_revision = nonnegative_integer(snapshot["saved_revision"], "parameter snapshot saved_revision")
    if saved_revision != 0:
        fail("parameter snapshot indicates a saved/persistent revision; v26 trials are RAM-only")

    schema_by_id = indexed_rows(snapshot.get("schema"), "snapshot schema")
    values_by_id = indexed_rows(snapshot.get("values"), "snapshot values")
    if len(schema_by_id) != PARAMETER_COUNT or len(values_by_id) != PARAMETER_COUNT:
        fail("snapshot does not contain exactly 126 schema/value entries")
    if set(schema_by_id) != V26_PARAMETER_IDS or set(values_by_id) != V26_PARAMETER_IDS:
        fail("snapshot parameter IDs do not exactly match the v26 126-parameter schema")

    for key, row in schema_by_id.items():
        parameter_type = row.get("type")
        if isinstance(parameter_type, bool) or not isinstance(parameter_type, int) or parameter_type not in (1, 3):
            fail(f"schema ID {key} has an unsupported type")
        value = values_by_id[key]
        if (isinstance(value.get("type"), bool) or not isinstance(value.get("type"), int) or
                value.get("type") != parameter_type):
            fail(f"parameter ID {key} type differs between schema and value readback")
        number = finite_number(value.get("value"), f"parameter ID {key}")
        minimum = finite_number(row.get("min"), f"schema minimum ID {key}")
        maximum = finite_number(row.get("max"), f"schema maximum ID {key}")
        if minimum > maximum:
            fail(f"schema ID {key} has inverted bounds [{minimum}, {maximum}]")
        if number < minimum - 1e-6 or number > maximum + 1e-6:
            fail(f"parameter ID {key} value {number} is outside [{minimum}, {maximum}]")
        if parameter_type == 3 and number not in (0.0, 1.0):
            fail(f"boolean parameter ID {key} is not 0 or 1")

    for key, row in baseline_by_id.items():
        if row["type"] != schema_by_id[key].get("type"):
            fail(f"preset baseline ID {key} type differs from current schema")

    if hello is not None:
        hello = object_value(hello, "RemoteMCU hello")
        if hello.get("build_id") != BUILD:
            fail("RemoteMCU hello build_id does not match v26 firmware")
        if hello.get("parameter_count") != PARAMETER_COUNT:
            fail("RemoteMCU hello parameter_count is not 126")
        if hello.get("channels") != CHANNEL_COUNT:
            fail("RemoteMCU hello channels is not 32")
        if "schema_id" in hello and (isinstance(hello["schema_id"], bool) or
                                      not isinstance(hello["schema_id"], int) or hello["schema_id"] != 1):
            fail("RemoteMCU hello schema_id is not 1")
        if "state_count" in hello and nonnegative_integer(hello["state_count"], "RemoteMCU hello state_count") != STATE_COUNT:
            fail("RemoteMCU hello state_count is not 59")

    expected = {str(key): row["value"] for key, row in baseline_by_id.items()}
    if vision_enabled:
        expected[str(VISION_ENABLE_ID)] = trial["value"]
    for raw_id, expected_value in expected.items():
        key = int(raw_id)
        scope = "vision-enable ID 120" if vision_enabled and key == VISION_ENABLE_ID else f"parameter ID {key}"
        compare_expected(values_by_id[key]["value"], expected_value, scope)

    reference_checked = 0
    if reference is not None:
        reference = object_value(reference, "reference parameter snapshot")
        if reference.get("ok") is not True:
            fail("reference parameter readback is not marked ok")
        if nonnegative_integer(reference.get("saved_revision"), "reference saved_revision") != 0:
            fail("reference parameter snapshot is not RAM-only")
        reference_schema = indexed_rows(reference.get("schema"), "reference schema")
        reference_values = indexed_rows(reference.get("values"), "reference values")
        if set(reference_schema) != V26_PARAMETER_IDS or set(reference_values) != V26_PARAMETER_IDS:
            fail("reference parameter IDs do not exactly match the v26 126-parameter schema")
        ignored = {VISION_ENABLE_ID} if vision_enabled else set()
        for key in sorted(V26_PARAMETER_IDS - ignored):
            if reference_values[key].get("type") != values_by_id[key].get("type"):
                fail(f"reference parameter ID {key} type differs from current readback")
            compare_expected(values_by_id[key]["value"], reference_values[key]["value"],
                             f"reference parameter ID {key}")
            reference_checked += 1

    return {
        "ok": True,
        "build_id": BUILD,
        "parameter_count": PARAMETER_COUNT,
        "channel_count": CHANNEL_COUNT,
        "state_count": STATE_COUNT,
        "state_count_checked": bool(hello is not None and "state_count" in hello),
        "firmware_sha256": firmware_sha256,
        "revision": revision,
        "saved_revision": saved_revision,
        "vision_enabled_check": bool(vision_enabled),
        "checked_ids": PARAMETER_COUNT,
        "checked_baseline_ids": len(expected),
        "reference_checked_ids": reference_checked,
        "source_contract": source_contract,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path, help="saved complete 126-parameter readback JSON")
    parser.add_argument("--hello", type=Path, help="saved RemoteMCU hello JSON")
    parser.add_argument("--reference", type=Path,
                        help="saved complete v26 baseline readback; only ID 120 may differ when enabled")
    parser.add_argument("--hex", dest="hex_path", type=Path,
                        help="optional v26 HEX; its SHA-256 must match the validated build")
    parser.add_argument("--preset", type=Path, default=PRESET, help="v26 parameter preset JSON")
    parser.add_argument("--vision-enabled", action="store_true",
                        help="verify the controlled enable trial with ID 120 set to 1")
    parser.add_argument("--skip-source-contract", action="store_true",
                        help="only for offline fixture tests; do not use for hardware release")
    args = parser.parse_args()
    try:
        snapshot = load_json(args.snapshot, "parameter snapshot")
        hello = load_json(args.hello, "hello") if args.hello else None
        reference = load_json(args.reference, "reference") if args.reference else None
        result = verify(snapshot, hello, load_json(args.preset, "preset"), args.vision_enabled,
                        reference, args.hex_path, not args.skip_source_contract)
    except ValueError as exc:
        parser.error(str(exc))
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
