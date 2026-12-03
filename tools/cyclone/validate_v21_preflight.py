#!/usr/bin/env python3
"""Fail-closed offline verifier for the v21 RemoteMCU preflight snapshot.

This tool never contacts the Agent, gateway, receiver, or flight controller. It
only checks a saved hello JSON, parameter schema/value readback, and the v21
A/B preset before the operator arms or spins the aircraft.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

BUILD = "drehm-cyclone-rotor-v21-transverse-lead-ab-20261203"
HEX_SHA256 = "b44ec970915c1f922bbc8abbd0bc88e5708941cfb8e0550527ce75e59d43c37f"
PARAMETER_COUNT = 114
STATE_COUNT = 59
REQUIRED_BASELINE_IDS = {1, 2, 14, 75, 82, 83, 84, 87, 97, 115, 116, 117, 118, 119}
REQUIRED_TRIALS = {"A0", "B1", "B2", "C1", "C2", "D0"}
PARAMETER_IDS = (set(range(1, 19)) | set(range(20, 29)) | set(range(30, 57)) |
                 set(range(60, 118)) | {118, 119})
PRESET = Path(__file__).resolve().parents[2] / "docs/remote-mcu/cyclone-v21-transverse-lead-ab-parameters.json"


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


def named_rows(rows, label):
    if not isinstance(rows, list):
        fail(f"{label} must be an array")
    result = {}
    for index, row in enumerate(rows):
        if not isinstance(row, dict):
            fail(f"{label}[{index}] must be an object")
        key = row.get("id")
        if not isinstance(key, str) or not key:
            fail(f"{label}[{index}] has an invalid id")
        if key in result:
            fail(f"{label} contains duplicate ID {key}")
        result[key] = row
    return result


def validate_preset(preset):
    object_value(preset, "v21 preset")
    if preset.get("expected_build") != BUILD:
        fail("preset expected_build does not match v21 firmware")
    if preset.get("parameter_count") != PARAMETER_COUNT:
        fail("preset parameter_count is not 114")

    baseline_rows = preset.get("baseline_values")
    baseline_by_id = indexed_rows(baseline_rows, "preset baseline_values")
    if not REQUIRED_BASELINE_IDS <= set(baseline_by_id):
        missing = sorted(REQUIRED_BASELINE_IDS - set(baseline_by_id))
        fail(f"preset baseline_values is missing required IDs {missing}")
    if not set(baseline_by_id) <= PARAMETER_IDS:
        extra = sorted(set(baseline_by_id) - PARAMETER_IDS)
        fail(f"preset baseline_values contains unknown IDs {extra}")
    for key, row in baseline_by_id.items():
        finite_number(row.get("value"), f"preset baseline ID {key}")
        if (isinstance(row.get("type"), bool) or not isinstance(row.get("type"), int) or
                row.get("type") not in (1, 3)):
            fail(f"preset baseline ID {key} has an unsupported type")
        if row.get("type") == 3 and finite_number(row.get("value"), f"preset baseline ID {key}") not in (0.0, 1.0):
            fail(f"preset baseline boolean ID {key} is not 0 or 1")

    trials = preset.get("trials")
    trial_rows = named_rows(trials, "preset trials")
    if set(trial_rows) != REQUIRED_TRIALS:
        fail(f"preset trials must be exactly {sorted(REQUIRED_TRIALS)}")
    for key, row in trial_rows.items():
        values = row.get("values")
        if not isinstance(values, dict):
            fail(f"trial {key} values must be an object")
        for raw_id, expected in values.items():
            try:
                parameter_id = int(raw_id)
            except (TypeError, ValueError):
                fail(f"trial {key} contains a non-integer parameter ID {raw_id!r}")
            if str(parameter_id) != str(raw_id) or parameter_id not in PARAMETER_IDS:
                fail(f"trial {key} contains unknown parameter ID {raw_id!r}")
            finite_number(expected, f"trial {key} ID {parameter_id}")
    a0_values = trial_rows["A0"]["values"]
    if {"82", "115", "118", "119"} - set(a0_values):
        fail("trial A0 must explicitly contain IDs 82, 115, 118 and 119")
    return baseline_by_id, trial_rows


def load_json(path, label):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, json.JSONDecodeError) as exc:
        fail(f"cannot read {label}: {exc}")


def verify_hex(path):
    try:
        digest = hashlib.sha256(Path(path).read_bytes()).hexdigest()
    except OSError as exc:
        fail(f"cannot read firmware HEX: {exc}")
    if digest != HEX_SHA256:
        fail(f"firmware HEX SHA-256 mismatch: expected {HEX_SHA256}, got {digest}")
    return digest


def verify(snapshot, hello=None, preset=None, trial=None, reference=None, hex_path=None):
    snapshot = object_value(snapshot, "parameter snapshot")
    firmware_sha256 = verify_hex(hex_path) if hex_path is not None else None
    preset = preset or load_json(PRESET, "v21 preset")
    baseline_by_id, trials = validate_preset(preset)
    if snapshot.get("ok") is not True:
        fail("parameter readback is not marked ok")
    if "revision" not in snapshot:
        fail("parameter snapshot is missing revision")
    revision = nonnegative_integer(snapshot["revision"], "parameter snapshot revision")
    if "saved_revision" not in snapshot:
        fail("parameter snapshot is missing saved_revision")
    saved_revision = nonnegative_integer(snapshot["saved_revision"], "parameter snapshot saved_revision")
    if saved_revision != 0:
        fail("parameter snapshot indicates a saved/persistent revision; v21 trials are RAM-only")

    schema_by_id = indexed_rows(snapshot.get("schema"), "snapshot schema")
    values_by_id = indexed_rows(snapshot.get("values"), "snapshot values")
    if len(schema_by_id) != PARAMETER_COUNT or len(values_by_id) != PARAMETER_COUNT:
        fail("snapshot does not contain exactly 114 schema/value entries")
    if set(schema_by_id) != PARAMETER_IDS or set(values_by_id) != PARAMETER_IDS:
        fail("snapshot parameter IDs do not exactly match the v21 114-parameter schema")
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
            fail("RemoteMCU hello build_id does not match v21 firmware")
        if hello.get("parameter_count") != PARAMETER_COUNT:
            fail("RemoteMCU hello parameter_count is not 114")
        if hello.get("channels") != 32:
            fail("RemoteMCU hello channels is not 32")
        if "schema_id" in hello:
            if isinstance(hello["schema_id"], bool) or not isinstance(hello["schema_id"], int) or hello["schema_id"] != 1:
                fail("RemoteMCU hello schema_id is not 1")
        if "state_count" in hello and nonnegative_integer(hello["state_count"], "RemoteMCU hello state_count") != STATE_COUNT:
            fail("RemoteMCU hello state_count is not 59")

    selected = trials.get(trial) if trial is not None else None
    if trial is not None and selected is None:
        fail(f"unknown trial {trial}; expected one of {sorted(trials)}")
    expected = {str(key): row["value"] for key, row in baseline_by_id.items()}
    if selected is not None:
        expected.update(selected["values"])
    for raw_id, expected_value in expected.items():
        key = int(raw_id)
        scope = f"trial {trial} parameter ID {key}" if selected else f"parameter ID {key}"
        compare_expected(values_by_id[key]["value"], expected_value, scope)

    reference_checked = 0
    if reference is not None:
        reference = object_value(reference, "reference parameter snapshot")
        if reference.get("ok") is not True:
            fail("reference parameter readback is not marked ok")
        if "saved_revision" not in reference:
            fail("reference parameter snapshot is missing saved_revision")
        if nonnegative_integer(reference["saved_revision"], "reference saved_revision") != 0:
            fail("reference parameter snapshot is not RAM-only")
        reference_schema = indexed_rows(reference.get("schema"), "reference schema")
        reference_values = indexed_rows(reference.get("values"), "reference values")
        if set(reference_schema) != PARAMETER_IDS or set(reference_values) != PARAMETER_IDS:
            fail("reference parameter IDs do not exactly match the v21 114-parameter schema")
        ignored = {int(raw_id) for raw_id in selected["values"]} if selected else set()
        for key in sorted(PARAMETER_IDS - ignored):
            if reference_values[key].get("type") != values_by_id[key].get("type"):
                fail(f"reference parameter ID {key} type differs from current readback")
            compare_expected(values_by_id[key]["value"], reference_values[key]["value"],
                             f"reference parameter ID {key}")
            reference_checked += 1

    return {
        "ok": True,
        "build_id": BUILD,
        "parameter_count": PARAMETER_COUNT,
        "expected_state_count": STATE_COUNT,
        "state_count_checked": bool(hello is not None and "state_count" in hello),
        "firmware_sha256": firmware_sha256,
        "revision": revision,
        "saved_revision": saved_revision,
        "trial": selected.get("id") if selected else None,
        "checked_ids": PARAMETER_COUNT,
        "checked_baseline_ids": len(expected),
        "reference_checked_ids": reference_checked,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path, help="saved complete parameter readback JSON")
    parser.add_argument("--hello", type=Path, help="saved RemoteMCU hello JSON")
    parser.add_argument("--reference", type=Path,
                        help="saved complete v21 baseline parameter readback; only trial IDs may differ")
    parser.add_argument("--hex", dest="hex_path", type=Path,
                        help="optional v21 HEX; its SHA-256 must match the validated build")
    parser.add_argument("--preset", type=Path, default=PRESET, help="v21 parameter preset JSON")
    parser.add_argument("--trial", choices=("A0", "B1", "B2", "C1", "C2", "D0"),
                        help="also verify the selected A/B trial values")
    args = parser.parse_args()
    try:
        snapshot = load_json(args.snapshot, "parameter snapshot")
        hello = load_json(args.hello, "hello") if args.hello else None
        reference = load_json(args.reference, "reference") if args.reference else None
        result = verify(snapshot, hello, load_json(args.preset, "preset"), args.trial,
                        reference, args.hex_path)
    except ValueError as exc:
        parser.error(str(exc))
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
