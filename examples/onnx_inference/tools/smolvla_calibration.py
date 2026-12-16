# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""SO-101 follower calibration checks shared by the SmolVLA bundle tools."""

MOTOR_ORDER = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]
NORM_MODE = dict.fromkeys(MOTOR_ORDER, "DEGREES")
NORM_MODE["gripper"] = "RANGE_0_100"
INTEGER_FIELDS = ("id", "drive_mode", "range_min", "range_max")


def validate_calibration(data: dict) -> None:
    """Validate the six named motor records from the follower JSON or runtime."""
    if not isinstance(data, dict) or set(data) != set(MOTOR_ORDER):
        raise ValueError("expected a six-motor SO-101 follower calibration")
    for index, motor in enumerate(MOTOR_ORDER, 1):
        item = data[motor]
        if not isinstance(item, dict) or any(type(item.get(key)) is not int for key in INTEGER_FIELDS):
            raise ValueError(f"missing or non-integer calibration data for {motor}")
        if item["id"] != index or item["drive_mode"] not in (0, 1):
            raise ValueError(f"invalid motor ID or drive mode for {motor}")
        if not 0 <= item["range_min"] < item["range_max"] <= 4095:
            raise ValueError(f"invalid encoder range for {motor}")


def validate_runtime_calibration(lines: list[str], motor_order: list[str]) -> None:
    """Allow uncalibrated offline bundles or a complete set of valid SO-101 records."""
    data = {}
    fields = {*INTEGER_FIELDS, "norm_mode"}
    for line in lines:
        parts = line.split()
        if parts[:1] != ["calib"]:
            continue
        if len(parts) != 2 + 2 * len(fields) or set(parts[2::2]) != fields:
            raise ValueError("invalid calibration fields")
        motor = parts[1]
        if motor in data:
            raise ValueError(f"duplicate calibration for {motor}")
        item = dict(zip(parts[2::2], parts[3::2], strict=True))
        if item["norm_mode"] != NORM_MODE.get(motor):
            raise ValueError(f"invalid motor or normalization mode for {motor}")
        if any(not (item[key].isascii() and item[key].isdecimal()) for key in INTEGER_FIELDS):
            raise ValueError(f"invalid calibration value for {motor}")
        data[motor] = {key: int(item[key]) for key in INTEGER_FIELDS}
    if data:
        validate_calibration(data)
        if len(motor_order) != len(data) or set(motor_order) != set(data):
            raise ValueError("motor_order does not match the calibration")
