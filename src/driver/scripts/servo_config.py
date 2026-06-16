#!/usr/bin/env python3

from wheel_utils_py.wheel_config.config import (
    WheelConfig
)

if __name__ == "__main__":

    config = WheelConfig(
        "servo_config/servo_config.yaml"
    )

    servo_setup = config.require(
        "servo_setup"
    )

    macros = []

    for servo in servo_setup:

        servo_type = servo["type"]
        enable = servo["enable"]

        if not enable:
            continue

        servo_type = servo_type.upper()

        if servo_type == "WHEELLOONG":
            macros.append("WHEELLOONG")

        elif servo_type == "BULTER":
            macros.append("BULTER")

    print(";".join(macros))
