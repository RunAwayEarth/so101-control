from pathlib import Path

import draccus
from lerobot.motors import Motor, MotorCalibration, MotorNormMode, SerialMotorsBus

path = Path(
    "~/.cache/huggingface/lerobot/calibration/robots/so_follower/follower_arm.json"
).expanduser()

motors = {
    "shoulder_pan": Motor(1, "sts3215", MotorNormMode.DEGREES),
    "shoulder_lift": Motor(2, "sts3215", MotorNormMode.DEGREES),
    "elbow_flex": Motor(3, "sts3215", MotorNormMode.DEGREES),
    "wrist_flex": Motor(4, "sts3215", MotorNormMode.DEGREES),
    "wrist_roll": Motor(5, "sts3215", MotorNormMode.DEGREES),
    "gripper": Motor(6, "sts3215", MotorNormMode.RANGE_0_100),
}


def make_bus():
    with path.open(encoding="utf-8") as file:
        calibration = draccus.load(dict[str, MotorCalibration], file)
    if {name: cal.id for name, cal in calibration.items()} != {
        name: motor.id for name, motor in motors.items()
    } or any(cal.range_min >= cal.range_max for cal in calibration.values()):
        raise RuntimeError(f"Invalid motor IDs or limits in {path}")
    return SerialMotorsBus(
        port="/dev/usb_so101_follower", motors=motors, calibration=calibration
    )


def check_calibration(bus):
    if not bus.is_calibrated:
        raise RuntimeError(
            f"Motor calibration does not match {path}; no settings were written."
        )


def main():
    bus = make_bus()
    bus.connect()
    try:
        check_calibration(bus)
        print(bus.sync_read("Present_Position", normalize=False))
    finally:
        print(bus.enable_torque("elbow_flex"))
        bus.disconnect(disable_torque=False)


if __name__ == "__main__":
    main()
