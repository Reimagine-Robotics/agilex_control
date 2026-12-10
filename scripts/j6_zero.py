"""Re-zero joint 6 of a Nero arm in firmware.

WARNING: this moves the arm. Before doing this please move j6 to where you want
zero to be.

To run this script:
python3 scripts/j6_zero.py
"""

from agilex_control import (
    agilex_init,
    agilex_interface,
    can_utils,
    j6_firmware_zero,
)


def main() -> None:
  can_utils.activate()
  ports = can_utils.active_ports()
  if not ports:
    raise ValueError(
        "No active CAN ports found. Make sure the arm is connected and on."
    )

  robot = agilex_interface.ArmInterface(
      can_port=ports[0], arm_type=agilex_interface.ArmType.NERO
  )
  try:
    # Retries until the arm reports enabled; raises TimeoutError otherwise.
    print("enabling arm")
    agilex_init.enable_arm(robot)
    print(f"j6 zeroed: {j6_firmware_zero.zero_j6(robot, j6_target=None)}")
  finally:
    robot.disconnect()


if __name__ == "__main__":
  main()
