"""
Wrap the agilex-control firmware calibration for j6 with some safety and
success/failure messages.
"""

import collections
import time
from collections.abc import Callable

from agilex_control import agilex_control, agilex_interface

_NERO_DEFAULT_KP_GAINS = (30.0, 30.0, 50.0, 75.0, 125.0, 75.0, 40.0)
_NERO_DEFAULT_KD_GAINS = (0.8, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8)

_ENABLE_TIMEOUT_S = 5.0
_HARD_STOP_TIMEOUT_S = 30.0
_MIN_TRAVEL_RAD = 0.5  # j6 must move at least this far negative from its start
# j6 moving further than this positive from its start is the wrong direction
_WRONG_DIRECTION_TOLERANCE_RAD = 0.05
_POLL_PERIOD_S = 0.05
# j6 counts as settled at its stop once its reading spans less than this over
# _SETTLE_WINDOW_S.
_SETTLE_RANGE_RAD = 0.002
_SETTLE_WINDOW_S = 0.3
_SETTLE_TIMEOUT_S = 5.0
_MOVE_TO_ZERO_TIMEOUT_S = 10.0
_MOVE_TO_ZERO_TOLERANCE_RAD = 0.01
# Max speed of the commanded ramp to zero, per joint.
_MOVE_TO_ZERO_SPEED_RAD_S = 0.5
# How long the arm must stay within tolerance of zero before moving on.
_HOLD_AT_ZERO_S = 2.0
_COMMAND_PERIOD_S = 0.01


class _AbortedError(Exception):
  """The caller asked for the zeroing to stop."""


def zero_j6(
    robot: agilex_interface.ArmInterface,
    j6_target: float | None,
    go_to_rest: bool = True,
    should_abort: Callable[[], bool] = lambda: False,
) -> bool:
  """
  Calls calibrate_joint(6) which changes the firmware zero of joint 6. This
  will automatically move the arm and set internal firmware values for j6 zero
  to be correctly mapped.

  If j6_target is not None, joint 6 first moves to that position in the
  pre-calibration joint space. None skips only that initial joint 6 move.
  Joint 7 still moves to zero, and calibration can still move joint 6.

  The arm moves to rest and relaxes on every exit, unless go_to_rest is False:
  then a successful zero leaves every joint holding where it is, for a caller
  that takes control straight away.

  should_abort is polled throughout. Once it returns True the arm moves to rest
  and relaxes, and zero_j6 returns False without enabling the arm again. An
  abort once the firmware calibration has begun leaves J6 disabled and its zero
  undefined.

  CALLING THIS WILL MOVE THE ARM

  """
  print(f"Arm is on {robot.get_firmware_version()}")
  if robot.get_firmware_version() != "1.22":
    print(
        "The arm is on the wrong firmware version for this to work properly. "
        "You must be on firmware version 1.22."
    )
    return False

  if not robot.is_arm_enabled():
    robot.enable_arm()
  enable_deadline = time.monotonic() + _ENABLE_TIMEOUT_S
  while not robot.is_arm_enabled():
    if should_abort():
      print("j6 zeroing aborted")
      return False
    if time.monotonic() > enable_deadline:
      print(f"Arm did not enable within {_ENABLE_TIMEOUT_S} s")
      return False
    time.sleep(0.1)

  # drive to current j6 0 and also j7 zero so the gripper/rest doesn't get
  # in the way of hitting the hard stops
  joint_pos_controller = agilex_control.MitJointPositionController(
      robot, kp_gains=_NERO_DEFAULT_KP_GAINS, kd_gains=_NERO_DEFAULT_KD_GAINS
  )
  joint_pos_controller.start()
  # Normal and early-return paths handle their own cleanup below. This only
  # catches unexpected errors (including Ctrl-C) so the arm is relaxed
  # rather than left holding a position or with j6 disabled mid-calibration.
  try:
    start_pos = list(robot.get_joint_positions())
    if j6_target is not None:
      target = [*start_pos[:5], j6_target, 0.0]
    else:
      target = [*start_pos[:6], 0.0]

    # Ramp the commanded position from start to target at no more than
    # _MOVE_TO_ZERO_SPEED_RAD_S on any joint, rather than stepping straight
    # there.
    max_dist = max(abs(t - s) for s, t in zip(start_pos, target))
    ramp_duration = max_dist / _MOVE_TO_ZERO_SPEED_RAD_S
    ramp_start = time.monotonic()
    while True:
      _raise_if_aborted(should_abort)
      frac = (
          min((time.monotonic() - ramp_start) / ramp_duration, 1.0)
          if ramp_duration > 0
          else 1.0
      )
      joint_pos_controller.command_joints(
          [s + frac * (t - s) for s, t in zip(start_pos, target)]
      )
      if frac >= 1.0:
        break
      time.sleep(_COMMAND_PERIOD_S)

    # Keep commanding the target until the arm settles there, then hold it for
    # _HOLD_AT_ZERO_S. The hold timer restarts if the arm drifts out of
    # tolerance.
    deadline = time.monotonic() + _MOVE_TO_ZERO_TIMEOUT_S
    in_tolerance_since = None
    while True:
      _raise_if_aborted(should_abort)
      joint_pos_controller.command_joints(target)
      current_pos = robot.get_joint_positions()
      now = time.monotonic()
      if all(
          abs(c - t) < _MOVE_TO_ZERO_TOLERANCE_RAD
          for c, t in zip(current_pos, target)
      ):
        if in_tolerance_since is None:
          in_tolerance_since = now
        if now - in_tolerance_since >= _HOLD_AT_ZERO_S:
          break
      else:
        in_tolerance_since = None
      if now > deadline:
        print(
            f"j6/j7 did not reach and hold zero for {_HOLD_AT_ZERO_S} s within"
            f" {_MOVE_TO_ZERO_TIMEOUT_S} s"
            f" (j6={current_pos[5]:+.4f}, j7={current_pos[6]:+.4f})"
        )
        _cleanup(joint_pos_controller)
        return False
      time.sleep(_COMMAND_PERIOD_S)

    robot.disable_joint(6)
    time.sleep(0.5)

    # check j7 is near 0.0
    current_pos = robot.get_joint_positions()
    if not abs(current_pos[6]) < 0.01:
      print(
          "The last two joints of the nero arm are not in good positions"
          " relative to each other for j6 calibration. Put the arm in a"
          " position where j7 stays near zero when j6 is disabled"
      )
      _cleanup(joint_pos_controller)
      return False

    start_j6 = current_pos[5]
    _raise_if_aborted(should_abort)
    robot.set_joint_zero_positions(joints=[5])

    # calibration should drive j6 to its hard stop on its own: check it moved
    if not (
        _wait_for_j6_to_move(robot, start_j6, should_abort)
        and _wait_for_j6_to_settle(robot, should_abort)
    ):
      _cleanup(joint_pos_controller)
      return False

    # j6's last command is its pre-calibration target, in its old frame, so
    # retarget every joint where it is before j6 re-energises, and again after.
    _hold_where_they_are(robot, joint_pos_controller)
    _raise_if_aborted(should_abort)
    enable = robot.enable_arm()

    if go_to_rest or not enable:
      _cleanup(joint_pos_controller)
    else:
      _hold_where_they_are(robot, joint_pos_controller)

    return bool(enable)
  except _AbortedError:
    print("j6 zeroing aborted")
    _cleanup(joint_pos_controller)
    return False
  except BaseException:
    _cleanup(joint_pos_controller)
    raise


def _raise_if_aborted(should_abort: Callable[[], bool]) -> None:
  if should_abort():
    raise _AbortedError


def _cleanup(
    joint_pos_controller: agilex_control.MitJointPositionController,
) -> None:
  """
  Stops the joint position controller, which relaxes all joints. Call this on
  every exit from zero_j6 once the controller has been started.
  """
  joint_pos_controller.stop()


def _hold_where_they_are(
    robot: agilex_interface.ArmInterface,
    joint_pos_controller: agilex_control.MitJointPositionController,
) -> None:
  joint_pos_controller.command_joints(robot.get_joint_positions())


def _wait_for_j6_to_settle(
    robot: agilex_interface.ArmInterface, should_abort: Callable[[], bool]
) -> bool:
  """
  Polls j6 until the firmware has stopped driving it, so it is not re-enabled
  mid-travel. Returns False if it is still moving after _SETTLE_TIMEOUT_S.
  """
  readings: collections.deque[float] = collections.deque(
      maxlen=round(_SETTLE_WINDOW_S / _POLL_PERIOD_S)
  )
  deadline = time.monotonic() + _SETTLE_TIMEOUT_S
  while time.monotonic() < deadline:
    _raise_if_aborted(should_abort)
    readings.append(robot.get_joint_positions()[5])
    if (
        len(readings) == readings.maxlen
        and max(readings) - min(readings) < _SETTLE_RANGE_RAD
    ):
      return True
    time.sleep(_POLL_PERIOD_S)

  print(f"j6 did not settle at its hard stop within {_SETTLE_TIMEOUT_S} s")
  return False


def _wait_for_j6_to_move(
    robot: agilex_interface.ArmInterface,
    start_j6: float,
    should_abort: Callable[[], bool],
) -> bool:
  """
  Polls j6 after calibrate_joint(6) and returns True once it has moved more
  than _MIN_TRAVEL_RAD from start_j6 in the negative direction. Returns False
  as soon as it moves more than _WRONG_DIRECTION_TOLERANCE_RAD the positive
  way, or if it hasn't moved far enough within _HARD_STOP_TIMEOUT_S.
  """
  deadline = time.time() + _HARD_STOP_TIMEOUT_S
  while time.time() < deadline:
    _raise_if_aborted(should_abort)
    travel = robot.get_joint_positions()[5] - start_j6
    if travel > _WRONG_DIRECTION_TOLERANCE_RAD:
      print(
          f"j6 moved in the positive direction during calibration"
          f" ({travel:+.4f} rad from {start_j6:+.4f}); expected negative"
      )
      return False
    if travel < -_MIN_TRAVEL_RAD:
      return True
    time.sleep(_POLL_PERIOD_S)

  print(
      f"j6 did not move to its hard stop after calibration (did not move"
      f" {_MIN_TRAVEL_RAD} rad negative from {start_j6:+.4f} within"
      f" {_HARD_STOP_TIMEOUT_S} s)"
  )
  return False
