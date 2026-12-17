"""High-level controllers for AgileX arms.

These controllers are provided as a convenient high-level way of controlling the
AgileX robotic arms. They provide two main benefits:
- a simplified usage interface that hides much of the underlying pyAgxArm
  complexity,
- a context manager (or an explicit stop()) for lifecycle management. For
  MitJointPositionController, stop() parks the arm in a safe rest position and
  relaxes it on exit; GripperController's start()/stop() are no-ops (the caller
  disables the gripper explicitly), so its context manager is only for API
  consistency.
"""

import time
from collections.abc import Sequence

import numpy as np
from packaging import version as packaging_version

from agilex_control import agilex_interface

# Firmware at/after which pyAgxArm's MIT feed-forward torque widens to the
# 12-bit +/-16 Nm field (below it, the narrower 8-bit field). The boundary
# differs per arm family -- see pyAgxArm's "move_mit parameters by version":
# https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/piper/firmware_reference.md#mit-move_mit-parameters-by-version
# https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/nero/firmware_reference.md#mit-move_mit-parameters-by-version
_PIPER_MIT_12BIT_VERSION = packaging_version.Version("1.8.post8")  # S-V1.8-8.
_NERO_MIT_12BIT_VERSION = packaging_version.Version("1.11")  # NeroFW.V111.

# why: measured stationary MIT sweeps on Nero (J6 has 1.2278 motor ratio)
_NERO_MIT_KP_MULTIPLIERS = (6.0, 6.0, 3.0, 3.0, 2.0, 2.0 * 1.2278, 2.0)
# why: physical virtual spring for kp == 0 overflow (~0.045 rad at 4.5 Nm J2)
_OVERFLOW_VIRTUAL_KP = {
    agilex_interface.ArmType.NERO: (80.0, 100.0, 50.0, 60.0, 20.0, 20.0, 20.0),
}


def _parse_firmware_version(
    firmware_version: str | None,
) -> packaging_version.Version | None:
  try:
    return (
        packaging_version.parse(firmware_version) if firmware_version else None
    )
  except packaging_version.InvalidVersion:
    return None


def mit_wire_torque_limit(
    firmware_version: str | None,
    arm_type: agilex_interface.ArmType = agilex_interface.ArmType.PIPER,
) -> float:
  """Return the MIT torque wire limit in Nm for the given arm and firmware.

  This is the magnitude pyAgxArm's move_mit can represent before it clamps
  t_ff. It caps the commandable feed-forward torque, so callers (e.g. sysid)
  can reject poses whose effort exceeds it -- pyAgxArm would otherwise silently
  clamp them. The wide 12-bit field (+/-16 Nm) is a flat limit on every joint;
  the narrow field is +/-8 Nm. See _*_MIT_12BIT_VERSION for the per-family
  boundary and the pyAgxArm docs linked there.

  Nero's narrow field is actually PER-JOINT on older firmware (up to +/-24 Nm on
  the base joints), which a single scalar cannot represent, so below its
  boundary we return the conservative +/-8 floor -- it never overstates any
  joint's limit.

  Pass a normalized firmware string (as ArmInterface.get_firmware_version
  returns, e.g. "1.8.post6" for Piper or "1.11" for Nero); an unknown or
  unparsable value defaults to the smaller 8 Nm span. arm_type selects the
  boundary and defaults to Piper for backward compatibility.
  """
  parsed = _parse_firmware_version(firmware_version)
  if arm_type == agilex_interface.ArmType.NERO:
    threshold = _NERO_MIT_12BIT_VERSION
  else:
    threshold = _PIPER_MIT_12BIT_VERSION
  if parsed is not None and parsed >= threshold:
    return 16.0
  return 8.0


def mit_kp_scale(
    firmware_version: str | None,
    arm_type: agilex_interface.ArmType = agilex_interface.ArmType.PIPER,
) -> tuple[float, ...] | None:
  """Return physical Nm/rad per SDK kp unit for verified arms, or None.

  Motor law: tau = (kp * kp_scale) * (p_des - q) + kd_phys * (v_des - dq) + t_ff
  Returns None for unverified arm/firmware pairs so callers stay no-op.
  """
  parsed = _parse_firmware_version(firmware_version)
  if (
      arm_type == agilex_interface.ArmType.NERO
      and parsed is not None
      and parsed >= _NERO_MIT_12BIT_VERSION
  ):
    k, b, _ = agilex_interface.joint_torque_coefficients(arm_type)
    return tuple(
        mult * ki * bi for mult, ki, bi in zip(_NERO_MIT_KP_MULTIPLIERS, k, b)
    )
  return None


def _apply_torque_overflow(
    position: float,
    kp: float,
    torque_ff: float,
    *,
    current_position: float | None,
    wire_limit: float,
    kp_scale: float,
    virtual_kp_nm_per_rad: float,
) -> tuple[float, float, float]:
  """Route t_ff beyond +-wire_limit onto motor kp * (p_des - q).

  clamped_ff = clip(torque_ff, -wire_limit, +wire_limit)
  overflow   = torque_ff - clamped_ff
  - kp > 0: p_des += overflow / (kp * kp_scale)
  - kp == 0: kp = K_v / kp_scale, p_des = q + overflow / K_v
  Both satisfy (kp * kp_scale) * (p_des - q) + clamped_ff == target torque,
  with zero change when |torque_ff| <= wire_limit.
  """
  clamped_ff = min(max(torque_ff, -wire_limit), wire_limit)
  overflow = torque_ff - clamped_ff
  if overflow == 0.0:
    return position, kp, torque_ff
  if kp > 0.0:
    return position + overflow / (kp * kp_scale), kp, clamped_ff
  if current_position is None:
    return position, kp, torque_ff
  kp_sdk = virtual_kp_nm_per_rad / kp_scale
  return (
      current_position + overflow / virtual_kp_nm_per_rad,
      kp_sdk,
      clamped_ff,
  )


def _arm_rest_positions(
    arm_type: agilex_interface.ArmType,
) -> Sequence[float] | None:
  if (
      arm_type == agilex_interface.ArmType.PIPER
      or arm_type == agilex_interface.ArmType.PIPER_H
  ):
    return (0.0, 0.0, 0.0, 0.02, 0.5, 0.0)
  elif arm_type == agilex_interface.ArmType.NERO:
    return (0.003, -1.767, -0.044, 2.197, 0.048, 0.071, 1.697)
  else:
    return None


# Default gripper force in Newtons.
DEFAULT_GRIPPER_FORCE = 1.0

# Control rate in Hz. Frequency at which to send joint commands to the robot.
_CONTROL_RATE = 200.0

# Allowed gain ranges for the MIT controller, matching what pyAgxArm's move_mit
# accepts (it raises outside these), so we fail early with a clear message.
_MIN_KP_GAIN = 0.0
_MAX_KP_GAIN = 500.0
_MIN_KD_GAIN = -5.0
_MAX_KD_GAIN = 5.0


def _joints_within_target_threshold(
    cur_joints: Sequence[float],
    target: Sequence[float],
    threshold: Sequence[float] | float = 0.001,
) -> bool:
  assert len(cur_joints) == len(target)
  diffs = np.abs(np.array(cur_joints) - np.array(target))
  return bool(np.all(diffs < np.array(threshold)))


class MitJointPositionController:
  """Joint position controller that uses MIT-mode commands.

  By using MIT mode we can specify the P and D gains for the underlying
  controller.
  """

  def __init__(
      self,
      arm: agilex_interface.ArmInterface,
      kp_gains: Sequence[float] | float,
      kd_gains: Sequence[float] | float,
  ):
    """Controller constructor.

    Args:
      arm: The arm interface.
      kp_gains: Either one p-gain per joint, or a single shared p-gain.
      kd_gains: Either one d-gain per joint, or a single shared d-gain.
    """
    self._arm = arm
    self._num_joints = arm.get_num_joints()

    if isinstance(kp_gains, (int, float)):
      self._kp_gains = (float(kp_gains),) * self._num_joints
    else:
      self._kp_gains = tuple(kp_gains)
      assert len(self._kp_gains) == self._num_joints

    if isinstance(kd_gains, (int, float)):
      self._kd_gains = (float(kd_gains),) * self._num_joints
    else:
      self._kd_gains = tuple(kd_gains)
      assert len(self._kd_gains) == self._num_joints

    if any(p < _MIN_KP_GAIN or p > _MAX_KP_GAIN for p in self._kp_gains):
      raise ValueError(f"KP gains outside valid range: {self._kp_gains}")

    if any(d < _MIN_KD_GAIN or d > _MAX_KD_GAIN for d in self._kd_gains):
      raise ValueError(f"KD gains outside valid range: {self._kd_gains}")

    self._rest_position = _arm_rest_positions(arm_type=arm.arm_type)
    firmware = arm.get_firmware_version()
    self._wire_torque_limit = mit_wire_torque_limit(firmware, arm.arm_type)
    self._kp_scale = mit_kp_scale(firmware, arm.arm_type)
    self._overflow_virtual_kp = _OVERFLOW_VIRTUAL_KP.get(arm.arm_type, ())
    # Read the limits once now to warm the interface's cache and fail fast if
    # they are unavailable. command_joints re-reads them (cheaply, from that
    # cache) so a later set_joint_limits is always reflected.
    arm.get_joint_limits()

  def __enter__(self) -> "MitJointPositionController":
    self.start()
    return self

  def __exit__(self, exit_type, value, traceback) -> None:
    del exit_type, value, traceback
    self.stop()

  def start(self) -> None:
    self._arm.set_mit_mode()

  def stop(self) -> None:
    # Move to the rest position if one is specified.
    if self._rest_position:
      self._smoothly_move_to_position(
          self._rest_position,
          threshold=0.1,  # No need to be precise.
          timeout=2.0,
      )

    # Over a few seconds relax all of the joints.
    self.relax_joints(2.0)

  def command_joints(
      self,
      target: Sequence[float],
      kp_gains: Sequence[float] | None = None,
      kd_gains: Sequence[float] | None = None,
      torques_ff: Sequence[float] | None = None,
      velocities: Sequence[float] | None = None,
  ) -> None:
    if kp_gains is None or len(kp_gains) == 0:
      kp_gains = self._kp_gains
    if kd_gains is None or len(kd_gains) == 0:
      kd_gains = self._kd_gains
    if torques_ff is None or len(torques_ff) == 0:
      torques_ff = (0.0,) * self._num_joints
    if velocities is None or len(velocities) == 0:
      velocities = (0.0,) * self._num_joints

    assert len(target) == self._num_joints
    assert len(kp_gains) == self._num_joints
    assert len(kd_gains) == self._num_joints
    assert len(torques_ff) == self._num_joints
    assert len(velocities) == self._num_joints

    # Re-read the limits each call (cheaply, interface-cached) so a later
    # set_joint_limits is reflected rather than going stale.
    joint_limits = self._arm.get_joint_limits()
    current = self._current_positions()

    for ji, pos in enumerate(target):
      # Clip the position to limits so we don't send invalid commands. A joint
      # already past a limit, e.g. resting on a hard stop beyond it, may be
      # held where it is: clipping it to the limit at full stiffness would
      # snap it there in one tick.
      min_rad = joint_limits["min"][ji]
      max_rad = joint_limits["max"][ji]
      if current is not None:
        min_rad = min(min_rad, current[ji])
        max_rad = max(max_rad, current[ji])
      pos = min(max(pos, min_rad), max_rad)
      kp = kp_gains[ji]
      torque_ff = torques_ff[ji]

      if self._kp_scale is not None:
        pos, kp, torque_ff = _apply_torque_overflow(
            pos,
            kp,
            torque_ff,
            current_position=None if current is None else current[ji],
            wire_limit=self._wire_torque_limit,
            kp_scale=self._kp_scale[ji],
            virtual_kp_nm_per_rad=self._overflow_virtual_kp[ji],
        )
        pos = min(max(pos, min_rad), max_rad)

      # pyAgxArm applies the per-model/firmware torque scaling and limit
      # internally, so torque_ff is passed through as raw physical Nm.
      self._arm.command_joint_position_mit(
          ji,
          position=pos,
          kp=kp,
          kd=kd_gains[ji],
          torque_ff=torque_ff,
          velocity=velocities[ji],
      )

  def _current_positions(self) -> Sequence[float] | None:
    try:
      return self._arm.get_joint_positions()
    except RuntimeError:
      return None

  def move_to_position(
      self,
      target: Sequence[float],
      threshold: Sequence[float] | float = 0.001,
      timeout: float = 1.0,
  ) -> bool:
    """Moves the arm to a target pose. This is a blocking call.

    Args:
      target: Joint angles (radians) to move the arm to.
      threshold: Error threshold for when we consider the target reached.
      timeout: Timeout in seconds, after which we stop blocking.

    Returns:
      Whether the target pose was reached (error within threshold).
    """
    assert len(target) == self._num_joints

    start_time = time.monotonic()
    while time.monotonic() - start_time < timeout:
      self.command_joints(target)
      try:
        cur_joints = self._arm.get_joint_positions()
      except RuntimeError:
        # No feedback yet; keep commanding and check again next tick.
        time.sleep(1.0 / _CONTROL_RATE)
        continue

      if _joints_within_target_threshold(cur_joints, target, threshold):
        return True

      time.sleep(1.0 / _CONTROL_RATE)

    return False

  def relax_joints(self, timeout: float) -> None:
    """Relaxes joints, using MIT mode, over a number of seconds.

    This can be useful to "rest" the arm just prior to shutting down.
    """
    num_steps = round(timeout * _CONTROL_RATE)
    kp_gains = np.geomspace(2.0, 0.01, num_steps)
    kd_gains = np.geomspace(1.0, 0.01, num_steps)
    num_joints = self._num_joints

    # Relax by ramping the gains toward zero. last_known holds only an actually
    # measured position - never an invented one.
    last_known = None
    for i in range(num_steps):
      try:
        last_known = self._arm.get_joint_positions()
      except RuntimeError:
        pass  # reuse the last measured position; a short/stale gap is safe

      if last_known is not None:
        # We know where we are: hold it with the decaying gains.
        self.command_joints(
            last_known,
            kp_gains=[kp_gains[i]] * num_joints,
            kd_gains=[kd_gains[i]] * num_joints,
        )
      else:
        # Position never measured. Do NOT pull toward any pose: kp=0 removes the
        # position term (p_des is irrelevant), leaving only kd velocity damping
        # - a gentle limp - while the gains still ramp to ~0 so nothing snaps on
        # disable.
        self.command_joints(
            [0.0] * num_joints,  # filler; ignored because kp=0
            kp_gains=[0.0] * num_joints,
            kd_gains=[kd_gains[i]] * num_joints,
        )
      time.sleep(1.0 / _CONTROL_RATE)

  def command_torques(self, torques: Sequence[float | None]) -> None:
    assert len(torques) == self._num_joints

    kp_scale = self._kp_scale
    overflow_active = kp_scale is not None and any(
        t is not None and abs(t) > self._wire_torque_limit for t in torques
    )
    current = self._current_positions() if overflow_active else None
    joint_limits = self._arm.get_joint_limits() if current is not None else None

    for ji, torque in enumerate(torques):
      if torque is None:
        continue
      if (
          kp_scale is not None
          and current is not None
          and joint_limits is not None
          and abs(torque) > self._wire_torque_limit
      ):
        pos, kp_sdk, clamped_ff = _apply_torque_overflow(
            current[ji],
            0.0,
            torque,
            current_position=current[ji],
            wire_limit=self._wire_torque_limit,
            kp_scale=kp_scale[ji],
            virtual_kp_nm_per_rad=self._overflow_virtual_kp[ji],
        )
        min_rad = min(joint_limits["min"][ji], current[ji])
        max_rad = max(joint_limits["max"][ji], current[ji])
        self._arm.command_joint_position_mit(
            ji,
            position=min(max(pos, min_rad), max_rad),
            kp=kp_sdk,
            kd=0.0,
            torque_ff=clamped_ff,
            velocity=0.0,
        )
      else:
        self._arm.command_joint_torque_mit(ji, torque)

  def _smoothly_move_to_position(
      self,
      target: Sequence[float],
      threshold: Sequence[float] | float = 0.001,
      timeout: float = 1.0,
  ) -> bool:
    assert len(target) == self._num_joints

    ramp_steps = round(timeout * _CONTROL_RATE)
    p_gains = np.geomspace(0.5, 5.0, ramp_steps)

    for step_idx in range(ramp_steps):
      self.command_joints(
          target, kp_gains=[p_gains[step_idx]] * self._num_joints
      )
      try:
        cur_joints = self._arm.get_joint_positions()
      except RuntimeError:
        time.sleep(1.0 / _CONTROL_RATE)
        continue

      if _joints_within_target_threshold(cur_joints, target, threshold):
        return True

      time.sleep(1.0 / _CONTROL_RATE)

    return False


class GripperController:
  """Gripper controller."""

  def __init__(self, arm: agilex_interface.ArmInterface):
    self._arm = arm

  def __enter__(self) -> "GripperController":
    self.start()
    return self

  def __exit__(self, exit_type, value, traceback) -> None:
    del exit_type, value, traceback
    self.stop()

  def start(self) -> None:
    pass

  def stop(self) -> None:
    pass

  def command_open(self) -> None:
    """Opens the gripper fully (to its max opening)."""
    self.command_position(self._arm.get_gripper_max_opening())

  def command_close(self) -> None:
    """Closes the gripper fully."""
    self.command_position(0.0)

  def command_position(
      self, target: float, force: float = DEFAULT_GRIPPER_FORCE
  ) -> None:
    """Commands the gripper to an opening in metres with a force in Newtons.

    The interface clips the opening to [0, get_gripper_max_opening()].
    """
    self._arm.command_gripper(position=target, force=force)
