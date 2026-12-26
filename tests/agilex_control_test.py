"""Smoke tests for MitJointPositionController (no hardware).

Uses a fake arm interface that records the commands the controller forwards, so
we can assert the clipping, torque forwarding, and gain validation without a
robot.
"""

import pytest

from agilex_control import agilex_control, agilex_interface


class _FakeArm:
  """Records the interface calls the controller makes."""

  arm_type = agilex_interface.ArmType.PIPER

  def __init__(self, limits=None, *, arm_type=None, firmware_version=None):
    if arm_type is not None:
      self.arm_type = arm_type
    self._firmware_version = firmware_version
    n_joints = 7 if self.arm_type == agilex_interface.ArmType.NERO else 6
    self._limits = limits or {"min": [-2.0] * n_joints, "max": [2.0] * n_joints}
    self.positions = [0.0] * n_joints
    self.mit_mode_calls = 0
    self.position_cmds = []
    self.torque_cmds = []

  def get_firmware_version(self):
    """Return the fake firmware version."""
    return self._firmware_version

  def get_num_joints(self):
    """Return the number of joints."""
    return len(self._limits["min"])

  def get_joint_limits(self):
    """Return a copy of the fake joint limits."""
    return {"min": list(self._limits["min"]), "max": list(self._limits["max"])}

  def set_mit_mode(self):
    """Record a set_mit_mode call."""
    self.mit_mode_calls += 1

  def command_joint_position_mit(
      self, joint_index, *, position, kp, kd, torque_ff=0.0, velocity=0.0
  ):
    """Record a position command."""
    self.position_cmds.append(
        (joint_index, position, kp, kd, torque_ff, velocity)
    )

  def command_joint_torque_mit(self, joint_index, torque):
    """Record a torque command."""
    self.torque_cmds.append((joint_index, torque))

  def get_joint_positions(self):
    """Return the current pose."""
    return list(self.positions)


def test_start_sets_mit_mode():
  arm = _FakeArm()
  controller = agilex_control.MitJointPositionController(
      arm, kp_gains=5.0, kd_gains=0.8
  )
  controller.start()
  assert arm.mit_mode_calls == 1


def test_context_manager_starts_and_stops():
  arm = _FakeArm()
  controller = agilex_control.MitJointPositionController(
      arm, kp_gains=5.0, kd_gains=0.8
  )
  # Spy start/stop so we assert the protocol without running the real (slow)
  # rest-and-relax loops.
  calls = []
  controller.start = lambda: calls.append("start")
  controller.stop = lambda: calls.append("stop")
  with controller as entered:
    assert entered is controller
    assert calls == ["start"]
  assert calls == ["start", "stop"]


def test_command_joints_clips_to_limits_and_forwards():
  arm = _FakeArm(limits={"min": [-1.0] * 6, "max": [1.0] * 6})
  controller = agilex_control.MitJointPositionController(
      arm, kp_gains=5.0, kd_gains=0.8
  )
  # J1/J2 targets exceed the ±1.0 limits and should be clipped; J3 is in range.
  controller.command_joints(
      [2.0, -2.0, 0.5, 0.0, 0.0, 0.0],
      torques_ff=[1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
      velocities=[0.1] * 6,
  )
  assert len(arm.position_cmds) == 6
  # (joint_index, position, kp, kd, torque_ff, velocity)
  assert arm.position_cmds[0] == (0, 1.0, 5.0, 0.8, 1.0, 0.1)
  assert arm.position_cmds[1] == (1, -1.0, 5.0, 0.8, 2.0, 0.1)
  assert arm.position_cmds[2] == (2, 0.5, 5.0, 0.8, 3.0, 0.1)


def test_command_joints_holds_a_joint_already_past_a_limit():
  arm = _FakeArm(limits={"min": [-1.0] * 6, "max": [1.0] * 6})
  arm.positions = [1.2, -1.3, 0.0, 0.0, 0.0, 0.0]
  controller = agilex_control.MitJointPositionController(
      arm, kp_gains=5.0, kd_gains=0.8
  )
  # J1 is held where it rests past its limit and J2 eases in from past its
  # limit, but neither is commanded further out than it already is.
  controller.command_joints([1.5, -1.25, 0.0, 0.0, 0.0, 0.0])
  assert [cmd[1] for cmd in arm.position_cmds[:2]] == [1.2, -1.25]


def test_command_joints_clips_to_limits_without_a_reading():
  arm = _FakeArm(limits={"min": [-1.0] * 6, "max": [1.0] * 6})

  def no_feedback():
    raise RuntimeError("no feedback yet")

  arm.get_joint_positions = no_feedback
  controller = agilex_control.MitJointPositionController(
      arm, kp_gains=5.0, kd_gains=0.8
  )
  controller.command_joints([2.0, -2.0, 0.0, 0.0, 0.0, 0.0])
  assert [cmd[1] for cmd in arm.position_cmds[:2]] == [1.0, -1.0]


def test_command_torques_forwards_non_none_only():
  arm = _FakeArm()
  controller = agilex_control.MitJointPositionController(
      arm, kp_gains=5.0, kd_gains=0.8
  )
  controller.command_torques([1.0, None, 2.0, None, None, 3.0])
  assert arm.torque_cmds == [(0, 1.0), (2, 2.0), (5, 3.0)]


def test_rejects_out_of_range_gains():
  arm = _FakeArm()
  with pytest.raises(ValueError):
    agilex_control.MitJointPositionController(
        arm, kp_gains=1000.0, kd_gains=0.8
    )  # kp > 500
  with pytest.raises(ValueError):
    agilex_control.MitJointPositionController(
        arm, kp_gains=5.0, kd_gains=10.0
    )  # kd > 5


def test_move_to_position_returns_true_when_reached():
  arm = _FakeArm()  # get_joint_positions reports a stationary [0]*6 pose.
  controller = agilex_control.MitJointPositionController(
      arm, kp_gains=5.0, kd_gains=0.8
  )
  reached = controller.move_to_position([0.0] * 6, threshold=0.1, timeout=1.0)
  assert reached
  assert len(arm.position_cmds) >= 1


def test_move_to_position_returns_false_on_timeout():
  arm = (
      _FakeArm()
  )  # Always reports [0]*6, so a nonzero target is never reached.
  controller = agilex_control.MitJointPositionController(
      arm, kp_gains=5.0, kd_gains=0.8
  )
  reached = controller.move_to_position([1.0] * 6, threshold=0.01, timeout=0.05)
  assert not reached


class _ScriptedPoseArm(_FakeArm):
  """A fake arm whose reported pose follows a scripted sequence.

  Each get_joint_positions call returns the next pose in the sequence; a None
  entry raises RuntimeError, standing in for a startup feedback gap.
  """

  def __init__(self, reads):
    super().__init__()
    self._reads = list(reads)

  def get_joint_positions(self):
    """Return the next scripted pose, or raise for a None (feedback gap)."""
    reading = self._reads.pop(0) if self._reads else None
    if reading is None:
      raise RuntimeError("No joint angle feedback available.")
    return reading


def test_move_to_position_retries_through_gap_then_converges():
  target = [0.5] * 6
  # Each tick reads the pose twice: command_joints for its clip range, then
  # move_to_position for its convergence check.
  ticks = [
      None,  # feedback gap: should retry rather than give up
      [0.0] * 6,  # far from the target
      [0.25] * 6,  # closer
      [0.5] * 6,  # reached
  ]
  arm = _ScriptedPoseArm(reads=[read for read in ticks for _ in range(2)])
  controller = agilex_control.MitJointPositionController(
      arm, kp_gains=5.0, kd_gains=0.8
  )
  reached = controller.move_to_position(target, threshold=0.01, timeout=5.0)
  assert reached
  # It kept commanding the target through the gap and intermediate poses.
  assert len(arm.position_cmds) == len(ticks) * 6


def test_mit_wire_torque_limit_piper_8bit_below_post8():
  # 8-bit field (+/-8 Nm) on Piper firmware below S-V1.8-8. Piper is the
  # default arm_type, so these also cover the no-arm_type call form.
  assert agilex_control.mit_wire_torque_limit("1.8.post6") == 8.0
  assert agilex_control.mit_wire_torque_limit("1.8.post7") == 8.0


def test_mit_wire_torque_limit_piper_12bit_at_and_above_post8():
  # 12-bit field (+/-16 Nm) from S-V1.8-8 on; not rejected as in piper_control.
  assert agilex_control.mit_wire_torque_limit("1.8.post8") == 16.0
  assert agilex_control.mit_wire_torque_limit("1.8.post9") == 16.0


def test_mit_wire_torque_limit_nero_12bit_at_and_above_111():
  # Nero's 12-bit boundary is 1.11 (NeroFW.V111), not the Piper 1.8.post8.
  nero = agilex_interface.ArmType.NERO
  assert agilex_control.mit_wire_torque_limit("1.11", nero) == 16.0
  assert agilex_control.mit_wire_torque_limit("1.20", nero) == 16.0


def test_mit_wire_torque_limit_nero_default_below_111_is_conservative():
  # Below 1.11 the DEFAULT driver has per-joint limits; return the +/-8 floor.
  nero = agilex_interface.ArmType.NERO
  assert agilex_control.mit_wire_torque_limit("1.10", nero) == 8.0


def test_mit_wire_torque_limit_defaults_to_8_when_unknown():
  # Unknown or unparsable firmware falls back to the smaller (safer) span.
  assert agilex_control.mit_wire_torque_limit(None) == 8.0
  assert agilex_control.mit_wire_torque_limit("not-a-version") == 8.0


def test_mit_kp_scale_verified_nero_only():
  nero = agilex_interface.ArmType.NERO
  scale = agilex_control.mit_kp_scale("1.21", nero)
  assert scale == pytest.approx(
      (28.354, 28.370, 12.610, 12.592, 3.514, 4.315, 3.274), abs=1e-3
  )
  assert agilex_control.mit_kp_scale("1.11", nero) == scale
  assert agilex_control.mit_kp_scale("1.10", nero) is None
  assert agilex_control.mit_kp_scale(None, nero) is None
  assert agilex_control.mit_kp_scale("1.8.post8") is None
  assert agilex_control.mit_kp_scale("1.21") is None


def test_command_torques_nero_below_cap_stays_pure_torque():
  arm = _FakeArm(
      arm_type=agilex_interface.ArmType.NERO, firmware_version="1.21"
  )
  controller = agilex_control.MitJointPositionController(
      arm, kp_gains=30.0, kd_gains=0.8
  )
  torques = [0.0, -13.96, 0.06, -4.47, 0.0, 0.01, -0.57]
  controller.command_torques(torques)
  assert not arm.position_cmds
  assert arm.torque_cmds == list(enumerate(torques))


def test_command_torques_nero_overflow_routes_excess_to_virtual_spring():
  arm = _FakeArm(
      arm_type=agilex_interface.ArmType.NERO, firmware_version="1.21"
  )
  arm.positions = [0.0, 1.5, 0.0, 0.0, 0.0, 0.0, 0.0]
  controller = agilex_control.MitJointPositionController(
      arm, kp_gains=30.0, kd_gains=0.8
  )
  torques = [0.0, -20.5, 0.1, -7.8, 0.0, 0.0, -1.2]
  controller.command_torques(torques)

  assert len(arm.position_cmds) == 1
  ji, pos, kp, kd, t_ff, vel = arm.position_cmds[0]
  assert ji == 1
  assert kd == 0.0
  assert vel == 0.0
  assert t_ff == -16.0
  kp_scale = agilex_control.mit_kp_scale("1.21", agilex_interface.ArmType.NERO)
  assert kp_scale is not None
  realized = kp * kp_scale[1] * (pos - arm.positions[1]) + t_ff
  assert realized == pytest.approx(-20.5)
  assert [j for j, _ in arm.torque_cmds] == [0, 2, 3, 4, 5, 6]


def test_command_torques_unverified_arm_does_not_overflow():
  arm = _FakeArm(
      arm_type=agilex_interface.ArmType.PIPER, firmware_version="1.8.post8"
  )
  controller = agilex_control.MitJointPositionController(
      arm, kp_gains=5.0, kd_gains=0.8
  )
  controller.command_torques([0.0, -20.5, 0.0, 0.0, 0.0, 0.0])
  assert not arm.position_cmds
  assert arm.torque_cmds[1] == (1, -20.5)


def test_command_joints_nero_overflow_shifts_position_exactly():
  arm = _FakeArm(
      arm_type=agilex_interface.ArmType.NERO, firmware_version="1.21"
  )
  arm.positions = [0.0, 1.2, 0.0, 0.0, 0.0, 0.0, 0.0]
  kp_gains = [30.0, 30.0, 50.0, 75.0, 125.0, 75.0, 40.0]
  controller = agilex_control.MitJointPositionController(
      arm, kp_gains=kp_gains, kd_gains=0.8
  )
  target = [0.0, 1.25, 0.0, 0.0, 0.0, 0.0, 0.0]
  torques_ff = [0.0, -20.5, 0.0, -5.0, 0.0, 0.0, 0.0]
  controller.command_joints(target, torques_ff=torques_ff)

  kp_scale = agilex_control.mit_kp_scale("1.21", agilex_interface.ArmType.NERO)
  assert kp_scale is not None
  ji, pos, kp, kd, t_ff, _ = arm.position_cmds[1]
  assert (ji, kp, kd, t_ff) == (1, 30.0, 0.8, -16.0)
  expected_tau = 30.0 * kp_scale[1] * (target[1] - arm.positions[1]) + (-20.5)
  realized_tau = kp * kp_scale[1] * (pos - arm.positions[1]) + t_ff
  assert realized_tau == pytest.approx(expected_tau)
  assert arm.position_cmds[3] == (3, 0.0, 75.0, 0.8, -5.0, 0.0)


def test_command_joints_nero_zero_kp_overflow_uses_virtual_spring():
  arm = _FakeArm(
      arm_type=agilex_interface.ArmType.NERO, firmware_version="1.21"
  )
  arm.positions = [0.0, 1.4, 0.0, 0.0, 0.0, 0.0, 0.0]
  controller = agilex_control.MitJointPositionController(
      arm, kp_gains=30.0, kd_gains=0.8
  )
  kp_gains = [30.0, 0.0, 50.0, 75.0, 125.0, 75.0, 40.0]
  controller.command_joints(
      arm.positions,
      kp_gains=kp_gains,
      torques_ff=[0.0, -20.5, 0.0, 0.0, 0.0, 0.0, 0.0],
  )
  ji, pos, kp, _, t_ff, _ = arm.position_cmds[1]
  assert ji == 1
  assert kp > 0.0
  assert t_ff == -16.0
  kp_scale = agilex_control.mit_kp_scale("1.21", agilex_interface.ArmType.NERO)
  assert kp_scale is not None
  assert kp * kp_scale[1] * (pos - arm.positions[1]) + t_ff == pytest.approx(
      -20.5
  )


def test_command_torques_nero_overflow_clips_offset_to_joint_limits():
  arm = _FakeArm(
      limits={"min": [-1.5] * 7, "max": [1.5] * 7},
      arm_type=agilex_interface.ArmType.NERO,
      firmware_version="1.21",
  )
  arm.positions = [0.0, -1.5, 0.0, 0.0, 0.0, 0.0, 0.0]
  controller = agilex_control.MitJointPositionController(
      arm, kp_gains=30.0, kd_gains=0.8
  )
  controller.command_torques([0.0, -25.0, 0.0, 0.0, 0.0, 0.0, 0.0])
  assert len(arm.position_cmds) == 1
  assert arm.position_cmds[0][1] == -1.5
