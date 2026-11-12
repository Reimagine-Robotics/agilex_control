# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Initial port over from `piper_control`.
- `CalibratedArmInterface`: per-joint software calibration offsets applied on read
  and command (`calibrated = raw − offset`).
- CAN-error reporting via a callback (`can_error_logging.install(handler)`).
- `get_timestamped_joint_positions()`: joint positions together with the CAN
  receive time of that feedback, read from one message so the two always match.
- `get_timestamped_motor_states()` and `get_timestamped_gripper_state()`: joint
  velocities and torques, and the gripper opening and force, together with the
  CAN receive time of their feedback. `get_joint_velocities()`,
  `get_joint_torques()` and `get_gripper_state()` read through them.
- `zero_j6(..., go_to_rest=False)`: a successful J6 firmware zero leaves the arm
  holding where it is, instead of moving it to rest and relaxing it.
- `zero_j6(..., should_abort=...)`: a callable polled throughout that ends the
  zeroing early, moving the arm to rest and relaxing it without enabling it
  again.

### Changed

- `GravityCompensationModel` takes a compiled `mujoco.MjModel`, so callers
  that build their model in memory no longer need an XML file on disk.
  `GravityCompensationModel.from_xml_path(model_path)` loads an MJCF file as
  the constructor used to.

### Fixed

- `zero_j6` waits for j6 to settle at its stop and retargets every joint where
  it is before re-enabling j6, so j6 no longer jerks toward its pre-calibration
  target when it re-energises.
- `MitJointPositionController.command_joints` holds a joint that is already past
  a joint limit where it is, instead of clipping it to the limit at full
  stiffness, which snapped it there in one tick. It never commands a joint
  further past a limit than it already is.
