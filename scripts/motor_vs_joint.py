"""Drive one joint to its limits, printing get_motor_states next to get_joint_angles.

pyAgxArm only (no agilex_control wrappers). Connects, ENABLES the arm (a Nero in
CAN control mode only reports feedback while enabled), then with move_j sends
the chosen joint (default j6) to its min limit, its max limit, and back to its
start, holding every other joint where it was. Throughout, it prints the joint
angle and motor position (with their difference, velocity, torque and the arm's
reported mode) and at the end, or on Ctrl-C, a per-joint summary of
(motor position - joint angle), split by mode.

The arm is left ENABLED on exit (disabling a Nero lets it drop); pass
--disable_on_exit to disable it, supporting the arm first.

The CAN port must already be up.

To run:
python3 scripts/motor_vs_joint.py --arm_type nero [--can_port can0] [--joint 6]
    [--speed 20] [--rate 10]
"""

import argparse
import math
import time
from typing import Any

import pyAgxArm

# pyAgxArm's overloads want Literal robot/firmware args; ours are runtime strs.
_make_config: Any = pyAgxArm.create_agx_arm_config

# get_arm_status().msg.ctrl_mode values (pyAgxArm Piper docs).
_CTRL_MODES = {
  0: "standby",
  1: "can",
  2: "teaching",
  3: "ethernet",
  4: "wifi",
  5: "remote",
  6: "linkage_teaching",
  7: "offline_trajectory",
}

# get_arm_status().msg.mode_feedback values. MIT is 4 on Piper firmware below
# v188 and 6 from v188 on, so 4 and 6 both get an "MIT?" hint.
_MOTION_MODES = {
  0: "move_p",
  1: "move_j",
  2: "move_l",
  3: "move_c",
  4: "move_mit?",
  5: "move_cpv",
  6: "move_mit?",
}

_ARM_MODELS = {
  "piper": pyAgxArm.ArmModel.PIPER,
  "piper_h": pyAgxArm.ArmModel.PIPER_H,
  "piper_x": pyAgxArm.ArmModel.PIPER_X,
  "piper_l": pyAgxArm.ArmModel.PIPER_L,
  "nero": pyAgxArm.ArmModel.NERO,
}

# A move counts as reached within this distance of the target (rad).
_REACHED_TOL = 0.01


def mode_label(arm) -> str:
  """Names the arm's reported control/motion mode, with the raw values."""
  status = arm.get_arm_status()
  if status is None:
    return "mode unknown (no status feedback)"
  ctrl = getattr(status.msg, "ctrl_mode", None)
  motion = getattr(status.msg, "mode_feedback", None)
  arm_status = getattr(status.msg, "arm_status", None)
  return (
    f"ctrl_mode {_CTRL_MODES.get(ctrl, '?')}({ctrl})"
    f"  motion {_MOTION_MODES.get(motion, '?')}({motion})"
    f"  arm_status {arm_status}"
  )


def enable(arm, timeout: float) -> None:
  deadline = time.time() + timeout
  while not arm.enable():
    if time.time() >= deadline:
      raise TimeoutError("Timed out enabling the arm.")
    time.sleep(0.1)


def connect(robot: str, can_port: str, timeout: float):
  """Enables the arm and connects with the driver matching its firmware."""
  arm = pyAgxArm.AgxArmFactory.create_arm(
    _make_config(robot=robot, firmeware_version="default", channel=can_port)
  )
  arm.connect()
  try:
    # A Nero in CAN mode stays silent until enabled; AgileX's
    # detect_nero_series demo enables inside its firmware wait loop.
    deadline = time.time() + timeout
    firmware = arm.get_firmware()
    while firmware is None:
      if time.time() >= deadline:
        raise TimeoutError(f"Timed out waiting for firmware on {can_port}.")
      arm.enable()
      print("waiting for firmware...")
      time.sleep(1.0)
      firmware = arm.get_firmware()
  except BaseException:
    arm.disconnect()
    raise
  profile = pyAgxArm.resolve_firmware_profile(
    robot, firmware["software_version"]
  )
  print(f"firmware {firmware['software_version']} -> driver {profile!r}")
  if profile != "default":
    arm.disconnect()
    arm = pyAgxArm.AgxArmFactory.create_arm(
      _make_config(robot=robot, firmeware_version=profile, channel=can_port)
    )
    arm.connect()
  try:
    enable(arm, timeout=5.0)
  except BaseException:
    arm.disconnect()
    raise
  print("arm enabled")
  return arm


class _Stats:
  """Running mean / RMS / max-abs of a scalar."""

  def __init__(self):
    self.n = 0
    self.total = 0.0
    self.sq = 0.0
    self.max_abs = 0.0

  def add(self, x: float) -> None:
    self.n += 1
    self.total += x
    self.sq += x * x
    self.max_abs = max(self.max_abs, abs(x))

  def __str__(self) -> str:
    if not self.n:
      return "n/a"
    return (
      f"mean {self.total / self.n:+.5f}  rms {math.sqrt(self.sq / self.n):.5f}"
      f"  max|.| {self.max_abs:.5f}"
    )


class Monitor:
  """Reads and prints both feedback streams, accumulating per-mode stats."""

  def __init__(self, arm):
    self.arm = arm
    self.n = arm.joint_nums
    # Per-joint diff stats, keyed by (ctrl mode, motion mode).
    self.diffs: dict[str, list[_Stats]] = {}
    self.hz = ""

  def sample(self, tag: str = "") -> list[float] | None:
    """Prints one reading; returns the joint angles, or None if no feedback."""
    ja = self.arm.get_joint_angles()
    ms = [self.arm.get_motor_states(i) for i in range(1, self.n + 1)]
    if ja is None or any(m is None for m in ms):
      print("waiting for feedback...")
      return None
    self.hz = f"joint_angles {ja.hz:.0f} Hz, motor_states " + ", ".join(
      f"j{i + 1} {m.hz:.0f}" for i, m in enumerate(ms)
    )
    label = mode_label(self.arm)
    # The summary groups by mode only; drop arm_status from the key.
    mode_stats = self.diffs.setdefault(
      label.split("  arm_status")[0], [_Stats() for _ in range(self.n)]
    )
    print(f"--- {time.strftime('%H:%M:%S')}  {tag}  {label}")
    for i, m in enumerate(ms):
      joint = ja.msg[i]
      motor = m.msg.position
      mode_stats[i].add(motor - joint)
      print(
        f"j{i + 1}: joint {joint:+.4f}  motor {motor:+.4f}"
        f"  diff {motor - joint:+.5f}"
        f"  vel {m.msg.velocity:+.4f}  torque {m.msg.torque:+.4f}"
      )
    return list(ja.msg)

  def summary(self) -> None:
    print("\n=== summary ===")
    if self.hz:
      print(f"feedback rates (latest): {self.hz}")
    for mode, stats in self.diffs.items():
      print(f"\n[{mode}] {stats[0].n} samples")
      print("motor position - joint angle (rad):")
      for i, d in enumerate(stats):
        print(f"  j{i + 1}: {d}")


def joint_limits(arm, robot: str, joint: int) -> tuple[float, float]:
  """The joint's limits: the arm's own, narrowed to pyAgxArm's move_j clamp."""
  # move_j clamps targets to these config limits (when limits are enabled).
  cfg = _make_config(robot=robot).get("joint_limits", {}).get(f"joint{joint}")
  lim = arm.get_joint_angle_vel_limits(joint)
  if lim is not None:
    arm_min, arm_max = lim.msg.min_angle_limit, lim.msg.max_angle_limit
    print(f"j{joint} limits reported by arm: [{arm_min:+.4f}, {arm_max:+.4f}]")
  else:
    arm_min, arm_max = -math.inf, math.inf
    print(f"j{joint} limits: no reply from arm")
  if cfg is not None:
    print(f"j{joint} pyAgxArm move_j clamp: [{cfg[0]:+.4f}, {cfg[1]:+.4f}]")
    lo, hi = max(arm_min, cfg[0]), min(arm_max, cfg[1])
  else:
    lo, hi = arm_min, arm_max
  if not (math.isfinite(lo) and math.isfinite(hi)):
    raise RuntimeError(f"Could not determine j{joint} limits.")
  return lo, hi


def move_joint(
  arm,
  monitor: Monitor,
  base: list[float],
  joint: int,
  target: float,
  rate: float,
  timeout: float,
) -> None:
  """Sends one move_j and prints feedback until reached or timed out."""
  goal = list(base)
  goal[joint - 1] = target
  tag = f"-> j{joint} {target:+.4f}"
  print(f"\n=== moving j{joint} to {target:+.4f} rad ===")
  arm.move_j(goal)
  deadline = time.time() + timeout
  while True:
    angles = monitor.sample(tag)
    if angles is not None and abs(angles[joint - 1] - target) < _REACHED_TOL:
      print(f"reached j{joint} {target:+.4f}")
      break
    if time.time() >= deadline:
      now = "n/a" if angles is None else f"{angles[joint - 1]:+.4f}"
      print(f"TIMEOUT: j{joint} at {now}, target {target:+.4f}")
      break
    time.sleep(1.0 / rate)
  # Hold briefly at the target so the summary sees the settled readings.
  hold_until = time.time() + 1.0
  while time.time() < hold_until:
    monitor.sample(tag + " (hold)")
    time.sleep(1.0 / rate)


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--arm_type", default="nero", choices=list(_ARM_MODELS))
  parser.add_argument("--can_port", default="can0")
  parser.add_argument("--joint", type=int, default=6, help="1-based joint")
  parser.add_argument("--speed", type=int, default=20, help="speed percent")
  parser.add_argument("--rate", type=float, default=10.0, help="print Hz")
  parser.add_argument(
    "--move_timeout", type=float, default=20.0, help="seconds per move"
  )
  parser.add_argument(
    "--disable_on_exit",
    action="store_true",
    help="disable the arm on exit (it will go limp; support it)",
  )
  args = parser.parse_args()
  robot = _ARM_MODELS[args.arm_type]

  input(
    f"WARNING: the arm will be ENABLED and j{args.joint} will move to both of"
    " its limits. Clear the workspace, then press Enter to continue..."
  )
  arm = connect(robot, args.can_port, timeout=15.0)
  monitor = Monitor(arm)
  try:
    if not 1 <= args.joint <= arm.joint_nums:
      raise ValueError(f"--joint must be in 1..{arm.joint_nums}")
    deadline = time.time() + 5.0
    while (base := monitor.sample("start")) is None:
      if time.time() >= deadline:
        raise TimeoutError("No joint/motor feedback after enabling.")
      time.sleep(0.1)
    lo, hi = joint_limits(arm, robot, args.joint)
    print(f"sweeping j{args.joint} over [{lo:+.4f}, {hi:+.4f}] rad")
    arm.set_speed_percent(args.speed)

    start = base[args.joint - 1]
    for target in (lo, hi, start):
      move_joint(
        arm, monitor, base, args.joint, target, args.rate, args.move_timeout
      )
  except KeyboardInterrupt:
    print("\ninterrupted")
  finally:
    monitor.summary()
    try:
      if args.disable_on_exit:
        print("disabling arm. WARNING: it will go limp.")
        arm.disable()
      else:
        print("leaving the arm ENABLED")
    finally:
      arm.disconnect()


if __name__ == "__main__":
  main()
