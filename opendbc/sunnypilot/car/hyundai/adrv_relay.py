"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

# Watchdog for the ADAS ECU (ADRV) steering relay on LKA-steer CAN-FD cars.
#
# On these cars openpilot's LKAS_ALT (0x110) goes out on A-CAN and the ADRV re-transmits it to the MDPS as LFA_ALT
# (0xCB) on E-CAN. The MDPS only listens to 0xCB. On the 2026 Palisade (LX3) the ADRV stops relaying and substitutes its
# own request as soon as stock ACC engages (route 69fb86b6677ce882/00000018--30cfc70d81: 0xCB angle diverged from ours
# by 3-8 deg and its gain sat at 0.0-0.4 while we sent 0.85, and the MDPS followed 0xCB to 0.44 deg).
#
# The relay is not a byte copy: the ADRV clamps the angle to +/-176.7 deg and slews it at ~200 deg/s (route
# 69fb86b6677ce882/0000001b--e709e280e9, 143.2-143.6 s and 257.3-257.6 s: 0xCB unwound at 210 and 200 deg/s while our
# command moved at 250-500 deg/s). So 0xCB is compared against a model of the relay, not against the raw command:
#   model = clamp(cmd, +/-RELAY_ANGLE_MAX) followed by a RELAY_SLEW_DEG_S rate limit, tracking 0xCB while inactive
# With that model the faithful relay stays within ~0.5 deg (1.4 deg peaks).
#
# While the driver overrides (steeringPressed) the MDPS follows the driver whatever 0xCB says, and our command can run
# far from the wheel; a mismatch there carries no information, so the comparison is skipped, plus PRESSED_GRACE_FRAMES
# after release for the relay to catch up. Both false trips on route 0000001b were inside or right after an override.
#
# Thresholds:
#   GAIN_TOL   0.10   > 7x the relay's worst-case step (0.014), < half of the smallest substitution gap seen (0.2)
#   ANGLE_TOL  2.0 deg plus 0.03 s of the model's own rate (one to three frames of relay latency)
#   PERSIST    30 frames (0.3 s at 100 Hz): the substitution lasted 20+ s
#   GAIN_ONLY_PERSIST 90 frames (0.9 s) when only the gain disagrees and the angle is still tracking. That is what a
#              clean handback looks like: on route 69fb86b6677ce882/0000007a--e0bfdd25dc, after the stock system was
#              switched off, its gain decayed from 0.34 to 0 while ours ramped up from 0 at +0.004/frame, and the two
#              crossed over 26 frames - four frames short of tripping. Real substitutions run for tens of seconds, so
#              they still trip, 0.6 s later than before. An angle divergence keeps the 30 frame threshold.
#   HOLD       500 frames (5 s): once tripped, lateral is dropped, which makes the relay agree again immediately; the
#              hold stops the fault from clearing and re-arming every 0.3 s. The hold only runs down once the relay is
#              genuinely idle (see IDLE_GAIN_TOL): on route 69fb86b6677ce882/0000005e--ef39be0c84 the ADRV held 0xCB
#              active with its own 0.4-0.6 gain for minutes after our lateral dropped, and a plain 5 s release re-armed
#              openpilot into a fight it cannot win 12 times, each time with a full-screen takeover alert.
GAIN_TOL = 0.10
ANGLE_TOL_DEG = 2.0
ANGLE_RATE_TOL_S = 0.03
RELAY_ANGLE_MAX = 176.7
RELAY_SLEW_DEG_S = 250.0
IDLE_GAIN_TOL = 0.05  # 0xCB rests at gain 0.0 when the ADRV is not steering; well below the 0.2 smallest seen in use
PRESSED_GRACE_FRAMES = 50
PERSIST_FRAMES = 30
GAIN_ONLY_PERSIST_FRAMES = 90
HOLD_FRAMES = 500
DT = 0.01


class AdrvRelayWatchdog:
  def __init__(self):
    self.mismatch_frames = 0
    self.hold_frames = 0
    self.grace_frames = 0
    self.model_angle = 0.0
    self.mismatch = False
    self.gain_only_frames = 0
    self.relay_idle = True

  @property
  def fault(self) -> bool:
    return self.hold_frames > 0

  def update(self, cmd_angle: float, cmd_gain: float, cmd_active: bool,
             relay_angle: float, relay_gain: float, relay_active: bool, steering_pressed: bool = False) -> bool:
    """One 100 Hz step. Returns True while the relay fault is asserted."""
    # relay model: what a faithful ADRV would be putting on 0xCB right now
    if cmd_active:
      target = max(-RELAY_ANGLE_MAX, min(RELAY_ANGLE_MAX, cmd_angle))
      step = RELAY_SLEW_DEG_S * DT
      prev = self.model_angle
      self.model_angle = prev + max(-step, min(step, target - prev))
      model_rate = abs(self.model_angle - prev) / DT
    else:
      # while we are inactive the relay carries whatever the ADRV rests at; start the model from there on re-engage
      self.model_angle = relay_angle
      model_rate = 0.0

    in_override = steering_pressed or self.grace_frames > 0
    if steering_pressed:
      self.grace_frames = PRESSED_GRACE_FRAMES
    elif self.grace_frames > 0:
      self.grace_frames -= 1

    if cmd_active and not in_override:
      gain_mismatch = abs(cmd_gain - relay_gain) > GAIN_TOL
      angle_mismatch = abs(self.model_angle - relay_angle) > ANGLE_TOL_DEG + ANGLE_RATE_TOL_S * model_rate
      self.mismatch = (not relay_active) or gain_mismatch or angle_mismatch
      gain_only = self.mismatch and relay_active and gain_mismatch and not angle_mismatch
    else:
      self.mismatch = False
      gain_only = False

    # the relay has let go when it is inactive, or active but carrying no torque-reduction gain of its own
    self.relay_idle = (not relay_active) or (relay_gain <= IDLE_GAIN_TOL)

    self.mismatch_frames = self.mismatch_frames + 1 if self.mismatch else 0
    self.gain_only_frames = self.gain_only_frames + 1 if gain_only else 0
    # only the longer threshold if every frame of this run has been gain-only; one frame of angle divergence puts the
    # whole run back on PERSIST_FRAMES
    persist = GAIN_ONLY_PERSIST_FRAMES if self.gain_only_frames == self.mismatch_frames else PERSIST_FRAMES
    if self.mismatch_frames >= persist:
      self.hold_frames = HOLD_FRAMES
    elif self.hold_frames > 0 and self.relay_idle:
      # only let the fault clear once whoever took the relay has released it, so lateral re-arms into an idle relay
      # instead of into the stock system's own request
      self.hold_frames -= 1

    return self.fault


# What the relay can carry, and what openpilot does at its edge (2026 Palisade LX3).
#
# The ADRV clamps the angle it relays at +/-176.7 deg and slews it at about 220 deg/s. On route
# 69fb86b6677ce882/00000299--c36a67ba8e the car twice set off from a stop with the wheel turned well past that (-309
# and -217 deg at 1244.7 and 1606.3 s). Lateral activated as the car started to roll, the command unwound toward
# centre at 500 deg/s, the relay went to its clamp and then followed at 221 deg/s, 50-100 deg behind, and the watchdog
# above raised steerFaultTemporary after 0.3 s: "TAKE CONTROL IMMEDIATELY", MADS disabled, LFA press needed.
#
# So past the relay's range the driver steers, and nothing is faulted or disengaged:
#   - while the wheel is beyond RANGE_HOLD_ENTER_DEG the controller sends the same inactive frames it sends when
#     lateral is off (measured angle, zero gain). MADS and openpilot stay engaged.
#   - once it is back inside RANGE_HOLD_EXIT_DEG the controller starts again from the measured angle, with the gain
#     ramping up from zero as on any activation.
#   - openpilot itself never commands past CMD_MAX_DEG, 3 deg short of the hold, so its own steering does not carry the
#     wheel into the hold unless the wheel overshoots the command by more than that. If it does, the hold only ends
#     inside RANGE_HOLD_EXIT_DEG, 10 deg further in, so the two cannot chatter.
#   - the command moves at most CMD_SLEW_DEG_FRAME per 10 ms frame (200 deg/s), under what the relay was measured to
#     follow, so the relay is never left behind. Above ~14 mph the lateral jerk limit is already tighter than this.
CMD_MAX_DEG = 172.0
RANGE_HOLD_ENTER_DEG = 175.0
RANGE_HOLD_EXIT_DEG = 165.0
CMD_SLEW_DEG_FRAME = 2.0


class RelayRangeHold:
  def __init__(self):
    self.hold = False

  def update(self, steering_angle_deg: float) -> bool:
    angle = abs(steering_angle_deg)
    if angle > RANGE_HOLD_ENTER_DEG:
      self.hold = True
    elif angle < RANGE_HOLD_EXIT_DEG:
      self.hold = False
    return self.hold


def limit_relay_command(apply_angle: float, apply_angle_last: float) -> float:
  """Clamp an angle command to what the relay carries and can follow from the last one sent."""
  target = max(-CMD_MAX_DEG, min(CMD_MAX_DEG, apply_angle))
  return apply_angle_last + max(-CMD_SLEW_DEG_FRAME, min(CMD_SLEW_DEG_FRAME, target - apply_angle_last))
