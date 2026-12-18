import unittest

from opendbc.car import structs
from opendbc.sunnypilot.car.hyundai.adrv_relay import (RelayRangeHold, limit_relay_command, RELAY_ANGLE_MAX, CMD_MAX_DEG,
                                                       RANGE_HOLD_ENTER_DEG, RANGE_HOLD_EXIT_DEG, CMD_SLEW_DEG_FRAME)

MEASURED_RELAY_SLEW_DEG_FRAME = 2.21  # route 69fb86b6677ce882/00000299--c36a67ba8e, 1245.0-1245.3 s


class TestRelayRangeHold(unittest.TestCase):
  def test_thresholds_are_ordered_inside_the_relay_clamp(self):
    # openpilot's own command limit is short of the hold, the hold releases well inside it so the two cannot chatter,
    # the hold starts before the relay's clamp, and the command slews slower than the relay was measured to follow
    self.assertEqual(CMD_MAX_DEG, 172.0)
    self.assertEqual(RANGE_HOLD_ENTER_DEG, 175.0)
    self.assertLess(CMD_MAX_DEG, RANGE_HOLD_ENTER_DEG)
    self.assertLessEqual(RANGE_HOLD_EXIT_DEG, CMD_MAX_DEG)
    self.assertGreaterEqual(RANGE_HOLD_ENTER_DEG - RANGE_HOLD_EXIT_DEG, 5.0)
    self.assertLess(RANGE_HOLD_ENTER_DEG, RELAY_ANGLE_MAX)
    self.assertLess(CMD_SLEW_DEG_FRAME, MEASURED_RELAY_SLEW_DEG_FRAME)

  def test_hold_with_hysteresis_both_directions(self):
    for sign in (1, -1):
      h = RelayRangeHold()
      self.assertFalse(h.update(sign * 100.0))
      self.assertFalse(h.update(sign * RANGE_HOLD_ENTER_DEG))          # at the threshold is still in range
      self.assertTrue(h.update(sign * (RANGE_HOLD_ENTER_DEG + 0.1)))
      self.assertTrue(h.update(sign * 309.0))
      self.assertTrue(h.update(sign * 170.0))                          # between the thresholds: stays held
      self.assertTrue(h.update(sign * RANGE_HOLD_EXIT_DEG))
      self.assertFalse(h.update(sign * (RANGE_HOLD_EXIT_DEG - 0.1)))
      self.assertFalse(h.update(sign * 170.0))                         # between the thresholds: stays released

  def test_command_is_clamped_and_slewed(self):
    self.assertEqual(limit_relay_command(10.5, 10.0), 10.5)
    self.assertEqual(limit_relay_command(50.0, 10.0), 10.0 + CMD_SLEW_DEG_FRAME)
    self.assertEqual(limit_relay_command(-50.0, 10.0), 10.0 - CMD_SLEW_DEG_FRAME)
    self.assertEqual(limit_relay_command(200.0, CMD_MAX_DEG - 0.5), CMD_MAX_DEG)
    self.assertEqual(limit_relay_command(-200.0, -CMD_MAX_DEG + 0.5), -CMD_MAX_DEG)
    # starting between the command limit and the hold threshold, it walks back to the limit instead of jumping
    self.assertEqual(limit_relay_command(174.5, 174.5), 174.5 - CMD_SLEW_DEG_FRAME)
    self.assertEqual(limit_relay_command(174.5, 173.0), CMD_MAX_DEG)

  def test_command_never_outruns_the_relay(self):
    last = -160.0
    for _ in range(200):
      new = limit_relay_command(0.0, last)
      self.assertLessEqual(abs(new - last), CMD_SLEW_DEG_FRAME + 1e-9)
      last = new
    self.assertEqual(last, 0.0)


class TestRelayRangeHoldOnTheCar(unittest.TestCase):
  """the whole chain: wheel angle from the car and openpilot's lateral request -> the LKAS_ALT frame we send"""
  def setUp(self):
    from opendbc.car.hyundai.interface import CarInterface
    from opendbc.car.hyundai.values import CAR, HyundaiFlags
    CP = CarInterface.get_non_essential_params(CAR.HYUNDAI_PALISADE_LX3)
    CP.flags |= (HyundaiFlags.CANFD_LKA_STEER_MSG | HyundaiFlags.CANFD_LKA_STEER_MSG_ALT).value
    self.CI = CarInterface(CP, CarInterface.get_non_essential_params_sp(CP, CAR.HYUNDAI_PALISADE_LX3))

  def _step(self, wheel_deg, desired_deg, lat_active=True, v_ego=1.0):
    CC = structs.CarControl()
    CC.latActive = lat_active
    CC.actuators.steeringAngleDeg = desired_deg
    CC_SP = structs.CarControlSP()
    CC_SP.mads.enabled = True
    self.CI.update([])  # no CAN data, so set the car-side inputs by hand afterwards
    self.CI.CS.out.steeringAngleDeg = wheel_deg
    self.CI.CS.out.vEgo = v_ego
    self.CI.CS.out.vEgoRaw = v_ego
    _, can_sends = self.CI.apply(CC.as_reader(), CC_SP, 0)
    lkas = [m for m in can_sends if m[0] == 0x110]
    self.assertEqual(len(lkas), 1)
    d = lkas[0][1]
    angle = (d[11] << 6) | (d[10] >> 2)
    angle = (angle - 16384 if angle >= 8192 else angle) * 0.1
    return {"angle": angle, "gain": d[12] * 0.004, "active": ((d[9] >> 4) & 0x3) == 2}

  def test_setting_off_with_the_wheel_past_the_range_is_left_to_the_driver(self):
    # route 00000299 at 1244.7 s: lateral goes active as the car starts to roll with the wheel at -309 deg
    for wheel in (-309.0, -300.0, -250.0, -200.0, -176.0, -166.0):
      out = self._step(wheel, 0.0)
      self.assertFalse(out["active"], wheel)
      self.assertEqual(out["gain"], 0.0, wheel)
      self.assertAlmostEqual(out["angle"], wheel, delta=0.11, msg=wheel)   # the inactive frame tracks the wheel
      self.assertFalse(self.CI.CS.op_lat_cmd[2])                           # so the relay watchdog is not armed

  def test_takes_over_by_itself_once_back_in_range(self):
    for wheel in (-309.0, -200.0, -166.0):
      self._step(wheel, 0.0)
    wheel = -164.0
    out = self._step(wheel, 0.0)
    last = out["angle"]
    self.assertLessEqual(abs(last - wheel), CMD_SLEW_DEG_FRAME + 0.11)     # starts from where the wheel is
    gains, active = [out["gain"]], [out["active"]]
    for _ in range(60):
      out = self._step(wheel, 0.0)
      self.assertLessEqual(abs(out["angle"] - last), CMD_SLEW_DEG_FRAME + 0.11)
      self.assertGreater(out["angle"], last - 1e-6)                        # moving toward the request, never back out
      last = out["angle"]
      gains.append(out["gain"])
      active.append(out["active"])
    self.assertTrue(all(active[1:]))
    self.assertEqual(gains, sorted(gains))                                 # authority ramps up from zero, no step
    self.assertLess(gains[1], 0.02)
    self.assertGreater(gains[-1], 0.1)

  def test_openpilot_never_commands_past_its_limit(self):
    wheel = 150.0
    self._step(wheel, 150.0, lat_active=False)
    angles = []
    for _ in range(40):
      out = self._step(wheel, 300.0)
      angles.append(out["angle"])
      self.assertTrue(out["active"] or out["gain"] == 0.0)
    self.assertLessEqual(max(angles), CMD_MAX_DEG + 0.11)
    self.assertAlmostEqual(angles[-1], CMD_MAX_DEG, delta=0.11)

  def test_openpilot_steers_between_the_release_threshold_and_its_limit(self):
    # 165-172 deg is openpilot's to steer when it got there itself (not held): it must stay active and follow
    self._step(160.0, 160.0, lat_active=False)
    for wheel in (160.0, 164.0, 168.0, 171.0, 172.0, 174.0):
      out = self._step(wheel, 172.0)
      self.assertTrue(out["active"], wheel)
      self.assertLessEqual(out["angle"], CMD_MAX_DEG + 0.11)
    # after a hold, though, it only comes back inside the release threshold
    self.assertFalse(self._step(176.0, 172.0)["active"])
    self.assertFalse(self._step(170.0, 172.0)["active"])
    self.assertFalse(self._step(165.5, 172.0)["active"])
    self.assertLess(self._step(164.5, 172.0)["gain"], 0.02)
    self.assertTrue(self._step(164.5, 172.0)["active"])

  def test_driver_turning_past_the_range_mid_drive_hands_over_without_a_fault(self):
    self._step(100.0, 100.0, lat_active=False)
    for _ in range(20):
      self._step(100.0, 100.0)
    self.assertTrue(self._step(100.0, 100.0)["active"])
    out = self._step(180.0, 100.0)                                         # driver cranks past the range
    self.assertFalse(out["active"])
    self.assertEqual(out["gain"], 0.0)
    self.assertFalse(self.CI.CS.adrv_relay_watchdog.fault)

  def test_in_range_driving_is_untouched_at_speed(self):
    # at 30 mph the lateral jerk limit is already far tighter than the relay slew cap
    self._step(2.0, 2.0, lat_active=False, v_ego=13.4)
    last = 2.0
    for _ in range(30):
      out = self._step(2.0, 5.0, v_ego=13.4)
      self.assertLess(abs(out["angle"] - last), 1.0)
      last = out["angle"]
    self.assertAlmostEqual(last, 5.0, delta=0.11)


if __name__ == "__main__":
  unittest.main()
