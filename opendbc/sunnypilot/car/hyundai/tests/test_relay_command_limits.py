import unittest

from opendbc.car import structs
from opendbc.sunnypilot.car.hyundai import adrv_relay
from opendbc.sunnypilot.car.hyundai.adrv_relay import AdrvRelayWatchdog, limit_relay_command, RELAY_ANGLE_MAX, CMD_MAX_DEG, CMD_SLEW_DEG_FRAME

MEASURED_RELAY_SLEW_DEG_FRAME = 2.21  # route 69fb86b6677ce882/00000299--c36a67ba8e, 1245.0-1245.3 s


class TestRelayCommandLimits(unittest.TestCase):
  def test_limits_sit_inside_what_the_relay_does(self):
    self.assertEqual(CMD_MAX_DEG, 172.0)
    self.assertLess(CMD_MAX_DEG, RELAY_ANGLE_MAX)
    self.assertLess(CMD_SLEW_DEG_FRAME, MEASURED_RELAY_SLEW_DEG_FRAME)

  def test_there_is_no_hand_over_to_the_driver(self):
    # tried on 2026-12-18 and removed: it silenced openpilot in most ordinary corners (route 0000029b)
    self.assertFalse(hasattr(adrv_relay, "RelayRangeHold"))

  def test_command_is_clamped_and_slewed(self):
    self.assertEqual(limit_relay_command(10.5, 10.0), 10.5)
    self.assertEqual(limit_relay_command(50.0, 10.0), 10.0 + CMD_SLEW_DEG_FRAME)
    self.assertEqual(limit_relay_command(-50.0, 10.0), 10.0 - CMD_SLEW_DEG_FRAME)
    self.assertEqual(limit_relay_command(200.0, CMD_MAX_DEG - 0.5), CMD_MAX_DEG)
    self.assertEqual(limit_relay_command(-200.0, -CMD_MAX_DEG + 0.5), -CMD_MAX_DEG)
    # starting beyond the limit (wheel turned far when lateral activates), it walks in instead of jumping
    self.assertEqual(limit_relay_command(0.0, -309.0), -309.0 + CMD_SLEW_DEG_FRAME)
    self.assertEqual(limit_relay_command(-300.0, -309.0), -309.0 + CMD_SLEW_DEG_FRAME)

  def test_command_never_outruns_the_relay(self):
    last = -309.0
    for _ in range(400):
      new = limit_relay_command(0.0, last)
      self.assertLessEqual(abs(new - last), CMD_SLEW_DEG_FRAME + 1e-9)
      last = new
    self.assertEqual(last, 0.0)


class TestRelayLimitsOnTheCar(unittest.TestCase):
  """the whole chain: wheel angle from the car and openpilot's lateral request -> the LKAS_ALT frame we send"""
  def setUp(self):
    from opendbc.car.hyundai.interface import CarInterface
    from opendbc.car.hyundai.values import CAR, HyundaiFlags
    CP = CarInterface.get_non_essential_params(CAR.HYUNDAI_PALISADE_LX3)
    CP.flags |= (HyundaiFlags.CANFD_LKA_STEER_MSG | HyundaiFlags.CANFD_LKA_STEER_MSG_ALT).value
    self.CI = CarInterface(CP, CarInterface.get_non_essential_params_sp(CP, CAR.HYUNDAI_PALISADE_LX3))

  def _step(self, wheel_deg, desired_deg, lat_active=True, v_ego=1.0, torque=0.0):
    CC = structs.CarControl()
    CC.latActive = lat_active
    CC.actuators.steeringAngleDeg = desired_deg
    CC_SP = structs.CarControlSP()
    CC_SP.mads.enabled = True
    self.CI.update([])  # no CAN data, so set the car-side inputs by hand afterwards
    self.CI.CS.out.steeringAngleDeg = wheel_deg
    self.CI.CS.out.steeringTorque = torque
    self.CI.CS.out.vEgo = v_ego
    self.CI.CS.out.vEgoRaw = v_ego
    _, can_sends = self.CI.apply(CC.as_reader(), CC_SP, 0)
    lkas = [m for m in can_sends if m[0] == 0x110]
    self.assertEqual(len(lkas), 1)
    d = lkas[0][1]
    angle = (d[11] << 6) | (d[10] >> 2)
    angle = (angle - 16384 if angle >= 8192 else angle) * 0.1
    return {"angle": angle, "gain": d[12] * 0.004, "active": ((d[9] >> 4) & 0x3) == 2}

  def test_stays_active_through_a_corner_past_the_relay_range(self):
    # route 0000029b at 92-100 s: the driver takes the wheel to 260 deg and lets it come back; openpilot keeps
    # steering the whole way, held at its limit while the wheel is beyond it
    self._step(10.0, 10.0, lat_active=False, v_ego=3.5)
    for _ in range(100):
      self._step(10.0, 10.0, v_ego=3.5)
    wheel_path = [10 + 5 * i for i in range(51)] + [260] * 50 + [260 - 5 * i for i in range(51)]
    for wheel in wheel_path:
      out = self._step(float(wheel), 280.0, v_ego=3.5, torque=400.0 if wheel > 100 else 0.0)
      self.assertTrue(out["active"], wheel)
      self.assertGreaterEqual(out["gain"], 0.09, wheel)          # the driver-override floor, never zero
      self.assertLessEqual(out["angle"], CMD_MAX_DEG + 0.11, wheel)
    self.assertAlmostEqual(out["angle"], CMD_MAX_DEG, delta=0.11)

  def test_setting_off_with_the_wheel_turned_far_does_not_trip_the_watchdog(self):
    # route 00000299 at 1244.7 s: lateral goes active as the car starts to roll with the wheel at -309 deg. The relay
    # is simulated as measured: idle at +/-120, clamp 176.7, 2.21 deg per frame.
    wd = AdrvRelayWatchdog()
    wheel = -309.0
    relay, last = -120.0, None
    for _ in range(5):  # stopped, lateral inactive: the watchdog runs every frame on the car and tracks the idle relay
      out = self._step(wheel, 0.0, lat_active=False)
      self.assertFalse(wd.update(out["angle"], out["gain"], False, relay, 0.0, False, False))
    for i in range(300):
      wheel = min(0.0, wheel + 1.2)                                # the driver unwinding
      out = self._step(wheel, 0.0)
      self.assertTrue(out["active"])
      if last is not None:
        self.assertLessEqual(abs(out["angle"] - last), CMD_SLEW_DEG_FRAME + 0.11)
      last = out["angle"]
      target = max(-RELAY_ANGLE_MAX, min(RELAY_ANGLE_MAX, out["angle"]))
      relay += max(-MEASURED_RELAY_SLEW_DEG_FRAME, min(MEASURED_RELAY_SLEW_DEG_FRAME, target - relay))
      self.assertFalse(wd.update(out["angle"], out["gain"], True, relay, out["gain"], True, False), i)
    self.assertGreater(out["gain"], 0.5)                           # authority ramped up on the way, no restart

  def test_openpilot_never_commands_past_its_limit(self):
    self._step(150.0, 150.0, lat_active=False)
    angles = [self._step(150.0, 300.0)["angle"] for _ in range(40)]
    self.assertLessEqual(max(angles), CMD_MAX_DEG + 0.11)
    self.assertAlmostEqual(angles[-1], CMD_MAX_DEG, delta=0.11)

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
