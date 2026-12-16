import unittest
from types import SimpleNamespace

from opendbc.can.parser import CANParser
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC, Buttons, HyundaiFlags
from opendbc.sunnypilot.car.hyundai.icbm import BUTTONS, LX3_PRESS_FRAMES, LX3_PRESS_INTERVAL

SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState


def cc_sp(send_button):
  return SimpleNamespace(intelligentCruiseButtonManagement=SimpleNamespace(sendButton=send_button))


class TestIcbmLx3(unittest.TestCase):
  """2026 Palisade LX3: button speed control presses RES+ / SET- on WHEEL_BUTTONS_ALT (0x10B), one short press per
  1 mph step, and never touches CRUISE_BUTTONS (0x1CF) or CRUISE_BUTTONS_ALT (0x1AA)."""
  def setUp(self):
    CP = CarInterface.get_non_essential_params(CAR.HYUNDAI_PALISADE_LX3)
    CP.flags |= (HyundaiFlags.CANFD_LKA_STEER_MSG | HyundaiFlags.CANFD_LKA_STEER_MSG_ALT).value
    self.CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.HYUNDAI_PALISADE_LX3)
    self.CI = CarInterface(CP, self.CP_SP)
    self.CC = self.CI.CC
    self.CS = self.CI.CS
    self.CS.buttons_counter = 100
    self.dbc = DBC[CAR.HYUNDAI_PALISADE_LX3][Bus.pt]
    self.CAN = CanBus(CP, lka_steering=True)

  def _run(self, send_button, frame, last_button_frame):
    self.CC.last_button_frame = last_button_frame
    return self.CC.update_icbm(self.CS, cc_sp(send_button), self.CC.packer, frame, last_button_frame, self.CAN)

  def _decode(self, msg):
    addr, dat, bus = msg
    self.assertEqual((addr, bus), (0x10B, self.CAN.ECAN))
    p = CANParser(self.dbc, [("WHEEL_BUTTONS_ALT", 0)], bus)
    p.update([(0, [(addr, dat, bus)])])
    return dict(p.vl["WHEEL_BUTTONS_ALT"]), dat

  def test_available_on_lx3(self):
    self.assertTrue(self.CP_SP.intelligentCruiseButtonManagementAvailable)

  def test_nothing_sent_without_a_request(self):
    self.assertEqual(self._run(SendButtonState.none, 1000, 0), [])

  def test_one_short_press_per_step(self):
    for state, bit, byte10 in ((SendButtonState.increase, "RES_ACCEL_BTN", 0x01), (SendButtonState.decrease, "SET_DECEL_BTN", 0x02)):
      msgs = self._run(state, 1000, 0)
      self.assertEqual(len(msgs), LX3_PRESS_FRAMES, state)
      for i, m in enumerate(msgs, start=1):
        vl, dat = self._decode(m)
        self.assertEqual(dat[10], byte10)                       # exactly one button code, nothing else in the byte
        self.assertEqual(vl[bit], 1)
        self.assertEqual(vl["COUNTER"], (100 + 2 * i) % 256)    # continues the car's +2 sequence
        self.assertEqual((vl["MAIN_BTN"], vl["LFA_BTN"], vl["CANCEL_BTN"]), (0, 0, 0))
      self.assertEqual(self.CC.last_button_frame, 1000)

  def test_presses_are_spaced_so_they_never_read_as_a_hold(self):
    gap = int(LX3_PRESS_INTERVAL / DT_CTRL)
    self.assertGreaterEqual(LX3_PRESS_INTERVAL, 0.24)  # the shortest spacing the car is known to count as separate taps
    self.assertEqual(self._run(SendButtonState.increase, 1000 + gap, 1000), [])
    self.assertEqual(len(self._run(SendButtonState.increase, 1000 + gap + 1, 1000)), LX3_PRESS_FRAMES)

  def test_only_res_and_set_are_ever_requested(self):
    self.assertEqual(set(BUTTONS.values()), {Buttons.RES_ACCEL, Buttons.SET_DECEL})


if __name__ == "__main__":
  unittest.main()
