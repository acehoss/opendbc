import math
import unittest

import numpy as np

from opendbc.car.car_helpers import interfaces
from opendbc.car.chrysler.values import CAR, SUSW_CARS, CarControllerParams
from opendbc.car.chrysler.susw_lateral import (CURVATURE_TABLE, TORQUE_TABLE, STEER_MAX_COUNTS,
                                               susw_lateral_accel_from_torque, susw_torque_from_lateral_accel)
from opendbc.car.toyota.values import CAR as TOYOTA


def _ci(car):
  CarInterface = interfaces[car]
  CP = CarInterface.get_non_essential_params(car)
  return CarInterface(CP), CP


def _close(a, b):
  # pytest.approx's default tolerance, which these checks were written against
  return math.isclose(a, b, rel_tol=1e-6, abs_tol=1e-12)


class TestSuswLateral(unittest.TestCase):
  def test_table_is_monotone_and_covers_full_scale(self):
    self.assertTrue(np.all(np.diff(TORQUE_TABLE) > 0) and np.all(np.diff(CURVATURE_TABLE) > 0))
    self.assertTrue(TORQUE_TABLE[0] == 0 and CURVATURE_TABLE[0] == 0)
    self.assertEqual(TORQUE_TABLE[-1], 1.0)

  def test_steer_max_matches_car_controller(self):
    _, CP = _ci(CAR.JEEP_RENEGADE)
    self.assertEqual(CarControllerParams(CP).STEER_MAX, STEER_MAX_COUNTS)

  def test_round_trip(self):
    tp = None
    for v_ego in (15., 18., 25., 29., 35.):
      with self.subTest(v_ego=v_ego):
        for la in np.linspace(-2.0, 2.0, 41):
          torque = susw_torque_from_lateral_accel(la, tp, v_ego)
          self.assertTrue(-1.0 <= torque <= 1.0)
          back = susw_lateral_accel_from_torque(torque, tp, v_ego)
          if abs(torque) < 1.0:  # inside the table the map is a bijection
            self.assertAlmostEqual(back, la, delta=1e-6)
          else:  # railed: the car can do at most the top of the table at this speed
            self.assertAlmostEqual(abs(back), CURVATURE_TABLE[-1] * v_ego ** 2, delta=1e-9)
            self.assertGreaterEqual(abs(la), abs(back))

  def test_measured_points(self):
    # 1.0 m/s2 at 29 m/s is 1.19/km, which the car holds at ~270 counts (25-31 m/s band). The linear
    # model (1.2, friction 0.23) commanded 1.06, i.e. the rail, for the same request.
    self.assertAlmostEqual(susw_torque_from_lateral_accel(1.0, None, 29.) * STEER_MAX_COUNTS, 259, delta=15)
    # 0.3 m/s2 at 18 m/s is 0.93/km: ~235 counts. The linear model gave 0.3/1.2 = 0.25 -> 96 counts, in the dead zone.
    self.assertAlmostEqual(susw_torque_from_lateral_accel(0.3, None, 18.) * STEER_MAX_COUNTS, 235, delta=15)
    # 1.0 m/s2 at 18 m/s is 3.1/km, past the top of the table: railed, and the limit in lat-accel space says so.
    self.assertEqual(susw_torque_from_lateral_accel(1.0, None, 18.), 1.0)
    self.assertTrue(_close(susw_lateral_accel_from_torque(1.0, None, 18.), CURVATURE_TABLE[-1] * 18. ** 2))
    # sign and zero
    self.assertEqual(susw_torque_from_lateral_accel(-0.5, None, 20.), -susw_torque_from_lateral_accel(0.5, None, 20.))
    self.assertEqual(susw_torque_from_lateral_accel(0.0, None, 20.), 0.0)

  def test_low_speed_guard(self):
    # no division by zero, and at standstill any request rails rather than raising
    self.assertEqual(susw_torque_from_lateral_accel(0.1, None, 0.0), 1.0)
    self.assertTrue(_close(susw_lateral_accel_from_torque(1.0, None, 0.0), CURVATURE_TABLE[-1]))

  def test_interface_wiring(self):
    for car in SUSW_CARS:
      CI, CP = _ci(car)
      self.assertIs(CI.torque_from_lateral_accel(), susw_torque_from_lateral_accel)
      self.assertIs(CI.lateral_accel_from_torque(), susw_lateral_accel_from_torque)
      # the dead zone lives in the map now; the friction kick on top of it is nominal (<= ~30 counts at 40 mph)
      self.assertTrue(0.0 < CP.lateralTuning.torque.friction <= 0.01)
    # non-SUSW Chrysler and other brands keep the linear map, and the linear map ignores speed
    CI, CP = _ci(CAR.CHRYSLER_PACIFICA_2018)
    self.assertEqual(CI.torque_from_lateral_accel(), CI.torque_from_lateral_accel_linear)
    CI, CP = _ci(TOYOTA.TOYOTA_RAV4)
    tp = CP.lateralTuning.torque
    at_10 = CI.torque_from_lateral_accel()(1.0, tp, 10.)
    self.assertEqual(at_10, CI.torque_from_lateral_accel()(1.0, tp, 30.))
    self.assertTrue(_close(at_10, 1.0 / tp.latAccelFactor))


if __name__ == "__main__":
  unittest.main()
