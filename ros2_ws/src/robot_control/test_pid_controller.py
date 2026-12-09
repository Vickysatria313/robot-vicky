import unittest

from pid_controller import PIDController


class TestPIDController(unittest.TestCase):

    def test_proportional(self):
        pid = PIDController(2, 0, 0, 10)
        self.assertEqual(pid.update(5, 1), 10)

    def test_integral(self):
        pid = PIDController(0, 1, 0, 10)
        self.assertEqual(pid.update(5, 1), 5)

    def test_derivative(self):
        pid = PIDController(0, 0, 1, 10)

        pid.update(5, 1)
        output = pid.update(7, 1)

        self.assertEqual(output, -2)

    def test_reset(self):
        pid = PIDController(1, 1, 1, 10)
        pid.update(5, 1)
        pid.reset()

        self.assertEqual(pid.integral, 0)
        self.assertEqual(pid.previous_error, 0)

    def test_invalid_dt(self):
        pid = PIDController(1, 1, 1)

        with self.assertRaises(ValueError):
            pid.update(5, 0)

    def test_anti_windup(self):
        pid = PIDController(
            kp=0,
            ki=1,
            kd=0,
            setpoint=10,
            integral_limit=5
        )

        pid.update(0, 1)
        pid.update(0, 1)
        pid.update(0, 1)

        self.assertEqual(pid.integral, 5)


if __name__ == "__main__":
    unittest.main()
