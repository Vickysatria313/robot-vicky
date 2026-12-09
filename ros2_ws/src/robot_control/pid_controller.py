class PIDController:

    def __init__(
        self,
        kp,
        ki,
        kd,
        setpoint=0.0,
        integral_limit=None
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint

        self.integral_limit = integral_limit

        self.integral = 0.0
        self.previous_error = 0.0
        self.first_run = True

    def update(self, measurement, dt):

        if dt <= 0:
            raise ValueError("dt must be greater than zero")

        error = self.setpoint - measurement

        # Proportional
        p = self.kp * error

        # Integral
        self.integral += error * dt

        # Anti-Windup
        if self.integral_limit is not None:
            self.integral = max(
                -self.integral_limit,
                min(self.integral, self.integral_limit)
            )

        i = self.ki * self.integral

        # Derivative
        if self.first_run:
            d = 0.0
            self.first_run = False
        else:
            d = self.kd * (
                (error - self.previous_error) / dt
            )

        self.previous_error = error

        return p + i + d

    def reset(self):
        self.integral = 0.0
        self.previous_error = 0.0
        self.first_run = True
