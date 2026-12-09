class PIDController:

    def __init__(self, kp, ki, kd, setpoint=0.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.setpoint = setpoint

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

        output = p + i + d

        return output

    def reset(self):
        self.integral = 0.0
        self.previous_error = 0.0
        self.first_run = True
