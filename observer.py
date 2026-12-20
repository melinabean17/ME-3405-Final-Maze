class Observer:
    """
    Discrete motor observer designed for a 10 ms sample period.

    State order:
        x[0] = estimated wheel velocity [rad/s]
        x[1] = estimated wheel position [rad]
        x[2] = estimated disturbance [rad/s^2]

    Input order:
        inputs[0] = applied motor voltage [V]
        inputs[1] = measured wheel position [rad]
    """

    def __init__(self):
        # Observer matrices from the MATLAB live script.
        # These coefficients are designed for Ts = 0.01 s.
        self.Ao = (
            (0.79250367221244344, 3.8803206182199572,
             0.0089223420948649334),

            (0.0089223420948649317, 0.55794663127844213,
             0.000046339289920807906),

            (0.0, -22.93497452390978, 1.0),
        )

        self.Bo = (
            (0.69511269808831455, -3.8803206182199572),
            (0.0036101539822024761, 0.44205336872155787),
            (0.0, 22.93497452390978),
        )

        # Each Observer instance gets its own state and working arrays.
        self.x = [0.0, 0.0, 0.0]
        self.x_next = [0.0, 0.0, 0.0]
        self.inputs = [0.0, 0.0]

    def reset(self, position_rad):
        """
        Initialize at rest, using the current measured position.
        Call at the start of each independent test.
        """
        self.x[0] = 0.0
        self.x[1] = position_rad
        self.x[2] = 0.0

        self.x_next[0] = 0.0
        self.x_next[1] = position_rad
        self.x_next[2] = 0.0

        self.inputs[0] = 0.0
        self.inputs[1] = position_rad

    def update(self, applied_voltage, position_rad):
        """
        Calculate and store the next observer state.

        Call after logging the current state. The updated self.x then
        represents the prediction for the next sample.
        """
        self.inputs[0] = applied_voltage
        self.inputs[1] = position_rad

        # Calculate the complete next state using the current state.
        for row in range(3):
            self.x_next[row] = (
                self.Ao[row][0] * self.x[0]
                + self.Ao[row][1] * self.x[1]
                + self.Ao[row][2] * self.x[2]
                + self.Bo[row][0] * self.inputs[0]
                + self.Bo[row][1] * self.inputs[1]
            )

        # Only replace the current state after all three values are ready.
        for row in range(3):
            self.x[row] = self.x_next[row]