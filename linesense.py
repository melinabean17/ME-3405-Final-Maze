from line_calibration import load_calibration, calibration_series, get_average
# START EDIT: MCU ticks timestamp each centroid sample without a blocking delay.
from time import ticks_ms, ticks_diff
# END EDIT: The line task logs elapsed MCU time rather than PC arrival time.

class LineSense:
    def __init__(self, adc1, adc2, adc3, adc4, adc5, adc6, adc7, adc8, adc9, adc10, adc11, adc12, adc13, setpoint_r, setpoint_l, measurement_r, measurement_l, samples=100):
        self.setpoint_l = setpoint_l
        self.setpoint_r = setpoint_r
        self.measurement_l = measurement_l
        self.measurement_r = measurement_r
        self.adc1 = adc1
        self.adc2 = adc2
        self.adc3 = adc3
        self.adc4 = adc4
        self.adc5 = adc5
        self.adc6 = adc6
        self.adc7 = adc7
        self.adc8 = adc8
        self.adc9 = adc9
        self.adc10 = adc10
        self.adc11 = adc11
        self.adc12 = adc12
        self.adc13 = adc13
        self.adcs = [self.adc1, self.adc2, self.adc3, self.adc4, self.adc5, self.adc6, self.adc7, self.adc8, self.adc9, self.adc10, self.adc11, self.adc12, self.adc13]

        self.channels = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]
        self.min_span = 10
        self.samples = samples
        self.calibration_file = "line_calibration.json"

        try:
            self.calibration = load_calibration(
                self.calibration_file, self.channels, self.min_span
            )
            print("Loaded saved calibration")
        except (OSError, ValueError, KeyError, TypeError) as error:
            print("Could not load calibration:", error)
            print("Calibrate black, then white, when prompted.")
            self.calibration = calibration_series(
                self.adcs,
                self.channels,
                self.min_span,
                self.calibration_file,
                self.samples,
            )

        self.black_averages = self.calibration["black"]
        self.white_averages = self.calibration["white"]

        #print("Black averages:", self.black_averages)
        #print("White averages:", self.white_averages)

    def read_raw(self):
        return get_average(self.adcs, self.samples)

    def sense(self):
        readings = self.read_raw()
        weights = self.normalize(readings)
        return readings, self.centroid(weights)

    def normalize(self, readings):
        if len(readings) != 13:
            raise ValueError("Expected 13 sensor readings")

        weights = []
        for i in range(13):
            span = self.black_averages[i] - self.white_averages[i]
            if span <= 0:
                raise ValueError("Black reading must exceed white reading")
            q = (readings[i] - self.white_averages[i]) / span
            weights.append(self.clip(q))
        return weights

    def clip(self, q):
        if q > 0:
            max = q
        else:
            max = 0
        if max < 1:
            min = max
        else:
            min = 1
        return min

    def centroid(self, weight_list):
        positions = [-24, -20, -16, -12, -8, -4, 0, 4, 8, 12, 16, 20, 24]
        numerator = 0
        denominator = 0

        for i in range(13):
            numerator -= weight_list[i] * positions[i]
            denominator += weight_list[i]

        if denominator == 0:
            return None
        return numerator / denominator

    def line_follow(self, line_run, base_speed, kP_line, data_list, line_start, max_speed):
        while True:
                if line_run[0]:
                    speed = base_speed[0]
                    readings, centroid = self.sense()
                    time_s = ticks_diff(ticks_ms(), line_start[0]) / 1000

                    if centroid is None:
                        data_list.append(time_s)
                        data_list.append(float("nan"))
                    else:
                        data_list.append(time_s)
                        data_list.append(centroid)

                        # Positive centroid is left: speed up the right wheel to turn left.
                        delta = kP_line[0] * centroid
                        delta_limit = min(speed, max_speed - speed)
                        delta = max(-delta_limit, min(delta_limit, delta))
                        yield
                        # Change the shared list contents, preserving the motor tasks' references.
                        self.setpoint_r[0] = speed + delta
                        self.setpoint_l[0] = speed - delta

                yield
