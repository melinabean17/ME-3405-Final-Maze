# TASK MOTOR
from observer import Observer
import time
from utime import ticks_us, ticks_diff
import math
from array import array


class TaskMotor:
    def __init__(self, encoder, motor, duty, data_list, run_list, motor_index, kP, setpoint, motor_period_ms, measurement, line_run, line_start, duration_s):
        #self.voltageList = list(voltagelist)
        self.duty = duty
        self.data_list = data_list
        self.run_list = run_list
        self.motor_index = motor_index
        self.setpoint = setpoint
        self.motor_period_ms = motor_period_ms
        self.V_req_k = self.setpoint[0]/28*9
        self.kP = kP
        self.corrVoltage = 0
        self.measurement = measurement
        self.line_run = line_run
        self.line_start = line_start
        self.duration_s = duration_s
        self.line_active = False
        #self.voltage = self.setpoint[0]/30*9

        self.encoder = encoder
        self.motor = motor

        self.v_measured = 0.0
        self.cL = closedloop()

        self.SUPPLY_VOLTAGE = 9.0
        self.COUNTS_PER_REV = 1440

        self.interval = 450   
        self.COUNT = self.interval

        self.wait_interval = 100  
        self.wait_count = 0

        self.STATE = 0
        self.S0_INIT = 0
        self.S1_COLLECT = 1
        #self.S2_PRINT = 2
        self.S2_WAIT = 2
        self.S3_DONE = 3

        self.voltageListIndex = 0
        self.trial_start = 0

        self.observer = Observer()

        # Timing for finite-test observer updates (microseconds).
        self.obs_prev_time = None
        self.obs_dt_min = None
        self.obs_dt_max = 0
        self.obs_dt_sum = 0
        self.obs_dt_count = 0
        self.obs_late_count = 0
        self.obs_report_pending = False

    def State1(self):
        # updating encoder for data
        #self.encoder.update()

        # Convert encoder position from counts to radians.
        
        position = (self.encoder.get_position() * 2 * math.pi / self.COUNTS_PER_REV) #position

        # Convert velocity from counts/ms to rad/s.
        if self.encoder.dt > 0:
            self.v_measured = (self.encoder.get_velocity() * 1000 * 2 * math.pi / self.COUNTS_PER_REV)
        else:
            self.v_measured = 0

        # time from the beginning of the current voltage trial [s]
        time_s = time.ticks_diff(time.ticks_ms(), self.trial_start) / 1000
        self.voltage = self.corrVoltage
        #print(self.corrVoltage)
        #voltage = self.setpoint[0]/30*9

                # Save one row every five control cycles.
        """if self.COUNT % 5 == 0:
        self.data_list.append(self.voltage)
        self.data_list.append(time_s)
        self.data_list.append(position)
        self.data_list.append(self.v_measured)
        self.data_list.append(self.setpoint[0])
        self.data_list.append(self.observer.x[0])"""

        return (self.voltage, time_s, position, self.v_measured)
            
            
    def run(self):
        while True:
            if self.line_run[0]:
                elapsed_s = time.ticks_diff(
                    time.ticks_ms(), self.line_start[0]
                ) / 1000

                if elapsed_s >= self.duration_s:
                    self.line_run[0] = False

            if self.line_run[0]:
                if not self.line_active:
                    # Establish the current encoder position and reset
                    # the observer once at the start of line following.
                    self.encoder.update()
                    self.cL.reset()
                    position = (
                        self.encoder.get_position()
                        * 2 * math.pi / self.COUNTS_PER_REV
                    )
                    self.observer.reset(position)

                    self.line_active = True
                    self.run_list[self.motor_index] = True

                    # The wheels should be at rest when this mode starts.
                    self.v_measured = 0.0

                else:
                    self.encoder.update()

                    if self.encoder.dt > 0:
                        self.v_measured = (self.encoder.get_velocity()* 1000 * 2 * math.pi / self.COUNTS_PER_REV)
                    else:
                        self.v_measured = 0.0

                position = (self.encoder.get_position()* 2 * math.pi / self.COUNTS_PER_REV)

                # Keep the existing measured velocity as controller feedback.
                self.measurement[0] = self.v_measured
                self.corrVoltage = self.cL.update(
                    self.setpoint,
                    self.observer.x[0],  # Current estimated velocity [rad/s]
                    self.kP,
                    self.SUPPLY_VOLTAGE
                )

                effort = self.corrVoltage / self.SUPPLY_VOLTAGE * 100
                applied_effort = max(-100.0, min(100.0, effort))
                self.motor.set_effort(applied_effort)

                # Approximate motor voltage using the 9 V reference.
                applied_voltage = (
                    applied_effort / 100 * self.SUPPLY_VOLTAGE
                )

                # Calculate the observer state for the next cycle.
                self.observer.update(applied_voltage, position)

                yield
                continue

            # A cleared line request stops the motor before clearing its busy flag.
            if self.line_active:
                self.motor.set_effort(0)
                self.line_active = False
                self.run_list[self.motor_index] = False
                self.COUNT = self.interval
                self.STATE = self.S0_INIT
                yield
                continue

            # An idle or cancelled motor test must also leave the motor stopped.
            if not self.run_list[self.motor_index]:
                self.motor.set_effort(0)
                # Report only once both motors have stopped updating.
                if self.obs_report_pending and not any(self.run_list):
                    if self.obs_dt_count:
                        print("Observer timing motor", self.motor_index,
                              "intervals", self.obs_dt_count,
                              "min_ms", self.obs_dt_min / 1000,
                              "max_ms", self.obs_dt_max / 1000,
                              "avg_ms", self.obs_dt_sum / self.obs_dt_count / 1000,
                              "over_11ms", self.obs_late_count)
                    else:
                        print("Observer timing motor", self.motor_index,
                              "not enough updates to measure an interval")
                    self.obs_report_pending = False
                self.COUNT = self.interval
                self.STATE = self.S0_INIT
                yield
                continue

            #print("motor")
            if self.run_list[self.motor_index] == True:
            #if self.run_queue == True:
                if self.STATE == self.S0_INIT:
                    self.motor.set_effort(0)
                    self.cL.reset()
                    self.data_list[:] = array('f')
                    # encoder's current count before the first trial
                    self.encoder.update()
                    self.encoder.zero()

                    motor_name = "Left" if self.motor_index == 0 else "Right"
                    duration_s = self.interval * self.motor_period_ms / 1000

                    """
                    print(
                        "TEST,motor={},control=P,setpoint_rad_s={},Kp={},"
                        "motor_period_ms={},units=voltage_cmd:V|time:s|position:rad|velocity:rad/s|setpoint:rad/s,duration_s={},"
                        "battery_reference_V={},voltage_limits_V=-9.0:9.0".format(
                            motor_name,
                            self.setpoint[0],
                            self.kP[0],
                            self.motor_period_ms,
                            duration_s,
                            self.SUPPLY_VOLTAGE,
                        )
                    )
                    print(
                        "voltage_cmd_V,time_s,position_rad,"
                        "velocity_rad_s,setpoint_rad_s,estimated_velocity_rad_s"
                    )"""

                    self.STATE = self.S1_COLLECT

                elif self.STATE == self.S1_COLLECT:
                    # clearing list for each voltage
                    if self.COUNT == self.interval:
                        self.trial_start = time.ticks_ms()

                        #effort = self.setpoint[0] / 30 * 100 #in duty (30 is approx no load speed at 9 V)
                        #effort = guess from velocity
                        #print("duty is: ", effort )

                        #self.motor.set_effort(effort)

                    if self.COUNT > 0:
                        self.encoder.update()

                        if self.COUNT == self.interval:
                            position = (
                                self.encoder.get_position()
                                * 2 * math.pi / self.COUNTS_PER_REV
                            )
                            self.observer.reset(position)
                            self.obs_prev_time = None
                            self.obs_dt_min = None
                            self.obs_dt_max = 0
                            self.obs_dt_sum = 0
                            self.obs_dt_count = 0
                            self.obs_late_count = 0
                            self.obs_report_pending = False

                        
                        voltage, time_s, position, velocity = self.State1()

                        self.corrVoltage = self.cL.update(
                            self.setpoint,
                            self.observer.x[0],  # Current estimated velocity [rad/s]
                            self.kP,
                            self.SUPPLY_VOLTAGE
                        )

                        effort = (
                            self.corrVoltage / self.SUPPLY_VOLTAGE * 100
                        )
                        applied_effort = max(-100.0, min(100.0, effort))
                        self.motor.set_effort(applied_effort)

                        applied_voltage = (
                            applied_effort / 100 * self.SUPPLY_VOLTAGE
                        )

                        # Log the selected motor every five control cycles.
                        # motor_index 0 = left; change to 1 for right.
                        if self.motor_index == 0 and self.COUNT % 5 == 0:
                            self.data_list.append(applied_voltage)
                            self.data_list.append(time_s)
                            self.data_list.append(position)
                            self.data_list.append(self.v_measured)
                            self.data_list.append(self.setpoint[0])
                            self.data_list.append(self.observer.x[0])

                        # Measure the interval between observer updates.
                        now_us = ticks_us()
                        if self.obs_prev_time is not None:
                            dt_us = ticks_diff(now_us, self.obs_prev_time)
                            if self.obs_dt_min is None or dt_us < self.obs_dt_min:
                                self.obs_dt_min = dt_us
                            if dt_us > self.obs_dt_max:
                                self.obs_dt_max = dt_us
                            self.obs_dt_sum += dt_us
                            self.obs_dt_count += 1
                            if dt_us > 11000:
                                self.obs_late_count += 1
                        self.obs_prev_time = now_us

                        # Calculate the estimate for the next cycle.
                        self.observer.update(applied_voltage, position)

                        self.COUNT -= 1

                    else:
                        self.motor.set_effort(0)
                        self.obs_report_pending = True
                        self.COUNT = self.interval
                        self.run_list[self.motor_index] = False
                        self.STATE = self.S0_INIT

            
                else:
                    raise ValueError("Invalid state")

                
            yield



class closedloop:
    """
    Saturation-aware discrete PI controller.

    The controller receives estimated velocity as its measurement.

    Ki_sample is the per-sample integral gain:
        Ki_sample = Ki_continuous * sample_period
    """

    def __init__(self):
        self.V_req_k = 0.0
        self.integral_sum = 0.0

        # 0.8 continuous gain * 0.01 s sample period = 0.008.
        self.Ki_sample = 0.008

    def reset(self):
        """Reset controller state between independent tests."""
        self.V_req_k = 0.0
        self.integral_sum = 0.0

    def update(self, setpoint, measurement, Kp, voltageLimit):
        # 1. Calculate the current speed error.
        error = setpoint[0] - measurement

        # 2. Calculate the requested command using the CURRENT
        #    integral state.
        self.V_req_k = (
            Kp[0] * error
            + self.Ki_sample * self.integral_sum
        )

        # 3. Apply the voltage limits.
        if self.V_req_k > voltageLimit:
            voltage = voltageLimit
        elif self.V_req_k < -voltageLimit:
            voltage = -voltageLimit
        else:
            voltage = self.V_req_k

        # 4. Calculate the saturation residual.
        residual = self.V_req_k - voltage

        # 5. Update the integral state for the NEXT cycle.
        #    Hold it if the error pushes farther into saturation.
        if residual * error <= 0:
            self.integral_sum += error

        return voltage