from micropython import const
from struct import calcsize, unpack_from
from time import sleep_ms, ticks_us, ticks_diff
from math import pi, sin
from machine import SoftI2C
import pyb
import json


class BNO055:
    DEV_ADDR = const(0x28)

    class reg:
        EUL_HEADING_MSB = (const(0x1B), b"<B")
        EUL_HEADING_LSB = (const(0x1A), b"<B")
        EUL_HEADING = (const(0x1A), b"<h")
        EUL_DATA_ALL = (const(0x1A), b"<hhh")
        CHIP_ID = (const(0x00), b"<B")
        GYR_DATA_ALL = (const(0x14), b"<hhh")
        CALIB_STAT = (const(0x35), b"<B")
        CALIB_PROFILE = (const(0x55), b"<22B")

    def __init__(self, i2c):
        self._i2c = i2c
        self._buf = bytearray((0 for n in range(22)))

    def calibration_status(self):
        status = self._read_reg(BNO055.reg.CALIB_STAT)[0]

        system = (status >> 6) & 3
        gyro = (status >> 4) & 3
        accel = (status >> 2) & 3
        mag = status & 3

        return (system, gyro, accel, mag)

    def calibration_config(self):
        return {
            "mode": self._read_reg((0x3D, b"<B"))[0],
            "units": self._read_reg((0x3B, b"<B"))[0],
            "axis_map": self._read_reg((0x41, b"<B"))[0],
            "axis_sign": self._read_reg((0x42, b"<B"))[0]
        }

    def read_calibration(self):
        self.config_mode()

        try:
            profile = list(self._read_reg(BNO055.reg.CALIB_PROFILE))
        finally:
            self.imu_mode()

        return profile

    def write_calibration(self, profile):
        if not isinstance(profile, list) or len(profile) != 22:
            raise ValueError("Expected 22 calibration bytes")

        for value in profile:
            if type(value) is not int or not 0 <= value <= 255:
                raise ValueError("Invalid calibration byte")

        self.config_mode()

        try:
            self._i2c.writeto_mem(self.DEV_ADDR, 0x55, bytes(profile))

            restored = list(self._read_reg(BNO055.reg.CALIB_PROFILE))

            if restored != profile:
                raise RuntimeError("IMU calibration readback failed")
        finally:
            self.imu_mode()

    def config_mode(self):
        self._write_reg(0x3D, 0x00)
        sleep_ms(25)

    def imu_mode(self):
        self._write_reg(0x3D, 0x08)
        sleep_ms(10)

    def begin(self):
        sleep_ms(700)

        self._write_reg(0x07, 0x00)

        if self._read_reg(BNO055.reg.CHIP_ID)[0] != 0xA0:
            raise RuntimeError("BNO055 not detected")

        self.config_mode()
        self._write_reg(0x3E, 0x00)
        self._write_reg(0x3B, 0x00)
        self.imu_mode()

    def heading(self):
        return self._read_reg(BNO055.reg.EUL_HEADING)[0] / 16

    def gyro(self):
        x, y, z = self._read_reg(BNO055.reg.GYR_DATA_ALL)
        return (x / 16, y / 16, z / 16)

    def _write_reg(self, address, value):
        self._i2c.writeto_mem(self.DEV_ADDR, address, bytes((value,)))

    def _read_reg(self, reg):
        length = calcsize(reg[1])
        buf = memoryview(self._buf)[:length]

        self._i2c.readfrom_mem_into(self.DEV_ADDR, reg[0], buf)

        return unpack_from(reg[1], buf)

    def euler(self):
        head, roll, pitch = self._read_reg(BNO055.reg.EUL_DATA_ALL)
        return (head / 16, roll / 16, pitch / 16)

    # Romi specific convenience methods

    def heading_rad(self):
        """Romi heading in radians; positive is a left turn."""
        return -self.heading() * pi / 180

    def yaw_rate_rad_s(self):
        """Romi yaw rate in rad/s; positive is a left turn."""
        return self.gyro()[2] * pi / 180

    def read_yaw(self):
        """Return corrected heading and yaw rate."""
        return self.heading_rad(), self.yaw_rate_rad_s()

    def relative_heading(self, heading_start, heading=None):
        """Return change in heading, wrapped to [-pi, pi)."""

        if heading is None:
            heading = self.heading_rad()

        return (heading - heading_start + pi) % (2 * pi) - pi


def maze(imu, line_run, base_speed, shared_data, LS, line_gain, user_task,
                MAX_WHEEL_SPEED, WHITE_THRESHOLD, BLACK_THRESHOLD, WHEEL_RADIUS,
                LINE_LOST_TIMEOUT_S, DEPART_AFTER_S, WHITE_CLEAR_S,
                MANEUVER_TIMEOUT_S, LANE_DIRECTION, LANE_SPACING, TURN_RATE,
                TARGET_CONFIRM_S, KP_YAW):
    active = False
    state = 0
    heading_start = 0.0
    run_heading_start = 0.0  # Heading at the start of the run
    turn_heading_start = 0.0
    previous_time = 0
    departure_time = 0
    run_start = 0
    psi = 0.0
    y_hat = 0.0
    white_since = None
    cleared_original = False
    target_since = None
    lost_since = None
    all_black_since = None

    while True:
        if not line_run[0]:
            active = False
            all_black_since = None
            yield
            continue

        speed = base_speed[0]
        if not 0 < speed < MAX_WHEEL_SPEED:
            raise ValueError("Lane-change speed outside wheel limits")

        heading, yaw_rate = imu.read_yaw()
        weights = LS.normalize(LS.read_raw())
        all_white = all(q <= WHITE_THRESHOLD for q in weights)
        all_black = all(q >= BLACK_THRESHOLD for q in weights)
        line_seen = any(q > WHITE_THRESHOLD for q in weights)
        now = ticks_us()

        if all_black:
            if all_black_since is None:
                all_black_since = now
                
            all_black_confirmed = (ticks_diff(now, all_black_since) / 1000000 >= TARGET_CONFIRM_S)
        else:
            all_black_since = None
            all_black_confirmed = False

        if not active:
            active = True
            state = 0
            run_heading_start = heading  # Save initial IMU heading
            run_start = now
            previous_time = now
            psi = 0.0
            y_hat = 0.0
            white_since = None
            cleared_original = False
            target_since = None
            lost_since = None

        time_s = ticks_diff(now, run_start) / 1000000
        right_velocity = shared_data.value[7][0]
        left_velocity = shared_data.value[8][0]
        v = WHEEL_RADIUS * (right_velocity + left_velocity) / 2

        yaw_request = 0.0
        delta = 0.0
        centroid = float("nan")
        stop_reason = None

        if all_black_confirmed:
            if state == 3:
                stop_reason = "Target stop bar reached"
            else:
                stop_reason = "Unexpected all-black reading before target follow"
        elif state == 3 and imu.relative_heading(run_heading_start, heading) <= -80 * pi / 180:
            turn_heading_start = heading
            state = 5
        elif all_black:
            # Ignore a one-sample all-black spike while the confirmation timer runs.
            pass

        ############# LANE CHANGE ###############
        elif state in (0, 3):
            if not line_seen:
                #print(all_white, line_seen)
                
                if lost_since is None:
                    lost_since = now

                if ticks_diff(now, lost_since) / 1000000 >= LINE_LOST_TIMEOUT_S:
                    stop_reason = "Line lost while following"

            else:
                lost_since = None
                centroid = LS.centroid(weights)

                if centroid is None:
                    stop_reason = "Undefined centroid on detected line"
                else:
                    delta = line_gain[0] * centroid

                    if state == 0 and time_s >= DEPART_AFTER_S:
                        heading_start = heading
                        previous_time = now
                        departure_time = now
                        psi = 0.0
                        y_hat = 0.0
                        white_since = None
                        cleared_original = False
                        target_since = None
                        state = 1

        ################ RIGHT TURN ####################
        elif state == 5:
            turn_angle = imu.relative_heading(turn_heading_start, heading)

            if turn_angle <= -pi / 2:
                state = 6
            else:
                yaw_request = -0.5
                delta = KP_YAW * (yaw_request - yaw_rate)

        elif state == 6:
            pass


        if stop_reason is None and state in (1, 2):
            #print(cleared_original)
            #print("not in state 3")
            psi = imu.relative_heading(heading_start, heading)
            dt = ticks_diff(now, previous_time) / 1000000
            previous_time = now
            y_hat += v * sin(psi) * dt

            if not cleared_original:
                #print("test")
                if all_white:
                    #print("all white")
                    if white_since is None:
                        white_since = now

                    if ticks_diff(now, white_since) / 1000000 >= WHITE_CLEAR_S:
                        cleared_original = True
                        #print("cleared")
                else:
                    white_since = None

            maneuver_time = ticks_diff(now, departure_time) / 1000000

            if maneuver_time >= MANEUVER_TIMEOUT_S:
                stop_reason = "Lane-change timeout: target not acquired"

            else:
                if state == 1 and LANE_DIRECTION * y_hat >= LANE_SPACING *9/16:
                    
                    state = 2                    

                if state == 1:
                    #print("state1")
                    yaw_request = LANE_DIRECTION * TURN_RATE
                elif state == 2:
                    #print("changing directions")
                    #print("in state 3")
                    yaw_request = -LANE_DIRECTION * TURN_RATE*2

                    """if LANE_DIRECTION * psi <= 0:
                        yaw_request = 0.0"""

                    #print("test2:", cleared_original, line_seen)
                    if state == 2:
                        """print("S2 clear:", cleared_original,
                              "white:", all_white,
                              "weights:", weights)"""
                    #print("Cleared original: " + str(cleared_original))
                    #print("Line Seen: " + str(line_seen))
                    #print("All Black: " + str(all_black))
                    
                    if cleared_original and line_seen and not all_black:
                        #print("-----------------------------------------------------------------------------------------")
                        if target_since is None:
                            target_since = now

                        confirm_time = ticks_diff(now, target_since) / 1000000
                        #print("TARGET CANDIDATE:", confirm_time)

                        if confirm_time >= TARGET_CONFIRM_S:
                            #print("line seen")
                            state = 3
                            lost_since = None
                    else:
                        target_since = None
                    
                if state == 3:
                    
                    centroid = LS.centroid(weights)

                    if centroid is None:
                        stop_reason = "Undefined centroid at target handoff"
                    else:
                        delta = -line_gain[0] * centroid
                else:
                    delta = KP_YAW * (yaw_request - yaw_rate)
                    #print("delta: ", delta)

        if stop_reason is not None:
            state = 4
            user_task.stop_reason[0] = stop_reason
            shared_data.value[5][0] = 0.0
            shared_data.value[6][0] = 0.0
            line_run[0] = False

        elif state == 5:
            shared_data.value[5][0] = 0.0
            shared_data.value[6][0] = 0.0

        else:
            delta_limit = min(speed, MAX_WHEEL_SPEED - speed)
            delta = max(-delta_limit, min(delta_limit, delta))
            shared_data.value[5][0] = speed + delta
            shared_data.value[6][0] = speed - delta

        
        if not shared_data.value[0]:
            for value in (
                time_s, state, yaw_request, yaw_rate,
                psi, v, y_hat, centroid, int(cleared_original)
            ):
                shared_data.value[0].append(value)

        yield


def imu_turn(imu, line_run, base_speed, shared_data, MAX_WHEEL_SPEED,
             WHEEL_RADIUS, YAW_RATE_REQUEST, KP_YAW):
    active = False
    heading_start = 0.0
    previous_time = 0
    start_time = 0
    y_hat = 0.0

    while True:
        if line_run[0]:
            speed = base_speed[0]

            if not 0 <= speed <= MAX_WHEEL_SPEED:
                raise ValueError("IMU test speed outside wheel limits")

            heading, yaw_rate = imu.read_yaw()
            now = ticks_us()

            if not active:
                heading_start = heading
                previous_time = now
                start_time = now
                y_hat = 0.0
                active = True

            psi = imu.relative_heading(heading_start, heading)
            dt = ticks_diff(now, previous_time) / 1000000
            previous_time = now

            right_velocity = shared_data.value[7][0]
            left_velocity = shared_data.value[8][0]
            v = WHEEL_RADIUS * (right_velocity + left_velocity) / 2
            y_hat += v * psi * dt

            error = YAW_RATE_REQUEST - yaw_rate
            delta = KP_YAW * error
            delta_limit = min(speed, MAX_WHEEL_SPEED - speed)
            delta = max(-delta_limit, min(delta_limit, delta))

            shared_data.value[5][0] = speed + delta
            shared_data.value[6][0] = speed - delta

            time_s = ticks_diff(now, start_time) / 1000000
            shared_data.value[0].append(time_s)
            shared_data.value[0].append(yaw_rate)
            shared_data.value[0].append(psi)
            shared_data.value[0].append(v)
            shared_data.value[0].append(y_hat)

        else:
            active = False

        yield


def initialize_imu(imu_reset):
    imu_reset.low()
    pyb.delay(10)
    imu_reset.high()
    pyb.delay(700)

    i2c = SoftI2C(
        scl=pyb.Pin.cpu.B13,
        sda=pyb.Pin.cpu.B14,
        freq=100000
    )
    #print(i2c.scan())

    imu = BNO055(i2c)
    imu.begin()
    calibration_file = "imu_calibration.json"
    config = imu.calibration_config()

    if config["mode"] != 0x08 or config["units"] != 0x00:
        raise RuntimeError("Unexpected IMU mode or units")

    config["mounting"] = "romi_imu_mount_v1"
    config["heading_sign"] = -1
    config["yaw_axis"] = 2
    config["yaw_sign"] = 1
    saved = None

    try:
        with open(calibration_file, "r") as file:
            saved = json.load(file)

        if not isinstance(saved, dict):
            raise ValueError("Invalid IMU calibration file")
        if saved.get("config") != config:
            raise ValueError("IMU calibration configuration mismatch")

        profile = saved.get("profile")
        if not isinstance(profile, list) or len(profile) != 22:
            raise ValueError("Expected 22 calibration bytes")

        for value in profile:
            if type(value) is not int or not 0 <= value <= 255:
                raise ValueError("Invalid calibration byte")

    except (OSError, ValueError) as error:
        #print("IMU calibration file unavailable or invalid:", error)
        saved = None

    if saved is not None:
        imu.write_calibration(saved["profile"])
        #print("Loaded saved IMU calibration")
        pyb.delay(1000)

        system, gyro, accel, mag = imu.calibration_status()
        #print("Restored status - Gyro:", gyro, "Accel:", accel)

        if gyro != 3 or accel != 3:
            #print("IMU needs further calibration")
            saved = None

    if saved is None:
        #print("Keep still for gyro, then use six orientations")
        for orientation in (
            "+X up", "-X up", "+Y up", "-Y up", "+Z up", "-Z up"
        ):
            input("Place sensor with " + orientation + ", then press Enter: ")
            pyb.delay(5000)

        input("Place Romi level and still, then press Enter: ")
        pyb.delay(3000)

        while True:
            system, gyro, accel, mag = imu.calibration_status()
            #print("Gyro calibration:", gyro, "Accel calibration:", accel)

            if gyro == 3 and accel == 3:
                break

            pyb.delay(250)

        profile = imu.read_calibration()
        with open(calibration_file, "w") as file:
            json.dump({"config": config, "profile": profile}, file)

        #print("Saved IMU calibration")

    
    return imu



