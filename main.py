from motordriver import MotorDriver
from encoder import Encoder
import pyb
from taskmotor import TaskMotor
import cotask
from TaskUser import TaskUser
from linesense import LineSense
from array import array

from maze_controller import initialize_imu, maze, imu_turn
from math import atan2, sqrt, pi
import bump



class Cell:
    def __init__(self, value=None):
        self.value = value


BASE_SPEED = 5
KP_MOTOR = 0.175
KP_LINE = 1
MAX_WHEEL_SPEED = BASE_SPEED + 5
DURATION_S = 240
MOTOR_PERIOD_MS = 10  # Matches the observer matrices' 10 ms sample period.
LINE_PERIOD_MS = 30
SENSOR_SAMPLES = 30  # Shorter live scans reduce delays in the motor tasks.
LINE_FOLLOW = True
IMU_TEST = False
YAW_RATE_REQUEST = -0.5
KP_YAW = 5
WHEEL_RADIUS = 0.035
LANE_CHANGE = True
LANE_DIRECTION = -1
LANE_SPACING = 0.2
DEPART_AFTER_S = 1.0
MANEUVER_TIMEOUT_S = 15.0
TURN_RATE = 0.4

WHITE_THRESHOLD = 0.10
BLACK_THRESHOLD = 0.80  
WHITE_CLEAR_S = 0.05
TARGET_CONFIRM_S = 0.03
LINE_LOST_TIMEOUT_S = 5.0

GRID_M = 0.025
ROMI_LENGTH_M = 0.165  
CIRCLE_DISTANCE = 20 * GRID_M
FINISH_DX = 12 * GRID_M
FINISH_DY = 12 * GRID_M
FINISH_PIVOT = -atan2(FINISH_DY, FINISH_DX) * 180 / pi
FINISH_DISTANCE = sqrt(FINISH_DX ** 2 + FINISH_DY ** 2)

# Absolute headings in degrees: start direction = 0, left positive, right negative.
FIRST_WALL_APPROACH_DEG = -90
ROUTE_AFTER_LANE_CHANGE = (
    ("follow_to_heading", -65),
    ("straight", 0.125), ("pivot", -176), ("straight", 0.2), ("until_bump",),      
    ("straight", -ROMI_LENGTH_M/16), ("pivot", -105), ("straight", 0.04),
    ("follow_to_cross", 1.5, 0.2), ("straight", .05), ("pivot", 0),
    ("straight", CIRCLE_DISTANCE*7/10), ("straight", -CIRCLE_DISTANCE*7/10),
    ("pivot", -80), ("straight", .125), ("pivot", -180),
    ("follow_lap",), ("straight", 0.18), ("follow_to_end", 10, 5), ("straight", 0.125),
    ("pivot", FINISH_PIVOT), ("straight", -FINISH_DISTANCE), ("pivot", 0),
)

if not 0 < BASE_SPEED < MAX_WHEEL_SPEED or DURATION_S <= 0:
    raise ValueError("Invalid hardcoded run settings")


pwm_tim = pyb.Timer(2, freq=20_000)

left_motor = MotorDriver(
    pyb.Pin.cpu.B11, pyb.Pin.cpu.B8, pyb.Pin.cpu.B10, pwm_tim, 4
)
left_encoder = Encoder(8, 1, 2, pyb.Pin.cpu.C6, pyb.Pin.cpu.C7)

right_motor = MotorDriver(
    pyb.Pin.cpu.B3, pyb.Pin.cpu.B6, pyb.Pin.cpu.B9, pwm_tim, 2
)
right_encoder = Encoder(1, 1, 2, pyb.Pin.cpu.A8, pyb.Pin.cpu.A9)

b = bump.Bump()

left_motor.disable()
right_motor.disable()
                          #datalist,  motor commands,  duty, voltage_req_k, Motor Kp, Right Base Speed, Left Base Speed, Right Measured Speed, Left Measured Speed
shared_data = Cell(value=(array('f'), [False, False], [0.0],     [0.0],    [KP_MOTOR], [BASE_SPEED],     [BASE_SPEED],          [0.0],               [0.0]))  
line_run = [False]
line_start = [0]
base_speed = [BASE_SPEED]
line_gain = [KP_LINE]

ctrlodd = pyb.Pin(pyb.Pin.cpu.A15, pyb.Pin.OUT_PP)
ctrleven = pyb.Pin(pyb.Pin.cpu.B5, pyb.Pin.OUT_PP)
imu_reset = pyb.Pin(pyb.Pin.cpu.H1, pyb.Pin.OUT_PP, value=1)

ctrleven.high()
ctrlodd.high()

adc1 = pyb.ADC(pyb.Pin.cpu.C0)
adc2 = pyb.ADC(pyb.Pin.cpu.C5)
adc3 = pyb.ADC(pyb.Pin.cpu.C3)
adc4 = pyb.ADC(pyb.Pin.cpu.A0)
adc5 = pyb.ADC(pyb.Pin.cpu.C1)
adc6 = pyb.ADC(pyb.Pin.cpu.A6)
adc7 = pyb.ADC(pyb.Pin.cpu.C2)
adc8 = pyb.ADC(pyb.Pin.cpu.A7)
adc9 = pyb.ADC(pyb.Pin.cpu.B0)
adc10 = pyb.ADC(pyb.Pin.cpu.B1)
adc11 = pyb.ADC(pyb.Pin.cpu.A4)
adc12 = pyb.ADC(pyb.Pin.cpu.C4)
adc13 = pyb.ADC(pyb.Pin.cpu.A1)

mot_task_left = TaskMotor(
    left_encoder, left_motor, shared_data.value[2], shared_data.value[0],
    shared_data.value[1], 0, shared_data.value[4], shared_data.value[6],
    MOTOR_PERIOD_MS, shared_data.value[8], line_run, line_start, DURATION_S
)
cotask.task_list.append(cotask.Task(
    mot_task_left.run(), name="Left Motor", priority=2,
    profile=True, period=MOTOR_PERIOD_MS
))

mot_task_right = TaskMotor(
    right_encoder, right_motor, shared_data.value[2], shared_data.value[0],
    shared_data.value[1], 1, shared_data.value[4], shared_data.value[5],
    MOTOR_PERIOD_MS, shared_data.value[7], line_run, line_start, DURATION_S
)
cotask.task_list.append(cotask.Task(
    mot_task_right.run(), name="Right Motor", priority=2,
    profile=True, period=MOTOR_PERIOD_MS
))

LS = LineSense(
    adc1, adc2, adc3, adc4, adc5, adc6, adc7, adc8, adc9, adc10, adc11,
    adc12, adc13, shared_data.value[5], shared_data.value[6],
    shared_data.value[7], shared_data.value[8], samples=SENSOR_SAMPLES
)

line_header = (
    "TEST,mode=line,control=P,base_speed_rad_s={},Kp_line={},Kp_motor={},"
    "motor_period_ms={},line_period_ms={},adc_method=read,samples_per_channel={},"
    "duration_s={},wheel_limits_rad_s=0:{},battery_reference_V=9.0,"
    "voltage_limits_V=-9.0:9.0,units=time:s|centroid:mm"
).format(
    BASE_SPEED, KP_LINE, KP_MOTOR, MOTOR_PERIOD_MS, LINE_PERIOD_MS,
    SENSOR_SAMPLES, DURATION_S, MAX_WHEEL_SPEED
)

if IMU_TEST:
    line_header = (
        "TEST,mode=imu_yaw,base_speed_rad_s={},"
        "yaw_rate_request_rad_s={},Kp_yaw={},duration_s={},"
        "units=time:s|yaw_rate:rad/s|relative_heading:rad|"
        "forward_speed:m/s|lateral_displacement:m"
    ).format(BASE_SPEED, YAW_RATE_REQUEST, KP_YAW, DURATION_S)

if LANE_CHANGE:
    line_header = (
        "TEST,mode=lane_change,controller=maze_v3,base_speed_rad_s={},"
        "Kp_line={},Kp_motor={},Kp_yaw={},"
        "direction={},lane_spacing_m={},duration_s={},"
        "units=time:s|yaw_rate:rad/s|heading:rad|speed:m/s|displacement:m"
    ).format(
        BASE_SPEED, KP_LINE, KP_MOTOR, KP_YAW,
        LANE_DIRECTION, LANE_SPACING, DURATION_S
    )

user_task = TaskUser(
    shared_data.value[0], shared_data.value[1], shared_data.value[2],
    shared_data.value[4], shared_data.value[5], shared_data.value[6],
    left_motor, right_motor, line_run, line_start, base_speed, DURATION_S,
    line_header, LINE_FOLLOW, kP_line=line_gain
)
cotask.task_list.append(cotask.Task(
    user_task.run(), name="User Task", priority=0, profile=True, period=0
))


def main():
    left_motor.disable()
    right_motor.disable()

    return initialize_imu(imu_reset)


if __name__ == "__main__":
    
    #b.showPress()
    #LS.calibration()
    try:
        imu = main()

        if LANE_CHANGE:
            cotask.task_list.append(cotask.Task(
                maze(
                    imu, line_run, base_speed, shared_data, LS, line_gain, user_task,
                    MAX_WHEEL_SPEED, WHITE_THRESHOLD, BLACK_THRESHOLD, WHEEL_RADIUS,
                    LINE_LOST_TIMEOUT_S, DEPART_AFTER_S, WHITE_CLEAR_S,
                    MANEUVER_TIMEOUT_S, LANE_DIRECTION, LANE_SPACING, TURN_RATE,
                    TARGET_CONFIRM_S, KP_YAW, ROUTE_AFTER_LANE_CHANGE, b
                ), name="Lane Change", priority=1,
                profile=True, period=LINE_PERIOD_MS
            ))
        elif IMU_TEST:
            cotask.task_list.append(cotask.Task(
                imu_turn(
                    imu, line_run, base_speed, shared_data, MAX_WHEEL_SPEED,
                    WHEEL_RADIUS, YAW_RATE_REQUEST, KP_YAW
                ), name="IMU Turn", priority=1,
                profile=True, period=LINE_PERIOD_MS
            ))
        else:
            cotask.task_list.append(cotask.Task(
                LS.line_follow(
                    line_run, base_speed, line_gain, shared_data.value[0],
                    line_start, MAX_WHEEL_SPEED
                ),
                name="Line Sensor", priority=1, profile=True,
                period=LINE_PERIOD_MS
            ))

        while not user_task.getEnd():
            cotask.task_list.pri_sched()

    except KeyboardInterrupt:
        pass

    finally:
        line_run[0] = False
        shared_data.value[1][0] = False
        shared_data.value[1][1] = False
        left_motor.disable()
        right_motor.disable()
        print("Program terminated")
        print(cotask.task_list.profile())



