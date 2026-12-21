# Romi Final Maze

**Team Lightning McQueen: Melina Hoffmann and Alyssa Effland · ME 4305**

**[Open the ME 4305 project portfolio](https://melinabean17.github.io/ME-3405-Final-Maze/)** · [Project repository](https://github.com/melinabean17/ME-3405-Final-Maze)

This project programs a two-wheel Romi to navigate a printed course autonomously. It follows lines, changes lanes, uses bumpers to find a wall, completes a clockwise lap, and reverses into the finish. The project page documents a completed full-course run and shows three demonstrations.

## Main Files

| File | Purpose |
| --- | --- |
| `main.py` | Entry point; configures hardware, tasks, and the course route. |
| `maze_controller.py` | Lane change and course navigation. |
| `taskmotor.py`, `motordriver.py`, `encoder.py`, `observer.py` | Motor control, encoder feedback, and speed estimation. |
| `linesense.py`, `line_calibration.py` | IR sensor readings and calibration. |
| `imu_driver.py`, `bump.py` | IMU and bumper inputs. |
| `TaskUser.py` | Start button, serial interface, and run commands. |
| `line_calibration.json`, `imu_calibration.json` | Saved sensor calibration. |

The project website's source snapshot contains timestamped filenames, including `main(20261215-235839).py`, the main used for the documented route. If using that snapshot, restore filenames to the import names above; the JSON files also need their names restored. The snapshot also includes `REAL MAIN.py`, which has different route settings.

## Hardware and Dependencies

- A compatible MicroPython board with `pyb`, `machine`, timers, ADC, I²C, and USB serial support. This is board firmware, not desktop Python.
- Two motors and encoders, a 13-channel IR line sensor array, a BNO055 IMU, two bumpers, and the board's user button.
- The modules listed above and the `cotask` cooperative scheduler. `cotask` is not included in the website's source snapshot and must be supplied separately.
- Main hardware settings are in `main.py`: 20 kHz motor PWM; left motor pins B11/B8/B10 and encoder pins C6/C7; right motor pins B3/B6/B9 and encoder pins A8/A9. The IMU uses B13/B14 for I²C and H1 for reset. Consult `main.py` and the drivers for the remaining sensor pins and timer channels.

## Setup and Run

1. Copy the firmware modules, `cotask`, and calibration JSON files to the board with the names expected by the imports. Check wiring and settings in `main.py` against the robot.
2. Connect to the board's USB serial interface and run `main.py`. The code loads saved calibration when valid. If line calibration is missing or invalid, follow the prompts with all 13 sensors over black and then white. Follow the IMU calibration prompts if the saved profile is unavailable or needs recalibration.
3. Place Romi at the course start. Press the board's user button or enter `g` in the serial interface to start. Enter `x` to stop the run, `h` for the command menu, or `e` to exit.

The documented configuration uses a 10 ms motor task period, a 30 ms navigation period, and a 3 rad/s base wheel-speed request. Sensor readings depend on lighting, so check the saved black and white calibration against the actual course before a run.
