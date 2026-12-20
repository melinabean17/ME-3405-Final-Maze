from time import ticks_us, ticks_diff
from math import pi, sin
from imu_driver import initialize_imu, imu_turn

LANE_CHANGE_SPEED = 4.0  # Outbound lane-change wheel speed, rad/s.
LANE_CAPTURE_SPEED = 3.0  # Wheel speed while counterturning and picking up the second line.
LANE_TURN_FRACTION = 9 / 16  # Fraction of lane spacing before the estimated counterturn point.
LANE_APPROACH_ANGLE = 12 * pi / 180  # Shallow intercept toward the second line while still on white.
SLALOM_SPEED = 5.0
FINAL_LINE_SPEED = 5.0
# Each pair is (direction of crossing, relative heading in degrees). From CP5
# to CP6 the two waves swing right/left twice, then level out before the big bend.
SLALOM_HEADINGS = ((-1, -20), (1, 20), (-1, -20), (1, 20), (-1, 5))
LAP_SLOW_SPEED = 3.0  # rad/s for lap entry, final quarter, and the straight across the gap


def maze(imu, line_run, base_speed, shared_data, LS, line_gain, user_task,
                MAX_WHEEL_SPEED, WHITE_THRESHOLD, BLACK_THRESHOLD, WHEEL_RADIUS,
                LINE_LOST_TIMEOUT_S, DEPART_AFTER_S, WHITE_CLEAR_S,
                MANEUVER_TIMEOUT_S, LANE_DIRECTION, LANE_SPACING, TURN_RATE,
                TARGET_CONFIRM_S, KP_YAW, route, bump):
    def report_sensors(raw=None):
        if raw is None:
            raw = LS.read_raw()
        weights = LS.normalize(raw)
        print("RAW", [int(x) for x in raw])
        print("WHITE_REF", [int(x) for x in LS.white_averages])
        print("BLACK_REF", [int(x) for x in LS.black_averages])
        print("NORMALIZED", [round(x, 2) for x in weights])
        print("BLACK_CHANNELS", sum(x >= BLACK_THRESHOLD for x in weights), "of", len(weights))

    if not 0 < LANE_CHANGE_SPEED < MAX_WHEEL_SPEED:
        raise ValueError("LANE_CHANGE_SPEED must be positive and below MAX_WHEEL_SPEED")

    user_task.report_sensors = report_sensors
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

        if active and state == 3:
            next(course)
            yield
            continue

        heading, yaw_rate = imu.read_yaw()
        raw = LS.read_raw()
        weights = LS.normalize(raw)
        all_white = all(q <= WHITE_THRESHOLD for q in weights)
        all_black = all(q >= BLACK_THRESHOLD for q in weights)
        line_seen = any(q > WHITE_THRESHOLD for q in weights)
        now = ticks_us()

        if all_black:
            if all_black_since is None:
                all_black_since = now
            all_black_confirmed = (
                ticks_diff(now, all_black_since) / 1000000 >= TARGET_CONFIRM_S
            )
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
        elif all_black:
            pass

        elif state in (0, 3):
            if not line_seen:
                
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
                        previous_lateral_speed = 0.0
                        psi = 0.0
                        y_hat = 0.0
                        white_since = None
                        cleared_original = False
                        target_since = None
                        state = 1

        if stop_reason is None and state in (1, 2):
            psi = imu.relative_heading(heading_start, heading)
            dt = ticks_diff(now, previous_time) / 1000000
            previous_time = now
            lateral_speed = v * sin(psi)
            y_hat += 0.5 * (previous_lateral_speed + lateral_speed) * dt
            previous_lateral_speed = lateral_speed

            if not cleared_original:
                if all_white:
                    if white_since is None:
                        white_since = now

                    if ticks_diff(now, white_since) / 1000000 >= WHITE_CLEAR_S:
                        cleared_original = True
                else:
                    white_since = None

            maneuver_time = ticks_diff(now, departure_time) / 1000000

            if maneuver_time >= MANEUVER_TIMEOUT_S:
                stop_reason = "Lane-change timeout: target not acquired"

            else:
                if state == 1 and cleared_original and LANE_DIRECTION * y_hat >= LANE_SPACING * LANE_TURN_FRACTION:
                    state = 2

                if state == 1:
                    speed = LANE_CHANGE_SPEED
                    yaw_request = LANE_DIRECTION * TURN_RATE
                else:
                    speed = min(LANE_CAPTURE_SPEED, LANE_CHANGE_SPEED)
                    # Turn back toward parallel, keeping a shallow intercept while searching.
                    counter_rate = 2 * TURN_RATE * speed / LANE_CHANGE_SPEED
                    angle_error = LANE_APPROACH_ANGLE - LANE_DIRECTION * psi
                    yaw_request = LANE_DIRECTION * max(-counter_rate, min(TURN_RATE, 2.0 * angle_error))
                delta = KP_YAW * (yaw_request - yaw_rate)

                if state == 2 and line_seen and not all_black:
                    centroid = LS.centroid(weights)
                    if centroid is None:
                        stop_reason = "Undefined centroid at target handoff"
                    else:
                        yaw_request = 0.0
                        delta = line_gain[0] * centroid
                        if target_since is None:
                            target_since = now
                        if ticks_diff(now, target_since) / 1000000 >= TARGET_CONFIRM_S:
                            state = 3
                            speed = base_speed[0]
                            course = follow_course(route, imu, LS, bump, line_run, base_speed,
                                shared_data, line_gain, user_task, MAX_WHEEL_SPEED, WHEEL_RADIUS,
                                WHITE_THRESHOLD, BLACK_THRESHOLD, WHITE_CLEAR_S, TARGET_CONFIRM_S,
                                MANEUVER_TIMEOUT_S, KP_YAW, run_heading_start, run_start, y_hat,
                                LINE_LOST_TIMEOUT_S)
                            lost_since = None
                else:
                    target_since = None

        if stop_reason is not None:
            state = 4
            user_task.stop_reason[0] = stop_reason
            shared_data.value[5][0] = 0.0
            shared_data.value[6][0] = 0.0
            line_run[0] = False
            if all_black_confirmed:
                report_sensors(raw)

        else:
            delta_limit = min(speed, MAX_WHEEL_SPEED - speed)
            delta = max(-delta_limit, min(delta_limit, delta))
            shared_data.value[5][0] = speed + delta
            shared_data.value[6][0] = speed - delta

        
        if not shared_data.value[0]:
            for value in (
                time_s, state, yaw_request, yaw_rate,
                imu.relative_heading(run_heading_start, heading), v, y_hat, centroid, int(cleared_original)
            ):
                shared_data.value[0].append(value)

        yield



def follow_course(route, imu, sensors, bump, running, base, shared, gain, ui,
                  limit, radius, white, black, clear_s, confirm_s, timeout,
                  yaw_gain, origin, start, lateral, lost_timeout):
    wheels = shared.value
    previous = ticks_us()
    entering = True
    index = 0
    drive_heading = None  # IMU-frame heading shared by consecutive drive steps.
    while True:
        heading, rate = imu.read_yaw()
        weights = sensors.normalize(sensors.read_raw())
        peak = max(weights)
        broad = min(weights) >= black
        now = ticks_us()
        seen = peak > white
        dt = ticks_diff(now, previous) / 1000000
        previous = now
        velocity = radius * (wheels[7][0] + wheels[8][0]) / 2
        speed = base[0]
        forward = speed
        delta = yaw = 0.0
        centroid = float("nan")
        done = False
        reason = None
        step = route[index] if index < len(route) else ("stop",)
        action = step[0]
        first_scan = entering
        if entering:
            entry = now
            reference = heading
            previous_heading = heading
            angle = distance = 0.0
            lap_entry = True
            lap_exit = False
            return_line = (action == "follow_to_end" and index >= 2
                           and route[index - 1][0] == "straight" and route[index - 2][0] == "follow_lap")
            slalom_phase = 0
            candidate = clear_start = lost = dark_start = None
            leaving_cross = index > 0 and route[index - 1][0] == "pivot"
            armed = False
            entering = False
        elapsed = ticks_diff(now, entry) / 1000000
        angle += imu.relative_heading(previous_heading, heading)
        previous_heading = heading
        distance += velocity * (dt if now != entry else 0)
        course_heading = imu.relative_heading(origin, heading)
        if action == "follow_to_cross":
            if len(step) > 1:
                speed = step[1]
                forward = speed

            cross_threshold = step[2] if len(step) > 2 else black
            broad = min(weights) >= cross_threshold

            print("CROSS", [round(q, 2) for q in weights],
                "above", sum(q >= cross_threshold for q in weights),
                "of", len(weights), "all_black", int(broad))
        if action in ("follow_to_heading", "follow_to_end", "follow_to_cross", "follow_lap"):
            state = 3
            drive_heading = None  
            if return_line:
                if seen and not broad and slalom_phase < len(SLALOM_HEADINGS):
                    direction, threshold = SLALOM_HEADINGS[slalom_phase]
                    heading_deg = imu.relative_heading(reference, heading) * 180 / pi
                    if direction * (heading_deg - threshold) >= 0:
                        slalom_phase += 1
                speed = forward = FINAL_LINE_SPEED if slalom_phase == len(SLALOM_HEADINGS) else SLALOM_SPEED
            if action == "follow_lap":
                lap_entry = lap_entry and angle > -30 * pi / 180
                lap_exit = lap_exit or angle <= -3 * pi / 2  # 270 degrees clockwise.
                if lap_entry or lap_exit:
                    speed = forward = min(speed, LAP_SLOW_SPEED)
                if angle < -pi:
                    armed = True
                lap_tolerance = 10 * pi / 180
                if armed and angle <= -2*pi + lap_tolerance and abs(imu.relative_heading(reference, heading)) < lap_tolerance:
                    done = True
            if seen and not broad:
                centroid = sensors.centroid(weights)
                delta = gain[0] * centroid
            if action == "follow_to_heading":
                target = step[1] * pi / 180
                done = course_heading <= target if target < 0 else course_heading >= target
            if action == "follow_to_end":
                if len(step) == 1:
                    armed = True
                elif len(step) == 3:
                    heading_deg = course_heading * 180 / pi
                    error_deg = (heading_deg - step[1] + 180) % 360 - 180
                    if abs(error_deg) <= step[2]:
                        armed = True
                else:
                    relative = course_heading * 180 / pi
                    armed |= relative <= step[1] if step[1] < 0 else relative >= step[1]
            if seen:
                lost = None
            elif lost is None:
                lost = now
            if lost is not None:
                missing = ticks_diff(now, lost) / 1000000
                if action == "follow_to_end" and armed and missing >= clear_s:
                    done = True
                elif missing >= lost_timeout:
                    reason = "Line lost before expected endpoint"
            if not broad:
                leaving_cross = False
            if broad and not (leaving_cross and elapsed < 0.8):
                if dark_start is None:
                    dark_start = now
                if ticks_diff(now, dark_start) / 1000000 >= confirm_s:
                    if action == "follow_to_cross":
                        done = True
                    else:
                        reason = "Unexpected all-black marker"
            else:
                dark_start = None
        elif action == "pause":
            state = 7
            forward = delta = 0.0
            done = elapsed >= step[1]
        elif action == "pivot":
            forward = 0.0
            if first_scan:
                drive_heading = origin + step[1] * pi / 180
                # Choose the shortest turn once. Accumulated travel detects overshoot.
                turn_needed = imu.relative_heading(heading, drive_heading)
            done = angle <= turn_needed if turn_needed < 0 else angle >= turn_needed
            yaw = -1.3 if turn_needed < 0 else 1.3
            delta = yaw_gain * (yaw - rate)
            state = 5
        elif action in ("straight", "until_bump", "until_line"):
            state = 6
            if action == "straight" and index > 0 and route[index - 1][0] == "follow_lap":
                speed = min(speed, LAP_SLOW_SPEED)
            forward = speed
            if action in ("straight", "until_line") and len(step) > 1 and step[1] < 0:
                forward = -speed
            if drive_heading is None:
                drive_heading = heading  # Capture the actual line-exit heading.
            delta = yaw_gain * (imu.relative_heading(heading, drive_heading) - rate)
            if action == "straight":
                done = distance <= step[1] if step[1] < 0 else distance >= step[1]
            elif action == "until_bump":
                done = not bump.left_bump.value() or not bump.right_bump.value()
            else:
                if not seen:
                    armed = True
                if armed and seen and not broad:
                    if candidate is None:
                        candidate = now
                    done = ticks_diff(now, candidate) / 1000000 >= confirm_s
                else:
                    candidate = None
        elif action == "stop":
            reason = "Route complete"
        else:
            reason = "Unknown action " + action

        if action in ("straight", "pivot", "until_bump", "until_line") and elapsed >= timeout and not done:
            reason = "Timed out in " + action
        if reason or (done and index + 1 >= len(route)):
            ui.stop_reason[0] = reason or "Route complete"
            running[0] = False
            forward = delta = 0.0
            state = 4
        elif done:
            index += 1
            entering = True
            if action in ("straight", "pivot", "until_bump", "until_line"):
                forward = delta = 0.0

        headroom = min(speed, limit - abs(forward))
        delta = max(-headroom, min(headroom, delta))
        wheels[5][0] = forward + delta
        wheels[6][0] = forward - delta
        if not wheels[0] and running[0]:
            for value in (ticks_diff(now, start) / 1000000, state, yaw, rate,
                          course_heading, velocity, lateral, centroid, 1):
                wheels[0].append(value)
        yield
