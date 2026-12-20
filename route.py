"""Cooperative Romi route execution. One sensor scan per scheduler release."""
from math import pi, sin
from time import ticks_us, ticks_diff


def run_route(route, imu, sensors, bump, running, base, shared, gain, ui,
              limit, radius, white, black, clear_s, confirm_s, timeout,
              turn_rate, yaw_gain):
    active = False
    wheels = shared.value
    while True:
        if not running[0]:
            active = False
            yield
            continue

        heading, rate = imu.read_yaw()
        weights = sensors.normalize(sensors.read_raw())
        peak = max(weights)
        broad = min(weights) >= black
        now = ticks_us()
        if not active:
            active = True
            index = 0
            entering = True
            start = previous = now
            origin = heading
            seen = peak > white
            cleared = False
            lateral = 0.0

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
        if entering:
            entry = now
            reference = heading
            previous_heading = heading
            angle = distance = 0.0
            phase = 1
            candidate = clear_start = lost = dark_start = None
            leaving_cross = index > 0 and route[index - 1][0] == "pivot"
            tracking_since = None
            acquired = False
            armed = False
            entering = False
        elapsed = ticks_diff(now, entry) / 1000000
        angle += imu.relative_heading(previous_heading, heading)
        previous_heading = heading
        distance += velocity * (dt if now != entry else 0)
        step = route[index] if index < len(route) else ("stop",)
        action = step[0]
        state = 3
        if action in ("follow_seconds", "follow_to_end", "follow_to_cross", "follow_lap"):
            state = 0 if action == "follow_seconds" else 3
            if action == "follow_seconds" and not acquired:
                # CP0 can be on a broad marker or on white before the tape.
                if seen and not broad:
                    if tracking_since is None:
                        tracking_since = now
                    acquired = ticks_diff(now, tracking_since) >= confirm_s * 1000000
                else:
                    tracking_since = None
                delta = yaw_gain * (imu.relative_heading(heading, reference) - rate)
                if not acquired and (abs(distance) >= 0.12 or elapsed >= 3):
                    reason = "No starting tape: peak={:.3f}, channel={}, broad={}".format(
                        peak, weights.index(peak) + 1, int(broad))
            if action == "follow_lap":
                # Enter heading west. Continuously accumulate clockwise rotation.
                if angle < -pi:
                    armed = True
                if armed and angle <= -2*pi + 0.08 and abs(imu.relative_heading(reference, heading)) < 0.08:
                    done = True
            if seen and not broad:
                centroid = sensors.centroid(weights)
                delta = gain[0] * centroid
            if action == "follow_to_end":
                if len(step) == 1:
                    armed = True
                else:
                    relative = imu.relative_heading(origin, heading) * 180 / pi
                    armed |= relative <= step[1] if step[1] < 0 else relative >= step[1]
            if seen:
                lost = None
            elif lost is None:
                lost = now
            if lost is not None:
                missing = ticks_diff(now, lost) / 1000000
                if armed and missing >= clear_s:
                    done = True
                elif missing >= 0.4 and (action != "follow_seconds" or acquired) and not (action == "follow_lap" and not armed and elapsed < 1):
                    reason = "Line lost before expected endpoint"
            if not broad:
                leaving_cross = False
            if broad and not (leaving_cross and elapsed < 0.8) and (action != "follow_seconds" or acquired):
                if dark_start is None:
                    dark_start = now
                if ticks_diff(now, dark_start) / 1000000 >= confirm_s:
                    if action == "follow_to_cross":
                        done = True
                    else:
                        reason = "Unexpected all-black marker"
            else:
                dark_start = None
            if action == "follow_seconds" and acquired and ticks_diff(now, tracking_since) / 1000000 >= step[1] and seen and not broad:
                done = True

        elif action == "lane_change":
            direction, spacing = step[1:]
            if now == entry:
                cleared = False
                lateral = 0.0
            lateral += velocity * sin(angle) * dt
            if not seen:
                if clear_start is None:
                    clear_start = now
                if ticks_diff(now, clear_start) / 1000000 >= clear_s:
                    cleared = True
            else:
                clear_start = None
            progress = direction * lateral
            if phase == 1 and progress >= spacing * 10 / 16:
                phase = 2
            state = phase
            yaw = direction * turn_rate
            if phase == 2:
                yaw = -direction * turn_rate * 2
                # Approach parallel without curling back across the original lane.
                if direction * angle <= 0:
                    yaw = 0.0
            delta = yaw_gain * (yaw - rate)
            if cleared and seen and not broad:
                if candidate is None:
                    candidate = now
                if ticks_diff(now, candidate) / 1000000 >= confirm_s:
                    centroid = sensors.centroid(weights)
                    delta = gain[0] * centroid
                    yaw = 0.0
                    state = 3
                    done = True
            else:
                candidate = None
            if elapsed >= timeout and not done:
                reason = ("Target line never confirmed" if cleared
                          else "Starting line never cleared")

        elif action == "pivot":
            forward = 0.0
            target = step[1] * pi / 180
            done = angle <= target if target < 0 else angle >= target
            yaw = -turn_rate if target < 0 else turn_rate
            delta = yaw_gain * (yaw - rate)
            state = 5
        elif action in ("straight", "until_bump", "until_line"):
            state = 6
            forward = -speed if action == "straight" and step[1] < 0 else speed
            delta = yaw_gain * (imu.relative_heading(heading, reference) - rate)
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
            active = False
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
                          angle, velocity, lateral, centroid, int(cleared)):
                wheels[0].append(value)
        yield
