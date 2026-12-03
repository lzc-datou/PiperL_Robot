"""Joint-bound speed shaping. Pure math; no trajectory or device I/O."""
import math


def braking_speed(distance, acceleration, latency):
    """Positive root of v*latency + v*v/(2*a) = distance."""
    distance = max(0., distance)
    root = math.hypot(acceleration * latency, math.sqrt(2 * acceleration * distance))
    denominator = root + acceleration * latency
    return 2 * acceleration * distance / denominator if denominator else 0.


def limit_joint_velocity(q, velocity, lower, upper, acceleration, margin=.015, latency=.13, *, queued=None):
    velocity, scale, _ = directional_joint_limit(q, velocity, lower, upper, acceleration,
                                                  margin, latency, queued=queued)
    return velocity, scale


def directional_joint_limit(q, velocity, lower, upper, acceleration, margin=.015, latency=.13, *,
                            queued=None, coordinated=False):
    """Scale the whole request to leave braking distance before soft bounds.

    Solve v*latency + v*v/(2*a) <= remaining distance for each moving joint.
    A queued sample is (position, velocity, reaction time). Reserve the
    travel of the accepted trajectory before admitting further outward motion.
    One common factor preserves the solved joint direction. Inward commands
    remain available at a bound. This is a software model, not a stop guarantee.
    """
    vectors = [tuple(float(v) for v in values) for values in (q, velocity, lower, upper)]
    if any(len(v) != 6 or not all(math.isfinite(x) for x in v) for v in vectors):
        raise ValueError('限位速度计算需要四组六维有限数值')
    acceleration, margin, latency = float(acceleration), float(margin), float(latency)
    if (not all(math.isfinite(v) for v in (acceleration, margin, latency)) or
            acceleration <= 0 or margin < 0 or latency < 0):
        raise ValueError('制动加速度、限位余量或延迟无效')
    q, velocity, lower, upper = vectors
    if queued is not None:
        tail, tail_velocity, reaction = queued
        tail, tail_velocity = tuple(tail), tuple(tail_velocity)
        if (len(tail) != 6 or len(tail_velocity) != 6 or
                not all(math.isfinite(v) for v in (*tail, *tail_velocity, reaction)) or reaction < 0):
            raise ValueError('已校验轨迹的制动参考无效')
        # Servo can scale all decelerations together. Budget the longest
        # stopping time for every joint, including any unpublished knot.
        stop_time = max(map(abs, tail_velocity)) / acceleration
        stopped = tuple(position + speed * (reaction + .5 * stop_time)
                        for position, speed in zip(tail, tail_velocity))
    scale, direction = 1., 0
    peak = max(map(abs, velocity))
    for index, (position, speed, low, high) in enumerate(zip(q, velocity, lower, upper)):
        if high - low <= 2 * margin:
            raise ValueError('关节范围不足以容纳限位余量')
        if speed == 0. or (coordinated and abs(speed) <= 64 * math.ulp(peak)):
            continue
        distance = high - margin - position if speed > 0 else position - low - margin
        # Along a Cartesian path all axes brake together. A slow joint uses
        # only its share of the acceleration available to the fastest one.
        joint_acceleration = acceleration * abs(speed) / peak if coordinated else acceleration
        allowed = braking_speed(distance, joint_acceleration, latency)
        if queued is not None:
            reference = max(tail[index], stopped[index]) if speed > 0 else min(tail[index], stopped[index])
            remaining = high - margin - reference if speed > 0 else reference - low - margin
            allowed = min(allowed, braking_speed(remaining, joint_acceleration, reaction))
        # Close the outward direction once braking permits less than a
        # millidegree over 35 ms. Inward motion uses the opposite boundary.
        if allowed < abs(speed) and allowed < .0005:
            allowed = 0.
        ratio = allowed / abs(speed)
        if ratio < scale:
            scale, direction = ratio, index + 1 if speed > 0. else -(index + 1)
    return tuple(v * scale for v in velocity), scale, direction
