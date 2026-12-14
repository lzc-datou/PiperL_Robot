"""Feedback-supervised PiPER-L homing on the panel's existing CAN socket."""
import json
import math
from pathlib import Path
import struct
import time
from xml.etree import ElementTree

from .core import CanFeedback, home_frames, COMMANDS, MIT_MODE_FRAME, MIT_MODE_INTERVAL

MODEL = (Path(__file__).resolve().parents[3] / 'piperl_ws/src/agx_arm_ros/src/'
         'agx_arm_description/agx_arm_urdf/piper_l/urdf/piper_l_description.urdf')
# With no explicit --home-speed, use the former MoveJ panel's 10% as
# a design target, not a measured firmware velocity curve. PiPER-L V1.1
# §1.2, same limits as servo_tracking/core.py without importing ROS/SciPy.
DEFAULT_SPEED = None
NOMINAL_PERCENT = 10
NOMINAL_CAPS = tuple(math.radians(d)*NOMINAL_PERCENT/100 for d in (180, 195, 180, 225, 225, 225))
ACCELERATION = 1.5
POSITION_GAIN = 10.  # 1/s, outer loop only
LOG_DIR = Path(__file__).resolve().parents[3]/'outputs/control_panel/mit_home'
ONCE_KP = 3.0
ONCE_KD = 0.15
KP = 10.0
KD = 0.8
PERIOD = .01
TIMEOUT = .10
STABILITY = .003
HOME_TOLERANCE = math.radians(.5)
J2_HOME_LOWER = math.radians(-3.3)  # Panel homing only, independent of shared URDF.
FOLLOWING_ERROR = .10
MOTION_STEP = math.radians(.2)
STALL_GAP = .012
STALL_WINDOW = .25
STALL_STEP = math.radians(.1)
# Feedback is in millidegrees. Require ten counts of net movement and
# allow one count of rounding at each end of a slow tracking window.
MIN_PROGRESS = math.radians(.010)
PROGRESS_ROUNDING = math.radians(.002)


def joint_limits():
    robot = ElementTree.parse(MODEL)
    limits = []
    for index in range(1, 7):
        node = robot.find(f"./joint[@name='joint{index}']/limit")
        low, high = float(node.attrib['lower']), float(node.attrib['upper'])
        if not -12.5 <= low <= 0 <= high <= 12.5:
            raise ValueError(f'J{index} 回零范围无效')
        limits.append((J2_HOME_LOWER if index == 2 else low, high))
    return limits


# PiPER-L v188/v189 joint_torque_c from pyAgxArm/api/constants.py.
TORQUE_C = (1., 1., 1., .813252, .813252, .813252)
# Experimental parameters from the synthetic model. Explicit opt-in only.
I_GAIN = 32.0  # N m / (rad s)
I_LIMIT = .24  # N m per axis
I_SLEW = .8    # N m/s
I_BAND = .030  # rad
I_DEADBAND = .001  # rad


def integral_step(previous, actual, dt, reference):
    """Bound the state itself so reversing the error immediately unwinds it."""
    if not all(math.isfinite(x) for x in (previous, actual, dt, reference)) or abs(previous) > I_LIMIT:
        raise ValueError('MIT 积分状态异常')
    # An assisting load can carry feedback past zero before the reference.
    # In that case correct the tracking error against the last sent position.
    error = reference - actual
    leading = abs(reference) <= I_BAND and reference*error > 0
    if dt <= 0 or dt > 2*PERIOD:
        return 0.
    if (reference and not leading) or abs(error) > I_BAND:
        return math.copysign(max(0., abs(previous)-I_SLEW*min(dt, PERIOD)), previous)
    if abs(error) <= I_DEADBAND:
        return previous
    rate = max(-I_SLEW, min(I_SLEW, I_GAIN*error))
    return max(-I_LIMIT, min(I_LIMIT, previous + rate*min(dt, PERIOD)))


def mit_payload(position, velocity, *, bounds=None, kp=KP, kd=KD, toward_zero=False,
                axis=0, torque_nm=0.):
    """v188/v189 wire format, same truncation as pyAgxArm FloatToUint."""
    if not -12.5 <= position <= 12.5 or not -45 <= velocity <= 45:
        raise ValueError('MIT 回零参考越界')
    raw = (position + 12.5) * 65535 / 25
    # Continuous homing rounds inward on both sides, retaining the SDK zero code.
    pos = min(32767, math.ceil(raw)) if toward_zero and position < 0 else int(raw)
    if bounds is not None:
        low, high = bounds
        if not low <= position <= high:
            raise ValueError('MIT 回零位置参考超出关节范围')
        pos = max(pos, math.ceil((low+12.5)*65535/25))
    vel = int((velocity + 45) * 4095 / 90)
    kp = int(kp * 4095 / 500)
    kd = int((kd + 5) * 4095 / 10)
    if not 0 <= axis < 6 or not -I_LIMIT <= torque_nm <= I_LIMIT:
        raise ValueError('MIT 积分力矩越界')
    c = TORQUE_C[axis]
    torque = int((torque_nm/c + 16.) * 4095 / 32)
    # Truncation can round negative commands beyond the software limit.
    torque = max(torque, math.ceil((16.-I_LIMIT/c)*4095/32))
    return ((pos << 48) | (vel << 36) | (kp << 24) | (kd << 12) | torque).to_bytes(8, 'big')


def servo_caps(speed):
    if speed is not None and (type(speed) is not int or not 1 <= speed <= 100):
        raise ValueError('回零速度比例必须为 1–100 的整数')
    return NOMINAL_CAPS if speed is None else (speed/100,)*6


def servo_step(actual, reference, velocity, cap, dt):
    """One independent axis. Integrate from the last command to bound reference slew."""
    if dt <= 0 or (reference == 0. and velocity == 0.):
        return reference, velocity
    remaining = abs(reference)
    dv = ACCELERATION * dt
    # Reserve v_next²/(2a) after the next position increment v_next*dt.
    braking = math.sqrt(dv*dv + 2*ACCELERATION*remaining) - dv
    lag_scale = min(1., max(0., (.080-abs(actual-reference))/.050))
    # Never reverse a reference through zero, even if feedback overshoots.
    error = actual if reference >= 0 else -actual
    # Once feedback is within tolerance, finish the remaining reference
    # under the same braking bound, including sub-encoder residuals.
    demand = min(cap, POSITION_GAIN * max(0., error)) * lag_scale
    if max(abs(actual), remaining) <= HOME_TOLERANCE:
        demand = cap
    if remaining <= dv*dt:
        # The last increment can come to rest on the very next tick.
        braking = remaining/dt
    speed = max(0., abs(velocity)-dv, min(abs(velocity)+dv, demand, braking))
    direction = math.copysign(1., reference)
    return direction*max(0., remaining-speed*dt), -direction*speed


def read_joints(reader, state, check, limits, *, until=None, preflight=False, echoes=None,
                movej=False, transition=False, recovery=None):
    # A complete triplet may arrive before the next transmit deadline. Keep
    # consuming status frames without waiting for another complete triplet.
    label = 'MoveJ' if movej else 'MIT'
    # Require a new 0x2A1 after the target before accepting any joint triplet.
    waiting = transition
    pairs = {}
    latest = None
    deadline = time.monotonic() + TIMEOUT
    while True:
        check()
        frame = reader.receive()
        now = time.monotonic()
        if now >= deadline:
            if waiting:
                raise RuntimeError('MoveJ 模式反馈超时')
            missing = ', '.join(f'0x{i:X}' for i in range(0x2A5,0x2A8) if i not in pairs)
            raise RuntimeError(f'{label} 回零关节反馈超时，缺少 '+(missing or '同步的三组关节角'))
        state.update(frame, preflight=preflight)
        state.check_fault()
        if not state.status or now - state.status[1] > TIMEOUT:
            raise RuntimeError(f'{label} 回零控制器状态反馈超时')
        for joint in range(1,7):
            if joint not in state.motors or now - state.motors[joint][1] > .2:
                raise RuntimeError(f'{label} 回零 J{joint} 驱动反馈超时')
        if echoes is not None and frame and frame[0] in CanFeedback.CONTROL_IDS:
            if echoes.pop(frame[0], None) != frame[1]:
                raise RuntimeError(f'{label} 回零检测到冲突控制帧 0x{frame[0]:03X}')
        if waiting:
            if frame and frame[0] == 0x2A1 and state.motion_ready(1):
                waiting = False
            elif not (state.mit_ready() or state.motion_ready(1)):
                raise RuntimeError('MoveJ 切换失败，'+state.explain())
        elif not state.motion_ready(1 if movej else MIT_MODE_FRAME[1][1]):
            raise RuntimeError(f'{label} 回零中断，'+state.explain())
        if frame is not None and 0x2A5 <= frame[0] <= 0x2A7:
            identifier, payload = frame
            pair = [math.radians(v / 1000) for v in struct.unpack('>ii', payload)]
            for j, angle in enumerate(pair, 2*(identifier-0x2A5)):
                if limits is None:  # MoveJ preflight or any continuous MIT sample: record actual angles without a range gate.
                    continue
                low, high = limits[j]
                if recovery is not None and j in recovery:
                    if low <= angle <= high:
                        del recovery[j]
                    else:
                        # Allow the existing excursion only while returning on the same side.
                        # One millidegree is one feedback count. Never accumulate drift.
                        previous = recovery[j]
                        if angle*previous > 0 and abs(angle) <= abs(previous) + math.radians(.001) + 1e-12:
                            if abs(angle) < abs(previous):
                                recovery[j] = angle
                            continue
                if not low <= angle <= high:
                    raise RuntimeError(f'{label} 回零 J{j+1} 实测角超限 {math.degrees(angle):.3f}°，'
                                       f'范围 [{math.degrees(low):.3f}°, {math.degrees(high):.3f}°]')
            if waiting:
                continue
            pairs[identifier] = (now, pair)
            if len(pairs) == 3 and now - min(t for t, _ in pairs.values()) <= .02:
                latest = [v for k in sorted(pairs) for v in pairs[k][1]]
                pairs.clear()
        if not waiting and latest is not None and (until is None or now >= until):
            return latest


def distance(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def worst(errors):
    index = max(range(6), key=lambda i: abs(errors[i]))
    return f'J{index+1} 偏差 {math.degrees(errors[index]):+.3f}°'


def _stationary(reader, state, check, limits, *, movej=False):
    start = read_joints(reader, state, check, limits, preflight=True, movej=movej)
    since = time.monotonic()
    deadline = since + 1.
    low, high = start.copy(), start.copy()
    while True:
        actual = read_joints(reader, state, check, limits, preflight=True, movej=movej)
        now = time.monotonic()
        low = list(map(min, low, actual))
        high = list(map(max, high, actual))
        if distance(high, low) > STABILITY:
            # A single transient before the click should not authorize motion
            # or count toward the required continuous stationary window.
            since, low, high = now, actual.copy(), actual.copy()
        if now - since >= .1:
            return actual
        if now >= deadline:
            raise RuntimeError('机械臂未静止，取消回零')


def _send_group(frames, last_mode, now, send, check):
    """Refresh the confirmed mode at SDK cadence, sharing the axis deadline."""
    label = 'MIT'

    def transmit(identifier, payload):
        check()
        if time.monotonic()-now >= TIMEOUT:
            raise RuntimeError(f'{label} 回零组帧超时')
        send(identifier, payload)

    if last_mode is None or now-last_mode >= MIT_MODE_INTERVAL:
        transmit(*MIT_MODE_FRAME)
        last_mode = time.monotonic()
    for identifier, payload in enumerate(frames, 0x15A):
        transmit(identifier, payload)
    if time.monotonic()-now >= TIMEOUT:
        raise RuntimeError(f'{label} 回零组帧超时')
    return last_mode


def _sample(state, t, now, actual, target, frames=None):
    sample = dict(t_s=t, actual_rad=actual, reference_rad=target, status=state.status[0].hex())
    if frames is not None:
        sample['movej_frames' if len(frames) == 3 else 'mit_frames'] = [data.hex() for data in frames]
    # Preserve the age so stale motor readings cannot suggest a fresh response.
    if state.motor_samples:
        sample['motors'] = {
            f'J{j}': dict(speed_rad_s=speed, current_a=current, position_rad=position, age_s=now-stamp)
            for j, (speed, current, position, stamp) in state.motor_samples.items()
        }
    return sample


def _required_progress(anchor, ref):
    commanded = anchor[2] - abs(ref)
    # Never give a stationary target (including final zero) a reduced test.
    if not ref or commanded < MIN_PROGRESS:
        return STALL_STEP
    return min(STALL_STEP, max(MIN_PROGRESS, commanded - PROGRESS_ROUNDING))


def _blocked_joints(windows, now, actual, target):
    """Track progress against the last issued target, independently per axis."""
    blocked = []
    for j, (q, ref) in enumerate(zip(actual, target)):
        anchor = windows[j]
        if abs(q) - abs(ref) < STALL_GAP:
            windows[j] = None
        elif anchor is None or anchor[1] - abs(q) >= STALL_STEP:
            windows[j] = now, abs(q), abs(ref)
        elif now - anchor[0] >= STALL_WINDOW:
            # Only grant slow-motion credit over a full window. Resetting
            # on individual encoder ticks could let noise hide a blockage.
            if q*ref > 0 and anchor[1] - abs(q) >= _required_progress(anchor, ref):
                windows[j] = now, abs(q), abs(ref)
            else:
                blocked.append(j)
    return blocked


def _settle_window(window, now, actual):
    if max(map(abs, actual)) > HOME_TOLERANCE:
        return None
    if window is None:
        return now, actual, actual
    since, low, high = window
    low, high = list(map(min, low, actual)), list(map(max, high, actual))
    if distance(high, low) > STABILITY:
        return now, actual, actual
    return since, low, high


def _single_home(reader, state, send, check, note, limits, start, metrics, requested_at):
    """Send a single target group, then only monitor fresh feedback."""
    movej = metrics['home_mode'] == 'movej'
    label = 'MoveJ' if movej else 'MIT'
    target = [0.] * 6
    timeout = 5.
    recovery = {}
    if movej:
        recovery = {j: q for j, (q, (lo, hi)) in enumerate(zip(start, limits))
                    if not lo <= q <= hi}
        metrics['initial_outside_joints'] = [j+1 for j in recovery]
        speed = metrics['speed_percent']
        batch = home_frames(speed)
        # Budget for long moves at low speed, including acceleration and settling.
        travel_s = max(min(abs(q), max(abs(lo), abs(hi)))/cap
                       for q, cap, (lo, hi) in zip(start, NOMINAL_CAPS, limits)) * NOMINAL_PERCENT/speed
        timeout = max(timeout, 2. + 2.*travel_s)
    else:
        frames = [mit_payload(0., 0., bounds=b, kp=ONCE_KP, kd=ONCE_KD) for b in limits]
        batch = [MIT_MODE_FRAME, *enumerate(frames, 0x15A)]
        metrics.update(kp=ONCE_KP, kd=ONCE_KD)
    frames = [payload for _, payload in batch[1:]]
    metrics.update(stage='sending', start_rad=start, reference_rad=target,
                   mode_frame=batch[0][1].hex(), samples=[], timeout_s=timeout,
                   joint_first_motion_s=[None]*6, first_motion_s=None,
                   peak_displacement_rad=[0.]*6)
    echoes = dict(batch)
    begin = time.monotonic()
    for identifier, payload in batch:
        check()
        if time.monotonic()-begin >= TIMEOUT:
            raise RuntimeError(f'{label} 回零组帧超时')
        send(identifier, payload)
    sent = time.monotonic()
    if sent-begin >= TIMEOUT:
        raise RuntimeError(f'{label} 回零组帧超时')
    metrics.update(stage='settling', groups=1, mode_frames=1, first_group_s=sent-requested_at,
                   zero_sent_s=sent-requested_at)
    metrics['zero_movej_frames' if movej else 'zero_mit_frames'] = [f.hex() for f in frames]
    note(f'{label} 六轴零位已单次发送，等待实测角停稳')
    last = next_sample = sent
    settled = None
    while True:
        actual = read_joints(reader, state, check, limits, until=last+PERIOD, echoes=echoes,
                             movej=movej, transition=movej and last == sent, recovery=recovery)
        now = time.monotonic()
        age = now-sent
        lag = max(map(abs, actual))
        status = state.status[0][4]
        metrics.update(actual_rad=actual, elapsed_s=age, motion_status=status,
                       peak_error_rad=max(lag, metrics['peak_error_rad']),
                       max_period_s=max(now-last, metrics['max_period_s']))
        if now >= next_sample:
            metrics['samples'].append(_sample(state, now-requested_at, now, actual, target, frames))
            next_sample = now + (.05 if age < 1 else .2)
        for j, (q0, q) in enumerate(zip(start, actual)):
            peaks = metrics['peak_displacement_rad']
            peaks[j] = max(peaks[j], abs(q0-q))
            if metrics['joint_first_motion_s'][j] is None and abs(q0)-abs(q) >= MOTION_STEP:
                metrics['joint_first_motion_s'][j] = now-requested_at
                if metrics['first_motion_s'] is None:
                    metrics['first_motion_s'] = now-requested_at
        if now-last >= TIMEOUT:
            raise RuntimeError(f'{label} 回零反馈周期超时')
        last = now
        if age >= timeout:
            metrics['stop_sample'] = _sample(state, now-requested_at, now, actual, target, frames)
            raise RuntimeError(f'{label} 回零超时，运动状态 {status}，'+worst(actual))
        settled = _settle_window(settled, now, actual)
        if age >= .5 and settled and now-settled[0] >= .3:
            metrics.update(stage='complete', settled_s=now-requested_at,
                           in_tolerance_s=settled[0]-requested_at)
            return


def run_home(reader, state, send, check, speed, note, *, report=None, requested_at=None,
             home_mode='movej', mit_integral=False):
    if mit_integral and home_mode != 'trajectory':
        raise ValueError('积分补偿仅用于 MIT 连续回零')
    if home_mode not in ('movej', 'mit', 'trajectory'):
        raise ValueError('未知回零模式')
    if home_mode == 'mit' and speed is not None:
        raise ValueError('MIT 单次回零不支持 --home-speed，请使用 --home-mode trajectory')
    movej = home_mode == 'movej'
    label = 'MoveJ' if movej else 'MIT'
    if movej and speed is None:
        speed = 10
    if requested_at is None:
        requested_at = time.monotonic()
    metrics = {} if report is None else report
    metrics.update(stage='stationary', home_mode=home_mode, speed_percent=speed, groups=0, peak_error_rad=0., max_period_s=0.)
    limits = joint_limits()
    note(f'{label} 回零准备，检查六轴静止反馈')
    start = _stationary(reader, state, check, limits if home_mode == 'mit' else None,
                        movej=movej and state.motion_ready(1))
    try:
        if home_mode != 'trajectory':
            return _single_home(reader, state, send, check, note, limits, start, metrics, requested_at)
        return _mit_servo(reader, state, send, check, note, speed, limits, start, metrics, requested_at, mit_integral)
    except Exception as error:
        check()
        try:
            send(*COMMANDS['stop'])
        except Exception as stop_error:
            raise RuntimeError(f'{error}，阻尼急停发送失败 {stop_error}') from stop_error
        raise


def _mit_servo(reader, state, send, check, note, speed, limits, start, metrics, requested_at, mit_integral):
    label = 'MIT'
    caps = servo_caps(speed)
    # Diagnostic only. Neither the feedback nor the reference uses these bounds.
    outside = [j for j, (q, (lo, hi)) in enumerate(zip(start, limits), 1) if not lo <= q <= hi]
    # Watchdog only. There is no common progress clock or timed position profile.
    timeout = 4. + 2.*max(abs(q)/cap for q, cap in zip(start, caps))
    metrics.update(stage='tracking', start_rad=start, timeout_s=timeout, slowed_groups=0,
                   joint_caps_rad_s=caps, initial_outside_joints=outside, panel_limits_enforced=False,
                   mode_frames=0, first_motion_s=None, peak_displacement_rad=[0.]*6,
                   controller='joint_servo', joint_zero_sent_s=[None]*6,
                   joint_first_motion_s=[None]*6, samples=[], mode_frame=MIT_MODE_FRAME[1].hex())
    frames = None
    note('MIT 六轴独立伺服回零中')
    actual = target = start
    begin = last = time.monotonic()
    settled = finished = None
    velocities = [0.]*6
    # Session-local state is discarded on every return, cancellation or fault.
    releasing = False
    released = False
    torque = [0.]*6
    metrics.update(integral_enabled=mit_integral, peak_integral_nm=[0.]*6)
    last_note = begin
    last_mode = None
    next_sample = begin
    stalled = [None]*6
    while True:
        check()
        now = time.monotonic()
        interval = now-last
        metrics['max_period_s'] = max(metrics['max_period_s'], interval)
        if interval >= TIMEOUT:
            raise RuntimeError(f'{label} 回零发送周期超时 {interval*1000:.1f} ms')
        errors = [a-b for a,b in zip(actual,target)]
        lag = max(map(abs, errors))
        metrics.update(actual_rad=actual, reference_rad=target, elapsed_s=now-begin,
                       peak_error_rad=max(lag,metrics['peak_error_rad']))
        metrics['peak_displacement_rad'] = [
            max(peak, abs(q-q0)) for q, q0, peak in zip(actual, start, metrics['peak_displacement_rad'])]
        if now >= next_sample:
            metrics['samples'].append(_sample(state, now-requested_at, now, actual, target, frames))
            if mit_integral:
                metrics['samples'][-1]['integral_nm'] = torque.copy()
            next_sample = now + (.05 if now-begin < 1. else .20)
        first = metrics['joint_first_motion_s']
        for j, (q0, q) in enumerate(zip(start, actual)):
            if first[j] is None and abs(q0)-abs(q) >= MOTION_STEP:
                first[j] = now-requested_at
        if metrics['first_motion_s'] is None and any(t is not None for t in first):
            metrics['first_motion_s'] = now-requested_at
            note(f'{label} 回零已起动，响应 {1000*(now-requested_at):.0f} ms')
        if lag > FOLLOWING_ERROR:
            raise RuntimeError(f'{label} 回零跟随误差超限，'+worst(errors))
        blocked = _blocked_joints(stalled, now, actual, target)
        if blocked:
            j = max(blocked, key=lambda i: abs(errors[i]))
            phase = '到位' if finished is not None else '跟随'
            if releasing:
                phase = '撤除积分后复核' if released else '撤除积分'
            metrics.update(stall_phase=metrics['stage'], stall_duration_s=now-stalled[j][0],
                           stall_reference_step_rad=stalled[j][2]-abs(target[j]),
                           stall_actual_step_rad=stalled[j][1]-abs(actual[j]),
                           stall_required_step_rad=_required_progress(stalled[j], target[j]),
                           stage='stalled', stalled_joint=j+1,
                           stalled_joints=[i+1 for i in blocked],
                           stop_sample=_sample(state, now-requested_at, now, actual, target, frames))
            raise RuntimeError(f'{label} 回零{phase}失败，J{j+1} 未向零位推进，'
                               f'实测 {math.degrees(actual[j]):+.3f}°，参考 '
                               f'{math.degrees(target[j]):+.3f}°，偏差 {math.degrees(errors[j]):+.3f}°')
        if finished is not None:
            if now-finished > 2.:
                phase = '撤除积分复核' if releasing else '到位'
                raise RuntimeError(f'{label} 回零{phase}超时，'+worst(actual))
            # Keep the original settling deadline and all fault checks during
            # release. Count only fresh feedback after a full zero-torque group.
            if not releasing or released:
                settled = _settle_window(settled, now, actual)
                if settled and now-settled[0] >= .3:
                    if not mit_integral or released or not any(torque):
                        metrics.update(stage='complete', settled_s=now-requested_at,
                                       in_tolerance_s=settled[0]-requested_at)
                        return
                    releasing = True
                    settled = None
                    metrics.update(stage='releasing', compensated_rad=actual.copy(),
                                   release_started_s=now-requested_at)
                    note('MIT 回零已停稳，逐步撤除积分力矩并复核零位')
        elif now-begin > timeout:
            raise RuntimeError(f'{label} 回零跟随进度超时，'+worst(actual))
        dt = min(interval, PERIOD*1.2)
        if lag > .030:
            metrics['slowed_groups'] += 1
        if releasing:
            decrement = I_SLEW * min(interval, PERIOD)
            torque = [math.copysign(max(0., abs(t)-decrement), t) for t in torque]
        elif mit_integral:
            # Use only the previously sent reference, never the upcoming one.
            torque = [integral_step(prev, q, interval, ref)
                      for prev, q, ref in zip(torque, actual, target)]
            metrics['peak_integral_nm'] = [max(peak, abs(t)) for peak, t in
                                           zip(metrics['peak_integral_nm'], torque)]
        group = [servo_step(q, ref, v, cap, dt)
                 for q, ref, v, cap in zip(actual, target, velocities, caps)]
        target = [p for p, _ in group]
        velocities = [v for _, v in group]
        if distance(actual, target) > FOLLOWING_ERROR:
            raise RuntimeError(f'{label} 回零下一步跟随误差超限，'+worst([a-b for a,b in zip(actual,target)]))
        frames = [mit_payload(p, v, toward_zero=True, axis=j, torque_nm=torque[j])
                  for j, (p, v) in enumerate(group)]
        last = now
        echoes = dict(enumerate(frames, 0x15A))
        refreshed = _send_group(frames, last_mode, now, send, check)
        if refreshed != last_mode:
            echoes[MIT_MODE_FRAME[0]] = MIT_MODE_FRAME[1]
            metrics['mode_frames'] += 1
            last_mode = refreshed
        if not metrics['groups']:
            metrics['first_group_s'] = time.monotonic()-requested_at
        metrics['groups'] += 1
        if mit_integral:
            metrics['last_integral_nm'] = torque.copy()
        if releasing and not released and not any(torque):
            released = True
            metrics.update(stage='verifying', zero_torque_sent_s=time.monotonic()-requested_at)
            note('MIT 已发送零前馈，复核六轴停稳')
        for j, pair in enumerate(group):
            if pair == (0., 0.) and metrics['joint_zero_sent_s'][j] is None:
                metrics['joint_zero_sent_s'][j] = time.monotonic()-requested_at
        if finished is None and not any(target) and not any(velocities):
            finished = time.monotonic()
            metrics.update(stage='settling', zero_sent_s=finished-requested_at)
            # Start a fresh observation for axes that actually approached zero.
            # An axis that never started must retain its original stop deadline.
            for j, q in enumerate(actual):
                if stalled[j] is not None and abs(start[j])-abs(q) >= STALL_STEP:
                    stalled[j] = finished, abs(q), 0.
            note(f'{label} 零位目标已发送，等待停稳')
        if finished is None and now-last_note >= .5:
            note(f'{label} 回零 最大剩余角 {math.degrees(max(map(abs,actual))):.2f}°')
            last_note = now
        actual = read_joints(reader, state, check, None, until=last+PERIOD, echoes=echoes)


def save_report(report):
    """Write diagnostics only after transmission has stopped."""
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    path = LOG_DIR / f"{report['started_ns']}.json"
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8')
