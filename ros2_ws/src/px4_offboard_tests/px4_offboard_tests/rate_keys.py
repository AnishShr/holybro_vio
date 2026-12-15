#!/usr/bin/env python3
"""Keyboard for rate_manual: publishes body rates p, q, r and thrust T as px4_msgs/VehicleRatesSetpoint on
rate_input.topic, at keys.publish_hz. It sends nothing to PX4 itself: rate_manual checks the commands and forwards
them. Run it in its own terminal (it reads the keys there; a launch file can't pass keys on), and keep that terminal
focused while flying.

    ros2 run px4_offboard_tests rate_keys [--config rate_manual.yaml]   # a bare name: this package's config

The keys are keys.layout in the config (one key per action: a character, or up / down / left / right / space /
enter).
The configs in this package use:
    Up / Down       pitch: nose down / nose up                   q -/+  (pitch rate, FRD)
    Left / Right    roll: left side down / right side down       p -/+
    j / l           yaw: nose left / nose right                  r -/+
    i / k           height hold on: climb rate up / down by keys.height_hold.climb_step_mps; it stays there
                    off: thrust up / down by keys.thrust_step; it stays there
    h               height hold on: climb rate 0, hold the height the drone is at now
                    off: thrust back to keys.hover_thrust
    c               stop all turning now
    x               end the session: PX4 holds the spot, then lands on it (session.land_topic)
    Ctrl-C          quit: the commands stop and rate_manual hands back to PX4 after rate_input.timeout_s
Arrows instead of W A S D, and no Space: in CARLA-Air those keys wake its own drone controller when its window has
focus, and P there toggles its physics.

One press is a pulse: keys.rate_dps for keys.pulse_s, so a tap turns the drone by rate x pulse (3 deg with 30 deg/s
and 0.1 s). Holding a key repeats it once the keyboard's auto-repeat starts (after about 0.5 s), which turns the
drone steadily at the key's rate. Between pulses the rates are 0: the drone stops turning but keeps its tilt, so
tap the opposite key as often to level it again. A tilted drone needs a little more thrust to hold its height.

Height hold (keys.height_hold.enabled; the user, 2026-12-15). No fixed T hovers a drone for long: 0.001 off is
0.013 m/s^2, out of a 1 m band in about 12 s, and gz_x500 rose out of it so. With the hold, rate_keys closes the
height loop itself from PX4's local position and attitude, and only p, q, r stay yours. It is PX4's altitude control
(PositionControl, z only, as rate_control.py's px4_cascade):
    climb rate    = yours + position_p x (held height - height), within +-climb_max_mps
    acceleration  = velocity_p x (climb rate - vertical speed) + velocity_i's integral (within +-velocity_i_max)
    T             = hover_thrust x (1 + acceleration / g) / cos(tilt), within output_limits
It runs only while PX4 flies rates only (vehicle_control_mode: rate_manual's session). Before that T is
keys.hover_thrust, as without the hold; at the handover it holds the height the drone is at, climb rate 0. With the
hold on, rate_keys sends nothing while PX4's attitude or local position (height and vertical speed valid) is older
than height_hold.telemetry_max_age_s, or before PX4's vehicle_control_mode came: rate_manual then doesn't hand over,
and during the session hands back to PX4 after rate_input.timeout_s. The loop runs where rate_keys runs: on the X650
start it on the Jetson over ssh (it reads the ssh terminal), not on the laptop over the Wi-Fi.

The status line (keys.status_hz) shows what is being sent and, from PX4, what the drone does. Display only: it
doesn't change the commands.
    T 0.729 p+0.00 q+0.00 r+0.00 | hold 1.50 m | roll -0.2 pitch +0.1 | h 1.49 up -0.01 xy 0.06
    T thrust, p q r rad/s | the height hold: "hold <m>" the held height, "climb <m/s>" your climb rate, "hold
    waits" PX4 isn't flying rates only yet (T = hover_thrust); none without the hold | roll pitch deg | h height
    above PX4's local origin (the start spot) m, up vertical speed m/s (+ climbing), xy horizontal speed m/s. "--" =
    no PX4 data in the last 0.5 s. "NOT SENDING (<why>)" in front: the hold's PX4 data is missing or too old.
"""

import argparse
import math
import os
import select
import shutil
import sys
import termios
import threading
import time
import tty

import rclpy
from px4_msgs.msg import VehicleAttitude, VehicleControlMode, VehicleLocalPosition, VehicleRatesSetpoint
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Empty

if __package__:
    from .rate_control import G, Params, clamp
else:  # run as a file next to rate_control.py
    from rate_control import G, Params, clamp

ACTIONS = ('pitch_down', 'pitch_up', 'roll_left', 'roll_right', 'yaw_left', 'yaw_right',
           'thrust_up', 'thrust_down', 'hover_thrust', 'stop_turning', 'land')
NAMED_KEYS = ('up', 'down', 'left', 'right', 'space', 'enter')
ARROWS = {'A': 'up', 'B': 'down', 'C': 'right', 'D': 'left'}   # ESC [ A..D, or ESC O A..D (application mode)
# The numpad in application-keypad mode (ESC O <x>); with NumLock on, most terminals send the plain characters.
KEYPAD = {**{chr(ord('p') + n): str(n) for n in range(10)}, 'k': '+', 'm': '-', 'j': '*', 'o': '/', 'n': '.',
          'M': 'enter', 'X': '='}
TELEMETRY_MAX_AGE_S = 0.5     # older PX4 data shows as "--" (display only)


def default_config() -> str:
    """This package's config/rate_manual.yaml, when no --config is given (looked up only then)."""
    return config_path('rate_manual.yaml')


def config_path(value: str) -> str:
    """--config: a bare file name is looked up in this package's config folder (as the launch files do); a path
    is used as given."""
    path = os.path.expanduser(value)
    if os.sep in path:
        return os.path.abspath(path)
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    try:
        return os.path.join(get_package_share_directory('px4_offboard_tests'), 'config', path)
    except PackageNotFoundError:
        raise SystemExit(f'px4_offboard_tests is not installed here: give --config as a path, not "{value}"')


def read_layout(layout: Params, actions) -> dict:
    """keys -> action from a layout section with one key per action (a character, or a NAMED_KEYS name)."""
    action_of = {}
    for action in actions:
        key = str(layout.get(action)).strip().lower()
        if not (key in NAMED_KEYS or (len(key) == 1 and key.isprintable() and key != ' ')):
            layout.fail((action,), f'must be one character, or {", ".join(NAMED_KEYS)}; got {key!r}')
        if key in action_of:
            layout.fail((action,), f'"{key}" is already {action_of[key]}')
        action_of[key] = action
    return action_of


def split_keys(text: str):
    """Key names from raw terminal input: arrow escape sequences as up / down / left / right, application-keypad
    sequences as the numpad's characters, ' ' as space, Enter as enter, other characters lower-cased. Other escape
    sequences (F keys, Home, Ctrl+arrow ...) are skipped. Returns (names, the unfinished escape sequence at the
    end, to put in front of the next read)."""
    names, i = [], 0
    while i < len(text):
        c = text[i]
        if c != '\x1b':
            names.append('space' if c == ' ' else 'enter' if c in '\r\n' else c.lower())
            i += 1
            continue
        if i + 1 >= len(text):
            return names, text[i:]
        if text[i + 1] not in '[O':          # a lone Esc, then an ordinary key
            i += 1
            continue
        j = i + 2                            # parameters up to the final byte @..~
        while j < len(text) and not '@' <= text[j] <= '~':
            j += 1
        if j >= len(text):
            return names, text[i:]
        if j == i + 2 and text[j] in ARROWS:
            names.append(ARROWS[text[j]])
        elif j == i + 2 and text[i + 1] == 'O' and text[j] in KEYPAD:
            names.append(KEYPAD[text[j]])
        i = j + 1
    return names, ''


class KeyState:
    """Pulses per axis (p, q, r) and the thrust, from the key presses."""

    def __init__(self, p: Params):
        k = p.section('keys')
        self.publish_hz = k.positive('publish_hz')
        self.status_hz = k.positive('status_hz')
        self.rate_rp = math.radians(k.positive('rate_dps', 'roll_pitch'))
        self.rate_yaw = math.radians(k.positive('rate_dps', 'yaw'))
        self.pulse_s = k.positive('pulse_s')
        self.hover = k.positive('hover_thrust')
        self.step = k.positive('thrust_step')

        o = p.section('output_limits')
        self.thrust_min = o.positive('thrust_min')
        self.thrust_max = o.positive('thrust_max')
        if not self.thrust_min < self.hover < self.thrust_max:
            k.fail(('hover_thrust',), 'must be between output_limits.thrust_min and thrust_max')
        if self.rate_rp > math.radians(o.positive('rate_max_dps', 'roll_pitch')) or \
                self.rate_yaw > math.radians(o.positive('rate_max_dps', 'yaw')):
            k.fail(('rate_dps',), 'must not exceed output_limits.rate_max_dps')
        timeout = p.section('rate_input').positive('timeout_s')
        if 3.0 / self.publish_hz > timeout:
            k.fail(('publish_hz',), f'too low: rate_manual needs a command at least every rate_input.timeout_s '
                                    f'{timeout:.2f} s (publish at least 3 per timeout)')
        self.hold = HeightHold(k, self.hover, self.thrust_min, self.thrust_max)

        self.action_of = read_layout(k.section('layout'), ACTIONS)        # key name -> action
        self.key_of = {a: key for key, a in self.action_of.items()}     # action -> key name

        self.thrust = self.hover
        self.rate = [0.0, 0.0, 0.0]        # the pulse rate per axis (p, q, r)
        self.until = [0.0, 0.0, 0.0]       # the pulse end per axis (monotonic seconds)
        self.pulses = {'pitch_down': (1, -self.rate_rp), 'pitch_up': (1, +self.rate_rp),
                       'roll_left': (0, -self.rate_rp), 'roll_right': (0, +self.rate_rp),
                       'yaw_left': (2, -self.rate_yaw), 'yaw_right': (2, +self.rate_yaw)}

    def help(self) -> str:
        k = {a: self.key_of[a].capitalize() if len(self.key_of[a]) > 1 else self.key_of[a] for a in ACTIONS}
        if self.hold.enabled:
            height = (f'{k["thrust_up"]}/{k["thrust_down"]} climb rate up/down  {k["hover_thrust"]} hold the '
                      f'height here')
            status = 'T, p q r rad/s | height hold | '
        else:
            height = f'{k["thrust_up"]}/{k["thrust_down"]} thrust up/down  {k["hover_thrust"]} hover thrust'
            status = 'T, p q r rad/s | '
        return (f'rate_keys: {k["pitch_down"]}/{k["pitch_up"]} pitch (nose down/up)  '
                f'{k["roll_left"]}/{k["roll_right"]} roll (left/right down)  {k["yaw_left"]}/{k["yaw_right"]} yaw\n'
                f'           {height}  {k["stop_turning"]} stop turning  {k["land"]} end + land  Ctrl-C quit\n'
                f'           status: {status}roll pitch deg | h height above PX4\'s origin m, up / xy speed m/s')

    def key(self, name: str, now: float):
        """Applies one key (a split_keys name); returns 'land' for the land key."""
        action = self.action_of.get(name)
        if action in self.pulses:
            axis, rate = self.pulses[action]
            self.rate[axis], self.until[axis] = rate, now + self.pulse_s
        elif action in ('thrust_up', 'thrust_down', 'hover_thrust') and self.hold.enabled:
            self.hold.key(action)
        elif action == 'thrust_up':
            self.thrust = min(self.thrust_max, round(self.thrust + self.step, 4))
        elif action == 'thrust_down':
            self.thrust = max(self.thrust_min, round(self.thrust - self.step, 4))
        elif action == 'hover_thrust':
            self.thrust = self.hover
        elif action == 'stop_turning':
            self.until = [0.0, 0.0, 0.0]
        elif action == 'land':
            return 'land'
        return None

    def rates(self, now: float):
        return tuple(self.rate[i] if now < self.until[i] else 0.0 for i in range(3))

    def thrust_now(self, now: float, telemetry) -> tuple:
        """(T to send, the height hold's state for the status line), or (None, why nothing may be sent)."""
        if not self.hold.enabled:
            return self.thrust, ''
        return self.hold.update(now, telemetry)


class HeightHold:
    """keys.height_hold: the height loop rate_keys closes itself while PX4 flies rates only (module docstring)."""

    def __init__(self, k: Params, hover: float, thrust_min: float, thrust_max: float):
        h = k.section('height_hold')
        self.enabled = h.flag('enabled')
        self.climb_step = h.positive('climb_step_mps')
        self.climb_max = h.positive('climb_max_mps')
        self.pos_p = h.positive('position_p')
        self.vel_p = h.positive('velocity_p')
        self.vel_i = h.not_negative('velocity_i')
        self.vel_i_max = h.not_negative('velocity_i_max')
        self.max_age = h.positive('telemetry_max_age_s')
        if self.climb_step > self.climb_max:
            h.fail(('climb_step_mps',), 'must not exceed climb_max_mps')
        self.hover, self.thrust_min, self.thrust_max = hover, thrust_min, thrust_max
        self.cmode = None          # PX4's latest VehicleControlMode (the executor thread fills it in)
        self.engaged = False       # PX4 flies rates only, and the loop runs
        self.climb = 0.0           # your climb rate, m/s, + up
        self.target = math.nan     # the held height, m above PX4's local origin
        self.capture = False       # hold the height the drone is at, at the next step
        self.integral = 0.0        # m/s^2, + up
        self.last = None           # monotonic time of the last step (None: no integration over a gap)

    def attach(self, node, p: Params) -> None:
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        node.create_subscription(VehicleControlMode, str(p.get('px4_topics', 'vehicle_control_mode')),
                                 self._on_cmode, qos)

    def _on_cmode(self, msg) -> None:
        self.cmode = msg

    def key(self, action: str) -> None:
        """thrust_up / thrust_down: climb rate up / down one step; hover_thrust: climb rate 0, hold here."""
        if action == 'hover_thrust':
            self.climb = 0.0
        else:
            step = self.climb_step if action == 'thrust_up' else -self.climb_step
            self.climb = clamp(round(self.climb + step, 3), -self.climb_max, self.climb_max)
        if self.climb == 0.0:
            self.capture = True

    def _telemetry_problem(self, now: float, telemetry):
        """Why the loop can't run on PX4's data now, or None."""
        if telemetry.att is None:
            return 'no PX4 attitude yet'
        if now - telemetry.att_t > self.max_age:
            return f'PX4 attitude {now - telemetry.att_t:.2f} s old'
        if telemetry.lpos is None:
            return 'no PX4 local position yet'
        if now - telemetry.lpos_t > self.max_age:
            return f'PX4 local position {now - telemetry.lpos_t:.2f} s old'
        if not (telemetry.lpos.z_valid and telemetry.lpos.v_z_valid):
            return 'PX4 height / vertical speed not valid'
        if self.cmode is None:
            return 'no vehicle_control_mode from PX4 yet'
        return None

    def update(self, now: float, telemetry) -> tuple:
        """One step: (T, state text) or (None, why nothing may be sent)."""
        problem = self._telemetry_problem(now, telemetry)
        if problem:
            self.last = None
            return None, problem
        m = self.cmode
        if not (m.flag_control_offboard_enabled and m.flag_control_rates_enabled
                and not m.flag_control_attitude_enabled and not m.flag_control_position_enabled):
            self.engaged = False       # PX4's own loops fly (before the handover, after the handback)
            return self.hover, 'hold waits'
        att, lpos = telemetry.att, telemetry.lpos
        height, up = -float(lpos.z), -float(lpos.vz)
        if not self.engaged:           # the handover: hold the height the drone is at
            self.engaged, self.climb, self.capture, self.integral, self.last = True, 0.0, True, 0.0, None
        if self.capture or self.climb != 0.0:   # while climbing the held height follows; on release it stays
            self.target, self.capture = height, False
        climb_sp = clamp(self.climb + self.pos_p * (self.target - height), -self.climb_max, self.climb_max)
        err = climb_sp - up
        if self.last is not None:
            dt = min(now - self.last, 0.1)
            self.integral = clamp(self.integral + self.vel_i * err * dt, -self.vel_i_max, self.vel_i_max)
        self.last = now
        acc = self.vel_p * err + self.integral                     # m/s^2, + up
        w, x, y, z = (float(v) for v in att.q)
        cos_tilt = max(1.0 - 2.0 * (x * x + y * y), 0.5)            # body z against the vertical
        thrust = clamp(self.hover * (1.0 + acc / G) / cos_tilt, self.thrust_min, self.thrust_max)
        state = f'hold {self.target:.2f} m' if self.climb == 0.0 else f'climb {self.climb:+.2f} m/s'
        return thrust, state


class Telemetry:
    """PX4's attitude and local position, for the status line and rate_keys' height hold (the executor thread fills
    it in; the times are arrival times, time.monotonic)."""

    def __init__(self, node, p: Params):
        t = p.section('px4_topics')
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.att, self.att_t = None, -math.inf
        self.lpos, self.lpos_t = None, -math.inf
        node.create_subscription(VehicleAttitude, str(t.get('vehicle_attitude')), self._on_att, qos)
        node.create_subscription(VehicleLocalPosition, str(t.get('vehicle_local_position')), self._on_lpos, qos)

    def _on_att(self, msg):
        self.att, self.att_t = msg, time.monotonic()

    def _on_lpos(self, msg):
        self.lpos, self.lpos_t = msg, time.monotonic()

    def text(self, now: float) -> str:
        att, lpos = self.att, self.lpos
        if att is not None and now - self.att_t <= TELEMETRY_MAX_AGE_S:
            w, x, y, z = (float(v) for v in att.q)
            roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
            pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))))
            tilt = f'roll {roll:+.1f} pitch {pitch:+.1f}'
        else:
            tilt = 'roll -- pitch --'
        if lpos is not None and now - self.lpos_t <= TELEMETRY_MAX_AGE_S and lpos.z_valid and lpos.v_z_valid:
            xy = f'{math.hypot(lpos.vx, lpos.vy):.2f}' if lpos.v_xy_valid else '--'
            pos = f'h {-lpos.z:.2f} up {-lpos.vz:+.2f} xy {xy}'
        else:
            pos = 'h -- up -- xy --'
        return f'{tilt} | {pos}'


def main() -> int:
    parser = argparse.ArgumentParser(description='Keyboard for rate_manual: publishes body rates + thrust.')
    parser.add_argument('--config', help="YAML settings file: a bare file name is looked up in this package's "
                                         'config folder, a path is used as given (default: rate_manual.yaml)')
    args, ros_args = parser.parse_known_args()
    p = Params.load(config_path(args.config) if args.config else default_config())
    keys = KeyState(p)
    topic = str(p.get('rate_input', 'topic'))
    land_topic = str(p.get('session', 'land_topic'))
    if not sys.stdin.isatty():
        raise SystemExit('rate_keys reads the keyboard: run it in a terminal (ros2 run px4_offboard_tests '
                         'rate_keys), not from a launch file')

    rclpy.init(args=[sys.argv[0]] + list(ros_args), signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('rate_keys')
    pub = node.create_publisher(VehicleRatesSetpoint, topic, QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE))
    land_pub = node.create_publisher(Empty, land_topic, QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=5, reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE))
    telemetry = Telemetry(node, p)
    hold = keys.hold
    if hold.enabled:
        hold.attach(node, p)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)   # the PX4 subscriptions; keys stay here
    spinner.start()

    taps = (f'One tap = {math.degrees(keys.rate_rp * keys.pulse_s):.1f} deg roll / pitch, '
            f'{math.degrees(keys.rate_yaw * keys.pulse_s):.1f} deg yaw')
    if hold.enabled:
        print(f'Publishing on {topic} at {keys.publish_hz:.0f} Hz with the height hold: T = the hover thrust '
              f'{keys.hover:.3f} until PX4 flies rates only, then held at the handover height; one climb step '
              f'{hold.climb_step:g} m/s (at most {hold.climb_max:g}). Nothing is sent while PX4\'s attitude or '
              f'local position is older than {hold.max_age:g} s. {taps}.')
    else:
        print(f'Publishing on {topic} at {keys.publish_hz:.0f} Hz, T starts at the hover thrust {keys.hover:.3f}. '
              f'{taps}; one thrust step {keys.step:g}. No height hold: the height drifts unless you trim it.')
    print(keys.help())
    print('Keep this terminal focused while flying.')
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    pending = ''
    try:
        tty.setcbreak(fd)   # keys arrive one by one, unechoed; Ctrl-C still raises KeyboardInterrupt
        period = 1.0 / keys.publish_hz
        status_period = 1.0 / keys.status_hz
        next_pub = time.monotonic()
        next_status = next_pub
        sent, state = None, 'starting'       # the last T sent (None: nothing) and the hold's state
        engaged = False
        while rclpy.ok():
            ready, _, _ = select.select([fd], [], [], max(0.0, min(next_pub, next_status) - time.monotonic()))
            if ready:
                now = time.monotonic()
                names, pending = split_keys(pending + os.read(fd, 64).decode(errors='ignore'))
                for name in names:
                    if keys.key(name, now) == 'land':
                        land_pub.publish(Empty())
                        sys.stdout.write(f'\r\x1b[KLand requested on {land_topic}\n')
                        next_status = now
            now = time.monotonic()
            if now >= next_pub:
                p_, q_, r_ = keys.rates(now)
                sent, state = keys.thrust_now(now, telemetry)
                if sent is not None:
                    msg = VehicleRatesSetpoint()
                    msg.timestamp = node.get_clock().now().nanoseconds // 1000
                    msg.roll, msg.pitch, msg.yaw = p_, q_, r_
                    msg.thrust_body = [0.0, 0.0, -sent]
                    pub.publish(msg)
                if hold.engaged != engaged:
                    engaged = hold.engaged
                    sys.stdout.write('\r\x1b[K' + (f'Height hold: PX4 flies rates only, holding {hold.target:.2f} m\n'
                                                   if engaged else 'Height hold: PX4 flies by itself again\n'))
                next_pub = max(next_pub + period, now)
            if now >= next_status:
                p_, q_, r_ = keys.rates(now)
                if sent is None:
                    head = f'NOT SENDING ({state})'
                else:
                    head = f'T {sent:.3f} p{p_:+.2f} q{q_:+.2f} r{r_:+.2f}' + (f' | {state}' if state else '')
                line = f'{head} | {telemetry.text(now)}'
                width = shutil.get_terminal_size((100, 24)).columns - 1
                sys.stdout.write('\r' + line[:width] + '\x1b[K')
                sys.stdout.flush()
                next_status = max(next_status + status_period, now)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        print('\nrate_keys stopped: no more commands (rate_manual hands back to PX4 after rate_input.timeout_s)')
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
