#!/usr/bin/env python3
"""Keyboard for rate_manual: publishes body rates p, q, r and thrust T as px4_msgs/VehicleRatesSetpoint on
rate_input.topic, at keys.publish_hz. It sends nothing to PX4 itself: rate_manual checks the commands and forwards
them. Run it in its own terminal (it reads the keys there; a launch file can't pass keys on), and keep that terminal
focused while flying.

    ros2 run px4_offboard_tests rate_keys [--config rate_manual.yaml]   # a bare name: this package's config

The keys are keys.layout in the config (one key per action: a character, or up / down / left / right / space /
enter).
rate_manual.yaml (the X650's) and rate_manual_sitl.yaml use the height hold and damped rates' level + brake
(the user, 2026-12-15; angle mode off; "off": without them):
    Up / Down       a pitch-rate pulse, nose down / nose up, q -/+ (FRD); the pitch stays within
                    keys.damping.tilt_max_deg, and release_s after the last pulse the drone levels and brakes
                    off: the pulse's tilt stays
    Left / Right    a roll-rate pulse, left side down / right side down, p -/+; as Up / Down
    j / l           yaw: a yaw-rate pulse, nose left / nose right, r -/+
    i / k           climb rate up / down by keys.height_hold.climb_step_mps; it stays there
                    off: thrust up / down by keys.thrust_step; it stays there
    h               climb rate 0, hold the height the drone is at now
                    off: thrust back to keys.hover_thrust
    c               stop all turning now (then the drone levels and brakes)
    x               end the session: PX4 holds the spot, then lands on it (session.land_topic)
    Ctrl-C          quit: the commands stop and rate_manual hands back to PX4 after rate_input.timeout_s
                    (with rate_input.hold_last rate_keys first asks for the landing, as x: rate_manual would
                    otherwise keep flying the last command)
With keys.angle_mode on instead of damping.level / brake, the arrows set a roll / pitch angle by angle_step_deg that
stays, and c levels (below). rate_manual_continuous_sitl.yaml (SITL only) turns the height hold off, damps T instead
(damping.vertical) and makes the rate keys held (below): there Up / Down, Left / Right and j / l turn the pitch,
roll and yaw rate while held down, i / k step the thrust (it stays), and an axis let go levels and brakes.
Arrows instead of W A S D, and no Space: in CARLA-Air those keys wake its own drone controller when its window has
focus, and P there toggles its physics.

A rate key is a pulse: keys.rate_dps for keys.pulse_s, so a tap turns the drone by rate x pulse (4.5 deg of yaw with
45 deg/s and 0.1 s). Holding a key repeats it once the keyboard's auto-repeat starts (after about 0.5 s). Between
pulses the rate is 0: the drone stops turning. Without angle mode the arrows are such pulses too (3 deg of tilt with
30 deg/s). Without damping.level the drone keeps its tilt between them: tap the opposite key as often to level it
again. With it (the X650's configs) the tilt stays within tilt_max_deg (a tap ~0.5 deg at 2 deg, a held key settles
at the limit) and the drone levels and brakes release_s after the last pulse.

keys.rates: held (the user, 2026-12-15; rate_manual_continuous_sitl.yaml): a rate key turns keys.rate_dps while it
is held down and 0 once let go, as twist_keys' release x11: the X11 key state (XQueryKeymap, DISPLAY), so not over
ssh. A key starts only when it arrives in this terminal; a quick tap turns at least keys.tap_s; a long hold stops
as the key comes up. Several keys at once work; per axis the latest press wins. T stays where i / k put it.

keys.rates: sticky (the user, 2026-12-15) instead of pulse: a rate key steps that
axis's rate by keys.rate_step_dps and the rate stays on, as T does with i / k: the drone keeps turning (a roll rate
keeps rolling it) until you step it back or press c (all rates 0). Within output_limits.rate_max_dps. Angle mode
still takes the arrows when it is on.

Damped rates (keys.damping; the user, 2026-12-15, after continuous rates and thrust alone proved unflyable from the
keyboard). p, q, r and T stay yours; while PX4 flies rates only rate_keys adds damping on what they leave drifting:
    vertical   T is the vertical thrust: T_out = (T - hover x up speed / (g x tau)) / cos(tilt). A vertical speed
               decays with tau (vertical_time_constant_s), so T above the hover thrust gives a steady climb of
               (T - hover) g tau / hover m/s (0.0067 m/s per 0.0005), not a growing one, and a tilt doesn't cost
               height
    level      on an axis with no rate of yours (sticky: that axis at 0, e.g. after c; pulse: release_s after its last
               pulse), roll / pitch go back to level: P on the attitude error (level_p, as AngleMode). An axis with
               your rate on gets your rate (held: an axis is free once its key is up), kept within +-tilt_max_deg:
               near the limit the rate fades (at most level_p x the angle left), so holding a key settles the
               tilt at the limit instead of rolling on (the user, 2026-12-15: roll / pitch overshot, yaw didn't)
    brake      (with level) the free axes lean against the horizontal speed instead of level: brake_p (m/s^2)/(m/s),
               at most brake_tilt_max_deg, so a released drone stops. No position hold: it stops where it is
Let go of everything (c, h) and the drone levels, stops and stays near its height. Not with angle mode (level /
brake) or the height hold (vertical): the X650's configs use level + brake with the height hold.

Rate_keys sends p, q, r and T only, whatever is on: PX4 gets body rates and thrust from it. The holds are loops
rate_keys closes itself on PX4's attitude and local position, while PX4 flies rates only (vehicle_control_mode:
rate_manual's session). Before that, T is keys.hover_thrust and the drone is kept level; at the handover the
drone holds the height it is at, level. With a hold on, rate_keys sends nothing while PX4's attitude (and, for the
height hold, local position with height and vertical speed valid) is older than keys.telemetry_max_age_s, or before
PX4's vehicle_control_mode came: rate_manual then doesn't hand over, and during the session hands back to PX4 after
rate_input.timeout_s. The loops run where rate_keys runs: on the X650 start it on the Jetson over ssh (it reads the
ssh terminal), not on the laptop over the Wi-Fi.

Height hold (keys.height_hold.enabled; the user, 2026-12-15). No fixed T hovers a drone for long: 0.001 off is
0.013 m/s^2, out of a 1 m band in about 12 s, and gz_x500 rose out of it so. The hold is PX4's altitude control
(PositionControl, z only, as rate_control.py's px4_cascade):
    climb rate    = yours + position_p x (held height - height), within +-climb_max_mps
    acceleration  = velocity_p x (climb rate - vertical speed) + velocity_i's integral (within +-velocity_i_max)
    T             = hover_thrust x (1 + acceleration / g) / cos(tilt), within output_limits
In SITL (2026-12-15) it held within 2 cm, also at 6 deg of tilt.

Angle mode (keys.angle_mode.enabled; the user, 2026-12-15). Rate pulses leave the tilt where they put it, so the
drone keeps accelerating (gz_x500 drifted into the 4 m fence). In angle mode the arrows set a roll / pitch angle
that stays, and the angle loop is PX4's attitude control (AttitudeControl, as in Stabilized; roll and pitch only):
    q_sp  = (target roll, target pitch, the current heading)
    p, q  = 2 x attitude_p x the vector part of q^-1 q_sp, within +-rate_max_dps
It holds the tilt you set, not the position: speed the drone has stays until you lean against it (1 deg of tilt =
0.17 m/s^2), and c levels it. The heading isn't held: r is the yaw keys' pulses.

The status line (keys.status_hz) shows what is being sent and, from PX4, what the drone does. Display only: it
doesn't change the commands.
    T 0.7283 p+0.0 q+0.0 r+0.0 | hold 1.50 m | damped: levels+brakes | roll -0.2 pitch +0.1 | h 1.49 up -0.01 xy 0.06
    T thrust, p q r deg/s (what is sent) | the height hold: "hold <m>" the held height, "climb <m/s>" your climb
    rate | angle mode: "level" or the target "roll <deg> pitch <deg>" | damping: "damped: levels+brakes" (or "your
    p, pitch levels+brakes": which axes are yours), "T yours <T>" your thrust before the damping | ("holds wait": PX4
    isn't flying rates only yet) | roll pitch deg | h height above PX4's local origin (the start spot) m, up
    vertical speed m/s (+ climbing), xy horizontal speed m/s. "--" = no PX4 data in the last 0.5 s.
    "NOT SENDING (<why>)" in front: a hold's PX4 data is missing or too old.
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
    from .rate_control import G, Params, clamp, heading_of, q_conj, q_mul, roll_pitch_of
else:  # run as a file next to rate_control.py
    from rate_control import G, Params, clamp, heading_of, q_conj, q_mul, roll_pitch_of

ACTIONS = ('pitch_down', 'pitch_up', 'roll_left', 'roll_right', 'yaw_left', 'yaw_right',
           'thrust_up', 'thrust_down', 'hover_thrust', 'stop_turning', 'land')
NAMED_KEYS = ('up', 'down', 'left', 'right', 'space', 'enter')
ARROWS = {'A': 'up', 'B': 'down', 'C': 'right', 'D': 'left'}   # ESC [ A..D, or ESC O A..D (application mode)
# The numpad in application-keypad mode (ESC O <x>); with NumLock on, most terminals send the plain characters.
KEYPAD = {**{chr(ord('p') + n): str(n) for n in range(10)}, 'k': '+', 'm': '-', 'j': '*', 'o': '/', 'n': '.',
          'M': 'enter', 'X': '='}
TELEMETRY_MAX_AGE_S = 0.5     # older PX4 data shows as "--" (display only)


RATE_MODES = ('pulse', 'sticky', 'held')


def open_x11():
    """twist_keys' X11Keys (the X server's key state), imported here: twist_keys imports this module."""
    if __package__:
        from .twist_keys import X11Keys
    else:
        from twist_keys import X11Keys
    return X11Keys()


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
    """What the keys ask for (rate pulses, thrust, the holds' set points), and the command sent from it."""

    def __init__(self, p: Params, keycodes=None):
        """keycodes: key name -> set of X keycodes (rates: held), e.g. twist_keys.X11Keys().keycodes."""
        k = p.section('keys')
        self.publish_hz = k.positive('publish_hz')
        self.status_hz = k.positive('status_hz')
        self.rate_rp = math.radians(k.positive('rate_dps', 'roll_pitch'))
        self.rate_yaw = math.radians(k.positive('rate_dps', 'yaw'))
        self.pulse_s = k.positive('pulse_s')
        mode = str(k.get('rates'))
        if mode not in RATE_MODES:
            k.fail(('rates',), f'"{mode}": use {", ".join(RATE_MODES)}')
        self.sticky = mode == 'sticky'
        self.held_keys = mode == 'held'
        self.tap_s = k.positive('tap_s')
        self.step_rp = math.radians(k.positive('rate_step_dps', 'roll_pitch'))
        self.step_yaw = math.radians(k.positive('rate_step_dps', 'yaw'))
        self.hold_last = p.section('rate_input').flag('hold_last')   # rate_manual keeps flying the last command
        self.hover = k.positive('hover_thrust')
        self.step = k.positive('thrust_step')
        self.max_age = k.positive('telemetry_max_age_s')

        o = p.section('output_limits')
        self.thrust_min = o.positive('thrust_min')
        self.thrust_max = o.positive('thrust_max')
        if not self.thrust_min < self.hover < self.thrust_max:
            k.fail(('hover_thrust',), 'must be between output_limits.thrust_min and thrust_max')
        self.rate_max_rp = math.radians(o.positive('rate_max_dps', 'roll_pitch'))
        self.rate_max_yaw = math.radians(o.positive('rate_max_dps', 'yaw'))
        if self.rate_rp > self.rate_max_rp or self.rate_yaw > self.rate_max_yaw:
            k.fail(('rate_dps',), 'must not exceed output_limits.rate_max_dps')
        if self.step_rp > self.rate_max_rp or self.step_yaw > self.rate_max_yaw:
            k.fail(('rate_step_dps',), 'must not exceed output_limits.rate_max_dps')
        timeout = p.section('rate_input').positive('timeout_s')
        if 3.0 / self.publish_hz > timeout:
            k.fail(('publish_hz',), f'too low: rate_manual needs a command at least every rate_input.timeout_s '
                                    f'{timeout:.2f} s (publish at least 3 per timeout)')
        self.hold = HeightHold(k, self.hover, self.thrust_min, self.thrust_max)
        self.angle = AngleMode(k, o, p.section('abort'))
        self.damp = Damping(k, o, p.section('abort'), self.hover, self.thrust_min, self.thrust_max)
        if self.damp.level and self.angle.enabled:
            k.fail(('damping', 'level'), 'not with angle_mode.enabled: both set p, q (use one)')
        if self.damp.vertical and self.hold.enabled:
            k.fail(('damping', 'vertical'), 'not with height_hold.enabled: both set T (use one)')
        self.cmode = None          # PX4's latest VehicleControlMode (the executor thread fills it in)
        self.engaged = False       # PX4 flies rates only (rate_manual's session): the holds run

        layout = k.section('layout')
        self.action_of = read_layout(layout, ACTIONS)                   # key name -> action
        self.key_of = {a: key for key, a in self.action_of.items()}     # action -> key name

        self.thrust = self.hover
        self.rate = [0.0, 0.0, 0.0]        # per axis (p, q, r): the pulse rate, or (sticky) the rate that is on
        self.until = [0.0, 0.0, 0.0]       # the pulse end per axis (monotonic seconds; pulse only)
        self.steps = [0, 0, 0]             # (sticky) the rate per axis in rate_step_dps steps
        self.pulses = {'pitch_down': (1, -1.0), 'pitch_up': (1, +1.0), 'roll_left': (0, -1.0),
                       'roll_right': (0, +1.0), 'yaw_left': (2, -1.0), 'yaw_right': (2, +1.0)}
        self.pressed = {}                  # (held) rate action -> when its press began (monotonic s)
        self.codes, self.stop_codes = {}, set()   # (held) rate action / stop key -> X keycodes
        if self.held_keys:
            if keycodes is None:
                raise ValueError('keys.rates held needs the X keycodes')
            self.stop_codes = keycodes(self.key_of['stop_turning'])
            for action in self.pulses:
                if action in AngleMode.STEPS and self.angle.enabled:
                    continue               # angle mode takes the arrows
                self.codes[action] = keycodes(self.key_of[action])
                if not self.codes[action]:
                    layout.fail((action,), f'"{self.key_of[action]}" has no X keycode here: use another key, or '
                                           'keys.rates pulse')

    @property
    def assisted(self) -> bool:
        """A hold is on: rate_keys closes a loop on PX4's data (height hold, angle mode, damping)."""
        return self.hold.enabled or self.angle.enabled or self.damp.enabled

    def attach(self, node, p: Params) -> None:
        """The holds run only while PX4 flies rates only: PX4's vehicle_control_mode says when."""
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        node.create_subscription(VehicleControlMode, str(p.get('px4_topics', 'vehicle_control_mode')),
                                 self._on_cmode, qos)

    def _on_cmode(self, msg) -> None:
        self.cmode = msg

    def help(self) -> str:
        k = {a: self.key_of[a].capitalize() if len(self.key_of[a]) > 1 else self.key_of[a] for a in ACTIONS}
        if self.angle.enabled:
            tilt = (f'{k["pitch_down"]}/{k["pitch_up"]} pitch angle (nose down/up)  '
                    f'{k["roll_left"]}/{k["roll_right"]} roll angle (left/right down)')
            stop = f'{k["stop_turning"]} level'
        elif self.sticky or self.held_keys:
            held = ' while held' if self.held_keys else ''
            tilt = (f'{k["pitch_down"]}/{k["pitch_up"]} pitch rate{held} (nose down/up)  '
                    f'{k["roll_left"]}/{k["roll_right"]} roll rate{held} (left/right down)')
            stop = f'{k["stop_turning"]} all rates 0'
        else:
            tilt = (f'{k["pitch_down"]}/{k["pitch_up"]} pitch (nose down/up)  '
                    f'{k["roll_left"]}/{k["roll_right"]} roll (left/right down)')
            stop = f'{k["stop_turning"]} stop turning'
        if self.hold.enabled:
            height = f'{k["thrust_up"]}/{k["thrust_down"]} climb rate up/down  {k["hover_thrust"]} hold the height here'
        else:
            height = f'{k["thrust_up"]}/{k["thrust_down"]} thrust up/down  {k["hover_thrust"]} hover thrust'
        holds = [name for name, on in (('height hold', self.hold.enabled), ('angle mode', self.angle.enabled),
                                       ('damping', self.damp.enabled)) if on]
        status = 'T, p q r deg/s | ' + ''.join(f'{name} | ' for name in holds)
        yaw = 'yaw rate while held' if self.held_keys else 'yaw rate' if self.sticky else 'yaw'
        return (f'rate_keys: {tilt}  {k["yaw_left"]}/{k["yaw_right"]} {yaw}\n'
                f'           {height}  {stop}  {k["land"]} end + land  Ctrl-C quit\n'
                f'           status: {status}roll pitch deg | h height above PX4\'s origin m, up / xy speed m/s')

    def key(self, name: str, now: float):
        """Applies one key (a split_keys name); returns 'land' for the land key."""
        action = self.action_of.get(name)
        if action in AngleMode.STEPS and self.angle.enabled:
            self.angle.key(action)
        elif action in self.pulses:
            axis, sign = self.pulses[action]
            if self.held_keys:         # on while the key is down (held, update); auto-repeat keeps the start
                self.pressed.setdefault(action, now)
            elif self.sticky:          # whole steps, so stepping back returns to exactly 0
                step, top = (self.step_yaw, self.rate_max_yaw) if axis == 2 else (self.step_rp, self.rate_max_rp)
                n = int(top / step + 1e-9)
                self.steps[axis] = int(clamp(self.steps[axis] + sign, -n, n))
                self.rate[axis] = self.steps[axis] * step
            else:
                self.rate[axis] = sign * (self.rate_yaw if axis == 2 else self.rate_rp)
                self.until[axis] = now + self.pulse_s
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
            self.pressed.clear()
            if self.sticky:
                self.rate, self.steps = [0.0, 0.0, 0.0], [0, 0, 0]
            self.angle.level()
        elif action == 'land':
            return 'land'
        return None

    def held(self, now: float, down: set) -> None:
        """(rates: held) Something arrived in this terminal: the rate keys physically down now (down: the X keycodes
        down) count as pressed; the stop key down clears them. As twist_keys' release x11: only keys typed into this
        terminal start a rate, so keys pressed in another window don't fly the drone."""
        if self.stop_codes & down:
            self.pressed.clear()
            return
        for action, codes in self.codes.items():
            if codes & down:
                self.pressed.setdefault(action, now)

    def update(self, now: float, down: set) -> None:
        """(rates: held) Drops the presses that are over: the key up, and at least tap_s since the press began (a
        quick tap still turns tap_s; a long hold stops as the key comes up)."""
        for action, t0 in list(self.pressed.items()):
            if now >= t0 + self.tap_s and not (self.codes[action] & down):
                del self.pressed[action]

    def rates(self, now: float):
        """The keys' p, q, r: the pulses, the sticky rates or the held keys' (without angle mode's p, q)."""
        if self.sticky:
            return tuple(self.rate)
        if self.held_keys:             # per axis the latest press wins
            out, latest = [0.0, 0.0, 0.0], [-math.inf] * 3
            for action, t0 in self.pressed.items():
                axis, sign = self.pulses[action]
                if t0 > latest[axis]:
                    latest[axis], out[axis] = t0, sign * (self.rate_yaw if axis == 2 else self.rate_rp)
            return tuple(out)
        return tuple(self.rate[i] if now < self.until[i] else 0.0 for i in range(3))

    def free(self, now: float) -> tuple:
        """(roll, pitch): no rate of yours on that axis, so damping may level it (sticky: the axis at 0; pulse:
        damping.release_s after its last pulse, so a held key's auto-repeat gap isn't fought)."""
        if self.sticky:
            return self.steps[0] == 0, self.steps[1] == 0
        if self.held_keys:
            busy = {self.pulses[a][0] for a in self.pressed}
            return 0 not in busy, 1 not in busy
        return tuple(now >= self.until[i] + self.damp.release_s for i in (0, 1))

    def _telemetry_problem(self, now: float, telemetry):
        """Why the holds can't run on PX4's data now, or None."""
        if telemetry.att is None:
            return 'no PX4 attitude yet'
        if now - telemetry.att_t > self.max_age:
            return f'PX4 attitude {now - telemetry.att_t:.2f} s old'
        if self.hold.enabled or self.damp.vertical or self.damp.brake:
            lpos = telemetry.lpos
            if lpos is None:
                return 'no PX4 local position yet'
            if now - telemetry.lpos_t > self.max_age:
                return f'PX4 local position {now - telemetry.lpos_t:.2f} s old'
            if self.hold.enabled and not (lpos.z_valid and lpos.v_z_valid):
                return 'PX4 height / vertical speed not valid'
            if self.damp.vertical and not lpos.v_z_valid:
                return 'PX4 vertical speed not valid'
            if self.damp.brake and not lpos.v_xy_valid:
                return 'PX4 horizontal speed not valid'
        if self.cmode is None:
            return 'no vehicle_control_mode from PX4 yet'
        return None

    def command(self, now: float, telemetry) -> tuple:
        """((p, q, r), T, the holds' state for the status line), or (None, None, why nothing may be sent)."""
        rates = list(self.rates(now))
        if not self.assisted:
            return tuple(rates), self.thrust, ''
        problem = self._telemetry_problem(now, telemetry)
        if problem:
            self.hold.pause()
            return None, None, problem
        m = self.cmode
        rates_only = bool(m.flag_control_offboard_enabled and m.flag_control_rates_enabled
                          and not m.flag_control_attitude_enabled and not m.flag_control_position_enabled)
        if rates_only and not self.engaged:      # the handover: hold the height it is at, level
            self.hold.start()
            self.angle.level()
        self.engaged = rates_only
        q = tuple(float(v) for v in telemetry.att.q)
        thrust, states = self.thrust, []
        if not rates_only:             # PX4's own loops fly (before the handover, after the handback)
            self.angle.level()         # keys pressed before the handover don't carry over
            if self.hold.enabled:
                thrust = self.hover
            states.append('holds wait')
        elif self.hold.enabled:
            thrust, state = self.hold.update(now, telemetry.lpos, q)
            states.append(state)
        if rates_only and self.damp.enabled:   # your p, q, r, T, damped (Damping)
            free = self.free(now)
            if self.damp.vertical:
                thrust = self.damp.thrust(thrust, telemetry.lpos, q)
            if self.damp.level:
                rates[0], rates[1] = self.damp.rates(q, telemetry.lpos, rates[:2], free)
            states.append(self.damp.text(free, self.thrust))
        if self.angle.enabled:         # the angle loop runs before the handover too (level): its first command
            rates[0], rates[1] = self.angle.rates(q)   # after it is already the levelling one
            if rates_only:
                states.append(self.angle.text())
        return tuple(rates), thrust, ' | '.join(states)


class HeightHold:
    """keys.height_hold: the height loop rate_keys closes itself while PX4 flies rates only (module docstring).
    KeyState checks PX4's data and the control mode first."""

    def __init__(self, k: Params, hover: float, thrust_min: float, thrust_max: float):
        h = k.section('height_hold')
        self.enabled = h.flag('enabled')
        self.climb_step = h.positive('climb_step_mps')
        self.climb_max = h.positive('climb_max_mps')
        self.pos_p = h.positive('position_p')
        self.vel_p = h.positive('velocity_p')
        self.vel_i = h.not_negative('velocity_i')
        self.vel_i_max = h.not_negative('velocity_i_max')
        if self.climb_step > self.climb_max:
            h.fail(('climb_step_mps',), 'must not exceed climb_max_mps')
        self.hover, self.thrust_min, self.thrust_max = hover, thrust_min, thrust_max
        self.climb = 0.0           # your climb rate, m/s, + up
        self.target = math.nan     # the held height, m above PX4's local origin
        self.capture = False       # hold the height the drone is at, at the next step
        self.integral = 0.0        # m/s^2, + up
        self.last = None           # monotonic time of the last step (None: no integration over a gap)

    def start(self) -> None:
        """The handover: climb rate 0, hold the height the drone is at, a fresh integral."""
        self.climb, self.capture, self.integral, self.last = 0.0, True, 0.0, None

    def pause(self) -> None:
        """No step now (PX4's data too old): don't integrate over the gap."""
        self.last = None

    def key(self, action: str) -> None:
        """thrust_up / thrust_down: climb rate up / down one step; hover_thrust: climb rate 0, hold here."""
        if action == 'hover_thrust':
            self.climb = 0.0
        else:
            step = self.climb_step if action == 'thrust_up' else -self.climb_step
            self.climb = clamp(round(self.climb + step, 3), -self.climb_max, self.climb_max)
        if self.climb == 0.0:
            self.capture = True

    def update(self, now: float, lpos, q) -> tuple:
        """One step on PX4's local position and attitude quaternion: (T, state text)."""
        height, up = -float(lpos.z), -float(lpos.vz)
        if self.capture or self.climb != 0.0:   # while climbing the held height follows; on release it stays
            self.target, self.capture = height, False
        climb_sp = clamp(self.climb + self.pos_p * (self.target - height), -self.climb_max, self.climb_max)
        err = climb_sp - up
        if self.last is not None:
            dt = min(now - self.last, 0.1)
            self.integral = clamp(self.integral + self.vel_i * err * dt, -self.vel_i_max, self.vel_i_max)
        self.last = now
        acc = self.vel_p * err + self.integral                     # m/s^2, + up
        w, x, y, z = q
        cos_tilt = max(1.0 - 2.0 * (x * x + y * y), 0.5)            # body z against the vertical
        thrust = clamp(self.hover * (1.0 + acc / G) / cos_tilt, self.thrust_min, self.thrust_max)
        state = f'hold {self.target:.2f} m' if self.climb == 0.0 else f'climb {self.climb:+.2f} m/s'
        return thrust, state


def q_from_euler(roll: float, pitch: float, yaw: float):
    """Quaternion (w, x, y, z), FRD to NED, from ZYX Euler angles [rad] (as PX4's Eulerf)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


class AngleMode:
    """keys.angle_mode: the arrows set a roll / pitch angle that stays, and rate_keys turns the angle error into p, q
    from PX4's attitude (module docstring)."""

    STEPS = {'pitch_down': (1, -1.0), 'pitch_up': (1, +1.0), 'roll_left': (0, -1.0), 'roll_right': (0, +1.0)}

    def __init__(self, k: Params, o: Params, abort: Params):
        a = k.section('angle_mode')
        self.enabled = a.flag('enabled')
        self.step_deg = a.positive('angle_step_deg')
        self.max_deg = a.positive('angle_max_deg')
        self.att_p = a.positive('attitude_p')
        self.rate_max = math.radians(a.positive('rate_max_dps'))
        if self.step_deg > self.max_deg:
            a.fail(('angle_step_deg',), 'must not exceed angle_max_deg')
        tilt_abort = abort.positive('tilt_deg')
        if math.hypot(self.max_deg, self.max_deg) >= tilt_abort:
            a.fail(('angle_max_deg',), f'too large: roll and pitch both at it must tilt less than abort.tilt_deg '
                                       f'{tilt_abort:g}')
        if self.rate_max > math.radians(o.positive('rate_max_dps', 'roll_pitch')):
            a.fail(('rate_max_dps',), 'must not exceed output_limits.rate_max_dps.roll_pitch')
        self.target = [0.0, 0.0]   # roll, pitch [deg], FRD: + = right side down, nose up

    def key(self, action: str) -> None:
        axis, sign = self.STEPS[action]
        self.target[axis] = clamp(round(self.target[axis] + sign * self.step_deg, 3), -self.max_deg, self.max_deg)

    def level(self) -> None:
        self.target = [0.0, 0.0]

    def rates(self, q) -> tuple:
        """p, q [rad/s]: P on the attitude error to (the target roll and pitch, the current heading), as PX4's
        AttitudeControl (q_err = q^-1 q_sp, rates = 2 x attitude_p x its vector part); the heading stays yours (r)."""
        q_sp = q_from_euler(math.radians(self.target[0]), math.radians(self.target[1]), heading_of(q))
        qe = q_mul(q_conj(q), q_sp)
        if qe[0] < 0.0:
            qe = tuple(-v for v in qe)
        return (clamp(2.0 * self.att_p * qe[1], -self.rate_max, self.rate_max),
                clamp(2.0 * self.att_p * qe[2], -self.rate_max, self.rate_max))

    def text(self) -> str:
        roll, pitch = self.target
        return 'level' if roll == 0.0 and pitch == 0.0 else f'roll {roll:+.1f} pitch {pitch:+.1f} deg'


class Damping:
    """keys.damping, damped rates (the user, 2026-12-15): your p, q, r and T stay the commands, and while PX4 flies
    rates only rate_keys adds damping on what they leave drifting (module docstring). KeyState checks PX4's data and
    the control mode first, and says which axes are free of your rates."""

    def __init__(self, k: Params, o: Params, abort: Params, hover: float, thrust_min: float, thrust_max: float):
        d = k.section('damping')
        self.vertical = d.flag('vertical')
        self.tau_z = d.positive('vertical_time_constant_s')
        self.level = d.flag('level')
        self.level_p = d.positive('level_p')
        self.level_rate_max = math.radians(d.positive('level_rate_max_dps'))
        self.brake = d.flag('brake')
        self.brake_p = d.positive('brake_p')
        self.brake_tilt_max = math.radians(d.positive('brake_tilt_max_deg'))
        self.release_s = d.not_negative('release_s')
        self.tilt_max = math.radians(d.positive('tilt_max_deg'))
        if self.brake and not self.level:
            d.fail(('brake',), 'needs level: true (the brake leans the drone through the levelling loop)')
        if self.level_rate_max > math.radians(o.positive('rate_max_dps', 'roll_pitch')):
            d.fail(('level_rate_max_dps',), 'must not exceed output_limits.rate_max_dps.roll_pitch')
        if math.degrees(self.brake_tilt_max) >= abort.positive('tilt_deg'):
            d.fail(('brake_tilt_max_deg',), 'must be below abort.tilt_deg')
        if math.degrees(math.hypot(self.tilt_max, self.tilt_max)) >= abort.positive('tilt_deg'):
            d.fail(('tilt_max_deg',), 'too large: roll and pitch both at it must tilt less than abort.tilt_deg')
        self.hover, self.thrust_min, self.thrust_max = hover, thrust_min, thrust_max

    @property
    def enabled(self) -> bool:
        return self.vertical or self.level

    def thrust(self, thrust: float, lpos, q) -> float:
        """Your T as the vertical thrust, less hover x (up speed) / (g x tau): a vertical speed decays with tau, so
        T above hover gives a steady climb ((T - hover) g tau / hover m/s), not a growing one."""
        w, x, y, z = q
        cos_tilt = max(1.0 - 2.0 * (x * x + y * y), 0.5)            # body z against the vertical
        up = -float(lpos.vz)
        return clamp((thrust - self.hover * up / (G * self.tau_z)) / cos_tilt, self.thrust_min, self.thrust_max)

    def lean(self, lpos, q) -> tuple:
        """Roll, pitch target [rad] for the free axes: level, or (brake) leaning against the horizontal speed with
        brake_p (m/s^2)/(m/s), at most brake_tilt_max."""
        if not self.brake:
            return 0.0, 0.0
        ax, ay = -self.brake_p * float(lpos.vx), -self.brake_p * float(lpos.vy)    # NED m/s^2 wanted
        n, top = math.hypot(ax, ay), G * math.tan(self.brake_tilt_max)
        if n > top:
            ax, ay = ax * top / n, ay * top / n
        yaw = heading_of(q)
        forward = ax * math.cos(yaw) + ay * math.sin(yaw)
        right = -ax * math.sin(yaw) + ay * math.cos(yaw)
        return math.atan2(right, G), -math.atan2(forward, G)       # right side down / nose down accelerate there

    def rates(self, q, lpos, yours, free) -> tuple:
        """p, q [rad/s]: on a free axis P on the attitude error to the lean target (as AngleMode; the busy axis's
        target is its current angle, so only the free axis is corrected). On a busy axis yours, kept within
        +-tilt_max_deg: the rate toward the limit fades as the angle nears it (at most level_p x the angle left), so
        the angle settles at the limit without overshoot, and past it the drone is turned back."""
        roll, pitch = roll_pitch_of(q)
        lean = self.lean(lpos, q)
        q_sp = q_from_euler(lean[0] if free[0] else roll, lean[1] if free[1] else pitch, heading_of(q))
        qe = q_mul(q_conj(q), q_sp)
        if qe[0] < 0.0:
            qe = tuple(-v for v in qe)
        out = []
        for i, angle in ((0, roll), (1, pitch)):
            if free[i]:
                out.append(clamp(2.0 * self.level_p * qe[i + 1], -self.level_rate_max, self.level_rate_max))
            else:
                lo = self.level_p * (-self.tilt_max - angle)
                hi = self.level_p * (self.tilt_max - angle)
                out.append(clamp(yours[i], lo, hi))
        return tuple(out)

    def text(self, free, thrust: float) -> str:
        parts = []
        if self.level:
            does = 'levels+brakes' if self.brake else 'levels'
            parts.append(f'{does}' if free[0] and free[1] else 'your p, q' if not (free[0] or free[1])
                         else f'your q, roll {does}' if free[0] else f'your p, pitch {does}')
        if self.vertical:
            parts.append(f'T yours {thrust:.4f}')
        return 'damped: ' + ', '.join(parts)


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
    xkeys = None
    if str(p.get('keys', 'rates')) == 'held':
        try:
            xkeys = open_x11()
        except RuntimeError as exc:
            raise SystemExit(f'keys.rates held reads the X11 key state: {exc}. Over ssh or on Wayland use '
                             f'keys.rates pulse or sticky')
    keys = KeyState(p, xkeys.keycodes if xkeys else None)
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
    hold, angle = keys.hold, keys.angle
    if keys.assisted:
        keys.attach(node, p)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)   # the PX4 subscriptions; keys stay here
    spinner.start()

    yaw_tap = f'{math.degrees(keys.rate_yaw * keys.pulse_s):.1f} deg'
    print(f'Publishing on {topic} at {keys.publish_hz:.0f} Hz.')
    if hold.enabled:
        print(f'  Height hold: T = the hover thrust {keys.hover:.3f} until PX4 flies rates only, then the handover '
              f'height is held; one climb step {hold.climb_step:g} m/s (at most {hold.climb_max:g}).')
    else:
        print(f'  T starts at the hover thrust {keys.hover:.3f}, one thrust step {keys.step:g}. No height hold: the '
              f'height drifts unless you trim it.')
    if angle.enabled:
        print(f'  Angle mode: one arrow tap = {angle.step_deg:g} deg of roll / pitch, kept (at most '
              f'{angle.max_deg:g}); level at the handover and on {keys.key_of["stop_turning"]}. One yaw tap = '
              f'{yaw_tap}.')
    elif keys.held_keys:
        print(f'  Held rates: a rate key turns {math.degrees(keys.rate_rp):g} deg/s roll / pitch, '
              f'{math.degrees(keys.rate_yaw):g} deg/s yaw while it is held down (X11 key state; a tap at least '
              f'{keys.tap_s:g} s); let go: 0.')
    elif keys.sticky:
        print(f'  Sticky rates: one press = {math.degrees(keys.step_rp):g} deg/s of roll / pitch rate, '
              f'{math.degrees(keys.step_yaw):g} deg/s of yaw rate; it stays on (the drone keeps turning) until you '
              f'step it back or press {keys.key_of["stop_turning"]}.')
    elif keys.damp.level:
        print(f'  One tap = {math.degrees(keys.rate_rp):g} deg/s roll / pitch for {keys.pulse_s:g} s, the tilt kept '
              f'within +-{math.degrees(keys.damp.tilt_max):g} deg (a held key settles there), {yaw_tap} yaw; '
              f'{keys.damp.release_s:g} s after the last pulse the drone levels.')
    else:
        print(f'  One tap = {math.degrees(keys.rate_rp * keys.pulse_s):.1f} deg roll / pitch, {yaw_tap} yaw; '
              f'nothing levels the drone.')
    if keys.angle.enabled and keys.sticky:
        print(f'  Sticky yaw rate: one press = {math.degrees(keys.step_yaw):g} deg/s, kept until '
              f'{keys.key_of["stop_turning"]}.')
    if keys.hold_last:
        print('  rate_manual keeps flying the last command when rate_keys stops (rate_input.hold_last): Ctrl-C '
              'here asks for the landing first.')
    damp = keys.damp
    if damp.enabled:
        print('  Damped rates, while PX4 flies rates only: ' + '; '.join(
            ([f'T is the vertical thrust, a vertical speed decays in {damp.tau_z:g} s (one thrust step = '
              f'{keys.step * G * damp.tau_z / keys.hover:.4f} m/s of climb)'] if damp.vertical else []) +
            ([f'roll / pitch level{" and brake" if damp.brake else ""} where no rate of yours is on'
              f'{" (c: all)" if keys.sticky else ""}'] if damp.level else [])) + '.')
    if keys.assisted:
        print(f'  Nothing is sent while PX4\'s data is older than {keys.max_age:g} s.')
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
        sent, state = None, 'starting'       # the last T sent (None: nothing) and the holds' state
        cmd_rates = (0.0, 0.0, 0.0)          # the last p, q, r sent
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
                if xkeys:      # the rate keys held now (rates: held)
                    keys.held(now, xkeys.down())
            now = time.monotonic()
            if now >= next_pub:
                if xkeys:
                    keys.update(now, xkeys.down())
                rates_sent, sent, state = keys.command(now, telemetry)
                if sent is not None:
                    cmd_rates = rates_sent
                    msg = VehicleRatesSetpoint()
                    msg.timestamp = node.get_clock().now().nanoseconds // 1000
                    msg.roll, msg.pitch, msg.yaw = cmd_rates
                    msg.thrust_body = [0.0, 0.0, -sent]
                    pub.publish(msg)
                if keys.engaged != engaged:
                    engaged = keys.engaged
                    holding = ([f'holding height {hold.target:.2f} m'] if hold.enabled else []) + \
                        (['level'] if angle.enabled else []) + (['damped rates'] if keys.damp.enabled else [])
                    sys.stdout.write('\r\x1b[K' + (f'PX4 flies rates only: {", ".join(holding)}\n'
                                                   if engaged else 'PX4 flies by itself again\n'))
                next_pub = max(next_pub + period, now)
            if now >= next_status:
                p_, q_, r_ = cmd_rates
                if sent is None:
                    head = f'NOT SENDING ({state})'
                else:
                    head = (f'T {sent:.4f} p{math.degrees(p_):+.1f} q{math.degrees(q_):+.1f} '
                            f'r{math.degrees(r_):+.1f}' + (f' | {state}' if state else ''))
                line = f'{head} | {telemetry.text(now)}'
                width = shutil.get_terminal_size((100, 24)).columns - 1
                sys.stdout.write('\r' + line[:width] + '\x1b[K')
                sys.stdout.flush()
                next_status = max(next_status + status_period, now)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        if keys.hold_last:     # rate_manual would keep flying the last command: ask for the landing, as x does
            land_pub.publish(Empty())
            time.sleep(0.5)    # let the reliable message go out before the node goes
            print(f'\nrate_keys stopped: landing requested on {land_topic} (rate_input.hold_last: rate_manual would '
                  f'keep flying the last command)')
        else:
            print('\nrate_keys stopped: no more commands (rate_manual hands back to PX4 after rate_input.timeout_s)')
        executor.shutdown()
        if xkeys:
            xkeys.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
