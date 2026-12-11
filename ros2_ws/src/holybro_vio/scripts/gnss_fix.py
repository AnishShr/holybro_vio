#!/usr/bin/env python3
"""The UM982's RTK position and dual-antenna heading as gps_msgs/GPSFix, from its output on the Jetson's USB.

The Unicore UM982 (dual antenna) is read over its USB serial port. Checksums are checked (the Unicore logs' CRC-32 too);
these are used:

  GGA          position (ANT1's), fix type, satellites, HDOP, correction age: one GPSFix per GGA epoch
  UNIHEADINGA  the heading ANT1 -> ANT2, its solution type (NARROW_INT: integer ambiguities fixed) and standard
               deviation. Paired with the GGA of the same epoch: its header's GPS time of week minus its leap seconds
               is the GGA's UTC time
  GST          position standard deviations (north, east, up)
  RMC          the date (for the fix's UTC time) and the speed over ground
  GSA          PDOP, VDOP
Every other sentence is counted and ignored. "$command" replies (to --send) are printed.

Publishes on --topic gps_msgs/GPSFix, one per GGA epoch:

  header        stamp = when the GGA's last byte arrived on this computer (its clock: chrony, the laptop's), so it is
                later than the fix's epoch by the receiver's output delay and the serial transfer: the status line
                shows that difference; frame_id = --frame-id (ANT1's position; no frame on /tf)
  status        status from GGA's quality: 0 NO_FIX, 1 FIX, 2 DGPS_FIX, 3 FIX, 4 RTK_FIX (19), 5 RTK_FLOAT (20),
                6-8 (dead reckoning, manual, simulated) NO_FIX; satellites_used = GGA's; position_source GPS,
                motion_source DOPPLER with a speed, orientation_source GPS with a heading
  latitude, longitude  [deg] WGS84; NaN without a position
  altitude      [m] above mean sea level, GGA's (the ellipsoidal height is this plus GGA's geoid separation)
  track         [deg] the VEHICLE HEADING from the two antennas, not the course over ground: the UM982's heading
                ANT1 -> ANT2 + --heading-offset, from true north, clockwise, in [0, 360). NaN unless that epoch's
                UNIHEADINGA is SOL_COMPUTED with a type in --heading-types and a standard deviation > 0
  err_track     [deg] 95 %: 1.96 x the heading's standard deviation
  speed         [m/s] RMC's speed over ground
  time          [s] the fix's UTC time as Unix time (RMC's date + GGA's time of day); NaN before the first RMC
  hdop          GGA's; pdop, vdop GSA's; gdop, tdop -1 (the message's "unknown": <= 0)
  position_covariance  [m^2] from GST: ENU diagonal (east std^2, north std^2, up std^2), DIAGONAL_KNOWN; zeros and
                UNKNOWN without a fresh GST
  err_horz, err_vert, err  [m] 95 %, the message's convention, from the same standard deviations: 2.45 x RMS(north,
                east), 1.96 x up, 2.80 x RMS(north, east, up); NaN without a fresh GST
  climb, pitch, roll, dip, err_speed, err_climb, err_time, err_pitch, err_roll, err_dip  NaN (not given)
GST and RMC are fresh when their UTC time is within --max-age s of the GGA's, GSA (no time field) when it arrived at
most --max-age s before.

RTCM corrections (--rtcm-udp-port > 0): every UDP datagram that arrives on that port is written to the receiver as it
is. QGC's RTK corrections page sends its NTRIP stream there with "Forward corrections over UDP" (address: this
computer, port: this one). 0: no input (the receiver gets its corrections some other way).

Safety, as another serial device (a USB-serial link to the flight controller, ...) may sit on a similar name:
  - the port is not opened while another process has it open (among those this user may look at in /proc)
  - nothing is written to it (--send, RTCM) before a valid NMEA sentence or Unicore log has come from it

One line per --period on the launch's screen:

  [gnss_fix] 20.0 Hz RTK_FIXED, 31 sats, std n/e/u 0.008/0.007/0.015 m, corr age 1.0 s, heading 157.32 deg
  (NARROW_INT, std 0.48 deg, baseline 0.631 m, 20/20), RTCM in 410 B/s, stamp - UTC 38 ms

  Hz          GPSFix messages per second (one per GGA epoch)
  RTK_FIXED   GGA's fix type of the newest fix (SINGLE, DGNSS, RTK_FLOAT, RTK_FIXED, ...)
  std n/e/u   GST's standard deviations; "no GST" if none is fresh
  corr age    GGA's age of the corrections; "no corrections" if GGA has none: no RTCM reaches the receiver
  heading     the newest published heading (offset applied), its type and std, the baseline length (it should be
              the measured antenna spacing), and how many of the period's fixes had one
  RTCM in     bytes per second from --rtcm-udp-port written to the receiver
  stamp - UTC the median of header.stamp - time: the receiver's output delay + the transfer + this clock's offset

Writes no files. Started by launch/gnss.launch.py (holybro_vio.launch.py gnss:=true) when gnss.source is um982, on
gnss.topic (holybro_vio's one GNSS topic, whatever the source).

  gnss_fix.py --port PATH --baud 115200 --reconnect 2.0 --send [CMD ...] --topic /holybro_vio/gnss_fix --frame-id gnss_ant1
              --heading-offset 0.0 --heading-types NARROW_INT [TYPE ...] --max-age 1.5 --rtcm-udp-port 13330
              --period 1.0 [--ros-args ...]
"""
import argparse
import calendar
import math
import os
import socket
import statistics
import sys
import threading
import time
import zlib

import rclpy
from gps_msgs.msg import GPSFix, GPSStatus
from rclpy.executors import ExternalShutdownException
from rclpy.utilities import remove_ros_args

try:
    import serial  # pyserial (python3-serial)
except ImportError:
    serial = None

NAME = "gnss_fix"
NAN = float("nan")
DAY_MS = 86400000
KNOT = 1852.0 / 3600.0  # [m/s]
# 95 % of a normal distribution in 1, 2 and 3 dimensions, in standard deviations: sqrt(chi-square 95 % quantile)
K95_1D, K95_2D, K95_3D = 1.95996, 2.44775, 2.79548
GGA_STATUS = {0: GPSStatus.STATUS_NO_FIX, 1: GPSStatus.STATUS_FIX, 2: GPSStatus.STATUS_DGPS_FIX,
              3: GPSStatus.STATUS_FIX, 4: GPSStatus.STATUS_RTK_FIX, 5: GPSStatus.STATUS_RTK_FLOAT}  # others: NO_FIX
GGA_NAME = {0: "NO_FIX", 1: "SINGLE", 2: "DGNSS", 3: "PPS", 4: "RTK_FIXED", 5: "RTK_FLOAT", 6: "DEAD_RECKONING",
            7: "MANUAL", 8: "SIMULATION"}


def say(msg, *args):
    sys.stdout.write("[%s] %s\n" % (NAME, msg % args if args else msg))
    sys.stdout.flush()


# ---------------------------------------------------------------- parsing (as ~/gnss_nmea/nmea_monitor.py)

def field(fields, i):
    return fields[i].strip() if i < len(fields) else ""


def to_float(text):
    return float(text) if text else None


def to_int(text):
    return int(text) if text else None


def nmea_coord(value, hemisphere):
    """(d)ddmm.mmmm plus N/S/E/W -> signed decimal degrees, None if empty"""
    if not value:
        return None
    dot = value.find(".")
    if dot < 0:
        dot = len(value)
    deg = int(value[:dot - 2] or 0) + float(value[dot - 2:]) / 60.0
    return -deg if hemisphere in ("S", "W") else deg


def utc_ms(text):
    """hhmmss.ss -> ms of the UTC day, None if empty"""
    if len(text) < 6:
        return None
    return int(round((int(text[0:2]) * 3600 + int(text[2:4]) * 60 + float(text[4:])) * 1000))


def wrap_ms(d):
    """A difference of ms of the day, into [-12 h, 12 h)"""
    return (d + DAY_MS // 2) % DAY_MS - DAY_MS // 2


def unframe(line):
    """(start character, body) of a '$' NMEA sentence or a '#' Unicore log, the body being the text between the
    start character and '*'; None if the line holds neither. Raises ValueError if the checksum is missing or wrong"""
    starts = [i for i in (line.find("$"), line.find("#")) if i >= 0]
    if not starts:
        return None
    line = line[min(starts):]
    star = line.rfind("*")
    if star < 0:
        raise ValueError("no checksum")
    start, body, given = line[0], line[1:star], line[star + 1:].strip()
    digits = 2 if start == "$" else 8
    if len(given) < digits:
        raise ValueError("short checksum")
    expected = int(given[:digits], 16)
    if start == "$":
        calc = 0
        for ch in body:
            calc ^= ord(ch)
    else:
        # Unicore CRC-32: polynomial 0xEDB88320 (reflected), initial value 0, no final XOR. zlib.crc32 inverts on the
        # way in and out: undo both
        calc = zlib.crc32(body.encode("latin-1"), 0xFFFFFFFF) ^ 0xFFFFFFFF
    if calc != expected:
        raise ValueError("bad checksum")
    return start, body


def holders(path):
    """Other processes that have path's device open (those this user may look at in /proc)"""
    target, found = os.path.realpath(path), []
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or int(pid) == os.getpid():
            continue
        fd_dir = os.path.join("/proc", pid, "fd")
        try:
            if any(os.readlink(os.path.join(fd_dir, fd)) == target for fd in os.listdir(fd_dir)):
                with open(os.path.join("/proc", pid, "comm")) as f:
                    found.append("%s (pid %s)" % (f.read().strip(), pid))
        except OSError:
            continue
    return found


# ---------------------------------------------------------------- node

class GnssFix:
    def __init__(self, node, a):
        self.node, self.a = node, a
        self.types = set(a.heading_types)
        self.max_age_ms = int(round(a.max_age * 1000))
        self.pub = node.create_publisher(GPSFix, a.topic, 10)
        self.lock = threading.Lock()  # the serial port (the reader opens and closes it, the RTCM thread writes) + stats
        self.stop = threading.Event()
        self.ser, self.confirmed = None, False
        self.port_state = "not opened yet"
        # newest of each, in the reader thread only
        self.gst = self.rmc = self.gsa = self.heading = self.pending = None
        self.last_gga_ms = None
        self.warned = set()
        # for the status line
        self.newest = None       # newest published: (fix, GST used or None, heading text or None, UNIHEADINGA)
        self.rtcm_state = "off" if a.rtcm_udp_port == 0 else "not listening"
        self._reset_stats()
        self.threads = [threading.Thread(target=self._serial_loop, daemon=True)]
        if a.rtcm_udp_port:
            self.threads.append(threading.Thread(target=self._rtcm_loop, daemon=True))
        for t in self.threads:
            t.start()
        node.create_timer(a.period, self._status)
        say("%s at %d baud -> %s (frame %s); heading offset %g deg, heading types %s; RTCM %s; commands on open: %s",
            a.port, a.baud, a.topic, a.frame_id, a.heading_offset, " ".join(a.heading_types),
            "from UDP port %d" % a.rtcm_udp_port if a.rtcm_udp_port else "none (rtcm_udp_port 0)",
            "; ".join(a.send) if a.send else "none")

    def _reset_stats(self):
        self.n_lines = self.n_valid = self.n_bad = self.n_other = self.n_unreadable = 0
        self.n_fix = self.n_heading = self.n_dup = 0
        self.rtcm_bytes = self.rtcm_dropped = 0
        self.delays = []

    def close(self):
        self.stop.set()
        for t in self.threads:
            t.join(timeout=1.0)

    def warn_once(self, key, msg, *args):
        if key not in self.warned:
            self.warned.add(key)
            say("WARNING: " + msg, *args)

    # -- serial

    def _serial_loop(self):
        a, last_error = self.a, None
        while not self.stop.is_set():
            held = holders(a.port) if os.path.exists(a.port) else []
            error = None
            if not os.path.exists(a.port):
                by_id = sorted(os.listdir("/dev/serial/by-id")) if os.path.isdir("/dev/serial/by-id") else []
                error = "%s not found (unplugged?); /dev/serial/by-id has: %s" % (a.port, ", ".join(by_id) or "nothing")
            elif held:
                error = ("%s is open in %s: not opened. Is it the receiver? (ls -l /dev/serial/by-id/)"
                         % (a.port, ", ".join(held)))
            else:
                try:
                    ser = serial.Serial(a.port, a.baud, timeout=0.2, exclusive=True)
                except (serial.SerialException, OSError, ValueError) as e:
                    error = "%s: %s" % (a.port, e)
                    if "Permission denied" in str(e):
                        error += " (the user must be in dialout: sudo usermod -aG dialout $USER, then log in again)"
                else:
                    self._read(ser)
                    last_error = None
                    continue
            with self.lock:
                self.port_state = error
            if error != last_error:
                say("%s; trying again every %g s", error, a.reconnect)
                last_error = error
            self.stop.wait(a.reconnect)

    def _read(self, ser):
        a = self.a
        with self.lock:
            self.ser, self.confirmed, self.port_state = ser, False, "open"
        self.pending, self.last_gga_ms = None, None
        say("opened %s at %d baud", a.port, a.baud)
        buf = b""
        try:
            while not self.stop.is_set():
                chunk = ser.read(max(1, ser.in_waiting))
                if not chunk:
                    continue
                stamp, mono = self.node.get_clock().now(), time.monotonic()  # when these bytes arrived
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    self._line(line, stamp, mono)
                if len(buf) > 4096:  # no line end: binary data or the wrong baud rate
                    with self.lock:
                        self.n_lines += 1
                        self.n_other += 1
                    buf = b""
        except (serial.SerialException, OSError) as e:
            say("%s: %s (unplugged?); reopening", a.port, e)
        finally:
            with self.lock:
                self.ser, self.confirmed, self.port_state = None, False, "closed after an error"
            try:
                ser.close()
            except (serial.SerialException, OSError):
                pass
        self.stop.wait(a.reconnect)

    def _write(self, data):
        """Write to the receiver (with self.lock held); False if the port is closed"""
        if self.ser is None:
            return False
        self.ser.write(data)
        return True

    def _confirm(self):
        """The first valid sentence from the port: it is the receiver's, so it may be written to"""
        with self.lock:
            self.confirmed = True
            for cmd in self.a.send:
                self._write((cmd.strip() + "\r\n").encode("ascii"))
        say("receiver output on %s%s", self.a.port,
            "; sent: %s (replies below)" % "; ".join(self.a.send) if self.a.send else "")

    def _line(self, raw, stamp, mono):
        text = raw.decode("latin-1").strip()
        if not text:
            return
        try:
            framed = unframe(text)
        except ValueError:
            framed = False
        with self.lock:
            self.n_lines += 1
            if framed is False:
                self.n_bad += 1
            elif framed is None:
                self.n_other += 1
            else:
                self.n_valid += 1
            confirmed = self.confirmed
        if not framed:
            return
        if not confirmed:
            self._confirm()
        start, body = framed
        try:
            if start == "$":
                self._nmea(body.split(","), stamp, mono)
            else:
                self._unicore(body, mono)
        except (ValueError, IndexError):
            with self.lock:
                self.n_unreadable += 1

    # -- sentences

    def _nmea(self, f, stamp, mono):
        address = f[0]
        if address.lower() == "command":  # the receiver's reply to a command (--send)
            say("receiver: %s", ",".join(f[1:]))
            return
        kind = address[2:] if len(address) == 5 else address
        if kind == "GGA":
            self._gga(f, stamp, mono)
        elif kind == "GST":
            # $--GST,utc,rms,semi-major,semi-minor,orientation,lat std,lon std,alt std
            self.gst = {"ms": utc_ms(field(f, 1)), "n": to_float(field(f, 6)), "e": to_float(field(f, 7)),
                        "u": to_float(field(f, 8))}
        elif kind == "RMC":
            # $--RMC,utc,status A/V,lat,N/S,lon,E/W,speed kn,course,ddmmyy,...
            ms, date, speed = utc_ms(field(f, 1)), field(f, 9), to_float(field(f, 7))
            day = calendar.timegm((2000 + int(date[4:6]), int(date[2:4]), int(date[0:2]), 0, 0, 0)) \
                if len(date) == 6 else None
            self.rmc = {"ms": ms, "day": day,
                        "speed": speed * KNOT if speed is not None and field(f, 2) == "A" else None}
        elif kind == "GSA":
            # $--GSA,mode,fix type,12 satellite ids,PDOP,HDOP,VDOP[,system id]
            self.gsa = {"mono": mono, "pdop": to_float(field(f, 15)), "vdop": to_float(field(f, 17))}

    def _gga(self, f, stamp, mono):
        # $--GGA,utc,lat,N/S,lon,E/W,quality,sats,hdop,alt,M,geoid separation,M,correction age,station
        ms = utc_ms(field(f, 1))
        if ms is not None and ms == self.last_gga_ms:  # the same epoch again (e.g. GPGGA and GNGGA both on)
            with self.lock:
                self.n_dup += 1
            return
        self.last_gga_ms = ms
        fix = {"ms": ms, "stamp": stamp, "quality": to_int(field(f, 6)), "sats": to_int(field(f, 7)),
               "hdop": to_float(field(f, 8)), "lat": nmea_coord(field(f, 2), field(f, 3)),
               "lon": nmea_coord(field(f, 4), field(f, 5)), "alt": to_float(field(f, 9)),
               "age": to_float(field(f, 13))}
        if self.pending is not None:  # the previous epoch's heading never came
            self._publish(self.pending, None)
            self.pending = None
        h = self.heading
        if ms is None or h is None or mono - h["mono"] > self.a.max_age:  # no epoch to pair, or no headings coming
            self._publish(fix, None)
        elif h["ms"] == ms:  # this epoch's heading came first
            self._publish(fix, h)
        else:  # wait for this epoch's heading (published at the latest with the next GGA)
            self.pending = fix

    def _unicore(self, body, mono):
        header, _, data = body.partition(";")
        h = header.split(",")
        if h[0] != "UNIHEADINGA":
            return
        # header: name, CPU idle, time reference, time status, GPS week, ms of week, -, -, leap seconds, output delay
        # data: solution status, position type, baseline [m], heading [deg], pitch [deg], -, heading std, pitch std
        ms = None
        if field(h, 2) == "GPS" and field(h, 5) and field(h, 8):
            ms = (int(field(h, 5)) - int(field(h, 8)) * 1000) % DAY_MS
        else:
            self.warn_once("timeref", "UNIHEADINGA time reference %r, not GPS: headings can't be paired with their "
                                      "GGA, none are published", field(h, 2))
        d = data.split(",")
        self.heading = {"ms": ms, "mono": mono, "sol": field(d, 0), "type": field(d, 1),
                        "baseline": to_float(field(d, 2)), "deg": to_float(field(d, 3)), "std": to_float(field(d, 6))}
        p = self.pending
        if p is not None and ms is not None and p["ms"] == ms:
            self._publish(p, self.heading)
            self.pending = None

    # -- the message

    def _fresh_ms(self, item, ms):
        return item is not None and item["ms"] is not None and ms is not None and \
            abs(wrap_ms(ms - item["ms"])) <= self.max_age_ms

    def _publish(self, fix, h):
        a = self.a
        msg = GPSFix()
        msg.header.stamp = fix["stamp"].to_msg()
        msg.header.frame_id = a.frame_id
        st = msg.status
        st.header = msg.header
        st.status = GGA_STATUS.get(fix["quality"], GPSStatus.STATUS_NO_FIX)
        st.satellites_used = min(max(fix["sats"] or 0, 0), 65535)
        st.position_source = GPSStatus.SOURCE_GPS
        for k in ("latitude", "longitude", "altitude"):
            v = fix[{"latitude": "lat", "longitude": "lon", "altitude": "alt"}[k]]
            setattr(msg, k, NAN if v is None else v)
        for k in ("climb", "pitch", "roll", "dip", "err_speed", "err_climb", "err_time", "err_pitch", "err_roll",
                  "err_dip"):
            setattr(msg, k, NAN)

        heading_text = None
        if h is not None and h["sol"] == "SOL_COMPUTED" and h["type"] in self.types and h["deg"] is not None \
                and h["std"]:
            msg.track = (h["deg"] + a.heading_offset) % 360.0
            msg.err_track = K95_1D * h["std"]
            st.orientation_source = GPSStatus.SOURCE_GPS
            heading_text = "%.2f deg (%s, std %.2f deg, baseline %s m" % (
                msg.track, h["type"], h["std"], "?" if h["baseline"] is None else "%.3f" % h["baseline"])
        else:
            msg.track = msg.err_track = NAN

        g = self.gst
        if self._fresh_ms(g, fix["ms"]) and None not in (g["n"], g["e"], g["u"]):
            n, e, u = g["n"], g["e"], g["u"]
            msg.position_covariance = [e * e, 0.0, 0.0, 0.0, n * n, 0.0, 0.0, 0.0, u * u]
            msg.position_covariance_type = GPSFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            msg.err_horz = K95_2D * math.sqrt((n * n + e * e) / 2.0)
            msg.err_vert = K95_1D * u
            msg.err = K95_3D * math.sqrt((n * n + e * e + u * u) / 3.0)
        else:
            g = None
            msg.position_covariance_type = GPSFix.COVARIANCE_TYPE_UNKNOWN
            msg.err_horz = msg.err_vert = msg.err = NAN

        r = self.rmc
        if self._fresh_ms(r, fix["ms"]) and r["speed"] is not None:
            msg.speed = r["speed"]
            st.motion_source = GPSStatus.SOURCE_DOPPLER
        else:
            msg.speed = NAN
        if r is not None and r["day"] is not None and r["ms"] is not None and fix["ms"] is not None:
            msg.time = r["day"] + (r["ms"] + wrap_ms(fix["ms"] - r["ms"])) / 1000.0
        else:
            msg.time = NAN

        msg.hdop = -1.0 if fix["hdop"] is None else fix["hdop"]
        s = self.gsa
        fresh_gsa = s is not None and time.monotonic() - s["mono"] <= a.max_age
        msg.pdop = s["pdop"] if fresh_gsa and s["pdop"] is not None else -1.0
        msg.vdop = s["vdop"] if fresh_gsa and s["vdop"] is not None else -1.0
        msg.gdop = msg.tdop = -1.0

        self.pub.publish(msg)
        with self.lock:
            self.n_fix += 1
            self.n_heading += heading_text is not None
            if not math.isnan(msg.time):
                stamp = fix["stamp"].nanoseconds * 1e-9
                self.delays.append(stamp - msg.time)
            self.newest = (fix, g, heading_text, h)

    # -- RTCM

    def _rtcm_loop(self):
        port = self.a.rtcm_udp_port
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.bind(("0.0.0.0", port))
        except OSError as e:
            with self.lock:
                self.rtcm_state = "UDP port %d: %s" % (port, e)
            say("WARNING: no RTCM input: can't listen on UDP port %d: %s", port, e)
            return
        sock.settimeout(0.5)
        with self.lock:
            self.rtcm_state = "listening"
        say("RTCM: listening on UDP port %d", port)
        senders = set()
        while not self.stop.is_set():
            try:
                data, addr = sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError as e:
                say("RTCM: UDP port %d: %s", port, e)
                continue
            if addr[0] not in senders:
                senders.add(addr[0])
                say("RTCM: data from %s", addr[0])
            with self.lock:
                written = False
                if self.confirmed:
                    try:
                        written = self._write(data)
                    except (serial.SerialException, OSError):
                        written = False  # the reader notices the port's failure and reopens it
                if written:
                    self.rtcm_bytes += len(data)
                else:
                    self.rtcm_dropped += len(data)
        sock.close()

    # -- status line

    def _status(self):
        a = self.a
        with self.lock:
            n_lines, n_valid, n_bad, n_other = self.n_lines, self.n_valid, self.n_bad, self.n_other
            n_fix, n_heading, n_dup, n_unreadable = self.n_fix, self.n_heading, self.n_dup, self.n_unreadable
            rtcm_bytes, rtcm_dropped, delays = self.rtcm_bytes, self.rtcm_dropped, self.delays
            port_state, rtcm_state, newest = self.port_state, self.rtcm_state, self.newest
            self._reset_stats()
        if port_state != "open":
            say("no receiver: %s", port_state)
            return
        if n_lines == 0:
            say("nothing received from %s: the baud rate, the cable, does the UM982 output on this port?", a.port)
            return
        if n_valid == 0:
            say("%d lines from %s, none a valid sentence (%d bad checksums): the baud rate is probably wrong",
                n_lines, a.port, n_bad)
            return
        if n_fix == 0 or newest is None:
            say("%d valid sentences, no GGA: enable GGA output on this port (um982.send_on_start)", n_valid)
            return
        fix, g, heading_text, h = newest
        q = fix["quality"]
        parts = ["%.1f Hz %s" % (n_fix / a.period, GGA_NAME.get(q, "quality %s" % q)),
                 "%s sats" % ("?" if fix["sats"] is None else fix["sats"])]
        parts.append("std n/e/u %.3f/%.3f/%.3f m" % (g["n"], g["e"], g["u"]) if g is not None else "no GST")
        parts.append("corr age %.1f s" % fix["age"] if fix["age"] is not None else "no corrections")
        if heading_text is not None:
            parts.append("heading %s, %d/%d)" % (heading_text, n_heading, n_fix))
        elif h is not None:
            parts.append("heading none (%s %s, std %s)" % (h["sol"], h["type"], h["std"]))
        else:
            parts.append("no UNIHEADINGA")
        if a.rtcm_udp_port:
            if rtcm_state != "listening":
                parts.append("RTCM: %s" % rtcm_state)
            else:
                parts.append("RTCM in %.0f B/s" % (rtcm_bytes / a.period)
                             + (" (%d B dropped: no receiver output yet)" % rtcm_dropped if rtcm_dropped else ""))
        if delays:
            parts.append("stamp - UTC %.0f ms" % (1000 * statistics.median(delays)))
        else:
            parts.append("no UTC time (no RMC)")
        problems = []
        if n_bad:
            problems.append("%d bad checksums" % n_bad)
        if n_unreadable:
            problems.append("%d unreadable" % n_unreadable)
        if n_dup:
            problems.append("%d repeated GGA epochs ignored" % n_dup)
        say(", ".join(parts) + ("; " + ", ".join(problems) if problems else ""))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", required=True, help="the UM982's serial port (/dev/serial/by-id/...)")
    ap.add_argument("--baud", required=True, type=int, help="its baud rate")
    ap.add_argument("--reconnect", required=True, type=float, help="wait before trying the port again [s]")
    ap.add_argument("--send", required=True, nargs="*", help="commands written to the receiver once its output has "
                    "come (each time the port opens; not saved), none: --send alone")
    ap.add_argument("--topic", required=True, help="the GPSFix topic")
    ap.add_argument("--frame-id", required=True, help="the GPSFix's frame_id")
    ap.add_argument("--heading-offset", required=True, type=float, help="added to the UM982's heading ANT1 -> ANT2 to "
                    "give the vehicle's heading [deg]")
    ap.add_argument("--heading-types", required=True, nargs="+", help="UNIHEADINGA position types published as a "
                    "heading, e.g. NARROW_INT")
    ap.add_argument("--max-age", required=True, type=float, help="GST/RMC/GSA older than the GGA by more than this "
                    "aren't used [s]")
    ap.add_argument("--rtcm-udp-port", required=True, type=int, help="RTCM from this UDP port to the receiver; 0: none")
    ap.add_argument("--period", required=True, type=float, help="status line period [s]")
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])
    if a.baud <= 0 or a.reconnect <= 0 or a.max_age <= 0 or a.period <= 0:
        sys.exit("%s: --baud, --reconnect, --max-age and --period must be > 0" % NAME)
    if not 0 <= a.rtcm_udp_port <= 65535:
        sys.exit("%s: --rtcm-udp-port %d: 0..65535" % (NAME, a.rtcm_udp_port))
    if serial is None:
        sys.exit("%s: pyserial is missing: sudo apt install python3-serial" % NAME)
    rclpy.init(args=sys.argv)
    node = rclpy.create_node(NAME)
    g = GnssFix(node, a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        g.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
