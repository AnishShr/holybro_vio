#!/usr/bin/env python3
"""A GNSS from anywhere on the drone's domain, republished on holybro_vio's own GNSS topic as gps_msgs/GPSFix.

The run's bag (gnss:=true) records one topic, gnss.topic in holybro_vio.yaml, whatever gives the fixes. With
gnss.source a topic (not um982: gnss_fix.py then publishes gnss.topic itself), gnss.launch.py starts this node: it
waits for --source to appear, reads its type, and republishes each message on --topic:

  gps_msgs/msg/GPSFix       as it is (header and all)
  sensor_msgs/msg/NavSatFix header (the driver's stamp), status (the same numbers: -1 no fix, 0 fix, 1 SBAS, 2 GBAS;
                            many drivers give RTK as 2), latitude, longitude, altitude, position_covariance and its
                            type. NO HEADING: track NaN
  px4_msgs/msg/SensorGps    PX4's GPS (/fmu/out/vehicle_gps_position, through the uXRCE-DDS agent). header.stamp =
                            its timestamp, which PX4's DDS client puts on this computer's clock with UXRCE_DDS_SYNCT 1
                            (PX4's default); when that is more than MAX_SKEW s off (UXRCE_DDS_SYNCT 0: PX4's boot
                            clock), the time it arrived here. frame_id --frame-id; status
                            from fix_type (2, 3: 0 fix; 4: 18 DGNSS; 5: 20 RTK float; 6: 19 RTK fixed; others: -1 no
                            fix); latitude_deg, longitude_deg, altitude_msl_m; track = heading in degrees from north,
                            clockwise (a dual-antenna GPS only: PX4 gives NaN otherwise, and has applied its
                            GPS_YAW_OFFSET); speed vel_m_s; time time_utc_usec (NaN while 0); satellites_used, hdop,
                            vdop. eph/epv aren't carried (position_covariance UNKNOWN)
Fields a source doesn't give are NaN (dops -1, the message's "unknown"), as in gnss_fix.py's. Anything else: said once,
nothing published.

Subscribes best effort (PX4's /fmu/out topics are best effort; it also takes a reliable publisher), publishes reliable.
Compared with the VIO's poses by stamp, a source stamped on another computer needs its clock synchronised with the
Jetson's (chrony).

One line per --period on the launch's screen:
  [gnss_relay] /fmu/out/vehicle_gps_position (px4_msgs/msg/SensorGps) -> /holybro_vio/gnss_fix: 10.0 Hz, RTK fixed,
  heading 157.3 deg (10/10)

Writes no files. Started by launch/gnss.launch.py (holybro_vio.launch.py gnss:=true) when gnss.source is a topic.

  gnss_relay.py --source /fmu/out/vehicle_gps_position --topic /holybro_vio/gnss_fix --frame-id gnss --period 1.0
"""
import argparse
import math
import signal
import sys
import threading

import rclpy
from gps_msgs.msg import GPSFix, GPSStatus
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args

NAME = "gnss_relay"
NAN = float("nan")
MAX_SKEW = 1.0  # [s] PX4's stamps further than this from this clock aren't on it: stamped on arrival
GPSFIX, NAVSATFIX, SENSORGPS = "gps_msgs/msg/GPSFix", "sensor_msgs/msg/NavSatFix", "px4_msgs/msg/SensorGps"
FIX_NAMES = {19: "RTK fixed", 20: "RTK float", 18: "DGNSS", 2: "GBAS", 1: "SBAS", 0: "single", -1: "no fix"}
# PX4's SensorGps fix_type -> GPSStatus.status (0, 1 none, 8 extrapolated and anything else: NO_FIX)
PX4_STATUS = {2: GPSStatus.STATUS_FIX, 3: GPSStatus.STATUS_FIX, 4: GPSStatus.STATUS_DGPS_FIX,
              5: GPSStatus.STATUS_RTK_FLOAT, 6: GPSStatus.STATUS_RTK_FIX}
UNGIVEN = ("track", "speed", "climb", "pitch", "roll", "dip", "time", "err", "err_horz", "err_vert", "err_track",
           "err_speed", "err_climb", "err_time", "err_pitch", "err_roll", "err_dip")


def say(msg, *args):
    sys.stdout.write("[%s] %s\n" % (NAME, msg % args if args else msg))
    sys.stdout.flush()


def blank():
    """A GPSFix with every field the sources may not give at its 'unknown': NaN, dops -1"""
    msg = GPSFix()
    for k in UNGIVEN:
        setattr(msg, k, NAN)
    msg.gdop = msg.pdop = msg.hdop = msg.vdop = msg.tdop = -1.0
    msg.position_covariance_type = GPSFix.COVARIANCE_TYPE_UNKNOWN
    return msg


def from_navsatfix(m, _node, _frame_id):
    msg = blank()
    msg.header = m.header
    msg.status.header = m.header
    msg.status.status = m.status.status
    msg.status.position_source = GPSStatus.SOURCE_GPS
    msg.latitude, msg.longitude, msg.altitude = m.latitude, m.longitude, m.altitude
    msg.position_covariance = list(m.position_covariance)
    msg.position_covariance_type = m.position_covariance_type  # the same four values in both messages
    return msg


def from_sensorgps(m, node, frame_id):
    msg = blank()
    now = node.get_clock().now()
    if abs(m.timestamp * 1e-6 - now.nanoseconds * 1e-9) <= MAX_SKEW:
        msg.header.stamp.sec, us = divmod(m.timestamp, 1000000)
        msg.header.stamp.nanosec = us * 1000
    else:
        msg.header.stamp = now.to_msg()
    msg.header.frame_id = frame_id
    st = msg.status
    st.header = msg.header
    st.status = PX4_STATUS.get(m.fix_type, GPSStatus.STATUS_NO_FIX)
    st.satellites_used = m.satellites_used
    st.position_source = GPSStatus.SOURCE_GPS
    msg.latitude, msg.longitude, msg.altitude = m.latitude_deg, m.longitude_deg, m.altitude_msl_m
    if math.isfinite(m.heading):
        msg.track = math.degrees(m.heading) % 360.0
        st.orientation_source = GPSStatus.SOURCE_GPS
    if math.isfinite(m.vel_m_s):
        msg.speed = m.vel_m_s
        st.motion_source = GPSStatus.SOURCE_DOPPLER
    if m.time_utc_usec > 0:
        msg.time = m.time_utc_usec * 1e-6
    for k in ("hdop", "vdop"):
        if math.isfinite(getattr(m, k)) and getattr(m, k) > 0:
            setattr(msg, k, float(getattr(m, k)))
    return msg


class Relay:
    def __init__(self, node, a):
        self.node, self.a = node, a
        self.pub = node.create_publisher(GPSFix, a.topic, QoSProfile(depth=10))
        self.lock = threading.Lock()
        self.kind = None          # the source's type once it is known
        self.refused = False      # its type isn't one of ours: said once, never subscribed
        self.n = self.n_heading = 0
        self.newest = None        # the newest published GPSFix
        self.finder = node.create_timer(0.5, self.find)
        node.create_timer(a.period, self.status)
        say("waiting for %s, to republish on %s (gps_msgs/GPSFix)", a.source, a.topic)

    def find(self):
        """Subscribe to the source once it appears, by its type"""
        types = dict(self.node.get_topic_names_and_types()).get(self.a.source, [])
        if not types:
            return
        self.finder.cancel()
        kind = next((k for k in (GPSFIX, NAVSATFIX, SENSORGPS) if k in types), None)
        if kind is None:
            self.refused = True
            say("%s is %s: not one of %s; nothing is published", self.a.source, ", ".join(types),
                ", ".join((GPSFIX, NAVSATFIX, SENSORGPS)))
            return
        if kind == GPSFIX:
            cls, convert = GPSFix, None
        elif kind == NAVSATFIX:
            from sensor_msgs.msg import NavSatFix as cls
            convert = from_navsatfix
        else:
            try:
                from px4_msgs.msg import SensorGps as cls
            except ImportError:
                self.refused = True
                say("%s is px4_msgs/SensorGps, but px4_msgs isn't built in this workspace", self.a.source)
                return
            convert = from_sensorgps

        def relay(m):
            msg = m if convert is None else convert(m, self.node, self.a.frame_id)
            self.pub.publish(msg)
            with self.lock:
                self.n += 1
                self.n_heading += math.isfinite(msg.track)
                self.newest = msg

        self.node.create_subscription(cls, self.a.source, relay,
                                      QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.kind = kind
        say("%s is %s: republishing on %s%s", self.a.source, kind, self.a.topic,
            " (no heading in this type)" if kind == NAVSATFIX else "")

    def status(self):
        a = self.a
        with self.lock:
            n, n_heading, newest = self.n, self.n_heading, self.newest
            self.n = self.n_heading = 0
        if self.refused:
            return
        if self.kind is None:
            say("waiting for %s to appear", a.source)
            return
        head = "%s (%s) -> %s: " % (a.source, self.kind, a.topic)
        if n == 0:
            say(head + "nothing in the last %g s", a.period)
            return
        s = newest.status.status
        heading = ("heading %.1f deg" % newest.track) if math.isfinite(newest.track) else "no heading"
        say(head + "%.1f Hz, %s, %s (%d/%d)", n / a.period, FIX_NAMES.get(s, "status %d" % s), heading, n_heading, n)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--source", required=True, help="the GNSS topic: GPSFix, NavSatFix or PX4's SensorGps")
    ap.add_argument("--topic", required=True, help="the GPSFix topic it is republished on (gnss.topic)")
    ap.add_argument("--frame-id", required=True, help="header.frame_id of the fixes made here (from SensorGps)")
    ap.add_argument("--period", required=True, type=float, help="status line period [s]")
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])
    if a.period <= 0:
        sys.exit("%s: --period must be > 0" % NAME)
    if a.source == a.topic:
        sys.exit("%s: --source and --topic are both %s: it would republish its own messages" % (NAME, a.topic))
    rclpy.init(args=sys.argv)
    node = rclpy.create_node(NAME)
    Relay(node, a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl-C in the launch's terminal comes twice (from the terminal, then passed on by the launch): the second
        # would interrupt the clean-up (a KeyboardInterrupt in destroy_node)
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
