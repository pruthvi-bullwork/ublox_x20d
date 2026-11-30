#!/usr/bin/env python3
"""
x20d_node - ROS 2 drop-in replacement for the X20P base_node + rover_node.

On start-up it configures the ZED-X20D (only keys that differ are written,
so a normal start does not restart the GNSS engine), then streams UBX and
publishes on the SAME topics, types and QoS as the old nodes:

  /gps/fix, /gps/info, /gps/nav_pvt, /gps/ubx_nav_pvt
      <- NAV-PVT (antenna 1 = old base)
  /rover/ubx_nav_rel_pos_ned
      <- NAV-DAHEADING (antenna 1 -> antenna 2)
  /rover/fix, /rover/nav_pvt, /rover/ubx_nav_pvt
      <- antenna 2 = antenna 1 + relative position vector

Mount antenna 1 where the old BASE antenna was and antenna 2 where the
old ROVER antenna was.

Run:   python3 x20d_node.py
       python3 x20d_node.py --ros-args -p save_to_flash:=true
Params: port (auto), meas_ms (1000), nav_ratio (1), configure (true),
        save_to_flash (false), base_frame_id / rover_frame_id (base_link),
        heading_offset_deg (0.0), rel_timeout_s (2.0)
"""

import glob
import math
import struct
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from sensor_msgs.msg import NavSatFix, NavSatStatus

import serial

from std_msgs.msg import String

from ublox_ubx_msgs.msg import UBXNavPVT, UBXNavRelPosNED

# ------------------------- receiver configuration -------------------------
GAGAN_MASK = (1 << 7) | (1 << 8) | (1 << 12)  # SBAS PRN 127, 128, 132
# Changing signal keys restarts the GNSS engine - only written if different.
SIGNAL_KEYS = [
    (0x10310004, 1, 'GPS_L5_ENA'),
    (0x1031000B, 1, 'GAL_E6_ENA'),
    (0x10310028, 1, 'BDS_B2A_ENA'),
    (0x10310010, 1, 'BDS_B3_ENA'),
    (0x10310025, 1, 'GLO_ENA'),
    (0x10310020, 1, 'SBAS_ENA'),
    (0x10310026, 1, 'NAVIC_ENA'),
    (0x1031001D, 1, 'NAVIC_L5_ENA'),
    (0x10310024, 0, 'QZSS_ENA'),
]
OTHER_KEYS = [
    (0x10320001, 1, 'GPS L5 health override'),
    (0x100D0002, 1, 'ENABLE_GAL_HAS'),
    (0x100D0001, 0, 'ENABLE_HOST'),
    (0x10350005, 0, 'USE_OSNMA'),
    (0x50360006, GAGAN_MASK, 'SBAS PRNSCANMASK'),
    (0x10360004, 1, 'SBAS USE_DIFFCORR'),
    (0x10360003, 1, 'SBAS USE_RANGING'),
    (0x20110021, 4, 'DYNMODEL AUTOMOT'),
    (0x201100A4, 15, 'INFIL_MINELEV'),
    (0x201100A3, 25, 'INFIL_MINCNO'),
    (0x10780001, 1, 'USBOUTPROT-UBX'),
    (0x10780002, 0, 'USBOUTPROT-NMEA'),
    (0x20910009, 1, 'NAV-PVT on USB'),
    (0x209103E2, 1, 'NAV-DAHEADING on USB'),
]
KEY_DAHEADING_OFFSET, KEY_MEAS, KEY_NAV = 0x401100E4, 0x30210001, 0x30210002
L_RAM, L_BBR, L_FLASH = 0x01, 0x02, 0x04

# WGS-84
A_WGS, E2_WGS = 6378137.0, 6.69437999014e-3


def ubx(cls, mid, payload=b''):
    """Build a complete UBX frame (header, length, checksum)."""
    body = bytes([cls, mid]) + struct.pack('<H', len(payload)) + payload
    a = b = 0
    for x in body:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return b'\xb5\x62' + body + bytes([a, b])


def vsize(key):
    """Return the value size in bytes encoded in a configuration key ID."""
    return {1: 1, 2: 1, 3: 2, 4: 4, 5: 8}[(key >> 28) & 7]


def masked(key, v):
    """Truncate a value to the size of the configuration key."""
    return v & ((1 << (8 * vsize(key))) - 1)


class Rx:
    """UBX frame reader: ignores NMEA/garbage, resyncs on checksum errors."""

    def __init__(self, ser):
        """Wrap an open serial port."""
        self.ser, self.buf = ser, bytearray()

    def frames(self, deadline=None):
        """Yield (class, id, payload) for every valid frame until deadline."""
        while deadline is None or time.time() < deadline:
            self.buf += self.ser.read(self.ser.in_waiting or 1)
            frame = self._next_frame()
            while frame is not None:
                yield frame
                frame = self._next_frame()

    def _next_frame(self):
        """Return the next valid frame, or None if more data is needed."""
        while True:
            i = self.buf.find(b'\xb5\x62')
            if i < 0:
                del self.buf[:-1]
                return None
            del self.buf[:i]
            if len(self.buf) < 6:
                return None
            ln = struct.unpack_from('<H', self.buf, 4)[0]
            if ln > 8192:
                del self.buf[:2]
                continue
            if len(self.buf) < 8 + ln:
                return None
            f = bytes(self.buf[: 8 + ln])
            if checksum_ok(f):
                del self.buf[: 8 + ln]
                return f[2], f[3], f[6:6 + ln]
            del self.buf[:2]


def checksum_ok(frame):
    """Check the UBX Fletcher checksum of a complete frame."""
    a = b = 0
    for x in frame[2:-2]:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return frame[-2] == a and frame[-1] == b


# --------------------------- UBX payload decoding ---------------------------
def parse_pvt(p):
    """Decode a UBX-NAV-PVT payload into a dict."""
    v = struct.unpack_from('<IHBBBBBBIiBBBBiiiiIIiiiiiIIHH4xihH', p, 0)
    (
        itow,
        year,
        month,
        day,
        hour,
        minute,
        sec,
        valid,
        t_acc,
        nano,
        fix_type,
        flags,
        flags2,
        num_sv,
        lon,
        lat,
        height,
        hmsl,
        h_acc,
        v_acc,
        vel_n,
        vel_e,
        vel_d,
        g_speed,
        head_mot,
        s_acc,
        head_acc,
        p_dop,
        flags3,
        head_veh,
        mag_dec,
        mag_acc,
    ) = v
    return {
        'itow': itow,
        'year': year,
        'month': month,
        'day': day,
        'hour': hour,
        'min': minute,
        'sec': sec,
        'valid_date': bool(valid & 1),
        'valid_time': bool(valid & 2),
        'fully_resolved': bool(valid & 4),
        'valid_mag': bool(valid & 8),
        't_acc': t_acc,
        'nano': nano,
        'fix_type': fix_type,
        'gnss_fix_ok': bool(flags & 1),
        'diff_soln': bool(flags & 2),
        'psm': (flags >> 2) & 7,
        'head_veh_valid': bool(flags & 0x20),
        'carr': (flags >> 6) & 3,
        'confirmed_avail': bool(flags2 & 0x20),
        'confirmed_date': bool(flags2 & 0x40),
        'confirmed_time': bool(flags2 & 0x80),
        'num_sv': num_sv,
        'lon': lon,
        'lat': lat,
        'height': height,
        'hmsl': hmsl,
        'h_acc': h_acc,
        'v_acc': v_acc,
        'vel_n': vel_n,
        'vel_e': vel_e,
        'vel_d': vel_d,
        'g_speed': g_speed,
        'head_mot': head_mot,
        's_acc': s_acc,
        'head_acc': head_acc,
        'p_dop': p_dop,
        'invalid_llh': bool(flags3 & 1),
        'head_veh': head_veh,
        'mag_dec': mag_dec,
        'mag_acc': mag_acc,
    }


def parse_daheading(p):
    """Decode a UBX-NAV-DAHEADING payload into a dict."""
    itow, n, e, d, length, hdg = struct.unpack_from('<IiiiIi', p, 4)
    acc_n, acc_e, acc_d, acc_len, acc_hdg = struct.unpack_from('<IIIII', p, 32)
    f = struct.unpack_from('<I', p, 56)[0]
    return {
        'itow': itow,
        'n': n,
        'e': e,
        'd': d,
        'length': length,
        'heading': hdg,
        'acc_n': acc_n,
        'acc_e': acc_e,
        'acc_d': acc_d,
        'acc_len': acc_len,
        'acc_hdg': acc_hdg,
        'gnss_fix_ok': bool(f & 1),
        'diff_soln': bool(f & 2),
        'rel_valid': bool(f & 4),
        'carr': (f >> 3) & 3,
        'hdg_valid': bool(f & 0x40),
    }


def cm_hp(mm):
    """Split mm into (cm, 0.1 mm part) as used in UBX-NAV-RELPOSNED."""
    cm = int(mm / 10)  # truncate toward zero
    return cm, int(round((mm - cm * 10) * 10))


def offset_llh(lat_e7, lon_e7, h_mm, n_mm, e_mm, d_mm):
    """Shift a lat/lon/height position by a north/east/down offset."""
    lat = math.radians(lat_e7 * 1e-7)
    s2 = math.sin(lat) ** 2
    m = A_WGS * (1 - E2_WGS) / (1 - E2_WGS * s2) ** 1.5
    nr = A_WGS / math.sqrt(1 - E2_WGS * s2)
    dlat = (n_mm / 1000.0) / m
    dlon = (e_mm / 1000.0) / (nr * max(math.cos(lat), 1e-9))
    return (
        int(round(lat_e7 + math.degrees(dlat) * 1e7)),
        int(round(lon_e7 + math.degrees(dlon) * 1e7)),
        int(round(h_mm - d_mm)),
    )


def fix_label(s):
    """Return a short fix-quality label for /gps/info."""
    if not (s['gnss_fix_ok'] and s['fix_type'] in (2, 3, 4)):
        return 'NO FIX'
    if s['carr'] == 2:
        return 'FIXED'
    if s['carr'] == 1:
        return 'FLOAT'
    if s['diff_soln']:
        return 'DGNSS'
    return '3D FIX' if s['fix_type'] == 3 else '2D FIX'


# ----------------------------- the node -----------------------------
class X20DNode(Node):
    """ROS 2 node that configures the ZED-X20D and publishes its data."""

    def __init__(self):
        """Declare parameters, create publishers and start the thread."""
        super().__init__('x20d_gps')
        self.declare_parameter('port', '')
        self.declare_parameter('meas_ms', 1000)
        self.declare_parameter('nav_ratio', 1)
        self.declare_parameter('configure', True)
        self.declare_parameter('save_to_flash', False)
        self.declare_parameter('base_frame_id', 'base_link')
        self.declare_parameter('rover_frame_id', 'base_link')
        self.declare_parameter('heading_offset_deg', 0.0)
        self.declare_parameter('rel_timeout_s', 2.0)

        def gp(name):
            """Return the value of a declared parameter."""
            return self.get_parameter(name).value

        self.base_frame, self.rover_frame = gp('base_frame_id'), gp(
            'rover_frame_id'
        )
        self.rel_timeout_ms = int(gp('rel_timeout_s') * 1000)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.pub = {
            'gps_fix': self.create_publisher(NavSatFix, '/gps/fix', qos),
            'gps_info': self.create_publisher(String, '/gps/info', qos),
            'gps_nav_pvt': self.create_publisher(
                UBXNavPVT, '/gps/nav_pvt', qos
            ),
            'gps_ubx_nav_pvt': self.create_publisher(
                UBXNavPVT, '/gps/ubx_nav_pvt', qos
            ),
            'rover_fix': self.create_publisher(NavSatFix, '/rover/fix', qos),
            'rover_nav_pvt': self.create_publisher(
                UBXNavPVT, '/rover/nav_pvt', qos
            ),
            'rover_ubx_nav_pvt': self.create_publisher(
                UBXNavPVT, '/rover/ubx_nav_pvt', qos
            ),
            'rover_relpos': self.create_publisher(
                UBXNavRelPosNED, '/rover/ubx_nav_rel_pos_ned', qos
            ),
        }
        self.last_rel = None
        self.last_log = 0.0
        self.running = True

        self.config = (
            SIGNAL_KEYS
            + OTHER_KEYS
            + [
                (
                    KEY_DAHEADING_OFFSET,
                    int(round(gp('heading_offset_deg') * 100)),
                    'DAHEADING_OFFSET',
                ),
                (KEY_NAV, int(gp('nav_ratio')), 'RATE-NAV'),
                (KEY_MEAS, int(gp('meas_ms')), 'RATE-MEAS'),
            ]
        )
        self.port_param = gp('port')
        self.do_configure, self.save = gp('configure'), gp('save_to_flash')
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    # ------------- serial / config -------------
    def find_port(self):
        """Return the configured port or the first u-blox receiver found."""
        if self.port_param:
            return self.port_param
        c = sorted(glob.glob('/dev/serial/by-id/*GNSS_receiver*'))
        return c[0] if c else None

    def valget(self, rx, key, layer):
        """Read one configuration key; return None if unknown."""
        rx.ser.write(ubx(0x06, 0x8B, struct.pack('<BBHI', 0, layer, 0, key)))
        for cls, mid, p in rx.frames(time.time() + 1.5):
            if (
                (cls, mid) == (0x06, 0x8B)
                and len(p) >= 8
                and struct.unpack_from('<I', p, 4)[0] == key
            ):
                return int.from_bytes(p[8:8 + vsize(key)], 'little')
            if cls == 0x05 and mid == 0x00 and p[:2] == b'\x06\x8b':
                return None
        return None

    def valset(self, rx, key, val, layers):
        """Write one configuration key; return True on ACK."""
        payload = (
            bytes([1, layers, 0, 0])
            + struct.pack('<I', key)
            + masked(key, val).to_bytes(vsize(key), 'little')
        )
        rx.ser.write(ubx(0x06, 0x8A, payload))
        for cls, mid, p in rx.frames(time.time() + 3):
            if cls == 0x05 and p[:2] == b'\x06\x8a':
                return mid == 0x01
        return False

    def configure(self, rx):
        """Write every configuration key that differs from the target."""
        changed = 0
        for key, val, name in self.config:
            want = masked(key, val)
            layers = 0
            if self.valget(rx, key, 0) != want:
                layers |= L_RAM
            if self.save and self.valget(rx, key, 2) != want:
                layers |= L_BBR | L_FLASH
            if not layers:
                continue
            ok = self.valset(rx, key, val, layers)
            changed += 1
            where = '+'.join(
                n
                for b, n in ((L_RAM, 'RAM'), (L_FLASH, 'FLASH'))
                if layers & b
            )
            if ok:
                self.get_logger().info(f'CFG {name} = {val} [{where}] ACK')
            else:
                self.get_logger().error(f'CFG {name} = {val} [{where}] NAK')
            if key >> 16 == 0x1031:
                time.sleep(0.8)  # signal change restarts the GNSS engine
        meas = {k: v for k, v, _ in self.config}[KEY_MEAS]
        nav = {k: v for k, v, _ in self.config}[KEY_NAV]
        self.get_logger().info(
            f'X20D node ready. {changed} key(s) changed. '
            f'CFG-RATE meas={meas}ms nav={nav} ({1000 / (meas * nav):g} Hz). '
            'Publishing /gps/* (antenna 1) + /rover/* (antenna 2).'
        )

    def run(self):
        """Run the serial loop: find, configure, stream, reconnect."""
        while self.running and rclpy.ok():
            port = self.find_port()
            if not port:
                self.get_logger().warn(
                    'No u-blox GNSS receiver under /dev/serial/by-id, '
                    'retrying ...'
                )
                time.sleep(2)
                continue
            try:
                self.stream(port)
            except (serial.SerialException, OSError) as ex:
                self.get_logger().error(
                    f'Serial error: {ex} – reconnecting in 2 s'
                )
                time.sleep(2)

    def stream(self, port):
        """Open the port, configure if enabled, dispatch frames until stop."""
        with serial.Serial(port, 38400, timeout=0.2) as ser:
            rx = Rx(ser)
            self.get_logger().info(f'Opened {port}')
            if self.do_configure:
                self.configure(rx)
            for frame in rx.frames():
                self.dispatch(*frame)
                if not self.running:
                    return

    def dispatch(self, cls, mid, p):
        """Route one UBX frame to its handler."""
        if (cls, mid) == (0x01, 0x07) and len(p) >= 92:
            self.on_pvt(parse_pvt(p))
        elif (cls, mid) == (0x01, 0x45) and len(p) >= 60:
            self.on_heading(parse_daheading(p))

    # ------------- message building -------------
    def stamp(self, msg, frame):
        """Fill the header time stamp and frame ID of a message."""
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame

    def pvt_msg(self, s, frame):
        """Build a UBXNavPVT message from a decoded NAV-PVT dict."""
        m = UBXNavPVT()
        self.stamp(m, frame)
        for k in (
            'itow',
            'year',
            'month',
            'day',
            'hour',
            'min',
            'sec',
            'valid_date',
            'valid_time',
            'fully_resolved',
            'valid_mag',
            't_acc',
            'nano',
            'gnss_fix_ok',
            'diff_soln',
            'head_veh_valid',
            'confirmed_avail',
            'confirmed_date',
            'confirmed_time',
            'num_sv',
            'lon',
            'lat',
            'height',
            'hmsl',
            'h_acc',
            'v_acc',
            'vel_n',
            'vel_e',
            'vel_d',
            'g_speed',
            'head_mot',
            's_acc',
            'head_acc',
            'p_dop',
            'invalid_llh',
            'head_veh',
            'mag_dec',
            'mag_acc',
        ):
            setattr(m, k, s[k])
        m.gps_fix.fix_type = s['fix_type']
        m.psm.state = s['psm']
        m.carr_soln.status = s['carr']
        return m

    def fix_msg(
        self, s, frame, extra_h_mm=0.0, extra_v_mm=0.0, force_nofix=False
    ):
        """Build a NavSatFix message from a decoded NAV-PVT dict."""
        f = NavSatFix()
        self.stamp(f, frame)
        has_fix = (
            s['gnss_fix_ok'] and s['fix_type'] in (2, 3, 4) and not force_nofix
        )
        if not has_fix:
            f.status.status = NavSatStatus.STATUS_NO_FIX
            f.status.service = 0
        else:
            if s['carr'] > 0:
                f.status.status = NavSatStatus.STATUS_GBAS_FIX
            elif s['diff_soln']:
                f.status.status = NavSatStatus.STATUS_SBAS_FIX
            else:
                f.status.status = NavSatStatus.STATUS_FIX
            f.status.service = (
                NavSatStatus.SERVICE_GPS
                | NavSatStatus.SERVICE_GLONASS
                | NavSatStatus.SERVICE_COMPASS
                | NavSatStatus.SERVICE_GALILEO
            )
        f.latitude = s['lat'] * 1e-7
        f.longitude = s['lon'] * 1e-7
        f.altitude = s['hmsl'] / 1000.0
        h = math.hypot(s['h_acc'], extra_h_mm) / 1000.0
        v = math.hypot(s['v_acc'], extra_v_mm) / 1000.0
        f.position_covariance = [
            h * h,
            0.0,
            0.0,
            0.0,
            h * h,
            0.0,
            0.0,
            0.0,
            v * v,
        ]
        f.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        return f

    def on_pvt(self, s):
        # ---- antenna 1 -> /gps/* (old base) ----
        """Publish the base topics and the derived rover topics."""
        pvt = self.pvt_msg(s, self.base_frame)
        self.pub['gps_nav_pvt'].publish(pvt)
        self.pub['gps_ubx_nav_pvt'].publish(pvt)
        self.pub['gps_fix'].publish(self.fix_msg(s, self.base_frame))
        label = fix_label(s)
        info = (
            f"BASE {label:<10} | Acc: {s['h_acc'] / 1000.0:.4f}m "
            f"| Sats: {s['num_sv']}"
        )
        self.pub['gps_info'].publish(String(data=info))

        # ---- antenna 2 -> /rover/* (old rover) = antenna 1 + relPos ----
        r = self.last_rel
        age = (s['itow'] - r['itow']) % 604800000 if r else None
        rel_ok = (
            r is not None
            and r['rel_valid']
            and age is not None
            and age <= self.rel_timeout_ms
        )
        rs = dict(s)
        if rel_ok:
            rs['lat'], rs['lon'], rs['height'] = offset_llh(
                s['lat'], s['lon'], s['height'], r['n'], r['e'], r['d']
            )
            rs['hmsl'] = s['hmsl'] - r['d']
            rs['h_acc'] = int(
                math.hypot(s['h_acc'], max(r['acc_n'], r['acc_e']))
            )
            rs['v_acc'] = int(math.hypot(s['v_acc'], r['acc_d']))
            rs['carr'] = r['carr'] if s['carr'] == 0 else s['carr']
        else:
            rs['gnss_fix_ok'] = False
            rs['fix_type'] = 0
        rpvt = self.pvt_msg(rs, self.rover_frame)
        self.pub['rover_nav_pvt'].publish(rpvt)
        self.pub['rover_ubx_nav_pvt'].publish(rpvt)
        self.pub['rover_fix'].publish(
            self.fix_msg(rs, self.rover_frame, force_nofix=not rel_ok)
        )

        now = time.time()
        if now - self.last_log >= 1.0:
            self.last_log = now
            self.get_logger().info(
                f"{info} | Fix:{s['fix_type']} CarrSoln:{s['carr']} "
                f"Diff:{int(s['diff_soln'])} vAcc:{s['v_acc'] / 1000:.3f}m"
            )
            if r and r['hdg_valid'] and r['carr'] == 2:
                self.get_logger().info(
                    f"HARDWARE HEADING | OK {r['heading'] * 1e-5:.2f}deg "
                    f"±{r['acc_hdg'] * 1e-5:.2f} "
                    f"baseline {r['length'] / 1000:.3f}m"
                )
            else:
                self.get_logger().warn(
                    'HARDWARE HEADING | DROPPED '
                    '(no fixed dual-antenna solution)'
                )

    def on_heading(self, r):
        """Publish a UBXNavRelPosNED built from NAV-DAHEADING."""
        self.last_rel = r
        m = UBXNavRelPosNED()
        self.stamp(m, self.rover_frame)
        m.version = 1
        m.ref_station_id = 0
        m.itow = r['itow']
        m.rel_pos_n, m.rel_pos_hp_n = cm_hp(r['n'])
        m.rel_pos_e, m.rel_pos_hp_e = cm_hp(r['e'])
        m.rel_pos_d, m.rel_pos_hp_d = cm_hp(r['d'])
        m.rel_pos_length, m.rel_pos_hp_length = cm_hp(r['length'])
        m.rel_pos_heading = r['heading']
        m.acc_n, m.acc_e, m.acc_d = (
            r['acc_n'] * 10,
            r['acc_e'] * 10,
            r['acc_d'] * 10,
        )  # mm -> 0.1 mm
        m.acc_length = r['acc_len'] * 10
        m.acc_heading = r['acc_hdg']
        m.gnss_fix_ok = r['gnss_fix_ok']
        m.diff_soln = r['diff_soln']
        m.rel_pos_valid = r['rel_valid']
        m.carr_soln.status = r['carr']
        m.is_moving = True  # same meaning as the old moving-base rover
        m.ref_pos_miss = False
        m.ref_obs_miss = False
        m.rel_pos_heading_valid = r['hdg_valid']
        m.rel_pos_normalized = False
        self.pub['rover_relpos'].publish(m)

    def destroy_node(self):
        """Stop the serial thread and destroy the node."""
        self.running = False
        super().destroy_node()


def main():
    """Start the node and spin until shutdown."""
    rclpy.init()
    node = X20DNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
