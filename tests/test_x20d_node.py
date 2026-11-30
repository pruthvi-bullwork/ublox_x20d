"""Unit tests for x20d_node.

Run with: python3 -m pytest --cov=x20d_node --cov-report=xml
"""

import struct
import threading
import time

import pytest

import x20d_node as n


# ------------------------------------------------------------------ helpers
def pvt_payload(
    fix=3,
    flags=0x43,
    h_acc=128,
    v_acc=185,
    num_sv=30,
    lat=130749133,
    lon=773656659,
):
    """Build a NAV-PVT payload with the given values."""
    p = bytearray(92)
    struct.pack_into('<IHBBBBBB', p, 0, 100000, 2026, 11, 30, 7, 30, 0, 0x07)
    p[20], p[21], p[22], p[23] = fix, flags, 0xE0, num_sv
    struct.pack_into('<iiii', p, 24, lon, lat, 800000, 887700)
    struct.pack_into('<II', p, 40, h_acc, v_acc)
    return bytes(p)


def heading_payload(flags=0x77, itow=100000):
    """Build a NAV-DAHEADING payload with the given flags."""
    p = bytearray(60)
    p[0] = 2
    struct.pack_into('<IiiiIi', p, 4, itow, -992, 256, 18, 1025, 16551000)
    struct.pack_into('<IIIII', p, 32, 10, 10, 12, 8, 55600)
    struct.pack_into('<I', p, 56, flags)
    return bytes(p)


class FakeSerial:
    """Serial double: serves bytes in chunks, answers UBX config polls."""

    def __init__(self, data=b'', chunk=13, ram=None, flash=None, nak=()):
        """Store the data to serve and the simulated receiver state."""
        self.data = bytearray(data)
        self.chunk = chunk
        self.ram = ram if ram is not None else {}
        self.flash = flash if flash is not None else {}
        self.nak = set(nak)
        self.written = []

    @property
    def in_waiting(self):
        """Return how many bytes the next read may take."""
        return min(self.chunk, len(self.data))

    def read(self, size):
        """Return up to size bytes."""
        out = bytes(self.data[:size])
        del self.data[:size]
        return out

    def write(self, msg):
        """Record a frame and queue the receiver answer."""
        self.written.append(msg)
        cls, mid, payload = msg[2], msg[3], msg[6:-2]
        if (cls, mid) == (0x06, 0x8B):
            layer, key = payload[1], struct.unpack_from('<I', payload, 4)[0]
            store = self.ram if layer == 0 else self.flash
            if key in store:
                val = store[key].to_bytes(n.vsize(key), 'little')
                self.data += n.ubx(
                    0x06,
                    0x8B,
                    bytes([1, layer, 0, 0]) + struct.pack('<I', key) + val,
                )
            else:
                self.data += n.ubx(0x05, 0x00, b'\x06\x8b')
        elif (cls, mid) == (0x06, 0x8A):
            key = struct.unpack_from('<I', payload, 4)[0]
            ack = 0x00 if key in self.nak else 0x01
            self.data += n.ubx(0x05, ack, b'\x06\x8a')

    def __enter__(self):
        """Enter the context manager."""
        return self

    def __exit__(self, *exc):
        """Leave the context manager."""
        return False


@pytest.fixture
def node(monkeypatch):
    """Create a node without starting its serial thread."""
    monkeypatch.setattr(threading.Thread, 'start', lambda self: None)
    monkeypatch.setattr(n.time, 'sleep', lambda s: None)
    return n.X20DNode()


# ------------------------------------------------------------------ framing
def test_checksum_roundtrip_and_corruption():
    """Check that valid frames pass and corrupted frames fail."""
    frame = n.ubx(0x01, 0x07, b'\x01\x02\x03')
    assert n.checksum_ok(frame)
    bad = bytearray(frame)
    bad[-1] ^= 0xFF
    assert not n.checksum_ok(bytes(bad))


def test_rx_finds_valid_frames_in_messy_stream():
    """Check that only valid frames are extracted from noise."""
    bad = bytearray(n.ubx(0x01, 0x07, bytes(92)))
    bad[-1] ^= 1
    stream = (
        b'$GNGGA,junk*00\r\n\x00\xb5'
        + n.ubx(0x01, 0x07, bytes(92))
        + bytes(bad)
        + b'\xb5\x62\xff\xff'  # absurd length -> skipped
        + n.ubx(0x01, 0x45, bytes(60))
        + n.ubx(0x05, 0x01, b'\x06\x8a')
    )
    rx = n.Rx(FakeSerial(stream))
    got = [(c, m, len(p)) for c, m, p in rx.frames(time.time() + 0.3)]
    assert got == [(0x01, 0x07, 92), (0x01, 0x45, 60), (0x05, 0x01, 2)]


def test_rx_waits_for_incomplete_frame():
    """Check that a partial frame is held until complete."""
    frame = n.ubx(0x01, 0x07, bytes(92))
    rx = n.Rx(FakeSerial(frame[:20]))
    assert list(rx.frames(time.time() + 0.05)) == []
    rx.ser.data += frame[20:]
    assert len(list(rx.frames(time.time() + 0.05))) == 1


# ---------------------------------------------------- helpers / parsing
def test_vsize_and_masked():
    """Check value sizes and masking of configuration keys."""
    assert n.vsize(0x10310026) == 1  # L
    assert n.vsize(0x30210001) == 2  # U2
    assert n.vsize(0x401100E4) == 4  # I4
    assert n.masked(0x401100E4, -1) == 0xFFFFFFFF


def test_parse_pvt():
    """Check NAV-PVT decoding."""
    s = n.parse_pvt(pvt_payload())
    assert (
        s['fix_type'] == 3
        and s['gnss_fix_ok']
        and s['diff_soln']
        and s['carr'] == 1
    )
    assert s['num_sv'] == 30 and s['h_acc'] == 128 and s['v_acc'] == 185
    assert (
        s['lat'] == 130749133 and s['lon'] == 773656659 and s['hmsl'] == 887700
    )
    assert s['confirmed_time'] and s['valid_date'] and s['year'] == 2026


def test_parse_daheading():
    """Check NAV-DAHEADING decoding."""
    r = n.parse_daheading(heading_payload())
    assert (r['n'], r['e'], r['d'], r['length']) == (-992, 256, 18, 1025)
    assert r['rel_valid'] and r['hdg_valid'] and r['carr'] == 2
    assert r['acc_hdg'] == 55600


@pytest.mark.parametrize(
    'mm, expected',
    [(-992, (-99, -20)), (18, (1, 80)), (1025, (102, 50)), (0, (0, 0))],
)
def test_cm_hp(mm, expected):
    """Check the mm to cm + high-precision split."""
    assert n.cm_hp(mm) == expected


def test_offset_llh_one_metre_north_and_east():
    """Check a 1 m north/east/up position shift."""
    lat, lon, h = n.offset_llh(130749133, 773656659, 800000, 1000, 1000, -500)
    assert 85 < lat - 130749133 < 95  # 1 m north ~ 9.0e-6 deg
    assert 88 < lon - 773656659 < 96  # 1 m east at 13 deg lat ~ 9.2e-6 deg
    assert h == 800500


@pytest.mark.parametrize(
    'fix, ok, carr, diff, label',
    [
        (0, False, 0, False, 'NO FIX'),
        (3, True, 2, True, 'FIXED'),
        (3, True, 1, True, 'FLOAT'),
        (3, True, 0, True, 'DGNSS'),
        (3, True, 0, False, '3D FIX'),
        (2, True, 0, False, '2D FIX'),
    ],
)
def test_fix_label(fix, ok, carr, diff, label):
    """Check every fix-quality label."""
    assert (
        n.fix_label(
            {
                'fix_type': fix,
                'gnss_fix_ok': ok,
                'carr': carr,
                'diff_soln': diff,
            }
        )
        == label
    )


# ---------------------------------------------------- node: publishing
def test_on_heading_builds_relposned(node):
    """Check the RelPosNED message built from DAHEADING."""
    node.on_heading(n.parse_daheading(heading_payload()))
    m = node.pub['rover_relpos'].msgs[-1]
    assert (m.rel_pos_n, m.rel_pos_hp_n) == (-99, -20)
    assert (
        m.rel_pos_length == 102 and m.acc_n == 100 and m.acc_heading == 55600
    )
    assert (
        m.rel_pos_heading_valid
        and m.rel_pos_valid
        and m.carr_soln.status == 2
        and m.is_moving
    )


def test_on_pvt_publishes_base_and_rover(node):
    """Check base and rover topics after PVT and heading."""
    node.on_heading(n.parse_daheading(heading_payload()))
    node.on_pvt(n.parse_pvt(pvt_payload()))
    base = node.pub['gps_fix'].msgs[-1]
    rover = node.pub['rover_fix'].msgs[-1]
    assert base.status.status == 2 and base.altitude == pytest.approx(887.7)
    assert base.position_covariance[0] == pytest.approx(0.128**2)
    assert (
        base.position_covariance_type == 2
        and base.header.frame_id == 'base_link'
    )
    assert rover.status.status == 2 and rover.latitude < base.latitude
    assert node.pub['gps_info'].msgs[-1].data.startswith('BASE FLOAT')
    assert node.pub['gps_ubx_nav_pvt'].msgs[-1].carr_soln.status == 1
    assert len(node.pub['rover_ubx_nav_pvt'].msgs) == 1


def test_rover_no_fix_without_heading(node):
    """Check that the rover reports no fix without a vector."""
    node.on_pvt(n.parse_pvt(pvt_payload()))
    assert node.pub['rover_fix'].msgs[-1].status.status == -1
    assert any(level == 'warn' for level, _ in node.get_logger().lines)


@pytest.mark.parametrize('flags, status', [(0x01 | 0x02, 1), (0x01, 0)])
def test_fix_status_sbas_and_plain(node, flags, status):
    """Check SBAS and plain fix status values."""
    node.on_pvt(n.parse_pvt(pvt_payload(flags=flags)))
    assert node.pub['gps_fix'].msgs[-1].status.status == status


def test_no_fix_status(node):
    """Check the no-fix status value."""
    node.on_pvt(n.parse_pvt(pvt_payload(fix=0, flags=0)))
    assert node.pub['gps_fix'].msgs[-1].status.status == -1


def test_dispatch_routes_messages(node):
    """Check that frames reach the right handler."""
    node.dispatch(0x01, 0x45, heading_payload())
    node.dispatch(0x01, 0x07, pvt_payload())
    node.dispatch(0x05, 0x01, b'xx')  # ignored
    assert (
        len(node.pub['rover_relpos'].msgs) == 1
        and len(node.pub['gps_fix'].msgs) == 1
    )


# ---------------------------------------------------- node: configuration
def test_configure_writes_only_changed_keys(node):
    """Check that only differing keys are written."""
    ram = {key: n.masked(key, val) for key, val, _ in node.config}
    ram[0x30210001] = 500  # RATE-MEAS differs
    ser = FakeSerial(ram=ram)
    node.configure(n.Rx(ser))
    sets = [w for w in ser.written if w[2:4] == b'\x06\x8a']
    assert (
        len(sets) == 1
        and struct.unpack_from('<I', sets[0], 10)[0] == 0x30210001
    )


def test_configure_save_to_flash_and_nak(node):
    """Check flash layers and NAK logging."""
    node.save = True
    ser = FakeSerial(ram={}, flash={}, nak={0x10310026})
    node.configure(n.Rx(ser))
    sets = [w for w in ser.written if w[2:4] == b'\x06\x8a']
    assert len(sets) == len(node.config)
    assert all(w[7] == (n.L_RAM | n.L_BBR | n.L_FLASH) for w in sets)
    assert any(level == 'error' for level, _ in node.get_logger().lines)


def test_valset_without_answer_returns_false(node):
    """Check that a silent receiver gives False."""
    class Silent(FakeSerial):
        """Fake port that never answers."""

        def write(self, msg):
            """Record a frame without answering."""
            self.written.append(msg)

    assert node.valset(n.Rx(Silent()), 0x30210001, 1000, n.L_RAM) is False


# ---------------------------------------------------- node: serial loop
def test_stream_configures_and_dispatches(node, monkeypatch):
    """Check configure-then-stream on a fake port."""
    data = n.ubx(0x01, 0x45, heading_payload()) + n.ubx(
        0x01, 0x07, pvt_payload()
    )
    fake = FakeSerial(
        ram={key: n.masked(key, val) for key, val, _ in node.config}
    )
    monkeypatch.setattr(n.serial, 'Serial', lambda *a, **k: fake)
    configure = node.configure

    def configure_then_stream(rx):
        """Configure, then queue navigation data."""
        configure(rx)
        rx.ser.data += data  # navigation data arrives after configuration

    node.configure = configure_then_stream
    original = node.dispatch

    def dispatch_then_stop(*frame):
        """Dispatch a frame and stop after PVT."""
        original(*frame)
        if frame[:2] == (0x01, 0x07):
            node.running = False

    node.dispatch = dispatch_then_stop
    node.stream('/dev/fake')
    assert (
        len(node.pub['gps_fix'].msgs) == 1
        and len(node.pub['rover_relpos'].msgs) == 1
    )


def test_run_retries_until_stopped(node, monkeypatch):
    """Check retry on missing port and serial errors."""
    calls = []

    def find_port():
        """Return no port first, then a fake port."""
        calls.append(1)
        if len(calls) == 1:
            return None  # no receiver yet
        node.running = len(calls) < 3
        return '/dev/fake'

    def broken_stream(port):
        """Simulate an unplugged receiver."""
        raise OSError('unplugged')

    monkeypatch.setattr(node, 'find_port', find_port)
    monkeypatch.setattr(node, 'stream', broken_stream)
    node.run()
    lines = node.get_logger().lines
    assert any('retrying' in text for _, text in lines)
    assert any('Serial error' in text for _, text in lines)


def test_find_port(node, monkeypatch):
    """Check port auto-detection and the port parameter."""
    monkeypatch.setattr(
        n.glob,
        'glob',
        lambda pattern: ['/dev/serial/by-id/b', '/dev/serial/by-id/a'],
    )
    assert node.find_port() == '/dev/serial/by-id/a'
    node.port_param = '/dev/ttyACM9'
    assert node.find_port() == '/dev/ttyACM9'


def test_main_runs_and_shuts_down(monkeypatch):
    """Check that main() starts and stops cleanly."""
    monkeypatch.setattr(threading.Thread, 'start', lambda self: None)
    n.main()
