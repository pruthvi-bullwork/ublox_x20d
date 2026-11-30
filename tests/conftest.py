"""Test set-up: stub ROS 2 modules so tests run without ROS or hardware."""

import sys
import types


class _Header:
    """Stand-in for std_msgs/Header."""

    def __init__(self):
        """Create an empty header."""
        self.stamp = None
        self.frame_id = ''


class _Sub:
    """Nested message field (e.g. carr_soln, gps_fix, status)."""


class _Msg:
    """Base class for stub ROS messages."""

    _nested = ()

    def __init__(self, **kwargs):
        """Create nested fields and apply keyword values."""
        self.header = _Header()
        for name in self._nested:
            setattr(self, name, _Sub())
        for key, value in kwargs.items():
            setattr(self, key, value)


class NavSatStatus(_Msg):
    """Stub of sensor_msgs/NavSatStatus."""

    STATUS_NO_FIX = -1
    STATUS_FIX = 0
    STATUS_SBAS_FIX = 1
    STATUS_GBAS_FIX = 2
    SERVICE_GPS = 1
    SERVICE_GLONASS = 2
    SERVICE_COMPASS = 4
    SERVICE_GALILEO = 8


class NavSatFix(_Msg):
    """Stub of sensor_msgs/NavSatFix."""

    COVARIANCE_TYPE_DIAGONAL_KNOWN = 2
    _nested = ('status',)


class String(_Msg):
    """Stub of std_msgs/String."""

    pass


class UBXNavPVT(_Msg):
    """Stub of ublox_ubx_msgs/UBXNavPVT."""

    _nested = ('gps_fix', 'psm', 'carr_soln')


class UBXNavRelPosNED(_Msg):
    """Stub of ublox_ubx_msgs/UBXNavRelPosNED."""

    _nested = ('carr_soln',)


class FakePublisher:
    """Publisher that records every published message."""

    def __init__(self, topic):
        """Remember the topic name."""
        self.topic = topic
        self.msgs = []

    def publish(self, msg):
        """Record a published message."""
        self.msgs.append(msg)


class _Logger:
    """Logger that records every line."""

    def __init__(self):
        """Start with no recorded lines."""
        self.lines = []
        self.site_level = {}

    def _record(self, level, msg):
        """Record a line; like rclpy, one call site may use one level."""
        frame = sys._getframe(2)
        site = (frame.f_code.co_filename, frame.f_lineno)
        if self.site_level.setdefault(site, level) != level:
            raise ValueError(
                'Logger severity cannot be changed between calls.')
        self.lines.append((level, msg))

    def info(self, msg):
        """Record an info line."""
        self._record('info', msg)

    def warn(self, msg):
        """Record a warning line."""
        self._record('warn', msg)

    def error(self, msg):
        """Record an error line."""
        self._record('error', msg)


class _Time:
    """Stand-in for rclpy Time."""

    def to_msg(self):
        """Return a dummy time stamp."""
        return 0


class _Clock:
    """Stand-in for rclpy Clock."""

    def now(self):
        """Return a dummy time."""
        return _Time()


class _Param:
    """Stand-in for rclpy Parameter."""

    def __init__(self, value):
        """Store the parameter value."""
        self.value = value


class Node:
    """Minimal stand-in for rclpy.node.Node."""

    def __init__(self, name):
        """Create an empty parameter table and logger."""
        self._params = {}
        self._logger = _Logger()

    def declare_parameter(self, name, value):
        """Store a parameter default."""
        self._params[name] = value

    def get_parameter(self, name):
        """Return a declared parameter."""
        return _Param(self._params[name])

    def get_logger(self):
        """Return the recording logger."""
        return self._logger

    def get_clock(self):
        """Return the dummy clock."""
        return _Clock()

    def create_publisher(self, _type, topic, _qos):
        """Return a recording publisher."""
        return FakePublisher(topic)

    def destroy_node(self):
        """Do nothing."""
        pass


def _module(name, **attrs):
    """Create a stub module and register it in sys.modules."""
    mod = types.ModuleType(name)
    mod.__dict__.update(attrs)
    sys.modules[name] = mod
    return mod


rclpy = _module(
    'rclpy',
    ok=lambda: True,
    init=lambda: None,
    shutdown=lambda: None,
    spin=lambda node: None,
)
rclpy.node = _module('rclpy.node', Node=Node)
rclpy.qos = _module(
    'rclpy.qos',
    QoSProfile=lambda **kw: kw,
    ReliabilityPolicy=types.SimpleNamespace(RELIABLE=1, BEST_EFFORT=2),
    HistoryPolicy=types.SimpleNamespace(KEEP_LAST=1),
    DurabilityPolicy=types.SimpleNamespace(VOLATILE=2),
)
_module('sensor_msgs')
_module('sensor_msgs.msg', NavSatFix=NavSatFix, NavSatStatus=NavSatStatus)
_module('std_msgs')
_module('std_msgs.msg', String=String)
_module('ublox_ubx_msgs')
_module(
    'ublox_ubx_msgs.msg', UBXNavPVT=UBXNavPVT, UBXNavRelPosNED=UBXNavRelPosNED
)
