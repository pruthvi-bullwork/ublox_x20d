"""Test set-up: stub ROS 2 modules so tests run without ROS or hardware."""

import sys
import types


class _Header:
    def __init__(self):
        self.stamp = None
        self.frame_id = ""


class _Sub:
    """Nested message field (e.g. carr_soln, gps_fix, status)."""


class _Msg:
    _nested = ()

    def __init__(self, **kwargs):
        self.header = _Header()
        for name in self._nested:
            setattr(self, name, _Sub())
        for key, value in kwargs.items():
            setattr(self, key, value)


class NavSatStatus(_Msg):
    STATUS_NO_FIX = -1
    STATUS_FIX = 0
    STATUS_SBAS_FIX = 1
    STATUS_GBAS_FIX = 2
    SERVICE_GPS = 1
    SERVICE_GLONASS = 2
    SERVICE_COMPASS = 4
    SERVICE_GALILEO = 8


class NavSatFix(_Msg):
    COVARIANCE_TYPE_DIAGONAL_KNOWN = 2
    _nested = ("status",)


class String(_Msg):
    pass


class UBXNavPVT(_Msg):
    _nested = ("gps_fix", "psm", "carr_soln")


class UBXNavRelPosNED(_Msg):
    _nested = ("carr_soln",)


class FakePublisher:
    def __init__(self, topic):
        self.topic = topic
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


class _Logger:
    def __init__(self):
        self.lines = []

    def info(self, msg):
        self.lines.append(("info", msg))

    def warn(self, msg):
        self.lines.append(("warn", msg))

    def error(self, msg):
        self.lines.append(("error", msg))


class _Time:
    def to_msg(self):
        return 0


class _Clock:
    def now(self):
        return _Time()


class _Param:
    def __init__(self, value):
        self.value = value


class Node:
    def __init__(self, name):
        self._params = {}
        self._logger = _Logger()

    def declare_parameter(self, name, value):
        self._params[name] = value

    def get_parameter(self, name):
        return _Param(self._params[name])

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return _Clock()

    def create_publisher(self, _type, topic, _qos):
        return FakePublisher(topic)

    def destroy_node(self):
        pass


def _module(name, **attrs):
    mod = types.ModuleType(name)
    mod.__dict__.update(attrs)
    sys.modules[name] = mod
    return mod


rclpy = _module(
    "rclpy",
    ok=lambda: True,
    init=lambda: None,
    shutdown=lambda: None,
    spin=lambda node: None,
)
rclpy.node = _module("rclpy.node", Node=Node)
rclpy.qos = _module(
    "rclpy.qos",
    QoSProfile=lambda **kw: kw,
    ReliabilityPolicy=types.SimpleNamespace(RELIABLE=1, BEST_EFFORT=2),
    HistoryPolicy=types.SimpleNamespace(KEEP_LAST=1),
    DurabilityPolicy=types.SimpleNamespace(VOLATILE=2),
)
_module("sensor_msgs")
_module("sensor_msgs.msg", NavSatFix=NavSatFix, NavSatStatus=NavSatStatus)
_module("std_msgs")
_module("std_msgs.msg", String=String)
_module("ublox_ubx_msgs")
_module(
    "ublox_ubx_msgs.msg", UBXNavPVT=UBXNavPVT, UBXNavRelPosNED=UBXNavRelPosNED
)