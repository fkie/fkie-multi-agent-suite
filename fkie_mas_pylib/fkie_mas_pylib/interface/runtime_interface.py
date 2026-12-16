# ruff: noqa: N801, N802, N803, A002
# camelCase names, nested upper-case classes and the arguments id/type/filter
# are part of the public API and are kept on purpose
import contextlib
import csv
import os
import platform
import time
import traceback
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import cast

import psutil
from typing_extensions import override

from fkie_mas_pylib import names
from fkie_mas_pylib.interface import JsonStrMixin
from fkie_mas_pylib.logging.logging import Log

# separator of ROS names (same value as rospy.names.SEP, so rospy is not needed here)
SEP = "/"

# value types accepted by RosParameter
ParamValue = int | float | bool | str | Sequence[object] | Mapping[str, object]

# result types of RosParameter.typed_value()
TypedValue = ParamValue | list[str] | list[int] | list[float] | list[bool]


def get_node_name(name: str) -> str:
    """
    :param str name: the complete name of the node.
    :return: The name without namespace.
    :rtype: str
    """
    return os.path.basename(name).strip(SEP)  # noqa: PTH119


@dataclass
class DelayRosUpdateState:
    def __init__(self, sec: float = 0) -> None:
        self.sec = sec


@dataclass
class RosDuration:
    def __init__(self, sec: int = 0, nanosec: int = 0) -> None:
        self.sec = sec
        self.nanosec = nanosec


class RosQos:
    """
    Quality of service settings for a ros topic.
    Uses default QoS settings for publishers and subscriptions.
    """

    class RELIABILITY:
        # Implementation specific default
        SYSTEM_DEFAULT = 0
        # Guarantee that samples are delivered, may retry multiple times.
        RELIABLE = 1
        # Attempt to deliver samples, but some may be lost if the network is not robust
        BEST_EFFORT = 2
        # Reliability policy has not yet been set
        UNKNOWN = 3

    # QoS history enumerations describing how samples endure
    class HISTORY:
        # Implementation default for history policy
        SYSTEM_DEFAULT = 0
        # Only store up to a maximum number of samples, dropping oldest once max is exceeded
        KEEP_LAST = 1
        # Store all samples, subject to resource limits
        KEEP_ALL = 2
        # History policy has not yet been set
        UNKNOWN = 3

    # QoS durability enumerations describing how samples persist
    class DURABILITY:
        # Implementation specific default
        SYSTEM_DEFAULT = 0
        # The rmw publisher is responsible for persisting samples for "late-joining" subscribers
        TRANSIENT_LOCAL = 1
        # Samples are not persistent
        VOLATILE = 2
        # Durability policy has not yet been set
        UNKNOWN = 3

    # QoS liveliness enumerations that describe a publisher's reporting policy for its alive status.
    # For a subscriber, these are its requirements for its topic's publishers.
    class LIVELINESS:
        # Implementation specific default
        SYSTEM_DEFAULT = 0
        # The signal that establishes a Topic is alive comes from the ROS rmw layer.
        AUTOMATIC = 1
        # Deprecated: Explicitly asserting node liveliness is required in this case.
        MANUAL_BY_NODE = 2
        # The signal that establishes a Topic is alive is at the Topic level. Only publishing a message
        # on the Topic or an explicit signal from the application to assert liveliness on the Topic
        # will mark the Topic as being alive.
        # Using `3` for backwards compatibility.
        MANUAL_BY_TOPIC = 3
        # Durability policy has not yet been set
        UNKNOWN = 4

    def __init__(
        self,
        durability: int = DURABILITY.VOLATILE,
        history: int = HISTORY.KEEP_LAST,
        depth: int = 10,
        liveliness: int = LIVELINESS.SYSTEM_DEFAULT,
        reliability: int = RELIABILITY.RELIABLE,
        deadline: RosDuration | None = None,
        liveliness_lease_duration: RosDuration | None = None,
        lifespan: RosDuration | None = None,
        avoid_ros_namespace_conventions: bool = False,
    ) -> None:
        self.durability = durability
        self.history = history
        self.depth = depth
        self.liveliness = liveliness
        self.reliability = reliability
        # no shared default instances, every QoS gets its own durations
        self.deadline = RosDuration() if deadline is None else deadline
        self.liveliness_lease_duration = (
            RosDuration() if liveliness_lease_duration is None else liveliness_lease_duration
        )
        self.lifespan = RosDuration() if lifespan is None else lifespan
        self.avoid_ros_namespace_conventions = avoid_ros_namespace_conventions

    @staticmethod
    def reliabilityToString(value: int) -> str:
        match value:
            case RosQos.RELIABILITY.SYSTEM_DEFAULT:
                return "system_default"
            case RosQos.RELIABILITY.RELIABLE:
                return "reliable"
            case RosQos.RELIABILITY.BEST_EFFORT:
                return "best_effort"
            case _:
                return "best_available"

    @staticmethod
    def durabilityToString(value: int) -> str:
        match value:
            case RosQos.DURABILITY.SYSTEM_DEFAULT:
                return "system_default"
            case RosQos.DURABILITY.TRANSIENT_LOCAL:
                return "transient_local"
            case RosQos.DURABILITY.VOLATILE:
                return "volatile"
            case _:
                return "best_available"

    @staticmethod
    def livelinessToString(value: int) -> str:
        match value:
            case RosQos.LIVELINESS.SYSTEM_DEFAULT:
                return "system_default"
            case RosQos.LIVELINESS.AUTOMATIC:
                return "automatic"
            case RosQos.LIVELINESS.MANUAL_BY_NODE:
                return "manual_by_node"
            case RosQos.LIVELINESS.MANUAL_BY_TOPIC:
                return "manual_by_topic"
            case _:
                return "best_available"

    @staticmethod
    def historyToString(value: int) -> str:
        match value:
            case RosQos.HISTORY.SYSTEM_DEFAULT:
                return "system_default"
            case RosQos.HISTORY.KEEP_LAST:
                return "keep_last"
            case RosQos.HISTORY.KEEP_ALL:
                return "keep_all"
            case _:
                return "unknown"


@dataclass
class IncompatibleQos:
    def __init__(self, node_id: str, compatibility: str, reason: str) -> None:
        self.node_id = node_id
        self.compatibility = compatibility
        self.reason = reason


@dataclass
class EndpointInfo:
    def __init__(self, gid: str, node_id: str, qos: RosQos | None, incompatible_qos: list[IncompatibleQos]) -> None:
        self.gid = gid
        self.node_id = node_id
        self.qos = qos
        self.incompatible_qos = incompatible_qos


class RosTopicId:
    def __init__(self, name: str, msg_type: str) -> None:
        self.name = name
        self.msg_type = msg_type

    @override
    def __str__(self) -> str:
        return f"{self.name}#{self.msg_type}"

    @override
    def __hash__(self) -> int:
        return hash((self.name, self.msg_type))

    @override
    def __eq__(self, other: object) -> bool:
        if not isinstance(other, RosTopicId):
            return False
        return self.name == other.name and self.msg_type == other.msg_type


class RosTopic(JsonStrMixin):
    def __init__(self, name: str, msg_type: str) -> None:
        self.id = str(RosTopicId(name, msg_type))
        self.name = name
        self.msg_type = msg_type
        self.publisher: list[EndpointInfo] = []
        self.subscriber: list[EndpointInfo] = []

    def get_topic_id(self) -> RosTopicId:
        return RosTopicId(self.name, self.msg_type)


class RosService(JsonStrMixin):
    def __init__(self, name: str, srv_type: str) -> None:
        self.id = str(RosTopicId(name, srv_type))
        self.name = name
        self.srv_type = srv_type
        self.masteruri = ""
        self.service_API_URI = ""
        self.provider: list[str] = []
        self.requester: list[str] = []
        self.location = "unknown"
        self.is_request = False

    def get_topic_id(self) -> RosTopicId:
        return RosTopicId(self.name, self.srv_type)


@dataclass
class RosParameterRange:
    from_value: int | float | None
    to_value: int | float | None
    step: int | float | None

    def __init__(self, from_value: int | float | None, to_value: int | float | None, step: int | float | None) -> None:
        self.from_value = from_value
        self.to_value = to_value
        self.step = step


class RosParameter:
    """
    Models a ROS parameter object
    """

    def __init__(self, node: str, name: str, value: ParamValue, type: str | None = None) -> None:
        self.node = node
        self.name = name
        self.value = value
        # infer the type from the value if it is not given
        self.type: str = self._infer_type() if type is None else type
        self.readonly: bool = False
        self.description: str | None = None
        self.additional_constraints: str | None = None
        self.floating_point_range: list[RosParameterRange] = []
        self.integer_range: list[RosParameterRange] = []

    def _infer_type(self) -> str:
        """Infer the type name from the value, e.g. <class 'int'> becomes "int"."""
        value_class = type(self.value)
        if value_class.__module__ == "builtins":
            return value_class.__qualname__
        return f"{value_class.__module__}.{value_class.__qualname__}"

    def get_type(self) -> str:
        """
        Return object type as string: for instance, from [<class 'int'>]  to "int"
        """
        return self.type

    def _items(self) -> list[str]:
        """Return the value as list of stripped strings (value is a list or a comma separated string)."""
        if isinstance(self.value, list | tuple):
            return [str(item).strip() for item in self.value]
        return [item.strip() for item in str(self.value).split(",")]

    def typed_value(self) -> TypedValue:  # noqa: PLR0911
        match self.type:
            case "str":
                return self.value
            case "int":
                return int(cast("int | float | str", self.value))
            case "float":
                return float(cast("int | float | str", self.value))
            case "bool":
                if isinstance(self.value, str):
                    return self.value.lower() in {"true", "1"}
                return self.value
            case "list":
                return self._items()
            case "str[]":
                if isinstance(self.value, list | tuple):
                    return self._items()
                # parse quoted csv, e.g. 'a, "b,c"'
                return [item.strip() for item in next(csv.reader([str(self.value).replace(', "', ',"')]), [])]
            case "int[]":
                return [int(item) for item in self._items()]
            case "float[]":
                return [float(item) for item in self._items()]
            case "bool[]":
                return [item.lower() in {"true", "1"} for item in self._items()]
            case _:
                Log.warn(
                    f"not changed parameter type: {self.type}, value type: {type(self.value)}, value: {self.value}"
                )
                return self.value

    @override
    def __str__(self) -> str:
        return f"{self.name}: {self.value} ({self.type})"

    @override
    def __repr__(self) -> str:
        return f"{self.name}: {self.value} ({self.type})"


class RosNode(JsonStrMixin):
    def __init__(self, id: str, name: str) -> None:
        self.id = id
        self.gid: str | None = None  # used while creation of the node
        self.is_container = False
        self.container_name = ""
        self.name = name  # with namespace
        self.namespace = names.namespace(name, with_sep_suffix=False)
        self.status = "running"
        self.pid = -1
        # process ids of the screen('s) or processes found by __node:={basename} and __ns:={namespace}
        self.process_ids: list[int] = []
        self.node_API_URI: str | None = None
        self.masteruri: str | None = None
        self.location = "unknown"
        self.is_local = False
        self.publishers: list[RosTopicId] = []
        self.subscribers: list[RosTopicId] = []
        self.services: list[RosTopicId] = []
        self.screens: list[str] = []
        self.parameters: list[RosParameter] = []
        self.system_node = False
        self.enclave = ""


class RosComposable:
    def __init__(self, container_name: str, node_id: str, nodes: list[str] | None = None) -> None:
        self.containerName = container_name
        self.nodeId = node_id
        self.nodes: list[str] = [] if nodes is None else nodes
        self.composableIds: list[tuple[str, int]] = []


@dataclass
class LifecycleTransition:
    def __init__(self, label: str, id: int) -> None:
        self.label = label
        self.id = id


class RosLifecycleState:
    def __init__(
        self,
        id: str,
        name: str,
        state: str = "unknown",
        available_transitions: list[LifecycleTransition] | None = None,
    ) -> None:
        self.id = id
        self.name = name
        self.state = state
        self.available_transitions: list[LifecycleTransition] = (
            [] if available_transitions is None else available_transitions
        )


class RosProvider(JsonStrMixin):
    """
    :param str name: the name of the ROS Host
    :param str host: hostname
    :param int port: port of the interface server (websocket or crossbar-wamp)
    :param str masteruri: master uri
    :param bool origin: True if the provider represents itself, otherwise it is a discovered provider.
    :param str[] hostnames: All known hostnames for this provides, e.g. IPv4 IPv6 or names.
    """

    def __init__(
        self,
        name: str,
        host: str,
        port: int,
        masteruri: str = "",
        origin: bool = False,
        hostnames: list[str] | None = None,
    ) -> None:
        # add ROS information, os.environ.get does not raise, so no try/except is needed
        self.ros_version = os.environ.get("ROS_VERSION", "")
        self.ros_distro = os.environ.get("ROS_DISTRO", "")
        self.ros_domain_id = os.environ.get("ROS_DOMAIN_ID", "")

        # add distro to name, to prevent collisions when ROS1 and ROS2
        # run simultaneously on the same host
        # type: crossbar-wamp, websocket
        self.name = f"{name} [{self.ros_distro}]"
        self.host = host
        self.port = port
        self.type = "websocket"
        self.masteruri = masteruri
        self.origin = origin
        self.hostnames = hostnames if hostnames is not None else []


class SystemInformation(JsonStrMixin):
    """Information about the operating system, CPU, RAM and disk."""

    def getSystemInfo(self) -> dict[str, object]:
        info: dict[str, object] = {}
        uname = platform.uname()

        platform_name = uname.system
        if "darwin" in platform_name.lower():
            platform_name = "macOS"

        # system information
        info["os"] = platform_name
        info["osRelease"] = uname.release
        info["osArch"] = uname.machine
        info["osPlatform"] = platform.platform(aliased=True, terse=True)
        info["osVersion"] = platform.version()

        # CPU information
        info["cpu"] = platform.processor()
        with contextlib.suppress(Exception):
            info["cpuCores"] = psutil.cpu_count(logical=False)
            info["cpuThreads"] = psutil.cpu_count(logical=True)

        # RAM information
        with contextlib.suppress(Exception):
            ram = psutil.virtual_memory()
            info["ram"] = ram.total / 1024**3
            info["ramUsed"] = (ram.total - ram.available) / 1024**3
            info["ramAvailable"] = ram.available / 1024**3
            info["ramPercent"] = ram.percent

        # disk information
        with contextlib.suppress(Exception):
            disk = psutil.disk_usage("/")
            info["disk"] = disk.total / 1024**3
            info["diskUsed"] = (disk.total - disk.free) / 1024**3
            info["diskFree"] = disk.free / 1024**3
            info["diskPercent"] = disk.percent

        return info

    def __init__(self) -> None:
        self.system_info: dict[str, object]
        try:
            self.system_info = self.getSystemInfo()
        except Exception:  # noqa: BLE001
            Log.error(f"Error when create system information: {traceback.format_exc()}")
            self.system_info = {}


class SystemEnvironment(JsonStrMixin):
    """Environment variables of the current process."""

    def __init__(self) -> None:
        self.environment: dict[str, str] = dict(os.environ)


class ScreensMapping(JsonStrMixin):
    """
    :param str name: full node name
    :param [str] screens: list the screen names associated with given node.
    """

    def __init__(self, name: str, screens: list[str]) -> None:
        self.name = name
        self.screens = screens


class SystemWarning:
    """
    :param str message: short warning message.
    :param str details: long description.
    :param str hint: note on the possible solution.
    """

    def __init__(self, msg: str, details: str = "", hint: str = "") -> None:
        self.message = msg
        self.details = details
        self.hint = hint
        self.timestamp = time.time()


class SystemWarningGroup:
    """
    :param str id: id of the warning group, on of ID_*.
    :param list[SystemWarning] warnings: list of warnings.
    """

    ID_ADDR_MISMATCH = "ADDR_MISMATCH"
    ID_RESOLVE_FAILED = "RESOLVE_FAILED"
    ID_UDP_SEND = "UDP_SEND"
    ID_EXCEPTION = "EXCEPTION"
    ID_TIME_JUMP = "TIME_JUMP"
    ID_ROS_STATE = "ROS_STATE_CHECK"

    def __init__(self, id: str, warnings: list[SystemWarning] | None = None) -> None:
        self.id = id
        self.warnings = [] if warnings is None else warnings

    def append(self, warning: SystemWarning) -> None:
        self.warnings.append(warning)

    def copy(self) -> "SystemWarningGroup":
        result = SystemWarningGroup(self.id)
        result.warnings = [SystemWarning(w.message, w.details, w.hint) for w in self.warnings]
        return result

    @override
    def __eq__(self, other: object) -> bool:
        if not isinstance(other, SystemWarningGroup):
            return NotImplemented
        if self.id != other.id:
            return False
        if len(self.warnings) != len(other.warnings):
            return False
        other_messages = {warning.message for warning in other.warnings}
        return all(warning.message in other_messages for warning in self.warnings)

    # mutable object, keep it unhashable (same behavior as before)
    __hash__ = None  # pyright: ignore[reportAssignmentType]


@dataclass
class SubscriberFilter:
    """
    Parametrization of a subscriber to echo a topic.
    :param bool no_data: report only statistics without message content.
    :param bool no_arr: exclude arrays.
    :param bool no_str: exclude string fields.
    :param int hz: rate to forward messages. Ignored on latched topics. Disabled by 0. Default: 1
    :param int window: window size, in # of messages, for calculating rate
    """

    def __init__(
        self,
        no_data: bool = False,
        no_arr: bool = False,
        no_str: bool = False,
        hz: float = 1,
        window: int = 0,
        arrayItemsCount: int = 15,
        resetStats: bool = False,
    ) -> None:
        self.no_data = no_data
        self.no_arr = no_arr
        self.no_str = no_str
        self.hz = hz
        self.window = window
        self.arrayItemsCount = arrayItemsCount
        self.resetStats = resetStats


class SubscriberNode:
    """
    Parametrization of a subscriber to echo a topic.
    :param str topic: Name of the ROS topic to listen to (e.g. '/chatter').
    :param str message_type: Type of the ROS message (e.g. 'std_msgs/msg/String'). (Only ROS2)
    :param bool tcp_no_delay: use the TCP_NODELAY transport hint when subscribing to topics (Only ROS1)
    :param bool use_sim_time: Enable ROS simulation time (Only ROS2)
    :param SubscriberFilter filter: filter
    """

    def __init__(
        self,
        topic: str,
        message_type: str = "",
        tcp_no_delay: bool = False,
        use_sim_time: bool = False,
        filter: SubscriberFilter | None = None,
        qos: RosQos | None = None,
    ) -> None:
        self.topic = topic
        self.message_type = message_type
        self.tcp_no_delay = tcp_no_delay
        self.use_sim_time = use_sim_time
        # no shared default instances
        self.filter = SubscriberFilter() if filter is None else filter
        self.qos = RosQos() if qos is None else qos


class SubscriberEvent:
    """
    Event message published by SubscriberNode.
    :param str topic: Name of the ROS topic to listen to (e.g. '/chatter').
    :param str message_type: Type of the ROS message (e.g. 'std_msgs/msg/String')
    :param int count: Count of received messages since the start.
    """

    def __init__(
        self,
        topic: str,
        message_type: str = "",
        latched: bool = False,
        data: dict[str, object] | None = None,
        count: int = 0,
        rate: float = -1,
        bw: float = -1,
        bw_min: float = -1,
        bw_max: float = -1,
        delay: float = -1,
        delay_min: float = -1,
        delay_max: float = -1,
        size: float = -1,
        size_min: float = -1,
        size_max: float = -1,
        subscriber_id: int = 0,
    ) -> None:
        self.topic = topic
        self.message_type = message_type
        self.latched = latched
        self.data: dict[str, object] = {} if data is None else data
        self.count = count
        self.rate = rate
        self.bw = bw
        self.bw_min = bw_min
        self.bw_max = bw_max
        self.delay = delay
        self.delay_min = delay_min
        self.delay_max = delay_max
        self.size = size
        self.size_min = size_min
        self.size_max = size_max
        self.subscriber_id = subscriber_id


class ActionEvent:
    """Event published via websocket for action feedback/result."""

    def __init__(
        self,
        action_name: str,
        action_type: str,
        event_type: str,
        goal_id: str,
        status: str,
        data: object = None,
        timestamp: float = 0,
    ) -> None:
        self.action_name = action_name
        self.action_type = action_type
        self.type = event_type  # "feedback" or "result"
        self.goal_id = goal_id
        self.status = status
        self.data = data
        self.timestamp = timestamp
        self.message = ""


class DaemonVersion:
    """
    Version of the daemon node.
    :param str version: version string.
    :param str date: Date string.
    """

    def __init__(self, version: str, date: str) -> None:
        self.version = version
        self.date = date

    @override
    def __repr__(self) -> str:
        return f"DaemonVersion<version: {self.version}, date: {self.date}>"


class DiagnosticStatus:
    """
    This message holds the status of an individual component of the host.
     :param level: level of operation, one of LevelType
     :param name: a description of the test/component reporting
     :param message: a description of the status
     :param hardware_id: a hardware unique string
     :param values: an array of values associated with the status
    """

    # Possible levels of operations
    class LevelType:
        OK = 0
        WARN = 1
        ERROR = 2
        STALE = 3

    @dataclass
    class KeyValue:
        def __init__(self, key: str, value: str) -> None:
            self.key = key
            self.value = value

    def __init__(self, level: int, name: str, message: str, hardware_id: str, values: list[KeyValue]) -> None:
        self.level = level
        self.name = name
        self.message = message
        self.hardware_id = hardware_id
        self.values = values


@dataclass
class DiagnosticArray:
    """
    This message is used to send diagnostic information about the state of the host.
    :param timestamp:
    :param status: an array of components being reported on.
    """

    def __init__(self, timestamp: float, status: list[DiagnosticStatus]) -> None:
        self.timestamp = timestamp
        self.status = status


class LoggerConfig:
    """
    Logger configuration for one of the ros node logger.
    :param level: level of logging, one of LogLevelType
    :param name: name of the logger
    """

    # Possible levels of logging
    class LogLevelType:
        UNKNOWN = "UNKNOWN"
        DEBUG = "DEBUG"
        INFO = "INFO"
        WARN = "WARN"
        ERROR = "ERROR"
        FATAL = "FATAL"

        @staticmethod
        def fromRos2(level: int) -> str:
            match level:
                case 10:
                    return "DEBUG"
                case 20:
                    return "INFO"
                case 30:
                    return "WARN"
                case 40:
                    return "ERROR"
                case 50:
                    return "FATAL"
                case _:
                    return "UNKNOWN"

        @staticmethod
        def toRos2(level: str) -> int:
            match level.upper():
                case "DEBUG":
                    return 10
                case "INFO":
                    return 20
                case "WARN":
                    return 30
                case "ERROR":
                    return 40
                case "FATAL":
                    return 50
                case _:
                    return 0

    def __init__(self, level: str, name: str) -> None:
        self.level = level
        self.name = name
