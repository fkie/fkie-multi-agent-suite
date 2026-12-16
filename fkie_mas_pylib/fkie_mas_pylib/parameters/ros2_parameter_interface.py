import builtins
from collections.abc import Sequence
from typing import Protocol, cast

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import DescribeParameters, GetParameters, ListParameters, SetParameters
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from ros2node.api import get_node_names
from ros2service.api import get_service_names

from fkie_mas_pylib.interface.runtime_interface import ParamValue, RosParameter, RosParameterRange
from fkie_mas_pylib.logging.logging import Log
from fkie_mas_pylib.service.future import WaitFuture, create_service_future, wait_until_futures_done


class NodeNameLike(Protocol):
    """Subset of ros2node.api.NodeName."""

    @property
    def full_name(self) -> str: ...


class ParameterValueLike(Protocol):
    """Subset of rcl_interfaces.msg.ParameterValue (read access)."""

    @property
    def type(self) -> int: ...
    @property
    def bool_value(self) -> bool: ...
    @property
    def integer_value(self) -> int: ...
    @property
    def double_value(self) -> float: ...
    @property
    def string_value(self) -> str: ...
    @property
    def byte_array_value(self) -> Sequence[bytes]: ...
    @property
    def bool_array_value(self) -> Sequence[bool]: ...
    @property
    def integer_array_value(self) -> Sequence[int]: ...
    @property
    def double_array_value(self) -> Sequence[float]: ...
    @property
    def string_array_value(self) -> Sequence[str]: ...


class ListResultLike(Protocol):
    @property
    def names(self) -> Sequence[str]: ...


class ListResponseLike(Protocol):
    """Subset of ListParameters.Response."""

    @property
    def result(self) -> ListResultLike: ...


class GetResponseLike(Protocol):
    """Subset of GetParameters.Response."""

    @property
    def values(self) -> Sequence[ParameterValueLike]: ...


class RangeLike(Protocol):
    """Subset of FloatingPointRange and IntegerRange."""

    @property
    def from_value(self) -> float: ...
    @property
    def to_value(self) -> float: ...
    @property
    def step(self) -> float: ...


class DescriptorLike(Protocol):
    """Subset of rcl_interfaces.msg.ParameterDescriptor."""

    @property
    def name(self) -> str: ...
    @property
    def read_only(self) -> bool: ...
    @property
    def description(self) -> str: ...
    @property
    def additional_constraints(self) -> str: ...
    @property
    def floating_point_range(self) -> Sequence[RangeLike]: ...
    @property
    def integer_range(self) -> Sequence[RangeLike]: ...


class DescribeResponseLike(Protocol):
    """Subset of DescribeParameters.Response."""

    @property
    def descriptors(self) -> Sequence[DescriptorLike]: ...


class SetResultLike(Protocol):
    """Subset of rcl_interfaces.msg.SetParametersResult."""

    @property
    def successful(self) -> bool: ...
    @property
    def reason(self) -> str: ...


class SetResponseLike(Protocol):
    """Subset of SetParameters.Response."""

    @property
    def results(self) -> Sequence[SetResultLike]: ...


# mapping of ROS 2 parameter types to the type names used by RosParameter
_TYPE_NAMES: dict[int, str] = {
    ParameterType.PARAMETER_BOOL: "bool",
    ParameterType.PARAMETER_INTEGER: "int",
    ParameterType.PARAMETER_DOUBLE: "float",
    ParameterType.PARAMETER_STRING: "str",
    ParameterType.PARAMETER_BYTE_ARRAY: "byte[]",
    ParameterType.PARAMETER_BOOL_ARRAY: "bool[]",
    ParameterType.PARAMETER_INTEGER_ARRAY: "int[]",
    ParameterType.PARAMETER_DOUBLE_ARRAY: "float[]",
    ParameterType.PARAMETER_STRING_ARRAY: "str[]",
}


class ParameterError(Exception):
    """Raised if a parameter operation fails."""


class ParameterInterface:
    """ROS2 Parameter interface"""

    # NOTE: the methods list/set shadow the builtins in the class scope,
    # therefore builtins.list is used in all signatures of this class.

    def __init__(self, global_node: Node) -> None:
        self.include_hidden_nodes = True  # Consider hidden nodes as well
        self.param_prefixes: builtins.list[str] = []  # Only list parameters with the provided prefixes
        self.global_node = global_node
        self._callback_group = ReentrantCallbackGroup()

    def list(  # noqa: A003
        self, nodes: builtins.list[str] | None = None
    ) -> tuple[builtins.list[RosParameter], builtins.list[str]]:
        param_list: list[RosParameter] = []
        errors: list[str] = []
        prefix = self.__class__.__name__

        # get nodes and services
        node_names = cast(
            "Sequence[NodeNameLike]",
            get_node_names(node=self.global_node, include_hidden_nodes=self.include_hidden_nodes),
        )
        service_names = get_service_names(node=self.global_node, include_hidden_services=self.include_hidden_nodes)

        wait_futures: list[WaitFuture] = []

        # create clients for nodes which have the service
        for node_info in node_names:
            full_name = node_info.full_name
            if nodes is not None and full_name not in nodes:
                continue
            service_name = f"{full_name}/list_parameters"
            if service_name in service_names:
                Log.debug(f"{prefix}:  list_parameters '{service_name}'")
                ready = create_service_future(
                    self.global_node,
                    wait_futures=wait_futures,
                    type="list_parameters",
                    node_id=full_name,
                    node_name=full_name,
                    service_name=service_name,
                    srv_type=ListParameters,
                    request=ListParameters.Request(),
                    callback_group=self._callback_group,
                )
                if not ready:
                    Log.debug(f"{prefix}:    service '{service_name}' is not ready, skip")
                    errors.append(f"service '{service_name}' is not ready, skip")

        # wait until all clients have been called
        wait_until_futures_done(wait_futures)

        # read list parameter responses
        node_parameters: dict[str, list[str]] = {}
        for wait_future in wait_futures:
            if wait_future.finished:
                try:
                    response = cast("ListResponseLike | None", wait_future.future.result())
                    if response:
                        node_parameters[wait_future.node_name] = sorted(response.result.names)
                except Exception as exception:  # noqa: BLE001
                    msg = f"failed to list parameter calling '{wait_future.service_name}': '{exception}'"
                    Log.warn(f"{prefix}:-> {msg}")
                    errors.append(msg)
            else:
                msg = f"Timeout while calling '{wait_future.service_name}'"
                Log.warn(f"{prefix}:-> {msg}")
                errors.append(msg)
            wait_future.client.destroy()

        # get parameter values
        wait_futures = []
        for node_name, parameters in node_parameters.items():
            service_name = f"{node_name}/get_parameters"
            Log.debug(f"{prefix}:  get parameters '{service_name}'")
            get_request = GetParameters.Request()
            get_request.names = parameters
            ready = create_service_future(
                self.global_node,
                wait_futures=wait_futures,
                type="get_parameters",
                node_id=node_name,
                node_name=node_name,
                service_name=service_name,
                srv_type=GetParameters,
                request=get_request,
                callback_group=self._callback_group,
            )
            if not ready:
                Log.debug(f"{prefix}:    service '{service_name}' is not ready, skip")
                errors.append(f"service '{service_name}' is not ready, skip")

        # wait until all clients have been called
        wait_until_futures_done(wait_futures)

        # read get parameter responses
        for wait_future in wait_futures:
            if wait_future.finished:
                try:
                    response = cast("GetResponseLike | None", wait_future.future.result())
                    if response:
                        for index, parameter_value in enumerate(response.values):
                            param_name = node_parameters[wait_future.node_name][index]
                            param_list.append(
                                self._to_ros_parameter(wait_future.node_name, param_name, parameter_value)
                            )
                except Exception as exception:  # noqa: BLE001
                    msg = f"failed to get parameter calling '{wait_future.service_name}': '{exception}'"
                    Log.warn(f"{prefix}:-> {msg}")
                    errors.append(msg)
            else:
                msg = f"Timeout while calling '{wait_future.service_name}'"
                Log.warn(f"{prefix}:-> {msg}")
                errors.append(msg)
            wait_future.client.destroy()

        # get parameter descriptions
        wait_futures = []
        for node_name, parameters in node_parameters.items():
            service_name = f"{node_name}/describe_parameters"
            Log.debug(f"{prefix}:  describe parameters '{service_name}'")
            describe_request = DescribeParameters.Request()
            describe_request.names = parameters
            ready = create_service_future(
                self.global_node,
                wait_futures=wait_futures,
                type="describe_parameters",
                node_id=node_name,
                node_name=node_name,
                service_name=service_name,
                srv_type=DescribeParameters,
                request=describe_request,
                callback_group=self._callback_group,
            )
            if not ready:
                Log.debug(f"{prefix}:    service '{service_name}' is not ready, skip")
                errors.append(f"service '{service_name}' is not ready, skip")

        # wait until all clients have been called
        wait_until_futures_done(wait_futures)

        # lookup by (node, parameter name), a global list index is wrong with more than one node
        params_by_key = {(param.node, param.name): param for param in param_list}

        # read describe parameter responses
        for wait_future in wait_futures:
            if wait_future.finished:
                try:
                    response = cast("DescribeResponseLike | None", wait_future.future.result())
                    if response:
                        for descriptor in response.descriptors:
                            parameter = params_by_key.get((wait_future.node_name, descriptor.name))
                            if parameter is None:
                                # should not happen
                                Log.warn(
                                    f"{prefix}:-> no parameter found for descriptor "
                                    + f"'{descriptor.name}' of node '{wait_future.node_name}'"
                                )
                                continue
                            parameter.readonly = descriptor.read_only
                            parameter.description = descriptor.description
                            parameter.additional_constraints = descriptor.additional_constraints
                            for fpr in descriptor.floating_point_range:
                                parameter.floating_point_range.append(
                                    RosParameterRange(fpr.from_value, fpr.to_value, fpr.step)
                                )
                            for ir in descriptor.integer_range:
                                parameter.integer_range.append(RosParameterRange(ir.from_value, ir.to_value, ir.step))
                except Exception as exception:  # noqa: BLE001
                    msg = f"failed to describe parameter calling '{wait_future.service_name}': '{exception}'"
                    Log.warn(f"{prefix}:-> {msg}")
                    errors.append(msg)
            else:
                msg = f"Timeout while calling '{wait_future.service_name}'"
                Log.warn(f"{prefix}:-> {msg}")
                errors.append(msg)
            wait_future.client.destroy()

        return param_list, errors

    def get(self, _parameter: RosParameter) -> RosParameter | None:
        node_name = self._get_node_name(_parameter)
        if node_name is None:
            return None

        parameter_name = _parameter.name.replace(f"{node_name}/", "")
        response = self.call_get_parameters(node=self.global_node, node_name=node_name, parameters=[parameter_name])

        if response is None or len(response.values) == 0:
            return None

        return self._to_ros_parameter(node_name, parameter_name, response.values[0])

    def set(self, _parameter: RosParameter) -> bool:  # noqa: A003
        node_name = self._get_node_name(_parameter)
        if node_name is None:
            return False

        parameter = Parameter()
        parameter.name = _parameter.name.replace(f"{node_name}/", "")
        parameter.value = self._get_parameter_value(_parameter)

        response = self.call_set_parameters(node=self.global_node, node_name=node_name, parameters=[parameter])

        if response is None or len(response.results) == 0:
            return False

        result = response.results[0]
        if result.successful:
            return True

        msg = f"Setting parameter failed: {parameter}; reason: {result.reason}"
        raise ParameterError(msg)

    def delete(self, parameter_name: str, node: str = "") -> bool:
        node_name = node or self._get_node_name(parameter_name)
        if node_name is None:
            msg = f"Deleting parameter failed: {parameter_name}; node name not found"
            raise ParameterError(msg)

        parameter = Parameter()
        parameter.name = parameter_name.replace(f"{node_name}/", "")
        value = ParameterValue()
        value.type = ParameterType.PARAMETER_NOT_SET
        parameter.value = value

        response = self.call_set_parameters(node=self.global_node, node_name=node_name, parameters=[parameter])

        if response is None or len(response.results) == 0:
            msg = f"Deleting parameter failed: {parameter}; empty result"
            raise ParameterError(msg)

        result = response.results[0]
        if result.successful:
            return True

        msg = f"Deleting parameter failed: {parameter}; reason: {result.reason}"
        raise ParameterError(msg)

    @staticmethod
    def _get_value(parameter_value: ParameterValueLike) -> ParamValue | None:
        """Get the value from a ParameterValue, None if not set or unknown."""
        match parameter_value.type:
            case ParameterType.PARAMETER_BOOL:
                return parameter_value.bool_value
            case ParameterType.PARAMETER_INTEGER:
                return parameter_value.integer_value
            case ParameterType.PARAMETER_DOUBLE:
                return parameter_value.double_value
            case ParameterType.PARAMETER_STRING:
                return parameter_value.string_value
            case ParameterType.PARAMETER_BYTE_ARRAY:
                return list(parameter_value.byte_array_value)
            case ParameterType.PARAMETER_BOOL_ARRAY:
                return list(parameter_value.bool_array_value)
            case ParameterType.PARAMETER_INTEGER_ARRAY:
                return list(parameter_value.integer_array_value)
            case ParameterType.PARAMETER_DOUBLE_ARRAY:
                return list(parameter_value.double_array_value)
            case ParameterType.PARAMETER_STRING_ARRAY:
                return list(parameter_value.string_array_value)
            case _:
                # PARAMETER_NOT_SET or unknown type
                return None

    @staticmethod
    def _get_type(parameter_value: ParameterValueLike) -> str | None:
        """Get the type name from a ParameterValue, None if not set or unknown."""
        return _TYPE_NAMES.get(parameter_value.type)

    @staticmethod
    def _to_ros_parameter(node_name: str, name: str, parameter_value: ParameterValueLike) -> RosParameter:
        """Create a RosParameter from a ParameterValue (single place for the None cast)."""
        # RosParameter does not declare None, but unset parameters have always been passed as None
        value = cast("ParamValue", ParameterInterface._get_value(parameter_value))  # noqa: SLF001
        return RosParameter(node_name, name, value, ParameterInterface._get_type(parameter_value))  # noqa: SLF001

    @staticmethod
    def _get_parameter_value(parameter: RosParameter) -> ParameterValue:
        value = ParameterValue()
        typed_value = parameter.typed_value()

        match parameter.get_type():
            case "bool":
                value.type = ParameterType.PARAMETER_BOOL
                value.bool_value = typed_value
            case "int":
                value.type = ParameterType.PARAMETER_INTEGER
                value.integer_value = typed_value
            case "float":
                value.type = ParameterType.PARAMETER_DOUBLE
                value.double_value = typed_value
            case "bool[]":
                value.type = ParameterType.PARAMETER_BOOL_ARRAY
                value.bool_array_value = typed_value
            case "int[]":
                value.type = ParameterType.PARAMETER_INTEGER_ARRAY
                value.integer_array_value = typed_value
            case "float[]":
                value.type = ParameterType.PARAMETER_DOUBLE_ARRAY
                value.double_array_value = typed_value
            case "str[]":
                value.type = ParameterType.PARAMETER_STRING_ARRAY
                value.string_array_value = typed_value
            case _:
                # str and all unsupported types (e.g. byte[]) are handled as string
                value.type = ParameterType.PARAMETER_STRING
                value.string_value = typed_value
        return value

    @staticmethod
    def _get_node_name(parameter_name: str | RosParameter) -> str | None:
        if isinstance(parameter_name, RosParameter):
            if parameter_name.node:
                return parameter_name.node
            name = parameter_name.name
        else:
            name = parameter_name

        # NOTE: qos_overrides parameters are not handled yet
        node_name, _, _ = name.rpartition("/")
        return node_name or None

    def call_set_parameters(
        self, *, node: Node, node_name: str, parameters: builtins.list[Parameter]
    ) -> SetResponseLike | None:
        wait_futures: list[WaitFuture] = []
        service_name = f"{node_name}/set_parameters"
        Log.debug(f"{self.__class__.__name__}:  set_parameters '{service_name}'")
        request = SetParameters.Request()
        request.parameters = parameters
        ready = create_service_future(
            node,
            wait_futures=wait_futures,
            type="set_parameters",
            node_id=node_name,
            node_name=node_name,
            service_name=service_name,
            srv_type=SetParameters,
            request=request,
            callback_group=self._callback_group,
        )
        if not ready:
            Log.debug(f"{self.__class__.__name__}:    service '{service_name}' is not ready, skip")

        # wait until all clients have been called
        wait_until_futures_done(wait_futures)

        # read responses and always destroy the clients
        result: SetResponseLike | None = None
        for wait_future in wait_futures:
            if wait_future.finished and result is None:
                response = cast("SetResponseLike | None", wait_future.future.result())
                if response:
                    result = response
            wait_future.client.destroy()
        return result

    def call_get_parameters(
        self, *, node: Node, node_name: str, parameters: builtins.list[str]
    ) -> GetResponseLike | None:
        wait_futures: list[WaitFuture] = []
        service_name = f"{node_name}/get_parameters"
        Log.debug(f"{self.__class__.__name__}:  get_parameters '{service_name}'")
        request = GetParameters.Request()
        request.names = parameters
        ready = create_service_future(
            node,
            wait_futures=wait_futures,
            type="get_parameter",
            node_id=node_name,
            node_name=node_name,
            service_name=service_name,
            srv_type=GetParameters,
            request=request,
            callback_group=self._callback_group,
        )
        if not ready:
            Log.debug(f"{self.__class__.__name__}:    service '{service_name}' is not ready, skip")

        # wait until all clients have been called
        wait_until_futures_done(wait_futures)

        # read responses and always destroy the clients
        result: GetResponseLike | None = None
        for wait_future in wait_futures:
            if wait_future.finished and result is None:
                response = cast("GetResponseLike | None", wait_future.future.result())
                if response:
                    result = response
            wait_future.client.destroy()
        return result
