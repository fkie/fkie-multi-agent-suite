# ****************************************************************************
#
# Copyright (c) 2014-2024 Fraunhofer FKIE
# Author: Alexander Tiderko
# License: MIT
#
# ****************************************************************************

import json
from numbers import Number
from typing import Any

from fkie_mas_pylib.defines import SEARCH_IN_EXT
from fkie_mas_pylib.interface import SelfEncoder

from .runtime_interface import RosParameter, RosQos


class LaunchReturnStatus:
    """
    The status message included in replies.
    """

    OK = "OK"
    ERROR = "ERROR"
    ALREADY_OPEN = "ALREADY_OPEN"
    MULTIPLE_BINARIES = "MULTIPLE_BINARIES"
    MULTIPLE_LAUNCHES = "MULTIPLE_LAUNCHES"
    PARAMS_REQUIRED = "PARAMS_REQUIRED"
    FILE_NOT_FOUND = "FILE_NOT_FOUND"
    NODE_NOT_FOUND = "NODE_NOT_FOUND"
    PACKAGE_NOT_FOUND = "PACKAGE_NOT_FOUND"
    CONNECTION_ERROR = "CONNECTION_ERROR"

    def __init__(self, code: str, msg: str = "") -> None:
        self.code = code
        self.message = msg

    def __str__(self):
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)


class LaunchArgument:
    def __init__(
        self,
        name: str,
        value: str,
        default_value: Any = None,
        description: str | None = None,
        choices: list[str] | None = None,
    ) -> None:
        self.name = name
        self.value = value
        self.default_value = default_value
        self.description = description
        self.choices = choices

    def __str__(self):
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)


class LaunchLoadReply:
    def __init__(
        self,
        *,
        status: LaunchReturnStatus = None,
        paths: list[str] | None = None,
        args: list[LaunchArgument] | None = None,
        changed_nodes: list[str] | None = None,
    ) -> None:
        # a default instance in the signature would be shared by all replies
        self.status = status if status is not None else LaunchReturnStatus("OK")
        self.paths = paths if paths is not None else []
        self.args = args if args is not None else []
        self.changed_nodes = changed_nodes if changed_nodes is not None else []


class LaunchFile:
    def __init__(self, path: str = "", *, masteruri: str = "", host: str = "") -> None:
        self.path = path
        self.masteruri = masteruri
        self.host = host

    def __str__(self):
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)


class LaunchLoadRequest:
    """
    The request message to list the ROS packages in given path.
    :param str package: ROS package name
    :param str launch: launch file in the package path. If the package contains
                       more then one launch file with same name,
                       you have to specify the sub-path with launch file.
    :param str path: if set, this will be used instead of package/launch
    :param Argument args: arguments to load the launch file. If args are empty but the launch file needs them,
                          the reply status has code PARAMS_REQUIRED and args list will be filled with requested args.
    :param bool force_first_file: if True, use first file if more than one was found in the package.
    :param bool request_args: If True, the launch file will not be loaded, only launch arguments are requested.
    :param str masteruri: starts nodes of this file with specified ROS_MASTER_URI. If host is empty,
                      the nodes are started on the host specified by hostname of the masteruri.
    :param str host: start nodes of this file on specified host.
    :param bool request_loaded_args: only together with request_args. If the file is already loaded, reply
        PARAMS_REQUIRED with the current arguments (taken from the file, values of the loaded configuration)
        instead of ALREADY_OPEN. The loaded configuration is not touched.
    """

    def __init__(
        self,
        *,
        ros_package: str = "",
        launch: str = "",
        path: str = "",
        args: list[LaunchArgument] | None = None,
        force_first_file: bool = False,
        request_args: bool = False,
        masteruri: str = "",
        host: str = "",
        request_loaded_args: bool = False,
    ) -> None:
        self.ros_package = ros_package
        self.launch = launch
        self.path = path
        # create a new list per instance (no shared default)
        self.args = args if args is not None else []
        self.force_first_file = force_first_file
        self.request_args = request_args
        self.masteruri = masteruri
        self.host = host
        self.request_loaded_args = request_loaded_args

    def __str__(self):
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)


class LaunchAssociations:
    """
    Represents the associations specified in Launch file.
    :param str node: node (full name)
    :param [str] nodes: list with associated nodes (full name).
    """

    def __init__(self, node: str, nodes: list[str]) -> None:
        self.node = node
        self.nodes = nodes

    def __str__(self):
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)


class LaunchNodeInfo:
    """
    Represents the launch information for a given node
    :param: unique_name generated unique node name
    :param: node_name the name of the node
    :param: name_configured the name set by launch file
    :param: node_namespace the ROS namespace for this Node
    :param: package_name the package in which the node executable can be found
    :param: executable the name of the executable to find if a package
        is provided or otherwise a path to the executable to run.
    :param: respawn if 'True', relaunch the process that abnormally died.
        Defaults to 'False'.
    :param: respawn_delay a delay time to relaunch the died process if respawn is 'True'.
    :param: args list of extra arguments for the node
    :param: remap_args ordered list of 'to' and 'from' string pairs to be
        passed to the node as ROS remapping rules
    :param: parameters list of tuples of names of yaml files with parameter rules,
        or dictionaries of parameters.
    :param: env dictionary of environment variables to be used, starting from
        a clean environment. If 'None', the current environment is used.
    :param: additional_env dictionary of environment variables to be added.
        If 'env' was None, they are added to the current environment.
        If not, 'env' is updated with additional_env.
    :param: launch_prefix a set of commands/arguments to proceed the cmd, used for
        things like gdb/valgrind and defaults to the LaunchConfiguration
        called 'launch-prefix'
    :param: output configuration for process output logging. Defaults to 'log'
        i.e. log both stdout and stderr to launch main log file and stderr to
        the screen.
        Overridden externally by the OVERRIDE_LAUNCH_PROCESS_OUTPUT envvar value.
        See `launch.logging.get_output_loggers()` documentation for further
        reference on all available options.
    :param: output_format for logging each output line, supporting `str.format()`
        substitutions with the following keys in scope: `line` to reference the raw
        output line and `this` to reference this action instance.
    :param: cmd a list where the first item is the executable and the rest
        are arguments to the executable, each item may be a string or a
        list of strings and Substitutions to be resolved at runtime
    :param: cwd the directory in which to run the executable
    :param: sigterm_timeout time until shutdown should escalate to SIGTERM,
        as a string, defaults to the LaunchConfiguration called
        'sigterm_timeout'
    :param: sigkill_timeout time until escalating to SIGKILL after SIGTERM,
        as a string, defaults to the LaunchConfiguration called
        'sigkill_timeout'
    :param: on_exit list of actions to execute upon process exit.
    :param: composable_container the name of the node where this node should be loaded.

    """

    #    : param: exec_name the label used to represent the process.
    #    Defaults to the basename of node executable.

    def __init__(
        self,
        unique_name: str,
        *,
        node_name: str | None = None,
        name_configured: str | None = None,
        node_namespace: str | None = None,
        package_name: str | None = None,
        executable: str | None = None,
        timer_period: float = 0,
        respawn: bool = False,
        respawn_delay: Number = 0,
        args: str | None = None,
        remap_args: list[tuple[str, str]] | None = None,
        parameters: list[RosParameter] | None = None,
        additional_env: dict[str, str] | None = None,
        remove_environment: list[str] | None = None,
        launch_prefix: str | None = None,
        output: str | None = None,
        output_format: str | None = None,
        cmd: str | None = None,
        cwd: str | None = None,
        sigterm_timeout: str | None = None,
        sigkill_timeout: str | None = None,
        on_exit: list[Any] | None = None,
        required: bool = False,
        file_name: str | None = None,
        file_name_realpath: str | None = None,
        file_range: dict[str, Number] | None = None,
        launch_context_arg: list[LaunchArgument] | None = None,
        launch_name: str | None = None,
        composable_container: str | None = None,
    ) -> None:
        self.node_name = node_name
        self.name_configured = name_configured
        self.node_namespace = node_namespace
        self.package_name = package_name
        self.executable = executable
        self.timer_period = timer_period
        self.unique_name = unique_name
        self.respawn = respawn
        self.respawn_delay = respawn_delay
        self.args = args
        self.remap_args = remap_args
        self.parameters = parameters
        self.additional_env = additional_env
        self.remove_environment = remove_environment
        self.launch_prefix = launch_prefix
        self.output = output
        self.output_format = output_format
        self.cmd = cmd
        self.cwd = cwd
        self.sigterm_timeout = sigterm_timeout
        self.sigkill_timeout = sigkill_timeout
        self.on_exit = on_exit
        self.required = required
        self.file_name = file_name
        self.file_name_realpath = file_name_realpath
        self.file_range = (
            file_range
            if file_range is not None
            else {
                "startLineNumber": 0,
                "endLineNumber": 0,
                "startColumn": 0,
                "endColumn": 0,
            }
        )
        self.launch_context_arg = launch_context_arg
        self.launch_name = launch_name
        self.composable_container = composable_container


class LaunchContent:
    """
    Report the nodes of a launch file.
    :param str path: full path of the launch file with contains the reported nodes.
    :param Argument args: arguments used to load the launch file.
    :param str masteruri: starts nodes of this file with specified ROS_MASTER_URI. If host is empty,
                          the nodes are started on the host specified by hostname of the masteruri.
    :param str host: if not empty, the nodes of this launch file are launched on specified host.
    :param [str] nodes: list of node names.
    """

    def __init__(
        self,
        path: str,
        *,
        args: list[LaunchArgument] | None = None,
        masteruri: str = "",
        host: str = "",
        nodes: list[str] | None = None,
        parameters: list[RosParameter] | None = None,
        associations: list[LaunchAssociations] | None = None,
    ) -> None:
        self.path = path
        self.args = args or []
        self.masteruri = masteruri
        self.host = host
        self.nodes = nodes or []
        self.parameters = parameters or []
        self.associations = associations or []
        self.warnings: list[str] = []
        self.env: dict[str, str] = None

    def __str__(self):
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)


class RosRun:
    """
    Run ros node
    """

    def __init__(
        self,
        package: str,
        binary: str,
        *,
        name: str = "",
        ns: str = "",
        args: list[str] | None = None,
        ros_args: list[str] | None = None,
        prefix: str = "",
    ) -> None:
        self.package = package
        self.binary = binary
        self.name = name
        self.ns = ns
        self.args = args
        self.ros_args = ros_args
        self.prefix = prefix

    def __str__(self):
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)


class RosRunReply:
    """
    Reply to run ros node
    """

    def __init__(self, package: str, binary: str, *, result: bool = False, message: str = "") -> None:
        self.package = package
        self.binary = binary
        self.result = result
        self.message = message


class LaunchNode:
    """
    Starts a ROS node by full name.
    :param str name: full name of the ros node exists in the launch file.
    :param str opt_binary: the full path of the binary.
        Used in case of multiple binaries in the same package.
    :param str opt_launch: full name of the launch file to use.
        Used in case the node with same name exists in more than one loaded launch file.
    :param str loglevel: log level
    :param str cmd_prefix: custom command prefix. It will be prepended before launch prefix.
    """

    def __init__(
        self,
        name: str,
        *,
        opt_binary: str = "",
        opt_launch: str = "",
        loglevel: str = "",
        logformat: str = "",
        masteruri: str = "",
        reload_global_param: bool = False,
        cmd_prefix: str = "",
        ignore_timer: bool = False,
    ) -> None:
        self.name = name
        self.opt_binary = opt_binary
        self.opt_launch = opt_launch
        self.loglevel = loglevel
        self.logformat = logformat
        self.masteruri = masteruri
        self.reload_global_param = reload_global_param
        self.cmd_prefix = cmd_prefix
        self.ignore_timer = ignore_timer

    def __str__(self):
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)


class LaunchNodeReply:
    """
    The response message with load status
    :param str name: name of the node.
    :param str status: the status of the start process. One of the codes of LaunchReturnStatus. Default: 'OK'
    :param [str] path: a list of paths with binaries for a node, only if MULTIPLE_BINARIES is returned.
    :param [str] launch: a list with names launch files, only if MULTIPLE_LAUNCHES is returned.
    """

    def __init__(
        self,
        name: str,
        *,
        status: str = "OK",
        paths: list[str] | None = None,
        launch_files: list[str] | None = None,
    ) -> None:
        self.name = name
        self.status = LaunchReturnStatus(status)
        self.paths = paths if paths is not None else []
        self.launch_files = launch_files if launch_files is not None else []

    def __str__(self):
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)


class LaunchInterpretPathRequest:
    """
    Request to parse the text for included paths.
    :param str text: line in the launch config.
    :param [LaunchArgument] launch: a list of the arguments used load the launch file.
    """

    def __init__(self, text: str, *, args: list[LaunchArgument] | None = None) -> None:
        self.text = text
        self.args = args if args is not None else []

    def __str__(self):
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)


class LaunchInterpretPathReply:
    """
    Response for a request to parse the text for included paths.
    :param str text: line in the launch config.
    :param str status: the status of the parsing. One of the codes of LaunchReturnStatus. Default: 'OK'
    :param str path: the path of the configuration file containing the text.
    :param bool exists: True if detected include path exists.
    :param [LaunchArgument] launch: a list of the arguments used load the launch file.
    """

    def __init__(
        self,
        text: str,
        *,
        status: str = "OK",
        path: str = "",
        exists: bool = False,
        args: list[LaunchArgument] | None = None,
    ) -> None:
        self.text = text
        self.status = LaunchReturnStatus(status)
        self.path = path
        self.args = args if args is not None else []
        self.exists = exists

    def __str__(self):
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)


class LaunchIncludedFilesRequest:
    def __init__(
        self,
        path: str,
        *,
        recursive: bool = True,
        unique: bool = False,
        pattern: list[str] | None = None,
        search_in_ext: list[str] | None = None,
        args: list[LaunchArgument] | None = None,
    ) -> None:
        """
        Request to parse the given file for included files.
        :param str path: file to parse.
        :param bool recursive: True to read recursive. Default: True.
        :param bool unique: True to ignore files included multiple times. Default: False.
        :param [str] pattern: pattern to change include detection.
        :param [str] search_in_ext: search only for files with given extensions.
            Default: SEARCH_IN_EXT, e.g. ['.launch', '.yaml', '.conf', '.cfg',
            '.iface', '.nmprofile', '.sync', '.test', '.xml', '.xacro']
        :param [LaunchArgument] args: use include launch arguments.
        """
        self.path = path
        self.recursive = recursive
        self.unique = unique
        self.pattern = pattern if pattern is not None else []
        # copy the global list so later modifications do not affect SEARCH_IN_EXT
        self.search_in_ext = list(search_in_ext if search_in_ext is not None else SEARCH_IN_EXT)
        self.args = args if args is not None else []

    def __str__(self):
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)


class LaunchIncludedFile:
    def __init__(
        self,
        path: str,
        line_number: int,
        inc_path: str,
        inc_realpath: str,
        exists: bool,
        raw_inc_path: str,
        rec_depth: int,
        args: list[LaunchArgument],
        default_inc_args: list[LaunchArgument],
        size: int = 0,
        conditional_excluded: bool = False,
    ):
        """
        Representation of an included file found in given string or path of a file.

        :param str path: current reading file.
        :param int line_number: line number of the occurrence. If `unique` is True the line number is zero.
        :param str inc_path: resolved path.
        :param bool exists: True if resolved path exists.
        :param str raw_inc_path: representation of included file without resolved arg and find statements.
        :param int rec_depth: depth of recursion. if `unique` is True the depth is zero
        :param [LaunchArgument] args: a list with arguments forwarded within include tag for 'inc_path'.
        :param [LaunchArgument] default_inc_args: a list with default arguments defined in 'inc_path'.
        :param int size: size of the file in bytes.
        :param bool conditional_excluded: if True the included file is not loaded be current configuration.
        """
        self.path = path
        self.line_number = line_number
        self.inc_path = inc_path
        self.inc_realpath = inc_realpath
        self.exists = exists
        self.raw_inc_path = raw_inc_path
        self.rec_depth = rec_depth
        self.args = args
        self.default_inc_args = default_inc_args
        self.size = size
        self.conditional_excluded = conditional_excluded

    def __str__(self):
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)


class LaunchMessageStruct:
    def __init__(
        self,
        msg_type: str,
        *,
        data: dict | None = None,
        valid: bool = False,
        message: str = "",
    ) -> None:
        """
        Represent the structure of a ROS message.
        :param str msg_type: Type of the message.
        :param dict data: structure of the ROS message as dictionary.
            Each field is at least described by {type: 'msg_type', name: 'slot',
            def: 'subresult or []', default_value: '[]', is_array: 'true or false'}.
        :param bool valid: True if the data for the message type was loaded successfully.
        :param string message: Error message if valid is False.
        """
        self.msg_type = msg_type
        self.data = data if data is not None else {}
        self.valid = valid
        self.message = message


class LaunchPublishMessage:
    def __init__(
        self,
        topic_name: str,
        msg_type: str,
        *,
        data: dict | None = None,
        rate: float = 0.0,
        once: bool = False,
        latched: bool = False,
        verbose: bool = False,
        use_rostime: bool = False,
        substitute_keywords: bool = True,
        qos: RosQos = None,
    ) -> None:
        """
        Publisher configuration.
        :param str topic_name: the ROS topic name.
        :param str msg_type: Type of the message.
        :param dict data: structure of the ROS message as dictionary.
        :param float rate: publishing rate (hz), only if once and latched is False.
        :param bool once: publish one message and exit.
        :param bool latched: enable latching.
        :param bool verbose: print verbose output.
        :param bool use_rostime: use rostime for time stamps, else walltime is used.
        :param bool substitute_keywords: When publishing with a rate, performs keyword
            ('now' or 'auto') substitution for each message.
        :param RosQos qos: Quality of service subscription options (Only ROS2).
        """
        self.topic_name = topic_name
        self.msg_type = msg_type
        self.data = data if data is not None else {}
        self.rate = rate
        self.once = once
        self.latched = latched
        self.verbose = verbose
        self.use_rostime = use_rostime
        self.substitute_keywords = substitute_keywords
        # create a new QoS object per instance (no shared default)
        self.qos = qos if qos is not None else RosQos()

    def __str__(self):
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)


class LaunchCallService:
    def __init__(self, service_name: str, srv_type: str, *, data: dict | None = None) -> None:
        """
        Service call configuration.
        :param str service_name: the ROS service name.
        :param str srv_type: Type of the request message.
        :param dict data: structure of the ROS request message as dictionary.
        """
        self.service_name = service_name
        self.srv_type = srv_type
        self.data = data if data is not None else {}

    def __str__(self):
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)
