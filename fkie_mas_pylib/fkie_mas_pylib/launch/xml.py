# ****************************************************************************
#
# Copyright (c) 2014-2024 Fraunhofer FKIE
# Author: Alexander Tiderko
# License: MIT
#
# ****************************************************************************

# ruff: noqa: FBT001, FBT002, PLR0913
# positional bool arguments and many arguments are part of the public API and are kept on purpose

import os
import re
import traceback
from collections.abc import Iterator, Mapping, Sequence
from pathlib import Path
from xml.dom import minidom

from typing_extensions import override

from fkie_mas_pylib import ros_pkg
from fkie_mas_pylib.defines import SEARCH_IN_EXT
from fkie_mas_pylib.logging.logging import Log

# patterns for $(optenv NAME) and $(env NAME)/suffix
_ENV_PATTERN = re.compile("|".join([r"\$\(optenv (.*?)\)", r"\$\(env (.*?)\)/([^ \"']*)"]))

# patterns for package includes, each pattern has two groups (package name, path suffix)
_PKG_PATTERN = re.compile(
    "|".join(
        [
            r"\$\(find (.*?)\)/([^ \"']*)",
            r"\$\(find-pkg-share (.*?)\)/([^ \"']*)",
            r"pkg://(.*?)/([^ \"']*)",
            r"package://(.*?)/([^ \"']*)",
        ]
    )
)

_PATH_PATTERN = re.compile(
    r"(\$\(dirname\)/)|(\$\(find-pkg-share .*?\)/)|(\$\(find .*?\)/)|(pkg://.*?/)|(package://.*?/)"
)

_INCLUDE_PATTERN = re.compile(
    "|".join(
        [
            r'\s*(\$\(find-pkg-share .*?\)[^\n\t"]*)',
            r'\s*(\$\(find .*?\)[^\n\t"]*)',
            r'\s*(\$\(dirname\)[^\n\t"]*)',
            r'\s*(pkg://.*?/[^\n\t"]*)',
            r'\s*(package://.*?/[^\n\t"]*)',
            r'textfile="(.*?)\n\t"',
            r'binfile="(.*?)\n\t"',
            r'file="(.*?)\n\t"',
        ]
    )
)

_XML_COMMENT_PATTERN = re.compile(r"<!--.*?-->", re.DOTALL)
_YAML_COMMENT_PATTERN = re.compile(r'\s*(#.*?[^\n\t"]*)', re.DOTALL)
_LET_PATTERN = re.compile(r'<let\s+name="([^"]+)"\s+value="([^"]+)"')
_ARG_NAME_PATTERN = re.compile(r"\$\(arg.(?P<name>.*?)\)")


# The os.path functions never raise for invalid names (e.g. a whole file content that is passed
# instead of a path). The pathlib methods can raise OSError (e.g. file name too long).
def _exists(path: str) -> bool:
    return os.path.exists(path)  # noqa: PTH110


def _is_file(path: str) -> bool:
    return os.path.isfile(path)  # noqa: PTH113


def _is_dir(path: str) -> bool:
    return os.path.isdir(path)  # noqa: PTH112


class IncludedFile:
    """
    Representation of an included file found in given string or path of a file.

    :param str path_or_str: path of file or content where to search.
        If it is a path, the content will be read from file.
    :param int line_number: line number of the occurrence. If `unique` is True the line number is zero.
    :param str inc_path: resolved path.
    :param bool exists: True if resolved path exists.
    :param str raw_inc_path: representation of included file without resolved arg and find statements.
    :param int rec_depth: depth of recursion. if `unique` is True the depth is zero
    :param dict(str:str) args: a dictionary with arguments forwarded within include tag for 'inc_path'.
    """

    def __init__(
        self,
        path_or_str: str,
        line_number: int,
        inc_path: str,
        exists: bool,
        raw_inc_path: str,
        rec_depth: int,
        args: dict[str, str],
        size: int = 0,
    ) -> None:
        self.path_or_str = path_or_str
        self.line_number = line_number
        self.inc_path = inc_path
        self.exists = exists
        self.raw_inc_path = raw_inc_path
        self.rec_depth = rec_depth
        self.args = args
        self.size = size
        self.unset_default_args: dict[str, str] = {}

    @override
    def __repr__(self) -> str:
        return (
            f"<IncludedFile  from={self.path_or_str} line_number={self.line_number}"
            f" inc_path={self.inc_path} raw_inc_path={self.raw_inc_path} exists={self.exists}"
            f" size={self.size} rec_depth={self.rec_depth} args={self.args} />"
        )


def _replace_opt_env(content: str) -> str:
    """
    Replaces the optenv and env statements in the content by the values of the environment variables.
    """
    result = content
    for match in _ENV_PATTERN.finditer(content):
        for env_name in match.groups():
            if not env_name:
                continue
            env_value = os.environ.get(env_name, "")
            result = result.replace(f"$(optenv {env_name})", env_value)
            result = result.replace(f"$(env {env_name})", env_value)
    return result


def _find_include_tuple(content: str) -> dict[str, str]:
    """
    Searches in the content string for package include patterns.
    Returns a dictionary with package name and path suffix.
    """
    result: dict[str, str] = {}
    for match in _PKG_PATTERN.finditer(_replace_opt_env(content)):
        groups = match.groups()
        # the groups are pairs of (package name, path suffix)
        for pkg_name, path_suffix in zip(groups[::2], groups[1::2], strict=True):
            if pkg_name:
                result[pkg_name] = path_suffix or ""
    return result


def _first_path(value: str | Sequence[str] | None) -> str:
    """Normalizes a path result that may be a single path or a list of paths to the first path."""
    if not value:
        return ""
    if isinstance(value, str):
        return value
    return value[0]


def _attribute_items(element: minidom.Element) -> list[tuple[str, str]]:
    """Returns the (name, value) pairs of all attributes of the element."""
    return list(element.attributes.items())


def interpret_path(path: str, pwd: str = ".") -> str:
    """
    Tries to determine the path of included file. The statement of $(find 'package') will be resolved.

    :param str path: the sting which contains the included path
    :param str pwd: current working path
    :return: `$(find 'package')` will be resolved. The prefixes `file://`, `package://` or `pkg://` are also resolved.
             Otherwise the parameter itself normalized by :py:func:`os.path.normpath` will be returned.
    :rtype: str
    """
    result = path.strip().replace("$(dirname)", pwd)
    full_path_not_exists = ""
    for pkg_name, path_suffix in _find_include_tuple(path).items():
        path_suffix_stripped = path_suffix.strip(os.sep)
        # try to find the specific path in share
        try:
            share_path = _first_path(ros_pkg.get_share_files_path_from_package(pkg_name, path_suffix_stripped))
            if share_path and _exists(share_path):
                return share_path  # return the full path, not paths[0]
        except Exception:  # noqa: BLE001
            Log.warn(f"search in install/devel space failed: {traceback.format_exc()}")

        pkg_path = ros_pkg.get_path(pkg_name)
        Log.debug(f"{result} got path for '{pkg_name}': {pkg_path}")
        # try to find first using ROS find_resource methods
        path_res = _first_path(ros_pkg.get_ros_resource_from_package(pkg_path, path_suffix_stripped))
        if path_res and _exists(path_res):
            return path_res
        path_suffix = path_suffix.removeprefix("//")  # noqa: PLW2901
        full_path = os.path.normpath(Path(pkg_path) / path_suffix)
        if _exists(full_path):
            return full_path
        pkg_share_path = ros_pkg.get_package_share_directory(pkg_name)
        full_share_path = os.path.normpath(Path(pkg_share_path) / path_suffix)
        if _exists(full_share_path):
            return full_share_path
        full_path_not_exists = full_share_path

    if path.startswith("file://"):
        result = path.removeprefix("file://")
    elif full_path_not_exists:
        return full_path_not_exists
    return os.path.normpath(Path(pwd) / result)


def replace_paths(text: str, pwd: str = ".") -> str:
    """
    Like meth:interpret_path(), but replaces all matches in the text and retain other text.
    """
    result = text
    for match in _PATH_PATTERN.finditer(text):
        for path in match.groups():
            if not path:
                continue
            new_path = interpret_path(path, pwd)
            if _exists(new_path):
                new_path = os.path.realpath(new_path)
            result = result.replace(path.rstrip(os.sep), new_path)
    return result


def get_internal_args(
    content: str,
    path: str = "",
    resolve_args: Mapping[str, str] | None = None,
    only_default: bool = False,
) -> dict[str, str]:
    """
    Load the content with xml parser, search for arg-nodes.
    :return: a dictionary with detected arguments
    :rtype: {str: str}
    """
    resolve: Mapping[str, str] = {} if resolve_args is None else resolve_args
    result: dict[str, str] = {}
    try:
        for node in minidom.parseString(content).getElementsByTagName("launch"):
            for child in node.childNodes:
                if not isinstance(child, minidom.Element):
                    continue
                if child.localName not in {"arg", "let"} or not child.hasAttributes():
                    continue
                arg_name = ""
                arg_value = ""
                add_arg = True
                for attr_name, attr_value in _attribute_items(child):
                    if attr_name == "name":
                        arg_name = attr_value
                    elif attr_name in {"value", "default"}:
                        arg_value = attr_value
                        # do not add this argument to the result list if value is set and 'only_default' is True
                        if only_default and attr_name == "value":
                            add_arg = False
                if arg_name and add_arg:
                    result[arg_name] = replace_arg(arg_value, resolve)
    except Exception:  # noqa: BLE001
        Log.debug(f"error while get_internal_args for {path}: {traceback.format_exc()}")
    return result


def get_internal_lets(content: str, resolve_args: Mapping[str, str] | None = None) -> dict[str, str]:
    resolve: Mapping[str, str] = {} if resolve_args is None else resolve_args
    return {match.group(1): replace_arg(match.group(2), resolve) for match in _LET_PATTERN.finditer(content)}


def get_arg_names(content: str) -> list[str]:
    """
    Searches for $(arg <name>) statements and returns a list with <name>.
    :rtype: [str]
    """
    return [match.group("name") for match in _ARG_NAME_PATTERN.finditer(content)]


def replace_arg(content: str, resolve_args: Mapping[str, str]) -> str:
    result = content
    for name, value in resolve_args.items():
        result = result.replace(f"$(var {name})", value)
    if content != result:
        return replace_arg(result, resolve_args)
    return result


def _get_include_params(content: str, resolve_args: Mapping[str, str]) -> list[tuple[str, dict[str, str]]]:
    """
    Returns a list of (file name, resolved arguments) for all include tags in the content.
    """
    included_files: list[tuple[str, dict[str, str]]] = []
    try:
        for node in minidom.parseString(content).getElementsByTagName("include"):
            if not node.hasAttributes():
                continue
            filename = ""
            for attr_name, attr_value in _attribute_items(node):
                if attr_name == "file":
                    filename = attr_value
            resolved_inc_args: dict[str, str] = {}
            for inc_arg in node.getElementsByTagName("arg"):
                if not inc_arg.hasAttributes():
                    continue
                arg_name = ""
                arg_value = ""
                skip = False
                for attr_name, attr_value in _attribute_items(inc_arg):
                    if attr_name == "name":
                        arg_name = attr_value
                    elif attr_name in {"value", "default"}:
                        arg_value = replace_arg(attr_value, resolve_args)
                    elif attr_name == "if":
                        skip = replace_arg(attr_value, resolve_args) in {"false", "0"}
                    elif attr_name == "unless":
                        skip = replace_arg(attr_value, resolve_args) in {"true", "1"}
                if arg_name and not skip:
                    resolved_inc_args[arg_name] = replace_paths(arg_value)
            if filename:
                included_files.append((filename, resolved_inc_args))
    except Exception as err:  # noqa: BLE001
        Log.debug(f"_get_include_params reports: {err}")
    return included_files


def _keep_newlines(match: re.Match[str]) -> str:
    """Replacement function to remove a match, but keep the line count."""
    return "\n" * match.group().count("\n")


def _read_content(path: str) -> str:
    """Reads the file and replaces comments by the same count of newlines."""
    content = Path(path).read_text(encoding="utf-8")
    content = _XML_COMMENT_PATTERN.sub(_keep_newlines, content)
    # HACK: if we found the include pattern in YAML file....
    return _YAML_COMMENT_PATTERN.sub(_keep_newlines, content)


def _resolve_include_path(
    fname: str,
    group: str,
    content: str,
    pwd: str,
    resolve_args: Mapping[str, str],
    internal_args: Mapping[str, str],
) -> str:
    """Resolves arguments and package statements in the found include path."""
    try:
        fname = replace_arg(fname, resolve_args)  # noqa: PLW2901
        fname = replace_arg(fname, internal_args)  # noqa: PLW2901
        if "$(var " in fname:
            idx = content.find(group)
            if idx > -1:
                internal_lets = get_internal_lets(content[:idx], resolve_args)
                fname = replace_arg(fname, internal_lets)  # noqa: PLW2901
        if "$(var " not in fname:
            # do not try to resolve if not all args are replaced
            fname = interpret_path(fname, pwd)  # noqa: PLW2901
    except Exception as err:  # noqa: BLE001
        Log.warn(f"Interpret file failed: {err}")
        Log.debug(traceback.format_exc())
    return fname


def find_included_files(
    string: str,
    recursive: bool = True,
    unique: bool = False,
    search_in_ext: Sequence[str] | None = None,
    resolve_args: Mapping[str, str] | None = None,
    unique_files: list[str] | None = None,
    rec_depth: int = 0,
    filename: str | None = None,
) -> Iterator[IncludedFile]:
    """
    If the `string` parameter is a valid file the content of this file will be parsed.
    In other case the `string` is parsed to find included files.

    :param str string: Path to an exists file or test with included file.
    :param bool recursive: parse also found included files (Default: True)
    :param bool unique: returns the same files once (Default: False)
    :param search_in_ext: file extensions to search in (Default: SEARCH_IN_EXT)
    :type search_in_ext: [str]
    :param resolve_args: dictionary with arguments to resolve arguments in path names
    :type resolve_args: {str, str}
    :return: Returns an iterator with IncludedFile-class
    :rtype: iterator with IncludedFile
    """
    extensions = SEARCH_IN_EXT if search_in_ext is None else search_in_ext
    resolve: Mapping[str, str] = {} if resolve_args is None else resolve_args

    pwd = "."
    content = string
    content_info = "content"
    # read file content if file exists
    if _exists(string) and not _is_dir(string):
        pwd = os.path.dirname(string)  # noqa: PTH120
        content_info = string
        content = _read_content(string)
    # use dirname if given filename if valid
    if filename is not None:
        # os.path.dirname keeps '://' of URLs intact, Path.parent would collapse it
        pwd = os.path.dirname(filename)  # noqa: PTH120
        if "://" in pwd:
            pwd = re.sub(r"^.*://[^/]*", "", pwd)

    inc_files_forward_params: list[tuple[str, dict[str, str]]] = []
    internal_args: dict[str, str] = {}
    # replace the arguments and detect arguments for include-statements
    if string.endswith(".launch") or string.find(".launch.") > 0:
        # Determine the arguments defined inside the launch file
        internal_args = get_internal_args(content, filename or "", resolve, only_default=True)
        # Determine the parameters that are used for loading
        inc_files_forward_params = _get_include_params(content, resolve)

    my_unique_files = unique_files if unique_files is not None else []
    # search for include pattern in the content without comments
    for match in _INCLUDE_PATTERN.finditer(content):
        for group in match.groups():
            fname = remove_after_space(group) if group else ""
            if not fname:
                continue
            raw_name = fname
            try:
                forward_params: dict[str, str] = {}
                if inc_files_forward_params and inc_files_forward_params[0][0] == fname:
                    forward_params = inc_files_forward_params.pop(0)[1]
                resolve_args_all = {**resolve, **forward_params}
                fname = _resolve_include_path(fname, group, content, pwd, resolve_args_all, internal_args)
                if _is_dir(fname):
                    fname = ""
                exists = _is_file(fname)
                if fname and (not unique or fname not in my_unique_files):
                    my_unique_files.append(fname)
                    # transform found position to line number
                    position = content.count("\n", 0, match.start()) + 1
                    yield IncludedFile(string, position, fname, exists, raw_name, rec_depth, resolve_args_all)
                # for recursive search
                if exists and recursive:
                    for res_item in _find_in_included_file(fname, extensions, resolve_args_all, rec_depth):
                        if not unique or res_item.inc_path not in my_unique_files:
                            my_unique_files.append(res_item.inc_path)
                            yield res_item
            except Exception as err:  # noqa: BLE001
                Log.warn(f"Error while parse {content_info} for include pattern: {err}")


def _find_in_included_file(
    fname: str,
    search_in_ext: Sequence[str],
    resolve_args: Mapping[str, str],
    rec_depth: int,
) -> Iterator[IncludedFile]:
    """Searches recursively in an included file if its extension is in `search_in_ext`."""
    try:
        if Path(fname).suffix in search_in_ext:
            yield from find_included_files(
                fname,
                recursive=True,
                unique=False,
                search_in_ext=search_in_ext,
                resolve_args=resolve_args,
                rec_depth=rec_depth + 1,
                filename=fname,
            )
    except Exception as err:  # noqa: BLE001
        Log.warn(f"Error while recursive search for include pattern in {fname}: {err}")


def remove_after_space(filename: str) -> str:
    """Removes everything after the first space that follows the last dot (file extension)."""
    if not filename:
        return filename
    last_dot = filename.rfind(".")
    if last_dot == -1:
        return filename
    space = filename.find(" ", last_dot)
    return filename if space == -1 else filename[:space]
