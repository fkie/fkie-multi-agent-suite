# ****************************************************************************
#
# Copyright (c) 2014-2024 Fraunhofer FKIE
# Author: Alexander Tiderko
# License: MIT
#
# ****************************************************************************

import contextlib
import os
import platform
import re
import socket
import sys
import threading
from urllib.parse import urlparse

# cache for performance reasons
_local_addrs: list[str] | None = None

ROS_IP = "ROS_IP"
ROS_IPV6 = "ROS_IPV6"
ROS_HOSTNAME = "ROS_HOSTNAME"
IP4_PATTERN = re.compile(r"^\d{1,3}\.\d{1,3}\.\d{1,3}\.\d{1,3}")

# cache to store the results of tests for local hosts, see is_local().
# The value is a thread while the host is still being resolved.
HOSTS_CACHE: dict[str, bool | threading.Thread] = {}

_LOCK = threading.RLock()


def get_hostname(url: str | None) -> str | None:
    """
    Extracts the hostname from given url.

    :param str url: the url to parse
    :return: the hostname or `None`, if the url is `None` or `invalid`
    :rtype: str
    :ref: http://docs.python.org/library/urlparse.html
    """
    if url is None:
        return None
    if not url:
        return url
    hostname = urlparse(url).hostname
    if hostname is None:
        # "host:port" without scheme
        if url.count(":") == 1:
            return url.partition(":")[0]
        return url
    return hostname


def subdomain(hostname: str | None) -> str | None:
    """
    :return: the name with first subdomain
    """
    if hostname is None:
        return None
    if IP4_PATTERN.match(hostname):
        return hostname
    return hostname.split(".")[0]


def ros_host_suffix(hostname: str = "") -> str:
    """
    Creates a suffix from hostname. If hostname is empty use the result of :meth:get_host_name().
    """
    addr = subdomain(hostname or get_host_name())
    if addr is None:
        return ""
    return addr.replace(".", "_").replace("-", "_")


def get_ros_hostname(url: str, host: str | None = None) -> str:
    """
    Returns the host name used in a url, if it is a name. If it is an IP an
    empty string will be returned.

    :return: host or '' if url is an IP or invalid
    :rtype:  str
    """
    hostname = get_hostname(url)
    if hostname is None or "localhost" in (hostname, host):
        return ""
    if "." in hostname or ":" in hostname:
        return ""
    local_hostname = "localhost"
    # ROS resolves the 'localhost' to local hostname
    with contextlib.suppress(OSError):
        local_hostname = socket.gethostname()
    if local_hostname in (hostname, host):
        return ""
    return hostname


def is_local(hostname: str, wait: bool = True) -> bool:  # noqa: FBT001, FBT002
    """
    Test whether the given host name is the name of the local host or not.

    :param str hostname: the name or IP of the host
    :param bool wait: if False, unknown host names are resolved in a thread and False is returned until done
    :return: `True` if the hostname is local or None
    :rtype: bool
    :raise Exception: on errors while resolving host
    """
    if not hostname:
        return True
    with _LOCK:
        cached = HOSTS_CACHE.get(hostname)
    if isinstance(cached, threading.Thread):
        # still resolving
        return False
    if cached is not None:
        return cached
    try:
        socket.inet_aton(hostname)
    except OSError:
        # the hostname must be resolved => do it in a thread if not waiting
        if wait:
            return _is_local(hostname)
        thread = threading.Thread(target=_is_local, args=(hostname,), daemon=True)
        with _LOCK:
            HOSTS_CACHE[hostname] = thread
        thread.start()
        return False
    local_addresses = ["localhost", *get_local_addresses()]
    # check 127/8 and local addresses
    result = hostname.startswith("127.") or hostname == "::1" or hostname in local_addresses
    with _LOCK:
        HOSTS_CACHE[hostname] = result
    return result


def _is_local(hostname: str) -> bool:
    """
    Test the hostname whether it is local or not. Uses socket.getaddrinfo().
    """
    try:
        # If Python has ipv6 disabled but the address can be resolved somehow to an ipv6 address,
        # then host[4][0] will be int
        machine_ips = [
            host[4][0] for host in socket.getaddrinfo(hostname, 0, 0, 0, socket.SOL_TCP) if isinstance(host[4][0], str)
        ]
    except socket.gaierror:
        with _LOCK:
            HOSTS_CACHE[hostname] = False
        return False
    local_addresses = ["localhost", *get_local_addresses()]
    # check 127/8 and local addresses
    result = any(ip.startswith("127.") or ip == "::1" for ip in machine_ips) or bool(
        set(machine_ips) & set(local_addresses)
    )
    with _LOCK:
        HOSTS_CACHE[hostname] = result
    return result


def get_address_override() -> str | None:
    """
    :returns: ROS_IP/ROS_HOSTNAME override or None, ``str``
    :raises: :exc:`ValueError` If ROS_IP/ROS_HOSTNAME/__ip/__hostname are invalidly specified
    """
    # check for command-line remappings first
    # NOTE: IPv6 compatibility is not checked yet
    for arg in sys.argv:
        if arg.startswith(("__hostname:=", "__ip:=")):
            parts = arg.split(":=")
            if len(parts) != 2:  # noqa: PLR2004
                msg = f"invalid ROS command-line remapping argument '{arg}'"
                raise ValueError(msg)
            return parts[1]

    # check ROS_HOSTNAME and ROS_IP environment variables, which are aliases for each other
    if ROS_HOSTNAME in os.environ:
        hostname = os.environ[ROS_HOSTNAME]
        if hostname == "":
            msg = "invalid ROS_HOSTNAME (an empty string)"
            raise ValueError(msg)
        parts_url = urlparse(hostname)
        if parts_url.scheme:
            msg = (
                "invalid ROS_HOSTNAME (protocol " + ("and port " if parts_url.port else "") + "should not be included)"
            )
            raise ValueError(msg)
        if ":" in hostname:
            # this can not be checked with urlparse()
            # since it does not extract the port for a hostname like "foo:1234"
            msg = "invalid ROS_HOSTNAME (port should not be included)"
            raise ValueError(msg)
        return hostname

    if ROS_IP in os.environ:
        ip = os.environ[ROS_IP]
        if ip == "":
            msg = "invalid ROS_IP (an empty string)"
            raise ValueError(msg)
        if "://" in ip:
            msg = "invalid ROS_IP (protocol should not be included)"
            raise ValueError(msg)
        if "." in ip and ip.rfind(":") > ip.rfind("."):
            msg = "invalid ROS_IP (port should not be included)"
            raise ValueError(msg)
        if "." not in ip and ":" not in ip:
            msg = "invalid ROS_IP (must be a valid IPv4 or IPv6 address)"
            raise ValueError(msg)
        return ip
    return None


def get_local_address() -> str:
    """
    :returns: default local IP address (e.g. eth0). May be overriden by ROS_IP/ROS_HOSTNAME/__ip/__hostname, ``str``
    """
    override = get_address_override()
    if override:
        return override
    addrs = get_local_addresses()
    if len(addrs) == 1:
        return addrs[0]
    for addr in addrs:
        # pick first non 127/8 address
        if not addr.startswith("127.") and addr != "::1":
            return addr
    # loopback
    return "::1" if use_ipv6() else "127.0.0.1"


def get_local_addresses() -> list[str]:
    """
    :returns: known local addresses. Not affected by ROS_IP/ROS_HOSTNAME, ``[str]``
    """
    # cache address data as it can be slow to calculate
    global _local_addrs  # noqa: PLW0603
    if _local_addrs is not None:
        return _local_addrs

    local_addrs: list[str]
    if platform.system() in {"Linux", "FreeBSD", "Darwin"}:
        # unix-only branch, imported here because netifaces is not available on all platforms
        import netifaces  # noqa: PLC0415

        v4addrs: list[str] = []
        v6addrs: list[str] = []
        for iface in netifaces.interfaces():
            try:
                ifaddrs = netifaces.ifaddresses(iface)
            except ValueError:
                # even if interfaces() returns an interface name
                # ifaddresses() might raise a ValueError
                # https://bugs.launchpad.net/ubuntu/+source/netifaces/+bug/753009
                continue
            if socket.AF_INET in ifaddrs:
                v4addrs.extend(addr["addr"] for addr in ifaddrs[socket.AF_INET])
            if socket.AF_INET6 in ifaddrs:
                v6addrs.extend(addr["addr"] for addr in ifaddrs[socket.AF_INET6])
        local_addrs = v6addrs + v4addrs if use_ipv6() else v4addrs
    else:
        # cross-platform branch, can only resolve one address
        family = socket.AF_UNSPEC if use_ipv6() else socket.AF_INET
        local_addrs = [
            host[4][0]
            for host in socket.getaddrinfo(socket.gethostname(), 0, family, 0, socket.SOL_TCP)
            if isinstance(host[4][0], str)
        ]

    # remove loopback addresses
    local_addrs = [addr for addr in local_addrs if not addr.startswith("127.") and addr != "::1"]
    _local_addrs = local_addrs
    return local_addrs


def use_ipv6() -> bool:
    return os.environ.get(ROS_IPV6) == "on"


# semi-complicated logic for determining XML-RPC URI
def get_host_name() -> str:
    """
    Determine host-name for use in host-name-based addressing (e.g. XML-RPC URIs):
     - if ROS_IP/ROS_HOSTNAME is set, use that address
     - if the hostname returns a non-localhost value, use that
     - use whatever :meth:get_local_address() returns
    """
    override = get_address_override()
    if override:
        return override
    hostname = ""
    with contextlib.suppress(OSError):
        hostname = socket.gethostname()
    if not hostname or hostname == "localhost" or hostname.startswith("127."):
        return get_local_address()
    return hostname
